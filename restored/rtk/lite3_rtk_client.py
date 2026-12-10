#!/usr/bin/env python3
"""Lite3 RTK observer/bridge. Sole serial owner; Python 3.8 / pyserial 3.4."""
import fcntl
import json
import math
import os
import queue
import signal
import subprocess
import time
import uuid
from pathlib import Path

import serial
from gnss import GNSS, checked_line, utcstamp
from network import Network, Shared
from storage import JSONLog, atomic_json

VERSION='2.0.1'


class Client:
    def __init__(self):
        os.umask(0o077)
        self.runtime=Path(os.environ.get('RTK_RUNTIME_DIR','/run/lite3-rtk'))
        self.logdir=Path(os.environ.get('RTK_LOG_DIR','/var/log/lite3-rtk'))
        self.statedir=Path(os.environ.get('RTK_STATE_DIR','/var/lib/lite3-rtk'))
        for path in (self.runtime,self.logdir,self.statedir,self.runtime/'requests',self.runtime/'responses'):
            path.mkdir(mode=0o700,parents=True,exist_ok=True)
        self.owner=open(str(self.runtime/'serial-owner.lock'),'a')
        fcntl.flock(self.owner,fcntl.LOCK_EX|fcntl.LOCK_NB)
        self.shared=Shared()
        self.network=Network(self.shared)
        offset=os.environ.get('HEADING_INSTALL_YAW_OFFSET_DEG','').strip()
        self.parser=GNSS(float(os.environ.get('GNSS_STALE_S','4')),float(offset) if offset else None)
        if self.parser.heading_offset_deg is not None and (not math.isfinite(self.parser.heading_offset_deg) or abs(self.parser.heading_offset_deg)>360):
            raise ValueError('invalid mounting offset')
        self.device=os.environ.get('GNSS_SERIAL','/dev/ttyUSB0')
        self.baud=int(os.environ.get('GNSS_BAUD','115200'))
        self.period=float(os.environ.get('RTK_STATUS_INTERVAL_S','1'))
        if not 0.2<=self.period<=3600 or not 0.2<=self.parser.stale_s<=30:
            raise ValueError('invalid output/staleness interval')
        self.ser=None
        self.identity=None
        self.buf=bytearray()
        self.retry_at=0
        self.last_missing_event=-float('inf')
        self.last_publish=-float('inf')
        self.last_disk_error=-float('inf')
        self.last_serial_check=0
        self.last_control_check=0
        self.last_diagnostics=0
        self.last_fix=None
        self.last_heading=None
        self.serial_open_count=0
        self.serial_disconnect_count=0
        self.serial_backlog_drops=0
        self.running=True
        self.started=utcstamp()
        self.run_id=self.started.replace(':','').replace('-','')+'-'+uuid.uuid4().hex[:8]
        self.boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        minimum=int(os.environ.get('RTK_MIN_FREE_MB','128'))*1024*1024
        mb=int(os.environ.get('RTK_POSITION_FILE_MB','16'))
        backups=int(os.environ.get('RTK_POSITION_BACKUPS','15'))
        if not 1<=mb<=64 or not 1<=backups<=31:
            raise ValueError('invalid log limits')
        self.logs={
            'positions':JSONLog(str(self.logdir/'positions.jsonl'),mb*1024*1024,backups,minimum),
            'events':JSONLog(str(self.logdir/'events.jsonl'),2*1024*1024,7,minimum),
            'protocol':JSONLog(str(self.logdir/'protocol.jsonl'),2*1024*1024,3,minimum),
            'raw':JSONLog(str(self.logdir/'raw.jsonl'),4*1024*1024,7,minimum)}
        self.raw_enabled=os.environ.get('RTK_SAVE_RAW','0')=='1'
        self.persistence_ok=True
        self.commands=[]
        self.commands_at=0
        self.original=dict(config=[],mode=[],loglist=[],loglist_expected=None)
        self.original_complete=False
        self.query_started=0
        self.command_ok=set()
        self.profile_path=self.statedir/'message-profile.json'
        self.profile=dict(enabled=False,added=[])
        try:
            self.profile=json.loads(self.profile_path.read_text())
        except (OSError,ValueError):
            pass
        self.reapply_at=None
        self.enable_pending=False
        self.clock_status=self.read_clock_status()

    @staticmethod
    def read_clock_status():
        try:
            run=subprocess.run(['timedatectl','show','-p','NTPSynchronized','-p','Timezone'],stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,universal_newlines=True,timeout=2)
            return dict(line.split('=',1) for line in run.stdout.splitlines() if '=' in line)
        except (OSError,subprocess.TimeoutExpired):
            return {}

    def save(self,kind,value):
        try:
            self.logs[kind].append(value)
            return True
        except OSError:
            self.persistence_ok=False
            if time.monotonic()-self.last_disk_error>60:
                print(json.dumps(dict(event='persistence_error',timestamp=utcstamp(),log=kind)),flush=True)
                self.last_disk_error=time.monotonic()
            return False

    def event(self,name,**data):
        self.shared.event(name,**data)

    def flush_events(self):
        for _ in range(256):
            try:
                item=self.shared.events.get_nowait()
            except queue.Empty:
                break
            item['run_id']=self.run_id
            self.save('events',item)
            print(json.dumps(item,ensure_ascii=False,separators=(',',':')),flush=True)

    def disconnect(self,reason):
        if self.ser is not None:
            try:
                self.ser.close()
            except (OSError,serial.SerialException):
                pass
            self.ser=None
            self.serial_disconnect_count+=1
            self.event('serial_disconnected',reason=reason)
        with self.shared.lock:
            self.shared.serial_connected=False
            self.shared.device_generation+=1
            self.shared.gga=None
            self.shared.gga_at=0
        self.parser.invalidate()
        self.buf.clear()
        self.commands=[]
        self.retry_at=time.monotonic()+2
        self.original=dict(config=[],mode=[],loglist=[],loglist_expected=None)
        self.original_complete=False
        self.command_ok.clear()
        self.reapply_at=None

    def connect(self,now):
        if now<self.retry_at:
            return
        try:
            self.ser=serial.Serial(self.device,self.baud,timeout=0,write_timeout=0.3,exclusive=True)
            info=os.stat(self.device)
            self.identity=(info.st_rdev,info.st_ino)
        except (OSError,serial.SerialException):
            if self.ser is not None:
                self.ser.close()
                self.ser=None
            self.retry_at=now+2
            if now-self.last_missing_event>=60:
                self.event('serial_waiting',device=self.device,retry_interval_s=2)
                self.last_missing_event=now
            return
        self.serial_open_count+=1
        with self.shared.lock:
            self.shared.serial_connected=True
            self.shared.device_generation+=1
        self.event('serial_opened',device=self.device,baud=self.baud)
        if os.environ.get('RTK_PROBE_RECEIVER','1')=='1':
            self.probe(now)

    def probe(self,now):
        self.query_started=now
        self.commands=['VERSIONA','CONFIG','MODE','UNILOGLIST']
        self.commands_at=now+2
        self.reapply_at=now+12

    def protocol_line(self,line,now):
        """Capture configuration before changes. Never persist VERSION license/SN."""
        text=line.decode('ascii','replace').strip()
        if text.startswith('#VERSIONA,'):
            if self.parser.firmware:
                self.save('protocol',dict(timestamp=utcstamp(),run_id=self.run_id,firmware=self.parser.firmware))
            return
        if text.startswith(('$CONFIG,','$MODE,','$command,')):
            try:
                _,body=checked_line(line)
            except (ValueError,UnicodeError):
                return
            self.save('protocol',dict(timestamp=utcstamp(),run_id=self.run_id,line=text,checksum_valid=True))
            if body.startswith('CONFIG,') and text not in self.original['config']:
                self.original['config'].append(text)
            elif body.startswith('MODE,') and text not in self.original['mode']:
                self.original['mode'].append(text)
            elif body.startswith('command,'):
                f=body.split(',')
                if len(f)>2 and f[2].strip().upper()=='RESPONSE: OK':
                    self.command_ok.add(f[1].upper())
        elif text.startswith('#UNILOGLIST,') or text.startswith('<'):
            # UNILOGLIST is a documented multiline diagnostic. It does not feed position parsing.
            self.save('protocol',dict(timestamp=utcstamp(),run_id=self.run_id,line=text,checksum_valid=None))
            if text.startswith('#UNILOGLIST,'):
                self.original['loglist']=[]
                self.original['loglist_expected']=None
            elif text.startswith('<'):
                value=text[1:].strip()
                if value.isdigit():
                    self.original['loglist_expected']=min(256,int(value))
                elif len(self.original['loglist'])<256:
                    self.original['loglist'].append(value)

    def read_serial(self,now):
        if now-self.last_serial_check>=1:
            self.last_serial_check=now
            info=os.stat(self.device)
            if (info.st_rdev,info.st_ino)!=self.identity:
                raise serial.SerialException('device identity changed')
            if self.ser.in_waiting>max(32768,int(self.baud/10*3)):
                self.ser.reset_input_buffer()
                self.buf.clear()
                self.parser.invalidate()
                self.serial_backlog_drops+=1
                self.event('serial_backlog_discarded')
        for _ in range(8):
            data=self.ser.read(8192)
            if not data:
                break
            self.buf.extend(data)
            while b'\n' in self.buf:
                line,_,tail=self.buf.partition(b'\n')
                self.buf=bytearray(tail)
                line=bytes(line).strip(b'\r')
                if not line or len(line)>16384:
                    continue
                at=time.monotonic()
                # The documented UNILOGLIST multiline reply is diagnostic text,
                # not a checksummed position frame.
                accepted=None if line.startswith((b'#UNILOGLIST,',b'<')) else self.parser.ingest(line,at,time.time())
                self.protocol_line(line,at)
                if self.raw_enabled and not line.startswith((b'#VERSION',b'$command',b'$CONFIG',b'$MODE',b'<')):
                    self.save('raw',dict(timestamp=utcstamp(),run_id=self.run_id,line=line.decode('ascii','replace'),checksum_valid=accepted))
            if len(self.buf)>32768:
                self.buf.clear()
                self.event('serial_framing_overflow')
        with self.shared.lock:
            self.shared.gga=self.parser.fresh_gga(time.monotonic())
            self.shared.gga_at=time.monotonic()

    def write_serial(self):
        for _ in range(32):
            try:
                generation,received,packet=self.shared.frames.get_nowait()
            except queue.Empty:
                break
            with self.shared.lock:
                valid=generation==self.shared.device_generation and self.shared.serial_connected
            if not valid or time.monotonic()-received>2:
                with self.shared.lock:
                    self.shared.values['rtcm_frames_dropped']+=1
                continue
            if self.ser.write(packet)!=len(packet):
                raise serial.SerialException('partial RTCM serial write')
            with self.shared.lock:
                self.shared.values['rtcm_bytes_written']+=len(packet)
                self.shared.values['rtcm_frames_written']+=1
                self.shared.values['last_rtcm_written_at']=utcstamp()
                self.shared.values['last_written_rtcm_mono']=time.monotonic()

    def record_original(self,now):
        expected=self.original['loglist_expected']
        self.original_complete=bool(self.original['config'] and expected is not None and len(self.original['loglist'])>=expected)
        if self.original_complete and not (self.statedir/'receiver-original.json').exists():
            atomic_json(str(self.statedir/'receiver-original.json'),dict(timestamp=utcstamp(),firmware=self.parser.firmware,**self.original))
            self.event('receiver_original_configuration_saved')
        if self.reapply_at is not None and now>=self.reapply_at:
            self.reapply_at=None
            # One-shot messages test actual firmware support before periodic requests.
            self.commands.extend(['BESTNAVA','UNIHEADINGA'])
            self.commands_at=now
            if self.profile.get('enabled'):
                self.enable_pending=True
        if self.enable_pending and not self.commands and now-self.commands_at>=2:
            self.enable_pending=False
            self.enable_messages()

    def enable_messages(self):
        model=(self.parser.firmware or {}).get('model')
        firmware=(self.parser.firmware or {}).get('firmware','')
        if model!='UM982' or not firmware.startswith('R4.10') or not self.original_complete or not (self.statedir/'receiver-original.json').exists():
            self.event('receiver_enable_refused',reason='firmware_or_original_configuration_not_verified')
            return False
        existing={x.split()[0].upper() for x in self.original['loglist'] if x.split()}
        wanted=[('GPGGA','GGA'),('GPGST','GST'),('GPGSA','GSA'),('GPGSV','GSV'),('BESTNAVA','BESTNAVA'),('UNIHEADINGA','UNIHEADINGA')]
        planned=[]
        for command,kind in wanted:
            seen=any(k.endswith(kind) for k in self.parser.seen) if len(kind)==3 else kind in self.parser.seen
            original_present=command in existing
            if command in ('BESTNAVA','UNIHEADINGA'):
                # One-shot probe counts as seen, but does not imply a periodic output.
                supported=command in self.parser.seen and command in self.command_ok
                if not supported:
                    self.event('receiver_message_unavailable',message=command)
                    continue
                if original_present:
                    continue
            elif seen or original_present:
                continue
            planned.append(command)
        prior=set(self.profile.get('added',[]))
        self.profile=dict(enabled=True,added=sorted(prior|set(planned)))
        atomic_json(str(self.profile_path),self.profile)
        self.commands.extend(command+' 1' for command in planned)
        self.commands_at=time.monotonic()
        self.event('receiver_message_profile',commands=[x+' 1' for x in planned],permanent_save=False)
        return True

    def process_control(self,now):
        if now-self.last_control_check<0.2:
            return
        self.last_control_check=now
        for path in sorted((self.runtime/'requests').glob('*.json'))[:8]:
            result=dict(timestamp=utcstamp(),accepted=False)
            try:
                if path.stat().st_size>2048:
                    raise ValueError('oversize request')
                request=json.loads(path.read_text())
                action=request.get('action')
                if action=='probe' and self.ser is not None:
                    self.probe(now)
                    result['accepted']=True
                elif action=='enable' and self.ser is not None:
                    result['accepted']=self.enable_messages()
                elif action=='restore' and self.ser is not None:
                    added=self.profile.get('added',[])
                    allowed={'GPGGA','GPGST','GPGSA','GPGSV','BESTNAVA','UNIHEADINGA','GPTHS'}
                    self.commands=['UNLOG '+x for x in added if x in allowed]
                    self.commands_at=now
                    self.profile=dict(enabled=False,added=[])
                    atomic_json(str(self.profile_path),self.profile)
                    self.event('receiver_restore_queued',messages=added)
                    result['accepted']=True
                elif action=='raw':
                    self.raw_enabled=bool(request.get('enabled'))
                    result['accepted']=True
                result['action']=action if action in ('probe','enable','restore','raw') else 'invalid'
                atomic_json(str(self.runtime/'responses'/path.name),result)
            except (OSError,ValueError,TypeError):
                self.event('control_request_rejected')
            finally:
                try:
                    path.unlink()
                except OSError:
                    pass
        responses=sorted((self.runtime/'responses').glob('*.json'),key=lambda p:p.stat().st_mtime,reverse=True)
        for path in responses[32:]:
            path.unlink()

    def send_commands(self,now):
        if self.commands and now>=self.commands_at:
            command=self.commands.pop(0)
            data=(command+'\r\n').encode('ascii')
            if self.ser.write(data)!=len(data):
                raise serial.SerialException('partial receiver command write')
            self.event('receiver_command_sent',command=command)
            self.commands_at=now+1

    def publish(self,force=False):
        now=time.monotonic()
        if not force and now-self.last_publish<self.period:
            return
        self.last_publish=now
        out=self.parser.snapshot(now,time.time(),self.ser is not None)
        out.update(schema_version='lite3-rtk/2',client_version=VERSION,run_id=self.run_id,run_started_at=self.started,
                   boot_id=self.boot_id,snapshot_monotonic_s=now,serial_connected=self.ser is not None,
                   sample_period_s=self.period,data_stale_after_s=self.parser.stale_s,
                   serial_device=self.device,serial_open_count=self.serial_open_count,
                   serial_disconnect_count=self.serial_disconnect_count,serial_backlog_drops=self.serial_backlog_drops,
                   persistence_ok=self.persistence_ok,system_clock_status_at_start=self.clock_status,
                   coordinate_frame='WGS84',coordinate_reference_epoch=None,
                   correction_service_reference_epoch=float(os.environ.get('RTK_SERVICE_REFERENCE_EPOCH','2005.0')),
                   reference_epoch_source='service_provider_declaration; receiver_realization_not_verified',
                   antenna_reference_point=os.environ.get('GNSS_ANTENNA_REFERENCE_POINT','ANT1 receiver output; physical ARP/APC and lever arm not surveyed'),
                   ntrip_worker_alive=self.network.is_alive(),raw_logging_enabled=self.raw_enabled)
        out.update(self.shared.snapshot())
        if out['fix_type']!=self.last_fix:
            self.event('fix_changed',previous=self.last_fix,current=out['fix_type'],gga_quality=out['gga_quality'])
            self.last_fix=out['fix_type']
        if out['heading_valid']!=self.last_heading:
            self.event('heading_validity_changed',valid=out['heading_valid'],status=out['heading_solution_status'])
            self.last_heading=out['heading_valid']
        record={k:v for k,v in out.items() if k not in ('message_diagnostics','satellites_by_signal','gsa_by_system')}
        self.persistence_ok=self.save('positions',record)
        out['persistence_ok']=self.persistence_ok
        try:
            atomic_json(str(self.runtime/'latest.json'),out)
        except OSError:
            self.event('snapshot_write_failed')
        keys=('timestamp','gnss_time','fix_type','gga_quality','latitude_deg','longitude_deg',
              'altitude_msl_m','ellipsoid_height_m','geoid_separation_m','position_valid',
              'heading_deg','heading_valid','heading_solution_status','heading_solution_type','heading_std_deg','pitch_deg',
              'satellites_used','hdop','sigma_lat_m','sigma_lon_m','sigma_alt_m','horizontal_std_rss_m',
              'diff_age_s','caster_connected','ntrip_state','rtcm_bytes_written','gga_upload_count',
              'serial_connected','persistence_ok')
        print(json.dumps({k:out[k] for k in keys},ensure_ascii=False,separators=(',',':'),allow_nan=False),flush=True)
        if now-self.last_diagnostics>=60:
            self.save('protocol',dict(timestamp=utcstamp(),run_id=self.run_id,message_diagnostics=out['message_diagnostics'],
                                     satellites_by_signal=out['satellites_by_signal'],gsa_by_system=out['gsa_by_system']))
            self.last_diagnostics=now

    def run(self):
        self.network.start()
        self.event('run_started',client_version=VERSION,clock_status=self.clock_status)
        try:
            while self.running:
                now=time.monotonic()
                if not self.network.is_alive():
                    raise RuntimeError('NTRIP worker stopped')
                if self.ser is None:
                    self.connect(now)
                if self.ser is not None:
                    try:
                        self.read_serial(now)
                        self.write_serial()
                        self.record_original(now)
                        self.send_commands(now)
                    except (OSError,serial.SerialException):
                        self.disconnect('device_read_or_write_failed')
                self.process_control(now)
                self.publish()
                self.flush_events()
                self.shared.stop.wait(0.02)
        finally:
            self.network.shutdown()
            self.network.join(timeout=6)
            self.disconnect('service_stopped')
            self.publish(force=True)
            self.event('run_stopped')
            self.flush_events()
            for store in self.logs.values():
                store.close()


def main():
    client=None
    try:
        client=Client()
        def stop(_sig,_frame):
            client.running=False
        signal.signal(signal.SIGTERM,stop)
        signal.signal(signal.SIGINT,stop)
        client.run()
        return 0
    except (OSError,ValueError,KeyError,RuntimeError):
        # Exceptions may originate from authentication/configuration. Do not print values.
        print(json.dumps(dict(timestamp=utcstamp(),event='client_failed',reason='configuration_io_or_worker_failure')),flush=True)
        return 1


if __name__=='__main__':
    raise SystemExit(main())
