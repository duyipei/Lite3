"""NTRIP worker; it never opens, reads or writes a serial device."""
import os
import queue
import socket
import threading
import time
import transport_legacy as legacy
from gnss import utcstamp


class Shared:
    def __init__(self):
        self.lock = threading.Lock()
        self.frames = queue.Queue(maxsize=128)
        self.events = queue.Queue(maxsize=256)
        self.stop = threading.Event()
        self.gga = None
        self.gga_at = 0
        self.device_generation = 0
        self.serial_connected = False
        self.values = dict(caster_connected=False,ntrip_state='WAIT_SERIAL',
            rtcm_bytes_received=0,rtcm_valid_bytes_received=0,rtcm_bytes_written=0,
            rtcm_frames_received=0,rtcm_frames_written=0,rtcm_frames_dropped=0,
            ntrip_connect_count=0,ntrip_disconnect_count=0,ntrip_auth_failures=0,
            gga_upload_count=0,last_gga_uploaded_at=None,last_rtcm_received_at=None,
            last_rtcm_written_at=None,last_valid_rtcm_mono=None,last_written_rtcm_mono=None)

    def event(self,name,**fields):
        entry=dict(event=name,timestamp=utcstamp(),**fields)
        try:
            self.events.put_nowait(entry)
        except queue.Full:
            try:
                self.events.get_nowait()
            except queue.Empty:
                pass
            self.events.put_nowait(entry)

    def snapshot(self):
        with self.lock:
            out=dict(self.values)
        for key, dest in [('last_valid_rtcm_mono','last_rtcm_received_age_s'),('last_written_rtcm_mono','last_rtcm_written_age_s')]:
            then=out.pop(key)
            out[dest]=round(time.monotonic()-then,3) if then is not None else None
        return out


class Network(threading.Thread,legacy.Handshake):
    def __init__(self,shared):
        super().__init__(name='ntrip',daemon=True)
        self.shared=shared
        self.host=os.environ['NTRIP_HOST']
        self.caster_port=int(os.environ.get('NTRIP_CASTER_PORT','8002'))
        self.connect_host=os.environ.get('NTRIP_CONNECT_HOST','127.0.0.1')
        self.port=int(os.environ.get('NTRIP_CONNECT_PORT','22101'))
        self.mount=os.environ['NTRIP_MOUNTPOINT'].lstrip('/')
        self.user=os.environ['NTRIP_USER']
        self.password=os.environ['NTRIP_PASSWORD']
        self.tls=os.environ.get('NTRIP_TLS','0')=='1'
        self.v2=os.environ.get('NTRIP_V2','0')=='1'
        self.vrs=os.environ.get('NTRIP_REQUIRE_GGA','1')=='1'
        self.gga_interval=float(os.environ.get('NTRIP_GGA_INTERVAL','1'))
        self.rtcm_timeout=float(os.environ.get('RTCM_TIMEOUT','15'))
        self.auth_retry=float(os.environ.get('NTRIP_AUTH_RETRY_MIN_S','60'))
        if not self.mount or not self.user or not self.password or self.gga_interval<=0 or self.rtcm_timeout<=0 or self.auth_retry<=0:
            raise ValueError('invalid required NTRIP configuration')
        if any(c in self.mount+self.host for c in '\r\n '):
            raise ValueError('invalid host or mountpoint')

    def fresh_gga(self):
        with self.shared.lock:
            if self.shared.serial_connected and self.shared.gga and time.monotonic()-self.shared.gga_at<=4:
                return self.shared.gga
        return None

    def read_gga(self):
        # Handshake hook: the serial owner refreshes the shared immutable GGA.
        if self.shared.stop.is_set():
            raise OSError('stopping')

    def stream(self):
        with self.shared.lock:
            generation=self.shared.device_generation
            self.shared.values['ntrip_state']='CONNECTING'
        sock,initial,chunked=self.open_stream()
        with self.shared.lock:
            self.shared.values.update(caster_connected=True,ntrip_state='CONNECTED')
            self.shared.values['ntrip_connect_count']+=1
        self.shared.event('ntrip_connected',ntrip_version=2 if self.v2 else 1,chunked=chunked)
        parser=legacy.RTCM()
        decoder=legacy.Chunked() if chunked else None
        last_send=-float('inf')
        last_valid=time.monotonic()
        data=initial
        try:
            while not self.shared.stop.is_set():
                with self.shared.lock:
                    serial_ok=self.shared.serial_connected and self.shared.device_generation==generation
                if not serial_ok:
                    raise OSError('serial unavailable')
                now=time.monotonic()
                gga=self.fresh_gga()
                if self.vrs and not gga:
                    raise OSError('fresh valid GGA unavailable')
                if gga and now-last_send>=self.gga_interval:
                    sock.sendall(gga+b'\r\n')
                    last_send=now
                    with self.shared.lock:
                        self.shared.values['gga_upload_count']+=1
                        self.shared.values['last_gga_uploaded_at']=utcstamp()
                for part in decoder.feed(data) if decoder else (data,):
                    with self.shared.lock:
                        self.shared.values['rtcm_bytes_received']+=len(part)
                    for packet in parser.feed(part):
                        last_valid=time.monotonic()
                        with self.shared.lock:
                            self.shared.values['rtcm_valid_bytes_received']+=len(packet)
                            self.shared.values['rtcm_frames_received']+=1
                            self.shared.values['last_rtcm_received_at']=utcstamp()
                            self.shared.values['last_valid_rtcm_mono']=last_valid
                        try:
                            self.shared.frames.put_nowait((generation,last_valid,packet))
                        except queue.Full:
                            with self.shared.lock:
                                self.shared.values['rtcm_frames_dropped']+=1
                if time.monotonic()-last_valid>self.rtcm_timeout:
                    raise OSError('valid RTCM timeout')
                try:
                    data=sock.recv(4096)
                except socket.timeout:
                    data=b''
                    continue
                if not data:
                    raise OSError('caster disconnected')
        finally:
            sock.close()
            with self.shared.lock:
                self.shared.values['caster_connected']=False
                self.shared.values['ntrip_disconnect_count']+=1

    def run(self):
        backoff=2.0
        while not self.shared.stop.is_set():
            with self.shared.lock:
                serial_ok=self.shared.serial_connected
            if not serial_ok or (self.vrs and not self.fresh_gga()):
                with self.shared.lock:
                    self.shared.values['ntrip_state']='WAIT_GGA' if serial_ok else 'WAIT_SERIAL'
                self.shared.stop.wait(0.2)
                continue
            with self.shared.lock:
                before=self.shared.values['rtcm_valid_bytes_received']
            try:
                self.stream()
            except (OSError,ValueError) as exc:
                if self.shared.stop.is_set():
                    break
                # Never log server response bodies, credentials, URLs or exception text.
                auth='status 401' in str(exc) or 'status 403' in str(exc)
                reason='authentication_rejected' if auth else ('rtcm_timeout' if 'RTCM timeout' in str(exc) else 'connection_or_stream_interrupted')
                with self.shared.lock:
                    if self.shared.values['rtcm_valid_bytes_received']>before:
                        backoff=2.0
                    if auth:
                        backoff=max(backoff,self.auth_retry)
                        self.shared.values['ntrip_auth_failures']+=1
                    self.shared.values.update(caster_connected=False,ntrip_state='AUTH_BACKOFF' if auth else 'RETRY_BACKOFF')
                self.shared.event('ntrip_retry',reason=reason,retry_after_s=backoff)
                self.shared.stop.wait(backoff)
                backoff=min(300 if auth else 60,backoff*2)
        with self.shared.lock:
            self.shared.values.update(caster_connected=False,ntrip_state='STOPPED')

    def shutdown(self):
        self.shared.stop.set()
        legacy.RUNNING=False
