"""Independent read-only battery SSH stream. No ROS or motion socket writes."""
import math
import shlex
import time
from PyQt5.QtCore import QObject,QProcess,QProcessEnvironment,QTimer,pyqtSignal
from .backend.console_battery import BatteryPcapDecoder
from .transport import ROOT
from .ssh_options import ssh_setup


class BatteryLink(QObject):
    updated=pyqtSignal()

    def __init__(self,parent=None,clock=time.monotonic,clock_sync=None):
        super().__init__(parent);self.clock=clock;self.process=None;self.active=False
        self.clock_sync=clock_sync;self.rejected_packets=0
        self.robot=self.key='';self.value=None;self.error='等待真实电量数据'
        self.retiring=set()
        self.backoff=1000
        self.last_packet=-1.
        self.remote_epoch=None
        self.last_raw=None
        self.connected=False
        self.connections=self.samples=0;self.stderr=''
        self.retry=QTimer(self);self.retry.setSingleShot(True);self.retry.timeout.connect(self._connect)
        self.notify=QTimer(self);self.notify.setInterval(1000);self.notify.timeout.connect(self.updated.emit)
        self.deadline=QTimer(self);self.deadline.setSingleShot(True);self.deadline.setInterval(12000)
        self.deadline.timeout.connect(self._timeout)

    def start(self,robot,key=''):
        if self.active and (robot,key)==(self.robot,self.key):return
        different=robot!=self.robot
        self.stop()
        if different:
            self.value=self.last_raw=None
            self.last_packet=-1.
        self.robot,self.key=robot,key
        self.backoff=1000
        self.active=True
        self.notify.start()
        self._connect()

    def _connect(self):
        if not self.active or self.process is not None:return
        if self.retiring:
            self.retry.start(1000);return
        try:
            options,env=ssh_setup(self.robot,self.key)
            process=QProcess(self);self.process=process;self.connections+=1
            self.parser=BatteryPcapDecoder();self.header=bytearray();self.remote_epoch=None
            self.started=self.clock();self.connected=False;self.stderr=''
            self.error='正在连接只读电量接口'
            qenv=QProcessEnvironment()
            for k,v in env.items():qenv.insert(k,v)
            process.setProcessEnvironment(qenv)
            password=ROOT/'recovery/private/ssh_password'
            auth=['sudo','-S','-p',''] if password.is_file() else ['sudo','-n']
            capture=auth+['--','/usr/sbin/tcpdump','--immediate-mode','-i','eth0',
                '-p','-U','-n','-s','512','-Z',self.robot.split('@')[0],'-w','-',
                'udp and src host 192.168.1.120 and dst port 43897 and udp[8:4] = 0x01090000']
            handshake="import time;print('L3BAT1 '+repr(time.time()),flush=True)"
            remote='python3 -u -c '+shlex.quote(handshake)+' && exec '+shlex.join(capture)
            process.started.connect(lambda:self._authenticate(process,password))
            process.readyReadStandardOutput.connect(lambda:self._read(process))
            process.readyReadStandardError.connect(lambda:self._read_error(process))
            process.finished.connect(lambda code,status:self._finished(process,code))
            process.errorOccurred.connect(lambda e:self._finished(process,-1) if e==QProcess.FailedToStart else None)
            process.start('setsid',['ssh','-T']+options+['-o','ServerAliveInterval=3','-o','ServerAliveCountMax=2',self.robot,remote])
            self.deadline.start()
        except (OSError,ValueError) as error:
            self.error=str(error);self.process=None
            if self.active:self.retry.start(5000)
            self.updated.emit()

    def _authenticate(self,process,password):
        if process is not self.process:return
        try:
            if password.is_file():process.write(password.read_bytes().rstrip(b'\r\n')+b'\n')
            process.closeWriteChannel()
        except OSError:
            self.error='无法读取安全认证文件';self._terminate(process)

    def _read(self,process):
        if process is not self.process:return
        data=bytes(process.readAllStandardOutput())
        try:
            if self.remote_epoch is None:
                self.header.extend(data)
                if b'\n' not in self.header:
                    if len(self.header)>256:raise ValueError('电量接口握手无效')
                    return
                line,data=bytes(self.header).split(b'\n',1);self.header.clear()
                if not line.startswith(b'L3BAT1 '):raise ValueError('电量接口握手无效')
                self.remote_epoch=float(line[7:])
                if not math.isfinite(self.remote_epoch):raise ValueError('电量接口时间无效')
                # Anchor after authentication. The remote pcap clock is never
                # compared directly with this host's wall clock.
                if self.remote_epoch+1<self.last_packet:
                    # New source clock epoch. Reanchor only on a new SSH handshake.
                    self.last_packet=-1.
                self.anchor=self.clock()
                self.connected=True
                self.deadline.start(12000)
                self.error='等待底盘电量状态包'
            samples=self.parser.feed(data)
            if samples:
                sample=samples[-1];now=self.clock()
                self.last_raw=sample.copy()
                transit=now-self.anchor-(sample['packet_unix']-self.remote_epoch)
                age=max(0.,transit)
                age_source='SSH handshake-relative estimate'
                # Unexpected source clock steps require a new handshake.
                if transit < -1.:
                    self.rejected_packets+=1
                    self.error='电量源时钟跳变，重新同步'
                    self._terminate(process)
                    return
                self.anchor=min(self.anchor,now-(sample['packet_unix']-self.remote_epoch))
                sync=self.clock_sync() if self.clock_sync else None
                if (sync and sync.get('valid') and time.monotonic_ns()-sync.get('calibrated_monotonic_ns',0)<90_000_000_000):
                    measured=(time.time_ns()+sync['offset_ns'])/1e9-sample['packet_unix']
                    if measured>=-sync['uncertainty_ms']/1000:
                        age=max(0.,measured);age_source='NTP checked + fresh clock probe'
                if sample['packet_unix']>self.last_packet and age<3 and sample['packet_unix']>=self.remote_epoch-.001:
                    self.last_packet=sample['packet_unix'];self.samples+=len(samples)
                    self.connected=True
                    self.deadline.start(12000)
                    self.backoff=1000
                    self.value=dict(sample,received_monotonic=now,age_seconds=age,
                        source='原厂 UDP battery_level（只读）',age_source=age_source)
                    self.error=''
                else:self.rejected_packets+=1
        except (ValueError,UnicodeError) as error:
            self.error=str(error);self._terminate(process);self.updated.emit()

    def _read_error(self,process):
        if process is self.process:self.stderr=(self.stderr+bytes(process.readAllStandardError()).decode(errors='replace'))[-2000:]

    def _timeout(self):
        if self.process is not None:
            self.error='电量数据中断' if self.connected else '电量 SSH 握手超时';self.connected=False;self._terminate(self.process);self.updated.emit()

    def _finished(self,process,code):
        if process is not self.process:return
        self.deadline.stop();self.process=None
        self.connected=False
        self.error='电量采集已断开'
        if code!=0:
            self.error='电量连接中断或权限不足：'+self.stderr[-200:]
        process.deleteLater()
        if self.active:
            self.retry.start(self.backoff)
            self.backoff=min(15000,self.backoff*2)
        self.updated.emit()

    def snapshot(self):
        age=self.clock()-self.value['received_monotonic']+self.value['age_seconds'] if self.value else None
        if self.active and self.connected and self.value and age<3 and not self.error:
            return dict(self.value,fresh=True,connected=True,age_seconds=age)
        result={'battery_percent':None,'fresh':False,'connected':self.connected,'reason':self.error or '电量数据超过3秒未更新'}
        if self.value and age<30:
            result.update(last_battery_percent=self.value['battery_percent'],age_seconds=age)
        return result

    def _terminate(self,process):
        if process.state()==QProcess.NotRunning:return
        process.terminate()
        QTimer.singleShot(750,lambda:self._kill_if_running(process))

    def _kill_if_running(self,process):
        try:
            if process.state()!=QProcess.NotRunning:process.kill()
        except RuntimeError:pass  # Qt may have already deleted a finished process.

    def stop(self):
        self.active=False;self.retry.stop();self.notify.stop();self.deadline.stop();self.connected=False
        self.error='电量通道未连接'
        process,self.process=self.process,None
        if process is not None:
            self.retiring.add(process)
            def retired(*unused):
                if process in self.retiring:
                    self.retiring.discard(process);process.deleteLater()
            process.finished.connect(retired)
            self._terminate(process)
            if process.state()==QProcess.NotRunning:retired()

    def shutdown(self):
        self.stop()
        for process in list(self.retiring):
            try:
                if not process.waitForFinished(500):process.kill();process.waitForFinished(500)
            except RuntimeError:pass
