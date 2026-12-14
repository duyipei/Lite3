"""复用原有最新 JPEG 客户端；只接收 Jetson 广角识别画面。"""
from collections import deque
import json
import http.client
import os
from pathlib import Path
import subprocess
import threading
import time
import numpy as np
from PyQt5.QtCore import Qt,QTimer,pyqtSignal,QEvent
from PyQt5.QtGui import QImage,QPixmap
from PyQt5.QtWidgets import QFrame,QVBoxLayout,QHBoxLayout,QLabel,QPushButton,QComboBox
from vision.scripts.preview_client import SnapshotClient,tunnel
from .backend.factory_console_model import validate_robot
from .transport import ROOT
from .widgets import ClickComboBox


def ssh_setup(robot,key=''):
    validate_robot(robot)
    options=['-F','/dev/null','-o','UserKnownHostsFile='+str(ROOT/'recovery/known_hosts'),
             '-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=6','-o','NumberOfPasswordPrompts=1']
    env=os.environ.copy()
    if key:
        key=str(Path(key).expanduser())
        if not Path(key).is_file():raise ValueError('私钥路径不存在')
        options+=['-o','BatchMode=yes','-o','IdentitiesOnly=yes','-i',key]
    elif (ROOT/'recovery/private/ssh_password').is_file():
        env.update(SSH_ASKPASS=str(ROOT/'scripts/ssh_askpass.py'),SSH_ASKPASS_REQUIRE='force',
                   LITE3_SSH_ASKPASS='1',DISPLAY=env.get('DISPLAY') or ':0')
        options+=['-o','PubkeyAuthentication=no','-o','PreferredAuthentications=password']
    else:options+=['-o','BatchMode=yes']
    return options,env


class VideoTile(QFrame):
    def __init__(self,title):
        super().__init__();self.setMinimumSize(200,150)
        layout=QVBoxLayout(self);layout.setContentsMargins(4,2,4,2);layout.setSpacing(2)
        self.caption=QLabel(title);layout.addWidget(self.caption)
        self.image=QLabel('等待真实广角画面');self.image.setAlignment(Qt.AlignCenter)
        self.image.setMinimumSize(180,100);self.image.setStyleSheet('background:#09121b;border-radius:4px;color:#8299ab')
        layout.addWidget(self.image,1)
        self.metric=QLabel('未连接');self.metric.setWordWrap(True);self.metric.setStyleSheet('color:#89a4b6;font-size:10px');layout.addWidget(self.metric)
        self.last=0.;self.displayed=0;self.times=deque(maxlen=50);self.frame=None;self.packet=None
        self.first=self.last_display=None;self.ages=deque(maxlen=10000);self.gaps=deque(maxlen=10000)
        self.sha_sequences=set();self.saved_first=False
        self.paint_times=deque(maxlen=120);self.paint_latencies=deque(maxlen=10000)
        self.network_ages=deque(maxlen=10000);self.decode_times=deque(maxlen=10000);self.gui_times=deque(maxlen=10000)
        self.painted_key=None;self.paint_count=0;self.image.installEventFilter(self)

    def accept(self,packet):
        begin=time.monotonic_ns();image=packet.get('decoded_image')
        if image is None:image=QImage.fromData(packet['jpeg'],'JPG')
        if image.isNull() or image.width()!=packet['width'] or image.height()!=packet['height']:return False
        now=time.monotonic()
        if self.last_display:self.gaps.append(now-self.last_display)
        self.last=self.last_display=now;self.first=self.first or now;self.displayed+=1;self.times.append(now)
        self.packet=packet;self.ages.append(packet['age_seconds']+now-packet['received_monotonic'])
        self.frame=QPixmap.fromImage(image)
        self.image.setPixmap(self.frame.scaled(self.image.size(),Qt.KeepAspectRatio,Qt.SmoothTransformation))
        self.gui_times.append((time.monotonic_ns()-begin)/1e6);self.decode_times.append(packet.get('decode_ms',0.))
        if packet.get('network_age_ms') is not None:self.network_ages.append(packet['network_age_ms'])
        fps=(len(self.times)-1)/(self.times[-1]-self.times[0]) if len(self.times)>1 else 0
        self.metric.setText('显示 %.1f FPS · 识别 %.1f FPS · 软件龄期≤%.0f ms · GPU %.1f ms'%
                            (fps,packet['inference_fps'],self.ages[-1]*1000,packet['gpu_ms']))
        self.metric.setToolTip('软件龄期从 Jetson 解码接收开始；不包含曝光及相机内部编码延迟。')
        return True

    def eventFilter(self,watched,event):
        if watched is self.image and event.type()==QEvent.Paint and self.packet and self.frame is not None:
            key=(self.packet['run_id'],self.packet['sequence'])
            if key!=self.painted_key:
                now=time.monotonic_ns();self.painted_key=key;self.paint_count+=1;self.paint_times.append(now)
                self.paint_latencies.append((self.packet['age_seconds']+now/1e9-self.packet['received_monotonic'])*1000)
        return super().eventFilter(watched,event)

    def clear_if_stale(self,error='等待新帧 / 视频重连中'):
        # A 7 FPS detector can deliver a fresh frame every 143 ms. Clearing at
        # an absolute 300 ms age made healthy low-FPS streams blink between
        # frames. Mark delay separately; blank only after a real receive gap.
        stale=(time.monotonic()-self.last>.75 or self.packet is not None and
            self.packet['age_seconds']+time.monotonic()-self.packet['received_monotonic']>.9)
        if stale and (self.frame is not None or self.image.text()!=error):
            self.image.clear();self.image.setText(error);self.frame=None;self.metric.setText('无新鲜画面 · 不显示过期帧')

    def resizeEvent(self,event):
        super().resizeEvent(event)
        if self.frame is not None:self.image.setPixmap(self.frame.scaled(self.image.size(),Qt.KeepAspectRatio,Qt.SmoothTransformation))

    def report(self):
        live=self.frame is not None and self.packet is not None and time.monotonic()-self.last<.75
        fresh=(live and
            self.packet['age_seconds']+time.monotonic()-self.packet['received_monotonic']<=.3)
        return dict(displayed=self.displayed,display_fps=(self.displayed-1)/(self.last_display-self.first) if self.displayed>1 else 0,
                    fresh=fresh,last_frame_age_seconds=time.monotonic()-self.last if self.last else None,
                    viewer_fps=(len(self.paint_times)-1)*1e9/(self.paint_times[-1]-self.paint_times[0]) if live and len(self.paint_times)>1 else 0,
                    painted_frames=self.paint_count,
                    decode_ms_mean=float(np.mean(self.decode_times)) if self.decode_times else None,
                    gui_ms_mean=float(np.mean(self.gui_times)) if self.gui_times else None,
                    network_age_ms_mean=float(np.mean(self.network_ages)) if self.network_ages else None,
                    software_latency_ms={k:float(f(self.paint_latencies)) if self.paint_latencies else None for k,f in
                        [('mean',np.mean),('p95',lambda x:np.percentile(x,95)),('p99',lambda x:np.percentile(x,99))]},
                    frame_age_upper_bound_ms_p50=float(np.percentile(self.ages,50)*1000) if self.ages else None,
                    frame_age_upper_bound_ms_p95=float(np.percentile(self.ages,95)*1000) if self.ages else None,
                    frame_age_upper_bound_ms_max=max(self.ages)*1000 if self.ages else None,
                    max_display_gap_seconds=max(self.gaps) if self.gaps else None)


class LatestDecodedClient:
    """Separate receive/decode/GUI stages; one pending JPEG and one decoded image."""
    def __init__(self,port):
        self.source=SnapshotClient(port,poll_fps=60,stream='annotated');self.lock=threading.Lock()
        self.stopping=threading.Event();self.latest=None;self.dropped_decoded=self.decode_errors=0
        self.worker=threading.Thread(target=self._decode,name='latest-jpeg-decode',daemon=True)

    def __getattr__(self,name):return getattr(self.source,name)

    def start(self):self.source.start();self.worker.start()

    def _decode(self):
        while not self.stopping.is_set():
            self.source.available.wait(.05);packet=self.source.take_latest()
            if packet is None:continue
            begin=time.monotonic_ns();image=QImage.fromData(packet['jpeg'],'JPG')
            if image.isNull() or (image.width(),image.height())!=(packet['width'],packet['height']):
                self.decode_errors+=1;continue
            packet['decoded_image']=image;packet['decode_ms']=(time.monotonic_ns()-begin)/1e6
            with self.lock:
                if self.latest is not None:self.dropped_decoded+=1
                self.latest=packet

    def take_latest(self):
        with self.lock:packet,self.latest=self.latest,None
        if packet and time.monotonic_ns()/1e9-packet['received_monotonic']+packet['age_seconds']<=self.source.max_age:return packet
        return None

    def close(self):
        self.stopping.set();self.source.close();self.source.available.set()
        if self.worker.ident is not None:self.worker.join(timeout=1)


class VisionPanel(QFrame):
    connected=pyqtSignal(object)
    failed=pyqtSignal(str)
    managed=pyqtSignal(str)
    configured=pyqtSignal(object)
    connection_failed=pyqtSignal(object)
    def __init__(self,robot,key,demo=False,parent=None):
        super().__init__(parent);self.setObjectName('panel')
        self.robot,self.key,self.demo=robot,key,demo
        self.clients={};self.ssh=None;self.connecting=False;self.generation=0;self.closed=False
        self.last_error='';self.manage_busy=False
        self.want_stream=False;self.retry_due=None;self.retry_delay=2.
        self.last_health_attempt=time.monotonic()
        layout=QVBoxLayout(self);layout.setContentsMargins(8,7,8,5);layout.setSpacing(3)
        header=QHBoxLayout();header.addWidget(QLabel('广角摄像头 · YOLO 识别'));header.addStretch();layout.addLayout(header)
        controls=QHBoxLayout();controls.setSpacing(5)
        self.rates=[5,10,15,20,25,30]
        self.fps=ClickComboBox();self.fps.addItems(['%d FPS'%v for v in self.rates]);self.fps.setCurrentIndex(5)
        self.fps.setToolTip('Jetson 目标识别帧率；实际帧率取决于设备负载');controls.addWidget(self.fps)
        self.start_button=QPushButton('启动识别');self.start_button.clicked.connect(lambda:self.manage('ensure'));controls.addWidget(self.start_button)
        self.stop_button=QPushButton('停止视觉');self.stop_button.clicked.connect(lambda:self.manage('stop'));controls.addWidget(self.stop_button)
        self.connect_button=QPushButton('连接画面');self.connect_button.clicked.connect(lambda:self.connect_streams());controls.addWidget(self.connect_button)
        controls.addStretch();layout.addLayout(controls)
        self.annotated=VideoTile('Jetson · YOLO11n 识别画面');layout.addWidget(self.annotated,1)
        self.status=QLabel('未连接');self.status.setWordWrap(True);layout.addWidget(self.status)
        self.connected.connect(self.ready);self.failed.connect(self.error);self.managed.connect(self.management_done)
        self.configured.connect(self.apply_server_rate)
        self.connection_failed.connect(self.connection_error)
        self.timer=QTimer(self);self.timer.setTimerType(Qt.PreciseTimer);self.timer.setInterval(16);self.timer.timeout.connect(self.tick);self.timer.start()
        self.performance_log=ROOT/'results'/('vision_viewer_metrics_%s_%d.jsonl'%(time.strftime('%Y%m%d_%H%M%S'),os.getpid()))
        self.performance_timer=QTimer(self);self.performance_timer.setInterval(5000);self.performance_timer.timeout.connect(self.log_performance)
        if not demo:self.performance_timer.start()
        self.fps.currentIndexChanged.connect(lambda:self.manage('set-fps') if self.clients else None)
        if demo:
            for w in [self.start_button,self.stop_button,self.connect_button,self.fps]:w.setEnabled(False)
            self.status.setText('演示模式不连接摄像头')

    def connect_streams(self):
        if self.demo or self.connecting or self.closed:return
        if self.clients and self.ssh is not None and self.ssh.poll() is None:return
        self.want_stream=True;self.retry_due=None
        self.generation+=1;generation=self.generation;self.connecting=True
        self.status.setText('检查并恢复机载识别服务…');self.connect_button.setEnabled(False)
        robot,key=self.robot(),self.key();fps=self.rates[self.fps.currentIndex()]
        def run():
            try:
                options,env=ssh_setup(robot,key)
                # Boot/reboot does not imply that the independent detector is
                # running. Its manager checks PID identity and starts at most one.
                check=subprocess.run(['ssh','-T']+options+[robot,
                    'bash /home/ysc/lite3_vision/deployment/vision.sh ensure --fps %d'%fps],
                    stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                    env=env,start_new_session=True,timeout=150)
                if check.returncode:raise RuntimeError(check.stdout.decode(errors='replace')[-1200:])
                if self.closed or generation!=self.generation:return
                port,process=tunnel(robot,None,8765,ssh_options=options,env=env)
                if self.closed or generation!=self.generation:
                    process.terminate();process.wait(timeout=3)
                    if process.stderr:process.stderr.close()
                    return
                self.connected.emit((generation,port,process))
                try:
                    conn=http.client.HTTPConnection('127.0.0.1',port,timeout=1)
                    conn.request('GET','/status');response=conn.getresponse()
                    status=json.loads(response.read()) if response.status==200 else {}
                    conn.close()
                    if not self.closed:self.configured.emit((generation,status.get('configured_fps')))
                except (OSError,ValueError,http.client.HTTPException):pass
            except Exception as error:self.connection_failed.emit((generation,str(error)))
        threading.Thread(target=run,name='vision-ssh-connect',daemon=True).start()

    def ready(self,value):
        generation,port,process=value
        if self.closed or generation!=self.generation:
            process.terminate();return
        self.ssh=process;self.connecting=False;self.connect_button.setEnabled(True)
        self.retry_due=None;self.retry_delay=2.
        self.last_health_attempt=time.monotonic()
        self.clients['annotated']=LatestDecodedClient(port)
        self.clients['annotated'].start()
        self.status.setText('画面已连接 · 仅传输识别画面')

    def error(self,message):
        if self.closed:return
        self.connecting=False;self.connect_button.setEnabled(True)
        self.last_error=message;self.status.setText('视频未就绪：'+message[:70])
        self.status.setToolTip(message)

    def connection_error(self,value):
        generation,message=value
        if self.closed or generation!=self.generation:return
        self.error(message);self.schedule_retry()

    def schedule_retry(self):
        if self.want_stream and not self.closed:
            self.retry_due=time.monotonic()+self.retry_delay
            self.retry_delay=min(15.,self.retry_delay*2)
            self.status.setText('视频连接中断 · 正在自动重连')

    def apply_server_rate(self,value):
        generation,rate=value
        if generation==self.generation and not self.manage_busy and rate in self.rates:
            self.fps.blockSignals(True);self.fps.setCurrentIndex(self.rates.index(rate));self.fps.blockSignals(False)

    def manage(self,operation):
        if self.demo or self.manage_busy or self.closed:return
        if operation=='stop':
            self.want_stream=False;self.retry_due=None;self.generation+=1;self.connecting=False
        elif operation=='ensure':self.want_stream=True
        self.manage_busy=True;self.start_button.setEnabled(False);self.stop_button.setEnabled(False)
        robot,key=self.robot(),self.key();fps=self.rates[self.fps.currentIndex()]
        self.status.setText('正在启动识别…' if operation=='ensure' else '正在停止识别…' if operation=='stop' else '正在调整识别帧率…')
        def run():
            try:
                options,env=ssh_setup(robot,key)
                remote='bash /home/ysc/lite3_vision/deployment/vision.sh '+operation
                if operation!='stop':remote+=' --fps '+str(fps)
                p=subprocess.run(['ssh','-T']+options+[robot,remote],stdin=subprocess.DEVNULL,
                                 stdout=subprocess.PIPE,stderr=subprocess.STDOUT,env=env,start_new_session=True,timeout=150)
                if p.returncode:raise RuntimeError(p.stdout.decode(errors='replace')[-1500:])
                self.managed.emit(operation+'\n'+p.stdout.decode(errors='replace'))
            except Exception as error:self.failed.emit(str(error));self.managed.emit('error\n'+str(error))
        threading.Thread(target=run,name='vision-only-control',daemon=True).start()

    def management_done(self,message):
        if self.closed:return
        self.manage_busy=False;self.start_button.setEnabled(True);self.stop_button.setEnabled(True)
        operation,_,detail=message.partition('\n')
        self.status.setText('识别已停止' if operation=='stop' else '识别运行中' if operation!='error' else '视觉操作失败')
        self.status.setToolTip(detail)
        if operation=='stop':self.disconnect_streams();self.annotated.clear_if_stale('视觉已停止')
        if operation=='ensure':self.connect_streams()

    def tick(self):
        if self.ssh is not None and self.ssh.poll() is not None:
            self.disconnect_streams();self.schedule_retry()
        if self.retry_due is not None and time.monotonic()>=self.retry_due and not self.connecting:
            self.connect_streams()
        if (self.want_stream and self.clients and not self.connecting and not self.manage_busy and
                time.monotonic()-self.annotated.last>3 and time.monotonic()-self.last_health_attempt>10):
            # SSH -N can stay alive after the forwarded detector has exited.
            # Restore the owned detector without restarting navigation or DDS.
            self.last_health_attempt=time.monotonic();self.manage('ensure')
        client=self.clients.get('annotated')
        packet=client.take_latest() if client else None
        if packet is not None:self.annotated.accept(packet)
        else:self.annotated.clear_if_stale('等待真实识别画面 / 断流重连中')
        if self.clients and not self.manage_busy:
            live=time.monotonic()-self.annotated.last<.75 and self.annotated.frame is not None
            packet=self.annotated.packet
            age=(packet['age_seconds']+time.monotonic()-packet['received_monotonic']) if packet else 0.
            self.status.setText(('● 识别画面实时更新' if age<=.3 else '识别负载较高 · 当前画面龄期 %.0f ms'%(age*1000))
                if live else '等待新鲜视频 · 识别未启动或摄像头断流')

    def disconnect_streams(self):
        for client in self.clients.values():client.close()
        self.clients={}
        if self.ssh is not None:
            self.ssh.terminate()
            try:self.ssh.wait(timeout=2)
            except subprocess.TimeoutExpired:self.ssh.kill();self.ssh.wait(timeout=2)
            if self.ssh.stderr:self.ssh.stderr.close()
            self.ssh=None

    def shutdown(self):
        self.closed=True;self.want_stream=False;self.retry_due=None
        self.generation+=1;self.timer.stop();self.performance_timer.stop();self.disconnect_streams()

    def log_performance(self):
        if not self.clients:return
        row=dict(timestamp_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),**self.report())
        try:
            self.performance_log.parent.mkdir(exist_ok=True)
            with self.performance_log.open('a') as stream:stream.write(json.dumps(row,ensure_ascii=False)+'\n')
        except OSError:pass

    def report(self):
        return {'annotated':self.annotated.report(),
                'clients':{kind:dict(received=c.received,stale=c.stale,duplicates=c.duplicates,errors=c.errors) for kind,c in self.clients.items()},
                'recent_errors':{kind:list(c.error_samples)[-5:] for kind,c in self.clients.items()},
                'clock_sync':{kind:c.clock_sync for kind,c in self.clients.items()},
                'dropped_frames':{kind:dict(receive_pending=c.dropped_pending,decode_pending=getattr(c,'dropped_decoded',0)) for kind,c in self.clients.items()},
                'camera_source':'rtsp://192.168.1.120:8554/test','inference_location':'Jetson','navigation_control_used':False}
