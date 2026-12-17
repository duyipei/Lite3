"""广角 H.264 与独立检测结果。"""
from collections import deque
import json
import os
import subprocess
import threading
import time
import numpy as np
from PyQt5.QtCore import Qt,QTimer,pyqtSignal,QEvent
from PyQt5.QtGui import QPixmap,QPainter,QPen,QColor,QIcon
from PyQt5.QtWidgets import QFrame,QVBoxLayout,QHBoxLayout,QLabel,QPushButton
from vision.scripts.ssh_stream import tunnel
from vision.scripts.settings import read_config
from .video_stream import LatestDecodedClient
from .ssh_options import ssh_setup
from .transport import ROOT
from .widgets import ClickComboBox


class PreviewLabel(QLabel):
    """Draw a viewfinder only while the image widget holds a status message."""
    def paintEvent(self,event):
        super().paintEvent(event)
        if not self.text() or self.height()<146:
            return
        painter=QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setPen(QPen(QColor('#405673'),2))
        for x,dx in ((16,1),(self.width()-16,-1)):
            for y,dy in ((16,1),(self.height()-16,-1)):
                painter.drawLine(x,y,x+dx*16,y)
                painter.drawLine(x,y,x,y+dy*16)
        painter.setOpacity(.7)
        painter.drawPixmap(self.width()//2-18,self.height()//2-53,self.symbol)

    def __init__(self,text):
        super().__init__(text)
        self.symbol=QIcon(str(ROOT/'ui/assets/camera.svg')).pixmap(36,36)


class VideoTile(QFrame):
    def __init__(self,title):
        super().__init__();self.setMinimumSize(200,150)
        layout=QVBoxLayout(self);layout.setContentsMargins(0,0,0,0);layout.setSpacing(6)
        self.setAccessibleName(title)
        self.image=PreviewLabel('等待真实广角画面');self.image.setAlignment(Qt.AlignCenter)
        self.image.setMinimumSize(180,100);self.image.setStyleSheet('background:#0a0f16;border-radius:4px;color:#bbcadc')
        layout.addWidget(self.image,1)
        self.metric=QLabel('未连接');self.metric.setWordWrap(True);self.metric.setStyleSheet('color:#adbed1;font-size:12px');layout.addWidget(self.metric)
        self.last=0.;self.displayed=0;self.times=deque(maxlen=50);self.frame=None;self.packet=None
        self.first=self.last_display=None;self.ages=deque(maxlen=10000);self.gaps=deque(maxlen=10000)
        self.sha_sequences=set();self.saved_first=False
        self.paint_times=deque(maxlen=120);self.paint_latencies=deque(maxlen=10000)
        self.network_ages=deque(maxlen=10000);self.decode_times=deque(maxlen=10000);self.gui_times=deque(maxlen=10000)
        self.empty_since = None
        self.max_empty_seconds = 0.
        self.box_times = deque(maxlen=120)
        self.painted_key=None;self.boxed_paints=0;self.paint_count=0;self.image.installEventFilter(self)

    def accept(self,packet):
        begin=time.monotonic_ns();image=packet.get('decoded_image')
        if image is None:return False
        if image.isNull() or image.width()!=packet['width'] or image.height()!=packet['height']:return False
        now=time.monotonic()
        if self.last_display:self.gaps.append(now-self.last_display)
        self.last=self.last_display=now;self.first=self.first or now;self.displayed+=1;self.times.append(now)
        self.packet=packet;self.ages.append(packet['age_seconds']+now-packet['received_monotonic'])
        self.frame=QPixmap.fromImage(image)
        self.render_frame()
        self.gui_times.append((time.monotonic_ns()-begin)/1e6);self.decode_times.append(packet.get('decode_ms',0.))
        if packet.get('network_age_ms') is not None:self.network_ages.append(packet['network_age_ms'])
        fps=(len(self.times)-1)/(self.times[-1]-self.times[0]) if len(self.times)>1 else 0
        self.metric.setText('显示 %.1f FPS · 识别 %.1f FPS · 码流龄期约%.0f ms · GPU %.1f ms'%
                            (fps,packet['inference_fps'],self.ages[-1]*1000,packet['gpu_ms']))
        self.metric.setToolTip('软件龄期从 Jetson 接收压缩帧开始；不包含曝光及相机内部编码延迟。')
        return True

    def render_frame(self):
        # Draw in scaled video space; QLabel centres the composite including letterbox.
        pix=self.frame.scaled(self.image.size(),Qt.KeepAspectRatio,Qt.SmoothTransformation)
        boxes=self.packet.get('detections',[])
        if boxes and not pix.isNull():
            painter=QPainter(pix)
            try:
                painter.setPen(QPen(QColor('#43ffae'),2))
                for box in boxes:
                    x,y,r,b=box['bbox_xyxy']
                    if not (0<=x<r<=self.frame.width() and 0<=y<b<=self.frame.height()):continue
                    sx,sy=pix.width()/self.frame.width(),pix.height()/self.frame.height()
                    painter.drawRect(round(x*sx),round(y*sy),round((r-x)*sx),round((b-y)*sy))
                    painter.drawText(round(x*sx),max(14,round(y*sy)-4),
                                     '%s %.2f'%(box['class_name'],box['confidence']))
            finally:painter.end()
        self.image.setPixmap(pix)

    def eventFilter(self,watched,event):
        if watched is self.image and event.type()==QEvent.Paint and self.packet and self.frame is not None:
            key=(self.packet['run_id'],self.packet['sequence'])
            if key!=self.painted_key:
                now=time.monotonic_ns();self.painted_key=key;self.paint_count+=1;self.paint_times.append(now)
                if self.packet.get("detections"):
                    self.boxed_paints += 1
                    self.box_times.append(now)
                    self.empty_since = None
                else:
                    if self.empty_since is None:
                        self.empty_since = now
                    self.max_empty_seconds = max(self.max_empty_seconds, (now-self.empty_since)/1e9)
                self.paint_latencies.append((self.packet['age_seconds']+now/1e9-self.packet['received_monotonic'])*1000)
        return super().eventFilter(watched,event)

    def clear_if_stale(self,error='等待新帧 / 视频重连中'):
        now = time.monotonic()
        if self.frame and self.packet.get('detections') and (
                now > self.packet.get('overlay_until', float('inf')) or
                self.packet['age_seconds'] + now - self.packet['received_monotonic'] > .3):
            self.packet['detections']=[]
            self.render_frame()
        stale=(time.monotonic()-self.last>.75 or self.packet is not None and
            self.packet['age_seconds']+time.monotonic()-self.packet['received_monotonic']>.9)
        if stale and (self.frame is not None or self.image.text()!=error):
            self.empty_since = None
            self.image.clear();self.image.setText(error);self.frame=None;self.metric.setText('无新鲜画面 · 不显示过期帧')

    def resizeEvent(self,event):
        super().resizeEvent(event)
        if self.frame is not None:self.render_frame()

    def report(self):
        live=self.frame is not None and self.packet is not None and time.monotonic()-self.last<.75
        fresh=(live and
            self.packet['age_seconds']+time.monotonic()-self.packet['received_monotonic']<=.3)
        return dict(displayed=self.displayed,display_fps=(self.displayed-1)/(self.last_display-self.first) if self.displayed>1 else 0,
                    fresh=fresh,last_frame_age_seconds=time.monotonic()-self.last if self.last else None,
                    viewer_fps=(len(self.paint_times)-1)*1e9/(self.paint_times[-1]-self.paint_times[0]) if live and len(self.paint_times)>1 else 0,
                    painted_frames=self.paint_count,boxed_frames=self.boxed_paints,
                    max_unboxed_s=self.max_empty_seconds,
                    current_unboxed_s=(self.paint_times[-1]-self.empty_since)/1e9 if self.empty_since else 0.,
                    boxed_fps=sum(t>self.paint_times[0] for t in self.box_times)*1e9/(self.paint_times[-1]-self.paint_times[0])
                    if live and len(self.paint_times)>1 else 0.,
                    boxed_frame_ratio=self.boxed_paints/self.paint_count if self.paint_count else 0.,
                    decode_ms_mean=float(np.mean(self.decode_times)) if self.decode_times else None,
                    gui_ms_mean=float(np.mean(self.gui_times)) if self.gui_times else None,
                    network_age_ms_mean=float(np.mean(self.network_ages)) if self.network_ages else None,
                    software_latency_ms={k:float(f(self.paint_latencies)) if self.paint_latencies else None for k,f in
                        [('mean',np.mean),('p95',lambda x:np.percentile(x,95)),('p99',lambda x:np.percentile(x,99))]},
                    frame_age_upper_bound_ms_p50=float(np.percentile(self.ages,50)*1000) if self.ages else None,
                    frame_age_upper_bound_ms_p95=float(np.percentile(self.ages,95)*1000) if self.ages else None,
                    frame_age_upper_bound_ms_max=max(self.ages)*1000 if self.ages else None,
                    max_display_gap_seconds=max(self.gaps) if self.gaps else None)


class VisionPanel(QFrame):
    connected=pyqtSignal(object)
    failed=pyqtSignal(str)
    managed=pyqtSignal(str)
    connection_failed=pyqtSignal(object)
    def __init__(self,robot,key,demo=False,parent=None):
        super().__init__(parent);self.setObjectName('panel')
        self.robot,self.key,self.demo=robot,key,demo
        self.clients={};self.ssh=None;self.connecting=False;self.generation=0;self.closed=False
        self.last_error='';self.manage_busy=False
        self.want_stream=False;self.retry_due=None;self.retry_delay=2.;self.want_ai=True
        self.last_health_attempt=time.monotonic()
        layout=QVBoxLayout(self);layout.setContentsMargins(10,8,10,8);layout.setSpacing(6)
        header=QHBoxLayout()
        symbol=QLabel();symbol.setPixmap(QIcon(str(ROOT/'ui/assets/camera.svg')).pixmap(24,24))
        header.addWidget(symbol)
        title=QLabel('广角识别');title.setObjectName('section');header.addWidget(title)
        header.addStretch()
        engine=QLabel('Jetson   /   YOLO11n');engine.setObjectName('muted')
        header.addWidget(engine);layout.addLayout(header)
        controls=QHBoxLayout();controls.setSpacing(5)
        self.rates=[5,10,15,20,25,30]
        self.fps=ClickComboBox();self.fps.addItems(['%d FPS'%v for v in self.rates]);self.fps.setCurrentIndex(5)
        self.fps.setToolTip('Jetson 目标识别帧率；实际帧率取决于设备负载');controls.addWidget(self.fps)
        self.start_button=QPushButton('启动识别');self.start_button.clicked.connect(lambda:self.manage('ensure'));controls.addWidget(self.start_button)
        self.stop_button=QPushButton('停止识别');self.stop_button.clicked.connect(lambda:self.manage('stop'));controls.addWidget(self.stop_button)
        self.connect_button=QPushButton('连接画面');self.connect_button.clicked.connect(lambda:self.connect_streams());controls.addWidget(self.connect_button)
        layout.addLayout(controls)
        self.annotated=VideoTile('Jetson · YOLO11n 识别画面');layout.addWidget(self.annotated,1)
        self.status=QLabel('未连接');self.status.setWordWrap(True);layout.addWidget(self.status)
        self.connected.connect(self.ready);self.failed.connect(self.error);self.managed.connect(self.management_done)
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
        self.status.setText('连接独立广角视频…');self.connect_button.setEnabled(False)
        robot,key=self.robot(),self.key()
        def run():
            try:
                options,env=ssh_setup(robot,key)
                # Connect video before requesting any TensorRT initialization.
                check=subprocess.run(['ssh','-T']+options+[robot,
                    'bash /home/ysc/lite3_vision/deployment/vision.sh relay'],
                    stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                    env=env,start_new_session=True,timeout=150)
                if check.returncode:raise RuntimeError(check.stdout.decode(errors='replace')[-1200:])
                if self.closed or generation!=self.generation:return
                cfg=read_config()
                port,process=tunnel(robot,None,cfg['relay_port'],ssh_options=options,env=env,results_port=cfg['http_port'])
                if self.closed or generation!=self.generation:
                    process.terminate();process.wait(timeout=3)
                    if process.stderr:process.stderr.close()
                    return
                self.connected.emit((generation,port,process))
            except Exception as error:self.connection_failed.emit((generation,str(error)))
        threading.Thread(target=run,name='vision-ssh-connect',daemon=True).start()

    def ready(self,value):
        generation,port,process=value
        if self.closed or generation!=self.generation:
            process.terminate();return
        self.ssh=process;self.connecting=False;self.connect_button.setEnabled(True)
        self.retry_due=None;self.retry_delay=2.
        self.last_health_attempt=time.monotonic()
        self.clients['annotated']=LatestDecodedClient(*port)
        self.clients['annotated'].start()
        self.status.setText('画面已连接 · 等待实时码流')
        if self.want_ai:self.manage('ensure')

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

    def manage(self,operation):
        if self.demo or self.manage_busy or self.closed:return
        if operation=='stop':
            self.want_ai=False
        elif operation=='ensure':self.want_ai=True
        self.manage_busy=True;self.start_button.setEnabled(False);self.stop_button.setEnabled(False)
        robot,key=self.robot(),self.key();fps=self.rates[self.fps.currentIndex()]
        self.status.setText('正在启动识别…' if operation=='ensure' else '正在停止识别…' if operation=='stop' else '正在调整识别帧率…')
        def run():
            try:
                options,env=ssh_setup(robot,key)
                remote='bash /home/ysc/lite3_vision/deployment/vision.sh '+operation
                if operation in ('ensure','set-fps'):remote+=' --fps '+str(fps)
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
        if operation=='stop':self.status.setText('识别已停止 · 视频继续播放')
        if operation=='ensure':self.connect_streams()

    def tick(self):
        if self.ssh is not None and self.ssh.poll() is not None:
            self.disconnect_streams();self.schedule_retry()
        if self.retry_due is not None and time.monotonic()>=self.retry_due and not self.connecting:
            self.connect_streams()
        client=self.clients.get('annotated')
        if self.want_stream and client and not self.manage_busy and time.monotonic()-self.last_health_attempt>15:
            self.last_health_attempt=time.monotonic()
            if time.monotonic()-self.annotated.last>5:self.manage('relay')
            elif self.want_ai and time.monotonic()-client.last_event>10:self.manage('ensure')
        packet=client.take_latest() if client else None
        if packet is not None:
            if not self.want_ai:packet.update(detections=[],inference_fps=0.,gpu_ms=0.)
            self.annotated.accept(packet)
        else:self.annotated.clear_if_stale('离线演示 · 摄像头未连接' if self.demo else '等待真实识别画面 / 断流重连中')
        if self.clients and not self.manage_busy:
            live=time.monotonic()-self.annotated.last<.75 and self.annotated.frame is not None
            ai=bool(live and self.want_ai and time.monotonic()-client.last_ai<1)
            self.status.setText(('● 广角直播 · '+('识别中' if ai else '暂无匹配识别结果' if self.want_ai else '识别已停止'))
                                if live else '等待广角码流 · '+str(client.video_error)[:52])

    def disconnect_streams(self):
        for client in self.clients.values():client.close()
        self.clients={}
        if self.ssh is not None:
            process,self.ssh=self.ssh,None
            process.terminate()
            def reap():
                try:process.wait(timeout=2)
                except subprocess.TimeoutExpired:process.kill();process.wait(timeout=2)
                if process.stderr:process.stderr.close()
            threading.Thread(target=reap,daemon=True).start()

    def shutdown(self):
        self.closed=True;self.want_stream=False;self.retry_due=None
        self.generation+=1;self.timer.stop();self.performance_timer.stop();self.disconnect_streams()

    def log_performance(self):
        if not self.clients:return
        row=dict(timestamp_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),**self.report(drain=True))
        try:
            self.performance_log.parent.mkdir(exist_ok=True)
            with self.performance_log.open('a') as stream:stream.write(json.dumps(row,ensure_ascii=False)+'\n')
        except OSError:pass

    def report(self, drain=False):
        return {'annotated':self.annotated.report(),
                'clients':{kind:dict(received=c.received,stale=c.stale,duplicates=c.duplicates,errors=c.errors) for kind,c in self.clients.items()},
                'overlay':{kind:c.overlay_report(drain) for kind,c in self.clients.items()},
                'recent_errors':{kind:list(c.error_samples)[-5:] for kind,c in self.clients.items()},
                'clock_sync':{kind:c.clock_sync for kind,c in self.clients.items()},
                'dropped_frames':{kind:dict(receive_pending=c.dropped_pending,decode_pending=getattr(c,'dropped_decoded',0)) for kind,c in self.clients.items()},
                'camera_source':'RTSP/H264 relay','inference_location':'Jetson','navigation_control_used':False}
