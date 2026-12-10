"""复用原有最新 JPEG 客户端；同一 SSH 隧道接收广角原始/识别画面。"""
from collections import deque
import json
import http.client
import os
from pathlib import Path
import subprocess
import threading
import time
import numpy as np
from PyQt5.QtCore import Qt,QTimer,pyqtSignal
from PyQt5.QtGui import QImage,QPixmap
from PyQt5.QtWidgets import QFrame,QVBoxLayout,QHBoxLayout,QLabel,QPushButton,QComboBox
from vision.scripts.preview_client import SnapshotClient,tunnel
from .backend.factory_console_model import validate_robot
from .transport import ROOT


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
        self.metric=QLabel('未连接');self.metric.setStyleSheet('color:#89a4b6;font-size:10px');layout.addWidget(self.metric)
        self.last=0.;self.displayed=0;self.times=deque(maxlen=50);self.frame=None;self.packet=None
        self.first=self.last_display=None;self.ages=deque(maxlen=10000);self.gaps=deque(maxlen=10000)
        self.sha_sequences=set();self.saved_first=False

    def accept(self,packet):
        image=QImage.fromData(packet['jpeg'],'JPG')
        if image.isNull() or image.width()!=packet['width'] or image.height()!=packet['height']:return False
        now=time.monotonic()
        if self.last_display:self.gaps.append(now-self.last_display)
        self.last=self.last_display=now;self.first=self.first or now;self.displayed+=1;self.times.append(now)
        self.packet=packet;self.ages.append(packet['age_seconds']+now-packet['received_monotonic'])
        self.frame=QPixmap.fromImage(image)
        self.image.setPixmap(self.frame.scaled(self.image.size(),Qt.KeepAspectRatio,Qt.SmoothTransformation))
        fps=(len(self.times)-1)/(self.times[-1]-self.times[0]) if len(self.times)>1 else 0
        self.metric.setText('显示 %.1f FPS · 识别 %.1f FPS · 接收龄期≤%.0f ms · GPU %.1f ms'%
                            (fps,packet['inference_fps'],self.ages[-1]*1000,packet['gpu_ms']))
        return True

    def clear_if_stale(self,error='等待新帧 / 视频重连中'):
        if time.monotonic()-self.last>1:
            self.image.clear();self.image.setText(error);self.frame=None;self.metric.setText('无新鲜画面 · 不显示过期帧')

    def resizeEvent(self,event):
        super().resizeEvent(event)
        if self.frame is not None:self.image.setPixmap(self.frame.scaled(self.image.size(),Qt.KeepAspectRatio,Qt.SmoothTransformation))

    def report(self):
        return dict(displayed=self.displayed,display_fps=(self.displayed-1)/(self.last_display-self.first) if self.displayed>1 else 0,
                    frame_age_upper_bound_ms_p50=float(np.percentile(self.ages,50)*1000) if self.ages else None,
                    frame_age_upper_bound_ms_p95=float(np.percentile(self.ages,95)*1000) if self.ages else None,
                    frame_age_upper_bound_ms_max=max(self.ages)*1000 if self.ages else None,
                    max_display_gap_seconds=max(self.gaps) if self.gaps else None)


class VisionPanel(QFrame):
    connected=pyqtSignal(object)
    failed=pyqtSignal(str)
    managed=pyqtSignal(str)
    configured=pyqtSignal(object)
    def __init__(self,robot,key,demo=False,parent=None):
        super().__init__(parent);self.setObjectName('panel')
        self.robot,self.key,self.demo=robot,key,demo
        self.clients={};self.ssh=None;self.connecting=False;self.generation=0;self.closed=False
        self.last_error='';self.manage_busy=False
        layout=QVBoxLayout(self);layout.setContentsMargins(8,7,8,5);layout.setSpacing(3)
        header=QHBoxLayout();header.addWidget(QLabel('原厂广角视频'));self.status=QLabel('未连接');header.addWidget(self.status);header.addStretch()
        self.fps=QComboBox();self.fps.addItems(['5 FPS','10 FPS','15 FPS','20 FPS']);header.addWidget(self.fps)
        self.start_button=QPushButton('启动识别');self.start_button.clicked.connect(lambda:self.manage('ensure'));header.addWidget(self.start_button)
        self.stop_button=QPushButton('停止视觉');self.stop_button.clicked.connect(lambda:self.manage('stop'));header.addWidget(self.stop_button)
        self.connect_button=QPushButton('连接画面');self.connect_button.clicked.connect(self.connect_streams);header.addWidget(self.connect_button)
        layout.addLayout(header)
        images=QHBoxLayout();images.setSpacing(8)
        self.raw=VideoTile('广角摄像头 · 原始画面');self.annotated=VideoTile('Jetson · YOLO11n 识别画面')
        images.addWidget(self.raw);images.addWidget(self.annotated);layout.addLayout(images,1)
        self.connected.connect(self.ready);self.failed.connect(self.error);self.managed.connect(self.management_done)
        self.configured.connect(self.apply_server_rate)
        self.timer=QTimer(self);self.timer.setInterval(33);self.timer.timeout.connect(self.tick);self.timer.start()
        self.fps.currentIndexChanged.connect(lambda:self.manage('set-fps') if self.clients else None)
        if demo:
            for w in [self.start_button,self.stop_button,self.connect_button,self.fps]:w.setEnabled(False)
            self.status.setText('演示模式不连接摄像头')

    def connect_streams(self):
        if self.demo or self.connecting or self.closed:return
        if self.clients and self.ssh is not None and self.ssh.poll() is None:return
        self.generation+=1;generation=self.generation;self.connecting=True
        self.status.setText('连接广角视频…');self.connect_button.setEnabled(False)
        robot,key=self.robot(),self.key()
        def run():
            try:
                options,env=ssh_setup(robot,key)
                port,process=tunnel(robot,None,8765,ssh_options=options,env=env)
                if self.closed:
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
            except Exception as error:self.failed.emit(str(error))
        threading.Thread(target=run,name='vision-ssh-connect',daemon=True).start()

    def ready(self,value):
        generation,port,process=value
        if self.closed or generation!=self.generation:
            process.terminate();return
        self.ssh=process;self.connecting=False;self.connect_button.setEnabled(True)
        for kind in ['raw','annotated']:
            self.clients[kind]=SnapshotClient(port,poll_fps=30,stream=kind)
            self.clients[kind].start()
        self.status.setText('画面已连接 · 单路采集')

    def error(self,message):
        self.connecting=False;self.connect_button.setEnabled(True)
        self.last_error=message;self.status.setText('视频未就绪：'+message[:70])
        self.status.setToolTip(message)

    def apply_server_rate(self,value):
        generation,rate=value
        if generation==self.generation and not self.manage_busy and rate in [5,10,15,20]:
            self.fps.blockSignals(True);self.fps.setCurrentIndex([5,10,15,20].index(rate));self.fps.blockSignals(False)

    def manage(self,operation):
        if self.demo or self.manage_busy or self.closed:return
        self.manage_busy=True;self.start_button.setEnabled(False);self.stop_button.setEnabled(False)
        robot,key=self.robot(),self.key();fps=[5,10,15,20][self.fps.currentIndex()]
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
        self.manage_busy=False;self.start_button.setEnabled(True);self.stop_button.setEnabled(True)
        operation,_,detail=message.partition('\n')
        self.status.setText('识别已停止' if operation=='stop' else '识别运行中' if operation!='error' else '视觉操作失败')
        self.status.setToolTip(detail)
        if operation=='ensure':self.connect_streams()

    def tick(self):
        if self.ssh is not None and self.ssh.poll() is not None:
            self.disconnect_streams();self.status.setText('视频 SSH 断开 · 点击连接画面重连')
        for kind,tile in [('raw',self.raw),('annotated',self.annotated)]:
            client=self.clients.get(kind)
            packet=client.take_latest() if client else None
            if packet is not None:tile.accept(packet)
            else:tile.clear_if_stale('等待真实广角画面 / 断流重连中')
        if self.clients and not self.manage_busy:
            fresh=time.monotonic()-self.annotated.last<1 and time.monotonic()-self.raw.last<1
            self.status.setText('● 广角与识别实时更新' if fresh else '等待新鲜视频 · 识别未启动或摄像头断流')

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
        self.closed=True;self.generation+=1;self.timer.stop();self.disconnect_streams()

    def report(self):
        return {'raw':self.raw.report(),'annotated':self.annotated.report(),
                'clients':{kind:dict(received=c.received,stale=c.stale,duplicates=c.duplicates,errors=c.errors) for kind,c in self.clients.items()},
                'camera_source':'rtsp://192.168.1.120:8554/test','inference_location':'Jetson','navigation_control_used':False}
