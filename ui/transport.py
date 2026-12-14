"""异步 SSH，连接仅加载独立的内存适配器，不启动原厂业务。"""
from pathlib import Path
import uuid
import numpy as np
from PyQt5.QtCore import QObject,QProcess,QProcessEnvironment,QTimer,pyqtSignal
from .backend.factory_console_model import Decoder,encode_frame,bootstrap_command,validate_robot
from .backend.console_cloud import encode_cloud

ROOT=Path(__file__).resolve().parents[1]


class SSHLink(QObject):
    packet=pyqtSignal(dict)
    lost=pyqtSignal(str)
    diagnostic=pyqtSignal(str)

    def __init__(self,parent=None):
        super().__init__(parent)
        self.process=None;self.decoder=Decoder();self.epoch=None;self.token=None;self.error=''
        self.heartbeat=QTimer(self);self.heartbeat.setInterval(2000);self.heartbeat.timeout.connect(self.ping)
        self.deadline=QTimer(self);self.deadline.setSingleShot(True);self.deadline.setInterval(60000)
        self.deadline.timeout.connect(lambda:self.fail('SSH 握手超时；请检查认证和机器狗连接'))

    def connect_robot(self,robot,key=''):
        validate_robot(robot)
        if self.process is not None:raise ValueError('连接正在进行或已连接，请先断开')
        ssh=['ssh','-T','-F','/dev/null','-o','StrictHostKeyChecking=yes',
             '-o','UserKnownHostsFile='+str(ROOT/'recovery/known_hosts'),'-o','ConnectTimeout=8',
             '-o','ServerAliveInterval=3','-o','ServerAliveCountMax=2','-o','NumberOfPasswordPrompts=1']
        env=QProcessEnvironment.systemEnvironment()
        if key:
            if not Path(key).expanduser().is_file():raise ValueError('私钥路径不存在')
            ssh+=['-o','BatchMode=yes','-o','IdentitiesOnly=yes','-i',str(Path(key).expanduser())]
        elif (ROOT/'recovery/private/ssh_password').is_file():
            env.insert('SSH_ASKPASS',str(ROOT/'scripts/ssh_askpass.py'))
            env.insert('SSH_ASKPASS_REQUIRE','force');env.insert('LITE3_SSH_ASKPASS','1')
            env.insert('DISPLAY',env.value('DISPLAY') or ':0')
            ssh+=['-o','PubkeyAuthentication=no','-o','PreferredAuthentications=password']
        else:ssh+=['-o','BatchMode=yes']
        ssh += [robot,bootstrap_command(ROOT/'ui/backend',robot)]
        self.decoder=Decoder();self.error='';self.epoch=None
        self.process=QProcess(self);self.process.setProcessEnvironment(env)
        self.process.readyReadStandardOutput.connect(self.read)
        self.process.readyReadStandardError.connect(self.read_error)
        self.process.finished.connect(self.finished)
        self.process.errorOccurred.connect(lambda e:self.fail('SSH 进程无法启动') if e==QProcess.FailedToStart else None)
        self.process.start('setsid',ssh)
        self.deadline.start()

    def read(self):
        if self.process is None:return
        try:
            for packet in self.decoder.feed(bytes(self.process.readAllStandardOutput())):
                if packet.get('type')=='hello':
                    if packet.get('console_version')!=2:raise ValueError('需要 v2 内存适配器')
                    self.epoch=packet['epoch'];self.deadline.stop();self.heartbeat.start()
                if packet.get('type')=='state':self.token=packet.get('token')
                self.packet.emit(packet)
        except (ValueError,KeyError) as error:self.fail('数据协议异常：'+str(error))

    def read_error(self):
        if self.process is not None:
            self.error=(self.error+bytes(self.process.readAllStandardError()).decode(errors='replace'))[-4000:]

    def send(self,packet):
        if not self.process or self.process.state()!=QProcess.Running:raise ValueError('SSH 未连接')
        if self.process.bytesToWrite()>2*1024*1024:raise ValueError('SSH 请求队列拥塞')
        self.process.write(encode_frame(packet))

    def ping(self):
        if self.epoch:
            try:self.send(dict(op='ping',id=uuid.uuid4().hex,epoch=self.epoch,token=self.token,keepalive=True))
            except ValueError as error:self.fail(str(error))

    def fail(self,message):
        self.error=message
        if self.process and self.process.state()==QProcess.NotRunning:self.finished()
        else:self.close()

    def close(self):
        self.heartbeat.stop();self.deadline.stop()
        if self.process:
            self.process.closeWriteChannel()
            self.process.terminate()  # 只关闭本地 SSH，原厂任务不随连接退出。
            process=self.process
            QTimer.singleShot(1000,lambda:self.kill_local(process))

    def kill_local(self,process):
        if self.process is process and process.state()!=QProcess.NotRunning:process.kill()

    def finished(self,*unused):
        self.heartbeat.stop();self.deadline.stop()
        old=self.process;self.process=None;self.epoch=None
        if old:old.deleteLater()
        self.lost.emit(self.error.strip() or 'SSH 已断开；机载任务状态请现场确认')


class DemoLink(QObject):
    packet=pyqtSignal(dict);lost=pyqtSignal(str);diagnostic=pyqtSignal(str)
    def __init__(self,parent=None):
        super().__init__(parent);self.epoch='demo-only';self.local_map=None;self.name='';self.phase=0
        self.timer=QTimer(self);self.timer.setInterval(200);self.timer.timeout.connect(self.tick)

    def connect_robot(self,*unused):
        self.packet.emit(dict(type='hello',epoch=self.epoch,protocol=1,console_version=2,maps=[]))
        self.timer.start();self.tick()

    def send(self,packet):
        if packet['op']=='select_map':self.name=packet['map_name']
        elif packet['op'] not in ['verify_map','ping','refresh_mapping']:
            raise ValueError('演示模式不发送机器人指令')
        QTimer.singleShot(0,lambda:self.packet.emit(dict(type='reply',epoch=self.epoch,id=packet['id'],ok=True,message='演示数据，未连接机器狗')))

    def tick(self):
        if not self.local_map:return
        d=self.local_map['descriptor'];self.phase+=.05
        grid=np.asarray(self.local_map['data']).reshape(d['height'],d['width'])
        ys,xs=np.where(grid==100);stride=max(1,len(xs)//3000);xs=xs[::stride];ys=ys[::stride]
        xyz=np.column_stack([d['position'][0]+xs*d['resolution'],d['position'][1]+ys*d['resolution'],
                             .6+.5*np.sin(xs*.1+self.phase)]).astype('<f4')
        pose=dict(x=d['position'][0]+d['width']*d['resolution']*.48,
                  y=d['position'][1]+d['height']*d['resolution']*.4,yaw=1.2)
        self.packet.emit(dict(type='state',epoch=self.epoch,token='demo',map_matches=True,map_files_verified=True,
            selected_map=self.name,pose=pose,active_goal=False,task_running=False,action_ready=True,factory_runtime=True,
            time_synchronized=True,battery_percent=None,path=[],goal=None,mapping_inputs={'lidar':True,'imu':True},
            mapping={'start_supported':False},cloud_status={}))
        for kind in ['navigation','mapping']:
            self.packet.emit(dict(type='cloud',epoch=self.epoch,kind=kind,topic='/aligned_points' if kind=='navigation' else '/cloud_registered',
                frame='map' if kind=='navigation' else 'camera_init',count=len(xyz),xyz=encode_cloud(xyz),stamp_ns=self.phase*1e9))
        # Explicit offline demo only; production data comes exclusively from /path.
        waypoints=np.array([[.25,.2,0],[.25,.65,0],[.55,.65,0],[.55,.4,0],[.7,.4,0]],dtype='<f4')
        waypoints[:,0]=d['position'][0]+waypoints[:,0]*d['width']*d['resolution']
        waypoints[:,1]=d['position'][1]+waypoints[:,1]*d['height']*d['resolution']
        x,y,z=map(float,waypoints[-1])
        self.packet.emit(dict(type='mapping_trace',epoch=self.epoch,topic='/path',frame='camera_init',
            session_id='demo-only',count=len(waypoints),xyz=encode_cloud(waypoints),stamp_ns=int(self.phase*1e9),
            pose=dict(x=x,y=y,z=z,yaw=0.)))

    def close(self):
        self.timer.stop();self.lost.emit('演示结束')
