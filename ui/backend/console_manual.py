"""Explicit UI teleoperation through factory /cmd_vel; no UDP or mode commands.

The guardian is a separate process: loss of the SSH adapter closes its input,
which emits zero and exits. No publisher is created until explicit takeover.
"""
import collections
import json
import math
import os
from pathlib import Path
import select
import subprocess
import sys
import time
import uuid
import threading
from functools import wraps

LINEAR_SPEED = .5
LATERAL_SPEED = .5
ANGULAR_SPEED = 1.0
SPEED_STEP = .05
MIN_LINEAR_SPEED = .05
LEASE_SECONDS = .35


def synchronized(method):
    @wraps(method)
    def call(self,*args,**kwargs):
        with self.lock:return method(self,*args,**kwargs)
    return call


class ManualWorker:
    """One latest drive, separate from blocking ROS discovery/maintenance."""
    def __init__(self,supervisor,handle,emit,failed,stopping):
        self.supervisor,self.handle,self.emit,self.failed,self.stopping=supervisor,handle,emit,failed,stopping
        self.condition=threading.Condition();self.latest=None;self.disable=None;self.overwritten=0

    def submit(self,command):
        with self.condition:
            if command.get('op')=='manual_disable':
                # Releasing preempts any pending movement.
                self.latest=None;self.disable=command
            elif self.disable is None:
                self.overwritten+=self.latest is not None;self.latest=command
            self.condition.notify()

    def run(self):
        while not self.stopping.is_set():
            with self.condition:
                if self.latest is None and self.disable is None:self.condition.wait(.02)
                command=self.disable or self.latest;self.disable=self.latest=None
            if self.stopping.is_set():break
            if command:
                try:self.handle(command)
                except Exception as error:self.failed(command,error)
            try:
                event=self.supervisor.poll()
                if event:self.emit(event)
            except Exception as error:
                self.supervisor.stop('手动控制维护异常：'+str(error))


def velocity(x, y, yaw):
    if isinstance(x, bool) or isinstance(y, bool) or isinstance(yaw, bool):raise ValueError('速度格式无效')
    x, y, yaw = float(x), float(y), float(yaw)
    if (not math.isfinite(x+y+yaw) or abs(x)>LINEAR_SPEED
            or abs(y)>LATERAL_SPEED or abs(yaw)>ANGULAR_SPEED):
        raise ValueError('手动速度超过固定低速范围')
    return x, y, yaw


class ManualLease:
    def __init__(self, clock=time.monotonic):
        self.clock=clock;self.deadline=-1.;self.value=(0.,0.,0.)

    def update(self, x, y, yaw, deadline):
        value=velocity(x,y,yaw);now=self.clock()
        if not math.isfinite(deadline) or not now<deadline<=now+LEASE_SECONDS+.01:
            raise ValueError('手动指令已过期')
        self.value=value;self.deadline=deadline

    def current(self):
        return self.value if self.clock()<self.deadline else (0.,0.,0.)


class ManualSupervisor:
    def __init__(self, clock=time.monotonic, emergency_zero=None,log_dir=None):
        self.lock=threading.RLock();self.log_dir=Path(log_dir) if log_dir else None
        self.log=None;self.stderr_log=None;self.log_path='';self.accepted=0;self.last_drive=None
        self.last_metrics=-1e9;self.max_gap=0.;self.max_token_age=0.;self.max_poll_gap=0.;self.last_poll=None
        self.clock=clock;self.child=None;self.phase='disabled';self.reason='未启用人工接管'
        self.emergency_zero=emergency_zero;self.fault_until=0.
        self.last_emergency_zero=-1e9
        self.arm_id='';self.sequence=-1;self.nonces=collections.deque(maxlen=8)
        self.generation=0
        self.buffer=bytearray();self.last_challenge=-1e9;self.started=0.

    @property
    @synchronized
    def busy(self):return self.child is not None or self.phase=='fault_stopping'

    def audit(self,event,**fields):
        if self.log:
            self.log.write(json.dumps(dict(event=event,monotonic=self.clock(),wall_time=time.time(),**fields),ensure_ascii=False)+'\n')
            self.log.flush()

    @synchronized
    def ticket(self):
        return self.generation

    @synchronized
    def start(self,ticket=None):
        if ticket is not None and ticket!=self.generation:raise ValueError('接管申请已经取消，请重新点击接管')
        if self.busy:raise ValueError('人工接管已在运行或正在退出')
        if self.log_dir:
            self.log_dir.mkdir(parents=True,exist_ok=True,mode=0o700)
            stem=time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8]
            if self.log:self.log.close()
            self.log_path=str(self.log_dir/(stem+'.jsonl'))
            self.log=os.fdopen(os.open(self.log_path,os.O_CREAT|os.O_EXCL|os.O_WRONLY,0o600),'w')
            stderr_path=self.log_dir/(stem+'.stderr.log')
            self.stderr_log=os.fdopen(os.open(str(stderr_path),os.O_CREAT|os.O_EXCL|os.O_WRONLY,0o600),'wb')
        module=sys.modules[__name__]
        source=module.__source__ if hasattr(module,'__source__') else Path(__file__).read_text()
        try:
            self.child=subprocess.Popen([sys.executable,'-u','-c',source,'--guard'],
                stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.stderr_log or subprocess.DEVNULL,
                start_new_session=True,env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'))
        finally:
            if self.stderr_log:self.stderr_log.close();self.stderr_log=None
        os.set_blocking(self.child.stdin.fileno(),False)
        os.set_blocking(self.child.stdout.fileno(),False)
        self.phase='starting';self.reason='等待独立手动控制看门狗';self.started=self.clock()
        self.arm_id=uuid.uuid4().hex;self.sequence=-1;self.nonces.clear();self.buffer.clear()
        self.accepted=0;self.last_drive=None;self.last_poll=None;self.last_metrics=-1e9
        self.max_gap=self.max_token_age=self.max_poll_gap=0.
        self.audit('start',pid=self.child.pid,lease_seconds=LEASE_SECONDS)

    def _write(self, value):
        if not self.child:raise ValueError('手动控制未启动')
        data=(json.dumps(value,allow_nan=False)+'\n').encode()
        try:
            if os.write(self.child.stdin.fileno(),data)!=len(data):raise OSError('partial write')
        except (OSError,ValueError):
            self.stop('手动控制通道拥塞或断开');raise ValueError('手动控制通道不可用')

    @synchronized
    def drive(self, command):
        now=self.clock()
        if self.phase!='armed' or command.get('arm_id')!=self.arm_id:
            raise ValueError('人工接管会话未就绪')
        issued=next((t for token,t in self.nonces if token==command.get('manual_token')),None)
        seq=command.get('sequence')
        if (issued is None or now-issued>=LEASE_SECONDS or type(seq) is not int or seq<=self.sequence):
            self.audit('drive_rejected',reason='stale_token_or_sequence',
                       token_age_ms=None if issued is None else round((now-issued)*1000,2))
            raise ValueError('手动指令令牌或序号已过期')
        x,y,yaw=velocity(command.get('x'),command.get('y',0.),command.get('yaw'));self.sequence=seq
        self._write(dict(op='drive',x=x,y=y,yaw=yaw,deadline=min(now+LEASE_SECONDS,issued+LEASE_SECONDS)))
        self.accepted+=1;self.max_token_age=max(self.max_token_age,now-issued)
        if self.last_drive is not None:self.max_gap=max(self.max_gap,now-self.last_drive)
        self.last_drive=now
        if now-self.last_metrics>=1:
            self.audit('heartbeat',accepted=self.accepted,max_token_age_ms=round(self.max_token_age*1000,2),
                       max_drive_gap_ms=round(self.max_gap*1000,2),max_poll_gap_ms=round(self.max_poll_gap*1000,2))
            self.last_metrics=now

    @synchronized
    def stop(self, reason='已释放人工接管'):
        self.generation+=1
        if self.phase not in ('disabled','releasing'):self.audit('stop_requested',reason=reason)
        self.reason=reason
        if self.child:
            self.phase='releasing';self.nonces.clear()
            # EOF is the stop signal. It also works if this entire adapter dies.
            try:self.child.stdin.close()
            except OSError:pass
        elif self.phase!='fault_stopping':self.phase='disabled'

    @synchronized
    def snapshot(self):
        return dict(phase=self.phase,reason=self.reason,arm_id=self.arm_id,
                    linear_speed=LINEAR_SPEED,lateral_speed=LATERAL_SPEED,angular_speed=ANGULAR_SPEED,
                    lease_seconds=LEASE_SECONDS,log_path=self.log_path)

    @synchronized
    def poll(self):
        now=self.clock()
        if self.last_poll is not None:self.max_poll_gap=max(self.max_poll_gap,now-self.last_poll)
        self.last_poll=now
        if self.phase=='fault_stopping':
            if self.emergency_zero and self.clock()-self.last_emergency_zero>=.05:
                self.emergency_zero();self.last_emergency_zero=self.clock()
            if self.clock()>=self.fault_until:
                self.phase='disabled';self.reason='看门狗异常退出，已补发零速度；请现场确认停止'
                return dict(type='manual_event',**self.snapshot())
            return None
        if not self.child:return None
        try:
            if select.select([self.child.stdout],[],[],0)[0]:
                data=os.read(self.child.stdout.fileno(),4096);self.buffer.extend(data)
                if len(self.buffer)>8192:raise ValueError('控制看门狗响应过长')
                while b'\n' in self.buffer:
                    raw,_,rest=self.buffer.partition(b'\n');self.buffer=bytearray(rest)
                    value=json.loads(raw)
                    if value.get('event')=='ready' and self.phase=='starting':
                        self.audit('ready',startup_ms=round((self.clock()-self.started)*1000,2))
                        self.phase='armed';self.reason='低速键盘接管已启用；需按住空格'
                        self.last_challenge=-1e9
                    elif value.get('event')=='exit':
                        guard_reason=value.get('reason','手动控制已结束')
                        self.audit('guard_exit',reason=guard_reason)
                        if self.phase!='releasing':self.reason=guard_reason
        except (OSError,ValueError):self.stop('控制看门狗通信异常')
        code=self.child.poll()
        if code is not None:
            self.audit('process_exit',returncode=code,reason=self.reason,accepted=self.accepted,
                       max_drive_gap_ms=round(self.max_gap*1000,2),max_poll_gap_ms=round(self.max_poll_gap*1000,2))
            self.child.stdin.close();self.child.stdout.close();self.child=None
            self.phase='disabled' if code==0 else 'fault_stopping';self.nonces.clear()
            if code!=0:
                self.reason='手动看门狗异常退出，正在补发零速度';self.fault_until=self.clock()+.5
                if self.emergency_zero:self.emergency_zero();self.last_emergency_zero=self.clock()
            return dict(type='manual_event',**self.snapshot())
        if self.phase=='starting' and self.clock()-self.started>10:self.stop('手动控制启动超时')
        if self.phase=='armed' and self.clock()-self.last_challenge>=.1:
            self.last_challenge=self.clock();token=uuid.uuid4().hex;self.nonces.append((token,self.last_challenge))
            return dict(type='manual_event',manual_token=token,**self.snapshot())
        return None

    @synchronized
    def close(self):
        was_busy=self.busy
        self.stop('界面控制连接已结束')
        if self.child:
            try:self.child.wait(timeout=3)
            except subprocess.TimeoutExpired:pass  # Never kill the zero-output guardian.
        if was_busy and self.emergency_zero:
            for _ in range(6):self.emergency_zero();time.sleep(.05)
        if self.log:self.log.close();self.log=None


def guard_main():
    import fcntl
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    test_topic=os.environ.get('LITE3_MANUAL_TEST_TOPIC')
    if test_topic and (int(os.environ.get('ROS_DOMAIN_ID','0'))<90 or not test_topic.startswith('/lite3_test/')):
        raise ValueError('模拟手动控制必须隔离 ROS_DOMAIN_ID 和话题')
    lock_path=Path(os.environ.get('LITE3_MANUAL_TEST_LOCK','/home/ysc/lite3_patrol_project/console_v2/results/.manual_guard.lock')
                   if test_topic else '/home/ysc/lite3_patrol_project/console_v2/results/.manual_guard.lock')
    lock_path.parent.mkdir(parents=True,exist_ok=True)
    lock=lock_path.open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    os.environ['RCUTILS_LOGGING_USE_STDOUT']='0'
    rclpy.init(args=[]);node=rclpy.create_node('lite3_ui_manual_guard')
    publisher=node.create_publisher(Twist,test_topic or '/cmd_vel',
        QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE))
    lease=ManualLease();buffer=bytearray();started=time.monotonic();published=False;stopping=False
    last_publish=-1e9;zero_until=None;reason='没有收到有效手动指令'
    print(json.dumps(dict(event='ready')),flush=True)
    try:
        while rclpy.ok():
            now=time.monotonic()
            if select.select([sys.stdin.buffer],[],[],.02)[0]:
                data=os.read(sys.stdin.fileno(),4096)
                if not data and not stopping:stopping=True;reason='控制连接断开，已归零'
                buffer.extend(data)
                if len(buffer)>8192 and not stopping:stopping=True;reason='控制通道拥塞，已归零'
                while not stopping and b'\n' in buffer:
                    raw,_,rest=buffer.partition(b'\n');buffer=bytearray(rest)
                    try:
                        value=json.loads(raw)
                        if value.get('op')!='drive':raise ValueError('unknown command')
                        lease.update(value['x'],value.get('y',0.),value['yaw'],float(value['deadline']))
                    except (ValueError,KeyError,TypeError):stopping=True;reason='无效或过期手动指令，已归零'
            now=time.monotonic()
            # Preserve the first stop cause during the zero-output tail.
            if not stopping and lease.deadline>0 and now>=lease.deadline:stopping=True;reason='手动心跳超时，已归零'
            if not stopping and lease.deadline<0 and now-started>3:stopping=True
            if stopping:
                if not published:break
                if zero_until is None:zero_until=now+.3;last_publish=-1e9
                if now>=zero_until:break
            if (lease.deadline>0 or published) and now-last_publish>=.05:
                x,y,yaw=(0.,0.,0.) if stopping else lease.current()
                msg=Twist();msg.linear.x=x;msg.linear.y=y;msg.angular.z=yaw;publisher.publish(msg)
                last_publish=now;published=True
            rclpy.spin_once(node,timeout_sec=0)
            if stopping:time.sleep(.01)
    finally:
        if published:publisher.publish(Twist())
        node.destroy_node();rclpy.shutdown();lock.close()
    print(json.dumps(dict(event='exit',reason=reason)),flush=True)


if __name__=='__main__' and '--guard' in sys.argv:guard_main()
