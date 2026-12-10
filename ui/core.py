"""与界面无关的任务状态；只编排原厂请求，不计算路径或输出速度。"""
import copy
import time
import uuid
from .backend.factory_rviz_state import same_grid
from .backend.console_readiness import initial_blocker,navigation_blocker


class ConsoleSession:
    def __init__(self, send, clock=time.monotonic):
        self.send, self.clock = send, clock
        self.connected = False
        self.epoch = None
        self.state = {}
        self.seen = -1e9
        self.selected = None
        self.initial = None
        self.initial_ready = False
        self.initial_sent_ns = None
        self.initial_tf_sequence = None
        self.initial_ack_version = -1
        self.initial_tf_sequence=None
        self.pending = {}
        self.returning = None
        self.events = []
        self.version = 0
        self.uncertain = False

    def disconnect(self):
        self.uncertain |= bool(self.state.get('active_goal') or self.state.get('task_running')
                               or self.returning or any(op in ['goal','start_task','cancel'] for op,_ in self.pending.values()))
        self.connected = False
        self.state = {}
        self.seen = -1e9
        self.returning = None  # 断线后绝不补发返航目标。
        self.pending.clear()
        self.initial_ready = False
        self.initial_sent_ns = None
        self.initial_tf_sequence = None

    def hello(self, epoch):
        self.disconnect()
        self.epoch = epoch
        self.connected = True

    def choose_map(self, name, local_map):
        if self.busy or self.returning:
            raise ValueError('请先取消当前任务，再切换地图')
        self.selected = (name, local_map)
        self.initial = None
        self.initial_ready = False
        self.initial_sent_ns = None
        self.initial_tf_sequence = None
        if self.connected:
            self.command('select_map', map_name=name, map=local_map['descriptor'])

    @property
    def fresh(self):
        return self.connected and self.clock()-self.seen < 2

    @property
    def busy(self):
        return bool(self.state.get('active_goal') or self.state.get('task_running')
                    or any(op in ['goal','start_task','initialpose'] for op,_ in self.pending.values()))

    @property
    def verified(self):
        return bool(self.fresh and self.selected and self.state.get('map_files_verified')
                    and self.state.get('selected_map') == self.selected[0] and self.state.get('map_matches'))

    def require_ready(self, initial=True):
        reason=(navigation_blocker(self.state,self.verified,self.fresh,self.initial_ready)
                if initial else initial_blocker(self.state,self.verified,self.fresh,False))
        if reason:raise ValueError(reason)

    def command(self, operation, **payload):
        if not self.connected:raise ValueError('请先连接机器狗')
        ident = uuid.uuid4().hex
        message = dict(payload,op=operation,id=ident,epoch=self.epoch,token=self.state.get('token'))
        self.pending[ident] = (operation, copy.deepcopy(payload))
        self.send(message)
        return ident

    def set_initial(self, point):
        self.require_ready(initial=False)
        if self.busy:raise ValueError('请先取消当前任务')
        self.initial_ready=False
        self.command('initialpose',point=point)

    def navigate(self, point=None, route=None, confirmed=False):
        self.require_ready()
        if not confirmed:raise ValueError('请核对定位、现场净空和原厂自主模式')
        if self.uncertain:raise ValueError('上次任务状态不确定，请先取消并核对现场状态')
        if self.busy or self.returning:raise ValueError('已有任务，请先取消')
        self.command('start_task' if route is not None else 'goal',
                     **({'points':route} if route is not None else {'point':point}),operator_confirmed=True)

    def cancel(self):
        self.returning = None
        if not self.connected:raise ValueError('SSH 已断开，无法确认取消；请现场接管')
        self.command('cancel')

    def return_home(self, confirmed=False):
        self.require_ready()
        if not confirmed:raise ValueError('请核对定位、现场净空和原厂自主模式')
        if self.returning:raise ValueError('已在处理返回初始点')
        if any(op in ['goal','start_task','initialpose'] for op,_ in self.pending.values()):
            raise ValueError('请求尚未应答，请先取消并确认状态')
        self.returning = {'point':copy.deepcopy(self.initial),'ack':False,'version':self.version,
                          'started':self.clock(),'epoch':self.epoch,'mode':'home'}
        self.command('cancel')

    def finish_navigation(self):
        if not self.fresh:raise ValueError('连接已过期，无法结束机载进程')
        if self.returning:raise ValueError('请等待当前取消操作完成，或再次取消')
        self.returning={'point':None,'ack':False,'version':self.version,'started':self.clock(),
                        'epoch':self.epoch,'mode':'stop'}
        self.command('cancel')

    def receive(self, message):
        if message.get('epoch') != self.epoch:return
        if message.get('type') == 'state':
            self.state = message
            self.seen = self.clock()
            self.version += 1
            if (self.initial_tf_sequence is not None and self.version>self.initial_ack_version
                    and message.get('pose') and message.get('pose_sequence',0)>self.initial_tf_sequence
                    and message.get('localization',{}).get('ready')):
                self.initial_ready=True
            r = self.returning
            if r and r['ack'] and self.version > r['version'] and not self.busy:
                try:
                    if r['mode']=='home':self.require_ready()
                    elif not self.state.get('navigation_stoppable',self.state.get('factory_runtime')):raise ValueError('原厂导航进程身份未确认')
                except ValueError as error:
                    self.events.append(str(error));self.returning=None
                else:
                    self.returning=None
                    if r['mode']=='home':
                        self.command('goal',point=r['point'],operator_confirmed=True)
                        self.events.append('原厂取消已完成，已向原厂 Nav2 请求返回初始点')
                    else:
                        self.command('stop_navigation')
                        self.events.append('目标与巡航已退出，已请求结束原厂导航 launch')
        elif message.get('type') == 'reply':
            if message.get('id') not in self.pending:return
            operation,payload=self.pending.pop(message.get('id'),('',{}))
            ok=message.get('ok') is True
            self.events.append(message.get('message',''))
            if operation=='initialpose' and ok:
                self.initial=payload['point'];self.initial_ready=False
                self.initial_sent_ns=message.get('initial_sent_ns')
                self.initial_ack_version=self.version
                self.initial_tf_sequence=message.get('initial_tf_sequence')
            if operation=='cancel':
                if ok:
                    self.uncertain=False
                    if self.returning:
                        self.returning['ack']=True
                        self.returning['version']=self.version
                else:self.returning=None
            if not ok and operation in ['goal','start_task']:self.returning=None

    def tick(self):
        if self.returning and (not self.fresh or self.clock()-self.returning['started']>10):
            self.returning=None
            self.events.append('返回初始点未继续：取消或连接未确认。请检查现场状态')


def check_route(document, name, local_map):
    from .backend.factory_console_model import points,validate_map_point
    if document.get('version')!=1 or document.get('map_name')!=name or not same_grid(document.get('map'),local_map['descriptor']):
        raise ValueError('路线与当前地图的名称、几何或指纹不匹配')
    return [validate_map_point(p,local_map) for p in points(document['points'])]
