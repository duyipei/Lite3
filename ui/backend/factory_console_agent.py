"""Project-side SSH adapter. Navigation is delegated to installed factory code."""
import json
import math
import os
from pathlib import Path
import queue
import signal
import subprocess
import sys
import tempfile
import threading
import time
import uuid

from factory_console_model import (COMMANDS, FRESH_COMMANDS, CLIENT_LEASE_SECONDS, ClientLease, InteractionTokens, Decoder, PROTOCOL, battery_percent,
    encode_frame, point, points, stage_factory_task, validate_map_point, validate_name)
from factory_rviz_state import DisplayQueue, atomic_json, grid_descriptor, same_grid
import factory_named_maps as named
from console_readiness import LocalizationEvidence,sensor_stamp_fresh
from console_factory_jobs import ensure_lidar, prepare_navigation
from factory_console_map_service import MappingService, require_idle as mapping_idle

PROJECT = Path('/home/ysc/lite3_patrol_project/console_v2')
LEGACY_PROJECT = Path('/home/ysc/lite3_patrol_project')
FACTORY = Path('/home/ysc/lite_cog_ros2')


def factory_process_status(factory=FACTORY, programs=None):
    if programs is None:
        programs = [read_args(p) for p in Path('/proc').iterdir() if p.name.isdigit()]
    forbidden = {'velocity_gate', 'velocity_gate.py', 'patrol_runner', 'patrol_runner.py',
                 'voa_costmap_bridge.py', 'shadow_local_odom_tf.py'}
    if any(Path(a).name in forbidden for args in programs for a in args):
        return False, '检测到项目控制/感知进程，请先按完全原厂流程核对并退出混用组件'
    required = ['hdl_localization_composition', 'controller_server', 'planner_server', 'bt_navigator']
    for name in required:
        found = [args[0] for args in programs if args and Path(args[0]).name == name]
        if len(found) != 1:
            return False, '%s 数量为 %d，不能确认唯一原厂链路'%(name,len(found))
        prefixes = ([str(Path(factory)/'nav/install')+'/'] if name=='hdl_localization_composition'
                    else ['/opt/ros/foxy/', str(Path(factory)/'navigation2-foxy/install')+'/'])
        if not any(found[0].startswith(prefix) for prefix in prefixes):
            return False, '定位/导航可执行路径不是已审查的原厂安装路径：'+found[0]
    return True, '唯一原厂安装路径已核对；不等于原厂发布二进制签名验收'


def process_start(pid):
    try:
        text = Path('/proc', str(pid), 'stat').read_text()
        return text[text.rfind(')')+2:].split()[19]
    except OSError:
        return None


class Jobs:
    """Retain owned process identities across SSH sessions, without pkill."""
    def __init__(self, project=PROJECT):
        self.project = Path(project)
        self.file = self.project/'results/.factory_console_jobs.json'
        try:
            self.records = json.loads(self.file.read_text())
        except (OSError, ValueError):
            self.records = {}

    def active(self, kind):
        entry = self.records.get(kind, {})
        if entry.get('start') is None or process_start(entry.get('pid', 0)) != entry['start']:
            return False
        try:
            cmd = Path('/proc', str(entry['pid']), 'cmdline').read_bytes().decode(errors='replace')
            return entry.get('marker', 'invalid') in cmd
        except OSError:
            return False

    def spawn(self, kind, command, job, marker):
        if self.active(kind):
            raise RuntimeError('本界面已启动此组件，请勿重复启动')
        log = (Path(job)/(kind+'.log')).open('ab', buffering=0)
        try:
            launcher=['/usr/bin/python3','-c','import os,signal,sys;signal.pthread_sigmask(signal.SIG_UNBLOCK,[signal.SIGINT,signal.SIGTERM]);os.execvpe(sys.argv[1],sys.argv[1:],os.environ)']
            child = subprocess.Popen(launcher+command, stdout=log, stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL, start_new_session=True,
                                     env=dict(os.environ, ROS_LOG_DIR=str(Path(job)/'ros_logs')))
        finally:
            log.close()
        self.records[kind] = {'pid': child.pid, 'start': process_start(child.pid),
                              'marker': marker, 'job': str(job)}
        atomic_json(self.file, self.records)
        return self.records[kind]

    def stop(self, kind):
        if self.active(kind):
            os.kill(self.records[kind]['pid'], signal.SIGINT)
            return True
        return False


def run():
    import fcntl
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from nav2_msgs.action import NavigateToPose
    from sensor_msgs.msg import BatteryState, PointCloud2, Imu
    from nav_msgs.msg import OccupancyGrid, Path as NavPath
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from tf2_msgs.msg import TFMessage
    from action_msgs.srv import CancelGoal
    from action_msgs.msg import GoalStatusArray
    from hdl_localization.msg import ScanMatchingStatus
    from lifecycle_msgs.srv import GetState
    from rcl_interfaces.srv import GetParameters

    (PROJECT/'results').mkdir(parents=True, exist_ok=True)
    lock = (PROJECT/'results/.factory_console_agent.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        print('CONSOLE_SESSION_BUSY: 机载已有 UI 连接占用，请关闭旧界面后重连；不抢占其他连接',
              file=sys.stderr, flush=True)
        raise SystemExit(73)
    os.environ['RCUTILS_LOGGING_USE_STDOUT'] = '0'
    rclpy.init(args=[])
    node = rclpy.create_node('lite3_factory_desktop_adapter')
    jobs = Jobs(PROJECT)
    mapping = MappingService(PROJECT, FACTORY, jobs)
    mapping_state = [{**mapping.snapshot(), 'start_supported': True, 'reason': '独立保存目录；原厂 Faster-LIO 算法及原地图保持不变'}]
    sensor_seen, sensor_stamp = {'lidar': 0., 'imu': 0.}, {'lidar': 0, 'imu': 0}
    incoming = queue.Queue(maxsize=16)
    stopping = threading.Event()
    tx = DisplayQueue(max_bytes=4*1024*1024, max_events=64,
        diagnostic=lambda e: print('CONSOLE_QUEUE '+json.dumps(e), file=sys.stderr, flush=True))
    epoch = uuid.uuid4().hex
    tokens = InteractionTokens()
    client_lease = ClientLease()
    selected = {'name': '', 'map': None}
    files_verified = [False]
    verification_busy = [False]
    verified_files = [{}]
    cloud_seen = {}
    cloud_status = {}
    from tf2_ros import Buffer, TransformListener
    from console_cloud import sample_xyz, transform_xyz, encode_cloud
    from console_runtime import request_navigation_stop,launch_candidates
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node)
    actual_map, pose = [None], [None]
    pose_seen, battery_seen = [0.0], [0.0]
    pose_source = [0]
    battery = [None]
    battery_subs, battery_topics = {}, []
    action_client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    cancel_client = node.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal')
    initial_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    goal_handle, goal_pending, goal_summary = [None], [False], [None]
    remote_goals = [False]
    seen_requests = []
    cancel_waiting = [False]
    paths = [[]]
    localization=LocalizationEvidence()
    lifecycle_clients={k:node.create_client(GetState,'/'+k+'/get_state') for k in ('map_server','controller_server','planner_server','bt_navigator')}
    lifecycle_states={}; lifecycle_pending={}; lifecycle_last={}
    map_parameter=node.create_client(GetParameters,'/global_map_server/get_parameters');map_parameter_pending=[None];runtime_pcd=[''];map_parameter_last=[0.]
    time_sync = [False]
    factory_runtime = [False, '尚未核对原厂运行路径']

    def emit(value, key=1, control=False):
        value['epoch'] = epoch
        ok = tx.put(key, encode_frame(value), control=control,
                    max_age=None if control else 1.5)
        if not ok and control:
            stopping.set()

    def reply(command, ok, message, **extra):
        emit(dict(type='reply', id=command.get('id'), ok=ok, message=message, **extra), 10, True)

    def reader():
        decoder = Decoder()
        try:
            while not stopping.is_set():
                data = os.read(sys.stdin.fileno(), 65536)
                if not data:
                    break
                for command in decoder.feed(data):
                    incoming.put_nowait(command)
        except Exception as error:
            print('CONSOLE_INPUT '+str(error), file=sys.stderr, flush=True)
        finally:
            stopping.set()

    def writer():
        stream = getattr(sys.stdout.buffer, 'raw', sys.stdout.buffer)
        try:
            while not stopping.is_set():
                packet = tx.take()
                if packet:
                    try:
                        data = memoryview(packet.payload)
                        while data:
                            written = stream.write(data)
                            if not written:
                                raise BrokenPipeError('SSH output stalled')
                            data = data[written:]
                    finally:
                        tx.done(packet)
        except Exception as error:
            print('CONSOLE_OUTPUT '+str(error), file=sys.stderr, flush=True)
            stopping.set()

    def map_received(message):
        if message.info.width*message.info.height > 16*1024*1024:
            actual_map[0] = None
            return
        p, q = message.info.origin.position, message.info.origin.orientation
        descriptor = grid_descriptor(message.data, message.info.width, message.info.height,
            message.info.resolution, [p.x, p.y, p.z], [q.x, q.y, q.z, q.w], message.header.frame_id)
        actual_map[0] = {'descriptor': descriptor, 'data': message.data}

    def tf_received(message):
        for t in message.transforms:
            if t.header.frame_id.lstrip('/') == 'map' and t.child_frame_id.lstrip('/') == 'base_link':
                q, p = t.transform.rotation, t.transform.translation
                source = t.header.stamp.sec*1000000000+t.header.stamp.nanosec
                if source <= pose_source[0]:
                    continue
                norm = math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
                if not math.isfinite(norm) or abs(norm-1) > .01:
                    continue
                if not all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w)):
                    continue
                if abs(p.x) >= 1e6 or abs(p.y) >= 1e6:
                    continue
                value = point({'x': p.x, 'y': p.y, 'yaw': math.atan2(
                    2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))})
                pose[0], pose_seen[0] = value, time.monotonic()
                pose_source[0] = source
                localization.tf_received()

    def battery_received(message):
        battery[0], battery_seen[0] = battery_percent(message), time.monotonic()

    def status_received(message):
        remote_goals[0] = any(s.status in (1, 2, 3) for s in message.status_list)

    def path_received(message):
        step = max(1, math.ceil(len(message.poses)/1000))
        paths[0] = [[p.pose.position.x, p.pose.position.y] for p in message.poses[::step]]

    def sensor_received(kind, message):
        stamp = message.header.stamp.sec*1000000000+message.header.stamp.nanosec
        if stamp > sensor_stamp[kind] and (kind != 'lidar' or message.width*message.height > 0):
            sensor_stamp[kind], sensor_seen[kind] = stamp, time.monotonic()

    node.create_subscription(OccupancyGrid, '/map', map_received,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(TFMessage, '/tf', tf_received, qos_profile_sensor_data)
    node.create_subscription(NavPath, '/plan', path_received, 1)
    # Observe the existing factory inputs only; never start a second driver.
    from rclpy.qos import ReliabilityPolicy
    input_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(PointCloud2, '/rslidar_points', lambda m: sensor_received('lidar', m), input_qos)
    node.create_subscription(Imu, '/imu/data', lambda m: sensor_received('imu', m), input_qos)
    def display_cloud(message, kind, topic):
        now = time.monotonic()
        if now-cloud_seen.get(kind,0) < .2:
            return
        cloud_seen[kind] = now
        try:
            import rclpy.time
            frame = message.header.frame_id.lstrip('/')
            target = 'map' if kind=='navigation' else frame
            if not frame:
                raise ValueError('点云没有坐标系')
            stamp = message.header.stamp.sec*1000000000+message.header.stamp.nanosec
            if not sensor_stamp_fresh(stamp,sensor_stamp['lidar'],sensor_seen['lidar'],now):
                raise ValueError('点云与新鲜雷达时间基准不匹配或数据已过期')
            xyz = sample_xyz(message)
            if target != frame:
                trans = tf_buffer.lookup_transform(target,frame,rclpy.time.Time.from_msg(message.header.stamp))
                xyz = transform_xyz(xyz,trans.transform)
            if kind=='navigation' and time.monotonic()-pose_seen[0]>1.5:
                raise ValueError('等待 map 定位 TF')
            emit(dict(type='cloud',kind=kind,topic=topic,frame=target,count=len(xyz),
                      stamp_ns=stamp,xyz=encode_cloud(xyz)),key='cloud:'+kind)
            cloud_status[kind] = {'ok':True,'frame':target,'topic':topic}
        except Exception as error:
            cloud_status[kind] = {'ok':False,'message':str(error)}
    node.create_subscription(PointCloud2,'/aligned_points',
        lambda m:display_cloud(m,'navigation','/aligned_points'),input_qos)
    node.create_subscription(PointCloud2,'/cloud_registered',
        lambda m:display_cloud(m,'mapping','/cloud_registered'),input_qos)
    node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', status_received,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    node.create_subscription(PoseWithCovarianceStamped,'/initialpose',lambda m:localization.initial_requested_now((m.header.stamp.sec,m.header.stamp.nanosec)),10)
    node.create_subscription(ScanMatchingStatus,'/status',lambda m:localization.matching_received(m.has_converged,float(m.matching_error),float(m.inlier_fraction)),input_qos)

    def matched():
        return bool(actual_map[0] and same_grid(selected['map'], actual_map[0]['descriptor'])
                    and runtime_pcd[0]==str(FACTORY/'system/map'/(selected['name']+'.pcd')))

    def require_navigation(command):
        if jobs.active('mapping'):
            raise ValueError('原厂建图或保存尚未结束，请勿同时导航')
        if command.get('operator_confirmed') is not True:
            raise ValueError('请人工核对定位、现场净空及遥控器自主模式')
        if not files_verified[0]:
            raise ValueError('请先核验机载地图三件套')
        if not matched():
            raise ValueError('机载地图未匹配；实际 PCD：'+str(runtime_pcd[0]))
        if time.monotonic()-pose_seen[0] > 1.5:
            raise ValueError('原厂定位 TF 超过 1.5 秒未更新')
        if not localization.snapshot()['ready']:
            raise ValueError(localization.snapshot()['reason'])
        if not all(lifecycle_states.get(k)=='active' for k in lifecycle_clients):
            raise ValueError('原厂 Nav2 lifecycle 尚未全部 active')
        if not time_sync[0]:
            raise ValueError('Jetson 时间未确认同步')
        if not action_client.server_is_ready():
            raise ValueError('原厂 NavigateToPose 尚不可用')
        if not factory_runtime[0]:
            raise ValueError(factory_runtime[1])

    def new_job(kind):
        job = Path(tempfile.mkdtemp(prefix='factory_console_'+kind+'_', dir=str(PROJECT/'results')))
        (job/'COLCON_IGNORE').write_text('')
        return job

    def cancel_now(command):
        if not cancel_client.service_is_ready():
            reply(command, False, '原厂取消接口不可用；请使用遥控器确认停止')
            return
        future = cancel_client.call_async(CancelGoal.Request())  # Official all-current-goals cancellation.
        def done(value):
            try:
                response = value.result()
                reply(command, response.return_code == 0,
                      '原厂取消应答 code=%d；仍需确认实体停止'%response.return_code)
            except Exception as error:
                reply(command, False, str(error))
        future.add_done_callback(done)

    def external_task_running():
        own = jobs.records.get('task', {}).get('pid') if jobs.active('task') else None
        return any(int(p.name) != own and any(Path(a).name == 'Task.py' for a in read_args(p))
                   for p in Path('/proc').iterdir() if p.name.isdigit())

    def handle(command):
        operation = command.get('op')
        if operation not in COMMANDS or command.get('epoch') != epoch:
            raise ValueError('指令或连接会话无效；旧请求不会重放')
        if stopping.is_set() or (operation in FRESH_COMMANDS and not tokens.valid(command.get('token'))):
            raise ValueError('连接或交互状态已过期；请求不会自动重试')
        ident = command.get('id')
        if not isinstance(ident, str) or len(ident) > 64 or ident in seen_requests:
            raise ValueError('请求编号无效或重复')
        seen_requests.append(ident)
        del seen_requests[:-128]
        client_lease.received(heartbeat=operation == 'ping' and command.get('keepalive') is True)
        if operation == 'ping':
            reply(command, True, '连接正常')
        elif operation == 'select_map':
            if verification_busy[0]:
                raise ValueError('请等待地图核验完成')
            if jobs.active('task') or remote_goals[0] or goal_pending[0]:
                raise ValueError('任务执行中不能切换地图')
            files_verified[0] = False
            selected['name'] = validate_name(command['map_name'])
            selected['map'] = command['map']
            reply(command, True, '只选择地图；未启动或切换机载导航')
        elif operation == 'refresh_mapping':
            mapping_state[0] = {**mapping.snapshot(), 'start_supported': True, 'reason': '独立保存目录；原厂 Faster-LIO 算法及原地图保持不变'}
            reply(command, True, '已读取原厂建图记录', mapping=mapping_state[0])
        elif operation == 'verify_map':
            if verification_busy[0]:
                raise ValueError('地图核验正在进行')
            if command.get('map_name') != selected['name']:
                raise ValueError('核验名称与所选地图不同')
            expected = command.get('hashes', {})
            if set(expected) != {'pcd','pgm','yaml'} or any(
                    not isinstance(v,str) or not __import__('re').fullmatch('[0-9a-f]{64}',v)
                    for v in expected.values()):
                raise ValueError('地图三件套摘要无效')
            verification_busy[0] = True
            files_verified[0] = False
            selected_name = selected['name']
            def verify():
                try:
                    import hashlib
                    result = {}
                    identities = {}
                    for suffix in ('pcd','pgm','yaml'):
                        path = FACTORY/'system/map'/(selected_name+'.'+suffix)
                        before = path.stat()
                        digest = hashlib.sha256()
                        with path.open('rb') as stream:
                            for block in iter(lambda: stream.read(1024*1024),b''):
                                digest.update(block)
                        after = path.stat()
                        if (before.st_size,before.st_mtime_ns)!=(after.st_size,after.st_mtime_ns):
                            raise ValueError('地图文件在核验过程中变化')
                        result[suffix] = digest.hexdigest()
                        identities[str(path)] = (after.st_size,after.st_mtime_ns)
                    if selected['name'] != selected_name:
                        raise ValueError('核验时所选地图发生变化，请重试')
                    ok = result == expected
                    verified_files[0] = identities if ok else {}
                    files_verified[0] = ok
                    reply(command,ok,'机载地图三件套与本地完全一致' if ok else '机载文件与本地不同，请同步正确地图后重新核验')
                except Exception as error:
                    reply(command,False,str(error))
                finally:
                    verification_busy[0] = False
            threading.Thread(target=verify,daemon=True).start()
        elif operation == 'prepare_navigation':
            if not files_verified[0]:raise ValueError('请先核验所选地图三件套')
            if jobs.active('mapping') or jobs.active('task') or remote_goals[0] or goal_pending[0]:raise ValueError('请先结束建图或当前任务')
            if factory_runtime[0]:
                if not matched():raise ValueError('正在运行其他地图；请先结束当前导航，再加载所选地图')
                reply(command,True,'原厂导航已加载当前地图；请设置初始位姿')
            else:
                named.require_idle()
                ensure_lidar(FACTORY,PROJECT,jobs,[read_args(p) for p in Path('/proc').iterdir() if p.name.isdigit()])
                entry=prepare_navigation(FACTORY,PROJECT,jobs,selected['name'])
                reply(command,True,'已请求加载所选地图与原厂定位导航；不下发导航目标',job=entry)
        elif operation == 'start_mapping':
            if remote_goals[0] or goal_pending[0] or jobs.active('task') or factory_runtime[0]:raise ValueError('请先结束当前导航进程，再开始建图')
            named.require_idle()
            ensure_lidar(FACTORY,PROJECT,jobs,[read_args(p) for p in Path('/proc').iterdir() if p.name.isdigit()])
            if not (time.monotonic()-sensor_seen['lidar']<2 and time.monotonic()-sensor_seen['imu']<1):
                raise ValueError('已准备原厂传感器；等待雷达与 IMU 数据就绪后，再次点击开始建图')
            entry=mapping.start(command['name'],command.get('operator_confirmed'),time_sync[0],True,True)
            reply(command,True,'原厂 Faster-LIO 已启动；输出保存在独立目录',job=entry)
        elif operation == 'stop_mapping':
            reply(command,True,'正在正常退出 Faster-LIO 并保存 PCD；请等待完成',mapping=mapping.stop())
        elif operation == 'initialpose':
            if not files_verified[0] or jobs.active('mapping') or not factory_runtime[0] or not matched() or jobs.active('task') or remote_goals[0] or goal_pending[0]:
                raise ValueError('请先匹配地图并取消现有导航/巡航')
            p = validate_map_point(command['point'], actual_map[0])
            m = PoseWithCovarianceStamped()
            m.header.frame_id, m.header.stamp = 'map', node.get_clock().now().to_msg()
            m.pose.pose.position.x, m.pose.pose.position.y = p['x'], p['y']
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(p['yaw']/2), math.cos(p['yaw']/2)
            m.pose.covariance[0], m.pose.covariance[7], m.pose.covariance[35] = .25, .25, .0685
            localization.initial_requested_now((m.header.stamp.sec,m.header.stamp.nanosec))
            initial_pub.publish(m)
            reply(command, True, '初始位姿已发到原厂 /initialpose；这不是定位成功确认',
                  initial_sent_ns=m.header.stamp.sec*1000000000+m.header.stamp.nanosec,
                  initial_tf_sequence=localization.tf_sequence)
        elif operation == 'goal':
            require_navigation(command)
            if jobs.active('task') or goal_pending[0] or remote_goals[0]:
                raise ValueError('已有导航或原厂巡航，请先取消')
            p = validate_map_point(command['point'], actual_map[0])
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id, goal.pose.header.stamp = 'map', node.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = p['x'], p['y']
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(p['yaw']/2), math.cos(p['yaw']/2)
            goal_pending[0] = True
            goal_summary[0] = {'state': '等待原厂接受'}
            def feedback(value):
                distance = getattr(value.feedback, 'distance_remaining', None)
                if distance is not None and math.isfinite(distance):
                    goal_summary[0] = {'state': '执行中', 'distance_remaining': float(distance)}
            future = action_client.send_goal_async(goal, feedback_callback=feedback)
            def accepted(value):
                try:
                    handle = value.result()
                    if not handle.accepted:
                        goal_pending[0] = False
                        goal_summary[0] = {'state': '被拒绝'}
                        reply(command, False, '原厂拒绝目标；可重新选择目标')
                        return
                    goal_handle[0] = handle
                    goal_summary[0] = {'state': '执行中'}
                    reply(command, True, '原厂接受目标')
                    result = handle.get_result_async()
                    def finished(value):
                        goal_pending[0], goal_handle[0] = False, None
                        try:
                            status = value.result().status
                            goal_summary[0] = {'state': {4: '成功', 5: '已取消', 6: '失败'}.get(status, '状态未知'), 'status': status}
                        except Exception as error:
                            goal_summary[0] = {'state': '状态未知', 'error': str(error)}
                    result.add_done_callback(finished)
                except Exception as error:
                    goal_pending[0] = False
                    goal_summary[0] = {'state': '状态未知', 'error': str(error)}
                    reply(command, False, str(error))
            future.add_done_callback(accepted)
        elif operation == 'start_task':
            require_navigation(command)
            if goal_pending[0] or remote_goals[0] or jobs.active('task'):
                raise ValueError('请先取消当前导航/巡航')
            if any(Path(a).name == 'Task.py' for p in Path('/proc').iterdir() if p.name.isdigit() for a in read_args(p)):
                raise ValueError('已有原厂 Task，请勿启动第二份巡航')
            import importlib.util
            for module in ('tf2_ros', 'tf_transformations', 'numpy'):
                if importlib.util.find_spec(module) is None:
                    raise ValueError('原厂 Task 依赖缺失：'+module)
            for table in (Path('/proc/net/udp'), Path('/proc/net/udp6')):
                if table.exists() and any(int(row.split()[1].split(':')[1], 16) == 20001
                                          for row in table.read_text().splitlines()[1:]):
                    raise ValueError('原厂 Task 的 UDP 20001 端口已有程序占用；不停止未知程序')
            values = [validate_map_point(p, actual_map[0]) for p in points(command['points'])]
            job = new_job('task')
            task = stage_factory_task(FACTORY, job, values)
            atomic_json(job/'route.json', {'map_name': selected['name'], 'map': selected['map'], 'points': values})
            entry = jobs.spawn('task', ['/usr/bin/python3', '-u', str(task)], job, str(task))
            goal_summary[0] = {'state': '原厂巡航已请求'}
            reply(command, True, '已请求启动原厂 Task：从最近点开始持续循环，请核对运行状态和机载日志', job=entry)
        elif operation == 'cancel':
            if external_task_running():
                raise ValueError('发现其他终端启动的原厂 Task；请先在原终端正常退出，未取消或接管其进程')
            jobs.stop('task')
            if jobs.active('task'):
                cancel_waiting[0] = (command, time.monotonic())
            else:
                cancel_now(command)
        elif operation == 'stop_navigation':
            if jobs.active('task') or external_task_running() or goal_pending[0] or remote_goals[0]:
                raise ValueError('请先取消目标/巡航并确认实体静止')
            if len(launch_candidates())!=1:
                raise ValueError('无法确认唯一原厂导航启动入口，不停止未知进程')
            pid = request_navigation_stop()
            reply(command, True, '已向原厂导航 launch 请求正常退出，等待状态确认', pid=pid)

    def tick():
        if stopping.is_set():
            return
        for unused in range(8):
            if stopping.is_set():
                return
            try:
                command = incoming.get_nowait()
            except queue.Empty:
                break
            try:
                handle(command)
            except Exception as error:
                reply(command, False, str(error))
        now = time.monotonic()
        for name,client in lifecycle_clients.items():
            previous=lifecycle_pending.get(name)
            if previous and previous[0].done():
                try:lifecycle_states[name]=previous[0].result().current_state.label
                except Exception:lifecycle_states[name]='unavailable'
                lifecycle_pending.pop(name,None)
            elif previous and now-previous[1]>2:
                client.remove_pending_request(previous[0]);lifecycle_pending.pop(name,None);lifecycle_states[name]='unavailable'
            if name not in lifecycle_pending and now-lifecycle_last.get(name,-100)>1 and client.service_is_ready():
                lifecycle_last[name]=now
                lifecycle_pending[name]=(client.call_async(GetState.Request()),now)
        previous=map_parameter_pending[0]
        if previous and previous[0].done():
            try:runtime_pcd[0]=previous[0].result().values[0].string_value
            except Exception:runtime_pcd[0]=''
            map_parameter_pending[0]=None
        elif previous and now-previous[1]>2:
            map_parameter.remove_pending_request(previous[0]);map_parameter_pending[0]=None;runtime_pcd[0]=''
        if map_parameter_pending[0] is None and now-map_parameter_last[0]>1 and map_parameter.service_is_ready():
            request=GetParameters.Request();request.names=['globalmap_pcd'];map_parameter_pending[0]=(map_parameter.call_async(request),now);map_parameter_last[0]=now
        if client_lease.expired():
            print('CONSOLE_CLIENT_TIMEOUT: 客户端心跳已过期，退出 UI 适配器；原厂任务保持原状态',
                  file=sys.stderr, flush=True)
            stopping.set()
            return
        if cancel_waiting[0]:
            command, started = cancel_waiting[0]
            if not jobs.active('task'):
                cancel_waiting[0] = False
                cancel_now(command)
            elif now-started > 4:
                cancel_waiting[0] = False
                reply(command, False, '原厂 Task 尚未退出；请遥控接管，未声称已经停止')
    def report():
        now = time.monotonic()
        for filename, identity in verified_files[0].items():
            try:
                stat=Path(filename).stat()
                if (stat.st_size,stat.st_mtime_ns)!=identity: files_verified[0]=False
            except OSError: files_verified[0]=False
        emit({'type': 'state', 'token': tokens.issue(), 'map_files_verified':files_verified[0],
              'cloud_status':cloud_status, 'map_matches': matched(), 'selected_map': selected['name'],
              'pose': pose[0] if now-pose_seen[0] < 1.5 else None,
              'pose_stamp_ns':pose_source[0], 'pose_sequence':localization.tf_sequence,
              'localization':localization.snapshot(), 'lifecycle':dict(lifecycle_states),
              'initialpose_ready':initial_pub.get_subscription_count()>0,
              'runtime_pcd':runtime_pcd[0], 'navigation_stoppable':len(launch_candidates())==1,
              'navigation_active':all(lifecycle_states.get(k)=='active' for k in lifecycle_clients),
              'action_ready': action_client.server_is_ready(), 'active_goal': remote_goals[0] or goal_pending[0],
              'task_running': jobs.active('task') or external_task_running(),
              'task_external': external_task_running(), 'navigation_owned': jobs.active('navigation'),
              'battery_percent': battery[0] if now-battery_seen[0] < 5 else None,
              'battery_topics': battery_topics,
              'goal': goal_summary[0], 'path': paths[0], 'time_synchronized': time_sync[0],
              'factory_runtime': factory_runtime[0], 'factory_runtime_reason': factory_runtime[1],
              'mapping': mapping_state[0],
              'mapping_inputs': {k: now-v < (2 if k == 'lidar' else 1) for k, v in sensor_seen.items()},
              'jobs': jobs.records, 'queue': tx.snapshot()})

    def discover():
        factory_runtime[:] = factory_process_status(FACTORY)
        mapping_state[0] = {**mapping.snapshot(), 'start_supported': True, 'reason': '独立保存目录；原厂 Faster-LIO 算法及原地图保持不变'}
        try:
            time_sync[0] = subprocess.run(['timedatectl', 'show', '-p', 'NTPSynchronized', '--value'],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, timeout=1).stdout.strip() == 'yes'
        except (OSError, subprocess.TimeoutExpired):
            time_sync[0] = False
        for topic, types in node.get_topic_names_and_types():
            if 'sensor_msgs/msg/BatteryState' in types and topic not in battery_subs:
                battery_subs[topic] = node.create_subscription(BatteryState, topic, battery_received, qos_profile_sensor_data)
                battery_topics.append(topic)

    threads = [threading.Thread(target=reader, daemon=True), threading.Thread(target=writer, daemon=True)]
    for thread in threads:
        thread.start()
    available = sorted(p.stem for p in (FACTORY/'system/map').glob('*.yaml')
                       if p.with_suffix('.pcd').is_file())
    emit({'type': 'hello', 'protocol': PROTOCOL, 'maps': available, 'console_version':2,
          'client_heartbeat_timeout_seconds': CLIENT_LEASE_SECONDS,
          'approved_factory_task_hashes': __import__('factory_console_model').FACTORY_HASHES}, 10, True)
    node.create_timer(.05, tick)
    node.create_timer(.5, report)
    node.create_timer(3.0, discover)
    discover()
    try:
        while rclpy.ok() and not stopping.is_set():
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    finally:
        # Disconnect never replays commands or pretends to cancel the remote goal.
        # Owned factory processes retain their identity in jobs.json for reconnection.
        stopping.set()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        lock.close()


def read_args(directory):
    try:
        return [s.decode(errors='replace') for s in (Path(directory)/'cmdline').read_bytes().split(b'\0') if s]
    except OSError:
        return []


if __name__ == '__main__':
    run()
