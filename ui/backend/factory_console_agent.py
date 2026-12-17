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
import mapping_diagnostics as diag


def original_environment():
    # Private pipe captured before the adapter's navigation overlays. Never log it.
    fd = os.environ.pop('_LITE3_SSH_FD', None)
    if fd is None:
        return None
    with os.fdopen(int(fd),'rb') as stream:
        env = dict(item.split('=',1) for item in os.fsdecode(stream.read()).split('\0') if '=' in item)
    if not env.get('HOME') or not env.get('PATH'):
        raise RuntimeError('SSH 原环境缺失')
    for k,v in diag.EXPECTED.items():
        if k!='ROS_DISTRO':
            env.setdefault(k,v)
    return env


SSH_ENV = original_environment()


from factory_console_model import (COMMANDS, FRESH_COMMANDS, CLIENT_LEASE_SECONDS, ClientLease, InteractionTokens, Decoder, PROTOCOL, battery_percent,
    encode_frame, point, points, stage_factory_task, validate_map_point, validate_name)
from factory_rviz_state import DisplayQueue, atomic_json, grid_descriptor, same_grid
import factory_named_maps as named
from console_readiness import LocalizationEvidence,sensor_stamp_fresh
from console_factory_jobs import ensure_lidar, prepare_navigation
from factory_console_map_service import MappingService, lidar_status
from console_manual import ManualSupervisor,ManualWorker

PROJECT = Path('/home/ysc/lite3_patrol_project/console_v2')
LEGACY_PROJECT = Path('/home/ysc/lite3_patrol_project')
FACTORY = Path('/home/ysc/lite_cog_ros2')
READ_ONLY_MANUAL={'ping','cancel','select_map','verify_map','refresh_mapping','manual_drive','manual_disable'}


def factory_mapping_pid(programs, factory=FACTORY):
    executable = Path(factory) / 'slam/install/faster_lio/lib/faster_lio/run_mapping_online'
    return next((pid for pid, args in programs if args and Path(args[0]) == executable), None)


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
        from console_runtime import factory_child_environment
        if self.active(kind):
            raise RuntimeError('本界面已启动此组件，请勿重复启动')
        mapping_child = kind=='mapping' or marker=='start_livox.sh'
        if mapping_child and not SSH_ENV:
            raise RuntimeError('缺少 SSH 初始环境，拒绝继承导航工作区')
        log = (Path(job)/(kind+'.log')).open('ab', buffering=0)
        try:
            launcher=['/usr/bin/python3','-c','import os,signal,sys;signal.pthread_sigmask(signal.SIG_UNBLOCK,[signal.SIGINT,signal.SIGTERM]);os.execvpe(sys.argv[1],sys.argv[1:],os.environ)']
            child = subprocess.Popen(launcher+command, stdout=log, stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL, start_new_session=True,
                                     env=SSH_ENV if mapping_child else factory_child_environment(ROS_LOG_DIR=str(Path(job)/'ros_logs')))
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


def mapping_sensors(node, jobs, status, programs):
    drivers = [p for p in programs if p and Path(p[0]).name=='livox_ros_driver2_node']
    if len(drivers)>1 or bool(drivers)==status.startswith('未发现'):
        raise ValueError('雷达进程变化或重复，请核查')
    imu = [p for p in programs if p and Path(p[0]).name=='jetson2motion']
    if (len(imu)!=1 or FACTORY/'transfer' not in Path(imu[0][0]).parents
            or [i.node_name for i in node.get_publishers_info_by_topic('/imu/data')] != ['motion_receiver']):
        raise ValueError('请检查唯一的原厂 motion_receiver 和 /imu/data')
    lidar = [i.node_name for i in node.get_publishers_info_by_topic('/rslidar_points')]
    if status.startswith('未发现'):
        if lidar or any(Path(arg).name in ('msg_MID360_launch.py','start_livox.sh') for p in programs for arg in p):
            raise ValueError('雷达正在启动或存在其他发布者，请稍后重试')
    elif status != '原厂雷达驱动运行中' or lidar != ['livox_lidar_publisher']:
        raise ValueError('请检查唯一的原厂 Mid-360 发布者')
    if status.startswith('未发现') and not jobs.active('lidar'):
        directory = FACTORY/'system/scripts/lidar'
        job = Path(tempfile.mkdtemp(prefix='factory_console_lidar_', dir=str(PROJECT/'results')))
        command = ['bash','-lc','source /opt/ros/foxy/setup.bash && cd "$1" && exec ./start_livox.sh','factory-lidar',str(directory)]
        entry = jobs.spawn('lidar', command, job, 'start_livox.sh')
        named.write_record(job/'driver.json', dict(entry, command=command))


def inputs_ready(node, samples, now):
    for key, topic, publisher, msg_type, age in (
        ('lidar','/rslidar_points','livox_lidar_publisher','sensor_msgs/msg/PointCloud2',2),
        ('imu','/imu/data','motion_receiver','sensor_msgs/msg/Imu',1)):
        endpoints = node.get_publishers_info_by_topic(topic)
        if [(e.node_name,e.topic_type) for e in endpoints] != [(publisher,msg_type)]:
            return False
        pair = samples[key]
        if len(pair)!=2 or pair[0][0]>=pair[1][0] or now-pair[0][1]>age:
            return False
        if not pair[1][2] or pair[0][2]!=pair[1][2] or (key=='imu' and pair[1][2]!='base_link'):
            return False
    return True


def run():
    import fcntl
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from nav2_msgs.action import NavigateToPose
    from sensor_msgs.msg import BatteryState, PointCloud2, Imu
    from nav_msgs.msg import OccupancyGrid, Path as NavPath
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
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
    lidar_state = [lidar_status(FACTORY)]
    window = diag.Window()
    observer = diag.cache(os.getpid())
    mapping = MappingService(PROJECT, FACTORY, jobs)
    mapping_state = [{**mapping.snapshot(), 'start_supported': True, 'reason': '先备份默认 PCD，再由原厂 Faster-LIO 写入'}]
    native_mapping = [None]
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
    from console_cloud import sample_xyz, transform_xyz, encode_cloud,mapping_trace_packet
    from console_runtime import request_navigation_stop,launch_candidates,navigation_observation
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
    goal_generation = [0]
    navigation_runtime = [{'idle':False,'components':[],'launches':[],'owned':False}]
    navigation_stop = [{'phase':'idle'}]
    cancel_requests = {}
    seen_requests = []
    cancel_waiting = [False]
    zero_pub=[None]
    def emergency_manual_zero():
        if zero_pub[0] is not None:zero_pub[0].publish(Twist())
    manual = ManualSupervisor(emergency_zero=emergency_manual_zero,log_dir=PROJECT/'results/manual_control_logs')
    paths = [[]]
    localization=LocalizationEvidence()
    lifecycle_clients={k:node.create_client(GetState,'/'+k+'/get_state') for k in ('map_server','controller_server','planner_server','bt_navigator')}
    lifecycle_states={}; lifecycle_pending={}; lifecycle_last={}; lifecycle_seen={}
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
                    if command.get('op') in ('manual_drive','manual_disable'):
                        manual_worker.submit(command)
                    else:
                        if command.get('op')=='manual_enable':command['_manual_generation']=manual.ticket()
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
        if navigation_runtime[0]['idle']:return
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
        if navigation_runtime[0]['idle']:
            remote_goals[0]=False
            return
        remote_goals[0] = any(s.status in (1, 2, 3) for s in message.status_list)

    def path_received(message):
        if navigation_runtime[0]['idle']:return
        step = max(1, math.ceil(len(message.poses)/1000))
        paths[0] = [[p.pose.position.x, p.pose.position.y] for p in message.poses[::step]]

    samples = {'lidar': [], 'imu': []}

    def sensor_received(kind, message):
        # The warm-up observer never rewrites navigation freshness evidence.
        stamp = message.header.stamp.sec*1000000000+message.header.stamp.nanosec
        if window.receive(kind,message,time.monotonic()):
            samples[kind] = samples[kind][-1:] + [(stamp,time.monotonic(),message.header.frame_id)]
        else:
            samples[kind].clear()
        if kind=='imu' and not all(math.isfinite(value) for vector in
                (message.angular_velocity,message.linear_acceleration)
                for value in (vector.x,vector.y,vector.z)):
            sensor_seen[kind]=0.
            return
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
        if now-cloud_seen.get(kind,0) < .4:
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
            xyz = sample_xyz(message,limit=4000)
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
    trace_seen=[-1e9]
    path_seen=[-1e9]
    def mapping_path_received(message, topic="/path"):
        now=time.monotonic()
        if topic=='/path':
            path_seen[0]=now
        elif now-path_seen[0]<2:
            return
        if now-trace_seen[0]<.4:return
        trace_seen[0]=now
        try:
            packet=mapping_trace_packet(message)
            packet["topic"]=topic
            if not sensor_stamp_fresh(packet['stamp_ns'],sensor_stamp['lidar'],sensor_seen['lidar'],now):
                raise ValueError('建图轨迹与新鲜雷达时间基准不匹配或数据已过期')
            emit(packet,key='mapping_trace')
            cloud_status['mapping_trace']={'ok':True,'frame':packet['frame'],'topic':topic}
        except Exception as error:
            cloud_status['mapping_trace']={'ok':False,'message':str(error)}
    node.create_subscription(NavPath,'/path',mapping_path_received,input_qos)
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseStamped
    from types import SimpleNamespace
    odom = SimpleNamespace(job=None,poses=[],header=None)
    def odometry_received(msg):
        batch = mapping_state[0]
        job = batch.get('job') if batch.get('phase') == 'mapping' and batch.get('active') else native_mapping[0]
        if job is None:
            return
        if odom.job != job:
            odom.poses.clear()
            odom.job = job
        odom.header = msg.header
        odom.poses.append(PoseStamped(header=msg.header, pose=msg.pose.pose))
        if len(odom.poses) > 4096:
            odom.poses = odom.poses[:2048:2]+odom.poses[2048:]
        mapping_path_received(odom,'/Odometry')
    node.create_subscription(Odometry,'/Odometry',odometry_received,input_qos)

    def stable(status):
        state = window.check(node,diag.processes(FACTORY),time.monotonic())
        if not SSH_ENV or status!='原厂雷达驱动运行中' or not state['ready']:
            raise ValueError('传感器数据未就绪或 SSH 原环境不可用')
        return dict(state,observer_pid=os.getpid())

    def sensors(status):
        programs = [read_args(p) for p in Path('/proc').iterdir() if p.name.isdigit()]
        try:
            mapping_sensors(node,jobs,status,programs)
        except ValueError as error:
            raise ValueError('SENSOR_CHECK_FAILED · '+str(error)) from error

    node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', status_received,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    node.create_subscription(PoseWithCovarianceStamped,'/initialpose',lambda m:localization.initial_requested_now((m.header.stamp.sec,m.header.stamp.nanosec)),10)
    node.create_subscription(ScanMatchingStatus,'/status',lambda m:localization.matching_received(m.has_converged,float(m.matching_error),float(m.inlier_fraction)),input_qos)

    def matched():
        if not selected['name'] or not actual_map[0] or not same_grid(selected['map'], actual_map[0]['descriptor']):
            return False
        try:
            return runtime_pcd[0]==str(named.map_file_paths(FACTORY,selected['name'])['pcd'])
        except (OSError, ValueError):
            return False

    def mapping_protects_maps():
        return (jobs.active('mapping') or native_mapping[0] is not None
                or next((FACTORY/'system').glob('map_hold_*'), None) is not None)

    def require_navigation(command):
        if mapping_protects_maps():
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
        if navigation_runtime[0]['idle']:
            reply(command,True,'已确认导航进程退出，无需重复取消')
            return
        if not cancel_client.service_is_ready():
            reply(command, False, '原厂取消接口不可用；请使用遥控器确认停止')
            return
        future = cancel_client.call_async(CancelGoal.Request())  # Official all-current-goals cancellation.
        cancel_requests[command['id']] = (command,future,time.monotonic())
        def done(value):
            if cancel_requests.pop(command['id'],None) is None:return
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

    def other_velocity_publishers():
        return [info.node_name for topic in ('/cmd_vel','/cmd_vel_corrected')
                for info in node.get_publishers_info_by_topic(topic)
                if info.node_name not in ('lite3_ui_manual_guard',node.get_name())]

    def handle_manual(command):
        # This path never waits for the ROS executor's filesystem/DBus scans.
        ident=command.get('id')
        if (command.get('epoch')!=epoch or stopping.is_set() or not isinstance(ident,str)
                or not ident or len(ident)>64):raise ValueError('手动指令会话或请求编号无效')
        if command['op']=='manual_disable':
            reason=command.get('release_reason','已释放人工接管')
            if not isinstance(reason,str) or len(reason)>120:reason='已释放人工接管'
            manual.stop(reason);reply(command,True,'已请求归零并释放人工接管');return
        if other_velocity_publishers():
            manual.stop('检测到其他速度发布者，手动控制已停止');raise ValueError(manual.reason)
        try:manual.drive(command)
        except ValueError:
            manual.stop('手动指令过期或无效，已停止');raise

    def require_manual():
        # Takeover ends the navigation launch through the existing cancellation
        # flow. No new mux, bypass UDP sender or changes to factory nodes.
        if not navigation_observation(jobs.active('navigation'))['idle']:
            raise ValueError('原厂导航或巡航仍在运行，请等待取消及进程退出')
        if mapping_protects_maps():raise ValueError('建图中不启用键盘接管')
        others=other_velocity_publishers()
        if others:raise ValueError('仍检测到速度发布者：'+', '.join(sorted(set(others))))
        subscriptions=node.get_subscriptions_info_by_topic('/cmd_vel')
        if not any(i.node_name=='motion_sender' and i.topic_type=='geometry_msgs/msg/Twist' for i in subscriptions):
            raise ValueError('原厂 motion_sender /cmd_vel 接口尚不可用')
        motion=[args for p in Path('/proc').iterdir() if p.name.isdigit()
                for args in [read_args(p)] if args and Path(args[0]).name=='jetson2motion'
                and args[0].startswith(str(FACTORY/'transfer/install')+'/')]
        if len(motion)!=1:raise ValueError('无法确认唯一原厂运动接口进程')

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
        if manual.busy and operation not in READ_ONLY_MANUAL:
            raise ValueError('人工接管尚未释放，请先退出手动控制')
        if navigation_stop[0]['phase']=='stopping' and operation not in ('ping','cancel','stop_navigation','refresh_mapping','verify_map','select_map'):
            raise ValueError('原厂导航正在退出，请等待进程确认后再操作')
        if operation == 'manual_enable':
            if command.get('operator_confirmed') is not True:raise ValueError('请先现场确认净空和遥控器控制模式')
            require_manual()
            if zero_pub[0] is None:zero_pub[0]=node.create_publisher(Twist,'/cmd_vel',input_qos)
            manual.start(ticket=command.get('_manual_generation'));reply(command,True,'等待独立手动控制看门狗就绪')
        elif operation == 'manual_drive':
            handle_manual(command)
        elif operation == 'manual_disable':
            handle_manual(command)
        elif operation == 'ping':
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
            mapping_state[0] = {**mapping.snapshot(), 'start_supported': True, 'reason': '先备份默认 PCD，再由原厂 Faster-LIO 写入'}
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
                    missing = []
                    identities = {}
                    paths = named.map_file_paths(FACTORY,selected_name)
                    for suffix,path in paths.items():
                        if path.is_symlink():
                            raise ValueError('机载地图含符号链接，拒绝自动补齐')
                        if not path.exists():
                            missing.append(suffix)
                            continue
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
                    conflicts = [k for k,v in result.items() if v!=expected[k]]
                    if conflicts:
                        reply(command,False,'机载同名文件内容不同，拒绝覆盖 '+', '.join(conflicts))
                        return
                    if missing:
                        if paths['pcd'].parent == FACTORY/'system/map':
                            reply(command,False,'机载缺少 '+', '.join(missing),missing=missing)
                        else:
                            reply(command,False,'机载独立地图目录缺少 '+', '.join(missing))
                        return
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
            if navigation_stop[0]['phase']=='stopping':raise ValueError('正在等待原厂导航进程退出，请勿重复加载')
            if not files_verified[0]:raise ValueError('请先核验所选地图三件套')
            if mapping_protects_maps() or jobs.active('task') or remote_goals[0] or goal_pending[0]:raise ValueError('请先结束建图或当前任务')
            if factory_runtime[0]:
                if not matched():raise ValueError('正在运行其他地图；请先结束当前导航，再加载所选地图')
                reply(command,True,'原厂导航已加载当前地图；请设置初始位姿')
            else:
                named.require_idle()
                ensure_lidar(FACTORY,PROJECT,jobs,[read_args(p) for p in Path('/proc').iterdir() if p.name.isdigit()])
                entry=prepare_navigation(FACTORY,PROJECT,jobs,selected['name'])
                navigation_runtime[0]['idle']=False
                navigation_stop[0]={'phase':'idle'}
                reply(command,True,'已请求加载所选地图与原厂定位导航；不下发导航目标',job=entry)
        elif operation in ('prepare_mapping','start_mapping'):
            if (remote_goals[0] or goal_pending[0] or jobs.active('task') or external_task_running()
                    or factory_runtime[0] or not navigation_observation(jobs.active('navigation'))['idle']):
                raise ValueError('请先结束当前导航或巡航，再开始建图')
            try:
                if operation=='prepare_mapping':
                    if not SSH_ENV or jobs.active('mapping'):
                        raise ValueError('建图运行中或 SSH 环境不可用')
                    with named.SessionLock(PROJECT):
                        named.require_idle()
                        import factory_isolated_mapping as isolation
                        isolation.check_conflicts()
                        isolation.factory_inputs(FACTORY)
                        sensors(lidar_status(FACTORY))
                    reply(command,True,'已请求准备原厂雷达，等待连续数据')
                    return
                stable(lidar_status(FACTORY))
                entry = mapping.start(command['name'], command.get('operator_confirmed'), stable)
            except (ValueError, RuntimeError, OSError) as error:
                reply(command, False, '建图检查失败 · '+str(error))
                return
            mapping_state[0] = mapping.snapshot()
            reply(command, True, '已请求原厂建图，正在准备；请保持机器人静止，直到界面提示可以开始移动',
                  job=entry)
        elif operation == 'stop_mapping':
            mapping_state[0] = mapping.stop()
            reply(command, True, '正在正常退出 Faster-LIO 并保存 PCD，请等待完成', mapping=mapping_state[0])
        elif operation == 'initialpose':
            if not files_verified[0] or mapping_protects_maps() or not factory_runtime[0] or not matched() or jobs.active('task') or remote_goals[0] or goal_pending[0]:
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
            goal_generation[0]+=1
            generation=goal_generation[0]
            goal_summary[0] = {'state': '等待原厂接受'}
            def feedback(value):
                if generation!=goal_generation[0]:return
                distance = getattr(value.feedback, 'distance_remaining', None)
                if distance is not None and math.isfinite(distance):
                    goal_summary[0] = {'state': '执行中', 'distance_remaining': float(distance)}
            future = action_client.send_goal_async(goal, feedback_callback=feedback)
            def accepted(value):
                if generation!=goal_generation[0]:return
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
                        if generation!=goal_generation[0]:return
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
            if manual.busy:manual.stop('取消人工接管，已请求归零')
            if external_task_running():
                raise ValueError('发现其他终端启动的原厂 Task；请先在原终端正常退出，未取消或接管其进程')
            jobs.stop('task')
            if jobs.active('task'):
                cancel_waiting[0] = (command, time.monotonic())
            else:
                cancel_now(command)
        elif operation == 'stop_navigation':
            if navigation_runtime[0]['idle']:
                reply(command,True,'已确认原厂导航退出；请重新加载地图并设置初始位姿')
                return
            if navigation_stop[0]['phase']=='stopping':
                reply(command,True,'原厂导航正在正常退出，继续等待进程确认')
                return
            if jobs.active('task') or external_task_running() or goal_pending[0] or remote_goals[0]:
                raise ValueError('请先取消目标/巡航并确认实体静止')
            if len(launch_candidates())!=1:
                raise ValueError('无法确认唯一原厂导航启动入口，不停止未知进程')
            pid = request_navigation_stop()
            navigation_stop[0]={'phase':'stopping','pid':pid,'started':time.monotonic()}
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
        if not manual.busy and zero_pub[0] is not None:
            node.destroy_publisher(zero_pub[0]);zero_pub[0]=None
        for name,client in lifecycle_clients.items():
            previous=lifecycle_pending.get(name)
            if previous and previous[0].done():
                try:
                    lifecycle_states[name]=previous[0].result().current_state.label
                    lifecycle_seen[name]=now
                except Exception:lifecycle_states[name]='unavailable'
                lifecycle_pending.pop(name,None)
            elif previous and now-previous[1]>2:
                client.remove_pending_request(previous[0]);lifecycle_pending.pop(name,None);lifecycle_states[name]='unavailable'
            if name not in lifecycle_pending and now-lifecycle_last.get(name,-100)>1 and client.service_is_ready():
                lifecycle_last[name]=now
                lifecycle_pending[name]=(client.call_async(GetState.Request()),now)
            if now-lifecycle_seen.get(name,-1e9)>2.5:lifecycle_states[name]='unavailable'
        for ident,(command,future,started) in list(cancel_requests.items()):
            if now-started>3:
                cancel_requests.pop(ident,None)
                cancel_client.remove_pending_request(future)
                reply(command,False,'原厂取消接口3秒未应答；未确认停止，请核查现场和导航进程')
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
        observation = window.check(node,diag.processes(FACTORY),now)
        try:
            diag.write(observer,dict(mono=now,status=observation,
                **{k:[r for r in q if now-r[0]<=6] for k,q in window.rows.items()}))
        except OSError:
            observation.update(cache_error=True,ready=False,last_reason='外部观测缓存不可写，请检查 /dev/shm')
        if mapping_state[0].get('active'):
            mapping_state[0].update(mapping.snapshot())
            if mapping_state[0].get('phase') in ('checking','sensors_ready') and observation['ready'] and inputs_ready(node, samples, now):
                marker = Path(mapping_state[0]['job'])/'inputs.ready'
                expected = diag.read(marker.parent/'mapping/sensor_snapshot.json')
                if expected.get('identity')==observation['identity']:
                    atomic_json(marker, samples)
                else:
                    marker.unlink(missing_ok=True)
            elif mapping_state[0].get('phase') in ('checking','sensors_ready'):
                (Path(mapping_state[0]['job'])/'inputs.ready').unlink(missing_ok=True)
        task_external=external_task_running()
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
              'initialpose_ready':not navigation_runtime[0]['idle'] and initial_pub.get_subscription_count()>0,
              'runtime_pcd':runtime_pcd[0], 'navigation_stoppable':len(launch_candidates())==1,
              'navigation_runtime':navigation_runtime[0], 'navigation_stop':navigation_stop[0],
              'navigation_active':not navigation_runtime[0]['idle'] and all(lifecycle_states.get(k)=='active' for k in lifecycle_clients),
              'action_ready': not navigation_runtime[0]['idle'] and action_client.server_is_ready(), 'active_goal': remote_goals[0] or goal_pending[0],
              'task_running': jobs.active('task') or task_external,
              'task_external': task_external, 'navigation_owned': jobs.active('navigation'),
              'manual_control':manual.snapshot(),
              'battery_percent': battery[0] if now-battery_seen[0] < 5 else None,
              'battery_topics': battery_topics,
              'goal': goal_summary[0], 'path': paths[0], 'time_synchronized': time_sync[0],
              'factory_runtime': factory_runtime[0], 'factory_runtime_reason': factory_runtime[1],
              'mapping': mapping_state[0], 'mapping_native': native_mapping[0] is not None,
              'mapping_lidar': lidar_state[0], 'motion_receiver': 'motion_receiver' in node.get_node_names(),
              'sensor_window':observation, 'mapping_inputs': {k: now-v < (2 if k == 'lidar' else 1) for k, v in sensor_seen.items()},
              'jobs': jobs.records, 'queue': tx.snapshot()})

    def discover():
        programs = [(p.name, read_args(p)) for p in Path('/proc').iterdir() if p.name.isdigit()]
        native_mapping[0] = factory_mapping_pid(programs)
        lidar_state[0] = lidar_status(FACTORY)
        factory_runtime[:] = factory_process_status(FACTORY, [args for _, args in programs])
        navigation_runtime[0]=navigation_observation(jobs.active('navigation'))
        if navigation_runtime[0]['idle']:
            if goal_pending[0] or remote_goals[0]:goal_generation[0]+=1
            goal_pending[0]=remote_goals[0]=False
            goal_handle[0]=None;paths[0]=[];pose[0]=None;pose_seen[0]=0.;runtime_pcd[0]=''
            lifecycle_states.clear();lifecycle_seen.clear()
            for name,(future,_) in list(lifecycle_pending.items()):
                lifecycle_clients[name].remove_pending_request(future)
            lifecycle_pending.clear()
            if map_parameter_pending[0]:
                map_parameter.remove_pending_request(map_parameter_pending[0][0]);map_parameter_pending[0]=None
            goal_summary[0]={'state':'导航进程已退出'}
            localization.stable=0;localization.status_seen=-1e9;localization.tf_seen=-1e9
            if navigation_stop[0]['phase']=='stopping':navigation_stop[0]={'phase':'complete'}
        elif navigation_stop[0]['phase']=='stopping' and time.monotonic()-navigation_stop[0]['started']>20:
            navigation_stop[0]={'phase':'timeout','reason':'20秒后仍有导航进程，未强制结束；请检查机载日志'}
        mapping_state[0] = {**mapping.snapshot(), 'start_supported': True, 'reason': '先备份默认 PCD，再由原厂 Faster-LIO 写入'}
        try:
            time_sync[0] = subprocess.run(['timedatectl', 'show', '-p', 'NTPSynchronized', '--value'],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, timeout=1).stdout.strip() == 'yes'
        except (OSError, subprocess.TimeoutExpired):
            time_sync[0] = False
        for topic, types in node.get_topic_names_and_types():
            if 'sensor_msgs/msg/BatteryState' in types and topic not in battery_subs:
                battery_subs[topic] = node.create_subscription(BatteryState, topic, battery_received, qos_profile_sensor_data)
                battery_topics.append(topic)

    manual_worker=ManualWorker(manual,handle_manual,
        lambda event:emit(event,key='manual_control',control=True),
        lambda command,error:reply(command,False,str(error)),stopping)
    manual_thread=threading.Thread(target=manual_worker.run,name='manual-heartbeat',daemon=True)
    threads = [threading.Thread(target=reader, daemon=True), threading.Thread(target=writer, daemon=True),manual_thread]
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
        manual_thread.join(timeout=2)
        manual.close()
        observer.unlink(missing_ok=True)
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
