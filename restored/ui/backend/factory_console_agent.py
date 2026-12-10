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
from factory_console_map_service import MappingService, require_idle as mapping_idle

PROJECT = Path('/home/ysc/lite3_patrol_project')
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
            child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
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
    mapping_state = [mapping.snapshot()]
    sensor_seen, sensor_stamp = {'lidar': 0., 'imu': 0.}, {'lidar': 0, 'imu': 0}
    incoming = queue.Queue(maxsize=16)
    stopping = threading.Event()
    tx = DisplayQueue(max_bytes=4*1024*1024, max_events=64,
        diagnostic=lambda e: print('CONSOLE_QUEUE '+json.dumps(e), file=sys.stderr, flush=True))
    epoch = uuid.uuid4().hex
    tokens = InteractionTokens()
    client_lease = ClientLease()
    selected = {'name': '', 'map': None}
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
    node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', status_received,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def matched():
        return bool(actual_map[0] and same_grid(selected['map'], actual_map[0]['descriptor']))

    def require_navigation(command):
        if jobs.active('mapping'):
            raise ValueError('原厂建图或保存尚未结束，请勿同时导航')
        if command.get('operator_confirmed') is not True:
            raise ValueError('请人工核对定位、现场净空及遥控器自主模式')
        if not matched() or time.monotonic()-pose_seen[0] > 1.5:
            raise ValueError('机载地图未匹配或定位 TF 未更新')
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
            selected['name'] = validate_name(command['map_name'])
            selected['map'] = command['map']
            reply(command, True, '只选择地图；未启动或切换机载导航')
        elif operation == 'refresh_mapping':
            mapping_state[0] = mapping.snapshot()
            reply(command, True, '已读取原厂建图记录', mapping=mapping_state[0])
        elif operation == 'start_mapping':
            if goal_pending[0] or remote_goals[0] or jobs.active('task'):
                raise ValueError('请先正常取消目标/巡航并退出导航')
            now = time.monotonic()
            entry = mapping.start(command['name'], command.get('operator_confirmed'), time_sync[0],
                                  now-sensor_seen['lidar'] < 2, now-sensor_seen['imu'] < 1)
            mapping_state[0] = mapping.snapshot()
            reply(command, True, '已请求原厂 Faster-LIO；现场遥控扫图，结束后点击停止并保存', job=entry)
        elif operation == 'stop_mapping':
            mapping_state[0] = mapping.stop()
            reply(command, True, '已请求正常停止并保存；以 PCD 校验完成为准', mapping=mapping_state[0])
        elif operation == 'start_lidar':
            if any('livox_ros_driver2_node' in a for p in Path('/proc').iterdir() if p.name.isdigit()
                   for a in read_args(p)):
                raise ValueError('原厂雷达已运行，继续复用')
            script = FACTORY/'system/scripts/lidar/start_livox.sh'
            if not script.is_file():
                raise ValueError('原厂雷达入口不存在')
            entry = jobs.spawn('lidar', ['bash', str(script)], new_job('lidar'), str(script))
            reply(command, True, '已请求启动原厂雷达', job=entry)
        elif operation == 'start_navigation':
            if not selected['name'] or not time_sync[0]:
                raise ValueError('请先选择地图，并确认 Jetson 时间已同步')
            with named.SessionLock(PROJECT):
                mapping_idle(FACTORY, PROJECT)
                files = named.validate_named_files(FACTORY, selected['name'])
                from factory_rviz_state import load_local_map
                if not same_grid(load_local_map(files['yaml'])['descriptor'], selected['map']):
                    raise ValueError('所选本地地图与机载地图文件不一致')
                source = FACTORY/'nav/install/hdl_localization/share/hdl_localization/launch/lite_localization.launch.py'
                source_nav2 = FACTORY/'nav/install/dr_nav2/share/dr_nav2/launch/dr_nav2.launch.py'
                job = new_job('nav')
                nav2 = job/'native_nav2_headless.launch.py'
                nav2.write_text(named.headless_nav2_launch(source_nav2.read_text()))
                launch = job/'native_named.launch.py'
                launch.write_text(named.redirect_nav2_launch(named.rewrite_navigation_launch(
                    source.read_text(), files['pcd'], files['yaml']), nav2))
                entry = jobs.spawn('navigation', named.factory_command(FACTORY, 'navigation', launch), job, str(launch))
            reply(command, True, '已请求启动原厂 CPU NDT + Nav2；请设置初始位姿', job=entry)
        elif operation == 'initialpose':
            if jobs.active('mapping') or not factory_runtime[0] or not matched() or jobs.active('task') or remote_goals[0] or goal_pending[0]:
                raise ValueError('请先匹配地图并取消现有导航/巡航')
            p = point(command['point'])
            m = PoseWithCovarianceStamped()
            m.header.frame_id, m.header.stamp = 'map', node.get_clock().now().to_msg()
            m.pose.pose.position.x, m.pose.pose.position.y = p['x'], p['y']
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(p['yaw']/2), math.cos(p['yaw']/2)
            m.pose.covariance[0], m.pose.covariance[7], m.pose.covariance[35] = .25, .25, .0685
            initial_pub.publish(m)
            reply(command, True, '初始位姿已发到原厂 /initialpose；这不是定位成功确认')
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
            jobs.stop('task')
            if jobs.active('task'):
                cancel_waiting[0] = (command, time.monotonic())
            else:
                cancel_now(command)
        elif operation == 'stop_navigation':
            if jobs.active('task') or goal_pending[0] or remote_goals[0]:
                raise ValueError('请先取消目标/巡航并确认实体静止')
            stopped = jobs.stop('navigation')
            reply(command, stopped, '已请求退出本界面启动的原厂导航' if stopped else '不停止其他终端启动的导航')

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
        emit({'type': 'state', 'token': tokens.issue(), 'map_matches': matched(), 'selected_map': selected['name'],
              'pose': pose[0] if now-pose_seen[0] < 1.5 else None,
              'action_ready': action_client.server_is_ready(), 'active_goal': remote_goals[0] or goal_pending[0],
              'task_running': jobs.active('task'), 'navigation_owned': jobs.active('navigation'),
              'battery_percent': battery[0] if now-battery_seen[0] < 5 else None,
              'battery_topics': battery_topics,
              'goal': goal_summary[0], 'path': paths[0], 'time_synchronized': time_sync[0],
              'factory_runtime': factory_runtime[0], 'factory_runtime_reason': factory_runtime[1],
              'mapping': mapping_state[0],
              'mapping_inputs': {k: now-v < (2 if k == 'lidar' else 1) for k, v in sensor_seen.items()},
              'jobs': jobs.records, 'queue': tx.snapshot()})

    def discover():
        factory_runtime[:] = factory_process_status(FACTORY)
        mapping_state[0] = mapping.snapshot()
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
    emit({'type': 'hello', 'protocol': PROTOCOL, 'maps': available,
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
