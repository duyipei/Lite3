"""Read-only observer of the adapter's existing /imu/data subscription (no ROS imports)."""
from collections import deque, namedtuple
import csv
import json
import math
import os
from pathlib import Path
import re
import tempfile
import time
import uuid

import numpy as np

# Transport limits only. Physical limits must come from a measured static reference.
WINDOW = 5.0
MIN_SPAN = 3.0
MAX_GAP = 0.25
WAIT_SECONDS = 15
REVIEW_SECONDS = 30
CAPACITY = 4096
# Values in raw message units, angles in degrees. Provide all keys in each group
# together. body_from_sensor maps column vectors to the calibrated body axes.
CALIBRATION = dict(
    frame_id=None, acc_unit=None, gyro_unit=None,
    gravity_range=None, acc_std_max=None, norm_std_max=None,
    gyro_std_max=None, gyro_mean_norm_max=None,
    body_from_sensor=None, upright_sign=None,
    reference_deg=None, tolerance_deg=None,
    orientation_body_verified=False, orientation_tolerance_deg=None,
)
Sample = namedtuple('Sample', 'sec nanosec received frame acc gyro quat covariance')


def sample(msg, now):
    def xyz(v):
        return (v.x, v.y, v.z)
    h = msg.header
    return Sample(h.stamp.sec, h.stamp.nanosec, now, h.frame_id,
                  xyz(msg.linear_acceleration), xyz(msg.angular_velocity),
                  xyz(msg.orientation) + (msg.orientation.w,), tuple(msg.orientation_covariance))


def stamp(row):
    return row.sec * 1000000000 + row.nanosec


def angles(v):
    x, y, z = v
    return [math.degrees(math.atan2(y, z)), math.degrees(math.atan2(-x, math.hypot(y, z)))]


def difference(a, b):
    return [abs((x-y+180) % 360-180) for x, y in zip(a, b)]


def quaternion_angles(row):
    c = row.covariance
    if len(c) != 9 or c[0] == -1:
        return None, '姿态不可用'
    if not all(map(math.isfinite, c + row.quat)) or min(c[::4]) < 0:
        return None, '姿态或协方差无效'
    if not math.isclose(sum(x*x for x in row.quat), 1, abs_tol=1e-4):
        return None, '四元数未归一化'
    if not any(c):
        return None, '姿态协方差未知'
    x, y, z, w = row.quat
    return angles([2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]), None


def evaluate(rows, now, config):
    """Never infer units, mounting, or standing reference from the current window."""
    out = dict(status='REJECT', reasons=[], samples=len(rows), duration_s=0.,
               stability='未通过', level='未标定', calibrated=False)
    errors = out['reasons']
    if not rows:
        errors.append('未收到 IMU')
        return out
    first, last = rows[0], rows[-1]
    span = last.received-first.received
    out.update(frame_id=last.frame, start_monotonic=first.received, end_monotonic=last.received,
               start_stamp_ns=stamp(first), end_stamp_ns=stamp(last), duration_s=span)
    if any(not all(map(math.isfinite, r.quat + r.covariance)) for r in rows):
        errors.append('四元数或协方差含 NaN/Inf')
    if len(rows) < 2 or span < MIN_SPAN:
        errors.append('连续样本不足 3 秒')
    if not 0 <= now-last.received <= MAX_GAP:
        errors.append('IMU 更新中断')
    if (not last.frame.strip() or any(r.frame != last.frame for r in rows)
            or (config['frame_id'] and config['frame_id'] != last.frame)):
        errors.append('IMU frame_id 缺失、变化或与标定不符')
    if any(r.sec < 0 or not 0 <= r.nanosec < 10**9 or stamp(r) <= 0 for r in rows):
        errors.append('IMU 时间戳非法')
    if len(rows) > 1:
        dt = np.diff([stamp(r) for r in rows]) / 1e9
        rx = np.diff([r.received for r in rows])
        out.update(max_gap_s=float(dt.max()), max_receive_gap_s=float(rx.max()))
        if min(dt.min(), rx.min()) <= 0:
            errors.append('时间戳倒退或重复')
        else:
            out['median_hz'] = 1 / float(np.median(dt))
        if max(dt.max(), rx.max()) > MAX_GAP or abs(dt.sum()-span) > MAX_GAP:
            errors.append('IMU 时间间隔或时间跨度异常')
    a = np.array([r.acc for r in rows], dtype=float)
    g = np.array([r.gyro for r in rows], dtype=float)
    if not np.isfinite(a).all() or not np.isfinite(g).all():
        errors.append('加速度或角速度含 NaN/Inf')
        return out
    norm = np.linalg.norm(a, axis=1)
    mean = a.mean(axis=0)
    out.update(acc_mean=mean.tolist(), acc_std=a.std(axis=0).tolist(),
               norm_mean=float(norm.mean()), norm_std=float(norm.std()),
               gyro_mean=g.mean(axis=0).tolist(), gyro_std=g.std(axis=0).tolist(),
               acc_unit=config['acc_unit'] or '原值', gyro_unit=config['gyro_unit'] or '原值')
    if not np.isfinite(norm).all() or not np.isfinite(g.std(axis=0)).all():
        return dict(status='REJECT', reasons=['IMU 数值溢出'], samples=len(rows),
                    duration_s=span, stability='未通过', level='未标定')
    if not np.all(norm) or not np.linalg.norm(mean):
        errors.append('重力方向不可估计')
    if errors:
        return out

    warnings = []
    limits = ('frame_id','acc_unit','gyro_unit','gravity_range','acc_std_max',
              'norm_std_max','gyro_std_max','gyro_mean_norm_max')
    if all(config[k] is not None for k in limits):
        lo, hi = config['gravity_range']
        if not lo <= out['norm_mean'] <= hi:
            warnings.append('加速度模长偏离静止基准')
        if max(out['acc_std']) > config['acc_std_max'] or out['norm_std'] > config['norm_std_max']:
            warnings.append('加速度波动超限')
        if max(out['gyro_std']) > config['gyro_std_max']:
            warnings.append('角速度波动超限')
        if np.linalg.norm(out['gyro_mean']) > config['gyro_mean_norm_max']:
            warnings.append('持续角速度超限')
        out['stability'] = '警告' if warnings else '通过'
    else:
        warnings.append('单位或静止阈值未标定')
        out['stability'] = '未标定'

    out['tilt_deg'] = math.degrees(math.atan2(math.hypot(*mean[:2]), abs(mean[2])))
    # Report signed raw-axis estimates under an explicit +Z convention only.
    out['raw_deg'] = angles(mean)
    out['angle_frame'] = '传感器假设 +Z 向上'
    out['roll_deg'], out['pitch_deg'] = out['raw_deg']
    rotation = config['body_from_sensor']
    if (config['frame_id'] and config['acc_unit'] and config['upright_sign'] in (-1, 1)
            and rotation is not None):
        rot = np.asarray(rotation, dtype=float)
        if (rot.shape != (3, 3) or not np.allclose(rot.T @ rot, np.eye(3))
                or not np.isclose(np.linalg.det(rot), 1)):
            out['reasons'] = ['安装旋转配置无效']
            return out
        body = angles(rot @ mean * config['upright_sign'])
        out.update(roll_deg=body[0], pitch_deg=body[1], angle_frame='机身静态估计')
        if config['reference_deg'] is not None and config['tolerance_deg'] is not None:
            if (len(config['reference_deg']) != 2 or len(config['tolerance_deg']) != 2
                    or not all(math.isfinite(k) for k in config['reference_deg'])
                    or not all(math.isfinite(k) and k >= 0 for k in config['tolerance_deg'])):
                out['reasons'] = ['水平参考配置无效']
                return out
            delta = difference(body, config['reference_deg'])
            out.update(calibrated=True, reference_error_deg=delta)
            if out['stability'] != '通过':
                out['level'] = '已标定，稳定性待核实'
            elif any(d > t for d,t in zip(delta, config['tolerance_deg'])):
                warnings.append('姿态偏离站立基准')
                out['level'] = '偏离基准'
            else:
                out['level'] = '符合基准'
    if not out['calibrated']:
        warnings.append('轴向、安装或站立基准未标定')
    estimates = [quaternion_angles(r) for r in rows]
    problem = next((error for _,error in estimates if error), None)
    if problem:
        warnings.append(problem + '，未使用四元数')
    elif (config['orientation_body_verified'] and config['orientation_tolerance_deg'] is not None
          and out['calibrated'] and out['stability'] == '通过'):
        delta = np.median([difference(v, body) for v,_ in estimates], axis=0)
        out['orientation_error_deg'] = delta.tolist()
        if max(delta) > config['orientation_tolerance_deg']:
            warnings.append('四元数与重力方向不一致')
    else:
        warnings.append('四元数参考系或比对条件未核实')
    out.update(status='WARNING' if warnings else 'READY', reasons=warnings)
    return out


def write_samples(path, rows):
    with path.open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow('stamp_ns relative_time frame_id acc_x acc_y acc_z gyro_x gyro_y gyro_z sec nanosec received_monotonic qx qy qz qw'.split()
                        + ['cov_%d'%i for i in range(9)])
        for r in rows:
            writer.writerow([stamp(r), r.received-rows[0].received, r.frame, *r.acc, *r.gyro,
                             r.sec, r.nanosec, r.received, *r.quat, *r.covariance])


def environment(env):
    keys = ('ROS_DISTRO','ROS_DOMAIN_ID','RMW_IMPLEMENTATION','ROS_LOCALHOST_ONLY',
            'AMENT_PREFIX_PATH','LD_LIBRARY_PATH','OMP_NUM_THREADS','OPENBLAS_NUM_THREADS')
    return {**{k:env.get(k) for k in keys}, 'CYCLONEDDS_URI_set':bool(env.get('CYCLONEDDS_URI'))}


def save_json(path, contents):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(contents, ensure_ascii=False, indent=2, allow_nan=False))
    tmp.replace(path)


class Preflight:
    """One attempt per adapter. Only an explicit second command can consume it."""
    def __init__(self, results, config=None, clock=time.monotonic):
        self.results = Path(results)
        self.config = dict(CALIBRATION, **(config or {}))
        self.clock = clock
        self.buffer = deque(maxlen=CAPACITY)
        self.state = {}
        self.post = None

    def receive(self, msg):
        now = self.clock()
        row = sample(msg, now)
        self.buffer.append(row)
        while self.buffer and now-self.buffer[0].received > WINDOW:
            self.buffer.popleft()
        if self.state.get('phase') == 'waiting':
            if self.timeline['first_imu_monotonic'] is None:
                self.timeline['first_imu_monotonic'] = now
        if self.post is not None and len(self.post) < 16384:
            self.post.append(row)

    def begin(self, name, click_ns, ensure):
        if self.state.get('phase') in ('waiting','review') or self.post is not None:
            raise ValueError('预检查或启动诊断尚未结束，请勿重复操作')
        now = self.clock()
        self.job = Path(tempfile.mkdtemp(prefix='factory_console_mapping_',dir=str(self.results)))
        self.audit = self.job/'mapping_audit'
        self.audit.mkdir(mode=0o700)
        (self.job/'COLCON_IGNORE').touch()
        self.state = dict(name=name, phase='waiting', attempt=uuid.uuid4().hex,
                          reasons=['等待雷达和 IMU 更新'], samples=0)
        self.timeline = dict(ui_click_unix_ns=click_ns, request_monotonic=now,
                             first_imu_monotonic=None, preflight_start_monotonic=None,
                             faster_lio_started_unix=None,
                             request_unix_ns=time.time_ns(), imu_initial_done_log=None,
                             launch_start_ticks=None, launch_observed_monotonic=None)
        self.start = None
        self.review = None
        self.rows = []
        self.deadline = now + WAIT_SECONDS
        self.env = dict(adapter=environment(os.environ), launch=None)
        try:
            info = ensure()
            self.timeline.update(lidar_action='reused' if info.get('reused') else
                                 ('already_starting' if info.get('already_starting') else 'start_requested'),
                                 lidar_action_monotonic=self.clock())
            self.persist()
        except Exception as exc:
            self.reject('雷达准备或诊断保存失败：'+type(exc).__name__)
            raise

    def persist(self):
        save_json(self.audit/'startup_timeline.json', self.timeline)
        save_json(self.audit/'ros_environment.json', self.env)
        save_json(self.audit/'imu_preflight.json', dict(self.state, calibration=self.config))
        write_samples(self.audit/'imu_preflight.csv', self.rows)

    def reject(self, reason):
        self.state.update(status='REJECT', phase='failed',
                          reasons=list(dict.fromkeys(self.state['reasons']+[reason])))
        self.timeline['rejected_monotonic'] = self.clock()
        self.timeline.setdefault('preflight_done_monotonic', self.timeline['rejected_monotonic'])
        self.persist()

    def update(self, lidar_seen):
        now = self.clock()
        if self.post is not None:
            self.observe(now)
            return
        phase = self.state.get('phase')
        if phase not in ('waiting','review'):
            return
        new_lidar = lidar_seen > self.timeline['request_monotonic'] and now-lidar_seen < 2
        if self.start is None and new_lidar and self.timeline['first_imu_monotonic'] is not None:
            self.start = max(self.timeline['first_imu_monotonic'], lidar_seen)
            self.timeline['preflight_start_monotonic'] = self.start
        start = self.start if self.start is not None else self.timeline['request_monotonic']
        self.rows = [r for r in self.buffer if r.received >= max(start, now-WINDOW)]
        result = evaluate(self.rows, now, self.config)
        self.state = dict(result, name=self.state['name'], attempt=self.state['attempt'], phase=phase)
        if now >= self.deadline:
            self.reject('确认已过期，请重新预检' if phase=='review' else
                        '等待雷达超时，请重新预检' if not new_lidar else '等待 IMU 超时，请重新预检')
            return
        if self.start is None:
            self.state.update(status=None, reasons=['等待新的雷达和 IMU 数据'])
            return
        if not new_lidar:
            self.reject('雷达更新中断')
            return
        if phase == 'waiting' and now-self.start < MIN_SPAN + MAX_GAP:
            self.state.update(status=None, reasons=['正在采集连续 IMU 数据'])
            return
        if result['status'] == 'REJECT':
            self.reject('数据无效，请重新预检')
            return
        signature = (result['frame_id'], result['status'], tuple(result['reasons']))
        if self.review is not None and signature != self.review:
            self.reject('检查条件变化，请重新预检')
            return
        if phase == 'waiting':
            self.review = signature
            self.state['phase'] = 'review'
            self.deadline = now + REVIEW_SECONDS
            self.timeline['preflight_done_monotonic'] = now
            self.persist()

    def launch(self, command, lidar_seen, start):
        if (self.state.get('phase') != 'review' or command.get('attempt') != self.state['attempt']
                or command.get('name') != self.state['name'] or command.get('operator_confirmed') is not True):
            raise ValueError('请确认静止并完成当前地图的预检查')
        self.update(lidar_seen)
        if self.state['phase'] != 'review':
            raise ValueError('；'.join(self.state['reasons']))
        warning = self.state['status'] == 'WARNING'
        if warning and command.get('warning_confirmed') is not True:
            raise ValueError('请核实预检查警告并明确确认')
        self.state.update(phase='consumed', warning_confirmed=warning, operator_confirmed=True)
        self.timeline.update(final_check_monotonic=self.clock(), start_click_unix_ns=command.get('click_ns'))
        try:
            self.persist()
            self.timeline['mapping_request_monotonic'] = self.clock()
            save_json(self.audit/'startup_timeline.json', self.timeline)
            entry = start(self.job)
        except Exception as exc:
            self.reject('启动失败：'+type(exc).__name__)
            raise
        self.timeline['startup_observer_begin_monotonic'] = self.clock()
        self.post = []
        self.offset = 0
        self.tail = b''
        self.until = self.clock()+30
        return entry

    def observe(self, now, closing=False):
        # Best effort only. Never change the child process or infer exec time from the click.
        if self.env['launch'] is None:
            try:
                pid = int((self.job/'launch.pid').read_text())
                proc = Path('/proc')/str(pid)
                args = (proc/'cmdline').read_bytes().split(b'\0')
                if os.fsencode(self.job/'factory_mapping.launch.py') in args and b'launch' in args:
                    ticks = int((proc/'stat').read_text().rsplit(')',1)[1].split()[19])
                    self.timeline.update(launch_pid=pid, launch_start_ticks=ticks,
                                         ticks_per_second=os.sysconf('SC_CLK_TCK'),
                                         launch_observed_monotonic=now)
                    pairs = (proc/'environ').read_bytes().decode(errors='replace').split('\0')
                    self.env['launch'] = environment(dict(p.split('=',1) for p in pairs if '=' in p))
            except (OSError, ValueError, IndexError):
                pass
        # ROS launch's own log reports the wall-clock time of process creation.
        # Restrict lookup to this job and never compare it with sensor header stamps.
        if self.timeline['faster_lio_started_unix'] is None:
            for path in (self.job/'ros_logs').glob('*/launch.log'):
                with path.open('rb') as f:
                    match = re.search(rb'(?m)^(\d+\.\d+) .*?\[run_mapping_online-\d+\]: process started with pid \[(\d+)\]', f.read(65536))
                if match:
                    self.timeline.update(faster_lio_started_unix=match[1].decode(),
                                         faster_lio_pid=int(match[2]))
                    break
        log = self.job/'mapping.log'
        if not self.timeline['imu_initial_done_log'] and log.is_file():
            with log.open('rb') as f:
                f.seek(self.offset)
                chunk = self.tail+f.read(262144)
                self.offset = f.tell()
                self.tail = chunk[-256:]
            match = re.search(rb'\[run_mapping_online-\d+\].{0,40}?(I\d{4} \d\d:\d\d:\d\d\.\d+)\s+\d+ imu_processing.cc:\d+\] IMU Initial Done',chunk)
            if match:
                self.timeline.update(imu_initial_done_log=match[1].decode(),
                                     imu_done_observed_monotonic=now)
                self.until = min(self.until, now+3)
        finish = closing or now >= self.until or len(self.post) >= 16384
        if finish:
            write_samples(self.audit/'imu_startup.csv', self.post)
            self.timeline.update(startup_end_monotonic=now, startup_samples=len(self.post),
                                 disconnected=closing, capacity_reached=len(self.post)>=16384)
            self.post = None
        save_json(self.audit/'startup_timeline.json', self.timeline)
        save_json(self.audit/'ros_environment.json', self.env)

    def poll(self, lidar_seen, closing=False):
        try:
            if closing and self.post is not None:
                self.observe(self.clock(), True)
            elif closing and self.state.get('phase') in ('waiting','review'):
                self.reject('连接结束，预检作废')
            else:
                self.update(lidar_seen)
        except Exception as exc:
            # Do not let telemetry or storage failures terminate the ROS adapter.
            self.post = None
            if self.state.get('phase') == 'consumed':
                self.state['reasons'] = self.state['reasons'] + ['启动诊断记录中断，请核对批次文件']
            else:
                self.state.update(phase='failed', status='REJECT', reasons=['预检或记录失败：'+type(exc).__name__])
