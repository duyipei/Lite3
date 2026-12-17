"""Passive UI observations, independent of the Faster-LIO filter. No ROS imports."""
from collections import deque
import hashlib
import json
import math
import os
from pathlib import Path
import pwd
import re
import shutil
import time

EXPECTED = dict(ROS_DISTRO='foxy', ROS_DOMAIN_ID='0', ROS_LOCALHOST_ONLY='0',
                RMW_IMPLEMENTATION='rmw_cyclonedds_cpp')
KEYS = tuple(EXPECTED) + ('PATH','AMENT_PREFIX_PATH','CMAKE_PREFIX_PATH','LD_LIBRARY_PATH',
                         'PYTHONPATH','ROS_LOG_DIR','OMP_NUM_THREADS','OPENBLAS_NUM_THREADS')
TOPICS = {
    'lidar': ('/rslidar_points','livox_lidar_publisher','sensor_msgs/msg/PointCloud2',
              'livox_ros_driver2_node','driver',.5),
    'imu': ('/imu/data','motion_receiver','sensor_msgs/msg/Imu','jetson2motion','transfer',.25)}
EVENTS = {'starting_loop':'starting loop','imu_done':'IMU Initial Done',
          'first_cloud':'[ mapping ]: In num:', 'empty_scan':'No point, skip this scan',
          'timeout_frame':'timeout frame','finishing':'finishing mapping',
          'saved':'current scan saved to','finish_done':'finish done'}

# Faster-LIO 的世界系固定在建图启动时的 IMU 参考系，初始化约 0.2 s 内的
# 运动会被写进整张地图。这里只做外部被动观测校验，不修改原厂滤波状态。
INIT_STATIC_PRE_SECONDS = 1.0
INIT_STATIC_POST_SECONDS = 3.0
INIT_STATIC_MIN_SAMPLES = 5
INIT_STATIC_GYRO_MEAN_MAX = 0.12      # rad/s
INIT_STATIC_GYRO_P95_MAX = 0.25       # rad/s
INIT_STATIC_ACC_NORM_MIN = 9.0        # m/s^2
INIT_STATIC_ACC_NORM_MAX = 10.6       # m/s^2
INIT_STATIC_ACC_STD_MAX = 0.35        # m/s^2
INIT_STATIC_TILT_MAX_DEG = 4.0        # 相对重力的初始俯仰/横滚


def write(path, data):
    tmp = path.with_name('.%s.%s.tmp' % (path.name,os.getpid()))
    with os.fdopen(os.open(tmp,os.O_WRONLY|os.O_CREAT|os.O_TRUNC|os.O_NOFOLLOW,0o600),'w') as f:
        f.write(json.dumps(data,ensure_ascii=False,allow_nan=False,separators=(',',':')))
    tmp.replace(path)


def read(path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return {}


def environment(env):
    out = {k:env.get(k) for k in KEYS}
    uri = env.get('CYCLONEDDS_URI')
    out['CYCLONEDDS_URI'] = 'sha256:'+hashlib.sha256(uri.encode()).hexdigest() if uri else None
    return out


def runtime():
    return dict(environment(os.environ), cwd=os.getcwd(), user=pwd.getpwuid(os.getuid()).pw_name,
                ros2=shutil.which('ros2'), observed=time.time())


def process(proc):
    fields = (proc/'stat').read_text().rsplit(')',1)[1].split()
    if fields[0] in ('Z','X'):
        raise ProcessLookupError
    age = float(Path('/proc/uptime').read_text().split()[0])-int(fields[19])/os.sysconf('SC_CLK_TCK')
    row = dict(pid=int(proc.name),ppid=int(fields[1]),pgid=int(fields[2]),start_ticks=fields[19],
               uptime=round(age,2),started=time.time()-age,
               cmdline=os.fsdecode((proc/'cmdline').read_bytes()).strip('\0').split('\0'))
    for key in ('exe','cwd'):
        try:
            row[key] = os.readlink(proc/key)
        except OSError:
            row[key] = 'unavailable'
    return row


def processes(root):
    result = {k:[] for k in TOPICS}
    for f in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            exe = Path(os.fsdecode(f.read_bytes().split(b'\0',1)[0]))
            for key, (_,_,_,binary,folder,_) in TOPICS.items():
                if exe.name == binary:
                    row = process(f.parent)
                    row['factory'] = root/folder in exe.parents
                    result[key].append(row)
        except (OSError,IndexError,ValueError):
            continue
    return result


def identity(rows):
    return {k:[[p['pid'],p['start_ticks']] for p in rows[k]] for k in TOPICS}


class Window:
    def __init__(self, seconds=30):
        self.seconds = int(seconds)
        if not 1 <= self.seconds <= 120:
            raise ValueError('传感器窗口需为 1–120 秒')
        self.rows = {k:deque(maxlen=64000) for k in TOPICS}
        self.since = None
        self.previous = None
        self.last_poll = None
        self.gaps = dict.fromkeys(TOPICS,0)
        self.reason = ''
        self.changes = deque(maxlen=32)
        self.started = time.monotonic()

    def reset(self, reason):
        self.since = None
        self.reason = reason

    def receive(self, key, msg, now):
        q = self.rows[key]
        h = msg.header
        stamp = h.stamp.sec*1000000000+h.stamp.nanosec
        data = []
        if key == 'imu':
            data = [x for v in (msg.linear_acceleration,msg.angular_velocity) for x in (v.x,v.y,v.z)]
        invalid = (not h.frame_id or stamp<=0 or not 0<=h.stamp.nanosec<10**9 or
                   (key=='imu' and h.frame_id!='base_link') or
                   (key=='lidar' and msg.width*msg.height<=0) or not all(map(math.isfinite,data)))
        gap = TOPICS[key][-1]
        if invalid or (q and (not 0<stamp-q[-1][1]<=gap*1e9 or now-q[-1][0]>gap or h.frame_id!=q[-1][2])):
            self.gaps[key]+=1
            self.reset(key+' 时间戳、帧或数据中断，重新计时')
            q.clear()
        if invalid:
            return False
        q.append([now,stamp,h.frame_id]+data)
        while q and now-q[0][0]>max(self.seconds+1,10):
            q.popleft()
        return True

    def check(self,node,procs,now):
        ids = identity(procs)
        if self.previous is not None and self.previous!=ids:
            self.changes.append(dict(time=time.time(),before=self.previous,after=ids))
            self.reset('传感器 PID 变化，重新计时')
        self.previous = ids
        if self.last_poll is not None and now-self.last_poll>1.5:
            self.reset('观测暂停，重新计时')
        self.last_poll = now
        result = {}
        valid = True
        for k,(topic,name,typ,_,_,gap) in TOPICS.items():
            q = self.rows[k]
            pubs = [(p.node_name,p.topic_type) for p in node.get_publishers_info_by_topic(topic)]
            ok = (len(procs[k])==1 and procs[k][0]['factory'] and pubs==[(name,typ)]
                  and len(q)>=2 and now-q[-1][0]<=gap)
            if not ok:
                self.reset('检查底盘通信 motion_receiver /imu/data' if k=='imu' else '检查原厂雷达 /rslidar_points')
                valid = False
            result[k] = dict(processes=procs[k],publishers=pubs,ok=ok,topic=topic,
                hz=round((len(q)-1)/max(.000001,q[-1][0]-q[0][0]),2) if ok else 0,
                header_hz=round((len(q)-1)*1e9/(q[-1][1]-q[0][1]),2) if ok else 0,
                frame=q[-1][2] if q else None,last_stamp_ns=q[-1][1] if q else None,
                interruptions=self.gaps[k],continuous=ok)
        if valid and self.since is None:
            self.since = now
        elapsed = now-self.since if valid else 0
        # ready 只表示当前两路传感器存在且数据新鲜，不再要求连续预热窗口。
        # seconds/stable 仅用于保留观测历史，不能作为建图启动门槛。
        return dict(result,identity=ids,seconds=self.seconds,stable=round(elapsed,2),ready=valid,
                    observed=time.time(),wait=now-self.started,changes=list(self.changes),last_reason=self.reason)


def cache(pid):
    return Path('/dev/shm/lite3-observer-%d-%d.json'%(os.getuid(),pid))


def events(path, result, offset=0):
    if not path.is_file():
        return offset
    with path.open('rb') as f:
        f.seek(offset)
        for raw in f:
            if not raw.endswith(b'\n'):
                break
            offset += len(raw)
            line = raw.decode(errors='replace')
            for key, marker in EVENTS.items():
                if marker in line:
                    if key not in result:
                        match = re.search(r'[IWEF](\d{4} \d\d:\d\d:\d\d\.\d+)',line)
                        result[key] = dict(log_time=match[1] if match else None, observed=time.time(),
                                           monotonic=time.monotonic(),
                                           line=line.strip()[:350], count=0)
                    result[key]['count']+=1
    return offset


def _imu_stats(rows):
    """汇总 IMU 行的加速度/角速度统计；rows 为 Window/Capture 的原始行。"""
    values = [r for r in rows if len(r) >= 9]
    if not values:
        return None
    n = len(values)
    acc = [[r[3], r[4], r[5]] for r in values]
    gyr = [[r[6], r[7], r[8]] for r in values]
    def stats(cols):
        means = [sum(row[i] for row in cols) / n for i in range(3)]
        stds = [math.sqrt(sum((row[i] - means[i]) ** 2 for row in cols) / n) for i in range(3)]
        return means, stds
    acc_mean, acc_std = stats(acc)
    gyr_mean, gyr_std = stats(gyr)
    acc_norms = [math.sqrt(row[0] ** 2 + row[1] ** 2 + row[2] ** 2) for row in acc]
    gyr_norms = sorted(math.sqrt(row[0] ** 2 + row[1] ** 2 + row[2] ** 2) for row in gyr)
    horizontal = math.hypot(acc_mean[0], acc_mean[1])
    tilt = math.degrees(math.atan2(horizontal, abs(acc_mean[2])))
    return dict(samples=n, acc_mean=acc_mean, acc_std=acc_std,
                acc_std_max=max(acc_std), acc_norm_mean=sum(acc_norms) / n,
                gyro_mean=gyr_mean, gyro_std=gyr_std,
                gyro_mean_norm=math.sqrt(sum(x * x for x in gyr_mean)),
                gyro_norm_p95=gyr_norms[int(0.95 * (n - 1))],
                tilt_deg=tilt)


def _static_failure(stage, stats):
    """返回指定时间窗不满足静止条件的内部原因列表。"""
    reasons = []
    if stats['gyro_mean_norm'] > INIT_STATIC_GYRO_MEAN_MAX:
        reasons.append(stage + '_gyro_mean')
    if stats['gyro_norm_p95'] > INIT_STATIC_GYRO_P95_MAX:
        reasons.append(stage + '_gyro_peak')
    if not INIT_STATIC_ACC_NORM_MIN <= stats['acc_norm_mean'] <= INIT_STATIC_ACC_NORM_MAX:
        reasons.append(stage + '_acc_norm')
    if stats['acc_std_max'] > INIT_STATIC_ACC_STD_MAX:
        reasons.append(stage + '_acc_std')
    return reasons


def initialization_static(rows, done_monotonic, now_monotonic=None):
    """检查 IMU 初始化前后是否保持静止。

    done_monotonic 是观测到原厂日志 `IMU Initial Done` 的本机单调时钟时间。
    初始化前 1 秒覆盖 Faster-LIO 真正采样重力的窗口，初始化后 3 秒确认
    操作员在界面显示可以移动之前没有提前移动。结果只标记校验状态，不
    修改 Faster-LIO 输入或输出。
    """
    if done_monotonic is None:
        return dict(state='waiting', reason='waiting_imu_done',
                    reason_text='等待 Faster-LIO 完成 IMU 初始化')
    now = time.monotonic() if now_monotonic is None else now_monotonic
    end = done_monotonic + INIT_STATIC_POST_SECONDS
    if now < end:
        return dict(state='checking', remaining=round(end - now, 2),
                    done_monotonic=done_monotonic,
                    post_seconds=INIT_STATIC_POST_SECONDS,
                    reason_text='IMU 初始化完成，静止校验中，请勿移动')
    pre_rows = [r for r in rows if done_monotonic - INIT_STATIC_PRE_SECONDS <= r[0] <= done_monotonic]
    post_rows = [r for r in rows if done_monotonic < r[0] <= end]
    pre = _imu_stats(pre_rows)
    post = _imu_stats(post_rows)
    reasons = []
    if not pre or pre['samples'] < INIT_STATIC_MIN_SAMPLES:
        reasons.append('pre_insufficient_samples')
    else:
        reasons.extend(_static_failure('pre', pre))
        if pre['tilt_deg'] > INIT_STATIC_TILT_MAX_DEG:
            reasons.append('pre_tilt')
    if not post or post['samples'] < INIT_STATIC_MIN_SAMPLES:
        reasons.append('post_insufficient_samples')
    else:
        reasons.extend(_static_failure('post', post))
    text = {
        'pre_insufficient_samples': '初始化前 IMU 样本不足',
        'post_insufficient_samples': '初始化后静止校验 IMU 样本不足',
        'pre_gyro_mean': '初始化前检测到持续角速度',
        'pre_gyro_peak': '初始化前检测到机身转动',
        'pre_acc_norm': '初始化前加速度模长异常',
        'pre_acc_std': '初始化前加速度波动过大',
        'pre_tilt': '初始姿态倾角过大',
        'post_gyro_mean': '静止校验期间检测到持续角速度',
        'post_gyro_peak': '静止校验期间检测到机身转动',
        'post_acc_norm': '静止校验期间加速度模长异常',
        'post_acc_std': '静止校验期间加速度波动过大',
    }
    reason_text = '；'.join(text.get(r, r) for r in reasons[:3])
    if reasons:
        reason_text = '初始化期间检测到运动或初始姿态异常：' + reason_text
    return dict(state='failed' if reasons else 'passed',
                reason=reasons[0] if reasons else '',
                reasons=reasons, reason_text=reason_text,
                done_monotonic=done_monotonic,
                checked_at=time.time(), pre_seconds=INIT_STATIC_PRE_SECONDS,
                post_seconds=INIT_STATIC_POST_SECONDS,
                pre=pre, post=post,
                thresholds=dict(gyro_mean_max=INIT_STATIC_GYRO_MEAN_MAX,
                                gyro_p95_max=INIT_STATIC_GYRO_P95_MAX,
                                acc_norm_min=INIT_STATIC_ACC_NORM_MIN,
                                acc_norm_max=INIT_STATIC_ACC_NORM_MAX,
                                acc_std_max=INIT_STATIC_ACC_STD_MAX,
                                tilt_max_deg=INIT_STATIC_TILT_MAX_DEG))


class Capture:
    """Merge limited rolling snapshots. Receipt time is monotonic on this host."""
    def __init__(self):
        self.rows = {k:deque(maxlen=32000) for k in TOPICS}
        self.start = time.monotonic()
        self.first = None
        self.last = {}
        self.lost = 0
        self.truncated = False

    def add(self, packet):
        if not packet or abs(time.monotonic()-packet['mono'])>2:
            self.lost+=1
            return
        self.first = self.first or packet['status']
        self.last = packet['status']
        for k,q in self.rows.items():
            for row in packet[k]:
                if row[0]>=self.start-5 and (not q or row[0]>q[-1][0]):
                    self.truncated |= len(q)==q.maxlen
                    q.append(row)

    def summary(self):
        q = self.rows['imu']
        out = dict(source='external /imu/data observer, not IMUInit',samples=len(q),
                   missing_polls=self.lost,headers={k:[[r[0],r[1]] for r in v] for k,v in self.rows.items()},
                   columns=['receive_monotonic_s','header_ns'],status='unavailable')
        if not q:
            return out
        means,stds = [],[]
        for col in zip(*(r[3:] for r in q)):
            avg = sum(col)/len(q)
            means.append(avg)
            stds.append(math.sqrt(sum((x-avg)**2 for x in col)/len(q)))
        out.update(status='external',truncated=self.truncated,origin_monotonic=self.start,
                   imu_columns=['receive_monotonic_s','header_ns','frame_id','ax','ay','az','gx','gy','gz'],
                   imu_rows=list(q),start_monotonic=q[0][0],end_monotonic=q[-1][0],
                   acc_mean=means[:3],acc_std=stds[:3],gyro_mean=means[3:],gyro_std=stds[3:],
                   norm_mean=sum(math.hypot(*r[3:6]) for r in q)/len(q),
                   monotonic=all(a[1]<b[1] for a,b in zip(q,list(q)[1:])),
                   interruptions=self.last['imu']['interruptions']-self.first['imu']['interruptions'])
        return out


def confirm_current(directory):
    prior = read(directory/'sensor_snapshot.json')
    packet = read(cache(prior['observer_pid']))
    current = packet.get('status',{})
    if (not current.get('ready') or current.get('identity')!=prior['identity']
            or not 0<=time.monotonic()-packet['mono']<1.5):
        raise ValueError('原厂 Launch 前传感器数据复核失败')
    write(directory/'sensor_snapshot.json',dict(current,observer_pid=prior['observer_pid'],
                                               requested=prior['observed']))


if __name__ == '__main__':
    import sys
    info = runtime()
    write(Path(sys.argv[1])/'runtime_environment.json',info)
    if (any(info[k]!=v for k,v in EXPECTED.items()) or info['cwd']!='/home/ysc'
            or info['ros2']!='/opt/ros/foxy/bin/ros2'
            or any(token in (info[k] or '') for k in KEYS for token in ('/navigation2-foxy/install','/nav/install'))):
        sys.exit('原厂环境不一致，请核对 runtime_environment.json')
    confirm_current(Path(sys.argv[1]))
