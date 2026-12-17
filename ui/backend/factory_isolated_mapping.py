"""Use the installed Faster-LIO action with verified backup at the native output path."""
import os
from pathlib import Path
import re
import shutil
import signal
import time
import factory_mapping_orchestrator as flow
import subprocess
import mapping_diagnostics as diag
import factory_named_maps as named


def factory_inputs(factory):
    if Path(factory) != flow.ROOT:
        raise ValueError('原厂路径不匹配')
    hashes = {path: named.sha256(Path(path)) for path in flow.PINS}
    if hashes != flow.PINS:
        raise ValueError('原厂文件版本变化，请重新审计')
    return hashes


def prepare(factory, job):
    hashes = factory_inputs(factory)
    (job/'mapping').mkdir()
    named.write_record(job/'adapters.json', {k: flow.adapter(job,k) for k in flow.ACTIONS})
    return hashes


def mapping_command(factory, job):
    script = """source /opt/ros/foxy/setup.bash || exit 73
source "$1/slam/install/setup.bash" || exit 74
cd /home/ysc || exit 75
/usr/bin/python3 "$2/mapping_diagnostics.py" "$2/mapping" || exit 76
exec ros2 launch "$2/mapping.launch.py"
"""
    return ['/bin/bash', '-lc', script, 'factory-slam', str(factory), str(job)]


def mapping_environment(job):
    # Jobs.spawn supplied the SSH environment before the GUI sourced Nav2.
    return os.environ.copy()


def run_isolated(command, job, cwd=None):
    requested = False
    def stop(*unused):
        nonlocal requested
        requested = True

    previous = {sig: signal.signal(sig, stop) for sig in
                (signal.SIGINT, signal.SIGTERM)}
    previous[signal.SIGHUP] = signal.signal(signal.SIGHUP, signal.SIG_IGN)
    try:
        process = subprocess.Popen(command, cwd=str(cwd or job), start_new_session=True,
                                   env=mapping_environment(job))
        tracker = Tracker(job, "mapping", process)
        sent = False
        (job/'launch.pid').write_text(str(process.pid))
        while process.poll() is None:
            tracker.sample()
            if not sent and (requested or (job/'stop.request').exists()):
                pid = process.pid
                try:
                    if pid <= 1 or os.getsid(pid) != process.pid or os.getpgid(pid) != pid:
                        raise RuntimeError('无法核对本批次 ROS launch 进程组')
                    os.killpg(pid, signal.SIGINT)
                    sent = True
                except ProcessLookupError:
                    pass
            try:
                process.wait(timeout=.2)
            except subprocess.TimeoutExpired:
                pass
        # Even if the CLI exits first, keep the session lock until children exit.
        while session_running(process.pid):
            time.sleep(.2)
        tracker.finish()
        return process.returncode, sent
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def session_running(session):
    for path in Path('/proc').glob('[0-9]*/stat'):
        try:
            fields = path.read_text().rsplit(')', 1)[1].split()
            if int(fields[3]) == session and fields[0] not in ('Z', 'X'):
                return True
        except (OSError, IndexError, ValueError):
            continue
    return False


def verify_finish(job):
    markers = ['finishing mapping', 'current scan saved to '+str(flow.ROOT/'system/map/lite3.pcd'),
               'finish done', 'process has finished cleanly']
    index = 0
    with (job/'mapping.log').open(errors='replace') as log:
        for line in log:
            if not re.search(r'\[run_mapping_online-\d+\]', line):
                continue
            if 'process has died' in line:
                raise RuntimeError('Faster-LIO 进程异常退出')
            if index < len(markers) and markers[index] in line:
                index += 1
    if index != len(markers):
        raise RuntimeError('未确认 Finish() 完成，缺少 '+markers[index])


def preserve(path, backup):
    if not os.path.lexists(path):
        return None
    if path.is_symlink() or not path.is_file():
        raise ValueError('拒绝非普通文件 '+str(path))
    old = path.stat()
    digest = named.sha256(path)
    target = backup/path.name
    with path.open('rb') as source, target.open('xb') as stream:
        shutil.copyfileobj(source, stream)
        stream.flush()
        os.fsync(stream.fileno())
    if (named.sha256(target) != digest or named.sha256(path) != digest
            or path.is_symlink() or not os.path.samestat(path.stat(), old)):
        raise ValueError('备份核验失败')
    named.write_record(backup/(path.name+'.json'),dict(source=str(path),sha256=digest))
    # Clear the fixed name only after verification. An old file cannot pass Finish.
    path.rename(backup/('original_'+path.name))
    return str(target)


def run_capture(factory, project, name, job, expected, *, native_launch=False):
    factory, project, job = map(Path, (factory, project, job))
    source = factory/'system/map/lite3.pcd'
    cwd = Path.home()
    result_file = job/'mapping_result.json'
    timeline = {}
    record = dict(name=name, batch=job.name, source='factory_Faster-LIO', factory_inputs=expected,
                  cwd=str(cwd), path=str(source))

    def state(phase):
        timeline[phase] = time.time()
        record.update(phase=phase)
        timeline['events'] = diag.read(job/'mapping/events.json')
        named.write_record(job/'mapping/startup_timeline.json', timeline)
        named.write_record(result_file, record)

    with named.SessionLock(project):
        failure = 'SENSOR_CHECK_FAILED'
        try:
            state('checking')
            named.require_idle()
            wait_driver(factory, job)
            deadline = time.monotonic()+25
            while not (job/'inputs.ready').exists():
                if time.monotonic()>deadline or (job/'stop.request').exists():
                    raise RuntimeError('未确认持续的雷达与 IMU 数据，请检查原厂底盘通信')
                time.sleep(.1)
            state('sensors_ready')
            failure = 'MAPPING_START_FAILED'
            if factory_inputs(factory) != expected or source.parent.resolve()!=source.parent:
                raise RuntimeError('原厂文件或地图路径变化')
            check_conflicts()
            backup = job/time.strftime('backup_%Y%m%d_%H%M%S')
            backup.mkdir()
            traj = cwd/'Log/traj.txt'
            if traj.parent.is_symlink():
                raise ValueError('轨迹目录为链接')
            traj.parent.mkdir(exist_ok=True)
            if (job/'stop.request').exists():
                raise RuntimeError('启动已取消')
            named.require_idle()
            preserve(traj, backup)
            record['backup'] = preserve(source, backup)
            if abs(time.time()-(job/'inputs.ready').stat().st_mtime)>2:
                failure='SENSOR_CHECK_FAILED'
                raise RuntimeError('备份后未收到新鲜的传感器确认')
            snapshot = diag.read(job/'mapping/sensor_snapshot.json')
            if snapshot and diag.identity(diag.processes(factory)) != snapshot['identity']:
                failure='SENSOR_CHECK_FAILED'
                raise RuntimeError('传感器进程在启动前变化')
            if native_launch:
                # The terminal runner has already sourced Foxy and the SLAM overlay.
                diag.confirm_current(job/'mapping')
                command = ['ros2', 'launch', 'faster_lio', 'mapping_c16.launch.py']
            else:
                command = mapping_command(factory, job)
            if (job/'stop.request').exists() or os.path.lexists(source):
                raise RuntimeError('取消启动或输出路径冲突')
            record.update(started=time.time(), command=command)
            state('mapping')
            code, interrupted = run_isolated(command, job, cwd)
            record.update(returncode=code, operator_stopped=interrupted)
            if interrupted:
                failure = 'MAPPING_STOP_FAILED'
            if code != 0 or not interrupted:
                raise RuntimeError('原厂建图未正常退出，请检查 mapping.log')
            init_static = diag.read(job/'mapping/init_static.json')
            if init_static:
                record['init_static'] = init_static
            snapshot = diag.read(job/'mapping/sensor_snapshot.json')
            # The manual CLI records UI estimates but follows native initialization.
            if native_launch and snapshot:
                events = diag.read(job/'mapping/events.json')
                if not {'imu_done','first_cloud'}.issubset(events):
                    failure = 'MAPPING_INIT_FAILED'
                    raise RuntimeError('原厂初始化或首帧未确认，保留 PCD，不自动发布')
            elif snapshot and init_static.get('state') != 'passed':
                failure = 'INIT_STATIC_FAILED'
                detail = (init_static.get('reason_text') or init_static.get('reason')
                          or '未完成 IMU 初始化静止校验')
                raise RuntimeError('本次建图无效，请重新建图：' + detail)
            failure = 'PCD_SAVE_FAILED'
            verify_finish(job)
            if source.is_symlink() or not source.is_file():
                raise ValueError('未收到本批次 PCD')
            first = source.stat()
            points = named.validate_pcd(source, strict=True)
            if factory_inputs(factory) != expected:
                raise ValueError('原厂文件发生变化')
            record.update(finish_verified=True, points=points, bytes=source.stat().st_size,
                          sha256=named.sha256(source), trajectory=False)
            try:
                if not traj.is_symlink() and traj.is_file() and traj.stat().st_size:
                    shutil.copy2(traj,job/'Log/traj.txt')
                    record['trajectory'] = True
            except OSError as exc:
                record['trajectory_warning'] = str(exc)
            record['ended'] = time.time()
            last = source.stat()
            if (not os.path.samestat(first,last) or first.st_mtime_ns!=last.st_mtime_ns
                    or first.st_size!=last.st_size):
                raise ValueError('校验期间 PCD 发生变化')
            if native_launch:
                archive = job/(name+'.pcd')
                with source.open('rb') as src, archive.open('xb') as dst:
                    shutil.copyfileobj(src,dst)
                    dst.flush()
                    os.fsync(dst.fileno())
                if named.sha256(archive)!=record['sha256']:
                    raise RuntimeError('批次 PCD 归档哈希异常')
                record['archive'] = str(archive)
            record['file_id'] = [last.st_ino,last.st_mtime_ns]
            state('pcd_saved')
        except BaseException as exc:
            # Restore only an absent fixed name on a failed start. Never replace partial output.
            if record.get('backup') and not os.path.lexists(source):
                try:
                    os.link(Path(record['backup']).with_name('original_lite3.pcd'),source)
                except OSError as restore:
                    record['restore_warning'] = str(restore)
            record.update(error=str(exc),failure=failure,ended=time.time())
            state('failed')
            raise
    return record


def check_conflicts():
    for proc in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            args = proc.read_bytes().decode(errors='replace').split('\0')
        except OSError:
            continue
        if (Path(args[0]).name in ('map_saver_server','my_octomap','run_mapping_online')
                or any(Path(a).name in ('mapping_c16.launch.py','pcd2grid.launch.py') for a in args)):
            raise RuntimeError('已有建图或保存进程 PID '+proc.parent.name)


class Tracker:
    """Record observed process lifetimes within our detached session only."""
    def __init__(self, job, stage, process):
        self.job, self.stage, self.process = job, stage, process
        self.path = job/'mapping/processes.json'
        self.seen = {}
        self.next = 0
        self.directory = job/'mapping'
        self.sensors = diag.read(self.directory/'sensor_snapshot.json')
        self.capture = diag.Capture()
        self.events = {}
        self.offset = 0
        self.frozen = False
        self.static_state = None
        self.changed = None
        self.sample()

    def observe(self, final=False):
        before = len(self.events)
        self.offset = diag.events(self.job/'mapping.log',self.events,self.offset)
        if final or before!=len(self.events):
            diag.write(self.directory/'events.json',self.events)
        if self.sensors:
            ids = diag.identity(diag.processes(flow.ROOT))
            if ids!=self.sensors['identity'] and ids!=self.changed:
                self.changed = ids
                path = self.directory/'sensor_changes.json'
                history = diag.read(path) or []
                history.append(dict(time=time.time(),identity=ids))
                diag.write(path,history)
            if final and not (self.directory/'sensor_changes.json').exists():
                diag.write(self.directory/'sensor_changes.json',[])
            if not self.frozen:
                self.capture.add(diag.read(diag.cache(self.sensors['observer_pid'])))
                done = self.events.get('imu_done', {})
                self.frozen = (time.monotonic()-self.capture.start>=45 or
                               (done.get('monotonic') is not None and
                                time.monotonic()-done['monotonic']>=diag.INIT_STATIC_POST_SECONDS+.5))
            if final or (self.frozen and not (self.directory/'imu_initialization.json').exists()):
                diag.write(self.directory/'imu_initialization.json',dict(self.capture.summary(),events=self.events))
            done = self.events.get('imu_done')
            if done:
                static = diag.initialization_static(list(self.capture.rows['imu']),
                                                    done.get('monotonic'))
            else:
                static = diag.initialization_static([], None)
            if (final or static.get('state') != self.static_state
                    or static.get('state') == 'checking'):
                diag.write(self.directory/'init_static.json', static)
                self.static_state = static.get('state')

    def sample(self):
        if time.monotonic() < self.next:
            return
        self.next = time.monotonic()+.4
        try:
            self.observe()
        except OSError as error:
            print('观测写入失败',error,flush=True)
        changed = False
        alive = set()
        for proc in Path('/proc').glob('[0-9]*'):
            try:
                fields = (proc/'stat').read_text().rsplit(')',1)[1].split()
                if int(fields[3]) != self.process.pid or fields[0] in ('Z','X'):
                    continue
                key = proc.name+'-'+fields[19]
                args = (proc/'cmdline').read_bytes().decode(errors='replace').strip('\0').split('\0')
                alive.add(key)
                if self.seen.get(key,{}).get('cmdline') == args:
                    continue
                env = (proc/'environ').read_bytes().decode(errors='replace').split('\0')
                row = diag.process(proc)
                if Path(args[0]).name=='run_mapping_online':
                    row['binary_sha256'] = named.sha256(proc/'exe')
                    row['matches_pin'] = row['binary_sha256']==flow.PINS.get(args[0])
                self.seen[key] = dict(row,batch=self.job.name,observed=time.time(),
                    env=diag.environment(dict(v.split('=',1) for v in env if '=' in v)))
                changed = True
            except (OSError, IndexError, ValueError):
                continue
        for key, row in self.seen.items():
            if key not in alive and 'exit_observed' not in row:
                row.update(exit_observed=time.time(), exit_status=None)
                changed = True
        if changed:
            named.write_record(self.path,self.seen)
            diag.write(self.directory/'process_snapshot.json',dict(processes=self.seen,
                       hashes=diag.read(self.job/'mapping_result.json').get('factory_inputs',{})))

    def finish(self):
        self.next = 0
        self.sample()
        # The launch process reaps its children. Use only explicit ROS exit events.
        log = self.job/(self.stage+'.log')
        if log.is_file():
            with log.open(errors='replace') as stream:
                for line in stream:
                    event = re.search(r'process has (finished cleanly|died) \[pid (\d+)(?:, exit code (-?\d+))?',line)
                    if not event:
                        continue
                    for row in self.seen.values():
                        if row['pid']==int(event[2]):
                            row['exit_status'] = 0 if event[1]=='finished cleanly' else event[3]
        self.seen['session'] = dict(pid=self.process.pid, exit_status=self.process.poll(), ended=time.time())
        named.write_record(self.path,self.seen)
        diag.write(self.directory/'process_snapshot.json',dict(processes=self.seen,
                   hashes=diag.read(self.job/'mapping_result.json').get('factory_inputs',{})))
        self.observe(final=True)


def wait_driver(factory,job):
    deadline = time.monotonic()+25
    while True:
        drivers, motion, observed = [], [], {}
        for path in Path('/proc').glob('[0-9]*/cmdline'):
            try:
                exe = Path(os.fsdecode(path.read_bytes().split(b'\0',1)[0]))
            except OSError:
                continue
            if exe.name in ('jetson2motion','livox_ros_driver2_node'):
                proc = path.parent
                stat = (proc/'stat').read_text().rsplit(')',1)[1].split()
                row = dict(pid=int(proc.name), ppid=int(stat[1]), start_ticks=stat[19],
                           cmdline=os.fsdecode(path.read_bytes()).strip('\0').split('\0'),
                           batch=job.name, observed=time.time())
                try:
                    row['cwd'] = os.readlink(proc/'cwd')
                    env = os.fsdecode((proc/'environ').read_bytes()).split('\0')
                    row['env'] = dict(v.split('=',1) for v in env if v.partition('=')[0]
                                      in ('ROS_DISTRO','ROS_DOMAIN_ID','RMW_IMPLEMENTATION','ROS_LOCALHOST_ONLY'))
                except PermissionError:
                    row['restricted'] = True
                observed[exe.name] = row
            if exe.name == 'jetson2motion':
                motion.append(exe)
            if exe.name == 'livox_ros_driver2_node':
                drivers.append(exe)
        if len(motion)!=1 or factory/'transfer' not in motion[0].parents:
            raise ValueError('底盘 IMU 进程不唯一或缺失')
        if drivers:
            if len(drivers)!=1 or factory/'driver' not in drivers[0].parents:
                raise ValueError('雷达驱动重复或来源异常')
            config = next((path for path in flow.PINS if path.endswith('/MID360_config.json')),None)
            observed['config'] = dict(audited_path=config,sha256=flow.PINS.get(config),
                runtime_confirmed=bool(config and any(config in v for v in observed['livox_ros_driver2_node']['cmdline'])))
            named.write_record(job/'sensors.json',observed)
            break
        if time.monotonic()>deadline or (job/'stop.request').exists():
            raise RuntimeError('未等到原厂雷达驱动或已取消')
        time.sleep(.25)
