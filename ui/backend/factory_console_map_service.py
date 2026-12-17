"""Factory mapping jobs and verified map-file installation; no motion API."""
import json
import os
from pathlib import Path
import re
import shutil
import tempfile
import time
import uuid

import factory_named_maps as named
import mapping_diagnostics as diag

LIDAR_RUNNING = '原厂雷达驱动运行中'
SUFFIXES = ('pcd', 'pgm', 'yaml')


def owned_entry_active(entry):
    try:
        pid = int(entry['pid'])
        directory = Path('/proc', str(pid))
        stat = (directory / 'stat').read_text()
        start = stat[stat.rfind(')') + 2:].split()[19]
        return (entry.get('start') == start and bool(entry.get('marker'))
                and entry['marker'] in (directory / 'cmdline').read_bytes().decode(errors='replace'))
    except (KeyError, OSError, ValueError):
        return False


def lidar_status(factory, proc=Path('/proc')):
    """Observe only. Mapping never starts or reconfigures a sensor."""
    drivers = []
    for path in proc.glob('[0-9]*/cmdline'):
        try:
            exe = Path(os.fsdecode(path.read_bytes().split(b'\0', 1)[0]))
        except OSError:
            continue
        if exe.name == 'livox_ros_driver2_node':
            drivers.append(exe)
    if not drivers:
        return '未发现雷达驱动，请先按原厂方式启动 Mid-360'
    if len(drivers) != 1 or factory/'driver' not in drivers[0].parents:
        return '雷达驱动重复或来源异常，请核实原厂进程'
    return LIDAR_RUNNING


def check_map_writers(directory, proc=Path('/proc')):
    """Inspect writable descriptors visible to this account, including subdirectories."""
    root = str(directory.resolve()) + '/'
    for process in proc.glob('[0-9]*'):
        try:
            for fd in (process/'fd').iterdir():
                try:
                    if not os.readlink(fd).startswith(root):
                        continue
                    lines = (process/'fdinfo'/fd.name).read_text().splitlines()
                    flags = next(line.split()[1] for line in lines if line.startswith('flags:'))
                    if int(flags, 8) & os.O_ACCMODE:
                        raise RuntimeError('原厂地图目录有写入进程 PID '+process.name)
                except FileNotFoundError:
                    continue
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue


def require_idle(factory, project, probe=None):
    named.require_idle(probe or named.busy_processes)
    try:
        jobs = json.loads((Path(project) / 'results/.factory_console_jobs.json').read_text())
    except (OSError, ValueError):
        jobs = {}
    if any(owned_entry_active(jobs.get(kind, {})) for kind in ('navigation', 'mapping', 'task')):
        raise RuntimeError('已有导航、巡航或建图会话，请先正常退出')
    holds = list((Path(factory) / 'system').glob('map_hold_*'))
    if holds:
        raise RuntimeError('存在尚未恢复的原厂地图目录，请先核验：' + str(holds[0]))


class MappingService:
    def __init__(self, project, factory, jobs):
        self.project, self.factory, self.jobs = Path(project), Path(factory), jobs

    def start(self, name, operator_confirmed, sensors=None):
        name = named.validate_name(name)
        if operator_confirmed is not True:
            raise ValueError('请先确认机器人静止、导航已退出，扫图由现场遥控完成')
        if self.jobs.active('mapping'):
            raise RuntimeError('已存在本界面启动的建图进程')
        status = lidar_status(self.factory)
        if status != LIDAR_RUNNING:
            raise ValueError(status)
        with named.SessionLock(self.project):
            require_idle(self.factory, self.project)
            directory = self.factory / 'system/map'
            if not directory.is_dir() or directory.is_symlink():
                raise ValueError('原厂地图目录缺失或为符号链接，需先人工核验')
            if name == 'lite3' or os.path.lexists(directory/name) or any(os.path.lexists(self.factory / 'system/map' / (name + '.' + s))
                                      for s in SUFFIXES):
                raise FileExistsError('地图名已存在或为原厂默认名，请使用新名称')
            if any((prior/(name+'.pcd')).exists()
                   for prior in (self.project/'results').glob('factory_console_mapping_*')):
                raise FileExistsError('已有同名建图批次的 PCD，请使用新名称')
            check_map_writers(directory)
            import factory_isolated_mapping as isolation
            import factory_mapping_orchestrator as flow
            job = Path(tempfile.mkdtemp(prefix='factory_console_mapping_', dir=str(self.project/'results')))
            (job/'COLCON_IGNORE').touch()
            (job/'Log').mkdir()
            isolation.check_conflicts()
            inputs = isolation.prepare(self.factory, job)
            snapshot = sensors(status) if sensors else {}
            if not snapshot or not snapshot.get('ready'):
                raise ValueError('传感器数据未就绪，请确认 Mid-360 和底盘 IMU 已启动')
            (job/'mapping').mkdir(exist_ok=True)
            diag.write(job/'mapping/sensor_snapshot.json',snapshot)
            for module, filename in [(diag,'mapping_diagnostics.py'),(flow,'factory_mapping_orchestrator.py'), (named, 'factory_named_maps.py'),(isolation,'factory_isolated_mapping.py')]:
                source = getattr(module,'__source__',None) or Path(module.__file__).read_text()
                (job/filename).write_text(source)
            result_file = job/'mapping_result.json'
            runner = job/'run_factory_mapping.py'
            runner.write_text('import signal\nsignal.pthread_sigmask(signal.SIG_UNBLOCK,[signal.SIGINT,signal.SIGTERM])\nfrom factory_isolated_mapping import run_capture\n'
                + 'run_capture(%r,%r,%r,%r,%r)\n' % (str(self.factory),str(self.project),name,str(job),inputs))
            named.write_record(job / 'request.json', {'name': name, 'factory_inputs': inputs})
            (job/'mapping').mkdir(exist_ok=True)
            (job/'mapping.log').touch()
            os.link(job/'mapping.log',job/'mapping/mapping.log')
        # The child takes the same session lock for the full mapping lifetime.
        entry = self.jobs.spawn('mapping', ['/usr/bin/python3', str(runner)], job, str(runner))
        entry.update(name=name, result_file=str(result_file), stop_requested=False, direct_launch=True)
        named.write_record(self.jobs.file, self.jobs.records)
        return entry

    def stop(self):
        entry = self.jobs.records.get('mapping', {})
        if self.jobs.active('mapping') and not entry.get('stop_requested'):
            if entry.get('direct_launch'):
                # A request during hashing must not interrupt the supervisor itself.
                (Path(entry['job'])/'stop.request').touch()
            else:
                self.jobs.stop('mapping')
            entry['stop_requested'] = True
            named.write_record(self.jobs.file, self.jobs.records)
        return self.snapshot()

    def snapshot(self):
        entry = self.jobs.records.get('mapping', {})
        active = self.jobs.active('mapping')
        result = {}
        if entry.get('result_file'):
            try:
                result = json.loads(Path(entry['result_file']).read_text())
            except (OSError, ValueError):
                pass
        if active:
            phase = result.get('phase', 'starting')
            if entry.get('job'):
                directory = Path(entry['job'])/'mapping'
                init_static = diag.read(directory/'init_static.json')
                if init_static:
                    result['init_static'] = init_static
                events = diag.read(directory/'events.json')
                result['loop_started'] = 'starting_loop' in events
                result['initialized'] = 'imu_done' in events
                result['sensor_changed'] = bool(diag.read(directory/'sensor_changes.json'))
            if phase in ('mapping','starting','checking','sensors_ready') and entry.get('stop_requested'):
                phase = 'saving'
        else:
            phase = result.get('phase', 'idle')
            if entry.get('job'):
                init_static = diag.read(Path(entry['job'])/'mapping/init_static.json')
                if init_static:
                    result['init_static'] = init_static
            if phase=='pcd_saved':
                path=self.factory/'system/map/lite3.pcd'
                try:
                    stat=path.stat()
                    result['source_current']=(not path.is_symlink() and result.get('file_id')==
                        [stat.st_ino,stat.st_mtime_ns] and result.get('bytes')==stat.st_size)
                except OSError:
                    result['source_current']=False
            if entry and phase not in ('pcd_saved', 'failed'):
                phase = 'failed'
                result['error'] = '建图进程已退出但未完成校验，请检查本批次 mapping.log 和默认 PCD 路径'
        result['elapsed'] = max(0,int(time.time()-result.get('started', time.time()))) if active else 0
        return dict(result, phase=phase, active=active, name=entry.get('name', result.get('name', '')),
                    job=entry.get('job'))


def validate_files(name, files):
    named.validate_name(name)
    expected = {name + '.' + s for s in SUFFIXES}
    if not isinstance(files, dict) or set(files) != expected:
        raise ValueError('必须提供同名 PCD、PGM、YAML 三件套')
    for filename, record in files.items():
        if (not isinstance(record, dict) or not isinstance(record.get('bytes'), int)
                or isinstance(record['bytes'], bool) or record['bytes'] <= 0
                or not re.fullmatch('[0-9a-f]{64}', str(record.get('sha256', '')))):
            raise ValueError('地图文件校验信息不完整：' + filename)


def prepare_upload(project, name, files):
    validate_files(name, files)
    root = Path(project) / 'results'
    root.mkdir(parents=True, exist_ok=True)
    stage = Path(tempfile.mkdtemp(prefix='factory_console_map_upload_' + name + '_', dir=str(root)))
    named.write_record(stage / 'upload.json', {'name': name, 'files': files, 'phase': 'staged'})
    return {'stage': str(stage)}


def install_upload(factory, project, stage, name, files, probe=None):
    validate_files(name, files)
    factory, project, stage = Path(factory), Path(project), Path(stage)
    if (stage.is_symlink() or stage.parent.resolve() != (project / 'results').resolve()
            or not stage.name.startswith('factory_console_map_upload_')):
        raise ValueError('上传暂存目录非法')
    request = json.loads((stage / 'upload.json').read_text())
    if request.get('name') != name or request.get('files') != files:
        raise ValueError('上传验收信息发生变化')
    directory = factory / 'system/map'
    if not directory.is_dir() or directory.is_symlink() or name == 'lite3':
        raise ValueError('原厂地图目录异常或试图覆盖默认地图')
    with named.SessionLock(project):
        require_idle(factory, project, probe)
        for filename, expected in files.items():
            source = stage / filename
            if (source.is_symlink() or not source.is_file() or source.stat().st_size != expected['bytes']
                    or named.sha256(source) != expected['sha256']):
                raise ValueError('上传文件损坏或未完成：' + filename)
            destination = directory / filename
            if os.path.lexists(destination) and (destination.is_symlink() or not destination.is_file()
                    or named.sha256(destination) != expected['sha256']):
                raise FileExistsError('同名旧地图不同，拒绝覆盖：' + filename)
        named.validate_pcd(stage / (name + '.pcd'))
        import yaml
        data = yaml.safe_load((stage / (name + '.yaml')).read_text())
        if not isinstance(data, dict) or data.get('image') != name + '.pgm':
            raise ValueError('YAML 必须相对引用同名 PGM')
        from factory_rviz_state import load_local_map
        load_local_map(stage / (name + '.yaml'))  # Geometry and image checked before any map is installed.
        temporaries = []
        try:
            for suffix in SUFFIXES:
                filename = name + '.' + suffix
                destination = directory / filename
                if destination.exists():
                    continue
                temporary = directory / ('.' + filename + '.' + uuid.uuid4().hex + '.part')
                temporaries.append(temporary)
                with temporary.open('xb') as output, (stage / filename).open('rb') as source:
                    shutil.copyfileobj(source, output, 1024 * 1024)
                    output.flush()
                    os.fsync(output.fileno())
                if named.sha256(temporary) != files[filename]['sha256']:
                    raise ValueError('地图复制校验失败：' + filename)
            require_idle(factory, project, probe)
            # Publish YAML last, after complete PCD and PGM. link() is atomic and
            # never overwrites a destination introduced by a concurrent writer.
            for temporary in temporaries:
                # Names may contain dots only as extensions; validate_name rejects dots.
                suffix = next(s for s in SUFFIXES if temporary.name.startswith('.' + name + '.' + s + '.'))
                destination = directory / (name + '.' + suffix)
                try:
                    os.link(str(temporary), str(destination))
                except FileExistsError:
                    if not destination.is_file() or named.sha256(destination) != files[destination.name]['sha256']:
                        raise FileExistsError('同步期间出现不同的同名文件：' + str(destination))
            named.validate_named_files(factory, name)
            for filename, expected in files.items():
                if named.sha256(directory / filename) != expected['sha256']:
                    raise ValueError('最终地图校验失败：' + filename)
        finally:
            for temporary in temporaries:
                temporary.unlink(missing_ok=True)
        receipt = {'phase': 'installed', 'name': name, 'files': files, 'directory': str(directory)}
        named.write_record(stage / 'receipt.json', receipt)
        return receipt


def file_request(operation, request, project=Path('/home/ysc/lite3_patrol_project'),
                 factory=Path('/home/ysc/lite_cog_ros2')):
    if operation == 'prepare_upload':
        return prepare_upload(project, request['name'], request['files'])
    if operation == 'install_upload':
        return install_upload(factory, project, request['stage'], request['name'], request['files'])
    raise ValueError('未知地图文件操作')


def missing_files(directory, name, hashes):
    """Return absent suffixes only after all present files match."""
    named.validate_name(name)
    if not directory.is_dir() or directory.is_symlink():
        raise ValueError('机载地图目录不可用')
    missing = []
    for suffix in SUFFIXES:
        path = directory/(name+'.'+suffix)
        if not os.path.lexists(path):
            missing.append(suffix)
        elif path.is_symlink() or not path.is_file() or named.sha256(path) != hashes[suffix]:
            raise ValueError('机载同名文件不同或异常，拒绝覆盖 '+path.name)
    return missing


def receive_missing(factory, project, name, files, missing, stream, probe=None):
    validate_files(name, files)
    if name == 'lite3':
        raise ValueError('禁止自动补写原厂默认地图')
    require_idle(factory, project, probe)
    directory = factory/'system/map'
    hashes = {s: files[name+'.'+s]['sha256'] for s in SUFFIXES}
    if not missing or missing_files(directory, name, hashes) != missing:
        raise ValueError('机载地图状态已变化，请重新核验')
    stage = Path(prepare_upload(project, name, files)['stage'])
    for suffix in SUFFIXES:
        filename = name+'.'+suffix
        if suffix not in missing:
            shutil.copyfile(directory/filename, stage/filename)
            continue
        remaining = files[filename]['bytes']
        with (stage/filename).open('xb') as output:
            while remaining:
                block = stream.read(min(remaining, 1024*1024))
                if not block:
                    raise ValueError('地图传输中断 '+filename)
                output.write(block)
                remaining -= len(block)
    if stream.read(1):
        raise ValueError('地图数据长度异常')
    return install_upload(factory, project, stage, name, files, probe)
