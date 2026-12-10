"""Factory mapping jobs and verified map-file installation; no motion API."""
import ast
import copy
import json
import os
from pathlib import Path
import re
import shutil
import tempfile
import time
import uuid

import factory_named_maps as named

SUFFIXES = ('pcd', 'pgm', 'yaml')


def headless_mapping_launch(source):
    """Replace only the factory RViz action with an empty launch group."""
    tree = ast.parse(source)
    rviz, mapping, nodes = [], [], []
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        function = getattr(node.func, 'id', getattr(node.func, 'attr', ''))
        if function in ('ExecuteProcess', 'IncludeLaunchDescription', 'ComposableNodeContainer', 'LoadComposableNodes'):
            raise ValueError('建图 launch 含额外进程或嵌套启动，需先人工审查')
        if function == 'Node':
            nodes.append(node)
        values = {k.arg: k.value.value for k in node.keywords
                  if isinstance(k.value, ast.Constant)}
        if values.get('package') == 'rviz2' and values.get('executable') == 'rviz2':
            rviz.append(node)
        if values.get('package') == 'faster_lio' and values.get('executable') == 'run_mapping_online':
            mapping.append(node)
    if len(rviz) != 1 or len(mapping) != 1 or len(nodes) != 2:
        raise ValueError('原厂 Faster-LIO launch 结构未识别，拒绝猜测修改')
    start, end = named.source_span(source, rviz[0])
    raw = source.encode('utf-8')
    modified = (raw[:start] + b'_console_mapping_without_rviz()' + raw[end:]).decode('utf-8')
    helper = ('\ndef _console_mapping_without_rviz():\n'
              '    from launch.actions import GroupAction\n'
              '    return GroupAction(actions=[])\n')
    # Check the complete original AST after undoing this single substitution.
    expected = copy.deepcopy(tree)
    original = ast.dump(rviz[0])
    class Replace(ast.NodeTransformer):
        def visit_Call(self, node):
            if ast.dump(node) == original:
                return ast.copy_location(ast.Call(func=ast.Name(id='_console_mapping_without_rviz',
                    ctx=ast.Load()), args=[], keywords=[]), node)
            return self.generic_visit(node)
    expected = Replace().visit(expected)
    if ast.dump(ast.parse(modified)) != ast.dump(expected):
        raise ValueError('RViz 以外的原厂建图内容发生变化')
    compile(modified + helper, '<factory-mapping-headless>', 'exec')
    return modified + helper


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


def saved_artifacts(project, limit=30):
    result = []
    manifests = []
    for path in (Path(project) / 'results').glob('factory_named_mapping_*/manifest.json'):
        try:
            manifests.append((path.stat().st_mtime, path))
        except OSError:
            pass
    for unused, path in sorted(manifests, reverse=True)[:100]:
        try:
            data = json.loads(path.read_text())
            name = named.validate_name(data['name'])
            source = path.parent / (name + '.pcd')
            if data.get('phase') != 'complete' or not source.is_file() or source.is_symlink():
                continue
            digest = data['pcd_sha256']
            if not re.fullmatch('[0-9a-f]{64}', digest):
                continue
            result.append({'name': name, 'path': str(source), 'sha256': digest,
                           'bytes': source.stat().st_size, 'points': data.get('points'),
                           'manifest': str(path)})
        except (OSError, ValueError, KeyError, TypeError):
            continue
        if len(result) >= limit:
            break
    return result


class MappingService:
    def __init__(self, project, factory, jobs):
        self.project, self.factory, self.jobs = Path(project), Path(factory), jobs

    def start(self, name, operator_confirmed, synchronized, lidar_fresh, imu_fresh):
        name = named.validate_name(name)
        if operator_confirmed is not True:
            raise ValueError('请先确认机器人静止、导航已退出，扫图由现场遥控完成')
        if not synchronized or not lidar_fresh or not imu_fresh:
            raise ValueError('建图需要时间已同步且有新鲜的原厂雷达与 IMU 数据')
        with named.SessionLock(self.project):
            require_idle(self.factory, self.project)
            directory = self.factory / 'system/map'
            if not directory.is_dir() or directory.is_symlink():
                raise ValueError('原厂地图目录缺失或为符号链接，需先人工核验')
            if name == 'lite3' or any(os.path.lexists(self.factory / 'system/map' / (name + '.' + s))
                                      for s in SUFFIXES):
                raise FileExistsError('地图名已存在或为原厂默认名，请使用新名称')
            original = self.factory / 'slam/install/faster_lio/share/faster_lio/launch/mapping_c16.launch.py'
            generated = headless_mapping_launch(original.read_text())
            job = Path(tempfile.mkdtemp(prefix='factory_console_mapping_', dir=str(self.project / 'results')))
            (job / 'COLCON_IGNORE').write_text('')
            (job / 'factory_mapping.launch.py').write_text(generated)
            # Pin this UI's current wrapper in this job instead of relying on an
            # older deployed copy or modifying an installed factory file.
            source = getattr(named, '__source__', None) or Path(named.__file__).read_text()
            (job / 'factory_named_maps.py').write_text(source)
            result_file = job / 'mapping_result.json'
            runner = job / 'run_factory_mapping.py'
            runner.write_text(
                'from pathlib import Path\nimport factory_named_maps as named\n'
                'project=Path(%r)\nfactory=Path(%r)\nname=%r\n' % (str(self.project), str(self.factory), name)
                + 'named.PROJECT_ROOT=project\nnamed.FACTORY_ROOT=factory\n'
                + 'try:\n    with named.SessionLock(project):\n'
                + '        record, folder=named.capture_named_map(factory,project,name,\n'
                + '            named.factory_command(factory,"mapping",Path(%r)))\n' % str(job / 'factory_mapping.launch.py')
                + '    named.write_record(Path(%r),dict(phase="saved",name=name,\n' % str(result_file)
                + '        path=record["pcd_output"],sha256=record["pcd_sha256"],\n'
                + '        points=record["points"],manifest=str(folder/"manifest.json")))\n'
                + 'except BaseException as error:\n'
                + '    named.write_record(Path(%r),dict(phase="failed",name=name,error=str(error)))\n' % str(result_file)
                + '    raise\n')
            named.write_record(job / 'request.json', {'name': name, 'factory_launch_sha256': named.sha256(original)})
        # The child takes the same session lock for the full mapping lifetime.
        entry = self.jobs.spawn('mapping', ['/usr/bin/python3', str(runner)], job, str(runner))
        entry.update(name=name, result_file=str(result_file), stop_requested=False)
        named.write_record(self.jobs.file, self.jobs.records)
        return entry

    def stop(self):
        entry = self.jobs.records.get('mapping', {})
        if self.jobs.active('mapping') and not entry.get('stop_requested'):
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
            phase = 'saving' if entry.get('stop_requested') else 'mapping'
        else:
            phase = result.get('phase', 'idle')
            if entry and not result:
                phase = 'failed'
                result['error'] = '建图进程已退出但没有验收结果，请查看日志和原地图恢复记录'
        return dict(result, phase=phase, active=active, name=entry.get('name', result.get('name', '')),
                    job=entry.get('job'), artifacts=saved_artifacts(self.project))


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
            if os.path.lexists(destination) and (not destination.is_file()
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
