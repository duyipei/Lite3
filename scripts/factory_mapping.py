#!/usr/bin/env python3
"""从虚拟机运行原厂命名建图、转换、校验和同步。扫图由现场人员遥控。"""
import argparse
from contextlib import contextmanager, suppress
from dataclasses import dataclass
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import re
import selectors
import shlex
import subprocess
import sys
import tempfile
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from ui import map_workflow as flow
from ui.backend.factory_console_model import validate_name, validate_robot

ROBOT = 'ysc@10.119.1.171'
PROJECT = '/home/ysc/lite3_patrol_project'
FACTORY = '/home/ysc/lite_cog_ros2'
SUFFIXES = ('pcd', 'pgm', 'yaml')
UI_EVENT = 'LITE3_MAPPING_EVENT '

PREFLIGHT = r'''
set -eo pipefail
project="$1"
factory="$2"
name="$3"
results="$project/results"
entry="$project/navigation/start_factory_mapping_named.sh"
if [[ ! -r "$entry" || ! -r "$project/scripts/factory_named_maps.py" ]]; then
    echo 'Jetson 缺少第 2 节的原厂命名建图入口' >&2
    exit 1
fi
[[ "$(timedatectl show -p NTPSynchronized --value)" == yes ]] ||
    { echo 'Jetson 尚未完成时间同步' >&2; exit 1; }
systemctl is-active --quiet transfer_ros2.service ||
    { echo '原厂 transfer_ros2.service 未运行' >&2; exit 1; }
if compgen -G "$factory/system/map_hold_*" >/dev/null; then
    echo '存在未恢复的 map_hold_*，请先核对上次建图记录' >&2
    exit 1
fi
for extension in '' .pcd .pgm .yaml; do
    existing="$factory/system/map/$name$extension"
    if [[ -e "$existing" || -L "$existing" ]]; then
        echo "机载已有同名地图：$existing" >&2
        exit 1
    fi
done

export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source /opt/ros/foxy/setup.bash
bash "$entry" "$name" --check

exec 7>>"$results/.factory_named_lidar.lock"
flock -n 7 || { echo '已有原厂雷达准备会话' >&2; exit 1; }
drivers="$(pgrep -fc '(^|/)livox_ros_driver2_node([[:space:]]|$)' || true)"
if (( drivers > 1 )); then
    echo '发现多个雷达驱动，请检查 Jetson' >&2
    exit 1
fi
if (( drivers == 0 )) &&
    ! pgrep -f '(^|[ /])(start_livox\.sh|msg_MID360_launch\.py)([[:space:]]|$)' >/dev/null; then
    lidar_log="$(mktemp "$results/factory_livox_XXXXXXXX.log")"
    echo "启动原厂雷达，日志 $lidar_log"
    (cd "$factory/system/scripts/lidar"
     exec setsid bash ./start_livox.sh) </dev/null >"$lidar_log" 2>&1 7>&- &
fi

echo '等待原厂雷达与 IMU 发布者'
for attempt in {1..15}; do
    if timeout 6 ros2 topic info /imu/data 2>/dev/null | grep -q '^Publisher count: 1$' &&
       timeout 6 ros2 topic info /rslidar_points 2>/dev/null | grep -q '^Publisher count: 1$'; then
        echo '/imu/data 与 /rslidar_points 已就绪'
        exit 0
    fi
    sleep 1
done
echo '未找到唯一的雷达和 IMU 发布者，请检查传感器与原厂服务' >&2
exit 1
'''

START_MAPPING = r'''
set -e
umask 077
project="$1"
name="$2"
token="$3"
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd "$project"
(set -o noclobber; printf '%s\n' "$$" >"results/.factory_mapping_$token.pid")
if [[ -z "$DISPLAY" ]]; then
    echo '当前 SSH 会话未转发 RViz 窗口，建图进度可在此终端查看。'
fi
exec bash navigation/start_factory_mapping_named.sh "$name"
'''

FIND_CAPTURE = r'''
import hashlib
import json
from pathlib import Path
import re
import sys

project, name, token = sys.argv[1:]
root = Path(project) / 'results'
ticket = root / ('.factory_mapping_' + token + '.pid')
if not ticket.is_file():
    raise SystemExit('Jetson 没有这个批次的启动记录')
pid = ticket.read_text().strip()
if not pid.isdecimal():
    raise SystemExit('建图启动记录无效')

prefix = 'factory_named_mapping_' + name + '_'
pattern = re.compile(re.escape(prefix) + r'\d{8}_\d{6}_' + pid)
jobs = [p for p in root.glob(prefix + '*_' + pid)
        if pattern.fullmatch(p.name) and p.stat().st_mtime_ns >= ticket.stat().st_mtime_ns]
if len(jobs) != 1:
    raise SystemExit('找不到此批次唯一的建图结果，请检查 Jetson 建图日志')
job = jobs[0]
manifest = job / 'manifest.json'
record = json.loads(manifest.read_text())
if record.get('name') != name or record.get('operation') != 'mapping':
    raise SystemExit('机载记录与本次建图不符：' + str(manifest))
'''

CAPTURE_ARTIFACT = r'''
pcd = job / (name + '.pcd')
if (record.get('phase') != 'complete' or record.get('originals_unchanged') is not True
        or record.get('operator_stopped') is not True or record.get('pcd_output') != str(pcd)):
    raise SystemExit('建图尚未正常保存或原地图恢复未确认：' + str(manifest))
if pcd.is_symlink() or not pcd.is_file() or pcd.stat().st_size == 0:
    raise SystemExit('本次 PCD 缺失或为空：' + str(pcd))
checksum = hashlib.sha256()
with pcd.open('rb') as stream:
    for block in iter(lambda: stream.read(1048576), b''):
        checksum.update(block)
if checksum.hexdigest() != record.get('pcd_sha256'):
    raise SystemExit('机载 PCD 与建图记录的 SHA256 不一致')
print(json.dumps(dict(name=name, batch=job.name, path=str(pcd),
                      sha256=checksum.hexdigest(), bytes=pcd.stat().st_size,
                      points=record['points'])))
'''

READ_CAPTURE = FIND_CAPTURE + CAPTURE_ARTIFACT

STOP_CAPTURE = FIND_CAPTURE + r'''
import fcntl
import os
import signal

with (job / '.save_requested').open('a+') as request:
    fcntl.flock(request, fcntl.LOCK_EX)
    record = json.loads(manifest.read_text())
    if record.get('phase') == 'complete':
        print(json.dumps({'phase': 'complete'}))
        raise SystemExit(0)
    request.seek(0)
    if request.read():
        print(json.dumps({'phase': 'stopping'}))
        raise SystemExit(0)
    if record.get('phase') != 'capturing':
        raise SystemExit('建图当前阶段无法接收保存请求：' + str(record.get('phase')))

    process = Path('/proc') / pid
    def args(directory):
        return os.fsdecode((directory / 'cmdline').read_bytes()).split('\0')[:-1]
    def stat_fields(directory):
        stat = (directory / 'stat').read_text()
        return stat[stat.rfind(')') + 2:].split()

    try:
        start = stat_fields(process)[19]
        expected = [str(Path(project) / 'scripts/factory_named_maps.py'), 'mapping', name]
        if process.stat().st_uid != os.getuid() or args(process)[1:] != expected:
            raise SystemExit('启动进程与本次原厂建图不符，未发送保存信号')
        launches = []
        for child in Path('/proc').glob('[0-9]*'):
            try:
                if stat_fields(child)[1] == pid:
                    launches.append(args(child))
            except (OSError, IndexError):
                continue
        if (not any({'launch', 'faster_lio', 'mapping_c16.launch.py'} <= set(argv) for argv in launches)
                or stat_fields(process)[19] != start):
            raise SystemExit('本次原厂 launch 进程尚未确认，未发送保存信号')
        os.kill(int(pid), signal.SIGINT)
    except OSError as error:
        raise SystemExit('无法向本批次发送保存信号：' + str(error))
    request.write(start + '\n')
    request.flush()
print(json.dumps({'phase': 'stopping'}))
'''

WAIT_CAPTURE = FIND_CAPTURE + r'''
import time

deadline = time.monotonic() + 120
while record.get('phase') != 'complete':
    if record.get('phase') in ('capture_not_accepted', 'restore_deferred_processes_alive',
                              'restored_verification_failed'):
        raise SystemExit('原厂建图未完成保存，请检查：' + str(manifest))
    if time.monotonic() >= deadline:
        raise SystemExit('原厂建图尚未确认保存，请查看：' + str(manifest))
    time.sleep(1)
    record = json.loads(manifest.read_text())
''' + CAPTURE_ARTIFACT


@dataclass
class Connection:
    robot: str
    options: list
    env: dict

    def command(self, argv, terminal=False):
        return ['ssh', *self.options, '-tt' if terminal else '-T', '-Y', self.robot, shlex.join(argv)]


@contextmanager
def connection(robot=ROBOT, key='', ui_worker=False):
    # Reuse the operator's regular SSH keys or password for the entire run.
    with tempfile.TemporaryDirectory(prefix='lite3-ssh-') as directory:
        socket = Path(directory) / 'control'
        options = ['-o', 'ControlMaster=auto', '-o', 'ControlPersist=yes',
                   '-o', 'ControlPath=' + str(socket), '-o', 'ConnectTimeout=8',
                   '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=3']
        if ui_worker:
            from ui.ssh_options import ssh_setup
            auth, env = ssh_setup(robot, key)
            options = auth + options
        else:
            env = os.environ.copy()
            default_key = Path.home() / '.ssh/id_ed25519_cyberdog'
            if key or default_key.is_file():
                options += ['-i', str(Path(key).expanduser() if key else default_key)]
        try:
            yield Connection(robot, options, env)
        finally:
            if socket.exists():
                with suppress(OSError, subprocess.TimeoutExpired):
                    subprocess.run(['ssh', *options, '-O', 'exit', robot], env=env,
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                   check=False, timeout=5)


def ssh(link, argv, *, source=None, response=False, terminal=False, check=True):
    return subprocess.run(link.command(argv, terminal), env=link.env,
                          input=source, stdout=subprocess.PIPE if response else None,
                          stderr=subprocess.PIPE if response else None,
                          text=True, check=check, timeout=None if terminal else 240)


def remote_json(options, source, *args):
    try:
        process = ssh(options, ['python3', '-B', '-', *args], source=source, response=True)
    except subprocess.CalledProcessError as error:
        detail = error.stderr.strip() if error.stderr else ''
        raise RuntimeError(detail or f'Jetson 命令退出，状态 {error.returncode}') from error
    return json.loads(process.stdout)


def scp(link, sources, destination):
    subprocess.run(['scp', *link.options, '--', *map(str, sources), str(destination)],
                   env=link.env, check=True, timeout=900)


def ui_capture(link, argv, log_path, report, commands, request_save):
    """Request normal shutdown through the verified remote wrapper."""
    native_started = imu_done = first_cloud = ready = stop_requested = stop_sent = False
    output = b''
    controls = b''
    with log_path.open('ab', buffering=0) as log, selectors.DefaultSelector() as selector:
        with subprocess.Popen(link.command(argv, terminal=True), env=link.env,
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, bufsize=0) as process:
            selector.register(process.stdout, selectors.EVENT_READ, 'output')
            selector.register(commands, selectors.EVENT_READ, 'commands')
            output_open = True
            while output_open:
                for key, _ in selector.select():
                    data = os.read(key.fd, 8192)
                    if key.data == 'commands':
                        if data:
                            controls = (controls + data)[-8192:]
                            stop_requested |= b'stop\n' in controls
                        else:
                            selector.unregister(commands)
                            stop_requested = True
                    elif not data:
                        output_open = False
                    else:
                        log.write(data)
                        parts = (output + data).split(b'\n')
                        output = parts.pop()[-8192:]
                        for line in parts:
                            if not native_started and b'[run_mapping_online-' in line and b'process started with pid' in line:
                                native_started = True
                                report('CAPTURING', 'Faster-LIO 已启动，等待 IMU 初始化与首帧点云，请保持静止')
                            imu_done |= b'IMU Initial Done' in line
                            first_cloud |= b'[ mapping ]: In num:' in line
                            if not ready and imu_done and first_cloud and not stop_requested:
                                ready = True
                                report('SCANNING', '初始化完成，可以遥控扫图。停稳后点击结束建图并生成地图')
                if output_open and native_started and stop_requested and not stop_sent:
                    stop_requested = False
                    controls = b''
                    try:
                        request_save()
                    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
                        detail = str(error).strip().splitlines()
                        report('STOP_FAILED', '保存请求未确认，可重试。' + (detail[-1] if detail else ''))
                    else:
                        stop_sent = True
                        report('SAVING', 'Jetson 已接受保存请求，等待 Faster-LIO 正常退出')
            process.stdin.close()
            process.wait()


def download(root, artifact, options):
    target = root / 'input' / (artifact['name'] + '.pcd')

    def matches(path):
        return (not path.is_symlink() and path.is_file() and path.stat().st_size == artifact['bytes']
                and flow.digest(path) == artifact['sha256']
                and flow.validate_pcd(path, strict=True) == artifact['points'])

    if os.path.lexists(target):
        if not matches(target):
            raise ValueError('已下载的 PCD 与本次建图记录不符：' + str(target))
        return
    with tempfile.TemporaryDirectory(prefix='download_', dir=str(target.parent)) as directory:
        pending = Path(directory) / target.name
        scp(options, [options.robot + ':' + artifact['path']], pending)
        if not matches(pending):
            raise ValueError('PCD 下载后 SHA256、大小或点数不符')
        pending.replace(target)


def check_capture(artifact, name):
    batch = artifact.get('batch', '')
    if (artifact.get('name') != name
            or not re.fullmatch(r'factory_named_mapping_' + re.escape(name) + r'_\d{8}_\d{6}_\d+', batch)
            or artifact.get('path') != PROJECT + '/results/' + batch + '/' + name + '.pcd'
            or not re.fullmatch(r'[0-9a-f]{64}', artifact.get('sha256', ''))
            or not isinstance(artifact.get('bytes'), int) or artifact['bytes'] <= 0
            or not isinstance(artifact.get('points'), int) or artifact['points'] <= 0):
        raise ValueError('机载 PCD 元数据与本次建图批次不符')


def convert(root, artifact, report):
    try:
        return flow.evidence(root, artifact, validated=True)
    except (OSError, ValueError, KeyError):
        pass
    try:
        flow.evidence(root, artifact)
    except (OSError, ValueError, KeyError):
        for sub in ('output', 'validation'):
            path = root / sub
            if any(path.iterdir()):
                path.rename(root / 'logs' / (sub + '_' + uuid.uuid4().hex))
                path.mkdir()
        print('正在用原厂 my_octomap 转换 PCD，日志见', root / 'logs/conversion.log', flush=True)
        report('VM_CONVERTING', str(root / 'logs/conversion.log'))
        flow.vm(root, artifact, 'convert')
    print('正在用 Galactic map_server 回读地图', flush=True)
    report('MAP_VALIDATING', '使用 Galactic map_server 逐格回读')
    flow.vm(root, artifact, 'verify')
    return flow.evidence(root, artifact, validated=True)


def install(root, artifact, files, options):
    # Use the project's verified upload and flat-map installation on Jetson.
    backend = ROOT / 'ui/backend'
    modules = ('factory_named_maps', 'mapping_diagnostics', 'factory_rviz_state',
               'factory_console_map_service')
    sources = [(name, (backend / (name + '.py')).read_text()) for name in modules]
    endpoint = '''import json, sys, types
from pathlib import Path
for name, text in %r:
    module = types.ModuleType(name)
    module.__file__ = name + '.py'
    sys.modules[name] = module
    exec(compile(text, module.__file__, 'exec'), module.__dict__)
from factory_console_map_service import file_request
print(json.dumps(file_request(sys.argv[1], json.loads(sys.argv[2]),
                              Path(sys.argv[3]), Path(sys.argv[4]))))
''' % sources
    request = dict(name=artifact['name'], files=files)
    stage = remote_json(options, endpoint, 'prepare_upload', json.dumps(request), PROJECT, FACTORY)['stage']
    prefix = PROJECT + '/results/factory_console_map_upload_' + artifact['name'] + '_'
    if not stage.startswith(prefix) or not re.fullmatch(r'[A-Za-z0-9_-]+', stage[len(prefix):]):
        raise ValueError('机载暂存目录路径异常')
    paths = [root / ('input' if ext == 'pcd' else 'output') / (artifact['name'] + '.' + ext)
             for ext in SUFFIXES]
    scp(options, paths, options.robot + ':' + stage + '/')
    request['stage'] = stage
    receipt = remote_json(options, endpoint, 'install_upload', json.dumps(request), PROJECT, FACTORY)
    if receipt != dict(phase='installed', name=artifact['name'], files=files,
                       directory=FACTORY + '/system/map'):
        raise ValueError('机载安装回执与本次地图不符')
    receipt['batch'] = artifact['batch']
    flow.atomic_json(root / 'sync/sync_result.json', receipt, True)


def batch_state(root, name, robot):
    manifest = root / 'manifest.json'
    if root.is_symlink() or not manifest.is_file():
        raise ValueError('没有可恢复的一键建图批次：' + str(root))
    state = flow.read(manifest)
    if state.get('name') != name or not re.fullmatch(r'[0-9a-f]{32}', state.get('ticket', '')):
        raise ValueError('批次记录与当前命令不匹配')
    if state.get('robot', ROBOT) != robot:
        raise ValueError('批次对应的 Jetson 地址已变化')
    return state


def request_capture_save(link, name, token):
    receipt = remote_json(link, STOP_CAPTURE, PROJECT, name, token)
    if receipt.get('phase') not in ('stopping', 'complete'):
        raise ValueError('Jetson 没有确认保存请求')


def save_active(root, name, link):
    state = batch_state(root, name, link.robot)
    if flow.completed_map_yaml(root) is not None:
        print('本次地图已经保存、转换和同步：' + name, flush=True)
        return
    request_capture_save(link, name, state['ticket'])
    print('已请求原厂正常保存，等待 Jetson 写入 PCD 并恢复旧地图。', flush=True)
    artifact = remote_json(link, WAIT_CAPTURE, PROJECT, name, state['ticket'])
    check_capture(artifact, name)
    print('PCD_SAVED=' + artifact['path'], flush=True)
    try:
        yaml_path = run_batch(root, name, link, resume=True)
    except BlockingIOError:
        print('原 UI 批次正在接收保存结果，将自动转换和同步。', flush=True)
    else:
        print('Jetson 三件套已校验，巡检控制台地图已就绪：' + str(yaml_path), flush=True)


def run_batch(root, name, options, resume, *, report=lambda *_: None, commands=None):
    manifest = root / 'manifest.json'
    if not resume:
        report('CHECKING', '检查 Jetson、原厂雷达和 IMU')
        print('正在检查 Jetson 以及原厂建图入口', flush=True)
        ssh(options, ['bash', '--noprofile', '--norc', '-s', '--', PROJECT, FACTORY, name],
            source=PREFLIGHT)
        root.mkdir(parents=True)
    elif root.is_symlink() or not manifest.is_file():
        raise ValueError('没有可恢复的一键建图批次：' + str(root))

    with (root / '.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if resume:
            state = batch_state(root, name, options.robot)
            done = flow.completed_map_yaml(root)
            if done is not None:
                return done
        for directory in ('input', 'logs', 'output', 'validation', 'sync'):
            (root / directory).mkdir(exist_ok=True)
        if not resume:
            state = dict(name=name, robot=options.robot, ticket=uuid.uuid4().hex, stage='MAPPING')
            flow.atomic_json(manifest, state, True)
            print('保持静止，等待 IMU Initial Done 和点云输出。扫完停稳后按一次 Ctrl+C 保存。',
                  flush=True)
            argv = ['bash', '-c', START_MAPPING, 'factory-mapping', PROJECT, name, state['ticket']]
            report('MAPPING', '传感器已就绪，正在启动原厂 Faster-LIO')
            if commands is None:
                ssh(options, argv, terminal=True, check=False)
            else:
                ui_capture(options, argv, root / 'logs/factory_capture.log', report, commands,
                           lambda: request_capture_save(options, name, state['ticket']))
        report('READING_CAPTURE', '核对本次 PCD 和原地图恢复记录')
        artifact = state.get('artifact')
        if artifact is None:
            artifact = remote_json(options, READ_CAPTURE, PROJECT, name, state['ticket'])
            check_capture(artifact, name)
            state.update(batch=artifact['batch'], artifact=artifact, stage='PCD_SAVED')
            flow.atomic_json(manifest, state, True)
        else:
            check_capture(artifact, name)
        print('PCD_SAVED=' + artifact['path'], flush=True)
        report('PCD_SAVED', artifact['path'])
        report('PCD_DOWNLOADING', '下载并核验本次 PCD')
        download(root, artifact, options)
        print('PCD 校验通过 ·', artifact['points'], '点', artifact['sha256'], flush=True)
        report('PCD_VERIFIED', f"{artifact['points']:,} 点 · SHA256 {artifact['sha256']}")
        record = convert(root, artifact, report)
        print(flow.summary(record), '\nMap Server 逐格差异 0', flush=True)
        report('MAP_VALIDATED', flow.summary(record) + '\nMap Server 逐格差异 0')
        print('正在暂存并校验 Jetson 地图三件套', flush=True)
        report('JETSON_SYNCING', '暂存并校验 Jetson 地图三件套')
        install(root, artifact, record['files'], options)
        state['stage'] = 'COMPLETED'
        flow.atomic_json(manifest, state, True)
        result = flow.completed_map_yaml(root)
        if result is None:
            raise ValueError('已同步，但未生成可供 UI 读取的批次')
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('name', nargs='?', help='地图名，省略时自动使用本机日期和时间')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--resume', action='store_true', help='按地图名继续此前的一键建图批次')
    mode.add_argument('--save-active', action='store_true', help='请求正在建图的指定批次正常保存')
    parser.add_argument('--no-ui', action='store_true', help='完成后不打开巡检控制台')
    parser.add_argument('--ui-worker', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--robot', default=ROBOT, help=argparse.SUPPRESS)
    parser.add_argument('--key', default='', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if (args.resume or args.save_active) and not args.name:
        parser.error('--resume 和 --save-active 需要指定地图名称')
    name = validate_name(args.name or datetime.now().strftime('lite3_indoor_%Y%m%d_%H%M%S'))
    robot = validate_robot(args.robot)
    if name == 'lite3':
        parser.error('lite3 是原厂默认地图名，请使用新名称')
    root = flow.STORE / name
    if args.save_active:
        with connection(robot, args.key) as link:
            save_active(root, name, link)
        return
    if not args.resume:
        if os.path.lexists(root) or any((ROOT / 'maps/factory' / (name + '.' + ext)).exists()
                                        for ext in SUFFIXES):
            parser.error('本地已有同名地图或批次，请换名或使用 --resume')
        if not args.ui_worker:
            if not sys.stdin.isatty():
                parser.error('请在虚拟机交互式终端运行，扫图后需按 Ctrl+C 保存')
            print('本次地图名：' + name, flush=True)
            input('请退出导航、让机器狗静止并准备现场遥控。按回车继续，Ctrl+C 取消。')
    if not all(path.is_file() for path in (flow.WORK / 'batch.py', flow.WORK / 'env.sh',
                                           Path('/opt/ros/galactic/setup.bash'))):
        raise RuntimeError('虚拟机缺少 Galactic 原厂地图转换工作区')
    retry_args = ['python3', str(Path(__file__).resolve()), '--resume', name]
    if robot != ROBOT:
        retry_args += ['--robot', robot]
    if args.key:
        retry_args += ['--key', args.key]

    def ui_event(stage, detail):
        if args.ui_worker:
            print(UI_EVENT + json.dumps(dict(stage=stage, detail=detail), ensure_ascii=False), flush=True)

    try:
        with connection(robot, args.key, args.ui_worker) as options:
            yaml_path = run_batch(root, name, options, args.resume, report=ui_event,
                                  commands=sys.stdin.buffer if args.ui_worker else None)
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError, KeyboardInterrupt) as error:
        if (root / 'manifest.json').is_file():
            print('已保留本次批次。恢复命令：' + shlex.join(retry_args), file=sys.stderr)
        if args.ui_worker:
            ui_event('FAILED', f'{type(error).__name__}' if isinstance(error, subprocess.SubprocessError)
                     else str(error) or '操作已取消')
        raise
    print('Jetson 三件套已校验，巡检控制台地图已就绪：' + str(yaml_path), flush=True)
    ui_event('COMPLETED', str(yaml_path))
    if not (args.no_ui or args.ui_worker) and (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        try:
            subprocess.Popen([sys.executable, str(ROOT / 'scripts/launch_desktop_app.py'),
                              '--map', str(yaml_path)], cwd=ROOT, stdin=subprocess.DEVNULL,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                             start_new_session=True)
        except OSError as error:
            print('从巡检控制台地图下拉框选择 ' + name + '（窗口未打开：' + str(error) + '）',
                  file=sys.stderr)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, RuntimeError, EOFError, subprocess.SubprocessError,
            KeyboardInterrupt) as error:
        sys.exit(str(error) or '操作已取消')
