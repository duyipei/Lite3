"""Use the installed Faster-LIO action and isolate only its map output mount."""
import os
from pathlib import Path
import signal
import shutil
import subprocess
import factory_named_maps as named


# Audited Jetson launch: generate_launch_description adds exactly the two
# launch_fasterlio() actions followed by launch_rviz(). Fail closed on change.
LAUNCH_SHA = '31fa711b1562988820d3d93b9ae03a1db20eed2fc8f8dfd215749f9fe4f8fc6d'


def factory_inputs(factory):
    package = Path(factory) / 'slam/install/faster_lio'
    share = package / 'share/faster_lio'
    files = {'launch': share/'launch/mapping_c16.launch.py',
             'binary': package/'lib/faster_lio/run_mapping_online',
             'config': share/'config/c16.yaml'}
    hashes = {key: named.sha256(path) for key, path in files.items()}
    if hashes['launch'] != LAUNCH_SHA:
        raise ValueError('原厂建图入口版本已变化，请重新核对 Faster-LIO 和 RViz 的启动方式')
    return hashes


# This file is loaded by ros2 launch in the job directory. Do not edit or
# regenerate the factory Node, its parameter list, its TF or its executable.
LAUNCH = '''import hashlib
from pathlib import Path
import runpy
from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import SetLaunchConfiguration

def generate_launch_description():
    prefix = Path(get_package_prefix('faster_lio'))
    if prefix.resolve() != Path(%r).resolve():
        raise RuntimeError('Faster-LIO package differs from the installed factory workspace')
    original = prefix / 'share/faster_lio/launch/mapping_c16.launch.py'
    if hashlib.sha256(original.read_bytes()).hexdigest() != %r:
        raise RuntimeError('Factory launch changed')
    # Use the full, hash-pinned installed entry point. Creating an action
    # does not execute it. Exclude only the audited last RViz action.
    original_ld = runpy.run_path(str(original))['generate_launch_description']()
    argument, mapping, viewer = original_ld.entities
    if 'rviz2' not in str([[v.describe() for v in g] for g in viewer.cmd]):
        raise RuntimeError('Unexpected factory viewer action')
    return LaunchDescription([SetLaunchConfiguration('sigterm_timeout', '90'), argument, mapping])
'''


def prepare(factory, job):
    hashes = factory_inputs(factory)
    (job/'output').mkdir()
    (job/'factory_mapping.launch.py').write_text(
        LAUNCH % (str(factory/'slam/install/faster_lio'), hashes['launch']))
    return hashes


def isolated_command(factory, job, command):
    target, output = factory/'system/map', job/'output'
    if any(p.is_symlink() or not p.is_dir() for p in (target, output)) or any(output.iterdir()):
        raise RuntimeError('建图输出隔离目录异常或非空，拒绝启动')
    # No PID namespace. The shell execs the CLI, so the supervisor can signal
    # that exact launch PID rather than bwrap or an unrelated ROS process.
    check = '''set -e
[[ "$1" -ef "$2" ]] || exit 71
[[ ! -e "$1/lite3.pcd" ]] || exit 72
echo "$$" > launch.pid.tmp
mv launch.pid.tmp launch.pid
shift 2
exec "$@"
'''
    return ['/usr/bin/bwrap', '--bind', '/', '/', '--dev-bind', '/dev', '/dev',
            '--proc', '/proc', '--ro-bind', str(factory), str(factory),
            '--bind', str(output), str(target), '--chdir', str(job),
            '/bin/bash', '-c', check, 'factory-map', str(target), str(output)] + command


def mapping_environment(job):
    # The SSH adapter itself is sourced against Nav2. Start mapping from
    # Foxy + the installed slam setup only, like the factory terminal.
    env = dict(os.environ)
    for key in ('AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'CMAKE_PREFIX_PATH',
                'ROS_PACKAGE_PATH', 'PYTHONPATH', 'RCUTILS_LOGGING_USE_STDOUT'):
        env.pop(key, None)
    for key in ('PATH', 'LD_LIBRARY_PATH'):
        if key in env:
            env[key] = os.pathsep.join(v for v in env[key].split(os.pathsep)
                                      if '/nav/install/' not in v and '/navigation2-foxy/install/' not in v)
    env.update(ROS_LOG_DIR=str(job/'ros_logs'), PYTHONDONTWRITEBYTECODE='1')
    return env


def run_isolated(command, job):
    requested = False
    def stop(*unused):
        nonlocal requested
        requested = True

    previous = {sig: signal.signal(sig, stop) for sig in
                (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    try:
        process = subprocess.Popen(command, cwd=str(job), start_new_session=True,
                                   env=mapping_environment(job))
        sent = False
        marker = job/'launch.pid'
        while process.poll() is None:
            if requested and not sent and marker.is_file():
                pid = int(marker.read_text())
                try:
                    if os.getpgid(pid) != process.pid:
                        raise RuntimeError('无法核对本批次 ROS launch 进程组')
                    os.kill(pid, signal.SIGINT)
                    sent = True
                except ProcessLookupError:
                    pass
            try:
                process.wait(timeout=.2)
            except subprocess.TimeoutExpired:
                pass
        return process.returncode, sent
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def run_capture(factory, project, name, job, expected):
    factory, project, job = map(Path, (factory, project, job))
    result_file = job/'mapping_result.json'
    record = dict(name=name, phase='starting', source='factory_Faster-LIO',
                  isolation='private map mount', factory_inputs=expected)
    with named.SessionLock(project):
        before = None
        try:
            named.require_idle()
            if factory_inputs(factory) != expected:
                raise RuntimeError('原厂建图文件已变化，拒绝启动')
            before = named.map_fingerprint(factory/'system/map')
            command = named.factory_command(factory, 'mapping', job/'factory_mapping.launch.py')
            command = isolated_command(factory, job, command)
            record.update(phase='mapping', factory_maps_before=before)
            named.write_record(result_file, record)
            code, interrupted = run_isolated(command, job)
            record.update(returncode=code, operator_stopped=interrupted)
            if code != 0:
                raise RuntimeError('原厂建图未正常退出，请检查本批次 mapping.log 和 output 目录')
            source = job/'output/lite3.pcd'
            if source.is_symlink() or not source.is_file():
                raise RuntimeError('未收到本批次原厂 PCD，未发布地图')
            points = named.validate_pcd(source)
            destination = job/(name+'.pcd')
            with source.open('rb') as inp, destination.open('xb') as out:
                shutil.copyfileobj(inp, out, 1024 * 1024)
            digest = named.sha256(destination)
            if digest != named.sha256(source):
                raise RuntimeError('命名 PCD 与原厂输出校验不一致')
            record.update(phase='saved', path=str(destination), sha256=digest,
                          points=points)
        except BaseException as error:
            record.update(phase='failed', error=str(error))
            raise
        finally:
            try:
                record['originals_unchanged'] = before is not None and named.map_fingerprint(factory/'system/map') == before
                record['factory_files_unchanged'] = factory_inputs(factory) == expected
                if before is not None and not (record['originals_unchanged'] and record['factory_files_unchanged']):
                    record.update(phase='failed', error='原厂文件完整性核对失败')
            except (OSError, ValueError) as error:
                record.update(phase='failed', error='原厂文件核对失败：'+str(error))
            named.write_record(result_file, record)
    return record
