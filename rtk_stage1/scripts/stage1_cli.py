#!/usr/bin/env python3
"""Lite3 RTK stage-1 CLI (runs on Jetson for hardware commands; self-test also on VM)."""
import argparse
import contextlib
import datetime
import fcntl
import hashlib
import json
import math
import os
import re
import shlex
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
STAGE1 = ROOT / 'rtk_stage1'
WS = ROOT / 'rtk_stage1_ws'
PKG = WS / 'src' / 'rtk_stage1'
if PKG.is_dir() and str(PKG) not in sys.path:
    sys.path.insert(0, str(PKG))
CONFIG_DIR = STAGE1 / 'config'
DEFAULTS_PATH = CONFIG_DIR / 'stage1_defaults.yaml'
STATE_DIR = STAGE1 / 'results' / 'state'
SCRIPT_DIR = STAGE1 / 'scripts'
LAUNCH_FILE = STAGE1 / 'launch' / 'lio_isolated.launch.py'
FACTORY_ROOT = Path('/home/ysc/lite_cog_ros2')
ROS_SETUP = Path('/opt/ros/foxy/setup.bash')
WS_SETUP = WS / 'install' / 'setup.bash'
BUSY_NAMES = {'run_mapping_online', 'run_mapping_offline', 'my_octomap',
              'hdl_localization_composition', 'controller_server', 'planner_server',
              'bt_navigator', 'recoveries_server', 'waypoint_follower',
              'mapping_c16.launch.py', 'lidar_localization', 'fast_lio'}


def utc_now():
    return datetime.datetime.utcnow().strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3] + 'Z'


def utc_stamp():
    return datetime.datetime.utcnow().strftime('%Y%m%dT%H%M%SZ')


def iso(epoch=None):
    dt = datetime.datetime.utcfromtimestamp(epoch if epoch is not None else time.time())
    return dt.strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3] + 'Z'


def load_defaults():
    import yaml
    if DEFAULTS_PATH.is_file():
        return yaml.safe_load(DEFAULTS_PATH.read_text()) or {}
    return {}


def write_json(path, obj):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_text(json.dumps(obj, indent=2, ensure_ascii=False) + '\n')
    tmp.replace(path)


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def require_ros():
    if not ROS_SETUP.is_file():
        raise SystemExit('未找到 /opt/ros/foxy/setup.bash，请在 Jetson 上运行该命令')
    if not WS_SETUP.is_file():
        raise SystemExit('未找到 %s，请先部署并编译 rtk_stage1_ws' % WS_SETUP)


def ros_shell(cmd_args, domain=0, localhost_only=False, ws=True, extra_env=None, extra_sources=None):
    lines = ['set -e', 'source /opt/ros/foxy/setup.bash']
    if ws:
        lines.append('source ' + shlex.quote(str(WS_SETUP)))
    for src in (extra_sources or []):
        if Path(src).is_file():
            lines.append('source ' + shlex.quote(str(src)))
    lines.append('export ROS_DOMAIN_ID=%d' % int(domain))
    lines.append('export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp')
    lines.append('export ROS_LOCALHOST_ONLY=%d' % (1 if localhost_only else 0))
    for key, value in (extra_env or {}).items():
        lines.append('export %s=%s' % (key, shlex.quote(str(value))))
    lines.append('exec ' + shlex.join([str(a) for a in cmd_args]))
    return '\n'.join(lines) + '\n'


def run_ros(cmd_args, timeout=30, domain=0, localhost_only=False, ws=True, cwd=None, foxy=True):
    if foxy:
        shell = ros_shell(cmd_args, domain=domain, localhost_only=localhost_only, ws=ws)
        argv = ['bash', '--noprofile', '--norc', '-c', shell]
    else:
        argv = cmd_args
    return subprocess.run(argv, capture_output=True, text=True, timeout=timeout, cwd=cwd)


def systemctl_active(name):
    try:
        r = subprocess.run(['systemctl', 'is-active', name], capture_output=True, text=True, timeout=10)
        return r.stdout.strip()
    except Exception:
        return 'unknown'


def get_boot_id():
    try:
        return Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    except OSError:
        return None


def proc_cmdline(pid):
    try:
        return Path('/proc/%d/cmdline' % int(pid)).read_bytes().replace(b'\0', b' ').decode(errors='replace')
    except OSError:
        return None


def busy_processes():
    found = []
    for d in Path('/proc').iterdir():
        if not d.name.isdigit():
            continue
        pid = int(d.name)
        if pid == os.getpid():
            continue
        try:
            raw = (d / 'cmdline').read_bytes().split(b'\0')
            args = [v.decode(errors='replace') for v in raw if v]
        except OSError:
            continue
        if not args:
            continue
        names = [Path(a).name.lower() for a in args]
        if any(n in BUSY_NAMES for n in names):
            # our own isolated process is also run_mapping_online; callers decide
            found.append(dict(pid=pid, args=args))
    return found


@contextlib.contextmanager
def ops_lock():
    STATE_DIR.mkdir(parents=True, exist_ok=True)
    path = STATE_DIR / '.stage1_ops.lock'
    stream = path.open('a')
    try:
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('另一个 RTK stage1 操作正在进行')
        yield
    finally:
        stream.close()


def start_bg(name, shell, log_path, marker, cwd=None):
    log_path = Path(log_path)
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log = log_path.open('w')
    proc = subprocess.Popen(['bash', '--noprofile', '--norc', '-c', shell],
                            stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                            start_new_session=True, cwd=cwd)
    return dict(name=name, pid=proc.pid, pgid=proc.pid, marker=marker,
                log=str(log_path), proc=proc, log_handle=log)


def start_ros_bg(name, cmd_args, log_path, marker, domain=0, localhost_only=False,
                 ws=True, cwd=None, extra_env=None, extra_sources=None):
    shell = ros_shell(cmd_args, domain=domain, localhost_only=localhost_only, ws=ws,
                      extra_env=extra_env, extra_sources=extra_sources)
    return start_bg(name, shell, log_path, marker, cwd=cwd)


def wait_pid_exit(pid, timeout):
    end = time.time() + timeout
    while time.time() < end:
        if not Path('/proc/%d' % pid).exists():
            return True
        time.sleep(0.2)
    return not Path('/proc/%d' % pid).exists()


def stop_bg(entry, sig=signal.SIGINT, timeout=12.0, escalate=True):
    """Signal a process group we started after verifying the process marker."""
    pid = entry['pid']
    marker = entry.get('marker', '')
    cmd = proc_cmdline(pid)
    if cmd is None:
        return dict(pid=pid, name=entry.get('name'), status='already_exited')
    if marker and marker not in cmd:
        return dict(pid=pid, name=entry.get('name'), status='marker_mismatch_not_signaled')
    try:
        os.killpg(pid, sig)
    except ProcessLookupError:
        return dict(pid=pid, name=entry.get('name'), status='already_exited')
    except OSError as exc:
        try:
            os.kill(pid, sig)
        except OSError:
            return dict(pid=pid, name=entry.get('name'), status='signal_failed:%s' % exc)
    exited = False
    if entry.get('proc') is not None:
        try:
            entry['proc'].wait(timeout=timeout)
            exited = True
        except Exception:
            exited = wait_pid_exit(pid, 0.5)
    else:
        exited = wait_pid_exit(pid, timeout)
    if not exited and escalate:
        # wait for graceful shutdown in the process group, then escalate
        deadline = time.time() + 5.0
        while time.time() < deadline and group_alive(pid):
            time.sleep(0.2)
        if group_alive(pid):
            try:
                os.killpg(pid, signal.SIGTERM)
            except OSError:
                pass
            time.sleep(2.0)
        if group_alive(pid):
            try:
                os.killpg(pid, signal.SIGKILL)
            except OSError:
                pass
        exited = not group_alive(pid)
    try:
        if entry.get('log_handle'):
            entry['log_handle'].close()
    except Exception:
        pass
    return dict(pid=pid, name=entry.get('name'), status='stopped' if not group_alive(pid) else 'still_alive',
                signal=signal.Signals(sig).name)


def group_alive(pgid):
    for d in Path('/proc').iterdir():
        if not d.name.isdigit():
            continue
        try:
            stat = (d / 'stat').read_text()
            fields = stat[stat.rfind(')') + 2:].split()
            if int(fields[2]) == int(pgid):
                return True
        except (OSError, IndexError, ValueError):
            continue
    return False


def topic_info(topic, domain=0, timeout=20):
    try:
        r = run_ros(['ros2', 'topic', 'info', topic], timeout=timeout, domain=domain)
    except subprocess.TimeoutExpired:
        return dict(publishers=None, subscriptions=None, timeout=True,
                    error='ros2 topic info timed out after %ss' % timeout)
    out = r.stdout
    m = re.search(r'Publisher count:\s*(\d+)', out)
    publishers = int(m.group(1)) if m else None
    m2 = re.search(r'Subscription count:\s*(\d+)', out)
    subs = int(m2.group(1)) if m2 else None
    return dict(publishers=publishers, subscriptions=subs, raw=out.strip(), stderr=r.stderr[-500:])


def topic_list(domain=0, timeout=20):
    try:
        r = run_ros(['ros2', 'topic', 'list'], timeout=timeout, domain=domain)
    except subprocess.TimeoutExpired:
        return []
    return [line.strip() for line in r.stdout.splitlines() if line.strip().startswith('/')]


def run_probe(duration, out_path=None, domain=0, localhost_only=False, extra_args=None):
    args = [sys.executable, str(SCRIPT_DIR / 'ros_probe.py'), '--duration', str(duration)]
    if out_path:
        args += ['--out', str(out_path)]
    if extra_args:
        args += list(extra_args)
    r = run_ros(args, timeout=duration + 20, domain=domain, localhost_only=localhost_only, ws=True)
    data = None
    if out_path and Path(out_path).is_file():
        try:
            data = json.loads(Path(out_path).read_text())
        except ValueError:
            data = None
    if data is None:
        try:
            text = r.stdout
            idx = text.find('{')
            data = json.loads(text[idx:]) if idx >= 0 else None
        except ValueError:
            data = None
    return dict(returncode=r.returncode, data=data, stdout=r.stdout[-2000:], stderr=r.stderr[-2000:])


def key_factory_hashes():
    files = [
        '/home/ysc/lite_cog_ros2/system/map/lite3.pcd',
        '/home/ysc/lite_cog_ros2/slam/install/faster_lio/lib/faster_lio/run_mapping_online',
        '/home/ysc/lite_cog_ros2/slam/src/faster_lio/config/c16.yaml',
        '/home/ysc/lite_cog_ros2/slam/src/faster_lio/launch/mapping_c16.launch.py',
        '/home/ysc/lite_cog_ros2/nav/src/hdl_localization/launch/lite_localization.launch.py',
        '/opt/lite3-rtk/lite3_rtk_client.py',
        '/opt/lite3-rtk/gnss.py',
    ]
    out = {}
    for path in files:
        p = Path(path)
        out[path] = sha256_file(p) if p.is_file() else None
    return out


def make_lio_isolated_config(factory_config_text, pcd_output_path, dest):
    """Copy factory c16.yaml text verbatim and add only pcd_save.output_path."""
    import yaml
    lines = factory_config_text.splitlines(True)
    out = []
    in_pcd = False
    inserted = False
    for line in lines:
        out.append(line)
        stripped = line.strip()
        if stripped == 'pcd_save:':
            in_pcd = True
            continue
        if in_pcd and not inserted:
            indent = len(line) - len(line.lstrip(' '))
            # insert after interval line (or before leaving pcd_save block)
            if stripped.startswith('interval:'):
                out.append('      output_path: "%s"\n' % str(pcd_output_path))
                inserted = True
                in_pcd = False
    if not inserted:
        raise RuntimeError('未能向 Faster-LIO 配置插入 pcd_save.output_path')
    text = ''.join(out)
    parsed = yaml.safe_load(text)
    orig = yaml.safe_load(factory_config_text)
    params = parsed['faster_lio_online']['ros__parameters']
    orig_params = orig['faster_lio_online']['ros__parameters']
    if params['pcd_save'].get('output_path') != str(pcd_output_path):
        raise RuntimeError('生成的隔离配置 path 校验失败')
    params['pcd_save'].pop('output_path')
    if params != orig_params:
        raise RuntimeError('生成的隔离配置与原厂算法参数不一致')
    Path(dest).write_text(text)
    return dest


def cmd_self_test(args):
    outdir = args.output_dir or str(STAGE1 / 'results' / ('self_test_' + utc_stamp()))
    tests_dir = STAGE1 / 'tests'
    ext_sim = CONFIG_DIR / 'gnss_extrinsics_sim.yaml'
    from rtk_stage1.self_test import main as st_main
    return st_main(['--output-dir', outdir, '--tests-dir', str(tests_dir),
                    '--extrinsics-sim', str(ext_sim)])


def cmd_gnss_check(args):
    require_ros()
    from rtk_stage1 import bridge_core, heading
    defaults = load_defaults()
    outdir = (Path(args.output_dir) if args.output_dir else (STAGE1 / 'results' / ('gnss_check_' + utc_stamp()))).resolve()
    outdir.mkdir(parents=True, exist_ok=True)
    data_source = 'REAL_GNSS_DIAGNOSTIC_ONLY'
    checks = {}
    services = {name: systemctl_active(name) for name in
                ('lite3-rtk-tunnel.service', 'lite3-rtk-client.service')}
    checks['services'] = dict(services=services,
                              ok=all(v == 'active' for v in services.values()))
    serial_links = sorted(str(p) for p in Path('/dev/serial/by-id').glob('*RTK*')) if Path('/dev/serial/by-id').is_dir() else []
    tty = sorted(str(p) for p in Path('/dev').glob('ttyUSB*'))
    checks['serial_device'] = dict(by_id=serial_links, tty_usb=tty,
                                   ok=bool(serial_links or tty),
                                   note='Presence check only; serial port not opened by this command.')
    snapshot_path = Path((defaults.get('bridge') or {}).get('snapshot_path', '/run/lite3-rtk/latest.json'))
    try:
        snapshot = json.loads(snapshot_path.read_text())
        snap_error = None
    except Exception as exc:
        snapshot, snap_error = {}, repr(exc)
    state = bridge_core.evaluate_snapshot(snapshot, get_boot_id(), time.monotonic(), time.time(),
                                          data_source=data_source, mapping_session=None,
                                          georeference_eligible=False)
    checks['snapshot'] = dict(path=str(snapshot_path), readable=not snap_error, error=snap_error,
                              snapshot_fresh=state['snapshot_fresh'],
                              position_valid=state['position_valid'],
                              fix_type=state['fix_type'],
                              ok=(not snap_error and state['snapshot_fresh']))
    # ensure bridge publishes really
    node_list = run_ros(['ros2', 'node', 'list'], timeout=8).stdout
    bridge_running = 'gnss_bridge' in node_list
    temp_bridge = None
    bridge_entry = None
    try:
        if not bridge_running:
            temp_bridge = Path(outdir / 'bridge.log')
            bridge_entry = start_ros_bg(
                'bridge',
                ['ros2', 'run', 'rtk_stage1', 'gnss_bridge', '--ros-args',
                 '-p', 'snapshot_path:=' + str(snapshot_path),
                 '-p', 'data_source:=' + data_source,
                 '-p', 'publish_rate_hz:=1.0'],
                temp_bridge, marker='gnss_bridge', domain=0)
            time.sleep(1.5)
        probe = run_probe(args.duration, outdir / 'probe.json', domain=0)
        pdata = probe.get('data') or {}
        latest = pdata.get('latest') or {}
        counts = pdata.get('counts') or {}
        fix = latest.get('fix')
        hdg = (latest.get('heading') or {}).get('data')
        st = (latest.get('status') or {}).get('data')
        tref = (latest.get('time_reference') or {}).get('data')
        topics_ok = all(counts.get(k, 0) > 0 for k in ('fix', 'heading', 'status', 'time_reference'))
        consistency = {}
        if fix and st:
            if st.get('position_valid'):
                consistency['fix_status_valid'] = int(fix.get('status', -1)) >= 0
                consistency['fix_altitude_matches_ellipsoid_height'] = bool(
                    st.get('ellipsoid_height_m') is not None and
                    abs(float(fix.get('ellipsoid_height_m', float('nan'))) - float(st['ellipsoid_height_m'])) < 1e-6)
                consistency['latlon_finite'] = (math.isfinite(fix.get('latitude_deg', float('nan'))) and
                                                math.isfinite(fix.get('longitude_deg', float('nan'))))
            else:
                consistency['invalid_fix_is_no_fix'] = int(fix.get('status', 0)) == -1
                consistency['invalid_fix_nan_position'] = (not math.isfinite(fix.get('latitude_deg', float('nan'))))
        if hdg:
            consistency['heading_valid_flag_consistent'] = bool(hdg.get('valid')) == bool(st.get('heading_valid') if st else hdg.get('valid'))
            if not hdg.get('valid'):
                consistency['invalid_heading_no_yaw'] = hdg.get('heading_deg') is None
        if fix and tref:
            consistency['fix_header_stamp_matches_gnss_time'] = (
                st is not None and st.get('gnss_time') is not None and
                abs(float(fix.get('header_stamp_s', 0)) - _parse_iso(tref.get('gnss_time'))) < 1.0)
        probe_ok = all(counts.get(k, 0) > 0 for k in ('fix', 'heading', 'status', 'time_reference'))
        checks['bridge'] = dict(running_before=bridge_running, temporary_started=bridge_entry is not None,
                                counts=counts, topics_ok=probe_ok,
                                consistency=consistency,
                                consistency_ok=all(consistency.values()) if consistency else False,
                                ok=bool(probe_ok and consistency and all(consistency.values())))
        heading_doc = hdg or {}
        thresholds = defaults.get('heading') or {}
        usable, reasons = heading.heading_quality_check(
            heading_doc.get('valid'), heading_doc.get('heading_std_deg'),
            heading_doc.get('baseline_length_m'),
            heading_doc.get('solution_status'), heading_doc.get('solution_type'),
            max_std_deg=thresholds.get('max_std_deg', 5.0),
            min_baseline_m=thresholds.get('min_baseline_m', 0.2),
            allowed_solution_types=tuple(thresholds.get('allowed_solution_types', ['NARROW_INT'])))
        # latest raw snapshot view for report
        raw_latest = {}
        for key in ('timestamp', 'fix_type', 'gga_quality', 'satellites_used', 'satellites_tracked',
                    'hdop', 'pdop', 'vdop', 'diff_age_s', 'position_age_s',
                    'heading_valid', 'heading_deg', 'heading_std_deg', 'baseline_length_m',
                    'heading_solution_status', 'heading_solution_type',
                    'latitude_deg', 'longitude_deg', 'altitude_msl_m', 'ellipsoid_height_m',
                    'geoid_separation_m', 'gnss_time', 'position_received_at',
                    'heading_received_at', 'system_minus_gnss_s', 'clock_consistent_with_gnss',
                    'rtcm_bytes_received', 'rtcm_bytes_written', 'rtcm_frames_written',
                    'serial_disconnect_count', 'ntrip_auth_failures', 'caster_connected',
                    'ntrip_state', 'serial_connected'):
            raw_latest[key] = snapshot.get(key)
        result = dict(
            schema_version='rtk-stage1/gnss_check/1', generated_at_utc=utc_now(),
            data_source=data_source, mapping_session=None, georeference_eligible=False,
            outdoor_rtk_mapping_supported=False,
            note='Window-side real GNSS for hardware/interface verification only; RTK mapping is outdoor-only.',
            checks=checks,
            snapshot_state={k: state.get(k) for k in (
                'snapshot_fresh', 'position_valid', 'fix_type', 'gga_quality',
                'satellites_used', 'satellites_tracked', 'hdop', 'diff_age_s',
                'position_age_s', 'snapshot_age_s', 'gnss_time', 'position_received_at',
                'heading_received_at', 'system_minus_gnss_s', 'clock_consistent_with_gnss',
                'latitude_deg', 'longitude_deg', 'altitude_msl_m', 'ellipsoid_height_m',
                'heading_valid', 'heading_deg', 'heading_std_deg', 'baseline_length_m',
                'heading_solution_status', 'heading_solution_type', 'pitch_deg', 'pitch_valid',
                'reasons')},
            raw_snapshot_fields=raw_latest,
            probe_counts=counts,
            heading_quality=dict(usable=usable, reasons=reasons,
                                 thresholds=dict(max_std_deg=thresholds.get('max_std_deg', 5.0),
                                                 min_baseline_m=thresholds.get('min_baseline_m', 0.2),
                                                 allowed_solution_types=thresholds.get('allowed_solution_types', ['NARROW_INT']))),
            bridge_messages_latest=dict(fix=fix, heading=hdg, status=st, time_reference=tref),
            ok=bool(checks['services']['ok'] and checks['serial_device']['ok'] and
                    checks['snapshot']['ok'] and checks['bridge']['ok']),
        )
        write_json(outdir / 'gnss_check.json', result)
        write_json(outdir / 'metadata.json', dict(
            data_source=data_source, mapping_session=None, georeference_eligible=False,
            run_id=outdir.name, started_utc=result['generated_at_utc'],
            note=result['note']))
        print(render_gnss_summary(result))
        print('\nRESULT_DIR ' + str(outdir))
        return 0 if result['ok'] else 1
    finally:
        if bridge_entry is not None:
            stop_bg(bridge_entry, timeout=6.0)


def _parse_iso(text):
    from rtk_stage1.time_sync import parse_iso_utc
    try:
        return parse_iso_utc(text)
    except Exception:
        return float('nan')


def render_gnss_summary(result):
    st = result['snapshot_state']
    hq = result['heading_quality']
    lines = [
        '============ Lite3 RTK 窗边 GNSS 检查 ============',
        '数据标签：REAL_GNSS_DIAGNOSTIC_ONLY（仅硬件/接口验证，不得用于正式地图配准）',
        'RTK 网络服务：' + ', '.join('%s=%s' % kv for kv in result['checks']['services']['services'].items()),
        '串口设备存在：' + str(result['checks']['serial_device']['ok']) + '（本命令不打开串口）',
        '快照可读且新鲜：' + str(result['checks']['snapshot']['ok']),
        'GNSS Bridge 话题计数：' + str(result['probe_counts']),
        '定位状态：%s / quality=%s / position_valid=%s' % (
            st.get('fix_type'), st.get('gga_quality'), st.get('position_valid')),
        '纬度：%s  经度：%s' % (st.get('latitude_deg'), st.get('longitude_deg')),
        '海拔H：%s m  椭球高h：%s m' % (st.get('altitude_msl_m'), st.get('ellipsoid_height_m')),
        '卫星：使用 %s / 跟踪 %s；HDOP=%s；差分龄期=%s s' % (
            st.get('satellites_used'), st.get('satellites_tracked'), st.get('hdop'), st.get('diff_age_s')),
        'GNSS 时间：%s；本地位置接收：%s；航向接收：%s' % (
            st.get('gnss_time'), st.get('position_received_at'), st.get('heading_received_at')),
        '双天线航向：valid=%s heading=%s std=%s baseline=%s solution=%s/%s' % (
            st.get('heading_valid'), st.get('heading_deg'), st.get('heading_std_deg'),
            st.get('baseline_length_m'), st.get('heading_solution_status'), st.get('heading_solution_type')),
        '航向用于自动初始化的质量门槛：usable=%s reasons=%s' % (
            hq['usable'], ','.join(hq['reasons']) if hq['reasons'] else '无'),
        'Bridge 一致性：' + str(result['checks']['bridge'].get('consistency')),
        '总体接口检查：%s' % ('通过' if result['ok'] else '未通过'),
        '==================================================']
    return '\n'.join(lines)


def stop_entry_dict(entry):
    """Serialize a runtime process entry for state files (without live Popen)."""
    return {k: entry.get(k) for k in ('name', 'pid', 'pgid', 'marker', 'log')}


def pid_alive_marker(pid, marker):
    cmd = proc_cmdline(pid)
    return bool(cmd is not None and (not marker or marker in cmd))


def cmd_indoor_check(args):
    require_ros()
    from rtk_stage1 import session_io
    from rtk_stage1.trajectory_io import export_lio_csv, export_rtk_csv, read_jsonl
    defaults = load_defaults()
    duration = float(args.duration)
    job = (Path(args.output_dir) if args.output_dir else (STAGE1 / 'results' / ('indoor_check_' + utc_stamp()))).resolve()
    job.mkdir(parents=True, exist_ok=True)
    (job / 'Log').mkdir(exist_ok=True)
    (job / 'recorded').mkdir(exist_ok=True)
    result = dict(
        schema_version='rtk-stage1/indoor_check/1', started_utc=utc_now(), job_dir=str(job),
        data_source='REAL_GNSS_DIAGNOSTIC_ONLY', mapping_session=None,
        georeference_eligible=False, outdoor_session=False,
        rtk_mapping_supported=False,
        note=('Indoor static Faster-LIO + GNSS bridge/recorder check only. RTK mapping is '
              'outdoor-only and is not supported indoors; no map georeference is produced; '
              'no motion commands are sent.'),
        checks={}, processes=[], errors=[])
    entries = []
    with ops_lock():
        try:
            # preconditions
            pre_hashes = key_factory_hashes()
            result['checks']['factory_hashes_before'] = pre_hashes
            # no other mapping/nav
            busy = [p for p in busy_processes()
                    if not (os.getpid() in (p['pid'],) or p['pid'] == os.getpid())]
            # exclude our CLI shell processes: check args for known launch markers only
            busy_real = [p for p in busy if any(Path(a).name.lower() in BUSY_NAMES for a in p['args'])]
            result['checks']['busy_before'] = busy_real
            if busy_real:
                raise RuntimeError('已有建图/导航进程在运行：' + json.dumps(busy_real[:3]))
            lidar_info = topic_info('/rslidar_points')
            imu_info = topic_info('/imu/data')
            lidar_entry = None
            lidar_started = False
            if lidar_info.get('publishers') == 0 and imu_info.get('publishers') == 1:
                # Reuse/start the factory Mid-360 driver (allowed sensor startup); stop it afterwards
                # only if this check started it.
                lidar_log = job / 'lidar.log'
                lidar_entry = start_bg(
                    'factory_lidar',
                    ros_shell(['bash', str(FACTORY_ROOT / 'system/scripts/lidar/start_livox.sh')],
                              domain=0, ws=False),
                    lidar_log, marker='start_livox.sh', cwd=str(job))
                entries.append(lidar_entry)
                lidar_started = True
                t0 = time.time()
                while time.time() - t0 < 25.0:
                    if lidar_entry['proc'].poll() is not None:
                        tail = lidar_log.read_text(errors='replace')[-1200:] if lidar_log.is_file() else ''
                        raise RuntimeError('原厂 Mid-360 启动进程提前退出：' + tail)
                    lidar_info = topic_info('/rslidar_points')
                    if lidar_info.get('publishers') == 1:
                        break
                    time.sleep(1.5)
                if lidar_info.get('publishers') != 1:
                    tail = lidar_log.read_text(errors='replace')[-1200:] if lidar_log.is_file() else ''
                    raise RuntimeError('启动原厂 Mid-360 后 /rslidar_points 发布者仍非 1（%s）：%s' %
                                       (lidar_info.get('publishers'), tail))
            result['checks']['sensors'] = dict(rslidar_points=lidar_info, imu_data=imu_info,
                                               factory_lidar_started_by_check=lidar_started)
            if lidar_info.get('publishers') != 1 or imu_info.get('publishers') != 1:
                raise RuntimeError('需要唯一的 /rslidar_points 与 /imu/data 发布者（当前 %s / %s）' %
                                   (lidar_info.get('publishers'), imu_info.get('publishers')))
            lio_bin = WS / 'install' / 'faster_lio' / 'lib' / 'faster_lio' / 'run_mapping_online'
            if not lio_bin.is_file():
                raise RuntimeError('未找到隔离 Faster-LIO 可执行文件：%s（请先编译 rtk_stage1_ws）' % lio_bin)
            result['checks']['isolated_lio_binary'] = str(lio_bin)
            # config
            factory_cfg = CONFIG_DIR / 'factory_c16_reference.yaml'
            isolated_cfg = job / 'lio_config_c16_isolated.yaml'
            make_lio_isolated_config(factory_cfg.read_text(), job / 'lio_indoor_static.pcd', isolated_cfg)
            result['checks']['factory_config_sha256'] = sha256_file(factory_cfg)
            result['checks']['isolated_config_sha256'] = sha256_file(isolated_cfg)
            result['checks']['isolated_config_note'] = 'factory c16.yaml verbatim + pcd_save.output_path only'
            # memory/load before
            def sys_snapshot():
                try:
                    mem = {}
                    for line in Path('/proc/meminfo').read_text().splitlines():
                        if ':' in line:
                            k, v = line.split(':', 1)
                            mem[k] = int(v.strip().split()[0])
                    return dict(loadavg=Path('/proc/loadavg').read_text().strip(),
                                mem_total_kb=mem.get('MemTotal'), mem_available_kb=mem.get('MemAvailable'))
                except Exception as exc:
                    return dict(error=str(exc))
            result['system_before'] = sys_snapshot()
            # start LIO
            lio_log = job / 'lio.log'
            lio_entry = start_ros_bg(
                'lio', ['ros2', 'launch', '--noninteractive', str(LAUNCH_FILE),
                        'config_file:=' + str(isolated_cfg)],
                lio_log, marker='lio_isolated.launch.py', domain=0, cwd=str(job))
            entries.append(lio_entry)
            # wait for /Odometry
            t0 = time.time()
            odom_ready = False
            while time.time() - t0 < 45.0:
                if lio_entry['proc'].poll() is not None:
                    break
                info = topic_info('/Odometry', timeout=12)
                if (info.get('publishers') or 0) >= 1:
                    odom_ready = True
                    break
                time.sleep(2.0)
            result['checks']['lio_started'] = dict(odometry_publisher_ready=odom_ready,
                                                   alive=lio_entry['proc'].poll() is None)
            if not odom_ready:
                raise RuntimeError('Faster-LIO 在 35 秒内未发布 /Odometry，请查看 %s' % lio_log)
            # start bridge + recorder
            bridge_entry = start_ros_bg(
                'bridge', ['ros2', 'run', 'rtk_stage1', 'gnss_bridge', '--ros-args',
                           '-p', 'snapshot_path:=/run/lite3-rtk/latest.json',
                           '-p', 'data_source:=REAL_GNSS_DIAGNOSTIC_ONLY',
                           '-p', 'publish_rate_hz:=1.0'],
                job / 'bridge.log', marker='gnss_bridge', domain=0)
            entries.append(bridge_entry)
            recorder_entry = start_ros_bg(
                'recorder', ['ros2', 'run', 'rtk_stage1', 'rtk_sync_recorder', '--ros-args',
                             '-p', 'output_dir:=' + str(job / 'recorded'),
                             '-p', 'data_source:=REAL_GNSS_DIAGNOSTIC_ONLY'],
                job / 'recorder.log', marker='rtk_sync_recorder', domain=0)
            entries.append(recorder_entry)
            time.sleep(2.0)
            # topics to record (present ones)
            configured_topics = (defaults.get('recording') or {}).get('topics') or [
                '/rslidar_points', '/imu/data', '/Odometry', '/path', '/gnss/fix', '/gnss/heading',
                '/gnss/status', '/gnss/time_reference', '/tf', '/tf_static']
            present = set(topic_list(domain=0))
            record_topics = [t for t in configured_topics if t in present]
            absent_topics = [t for t in configured_topics if t not in present]
            result['checks']['record_topics'] = dict(requested=configured_topics,
                                                     recording=record_topics, absent=absent_topics)
            bag_dir = job / 'bag'
            bag_entry = start_ros_bg(
                'bag', ['ros2', 'bag', 'record', '-o', str(bag_dir), '-s', 'sqlite3'] + record_topics,
                job / 'bag.log', marker='ros2 bag record', domain=0)
            entries.append(bag_entry)
            time.sleep(2.0)
            # wait requested duration
            t_start = time.time()
            alive_checks = []
            while time.time() - t_start < duration:
                time.sleep(min(2.0, max(0.2, duration - (time.time() - t_start))))
                alive_checks.append(dict(t=round(time.time() - t_start, 1),
                                         lio=lio_entry['proc'].poll() is None,
                                         recorder=recorder_entry['proc'].poll() is None,
                                         bag=bag_entry['proc'].poll() is None))
            result['checks']['during_run'] = alive_checks
            # live probe
            probe = run_probe(2.5, job / 'probe_live.json', domain=0)
            result['live_probe_counts'] = (probe.get('data') or {}).get('counts')
            # stop order: bag, recorder, bridge, lio
            stop_results = []
            stop_results.append(stop_bg(bag_entry, sig=signal.SIGINT, timeout=15.0))
            entries.remove(bag_entry)
            stop_results.append(stop_bg(recorder_entry, sig=signal.SIGINT, timeout=10.0))
            entries.remove(recorder_entry)
            stop_results.append(stop_bg(bridge_entry, sig=signal.SIGINT, timeout=8.0))
            entries.remove(bridge_entry)
            # LIO SIGINT to trigger Finish PCD save + trajectory save; allow up to 60s
            stop_results.append(stop_bg(lio_entry, sig=signal.SIGINT, timeout=60.0))
            entries.remove(lio_entry)
            result['checks']['stop_results'] = stop_results
            if lidar_started and lidar_entry is not None and lidar_entry in entries:
                result['checks']['factory_lidar_stop'] = stop_bg(
                    lidar_entry, sig=signal.SIGINT, timeout=15.0)
                entries.remove(lidar_entry)
                time.sleep(1.5)
                result['checks']['rslidar_publishers_after_lidar_stop'] = topic_info(
                    '/rslidar_points').get('publishers')
            time.sleep(1.0)
            # collect LIO artifacts
            lio_text = lio_log.read_text(errors='replace') if lio_log.is_file() else ''
            pcd = job / 'lio_indoor_static.pcd'
            traj = job / 'Log' / 'traj.txt'
            lio_checks = dict(
                log_contains_c16=('Using C16 Lidar' in lio_text or 'lidar_type 4' in lio_text),
                log_contains_finish=('finish done' in lio_text or 'save trajectory' in lio_text),
                pcd_path=str(pcd), pcd_exists=pcd.is_file(),
                pcd_bytes=(pcd.stat().st_size if pcd.is_file() else 0),
                pcd_sha256=(sha256_file(pcd) if pcd.is_file() else None),
                trajectory_path=str(traj), trajectory_exists=traj.is_file(),
                trajectory_lines=(len(traj.read_text().splitlines()) if traj.is_file() else 0),
            )
            if traj.is_file():
                shutil.copyfile(traj, job / 'lio_faster_lio_traj.txt')
            result['checks']['lio'] = lio_checks
            # recorder files
            rec_summary_path = job / 'recorded' / 'recorder_summary.json'
            rec_summary = json.loads(rec_summary_path.read_text()) if rec_summary_path.is_file() else {}
            odom_rows = read_jsonl(job / 'recorded' / 'odometry.jsonl')
            fix_rows = read_jsonl(job / 'recorded' / 'fix.jsonl')
            heading_rows = read_jsonl(job / 'recorded' / 'heading.jsonl')
            status_rows = read_jsonl(job / 'recorded' / 'status.jsonl')
            lio_csv_path = export_lio_csv(odom_rows, job / 'lio_trajectory.csv')
            gnss_samples, _, origin_info = session_io.load_gnss_samples(job / 'recorded', None)
            export_rtk_csv(gnss_samples, job / 'rtk_trajectory.csv',
                           data_source='REAL_GNSS_DIAGNOSTIC_ONLY', mapping_session=None,
                           georeference_eligible=False)
            stamps = [r.get('header_stamp_s') for r in odom_rows if isinstance(r.get('header_stamp_s'), (int, float))]
            recv = [r.get('receive_epoch_s') for r in odom_rows if isinstance(r.get('receive_epoch_s'), (int, float))]
            rec_checks = dict(
                recorder_summary=rec_summary,
                odometry_rows=len(odom_rows), fix_rows=len(fix_rows),
                heading_rows=len(heading_rows), status_rows=len(status_rows),
                frame_ids=sorted(set(str(r.get('frame_id')) for r in odom_rows)),
                child_frame_ids=sorted(set(str(r.get('child_frame_id')) for r in odom_rows)),
                header_stamp_range_s=[min(stamps), max(stamps)] if stamps else None,
                receive_epoch_range_s=[min(recv), max(recv)] if recv else None,
                header_minus_receive_median_s=(sorted(a - b for a, b in zip(stamps, recv))[len(stamps) // 2]
                                               if stamps and recv and len(stamps) == len(recv) else None),
                lio_csv=str(lio_csv_path),
                rtk_csv=str(job / 'rtk_trajectory.csv'),
                gnss_origin_info=origin_info,
                time_base_note=('Factory Mid-360 driver stamps PointCloud2 with RCL_STEADY_TIME; '
                                'Faster-LIO /Odometry header stamps are in the same steady/boot clock '
                                'domain (not Unix epoch). Local receive times are recorded separately.'),
            )
            result['checks']['recording'] = rec_checks
            # bag info
            bag_info = ''
            if bag_dir.is_dir():
                r = run_ros(['ros2', 'bag', 'info', str(bag_dir)], timeout=20, domain=0)
                bag_info = r.stdout
                (job / 'bag_info.txt').write_text(bag_info)
            result['checks']['bag'] = dict(exists=bag_dir.is_dir(), info=bag_info.strip()[:4000],
                                           absent_topics=absent_topics)
            # factory unchanged
            post_hashes = key_factory_hashes()
            result['checks']['factory_hashes_after'] = post_hashes
            changed = [k for k in pre_hashes if pre_hashes.get(k) != post_hashes.get(k)]
            result['checks']['factory_files_unchanged'] = dict(unchanged=(not changed), changed=changed)
            # leftover processes
            leftovers = []
            for name in ('lio', 'bridge', 'recorder', 'bag'):
                pass
            result['system_after'] = sys_snapshot()
            # success criteria
            ok = True
            reasons = []
            if not lio_checks['log_contains_c16']:
                ok = False; reasons.append('lio_config_c16_not_confirmed')
            if not (lio_checks['trajectory_exists'] or lio_checks['pcd_exists']):
                ok = False; reasons.append('lio_outputs_missing')
            if rec_checks['odometry_rows'] <= 0:
                ok = False; reasons.append('no_odometry_recorded')
            if not rec_checks['frame_ids'] or 'camera_init' not in rec_checks['frame_ids']:
                ok = False; reasons.append('odometry_frame_unexpected')
            if not result['checks']['factory_files_unchanged']['unchanged']:
                ok = False; reasons.append('factory_files_changed')
            if live_probe_counts_missing(result.get('live_probe_counts')):
                ok = False; reasons.append('live_probe_topics_missing')
            result['ok'] = ok
            result['reasons'] = reasons
            result['finished_utc'] = utc_now()
            write_json(job / 'indoor_check.json', result)
            write_json(job / 'metadata.json', dict(
                data_source='REAL_GNSS_DIAGNOSTIC_ONLY', mapping_session=None,
                georeference_eligible=False, outdoor_session=False, rtk_mapping_supported=False,
                run_id=job.name, note=result['note']))
            print(json.dumps(dict(
                ok=result['ok'], reasons=result['reasons'], job_dir=str(job),
                lio=lio_checks, recording=rec_checks, bag=result['checks']['bag'],
                factory_files_unchanged=result['checks']['factory_files_unchanged'],
                live_probe_counts=result.get('live_probe_counts'),
                system_before=result.get('system_before'), system_after=result.get('system_after'),
            ), indent=2, ensure_ascii=False))
            return 0 if result['ok'] else 1
        except Exception as exc:
            result['errors'].append(repr(exc))
            result['ok'] = False
            result['finished_utc'] = utc_now()
            write_json(job / 'indoor_check.json', result)
            print(json.dumps(dict(ok=False, error=str(exc), job_dir=str(job)), ensure_ascii=False))
            return 1
        finally:
            for entry in list(entries):
                try:
                    stop_bg(entry, timeout=8.0)
                except Exception:
                    pass
                entries.remove(entry)


def live_probe_counts_missing(counts):
    if not isinstance(counts, dict):
        return True
    return not all(counts.get(k, 0) > 0 for k in ('odometry', 'fix', 'heading', 'status', 'time_reference'))


def _mapping_state_path():
    return STATE_DIR / 'mapping_state.json'


def cmd_mapping_start(args):
    from rtk_stage1 import OUTDOOR_ONLY_RULE
    if not args.outdoor:
        print(json.dumps(dict(error='RTK_MAPPING_OUTDOOR_ONLY',
                              message='RTK 建图仅限室外使用，其他情况不支持。必须显式传入 --outdoor 确认室外建图。',
                              rule=OUTDOOR_ONLY_RULE), ensure_ascii=False, indent=2))
        return 2
    require_ros()
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,63}', args.map_id or ''):
        print('MAP_ID 只允许字母、数字、下划线和短横线，长度 1–64'); return 2
    map_id = args.map_id
    with ops_lock():
        state_path = _mapping_state_path()
        if state_path.is_file():
            try:
                prev = json.loads(state_path.read_text())
            except ValueError:
                prev = {}
            if prev.get('active') and any(pid_alive_marker(p['pid'], p.get('marker', ''))
                                          for p in prev.get('processes', [])):
                print(json.dumps(dict(error='MAPPING_ALREADY_RUNNING', state=prev), ensure_ascii=False, indent=2))
                return 2
        busy = busy_processes()
        if busy:
            print(json.dumps(dict(error='BUSY_PROCESSES', processes=busy[:5]), ensure_ascii=False, indent=2))
            return 2
        lidar_info = topic_info('/rslidar_points')
        imu_info = topic_info('/imu/data')
        if lidar_info.get('publishers') != 1 or imu_info.get('publishers') != 1:
            print(json.dumps(dict(error='SENSORS_NOT_READY', lidar=lidar_info, imu=imu_info), ensure_ascii=False, indent=2))
            return 2
        lio_bin = WS / 'install' / 'faster_lio' / 'lib' / 'faster_lio' / 'run_mapping_online'
        if not lio_bin.is_file():
            print('隔离 Faster-LIO 未编译，请先执行部署/编译'); return 2
        session = STAGE1 / 'maps' / map_id / ('session_' + utc_stamp())
        session.mkdir(parents=True, exist_ok=False)
        (session / 'Log').mkdir(exist_ok=True)
        (session / 'recorded').mkdir(exist_ok=True)
        metadata = dict(
            schema_version='rtk-stage1/session_metadata/1', map_id=map_id,
            map_version=session.name, data_source='REAL_MAPPING_SESSION',
            mapping_session=map_id, outdoor_session=True, outdoor_confirmed_by_operator=True,
            georeference_eligible=True, started_utc=utc_now(), job_dir=str(session),
            note='Outdoor RTK mapping session (RTK mapping supported outdoors only).')
        write_json(session / 'metadata.json', metadata)
        factory_cfg = CONFIG_DIR / 'factory_c16_reference.yaml'
        isolated_cfg = session / 'lio_config_c16_isolated.yaml'
        make_lio_isolated_config(factory_cfg.read_text(), session / 'lite3.pcd', isolated_cfg)
        entries = []
        try:
            lio = start_ros_bg('lio', ['ros2', 'launch', '--noninteractive', str(LAUNCH_FILE),
                                        'config_file:=' + str(isolated_cfg)],
                               session / 'lio.log', marker='lio_isolated.launch.py', domain=0, cwd=str(session))
            entries.append(lio)
            t0 = time.time()
            while time.time() - t0 < 35.0:
                if lio['proc'].poll() is not None:
                    raise RuntimeError('Faster-LIO 启动后立即退出，请查看 lio.log')
                if (topic_info('/Odometry', timeout=12).get('publishers') or 0) >= 1:
                    break
                time.sleep(2.0)
            else:
                raise RuntimeError('Faster-LIO 35 秒内未发布 /Odometry')
            bridge = start_ros_bg(
                'bridge', ['ros2', 'run', 'rtk_stage1', 'gnss_bridge', '--ros-args',
                           '-p', 'snapshot_path:=/run/lite3-rtk/latest.json',
                           '-p', 'data_source:=REAL_MAPPING_SESSION',
                           '-p', 'mapping_session:=' + map_id,
                           '-p', 'georeference_eligible:=true'],
                session / 'bridge.log', marker='gnss_bridge', domain=0)
            entries.append(bridge)
            recorder = start_ros_bg(
                'recorder', ['ros2', 'run', 'rtk_stage1', 'rtk_sync_recorder', '--ros-args',
                             '-p', 'output_dir:=' + str(session / 'recorded'),
                             '-p', 'data_source:=REAL_MAPPING_SESSION',
                             '-p', 'mapping_session:=' + map_id,
                             '-p', 'georeference_eligible:=true'],
                session / 'recorder.log', marker='rtk_sync_recorder', domain=0)
            entries.append(recorder)
            time.sleep(2.0)
            defaults = load_defaults()
            configured = (defaults.get('recording') or {}).get('topics') or []
            present = set(topic_list(domain=0))
            record_topics = [t for t in configured if t in present]
            bag = start_ros_bg(
                'bag', ['ros2', 'bag', 'record', '-o', str(session / 'bag'), '-s', 'sqlite3'] + record_topics,
                session / 'bag.log', marker='ros2 bag record', domain=0)
            entries.append(bag)
            state = dict(active=True, map_id=map_id, session_dir=str(session),
                         outdoor_session=True, outdoor_confirmed_by_operator=True,
                         data_source='REAL_MAPPING_SESSION', started_utc=utc_now(),
                         processes=[stop_entry_dict(e) for e in entries])
            write_json(_mapping_state_path(), state)
            result = dict(ok=True, state='running', map_id=map_id, session_dir=str(session),
                          outdoor_session=True, data_source='REAL_MAPPING_SESSION',
                          processes=state['processes'],
                          record_topics=record_topics,
                          note='Outdoor mapping session started. Use stop to finalize; RTK mapping is outdoor-only.')
            write_json(session / 'start_result.json', result)
            print(json.dumps(result, indent=2, ensure_ascii=False))
            return 0
        except Exception as exc:
            for e in entries:
                try:
                    stop_bg(e, timeout=6.0)
                except Exception:
                    pass
            metadata['ended_utc'] = utc_now(); metadata['failed'] = str(exc)
            write_json(session / 'metadata.json', metadata)
            print(json.dumps(dict(ok=False, error=str(exc), session_dir=str(session)), ensure_ascii=False, indent=2))
            return 1


def cmd_mapping_status(args):
    state_path = _mapping_state_path()
    if not state_path.is_file():
        print(json.dumps(dict(active=False, message='没有 RTK 建图会话记录'), ensure_ascii=False, indent=2)); return 0
    state = json.loads(state_path.read_text())
    alive = []
    for p in state.get('processes', []):
        alive.append(dict(name=p.get('name'), pid=p.get('pid'),
                          alive=pid_alive_marker(p['pid'], p.get('marker', ''))))
    out = dict(state, processes_alive=alive)
    snap_path = Path('/run/lite3-rtk/latest.json')
    if snap_path.is_file():
        try:
            snap = json.loads(snap_path.read_text())
            out['rtk_summary'] = {k: snap.get(k) for k in (
                'timestamp', 'fix_type', 'gga_quality', 'position_valid', 'satellites_used',
                'hdop', 'diff_age_s', 'heading_valid', 'heading_std_deg', 'baseline_length_m')}
        except Exception:
            pass
    print(json.dumps(out, indent=2, ensure_ascii=False))
    return 0


def cmd_mapping_stop(args):
    require_ros()
    from rtk_stage1 import OUTDOOR_ONLY_RULE  # noqa
    state_path = _mapping_state_path()
    if not state_path.is_file():
        print(json.dumps(dict(ok=False, error='NO_ACTIVE_MAPPING_SESSION'), ensure_ascii=False)); return 1
    with ops_lock():
        state = json.loads(state_path.read_text())
        session = Path(state.get('session_dir', ''))
        stop_results = []
        # stop order: bag, recorder, bridge, lio
        order = {'bag': 0, 'recorder': 1, 'bridge': 2, 'lio': 3}
        procs = sorted(state.get('processes', []), key=lambda p: order.get(p.get('name'), 9))
        for p in procs:
            entry = dict(p, proc=None, log_handle=None)
            sig_timeout = 60.0 if p.get('name') == 'lio' else (15.0 if p.get('name') == 'bag' else 10.0)
            stop_results.append(stop_bg(entry, sig=signal.SIGINT, timeout=sig_timeout))
        state['active'] = False
        state['stopped_utc'] = utc_now()
        state['stop_results'] = stop_results
        write_json(state_path, state)
        georef_summary = None
        if session.is_dir():
            meta_path = session / 'metadata.json'
            meta = json.loads(meta_path.read_text()) if meta_path.is_file() else {}
            meta['ended_utc'] = utc_now()
            meta['stop_results'] = stop_results
            write_json(meta_path, meta)
            try:
                sys.path.insert(0, str(SCRIPT_DIR))
                import build_georeference as bgeo
                extrinsics = args.extrinsics or str(CONFIG_DIR / 'gnss_extrinsics.yaml')
                doc, report = bgeo.build_from_session(
                    session, extrinsics_path=extrinsics, out_dir=session)
                georef_summary = dict(status=doc['status'], valid=doc.get('valid'),
                                      rejection_reasons=doc.get('rejection_reasons', []),
                                      out_dir=str(session))
                if doc['status'] == 'VALID':
                    # promote verified map package to maps/<MAP_ID>/
                    map_dir = STAGE1 / 'maps' / state['map_id']
                    map_dir.mkdir(parents=True, exist_ok=True)
                    for name in ('map_georeference.yaml', 'gnss_extrinsics.yaml', 'lio_trajectory.csv',
                                 'rtk_trajectory.csv', 'matched_trajectory.csv', 'alignment_report.json',
                                 'alignment_preview.png', 'lite3.pcd'):
                        src = session / name
                        if src.is_file():
                            shutil.copyfile(src, map_dir / name)
                    georef_summary['promoted_dir'] = str(map_dir)
            except SystemExit as exc:
                georef_summary = dict(status='ERROR', error=str(exc))
            except Exception as exc:
                georef_summary = dict(status='ERROR', error=repr(exc))
        result = dict(ok=True, stopped=True, map_id=state.get('map_id'), session_dir=str(session),
                      stop_results=stop_results, georeference=georef_summary)
        write_json(session / 'stop_result.json', result) if session.is_dir() else None
        print(json.dumps(result, indent=2, ensure_ascii=False))
        return 0


def cmd_navigation_start(args):
    from rtk_stage1 import extrinsics as ext_mod, georeference as geo_mod
    require_ros()
    map_dir = STAGE1 / 'maps' / args.map_id
    georef_file = Path(args.georeference) if args.georeference else map_dir / 'map_georeference.yaml'
    if not georef_file.is_file():
        print(json.dumps(dict(ok=False, error='GEOREFERENCE_NOT_FOUND', path=str(georef_file),
                              message='正式地图没有 map_georeference.yaml，拒绝自动初始化'), ensure_ascii=False, indent=2))
        return 2
    doc = geo_mod.load_georeference(georef_file)
    extr_file = Path(args.extrinsics) if args.extrinsics else map_dir / 'gnss_extrinsics.yaml'
    ext_doc = None
    if extr_file.is_file():
        try:
            ext_doc = ext_mod.load_extrinsics(extr_file)
        except Exception:
            ext_doc = None
    if args.pcd:
        pcd_path = args.pcd
    elif (map_dir / 'lite3.pcd').is_file():
        pcd_path = str(map_dir / 'lite3.pcd')
    else:
        pcd_path = (doc.get('pcd') or {}).get('path') or str(map_dir / 'lite3.pcd')
    extra_reasons = []
    if not Path(pcd_path).is_file():
        extra_reasons.append('pcd_file_missing')
    ok, reasons = geo_mod.validate_georeference(doc, pcd_path=pcd_path if Path(pcd_path).is_file() else None,
                                                extrinsics_doc=ext_doc, require_real=True)
    reasons = sorted(set(list(reasons) + extra_reasons))
    if extra_reasons:
        ok = False
    if doc.get('map_id') and doc.get('map_id') != args.map_id:
        ok = False; reasons = sorted(set(reasons + ['map_id_mismatch']))
    if not ok:
        print(json.dumps(dict(ok=False, error='GEOREFERENCE_NOT_VALID', map_id=args.map_id,
                              reasons=reasons, message='正式地图地理参考不是 VALID，拒绝自动初始化'),
                         ensure_ascii=False, indent=2))
        return 2
    plan = dict(map_id=args.map_id, georef_file=str(georef_file), extrinsics_file=str(extr_file),
                pcd_file=str(pcd_path), initialpose_topic='/initialpose',
                initializer_cmd=['ros2', 'run', 'rtk_stage1', 'rtk_pose_initializer', '--ros-args',
                                 '-p', 'map_id:=' + args.map_id,
                                 '-p', 'georeference_file:=' + str(georef_file),
                                 '-p', 'extrinsics_file:=' + str(extr_file),
                                 '-p', 'pcd_file:=' + str(pcd_path),
                                 '-p', 'initialpose_topic:=/initialpose',
                                 '-p', 'test_mode:=false', '-p', 'allow_simulation_test:=false'],
                factory_nav_command='bash %s/navigation/start_factory_nav_headless.sh %s' % (ROOT, args.map_id))
    if not args.execute:
        result = dict(ok=True, dry_run=True, status='VALID_GEOREFERENCE_READY',
                      note='Stage-1 does not execute outdoor formal navigation; pass --execute to run.',
                      plan=plan)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0
    if not Path(ROOT / 'navigation' / 'start_factory_nav_headless.sh').is_file():
        print(json.dumps(dict(ok=False, error='FACTORY_NAV_ENTRY_MISSING'), ensure_ascii=False)); return 2
    entry = start_ros_bg('initializer', plan['initializer_cmd'],
                         STAGE1 / 'results' / ('navigation_initializer_' + utc_stamp() + '.log'),
                         marker='rtk_pose_initializer', domain=0,
                         extra_sources=['/home/ysc/lite_cog_ros2/nav/install/setup.bash',
                                        '/home/ysc/lite_cog_ros2/slam/install/setup.bash'])
    state = dict(active=True, map_id=args.map_id, started_utc=utc_now(), plan=plan,
                 processes=[stop_entry_dict(entry)])
    write_json(STATE_DIR / 'navigation_state.json', state)
    print(json.dumps(dict(ok=True, dry_run=False, state=state), ensure_ascii=False, indent=2))
    return 0


def cmd_navigation_stop(args):
    state_path = STATE_DIR / 'navigation_state.json'
    if not state_path.is_file():
        print(json.dumps(dict(ok=False, error='NO_NAVIGATION_STATE'), ensure_ascii=False, indent=2))
        return 1
    state = json.loads(state_path.read_text())
    results = []
    for p in state.get('processes', []):
        entry = dict(p, proc=None, log_handle=None)
        results.append(stop_bg(entry, sig=signal.SIGINT, timeout=10.0))
    state['active'] = False
    state['stopped_utc'] = utc_now()
    state['stop_results'] = results
    write_json(state_path, state)
    print(json.dumps(dict(ok=True, stopped=True, results=results), ensure_ascii=False, indent=2))
    return 0


def cmd_navigation_relocalize(args):
    require_ros()
    outdir = (Path(args.output_dir) if args.output_dir else (
        STAGE1 / 'results' / ('relocalize_%s_%s' % (args.map_id, utc_stamp())))).resolve()
    outdir.mkdir(parents=True, exist_ok=True)
    shell = ros_shell(
        [sys.executable, str(SCRIPT_DIR / 'isolated_initializer_test.py'),
         '--out-dir', str(outdir), '--map-id', args.map_id],
        domain=97, localhost_only=True, ws=True)
    r = subprocess.run(['bash', '--noprofile', '--norc', '-c', shell],
                       capture_output=True, text=True, timeout=180)
    summary_path = outdir / 'result.json'
    ok = r.returncode == 0 and summary_path.is_file()
    print(r.stdout[-8000:])
    if r.stderr.strip():
        print(r.stderr[-2000:], file=sys.stderr)
    if not summary_path.is_file():
        write_json(outdir / 'result.json', dict(ok=False, returncode=r.returncode,
                                                error='isolated test did not produce result.json'))
    print('\nRESULT_DIR ' + str(outdir))
    return 0 if ok else 1


def cmd_build_georeference(args):
    sys.path.insert(0, str(SCRIPT_DIR))
    import build_georeference as bgeo
    extra = []
    if args.origin_geodetic:
        extra += ['--origin-geodetic', args.origin_geodetic]
    if args.outdoor:
        extra += ['--outdoor']
    if args.data_source:
        extra += ['--data-source', args.data_source]
    if args.extrinsics:
        extra += ['--extrinsics', args.extrinsics]
    if args.pcd:
        extra += ['--pcd', args.pcd]
    if args.out_dir:
        extra += ['--out-dir', args.out_dir]
    if args.map_id:
        extra += ['--map-id', args.map_id]
    return bgeo.main(['--session-dir', args.session_dir] + extra)


def cmd_verify_factory(args):
    """Verify factory files against the deployed SHA256 baseline."""
    baseline_path = Path(args.baseline) if args.baseline else (CONFIG_DIR / 'factory_baseline_sha256.json')
    if not baseline_path.is_file():
        print(json.dumps(dict(ok=False, error='BASELINE_MISSING', path=str(baseline_path)), ensure_ascii=False))
        return 2
    baseline = json.loads(baseline_path.read_text())
    files = baseline.get('files') or {}
    mismatches, missing, checked = [], [], 0
    for path, info in sorted(files.items()):
        p = Path(path)
        if info.get('missing'):
            if p.exists():
                mismatches.append(dict(path=path, reason='expected_missing_but_present'))
            continue
        if 'symlink' in info:
            if not p.is_symlink() or os.readlink(p) != info['symlink']:
                mismatches.append(dict(path=path, reason='symlink_changed'))
            else:
                checked += 1
            continue
        if not p.is_file():
            missing.append(path); continue
        checked += 1
        if sha256_file(p) != info['sha256']:
            mismatches.append(dict(path=path, expected=info['sha256'], actual=sha256_file(p)))
    result = dict(schema_version='rtk-stage1/factory_verify/1', generated_at_utc=utc_now(),
                  baseline=str(baseline_path), baseline_timestamp_utc=baseline.get('timestamp_utc'),
                  checked=checked, missing=missing, mismatches=mismatches,
                  ok=(not missing and not mismatches))
    outdir = STAGE1 / 'results' / ('factory_verify_' + utc_stamp())
    outdir.mkdir(parents=True, exist_ok=True)
    write_json(outdir / 'factory_verify.json', result)
    print(json.dumps(dict(ok=result['ok'], checked=checked, missing=len(missing),
                          mismatches=len(mismatches), result=str(outdir / 'factory_verify.json')),
                     ensure_ascii=False, indent=2))
    if mismatches:
        print(json.dumps(mismatches[:20], ensure_ascii=False, indent=2))
    return 0 if result['ok'] else 1


def _sidecar_token_ok(token):
    return bool(re.fullmatch(r'[A-Za-z0-9_-]{8,64}', str(token or '')))


def _sidecar_dir(token, name):
    return (STAGE1 / 'results' / 'ui_mapping_rtk' / (str(name) + '_' + str(token))).resolve()


def _sidecar_state_path(token):
    STATE_DIR.mkdir(parents=True, exist_ok=True)
    return STATE_DIR / ('ui_sidecar_' + str(token) + '.json')


def _json_print(obj):
    print(json.dumps(obj, ensure_ascii=False, indent=2))


def _snapshot_summary_for_sidecar():
    from rtk_stage1 import bridge_core
    snap_path = Path('/run/lite3-rtk/latest.json')
    try:
        snap = json.loads(snap_path.read_text())
    except Exception as exc:
        return dict(readable=False, error=str(exc))
    st = bridge_core.evaluate_snapshot(
        snap, get_boot_id(), time.monotonic(), time.time(),
        data_source='REAL_MAPPING_SESSION', mapping_session=None,
        georeference_eligible=True)
    return dict(
        readable=True, timestamp=snap.get('timestamp'),
        snapshot_fresh=st.get('snapshot_fresh'),
        position_valid=st.get('position_valid'),
        fix_type=st.get('fix_type'), gga_quality=st.get('gga_quality'),
        satellites_used=st.get('satellites_used'),
        satellites_tracked=st.get('satellites_tracked'),
        hdop=st.get('hdop'), diff_age_s=st.get('diff_age_s'),
        position_age_s=st.get('position_age_s'),
        serial_connected=st.get('serial_connected'),
        caster_connected=st.get('caster_connected'),
        ntrip_state=st.get('ntrip_state'),
        heading_valid=st.get('heading_valid'),
        heading_std_deg=st.get('heading_std_deg'),
        baseline_length_m=st.get('baseline_length_m'),
        gnss_time=st.get('gnss_time'),
        reasons=st.get('reasons', []),
    )


def _line_count(path):
    try:
        with open(path, 'r') as stream:
            return sum(1 for line in stream if line.strip())
    except OSError:
        return 0


def _dir_size(path):
    total = 0
    try:
        for root, dirs, files in os.walk(path):
            for name in files:
                try:
                    total += os.path.getsize(os.path.join(root, name))
                except OSError:
                    pass
    except OSError:
        pass
    return total


def cmd_ui_sidecar_start(args):
    from rtk_stage1 import OUTDOOR_ONLY_RULE
    name, token = str(args.name), str(args.token)
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,63}', name) or not _sidecar_token_ok(token):
        _json_print(dict(ok=False, error='INVALID_ARGUMENT', message='地图名或批次令牌非法'))
        return 2
    if not args.outdoor:
        _json_print(dict(ok=False, error='RTK_MAPPING_OUTDOOR_ONLY',
                         message='RTK 建图仅限室外使用，其他情况不支持。需显式确认室外模式。',
                         rule=OUTDOOR_ONLY_RULE))
        return 2
    try:
        require_ros()
    except SystemExit as exc:
        _json_print(dict(ok=False, error='ROS_ENVIRONMENT_UNAVAILABLE', message=str(exc)))
        return 1
    bridge_bin = WS / 'install' / 'rtk_stage1' / 'lib' / 'rtk_stage1' / 'gnss_bridge'
    recorder_bin = WS / 'install' / 'rtk_stage1' / 'lib' / 'rtk_stage1' / 'rtk_sync_recorder'
    if not bridge_bin.is_file() or not recorder_bin.is_file():
        _json_print(dict(ok=False, error='RTK_UI_COMPONENT_MISSING',
                         message='Jetson 缺少 rtk_stage1 ROS 组件，请先部署编译 rtk_stage1_ws'))
        return 1
    services = {n: systemctl_active(n) for n in ('lite3-rtk-client.service', 'lite3-rtk-tunnel.service')}
    if not all(v == 'active' for v in services.values()):
        _json_print(dict(ok=False, error='RTK_SERVICE_INACTIVE',
                         message='RTK 服务未运行：%s' % services, services=services))
        return 1
    snap = _snapshot_summary_for_sidecar()
    if not snap.get('readable') or not snap.get('snapshot_fresh') or not snap.get('position_valid') \
            or snap.get('fix_type') != 'RTK_FIXED':
        _json_print(dict(ok=False, error='RTK_NOT_FIXED',
                         message='室外 RTK 辅助建图需要有效的 RTK Fixed 固定解（当前 %s / valid=%s）' % (
                             snap.get('fix_type'), snap.get('position_valid')),
                         snapshot=snap))
        return 1
    directory = _sidecar_dir(token, name)
    state_path = _sidecar_state_path(token)
    if directory.exists() or state_path.exists():
        _json_print(dict(ok=False, error='SIDECAR_EXISTS',
                         message='该 RTK 记录批次已存在：' + str(directory)))
        return 1
    try:
        free = shutil.disk_usage(STAGE1).free
    except OSError:
        free = None
    if free is not None and free < 1500 * 1024 * 1024:
        _json_print(dict(ok=False, error='INSUFFICIENT_DISK_SPACE',
                         message='Jetson 磁盘剩余空间不足 1.5 GiB，无法记录 RTK 建图数据'))
        return 1
    directory.mkdir(parents=True)
    (directory / 'recorded').mkdir()
    started = utc_now()
    metadata = dict(
        schema_version='rtk-stage1/ui_mapping_rtk/1', map_id=name, mapping_session=name,
        token=token, data_source='REAL_MAPPING_SESSION', outdoor_session=True,
        outdoor_confirmed_by_operator=True, georeference_eligible=True,
        started_utc=started, host=os.uname().nodename,
        rtk_snapshot_at_start=snap,
        note='UI factory mapping with outdoor RTK-assisted recording (RTK mapping outdoors only).')
    write_json(directory / 'metadata.json', metadata)
    entries = []
    try:
        bridge_entry = start_ros_bg(
            'bridge',
            ['ros2', 'run', 'rtk_stage1', 'gnss_bridge', '--ros-args',
             '-p', 'snapshot_path:=/run/lite3-rtk/latest.json',
             '-p', 'data_source:=REAL_MAPPING_SESSION',
             '-p', 'mapping_session:=' + name,
             '-p', 'georeference_eligible:=true',
             '-p', 'publish_rate_hz:=1.0'],
            directory / 'bridge.log', marker='gnss_bridge', domain=0)
        entries.append(bridge_entry)
        recorder_entry = start_ros_bg(
            'recorder',
            ['ros2', 'run', 'rtk_stage1', 'rtk_sync_recorder', '--ros-args',
             '-p', 'output_dir:=' + str(directory / 'recorded'),
             '-p', 'data_source:=REAL_MAPPING_SESSION',
             '-p', 'mapping_session:=' + name,
             '-p', 'georeference_eligible:=true'],
            directory / 'recorder.log', marker='rtk_sync_recorder', domain=0)
        entries.append(recorder_entry)
        bag_entry = start_ros_bg(
            'bag_watch',
            [sys.executable, str(Path(__file__).resolve()), 'ui-sidecar', 'bag-watch',
             '--out-dir', str(directory), '--name', name, '--token', token],
            directory / 'bag.log', marker='ui-sidecar bag-watch', domain=0)
        entries.append(bag_entry)
        time.sleep(1.2)
        dead = [e['name'] for e in entries if e['proc'].poll() is not None]
        if dead:
            raise RuntimeError('RTK 记录进程启动即退出：%s（请查看 %s）' % (
                ','.join(dead), directory))
    except Exception as exc:
        for e in entries:
            try:
                stop_bg(e, timeout=5.0)
            except Exception:
                pass
        write_json(directory / 'failed.json', dict(ok=False, error=repr(exc), started_utc=started))
        _json_print(dict(ok=False, error='SIDECAR_START_FAILED', message=str(exc)))
        return 1
    state = dict(active=True, name=name, token=token, out_dir=str(directory),
                 started_utc=started, data_source='REAL_MAPPING_SESSION',
                 mapping_session=name, outdoor_session=True,
                 processes=[stop_entry_dict(e) for e in entries])
    write_json(directory / 'state.json', state)
    write_json(state_path, state)
    result = dict(ok=True, state='recording', name=name, token=token,
                  out_dir=str(directory), started_utc=started,
                  data_source='REAL_MAPPING_SESSION', outdoor_session=True,
                  snapshot=snap, processes=state['processes'])
    _json_print(result)
    return 0


def cmd_ui_sidecar_stop(args):
    token = str(args.token)
    state_path = _sidecar_state_path(token)
    if not _sidecar_token_ok(token) or not state_path.is_file():
        _json_print(dict(ok=False, error='NO_SIDECAR_SESSION', message='找不到该 RTK 记录批次'))
        return 1
    try:
        state = json.loads(state_path.read_text())
    except ValueError as exc:
        _json_print(dict(ok=False, error='STATE_CORRUPT', message=str(exc)))
        return 1
    directory = Path(state.get('out_dir', ''))
    stop_file = directory / 'stop_result.json'
    if state.get('active') is False and stop_file.is_file():
        try:
            cached = json.loads(stop_file.read_text())
            cached['already_stopped'] = True
            cached['ok'] = True
            _json_print(cached)
            return 0
        except ValueError:
            pass
    order = {'bag_watch': 0, 'recorder': 1, 'bridge': 2}
    stop_results = []
    for p in sorted(state.get('processes', []), key=lambda x: order.get(x.get('name'), 9)):
        entry = dict(p, proc=None, log_handle=None)
        timeout = 25.0 if p.get('name') == 'bag_watch' else 10.0
        try:
            stop_results.append(stop_bg(entry, sig=signal.SIGINT, timeout=timeout))
        except Exception as exc:
            stop_results.append(dict(pid=p.get('pid'), name=p.get('name'), status='error:' + str(exc)))
    rec_summary_path = directory / 'recorded' / 'recorder_summary.json'
    try:
        recorder_summary = json.loads(rec_summary_path.read_text())
    except (OSError, ValueError):
        recorder_summary = {}
    counts = {}
    for fname in ('odometry', 'path', 'fix', 'heading', 'status', 'time_reference'):
        fpath = directory / 'recorded' / (fname + '.jsonl')
        counts[fname] = _line_count(fpath)
        if fpath.is_file():
            counts[fname + '_bytes'] = fpath.stat().st_size
    bag_status = {}
    try:
        bag_status = json.loads((directory / 'bag_watch.json').read_text())
    except (OSError, ValueError):
        pass
    bag_dir = directory / 'bag'
    bag_info = ''
    if bag_dir.is_dir() and (bag_dir / 'metadata.yaml').is_file():
        try:
            r = run_ros(['ros2', 'bag', 'info', str(bag_dir)], timeout=20, domain=0)
            bag_info = r.stdout.strip()[:4000]
        except subprocess.TimeoutExpired:
            bag_info = 'ros2 bag info timeout'
    result = dict(
        ok=True, state='stopped', name=state.get('name'), token=token,
        out_dir=str(directory), data_source='REAL_MAPPING_SESSION', outdoor_session=True,
        stopped_utc=utc_now(), stop_results=stop_results, counts=counts,
        recorder_summary=recorder_summary,
        bag=dict(dir=str(bag_dir), bytes=_dir_size(bag_dir),
                 topics=bag_status.get('topics'), status=bag_status, info=bag_info),
        snapshot_at_stop=_snapshot_summary_for_sidecar())
    if directory.is_dir():
        write_json(stop_file, result)
    state.update(active=False, stopped_utc=result['stopped_utc'], stop_results=stop_results)
    write_json(state_path, state)
    if directory.is_dir():
        write_json(directory / 'state.json', state)
    _json_print(result)
    return 0


def cmd_ui_sidecar_status(args):
    token = str(args.token)
    state_path = _sidecar_state_path(token)
    if not _sidecar_token_ok(token) or not state_path.is_file():
        _json_print(dict(ok=False, error='NO_SIDECAR_SESSION'))
        return 1
    try:
        state = json.loads(state_path.read_text())
    except ValueError as exc:
        _json_print(dict(ok=False, error='STATE_CORRUPT', message=str(exc)))
        return 1
    directory = Path(state.get('out_dir', ''))
    alive = []
    for p in state.get('processes', []):
        alive.append(dict(name=p.get('name'), pid=p.get('pid'),
                          alive=pid_alive_marker(p['pid'], p.get('marker', ''))))
    counts = {}
    for fname in ('odometry', 'path', 'fix', 'heading', 'status', 'time_reference'):
        fpath = directory / 'recorded' / (fname + '.jsonl')
        counts[fname] = _line_count(fpath)
    bag_status = {}
    try:
        bag_status = json.loads((directory / 'bag_watch.json').read_text())
    except (OSError, ValueError):
        pass
    result = dict(ok=True, active=bool(state.get('active')), name=state.get('name'),
                  token=token, out_dir=str(directory), started_utc=state.get('started_utc'),
                  processes_alive=alive, counts=counts,
                  bag_started=bool(bag_status.get('started')),
                  bag_topics=bag_status.get('topics'),
                  bag_bytes=_dir_size(directory / 'bag'),
                  snapshot=_snapshot_summary_for_sidecar())
    _json_print(result)
    return 0


def cmd_ui_sidecar_bag_watch(args):
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    status_path = out / 'bag_watch.json'
    defaults = load_defaults()
    configured = (defaults.get('recording') or {}).get('topics') or [
        '/rslidar_points', '/imu/data', '/Odometry', '/path', '/gnss/fix', '/gnss/heading',
        '/gnss/status', '/gnss/time_reference', '/tf', '/tf_static']
    stop_flag = {'stop': False}

    def _handler(signum, frame):
        stop_flag['stop'] = True
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        try:
            signal.signal(sig, _handler)
        except Exception:
            pass
    topics = []
    ready = False
    try:
        import rclpy
        rclpy.init()
        node = rclpy.create_node('rtk_stage1_ui_bag_watch')
        deadline = time.time() + 180.0
        while not stop_flag['stop'] and time.time() < deadline:
            try:
                if len(node.get_publishers_info_by_topic('/Odometry')) > 0:
                    ready = True
                    break
            except Exception:
                pass
            time.sleep(0.5)
        if ready and not stop_flag['stop']:
            try:
                present = [name for name, types in node.get_topic_names_and_types()]
            except Exception:
                present = []
            if not present:
                present = ['/rslidar_points', '/imu/data', '/Odometry', '/path', '/gnss/fix',
                           '/gnss/heading', '/gnss/status', '/gnss/time_reference', '/tf', '/tf_static']
            topics = [t for t in configured if t in set(present)]
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
    except Exception as exc:
        write_json(status_path, dict(started=False, reason='rclpy_error:' + str(exc),
                                     created_utc=utc_now()))
        return 1
    if not ready or stop_flag['stop']:
        write_json(status_path, dict(started=False, reason=('stopped_before_odometry' if stop_flag['stop'] else 'timeout_waiting_odometry'),
                                     created_utc=utc_now()))
        return 0
    bag_dir = out / 'bag'
    write_json(status_path, dict(started=True, topics=topics, bag_dir=str(bag_dir),
                                 created_utc=utc_now()))
    log_path = out / 'bag.log'
    log = log_path.open('a')
    proc = subprocess.Popen(['ros2', 'bag', 'record', '-o', str(bag_dir), '-s', 'sqlite3'] + topics,
                            stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
    stop_sent = False
    while proc.poll() is None:
        if stop_flag['stop'] and not stop_sent:
            stop_sent = True
            try:
                proc.send_signal(signal.SIGINT)
            except OSError:
                pass
        time.sleep(0.2)
    log.close()
    write_json(status_path, dict(started=True, topics=topics, bag_dir=str(bag_dir),
                                 returncode=proc.returncode, ended_utc=utc_now(),
                                 created_utc=json.loads(status_path.read_text()).get('created_utc')
                                 if status_path.is_file() else None))
    return 0


def cmd_ui_sidecar(args):
    sub = getattr(args, 'sidecar_command', None)
    if sub == 'start':
        return cmd_ui_sidecar_start(args)
    if sub == 'stop':
        return cmd_ui_sidecar_stop(args)
    if sub == 'status':
        return cmd_ui_sidecar_status(args)
    if sub == 'bag-watch':
        return cmd_ui_sidecar_bag_watch(args)
    _json_print(dict(ok=False, error='UNKNOWN_SIDECAR_COMMAND'))
    return 2


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest='command', required=True)

    p = sub.add_parser('self-test')
    p.add_argument('--output-dir', default='')
    p.set_defaults(func=cmd_self_test)

    p = sub.add_parser('gnss-check')
    p.add_argument('--duration', type=float, default=5.0)
    p.add_argument('--output-dir', default='')
    p.set_defaults(func=cmd_gnss_check)

    p = sub.add_parser('indoor-check')
    p.add_argument('--duration', type=float, default=30.0)
    p.add_argument('--output-dir', default='')
    p.set_defaults(func=cmd_indoor_check)

    p = sub.add_parser('mapping')
    msub = p.add_subparsers(dest='mapping_command', required=True)
    ms = msub.add_parser('start')
    ms.add_argument('map_id')
    ms.add_argument('--outdoor', action='store_true',
                    help='Explicit outdoor confirmation (required: RTK mapping is outdoor-only)')
    ms.set_defaults(func=cmd_mapping_start)
    mst = msub.add_parser('status')
    mst.set_defaults(func=cmd_mapping_status)
    mstop = msub.add_parser('stop')
    mstop.add_argument('--extrinsics', default='')
    mstop.set_defaults(func=cmd_mapping_stop)

    p = sub.add_parser('navigation')
    nsub = p.add_subparsers(dest='navigation_command', required=True)
    ns = nsub.add_parser('start')
    ns.add_argument('map_id')
    ns.add_argument('--georeference', default='')
    ns.add_argument('--extrinsics', default='')
    ns.add_argument('--pcd', default='')
    ns.add_argument('--execute', action='store_true')
    ns.set_defaults(func=cmd_navigation_start)
    nr = nsub.add_parser('relocalize')
    nr.add_argument('map_id')
    nr.add_argument('--output-dir', default='')
    nr.set_defaults(func=cmd_navigation_relocalize)
    nstop = nsub.add_parser('stop')
    nstop.set_defaults(func=cmd_navigation_stop)

    p = sub.add_parser('build-georeference')
    p.add_argument('--session-dir', required=True)
    p.add_argument('--extrinsics', default='')
    p.add_argument('--pcd', default='')
    p.add_argument('--out-dir', default='')
    p.add_argument('--map-id', default='')
    p.add_argument('--origin-geodetic', default='')
    p.add_argument('--outdoor', action='store_true')
    p.add_argument('--data-source', default='')
    p.set_defaults(func=cmd_build_georeference)

    p = sub.add_parser('verify-factory')
    p.add_argument('--baseline', default='')
    p.set_defaults(func=cmd_verify_factory)

    p = sub.add_parser('ui-sidecar')
    ssub = p.add_subparsers(dest='sidecar_command', required=True)
    ss = ssub.add_parser('start')
    ss.add_argument('--name', required=True)
    ss.add_argument('--token', required=True)
    ss.add_argument('--outdoor', action='store_true')
    ss.set_defaults(func=cmd_ui_sidecar)
    sst = ssub.add_parser('stop')
    sst.add_argument('--token', required=True)
    sst.set_defaults(func=cmd_ui_sidecar)
    sss = ssub.add_parser('status')
    sss.add_argument('--token', required=True)
    sss.set_defaults(func=cmd_ui_sidecar)
    sbw = ssub.add_parser('bag-watch')
    sbw.add_argument('--out-dir', required=True)
    sbw.add_argument('--name', required=True)
    sbw.add_argument('--token', required=True)
    sbw.set_defaults(func=cmd_ui_sidecar)
    return ap


def main(argv=None):
    ap = build_parser()
    args = ap.parse_args(argv)
    return args.func(args)


if __name__ == '__main__':
    raise SystemExit(main())
