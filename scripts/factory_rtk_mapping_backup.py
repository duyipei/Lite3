#!/usr/bin/env python3
"""独立于界面的室外 RTK 原厂建图备份脚本（在虚拟机运行）。

用途：
  start   独立启动一次融合 RTK 的原厂建图；按回车/Ctrl+C 请求原厂正常保存，
          随后自动下载、原始数据备份、转换、回读校验、同步并生成 RTK 地理参考。
  save    界面扫图过程中失败/卡死时，请求原厂建图正常保存并自动走完后续流程。
  resume  扫图已保存但界面在转换/同步/地理参考阶段失败时，继续完成整个批次。
  status  查看本机批次状态、备份目录和（可选）机载建图/RTK 状态。
  backup  把本地批次的原始 PCD、RTK 记录和最终地图/地理参考复制到独立备份目录。
  recover 本机批次目录丢失或不可用时，从 Jetson 已完成任务恢复原始数据并继续完成批次。

约束：
  * RTK 建图仅限室外；start 必须显式传入 --outdoor。
  * 复用 scripts/factory_mapping.py 的原厂建图、隔离、转换、回读、同步与
    build_georeference.py 地理参考流程，不修改原厂文件。
  * 本脚本不发送任何机器狗运动指令。
"""
import argparse
from contextlib import suppress
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts import factory_mapping as fm
from ui import map_workflow as flow
from ui.backend.factory_console_model import validate_name, validate_robot

STORE = flow.STORE
BACKUP_ROOT = STORE / '.raw_backups'
REMOTE_META_FILES = ('metadata.json', 'stop_result.json', 'bag_watch.json', 'state.json')
FINAL_RTK_FILES = (
    'map_georeference.yaml', 'gnss_extrinsics.yaml', 'alignment_report.json',
    'alignment_preview.png', 'matched_trajectory.csv', 'lio_trajectory.csv',
    'rtk_trajectory.csv', 'result.json', 'rtk_sync_result.json',
)


CAPTURE_PHASE = fm.FIND_CAPTURE + r'''
print(json.dumps(dict(name=name, batch=job.name, phase=record.get('phase'),
                      returncode=record.get('returncode'),
                      operator_stopped=record.get('operator_stopped'),
                      originals_unchanged=record.get('originals_unchanged'),
                      error=record.get('error')), ensure_ascii=False))
'''


REMOTE_RECOVER_INFO = r'''
import hashlib, json, re, sys
from pathlib import Path

project, name, batch_arg = sys.argv[1:]
results = Path(project) / 'results'
state_dir = Path(project) / 'rtk_stage1' / 'results' / 'state'
rtk_root = Path(project) / 'rtk_stage1' / 'results' / 'ui_mapping_rtk'


def sha256(path):
    value = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            value.update(block)
    return value.hexdigest()


pattern = re.compile(r'factory_named_mapping_' + re.escape(name) + r'_\d{8}_\d{6}_\d+')
jobs = []
for job in sorted(results.glob('factory_named_mapping_' + name + '_*'),
                  key=lambda p: p.stat().st_mtime, reverse=True):
    if job.is_symlink() or not job.is_dir() or not pattern.fullmatch(job.name):
        continue
    if batch_arg and job.name != batch_arg:
        continue
    manifest = job / 'manifest.json'
    if not manifest.is_file() or manifest.is_symlink():
        continue
    try:
        record = json.loads(manifest.read_text())
    except (OSError, ValueError):
        continue
    if record.get('name') != name or record.get('operation') != 'mapping':
        continue
    pcd = job / (name + '.pcd')
    info = dict(batch=job.name, phase=record.get('phase'),
                returncode=record.get('returncode'),
                operator_stopped=record.get('operator_stopped'),
                originals_unchanged=record.get('originals_unchanged'),
                pcd_output=record.get('pcd_output'),
                record_sha256=record.get('pcd_sha256'),
                points=record.get('points'), error=record.get('error'),
                manifest=str(manifest))
    if (record.get('phase') == 'complete'
            and record.get('originals_unchanged') is True
            and record.get('operator_stopped') is True
            and record.get('pcd_output') == str(pcd)
            and pcd.is_file() and not pcd.is_symlink()
            and pcd.stat().st_size > 0):
        digest = sha256(pcd)
        if digest == record.get('pcd_sha256'):
            info.update(path=str(pcd), sha256=digest, bytes=pcd.stat().st_size)
    jobs.append(info)


def recorded_sizes(directory):
    files = {}
    recorded = directory / 'recorded'
    if recorded.is_dir() and not recorded.is_symlink():
        for item in recorded.iterdir():
            if item.is_file() and not item.is_symlink():
                files[item.name] = item.stat().st_size
    return files


def metadata_outdoor_eligible(directory):
    meta_path = directory / 'metadata.json'
    if not meta_path.is_file() or meta_path.is_symlink():
        return False
    try:
        meta = json.loads(meta_path.read_text())
    except (OSError, ValueError):
        return False
    return (meta.get('outdoor_session') is True
            and meta.get('data_source') == 'REAL_MAPPING_SESSION'
            and (meta.get('map_id') == name or meta.get('mapping_session') == name)
            and meta.get('georeference_eligible') is True)


sessions = []
seen = set()
if state_dir.is_dir():
    for state_file in sorted(state_dir.glob('ui_sidecar_*.json')):
        try:
            state = json.loads(state_file.read_text())
        except (OSError, ValueError):
            continue
        if state.get('name') != name:
            continue
        token = str(state.get('token') or '')
        directory = Path(state.get('out_dir') or (rtk_root / (name + '_' + token)))
        if str(directory) in seen:
            continue
        seen.add(str(directory))
        sessions.append(dict(
            token=token, name=name, out_dir=str(directory),
            state_file=str(state_file), exists=directory.is_dir(),
            metadata_exists=(directory / 'metadata.json').is_file(),
            metadata_outdoor_eligible=metadata_outdoor_eligible(directory),
            stop_result_exists=(directory / 'stop_result.json').is_file(),
            recorded_files=recorded_sizes(directory),
            bag_exists=(directory / 'bag').is_dir(),
            state_active=state.get('active')))

for info in jobs:
    if 'path' not in info:
        continue
    match = re.search(r'_(\d+)$', info['batch'])
    pid = match.group(1) if match else ''
    tokens = []
    if pid:
        for ticket in results.glob('.factory_mapping_*.pid'):
            try:
                if ticket.read_text().strip() == pid:
                    token = ticket.name[len('.factory_mapping_'):-len('.pid')]
                    if re.fullmatch(r'[0-9a-f]{32}', token):
                        tokens.append(token)
            except OSError:
                pass
    tokens = sorted(set(tokens))
    info['tickets'] = tokens
    for token in tokens:
        directory = rtk_root / (name + '_' + token)
        if directory.is_dir() and str(directory) not in seen:
            seen.add(str(directory))
            sessions.append(dict(
                token=token, name=name, out_dir=str(directory),
                state_file=None, exists=True,
                metadata_exists=(directory / 'metadata.json').is_file(),
                metadata_outdoor_eligible=metadata_outdoor_eligible(directory),
                stop_result_exists=(directory / 'stop_result.json').is_file(),
                recorded_files=recorded_sizes(directory),
                bag_exists=(directory / 'bag').is_dir(),
                state_active=None))

print(json.dumps(dict(name=name, jobs=jobs, rtk_sessions=sessions), ensure_ascii=False))
'''


def utc_stamp():
    return time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())


def emit(stage, detail):
    print('[%s] %s: %s' % (time.strftime('%H:%M:%S'), stage, detail), flush=True)


def load_state(root):
    manifest = Path(root) / 'manifest.json'
    if Path(root).is_symlink() or not manifest.is_file():
        return {}
    try:
        return flow.read(manifest)
    except (OSError, ValueError, TypeError):
        return {}


def load_batch_state_file(root, name):
    root = Path(root)
    manifest = root / 'manifest.json'
    if root.is_symlink() or not manifest.is_file():
        raise ValueError('没有可恢复的一键建图批次：' + str(root))
    state = flow.read(manifest)
    if state.get('name') != name or not re.fullmatch(r'[0-9a-f]{32}', str(state.get('ticket', ''))):
        raise ValueError('本地批次记录与当前命令不匹配：' + str(manifest))
    return state


def resolve_robot(args, state=None):
    value = getattr(args, 'robot', '') or (state or {}).get('robot') or fm.ROBOT
    return validate_robot(value)


def command_hint(command, name, robot=None, key=''):
    parts = ['bash', 'scripts/factory_rtk_mapping_backup.sh', command, name]
    if robot and robot != fm.ROBOT:
        parts += ['--robot', robot]
    if key:
        parts += ['--key', key]
    return shlex.join(parts)


def workspace_ready():
    return all(path.is_file() for path in (
        flow.WORK / 'batch.py', flow.WORK / 'env.sh',
        Path('/opt/ros/galactic/setup.bash')))


def emit_help(name, robot=None, key=''):
    print('若仍在扫图：' + command_hint('save', name, robot, key), file=sys.stderr)
    print('若已结束保存：' + command_hint('resume', name, robot, key), file=sys.stderr)
    print('若本地批次缺失：' + command_hint('recover', name, robot, key), file=sys.stderr)


def backup_dir_for(name, state):
    batch = state.get('batch') or (state.get('artifact') or {}).get('batch') or 'pending'
    safe = re.sub(r'[^A-Za-z0-9_-]', '_', str(batch))[:120]
    return BACKUP_ROOT / (name + '__' + safe)


def copy_verified(src, dst):
    src = Path(src)
    dst = Path(dst)
    if src.is_symlink() or not src.is_file():
        raise ValueError('备份源文件不存在或为符号链接：' + str(src))
    if dst.is_symlink():
        raise ValueError('备份目标不能是符号链接：' + str(dst))
    dst.parent.mkdir(parents=True, exist_ok=True)
    digest = flow.digest(src)
    size = src.stat().st_size
    if dst.exists():
        if (dst.is_file() and not dst.is_symlink()
                and dst.stat().st_size == size and flow.digest(dst) == digest):
            return dict(bytes=size, sha256=digest, reused=True)
        old = dst.with_name(dst.name + '.bad.' + utc_stamp() + '.' + uuid.uuid4().hex[:8])
        dst.rename(old)
    temporary = dst.with_name('.' + dst.name + '.' + uuid.uuid4().hex + '.part')
    try:
        shutil.copy2(src, temporary)
        if temporary.stat().st_size != size or flow.digest(temporary) != digest:
            raise ValueError('备份复制校验失败：' + str(src))
        os.replace(temporary, dst)
    finally:
        with suppress(OSError):
            if temporary.exists():
                temporary.unlink()
    return dict(bytes=size, sha256=digest, reused=False)


def link_or_copy_verified(src, dst):
    src = Path(src)
    dst = Path(dst)
    if src.is_symlink() or not src.is_file():
        raise ValueError('备份源文件不存在或为符号链接：' + str(src))
    if dst.is_symlink():
        raise ValueError('备份目标不能是符号链接：' + str(dst))
    dst.parent.mkdir(parents=True, exist_ok=True)
    digest = flow.digest(src)
    size = src.stat().st_size
    if dst.exists():
        if (dst.is_file() and not dst.is_symlink()
                and dst.stat().st_size == size and flow.digest(dst) == digest):
            return dict(bytes=size, sha256=digest, reused=True)
        old = dst.with_name(dst.name + '.bad.' + utc_stamp() + '.' + uuid.uuid4().hex[:8])
        dst.rename(old)
    try:
        os.link(src, dst)
    except OSError:
        return copy_verified(src, dst)
    if dst.stat().st_size != size or flow.digest(dst) != digest:
        raise ValueError('备份硬链接校验失败：' + str(src))
    return dict(bytes=size, sha256=digest, reused=False)


def load_backup_record(backup_dir):
    path = Path(backup_dir) / 'backup.json'
    record = {}
    if path.is_file():
        try:
            record = flow.read(path)
        except (OSError, ValueError, TypeError):
            record = {}
    if not isinstance(record, dict):
        record = {}
    if not isinstance(record.get('files'), dict):
        record['files'] = {}
    if not isinstance(record.get('warnings'), list):
        record['warnings'] = []
    return record


def save_backup_record(backup_dir, record):
    record['updated_utc'] = utc_stamp()
    flow.atomic_json(Path(backup_dir) / 'backup.json', record, True)


def add_warning(record, text):
    text = str(text)
    if text and text not in record['warnings']:
        record['warnings'].append(text)


def record_copy(record, backup_dir, src, dst, source_label=None):
    backup_dir = Path(backup_dir)
    dst = Path(dst)
    entry = copy_verified(src, dst)
    relative = str(dst.relative_to(backup_dir))
    record['files'][relative] = dict(
        bytes=entry['bytes'], sha256=entry['sha256'],
        source=source_label or str(Path(src)))
    return record['files'][relative]


def record_link(record, backup_dir, src, dst, source_label=None):
    backup_dir = Path(backup_dir)
    dst = Path(dst)
    entry = link_or_copy_verified(src, dst)
    relative = str(dst.relative_to(backup_dir))
    record['files'][relative] = dict(
        bytes=entry['bytes'], sha256=entry['sha256'],
        source=source_label or str(Path(src)))
    return record['files'][relative]


def sync_remote_rtk(options, backup_dir, root, remote_dir, record):
    """Best-effort copy of RTK JSONL/metadata. Rosbag remains on the Jetson and is recorded by path."""
    backup_dir = Path(backup_dir)
    if root is not None:
        local_recorded = Path(root) / 'rtk' / 'session' / 'recorded'
        if local_recorded.is_dir() and not local_recorded.is_symlink():
            for src in sorted(local_recorded.rglob('*')):
                if not src.is_file() or src.is_symlink():
                    continue
                relative = src.relative_to(local_recorded)
                try:
                    record_copy(record, backup_dir, src,
                                backup_dir / 'rtk' / 'recorded' / relative, str(src))
                except (OSError, ValueError) as error:
                    add_warning(record, '备份本地 RTK 记录失败：' + str(error))
    if options is None or not remote_dir:
        return
    temporary = backup_dir / 'rtk' / ('._incoming_' + uuid.uuid4().hex[:8])
    try:
        recorded_target = temporary / 'recorded'
        with suppress(OSError):
            temporary.mkdir(parents=True, exist_ok=True)
        try:
            process = fm.scp_download(options, str(remote_dir).rstrip('/') + '/recorded',
                                      recorded_target, recursive=True, check=False)
        except (OSError, subprocess.SubprocessError) as error:
            add_warning(record, '读取机载 RTK recorded 异常：' + str(error))
            process = None
        if process is not None:
            recorded_source = recorded_target
            if (not recorded_source.is_dir()
                    and (recorded_target / 'recorded').is_dir()):
                recorded_source = recorded_target / 'recorded'
            if process.returncode == 0 and recorded_source.is_dir():
                for src in sorted(recorded_source.rglob('*')):
                    if not src.is_file() or src.is_symlink():
                        continue
                    relative = src.relative_to(recorded_source)
                    try:
                        record_copy(record, backup_dir, src,
                                    backup_dir / 'rtk' / 'recorded' / relative,
                                    'jetson:' + str(remote_dir).rstrip('/') + '/recorded/' + str(relative))
                    except (OSError, ValueError) as error:
                        add_warning(record, '备份机载 RTK recorded 失败：' + str(error))
            else:
                detail = ((getattr(process, 'stderr', '') or '') + ' ' +
                          (getattr(process, 'stdout', '') or '')).strip()
                add_warning(record, '读取机载 RTK recorded 失败（退出码 %s）%s' % (
                    getattr(process, 'returncode', '?'), (': ' + detail[:200]) if detail else ''))
        for filename in REMOTE_META_FILES:
            meta_tmp = temporary / filename
            try:
                process = fm.scp_download(options, str(remote_dir).rstrip('/') + '/' + filename,
                                          meta_tmp, check=False)
            except (OSError, subprocess.SubprocessError) as error:
                add_warning(record, '读取机载 RTK 元数据异常 %s：%s' % (filename, error))
                continue
            if process.returncode == 0 and meta_tmp.is_file() and not meta_tmp.is_symlink():
                try:
                    record_copy(record, backup_dir, meta_tmp,
                                backup_dir / 'rtk' / 'meta' / filename,
                                'jetson:' + str(remote_dir).rstrip('/') + '/' + filename)
                except (OSError, ValueError) as error:
                    add_warning(record, '备份机载 RTK 元数据失败 %s：%s' % (filename, error))
    finally:
        shutil.rmtree(temporary, ignore_errors=True)


def ensure_local_pcd(root, name, state, options):
    root = Path(root)
    pcd = root / 'input' / (name + '.pcd')
    if pcd.is_file() and not pcd.is_symlink():
        return pcd
    artifact = state.get('artifact')
    if not isinstance(artifact, dict) or options is None:
        raise ValueError('缺少本地原始 PCD，且无法从机载下载：' + str(pcd))
    fm.check_capture(artifact, name)
    (root / 'input').mkdir(parents=True, exist_ok=True)
    fm.download(root, artifact, options)
    if not pcd.is_file() or pcd.is_symlink():
        raise ValueError('下载后仍缺少原始 PCD：' + str(pcd))
    return pcd


def backup_raw(root, name, options=None, report=None):
    """Back up raw PCD, batch manifest and RTK JSONL before any conversion work."""
    root = Path(root)
    state = load_state(root)
    if not state:
        raise ValueError('没有本地批次记录，无法备份：' + str(root / 'manifest.json'))
    backup_dir = backup_dir_for(name, state)
    backup_dir.mkdir(parents=True, exist_ok=True)
    record = load_backup_record(backup_dir)
    batch = state.get('batch') or (state.get('artifact') or {}).get('batch')
    record.update(
        schema_version='lite3-rtk-mapping-backup/1',
        map_name=name, batch=batch,
        state_stage=state.get('stage'),
        rtk_enabled=bool((state.get('rtk') or {}).get('enabled')),
        local_root=str(root),
        created_utc=record.get('created_utc') or utc_stamp(),
    )
    pcd = ensure_local_pcd(root, name, state, options)
    entry = record_copy(record, backup_dir, pcd, backup_dir / 'raw' / (name + '.pcd'), str(pcd))
    record['pcd_sha256'] = entry['sha256']
    record['pcd_bytes'] = entry['bytes']
    manifest = root / 'manifest.json'
    if manifest.is_file() and not manifest.is_symlink():
        record_copy(record, backup_dir, manifest, backup_dir / 'manifest.json', str(manifest))
    rtk = state.get('rtk') or {}
    stop = rtk.get('stop') or {}
    remote_dir = rtk.get('remote_dir') or stop.get('out_dir')
    artifact = state.get('artifact') or {}
    record['remote_rtk_dir'] = remote_dir
    record['remote_rosbag_path'] = (str(remote_dir).rstrip('/') + '/bag') if remote_dir else None
    record['remote_job_path'] = artifact.get('path')
    if rtk.get('enabled') and not remote_dir:
        add_warning(record, '批次启用了 RTK 但 manifest 中没有 remote_rtk_dir；'
                            'RTK 原始记录仍可能保留在 Jetson sidecar 目录')
    sync_remote_rtk(options, backup_dir, root, remote_dir, record)
    save_backup_record(backup_dir, record)
    return backup_dir


def backup_final(root, name, options=None):
    """Also back up final map files, manifest, sync receipt and RTK georeference outputs."""
    root = Path(root)
    state = load_state(root)
    if not state:
        raise ValueError('没有本地批次记录，无法备份：' + str(root / 'manifest.json'))
    backup_dir = backup_dir_for(name, state)
    raw_pcd = backup_dir / 'raw' / (name + '.pcd')
    if not raw_pcd.is_file() or not (backup_dir / 'backup.json').is_file():
        backup_raw(root, name, options)
    record = load_backup_record(backup_dir)
    record.update(
        schema_version='lite3-rtk-mapping-backup/1',
        map_name=name,
        batch=state.get('batch') or (state.get('artifact') or {}).get('batch'),
        state_stage=state.get('stage'),
        rtk_enabled=bool((state.get('rtk') or {}).get('enabled')),
        local_root=str(root),
        created_utc=record.get('created_utc') or utc_stamp(),
    )
    for ext in ('pgm', 'yaml'):
        src = root / 'output' / (name + '.' + ext)
        if src.is_file() and not src.is_symlink():
            try:
                record_copy(record, backup_dir, src,
                            backup_dir / 'final' / 'map' / (name + '.' + ext), str(src))
            except (OSError, ValueError) as error:
                add_warning(record, '最终地图备份失败 %s：%s' % (src.name, error))
    if raw_pcd.is_file() and not raw_pcd.is_symlink():
        try:
            record_link(record, backup_dir, raw_pcd,
                        backup_dir / 'final' / 'map' / (name + '.pcd'), str(raw_pcd))
        except (OSError, ValueError) as error:
            add_warning(record, '最终 PCD 备份链接失败：' + str(error))
    rtk_dir = root / 'rtk'
    for filename in FINAL_RTK_FILES:
        src = rtk_dir / filename
        if src.is_file() and not src.is_symlink():
            try:
                record_copy(record, backup_dir, src,
                            backup_dir / 'final' / 'rtk' / filename, str(src))
            except (OSError, ValueError) as error:
                add_warning(record, 'RTK 结果备份失败 %s：%s' % (filename, error))
    local_recorded = root / 'rtk' / 'session' / 'recorded'
    if local_recorded.is_dir() and not local_recorded.is_symlink():
        for src in sorted(local_recorded.rglob('*')):
            if not src.is_file() or src.is_symlink():
                continue
            try:
                record_copy(record, backup_dir, src,
                            backup_dir / 'rtk' / 'recorded' / src.relative_to(local_recorded),
                            str(src))
            except (OSError, ValueError) as error:
                add_warning(record, 'RTK recorded 备份失败：' + str(error))
    for rel, filename in (('final/manifest.json', 'manifest.json'),
                          ('final/sync_result.json', 'sync/sync_result.json')):
        src = root / filename
        if src.is_file() and not src.is_symlink():
            try:
                record_copy(record, backup_dir, src, backup_dir / rel, str(src))
            except (OSError, ValueError) as error:
                add_warning(record, '批次记录备份失败 %s：%s' % (filename, error))
    try:
        state = load_state(root)
    except Exception:
        pass
    georef = root / 'rtk' / 'result.json'
    if georef.is_file() and not georef.is_symlink():
        try:
            result = flow.read(georef)
            record['rtk_result'] = {
                key: result.get(key) for key in (
                    'ok', 'status', 'reasons', 'error', 'data_source',
                    'outdoor_session', 'assumptions', 'warnings',
                    'alignment', 'remote_map_dir')
                if key in result
            }
        except (OSError, ValueError, TypeError) as error:
            add_warning(record, '读取 RTK result.json 失败：' + str(error))
    final_yaml = root / 'output' / (name + '.yaml')
    record['final_yaml'] = str(final_yaml) if final_yaml.is_file() else None
    record['final_complete'] = bool(flow.completed_map_yaml(root) is not None)
    record['final_utc'] = utc_stamp()
    save_backup_record(backup_dir, record)
    return backup_dir


def make_report(root, name, options=None, backup=True):
    root = Path(root)

    def report(stage, detail):
        emit(stage, detail)
        try:
            log_path = root / 'logs' / 'backup_events.jsonl'
            if log_path.parent.is_dir():
                with log_path.open('a') as stream:
                    stream.write(json.dumps(dict(
                        utc=time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
                        stage=stage, detail=detail), ensure_ascii=False) + '\n')
        except OSError:
            pass
        if backup and stage == 'PCD_VERIFIED':
            try:
                backup_dir = backup_raw(root, name, options, report)
            except Exception as error:
                emit('BACKUP_FAILED', str(error))
                raise
            emit('RAW_BACKUP', str(backup_dir))
            print('RAW_BACKUP=' + str(backup_dir), flush=True)
    return report


def backup_final_safe(root, name, options, report):
    try:
        backup_dir = backup_final(root, name, options)
        report('BACKUP_FINAL', str(backup_dir))
        return backup_dir
    except Exception as error:
        report('BACKUP_WARNING', '最终备份失败（原始数据仍在批次目录与机载任务目录）：' + str(error))
        return None


def remote_capture_phase(options, name, ticket):
    return fm.remote_json(options, CAPTURE_PHASE, fm.PROJECT, name, ticket)


def remote_recover_info(options, name, batch=''):
    return fm.remote_json(options, REMOTE_RECOVER_INFO, fm.PROJECT, name, batch)


def finish_existing(root, name, options, robot, report):
    state = fm.batch_state(root, name, robot)
    rtk_on = bool((state.get('rtk') or {}).get('enabled'))
    done = flow.completed_map_yaml(root)
    if done is not None:
        if not rtk_on or (state.get('rtk') or {}).get('finalized'):
            emit('COMPLETED', str(done))
            return done
        return fm.run_batch(root, name, options, True, report=report,
                            rtk=True, rtk_outdoor=True)
    if state.get('artifact') is None:
        phase = remote_capture_phase(options, name, state['ticket'])
        phase_name = phase.get('phase')
        if phase_name == 'capturing':
            raise ValueError(
                '原厂建图仍在进行中（phase=capturing）。请在扫图结束后执行 save %s '
                '请求正常保存，不要强杀建图进程。' % name)
        if phase_name != 'complete':
            raise ValueError(
                '机载建图尚未正常保存（phase=%s, returncode=%s, operator_stopped=%s%s）。' % (
                    phase_name, phase.get('returncode'), phase.get('operator_stopped'),
                    (', error=' + str(phase.get('error'))) if phase.get('error') else ''))
    return fm.run_batch(root, name, options, True, report=report,
                        rtk=rtk_on, rtk_outdoor=rtk_on)


def cmd_start(args):
    if not getattr(args, 'outdoor', False):
        print('错误：RTK 辅助原厂建图仅限室外使用，必须显式添加 --outdoor 确认。',
              file=sys.stderr)
        return 2
    try:
        name = validate_name(args.name)
        robot = validate_robot(args.robot)
    except ValueError as error:
        print('错误：' + str(error), file=sys.stderr)
        return 2
    if name == 'lite3':
        print('错误：lite3 是原厂默认地图名，请使用新名称。', file=sys.stderr)
        return 2
    root = STORE / name
    if (os.path.lexists(root)
            or any(os.path.lexists(ROOT / 'maps/factory' / (name + '.' + ext))
                   for ext in fm.SUFFIXES)):
        print('错误：本地已有同名地图或批次，请换名，或使用 save/resume。', file=sys.stderr)
        return 2
    if not sys.stdin.isatty():
        print('错误：请在虚拟机交互式终端运行（扫图后需按回车或 Ctrl+C 请求保存）。',
              file=sys.stderr)
        return 2
    if not workspace_ready():
        print('错误：虚拟机缺少 Galactic 原厂地图转换工作区：' + str(flow.WORK),
              file=sys.stderr)
        return 1
    print('本次仅室外 RTK 原厂建图：' + name)
    print('将同步记录 Faster-LIO/RTK 原始数据，并在完成后生成地图地理参考。')
    print('建图开始后：按 回车 或 Ctrl+C 请求原厂正常保存（不会强杀进程），随后自动完成后续流程。')
    try:
        input('请确保在室外开阔环境、RTK 为 Fixed 固定解、机器狗静止且导航已退出。'
              '按回车开始，Ctrl+C 取消。')
    except (EOFError, KeyboardInterrupt):
        print('已取消，未启动建图。')
        return 130
    with fm.connection(robot, args.key, ui_worker=True) as options:
        read_fd, write_fd = os.pipe()
        closed = [False]

        def request_stop(*_):
            if closed[0]:
                return
            try:
                os.write(write_fd, b'stop\n')
            except OSError:
                pass

        previous_handlers = {}
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            try:
                previous_handlers[sig] = signal.signal(sig, request_stop)
            except (ValueError, OSError):
                pass

        def stdin_watcher():
            try:
                for _line in sys.stdin:
                    request_stop()
                    break
            except Exception:
                pass

        threading.Thread(target=stdin_watcher, daemon=True).start()
        report = make_report(root, name, options, backup=True)
        commands = os.fdopen(read_fd, 'rb', buffering=0)
        try:
            yaml_path = fm.run_batch(
                root, name, options, False, report=report,
                commands=commands, rtk=True, rtk_outdoor=True)
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError,
                BlockingIOError) as error:
            emit('FAILED', str(error) or type(error).__name__)
            if (root / 'manifest.json').is_file():
                print('已保留本次批次。', file=sys.stderr)
                state = load_state(root)
                if (state.get('artifact') is None
                        and not ((state.get('rtk') or {}).get('remote_dir'))):
                    print('提示：建图可能在启动扫码前就失败，尚未产生机载建图任务；'
                          '请确认 RTK Fixed/传感器状态后换一个新地图名称重试。', file=sys.stderr)
                    print('本地记录保留在：' + str(root), file=sys.stderr)
                else:
                    emit_help(name, robot, args.key)
            return 1
        finally:
            closed[0] = True
            with suppress(OSError):
                os.close(write_fd)
            with suppress(OSError):
                commands.close()
            for sig, handler in previous_handlers.items():
                with suppress(ValueError, OSError):
                    signal.signal(sig, handler)
        backup_final_safe(root, name, options, report)
        state = load_state(root)
        rtk_result = ((state.get('rtk') or {}).get('result') or {})
        if rtk_result and not rtk_result.get('ok'):
            emit('RTK_WARNING', str(rtk_result.get('error') or rtk_result.get('status') or '地理参考未通过'))
            emit('RTK_DIAGNOSTIC', str(root / 'rtk' / 'result.json'))
        print('地图已保存、转换、校验并同步：' + str(yaml_path), flush=True)
        return 0


def cmd_save(args):
    try:
        name = validate_name(args.name)
    except ValueError as error:
        print('错误：' + str(error), file=sys.stderr)
        return 2
    root = STORE / name
    try:
        state0 = load_batch_state_file(root, name)
        robot = resolve_robot(args, state0)
    except ValueError as error:
        print('错误：' + str(error), file=sys.stderr)
        return 2
    with fm.connection(robot, args.key, ui_worker=True) as options:
        report = make_report(root, name, options, backup=True)
        try:
            state = fm.batch_state(root, name, robot)
            done = flow.completed_map_yaml(root)
            if done is not None:
                rtk_on = bool((state.get('rtk') or {}).get('enabled'))
                if rtk_on and not (state.get('rtk') or {}).get('finalized'):
                    yaml_path = fm.run_batch(root, name, options, True, report=report,
                                             rtk=True, rtk_outdoor=True)
                else:
                    yaml_path = done
                backup_final_safe(root, name, options, report)
                print('本次地图已经保存、转换和同步：' + str(yaml_path), flush=True)
                return 0
            if state.get('artifact') is None:
                receipt = fm.remote_json(options, fm.STOP_CAPTURE, fm.PROJECT, name, state['ticket'])
                if receipt.get('phase') not in ('stopping', 'complete'):
                    raise ValueError('Jetson 没有确认保存请求：' + str(receipt))
                emit('SAVING', '已请求原厂正常保存，等待 PCD 写入并恢复原地图...')
                artifact = fm.remote_json(options, fm.WAIT_CAPTURE, fm.PROJECT, name, state['ticket'])
                fm.check_capture(artifact, name)
                emit('PCD_SAVED', artifact['path'])
            else:
                emit('RESUMING', '本次 PCD 已保存，继续完成转换、同步与地理参考')
            rtk_on = bool((state.get('rtk') or {}).get('enabled'))
            yaml_path = fm.run_batch(root, name, options, True, report=report,
                                     rtk=rtk_on, rtk_outdoor=rtk_on)
        except BlockingIOError:
            print('错误：另一个建图脚本进程仍持有本批次锁（可能界面后台进程仍在收尾）。'
                  '请等待其结束后再查看 status/resume，不要同时强杀。', file=sys.stderr)
            return 1
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
            emit('FAILED', str(error) or type(error).__name__)
            emit_help(name, robot, args.key)
            return 1
        backup_final_safe(root, name, options, report)
        state = load_state(root)
        rtk_result = ((state.get('rtk') or {}).get('result') or {})
        if rtk_result and not rtk_result.get('ok'):
            emit('RTK_WARNING', str(rtk_result.get('error') or rtk_result.get('status') or '地理参考未通过'))
        print('地图已保存、转换、校验并同步：' + str(yaml_path), flush=True)
        return 0


def cmd_resume(args):
    try:
        name = validate_name(args.name)
    except ValueError as error:
        print('错误：' + str(error), file=sys.stderr)
        return 2
    root = STORE / name
    try:
        state0 = load_batch_state_file(root, name)
        robot = resolve_robot(args, state0)
    except ValueError as error:
        print('错误：' + str(error), file=sys.stderr)
        return 2
    with fm.connection(robot, args.key, ui_worker=True) as options:
        report = make_report(root, name, options, backup=True)
        try:
            yaml_path = finish_existing(root, name, options, robot, report)
        except BlockingIOError:
            print('错误：另一个建图脚本进程仍持有本批次锁，请等待其结束后重试。', file=sys.stderr)
            return 1
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
            emit('FAILED', str(error) or type(error).__name__)
            emit_help(name, robot, args.key)
            return 1
        backup_final_safe(root, name, options, report)
        state = load_state(root)
        rtk_result = ((state.get('rtk') or {}).get('result') or {})
        if rtk_result and not rtk_result.get('ok'):
            emit('RTK_WARNING', str(rtk_result.get('error') or rtk_result.get('status') or '地理参考未通过'))
        print('地图已保存、转换、校验并同步：' + str(yaml_path), flush=True)
        return 0


def cmd_status(args):
    if args.name:
        try:
            name = validate_name(args.name)
        except ValueError as error:
            print('错误：' + str(error), file=sys.stderr)
            return 2
        root = STORE / name
        if root.is_symlink() or not (root / 'manifest.json').is_file():
            print('没有找到本地批次：' + str(root), file=sys.stderr)
            return 1
        try:
            state = flow.read(root / 'manifest.json')
        except (OSError, ValueError, TypeError) as error:
            print('批次记录无法读取：' + str(error), file=sys.stderr)
            return 1
        backups = sorted(str(path) for path in BACKUP_ROOT.glob(name + '__*') if path.is_dir()) \
            if BACKUP_ROOT.is_dir() else []
        rtk = state.get('rtk') or {}
        summary = dict(
            name=name, root=str(root), stage=state.get('stage'), batch=state.get('batch'),
            rtk_enabled=bool(rtk.get('enabled')), rtk_finalized=bool(rtk.get('finalized')),
            rtk_result=((rtk.get('result') or {}).get('status') or
                        (rtk.get('result') or {}).get('error')),
            artifact=state.get('artifact'),
            completed_map=str(flow.completed_map_yaml(root) or ''),
            backups=backups,
            backup_records={path: str(Path(path) / 'backup.json') for path in backups},
        )
        if args.remote:
            robot = resolve_robot(args, state)
            with fm.connection(robot, args.key, ui_worker=True) as options:
                try:
                    summary['remote_capture'] = remote_capture_phase(
                        options, name, state.get('ticket', ''))
                except Exception as error:
                    summary['remote_capture_error'] = str(error)
                if rtk.get('enabled'):
                    token = rtk.get('token') or state.get('ticket')
                    try:
                        summary['remote_rtk'] = fm.sidecar_request(options, 'status', '--token', token)
                    except Exception as error:
                        summary['remote_rtk_error'] = str(error)
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        return 0
    rows = []
    if STORE.is_dir():
        for entry in sorted(STORE.iterdir(), key=lambda p: p.stat().st_mtime, reverse=True):
            if entry.is_symlink() or not entry.is_dir() or entry.name.startswith('.'):
                continue
            try:
                validate_name(entry.name)
                state = flow.read(entry / 'manifest.json')
            except (OSError, ValueError, TypeError):
                continue
            rtk = state.get('rtk') or {}
            rows.append(dict(
                name=entry.name, stage=state.get('stage'), batch=state.get('batch'),
                rtk_enabled=bool(rtk.get('enabled')),
                rtk_status=((rtk.get('result') or {}).get('status') or
                            (rtk.get('result') or {}).get('error')),
                completed=str(flow.completed_map_yaml(entry) or '')))
    if not rows:
        print('没有本地建图批次：' + str(STORE))
        return 0
    for row in rows:
        print('%-32s stage=%-12s rtk=%s %s' % (
            row['name'], row['stage'], 'on' if row['rtk_enabled'] else 'off',
            row['rtk_status'] or ''))
        if row['completed']:
            print('    map: ' + row['completed'])
    return 0


def cmd_backup(args):
    try:
        name = validate_name(args.name)
    except ValueError as error:
        print('错误：' + str(error), file=sys.stderr)
        return 2
    root = STORE / name
    try:
        state = load_batch_state_file(root, name)
        robot = resolve_robot(args, state)
    except ValueError as error:
        print('错误：' + str(error), file=sys.stderr)
        return 2
    with fm.connection(robot, args.key, ui_worker=True) as options:
        report = make_report(root, name, options, backup=False)
        try:
            backup_dir = backup_raw(root, name, options, report)
            emit('RAW_BACKUP', str(backup_dir))
            print('RAW_BACKUP=' + str(backup_dir), flush=True)
            backup_final_safe(root, name, options, report)
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
            emit('FAILED', str(error) or type(error).__name__)
            return 1
        record = load_backup_record(backup_dir)
        print('备份目录：' + str(backup_dir))
        if record.get('warnings'):
            for warning in record['warnings']:
                emit('BACKUP_WARNING', warning)
        return 0


def select_rtk_session(job, sessions):
    eligible = [s for s in sessions
                if s.get('exists') and s.get('metadata_outdoor_eligible') is True]
    tickets = set(job.get('tickets') or [])
    matches = [s for s in eligible if s.get('token') in tickets]
    if matches:
        return matches[0], None
    if len(eligible) == 1:
        return eligible[0], '无票据文件匹配，按唯一已确认室外的同名 RTK 会话恢复'
    if sessions:
        return None, '存在 %d 个同名 RTK 会话但无法确认对应批次或室外元数据，未自动恢复 RTK 数据' % len(sessions)
    return None, None


def download_verified_pcd(options, remote_path, local_path, sha256, size, points):
    local_path = Path(local_path)
    if local_path.is_symlink():
        raise ValueError('备份 PCD 路径不能是符号链接：' + str(local_path))
    local_path.parent.mkdir(parents=True, exist_ok=True)
    if local_path.is_file():
        if (local_path.stat().st_size == size and flow.digest(local_path) == sha256
                and flow.validate_pcd(local_path, strict=True) == points):
            return local_path
        old = local_path.with_name(local_path.name + '.bad.' + utc_stamp() + '.' + uuid.uuid4().hex[:8])
        local_path.rename(old)
    temporary = local_path.with_name('.' + local_path.name + '.' + uuid.uuid4().hex + '.part')
    try:
        process = fm.scp_download(options, remote_path, temporary, check=False)
        if process.returncode != 0 or not temporary.is_file():
            detail = ((getattr(process, 'stderr', '') or '') + ' ' +
                      (getattr(process, 'stdout', '') or '')).strip()
            raise RuntimeError('下载机载 PCD 失败：%s%s' % (
                remote_path, (': ' + detail[:200]) if detail else ''))
        if (temporary.stat().st_size != size or flow.digest(temporary) != sha256
                or flow.validate_pcd(temporary, strict=True) != points):
            raise RuntimeError('机载 PCD 下载后大小、SHA256 或点数不一致：' + remote_path)
        os.replace(temporary, local_path)
    finally:
        with suppress(OSError):
            if temporary.exists():
                temporary.unlink()
    return local_path


def recover_backup_remote(options, name, job, session, backup_dir):
    backup_dir = Path(backup_dir)
    backup_dir.mkdir(parents=True, exist_ok=True)
    record = load_backup_record(backup_dir)
    record.update(
        schema_version='lite3-rtk-mapping-backup/1',
        map_name=name, batch=job['batch'],
        recovered_from_remote=True,
        created_utc=record.get('created_utc') or utc_stamp(),
        remote_job_path=job['path'],
        remote_rtk_dir=session.get('out_dir') if session else None,
        remote_rosbag_path=((str(session.get('out_dir')).rstrip('/') + '/bag')
                            if session and session.get('out_dir') else None),
    )
    pcd = download_verified_pcd(
        options, job['path'], backup_dir / 'raw' / (name + '.pcd'),
        job['sha256'], job['bytes'], job['points'])
    record['files']['raw/' + name + '.pcd'] = dict(
        bytes=job['bytes'], sha256=job['sha256'], source='jetson:' + job['path'])
    record['pcd_sha256'] = job['sha256']
    record['pcd_bytes'] = job['bytes']
    manifest_path = Path(job['manifest'])
    temporary = backup_dir / 'manifest.remote.json'
    try:
        process = fm.scp_download(options, str(manifest_path), temporary, check=False)
        if process.returncode == 0 and temporary.is_file() and not temporary.is_symlink():
            record_copy(record, backup_dir, temporary, backup_dir / 'manifest.json',
                        'jetson:' + str(manifest_path))
    finally:
        with suppress(OSError):
            if temporary.exists():
                temporary.unlink()
    sync_remote_rtk(options, backup_dir, None, session.get('out_dir') if session else None, record)
    save_backup_record(backup_dir, record)
    return backup_dir


def seed_local_pcd(root, name, backup_dir):
    root = Path(root)
    source = Path(backup_dir) / 'raw' / (name + '.pcd')
    target = root / 'input' / (name + '.pcd')
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.is_symlink():
        raise ValueError('本地 input PCD 不能是符号链接：' + str(target))
    if target.is_file():
        if (target.stat().st_size == source.stat().st_size
                and flow.digest(target) == flow.digest(source)):
            return target
        raise ValueError('本地 input PCD 与备份不一致，拒绝覆盖：' + str(target))
    try:
        os.link(source, target)
    except OSError:
        shutil.copy2(source, target)
        if flow.digest(target) != flow.digest(source):
            raise ValueError('本地 PCD 复制校验失败')
    return target


def cmd_recover(args):
    try:
        name = validate_name(args.name)
        robot = validate_robot(args.robot or fm.ROBOT)
    except ValueError as error:
        print('错误：' + str(error), file=sys.stderr)
        return 2
    with fm.connection(robot, args.key, ui_worker=True) as options:
        try:
            info = remote_recover_info(options, name, args.batch or '')
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
            print('错误：无法查询机载建图任务：' + str(error), file=sys.stderr)
            return 1
        jobs = info.get('jobs') or []
        sessions = info.get('rtk_sessions') or []
        complete = [job for job in jobs if job.get('path')]
        if args.batch:
            chosen = next((job for job in jobs if job.get('batch') == args.batch), None)
            if chosen is None:
                print('错误：机载没有找到批次 %s。候选：%s' % (
                    args.batch, ', '.join(job.get('batch', '?') for job in jobs) or '无'),
                    file=sys.stderr)
                return 1
            if not chosen.get('path'):
                print('错误：该批次未正常保存：batch=%s phase=%s returncode=%s error=%s' % (
                    chosen.get('batch'), chosen.get('phase'), chosen.get('returncode'),
                    chosen.get('error')), file=sys.stderr)
                return 1
        else:
            if not complete:
                detail = ', '.join('%s(phase=%s)' % (job.get('batch'), job.get('phase'))
                                   for job in jobs) or '无'
                print('错误：机载没有该地图的已完成建图任务：' + detail, file=sys.stderr)
                return 1
            if len(complete) > 1 and not args.latest:
                print('错误：机载存在多个已完成批次，请用 --batch 指定或用 --latest 选择最新：',
                      file=sys.stderr)
                for job in complete:
                    print('  ' + job['batch'], file=sys.stderr)
                return 1
            chosen = complete[0]
        session, session_note = select_rtk_session(chosen, sessions)
        backup_dir = BACKUP_ROOT / (name + '__' + chosen['batch'])
        try:
            backup_dir = recover_backup_remote(options, name, chosen, session, backup_dir)
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
            print('错误：恢复原始数据失败：' + str(error), file=sys.stderr)
            return 1
        emit('RAW_BACKUP', str(backup_dir))
        print('RAW_BACKUP=' + str(backup_dir), flush=True)
        if session_note:
            emit('RTK_WARNING', session_note)
        root = STORE / name
        if os.path.lexists(root):
            if root.is_symlink():
                print('错误：本地批次路径是符号链接，拒绝操作：' + str(root), file=sys.stderr)
                return 1
            if (root / 'manifest.json').is_file():
                emit('RESUMING', '本地已有批次记录，继续完成该批次（远程原始数据已备份）')
                report = make_report(root, name, options, backup=True)
                try:
                    yaml_path = finish_existing(root, name, options, robot, report)
                except BlockingIOError:
                    print('错误：另一个建图脚本进程仍持有本批次锁，请等待后重试。', file=sys.stderr)
                    return 1
                except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
                    emit('FAILED', str(error) or type(error).__name__)
                    emit_help(name, robot, args.key)
                    return 1
                backup_final_safe(root, name, options, report)
                print('地图已保存、转换、校验并同步：' + str(yaml_path), flush=True)
                return 0
            print('错误：本地目录已存在但缺少有效 manifest，未覆盖：%s；原始数据已备份到 %s' % (
                root, backup_dir), file=sys.stderr)
            return 1
        root.mkdir(parents=True)
        seed_local_pcd(root, name, backup_dir)
        if session:
            token = str(session.get('token') or '')
            if not re.fullmatch(r'[0-9a-f]{32}', token):
                token = uuid.uuid4().hex
            state = dict(
                name=name, robot=robot, ticket=token, stage='PCD_SAVED',
                batch=chosen['batch'],
                artifact=dict(
                    name=name, batch=chosen['batch'], path=chosen['path'],
                    sha256=chosen['sha256'], bytes=chosen['bytes'], points=chosen['points']),
                recovered=dict(source='jetson_job:' + chosen['batch'],
                               backup_dir=str(backup_dir), utc=utc_stamp()))
            state['rtk'] = dict(
                enabled=True, outdoor_confirmed=True, token=token,
                remote_dir=session.get('out_dir'), recovered=True)
        else:
            state = dict(
                name=name, robot=robot, ticket=uuid.uuid4().hex, stage='PCD_SAVED',
                batch=chosen['batch'],
                artifact=dict(
                    name=name, batch=chosen['batch'], path=chosen['path'],
                    sha256=chosen['sha256'], bytes=chosen['bytes'], points=chosen['points']),
                recovered=dict(source='jetson_job:' + chosen['batch'],
                               backup_dir=str(backup_dir), utc=utc_stamp()))
        flow.atomic_json(root / 'manifest.json', state, True)
        report = make_report(root, name, options, backup=True)
        try:
            yaml_path = fm.run_batch(root, name, options, True, report=report,
                                     rtk=bool(session), rtk_outdoor=bool(session))
        except BlockingIOError:
            print('错误：另一个建图脚本进程仍持有本批次锁，请等待后重试。', file=sys.stderr)
            return 1
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
            emit('FAILED', str(error) or type(error).__name__)
            emit_help(name, robot, args.key)
            return 1
        backup_final_safe(root, name, options, report)
        state = load_state(root)
        rtk_result = ((state.get('rtk') or {}).get('result') or {})
        if rtk_result and not rtk_result.get('ok'):
            emit('RTK_WARNING', str(rtk_result.get('error') or rtk_result.get('status') or '地理参考未通过'))
        print('地图已保存、转换、校验并同步：' + str(yaml_path), flush=True)
        return 0


def build_parser():
    parser = argparse.ArgumentParser(
        description='独立于界面的室外 RTK 原厂建图备份脚本（在虚拟机运行）')
    sub = parser.add_subparsers(dest='command', required=True)

    p = sub.add_parser('start', help='独立启动室外 RTK 原厂建图（需交互终端和 --outdoor）')
    p.add_argument('name', help='新地图名称（不能为 lite3）')
    p.add_argument('--outdoor', action='store_true',
                   help='确认在室外开阔环境使用 RTK 建图（必须）')
    p.add_argument('--robot', default=fm.ROBOT, help='Jetson SSH 地址')
    p.add_argument('--key', default='', help='SSH 私钥路径（留空使用已有认证）')
    p.set_defaults(func=cmd_start)

    p = sub.add_parser('save', help='请求正在扫图的批次正常保存，并自动完成后续流程')
    p.add_argument('name', help='UI 或 start 使用的地图名称')
    p.add_argument('--robot', default='', help='默认使用批次记录中的 Jetson 地址')
    p.add_argument('--key', default='', help='SSH 私钥路径')
    p.set_defaults(func=cmd_save)

    p = sub.add_parser('resume', help='继续完成已保存但界面中途失败的批次')
    p.add_argument('name', help='地图名称')
    p.add_argument('--robot', default='', help='默认使用批次记录中的 Jetson 地址')
    p.add_argument('--key', default='', help='SSH 私钥路径')
    p.set_defaults(func=cmd_resume)

    p = sub.add_parser('status', help='查看本机批次状态（可选 --remote 查看机载状态）')
    p.add_argument('name', nargs='?', help='地图名称；省略时列出所有本机批次')
    p.add_argument('--remote', action='store_true', help='同时查询机载建图阶段与 RTK sidecar')
    p.add_argument('--robot', default='', help='默认使用批次记录中的 Jetson 地址')
    p.add_argument('--key', default='', help='SSH 私钥路径')
    p.set_defaults(func=cmd_status)

    p = sub.add_parser('backup', help='把本地批次的原始与最终数据复制到独立备份目录')
    p.add_argument('name', help='地图名称')
    p.add_argument('--robot', default='', help='默认使用批次记录中的 Jetson 地址')
    p.add_argument('--key', default='', help='SSH 私钥路径')
    p.set_defaults(func=cmd_backup)

    p = sub.add_parser('recover', help='从 Jetson 已完成任务恢复原始数据并继续完成批次')
    p.add_argument('name', help='地图名称')
    p.add_argument('--batch', default='', help='指定机载批次目录名')
    p.add_argument('--latest', action='store_true', help='存在多个已完成批次时选择最新一个')
    p.add_argument('--robot', default=fm.ROBOT, help='Jetson SSH 地址')
    p.add_argument('--key', default='', help='SSH 私钥路径')
    p.set_defaults(func=cmd_recover)
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return int(args.func(args) or 0)
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        print('错误：' + (str(error) or type(error).__name__), file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
