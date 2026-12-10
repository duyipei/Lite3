"""Isolate only the factory executable's fixed PCD pathname in a private copy.

The replacement has exactly the same byte length: optimized C++ string
constructors may retain a compile-time length, so NUL padding is unsafe.
No original directory is renamed, mounted over, removed, or overwritten.
"""
from pathlib import Path
import ast
import hashlib
import json
import os
import shutil
import stat
import factory_named_maps as named

OLD_PREFIX = b'/home/ysc/lite_cog_ros2/system/map/lite3'
NEW_PREFIX = b'./' + b'pcd_output'.ljust(len(OLD_PREFIX)-8, b'_') + b'/lite3'
assert len(NEW_PREFIX) == len(OLD_PREFIX)


def isolate_binary(source, destination):
    source, destination = Path(source), Path(destination)
    raw = source.read_bytes()
    if not raw.startswith(b'\x7fELF') or raw.count(OLD_PREFIX) != 1:
        raise ValueError('原厂建图 ELF 保存路径未能唯一确认；拒绝猜测修改')
    offset = raw.index(OLD_PREFIX)
    modified = raw[:offset] + NEW_PREFIX + raw[offset+len(OLD_PREFIX):]
    with destination.open('xb') as stream:
        stream.write(modified)
    destination.chmod(stat.S_IMODE(source.stat().st_mode) | stat.S_IXUSR)
    if destination.read_bytes()[:offset] != raw[:offset] or destination.read_bytes()[offset+len(OLD_PREFIX):] != raw[offset+len(OLD_PREFIX):]:
        raise RuntimeError('保存路径以外的字节发生变化')
    return dict(source=str(source), copy=str(destination), offset=offset,
                bytes_replaced=len(OLD_PREFIX), old_prefix=OLD_PREFIX.decode(),
                new_prefix=NEW_PREFIX.decode(), source_sha256=hashlib.sha256(raw).hexdigest(),
                copy_sha256=hashlib.sha256(modified).hexdigest(), algorithm_bytes_unchanged=True)


def select_executable(launch_source, executable):
    tree = ast.parse(launch_source)
    matches = [k.value for n in ast.walk(tree) if isinstance(n, ast.Call)
               for k in n.keywords if k.arg == 'executable'
               and isinstance(k.value, ast.Constant) and k.value.value == 'run_mapping_online']
    if len(matches) != 1:
        raise ValueError('原厂建图启动入口未能唯一确认')
    start, end = named.source_span(launch_source, matches[0])
    raw = launch_source.encode()
    result = (raw[:start]+repr(str(executable)).encode()+raw[end:]).decode()
    # Saving a large PCD needs more than launch's default five-second SIGINT grace.
    parsed=ast.parse(result)
    calls=[n for n in ast.walk(parsed) if isinstance(n,ast.Call)
           and any(k.arg=='executable' and isinstance(k.value,ast.Constant) and k.value.value==str(executable) for k in n.keywords)]
    call=calls[0];start,_=named.source_span(result,call)
    lines=result.encode().splitlines(keepends=True)
    end=sum(map(len,lines[:call.end_lineno-1]))+call.end_col_offset-1
    raw=result.encode();result=(raw[:end]+b"sigterm_timeout='90', "+raw[end:]).decode()
    expected = ast.parse(result)
    for n in ast.walk(expected):
        if isinstance(n,ast.Call):n.keywords=[k for k in n.keywords if k.arg!='sigterm_timeout']
    for n in ast.walk(expected):
        if isinstance(n, ast.Constant) and n.value == str(executable):n.value = 'run_mapping_online'
    if ast.dump(expected) != ast.dump(tree):raise ValueError('启动程序路径以外的配置发生变化')
    return result


def run_capture(factory, project, name, job, expected_binary):
    factory, project, job = map(Path, (factory, project, job))
    result_file = job/'mapping_result.json'
    with named.SessionLock(project):
        named.require_idle()
        before = named.map_fingerprint(factory/'system/map')
        record = dict(name=name, phase='mapping', source='factory_Faster-LIO',
                      isolation='private executable pathname only', factory_maps_before=before)
        named.write_record(result_file, record)
        try:
            command = named.factory_command(factory, 'mapping', job/'factory_mapping.launch.py')
            code, interrupted = named.run_native(command, job)
            record.update(returncode=code, operator_stopped=interrupted)
            if code != 0 and not interrupted:raise RuntimeError('原厂 Faster-LIO 异常退出，保留日志和原始输出')
            source = job/NEW_PREFIX.decode()
            source = source.with_suffix('.pcd')
            points = named.validate_pcd(source)
            destination = job/(name+'.pcd')
            with source.open('rb') as inp, destination.open('xb') as out:shutil.copyfileobj(inp,out)
            shutil.copystat(source,destination)
            if named.sha256(source) != named.sha256(destination):raise RuntimeError('PCD 副本校验失败')
            record.update(phase='saved',path=str(destination),sha256=named.sha256(destination),points=points)
        except BaseException as error:
            record.update(phase='failed',error=str(error))
            raise
        finally:
            record['originals_unchanged'] = named.map_fingerprint(factory/'system/map') == before
            record['factory_binary_unchanged'] = named.sha256(Path(expected_binary['source'])) == expected_binary['source_sha256']
            if not record['originals_unchanged'] or not record['factory_binary_unchanged']:
                record.update(phase='failed',error='原厂文件完整性核对失败')
            named.write_record(result_file,record)
    return record
