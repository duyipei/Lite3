"""PCD handoff and recoverable VM processing. No ROS imports in the Qt process."""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import time
import uuid
import yaml
from .backend.factory_console_model import validate_name, validate_robot
from .backend.factory_rviz_state import atomic_json
from .backend.factory_named_maps import validate_pcd

ROOT = Path(__file__).resolve().parents[1]
STORE = Path.home()/'Lite3_Factory_Maps'
WORK = Path.home()/'lite3_vm_factory_map_conversion_20261215'
REMOTE = Path('/home/ysc/lite_cog_ros2/system/map')
SOURCE = REMOTE/'lite3.pcd'
JOBS = Path('/home/ysc/lite3_patrol_project/console_v2/results')


def digest(path):
    value = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            value.update(block)
    return value.hexdigest()


def read(path):
    return json.loads(path.read_text())


def check_artifact(a):
    name = validate_name(a['name'])
    if (name=='lite3' or a.get('phase')!='pcd_saved' or a.get('active')
            or not a.get('finish_verified') or a.get('returncode')!=0 or not a.get('operator_stopped')
            or not re.fullmatch('factory_console_mapping_[A-Za-z0-9_-]+', a.get('batch',''))
            or a.get('job')!=str(JOBS/a['batch']) or a.get('path')!=str(SOURCE)
            or not re.fullmatch('[0-9a-f]{64}',a.get('sha256',''))
            or a.get('bytes',0)<=0 or a.get('points',0)<=0):
        raise ValueError('缺少已正常结束的原厂 PCD 批次')
    if 'archive' in a and a['archive']!=str(JOBS/a['batch']/(name+'.pcd')):
        raise ValueError('批次 PCD 归档路径异常')
    return name


def completed_map_yaml(root):
    """Return the map for a completed batch from the shared VM store."""
    try:
        name=validate_name(root.name)
        if root.is_symlink():
            return None
        state=read(root/'manifest.json')
        if state['name']!=name or state['stage']!='COMPLETED':
            return None
        receipt=read(root/'sync/sync_result.json')
        if receipt['name']!=name or receipt['batch']!=state['batch']:
            return None
        for folder,ext in (('input','pcd'),('output','pgm'),('output','yaml')):
            path=root/folder/(name+'.'+ext)
            record=receipt['files'][path.name]
            if path.is_symlink() or not path.is_file() or path.stat().st_size!=record['bytes']:
                return None
    except (OSError, KeyError, TypeError, ValueError):
        return None
    return root/'output'/(name+'.yaml')


def credentials(key):
    from scripts.remote_access import connection
    ssh, env = connection()
    if key or not (ROOT/'recovery/private/ssh_password').is_file():
        ssh = ssh[:ssh.index('PubkeyAuthentication=no')-1]+['-o','BatchMode=yes']
        if key:
            ssh.extend(['-o','IdentitiesOnly=yes','-i',str(Path(key).expanduser())])
    return ssh,env


def scp(ssh,env,src,dst,log,progress=None):
    with log.open('ab') as f:
        cmd = ['scp']+ssh[1:]+[str(src),str(dst)]
        f.write((time.strftime('%FT%T')+' '+str(src)+' -> '+str(dst)+'\n').encode())
        f.flush()
        proc = subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=f,stderr=f,
                                start_new_session=True,env=env)
        try:
            deadline=time.monotonic()+900
            while proc.poll() is None:
                if time.monotonic()>deadline:
                    raise TimeoutError('SCP 超时')
                if progress and dst.exists():
                    progress(dst.stat().st_size)
                time.sleep(.25)
            f.write(('exit='+str(proc.returncode)+'\n').encode())
            if proc.returncode:
                raise RuntimeError('SCP 失败，查看 '+str(log))
        finally:
            if proc.poll() is None:
                proc.terminate()
                proc.wait(10)


def download(a,root,robot,key,notify):
    name=a['name']
    source=a.get('archive') or a['path']
    target=root/'input'/(name+'.pcd')
    tmp=target.with_suffix('.'+uuid.uuid4().hex+'.part')
    if target.is_symlink():
        raise ValueError('拒绝符号链接')
    if target.exists() and (target.stat().st_size!=a['bytes'] or digest(target)!=a['sha256']):
        target.rename(root/'logs'/('invalid_'+uuid.uuid4().hex+'.pcd'))
    if not target.exists():
        if 'archive' not in a and not a.get('source_current',False):
            raise ValueError('机载默认 PCD 身份变化，拒绝下载其他批次')
        ssh,env=credentials(key)
        scp(ssh,env,robot+':'+source,tmp,root/'logs/scp.log',
            lambda size:notify('PCD_DOWNLOADING',f"{size}/{a['bytes']} B · {100*size/a['bytes']:.1f}%"))
    path=target if target.exists() else tmp
    notify('PCD_CHECKING','校验 SHA256')
    if (path.is_symlink() or path.stat().st_size!=a['bytes'] or digest(path)!=a['sha256']
            or validate_pcd(path, strict=True)!=a['points']):
        raise ValueError('PCD 大小、点数或 SHA256 不匹配，请检查机载批次')
    downloaded=path==tmp
    if downloaded:
        tmp.replace(target)
    metadata=dict(name=name,batch=a['batch'],source=source,local=str(target),
                  points=a['points'],bytes=a['bytes'],jetson_sha256=a['sha256'],
                  vm_sha256=a['sha256'],verified=True,time=time.time())
    for filename in ('pcd_metadata.json','pcd_hash.json'):
        path=root/'input'/filename
        if downloaded or not path.exists() or read(path).get('batch')!=a['batch']:
            atomic_json(path,metadata,True)
    return target


def vm(root,a,stage):
    script='source "$1/env.sh" || exit 2; exec /usr/bin/python3 "$1/batch.py" "${@:2}"'
    cmd=['bash','--noprofile','--norc','-c',script,'vm',str(WORK),'--stage',stage,
         '--input-pcd',str(root/'input'/(a['name']+'.pcd')),'--map-name',a['name'],
         '--output-dir',str(root/'output'),'--batch',a['batch'],'--sha256',a['sha256']]
    env={k:os.environ[k] for k in ('HOME','USER','LANG','LC_ALL') if k in os.environ}
    env.update(PATH='/usr/bin:/bin',PYTHONDONTWRITEBYTECODE='1')
    with (root/'logs/conversion.log').open('a') as f:
        print(shlex.join(cmd),file=f,flush=True)
        subprocess.run(cmd,env=env,stdout=f,stderr=subprocess.STDOUT,check=True)


def triplet(root,a):
    files={}
    for ext in ('pcd','pgm','yaml'):
        path=root/('input' if ext=='pcd' else 'output')/(a['name']+'.'+ext)
        if path.is_symlink() or not path.is_file() or not path.stat().st_size:
            raise ValueError('地图文件异常 '+path.name)
        files[path.name]=dict(bytes=path.stat().st_size,sha256=digest(path))
    if files[a['name']+'.pcd']['sha256']!=a['sha256']:
        raise ValueError('PCD 已变化')
    if yaml.safe_load(path.read_text())['image']!=a['name']+'.pgm':
        raise ValueError('YAML 引用异常')
    return files


def evidence(root,a,validated=False):
    files=triplet(root,a)
    v=root/'validation'
    result=read(v/'conversion_result.json')
    if (result['batch']!=a['batch'] or result['name']!=a['name'] or result['points']!=a['points']
            or result['files']!=files or read(v/'conversion_hashes.json')!=files
            or result['grid']['sha256']!=digest(v/'before.i8')):
        raise ValueError('转换记录与当前批次不符')
    if validated:
        receipt=read(v/'grid_validation.json')
        if (receipt['batch']!=a['batch'] or receipt['files']!=files or receipt['ok'] is not True
                or receipt['different_cells']!=0 or result['grid']!=receipt['after']
                or digest(v/'after.i8')!=result['grid']['sha256']):
            raise ValueError('缺少逐格一致的 Galactic 回读凭证')
    return result


def publish(root,a,robot,key,files,inspect=False):
    ssh,env=credentials(key)
    request=dict(name=a['name'],batch=a['batch'],files=files)
    remote=(ROOT/'ui/map_publish.py').read_text()
    log=root/'sync/sync.log'
    def call(mode):
        command='python3 -B -c '+shlex.quote(remote)+' '+mode+' '+shlex.quote(json.dumps(request))
        with log.open('ab') as stream:
            result=subprocess.run(ssh+[robot,command],stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,
                stderr=stream,start_new_session=True,env=env,check=True,timeout=300)
            stream.write(result.stdout)
        return json.loads(result.stdout)
    receipt=call('inspect' if inspect else 'prepare')
    if 'stage' in receipt:
        stage=receipt['stage']
        if not re.fullmatch(r'\.upload_[0-9a-f]{32}',stage):
            raise ValueError('远端临时目录无效')
        request['stage']=stage
        for filename in files:
            path=root/('input' if filename.endswith('.pcd') else 'output')/filename
            scp(ssh,env,path,robot+':'+str(REMOTE/stage/filename),log)
        receipt=call('commit')
    if receipt!=dict(name=a['name'],batch=a['batch'],files=files,path=str(REMOTE/a['name'])):
        raise ValueError('机载回执不符')
    atomic_json(root/'sync/sync_result.json',receipt,True)
    return receipt


def summary(record):
    d=record['grid']
    c=d['counts']
    return (f"{d['width']} × {d['height']} · {d['resolution']:.6g} m · {record['seconds']:.2f} s\n"
            f"原点 {d['xyz']}\n空闲 {c['0']} · 占用 {c['100']} · 未知 {c['-1']}")


def finish_map(artifact,robot='ysc@10.119.1.171',key='',progress=lambda *args:None):
    name=check_artifact(artifact)
    validate_robot(robot)
    root=STORE/name
    manifest=root/'manifest.json'
    try:
        root.mkdir(parents=True)
    except FileExistsError:
        if root.is_symlink() or not manifest.is_file():
            raise FileExistsError('拒绝覆盖同名本地目录')
    with (root/'.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        identity=dict(name=name,batch=artifact['batch'],robot=robot,sha256=artifact['sha256'])
        previous=read(manifest) if manifest.exists() else identity
        if any(previous.get(k)!=v for k,v in identity.items()):
            raise ValueError('批次、SSH 主机或 PCD 不匹配')
        for sub in ('input','logs','output','validation','sync'):
            if (root/sub).is_symlink():
                raise ValueError('目录不能为链接')
            (root/sub).mkdir(exist_ok=True)
        state=dict(identity,artifact={k:artifact[k] for k in (
            'name','batch','path','sha256','bytes','points','finish_verified','phase','job','operator_stopped','returncode')})
        state['artifact']['source_current']=artifact.get('source_current',False)
        if 'archive' in artifact:
            state['artifact']['archive']=artifact['archive']
        archive=ROOT/'console_v2/results'/artifact['batch']
        archive.mkdir(parents=True,exist_ok=True)
        for filename,target in [('mapping_result.json',manifest),('input',root/'input'),
                                ('conversion',root/'conversion'),('validation',root/'validation'),
                                ('sync',root/'sync'),('mapping',root/'mapping')]:
            link=archive/filename
            if not os.path.lexists(link):
                link.symlink_to(target)
            elif not link.is_symlink() or Path(os.readlink(link))!=target:
                raise ValueError('批次归档冲突')
        for sub in ('mapping','conversion'):
            (root/sub).mkdir(exist_ok=True)
        for filename in ('conversion.log','conversion_result.json','conversion_hashes.json'):
            link=root/'conversion'/filename
            if not os.path.lexists(link):
                link.symlink_to(root/('logs' if filename.endswith('.log') else 'validation')/filename)
        return process(root,state,robot,key,progress,previous.get('stage'))


def process(root,state,robot,key,progress,previous=None):
    a=state['artifact']
    name=a['name']
    val=root/'validation'
    failure='PCD_DOWNLOAD_FAILED'

    def notify(stage,detail):
        nonlocal failure
        if stage=='PCD_CHECKING':
            failure='PCD_HASH_FAILED'
        state.update(stage=stage,detail=detail,updated=time.time())
        with (root/'logs/stages.jsonl').open('a') as trace:
            trace.write(json.dumps(dict(stage=stage,detail=detail,at=state['updated']),ensure_ascii=False)+'\n')
        atomic_json(root/'manifest.json',state,True)
        progress(stage,detail)

    try:
        info=f"{a.get('archive') or a['path']} · {a['bytes']} B"
        notify('PCD_SAVED',info)
        if not (root/'input'/(name+'.pcd')).exists():
            notify('PCD_DOWNLOADING',info)
        download(a,root,robot,key,notify)
        notify('PCD_VERIFIED','SHA256 ✓ '+a['sha256'])
        if a.get('source_current') or a.get('archive'):
            ssh,env=credentials(key)
            for filename in ('startup_timeline.json','processes.json','mapping.log','runtime_environment.json',
                             'sensor_snapshot.json','process_snapshot.json','imu_initialization.json',
                             'launch_actions.json','events.json','sensor_changes.json','init_static.json'):
                target=root/'mapping'/filename
                if target.exists():
                    continue
                try:
                    temp=target.with_suffix('.part')
                    scp(ssh,env,robot+':'+a['job']+'/mapping/'+filename,temp,root/'logs/scp.log')
                    temp.replace(target)
                except (OSError,RuntimeError,subprocess.SubprocessError) as exc:
                    state['log_warning']=str(exc)
                    continue
        failure='CONVERSION_FAILED'
        needs_conversion=not (val/'conversion_result.json').exists()
        if not needs_conversion and previous in ('CONVERSION_FAILED','MAP_SAVE_FAILED'):
            try:
                evidence(root,a)
            except (ValueError,OSError,KeyError):
                needs_conversion=True
        if needs_conversion:
            # Preserve any interrupted publication, never combine two attempts.
            for sub in ('output','validation'):
                path=root/sub
                if any(path.iterdir()):
                    path.rename(root/'logs'/(sub+'_'+uuid.uuid4().hex))
                    path.mkdir()
            atomic_json(root/'logs/phase.json',dict(stage='preparing'))
            notify('VM_CONVERTING',f"Galactic · {WORK}\n{root}/input/{name}.pcd")
            try:
                vm(root,a,'convert')
            except subprocess.CalledProcessError:
                phase=root/'logs/phase.json'
                if phase.exists() and read(phase)['stage']=='saving':
                    failure='MAP_SAVE_FAILED'
                raise
        result=evidence(root,a)
        details=summary(result)
        notify('MAP_SAVED',details+f"\n{root}/output/{name}.pgm\n{root}/output/{name}.yaml")
        failure='MAP_VALIDATION_FAILED'
        try:
            evidence(root,a,True)
        except (OSError,KeyError,ValueError):
            notify('MAP_VALIDATING','Galactic Map Server 回读\n'+details)
            vm(root,a,'verify')
        files=evidence(root,a,True)['files']
        details+='\nMap Server 逐格差异 0'
        notify('MAP_VALIDATED',details)
        failure='SYNC_FAILED'
        notify('JETSON_SYNCING',details+'\n'+str(REMOTE/name))
        receipt=publish(root,a,robot,key,files,inspect=previous!='SYNC_FAILED' and (root/'sync/sync_result.json').exists())
        notify('COMPLETED',details+'\n'+receipt['path']+'\n'+'\n'.join(
            filename+' '+value['sha256'] for filename,value in files.items()))
        return dict(name=name,yaml=str(root/'output'/(name+'.yaml')),files=files,detail=state['detail'])
    except Exception as error:
        reason=str(error)[-240:]
        if failure=='SYNC_FAILED':
            atomic_json(root/'sync/sync_result.json',dict(ok=False,batch=a['batch'],error=reason),True)
        if failure=='MAP_VALIDATION_FAILED' and (val/'grid_validation.json').exists():
            try:
                data=read(val/'grid_validation.json')
            except ValueError:
                data={}
            if data.get('ok') is False and 'different_cells' in data:
                reason='差异格数 '+str(data['different_cells'])+'，查看 validation/differences.csv'
        notify(failure,reason)
        raise RuntimeError(failure+' '+reason) from error
