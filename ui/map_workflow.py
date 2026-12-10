"""Pull a saved factory PCD, use the recovered converter, verify, then install new files."""
from pathlib import Path
import datetime
import hashlib
import json
import shlex
import shutil
import subprocess
import sys
from .backend.factory_console_model import validate_name,validate_robot

ROOT=Path(__file__).resolve().parents[1]


def finish_map(artifact, robot='ysc@10.119.1.171'):
    sys.path.insert(0,str(ROOT/'scripts'))
    from remote_access import connection
    name=validate_name(artifact['name']);validate_robot(robot)
    source=Path(artifact['path'])
    if not str(source).startswith('/home/ysc/lite3_patrol_project/') or 'results' not in source.parts or source.name!=name+'.pcd':
        raise ValueError('保存的 PCD 路径不属于本项目建图结果')
    out=ROOT/'maps/incoming'/('ui_'+name+'_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'));out.mkdir(parents=True)
    ssh,env=connection()
    def remote(code):
        p=subprocess.run(ssh+[robot,'python3 -c '+shlex.quote(code)],env=env,stdout=subprocess.PIPE,stderr=subprocess.PIPE,start_new_session=True,timeout=60)
        if p.returncode:raise RuntimeError(p.stderr.decode(errors='replace')[-2000:])
        return json.loads(p.stdout)
    with (out/'transfer.log').open('w') as log:
        subprocess.run(['rsync','-az','--no-owner','--no-group','-e',shlex.join(ssh),robot+':'+str(source),str(out)+'/'],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True,timeout=180,check=True)
    local=out/source.name
    if hashlib.sha256(local.read_bytes()).hexdigest()!=artifact['sha256']:raise ValueError('下载 PCD 校验失败；保留原始数据')
    command='source scripts/env_map_tools.bash && exec /usr/bin/python3 scripts/convert_pcd_local.py '+shlex.quote(str(local))
    p=subprocess.run(['bash','--noprofile','--norc','-c',command],cwd=str(ROOT),stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=240)
    (out/'conversion.log').write_bytes(p.stdout)
    if p.returncode:raise RuntimeError('原厂地图转换失败，原始 PCD 已保留：'+str(out))
    converted=Path(json.loads(p.stdout.decode().splitlines()[-1])['output'])
    p=subprocess.run(['bash','--noprofile','--norc','-c','source scripts/env_map_tools.bash && exec /usr/bin/python3 scripts/validate_map_local.py '+shlex.quote(str(converted))],cwd=str(ROOT),stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=60)
    (out/'readback.log').write_bytes(p.stdout)
    if p.returncode:raise RuntimeError('转换地图 ROS 回读校验失败：'+str(out))
    files={name+'.'+s:{'bytes':(converted/(name+'.'+s)).stat().st_size,'sha256':hashlib.sha256((converted/(name+'.'+s)).read_bytes()).hexdigest()} for s in ('pcd','pgm','yaml')}
    for filename,record in files.items():
        dest=ROOT/'maps/factory'/filename
        if dest.exists() and hashlib.sha256(dest.read_bytes()).hexdigest()!=record['sha256']:raise FileExistsError('本地同名地图不同，拒绝覆盖：'+str(dest))
    for filename in files:
        dest=ROOT/'maps/factory'/filename
        if not dest.exists():
            with (converted/filename).open('rb') as inp,dest.open('xb') as stream:shutil.copyfileobj(inp,stream)
    common="from pathlib import Path\nimport sys,json\nsys.path.insert(0,'/home/ysc/lite3_patrol_project/scripts')\nfrom factory_console_map_service import prepare_upload,install_upload\nproject=Path('/home/ysc/lite3_patrol_project')\nfactory=Path('/home/ysc/lite_cog_ros2')\nname="+repr(name)+'\nfiles='+repr(files)+'\n'
    stage=remote(common+'print(json.dumps(prepare_upload(project,name,files)))')['stage']
    with (out/'upload.log').open('w') as log:
        subprocess.run(['rsync','-az','--no-owner','--no-group','-e',shlex.join(ssh)]+[str(converted/f) for f in files]+[robot+':'+stage+'/'],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True,timeout=180,check=True)
    receipt=remote(common+'print(json.dumps(install_upload(factory,project,Path('+repr(stage)+'),name,files)))')
    result=dict(name=name,yaml=str(ROOT/'maps/factory'/(name+'.yaml')),conversion=str(converted),receipt=receipt,raw_capture=str(out))
    (out/'completed.json').write_text(json.dumps(result,indent=2)+'\n')
    return result
