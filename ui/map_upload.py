"""Send only missing files via the pinned UI SSH connection."""
import base64
import json
from pathlib import Path
import shlex
import shutil
import subprocess
import tempfile
import zlib
from .backend.factory_console_model import validate_name, validate_robot
from .backend.factory_rviz_state import companion

ROOT = Path(__file__).resolve().parents[1]


def upload_missing(robot, key, name, local, hashes, missing):
    from scripts.remote_access import connection
    validate_robot(robot)
    validate_name(name)
    suffixes = ('pcd','pgm','yaml')
    if not missing or missing != [s for s in suffixes if s in missing] or name=='lite3':
        raise ValueError('缺失清单无效或为受保护的默认地图')
    path = Path(local['yaml'])
    if path.name != name+'.yaml' or Path(local['image']) != path.with_suffix('.pgm'):
        raise ValueError('需要同名 PCD、PGM、YAML 文件')
    sources = {'pcd': companion(path), 'pgm': path.with_suffix('.pgm'), 'yaml': path}
    files = {}
    for suffix,file in sources.items():
        filename = name+'.'+suffix
        if file is None or not file.is_file() or file.is_symlink():
            raise ValueError('本地地图文件异常 '+filename)
        files[filename] = dict(bytes=file.stat().st_size,sha256=hashes[suffix])
    modules = ('factory_named_maps','factory_rviz_state','factory_console_map_service')
    sources = {m:(ROOT/'ui/backend'/(m+'.py')).read_text() for m in modules}
    payload = base64.b64encode(zlib.compress(json.dumps(sources).encode())).decode()
    code = """import base64,json,zlib,types,sys
from pathlib import Path
for name,source in json.loads(zlib.decompress(base64.b64decode(%r))).items():
    module=types.ModuleType(name)
    module.__file__='/home/ysc/lite3_patrol_project/console_v2/in_memory/'+name+'.py'
    sys.modules[name]=module
    exec(compile(source,module.__file__,'exec'),module.__dict__)
from factory_console_map_service import receive_missing
try:
    receipt=receive_missing(Path('/home/ysc/lite_cog_ros2'),Path('/home/ysc/lite3_patrol_project/console_v2'),
                            %r,%r,%r,sys.stdin.buffer)
    print(json.dumps(receipt))
except Exception as error:
    print(str(error),file=sys.stderr)
    sys.exit(1)
""" % (payload,name,files,missing)
    ssh,env = connection()
    if key or not (ROOT/'recovery/private/ssh_password').is_file():
        ssh = ssh[:ssh.index('PubkeyAuthentication=no')-1]+['-o','BatchMode=yes']
        if key:
            ssh.extend(['-o','IdentitiesOnly=yes','-i',str(Path(key).expanduser())])
    with tempfile.TemporaryFile() as data:
        for suffix in missing:
            with sources[suffix].open('rb') as source:
                shutil.copyfileobj(source,data,1024*1024)
        data.seek(0)
        proc = subprocess.run(ssh+[robot,'python3 -B -c '+shlex.quote(code)],env=env,
                              stdin=data,stdout=subprocess.PIPE,stderr=subprocess.PIPE,
                              start_new_session=True,timeout=300)
    if proc.returncode:
        raise RuntimeError('补齐失败 '+proc.stderr.decode(errors='replace')[-300:])
    receipt = json.loads(proc.stdout)
    if receipt.get('phase')!='installed' or receipt.get('files')!=files or receipt.get('name')!=name:
        raise ValueError('机载地图上传回执不一致')
    return receipt
