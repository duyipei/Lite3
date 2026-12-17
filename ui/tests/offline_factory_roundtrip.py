"""Real Galactic and local scp processes, no network. Only the SSH transport is a fixture."""
import json
import os
from pathlib import Path
import shutil
import sys
from unittest.mock import patch
from ui import map_workflow as flow


def run(source, root):
    root.mkdir(parents=True)
    name='offline04'
    robot='fixture@offline'
    batch='factory_console_mapping_OFFLINE04'
    fake=root/'fake_ssh'
    fake.write_text("""#!/usr/bin/python3
import os,sys,shlex
args=shlex.split(sys.argv[-1])
if args[0]=='scp':
    assert args[1] in ('-f','-t')
    os.execv('/usr/bin/scp',args)
assert args[:3]==['python3','-B','-c']
args[3]=args[3].replace('/home/ysc/lite_cog_ros2/system/map',os.environ['FAKE_MAP'])
os.execv('/usr/bin/python3',args)
""")
    fake.chmod(0o700)
    maps=root/'fixture/map'
    jobs=root/'fixture/results'
    maps.mkdir(parents=True)
    raw=maps/'lite3.pcd'
    raw.write_bytes(b'newer default PCD')
    logs=jobs/batch/'mapping'
    logs.mkdir(parents=True)
    archive=logs.parent/(name+'.pcd')
    shutil.copyfile(source,archive)
    for f in ('init_static.json','mapping.log','processes.json','startup_timeline.json','sensor_changes.json','events.json','sensor_snapshot.json','runtime_environment.json','launch_actions.json','imu_initialization.json','process_snapshot.json'):
        (logs/f).write_text('offline fixture')
    a=dict(name=name,batch=batch,path=str(raw),archive=str(archive),phase='pcd_saved',bytes=archive.stat().st_size,
           points=flow.validate_pcd(archive,strict=True),job=str(jobs/batch),sha256=flow.digest(archive),
           source_current=False,finish_verified=True,operator_stopped=True,returncode=0)
    env=dict(os.environ,FAKE_MAP=str(maps))
    real_scp=flow.scp
    def local_scp(ssh,*args):
        return real_scp(['ssh','-S',str(fake)],*args)
    (root/'ui').mkdir()
    shutil.copyfile(flow.ROOT/'ui/map_publish.py',root/'ui/map_publish.py')
    with patch.multiple(flow,STORE=root/'store',ROOT=root,JOBS=jobs,REMOTE=maps,SOURCE=raw,
                        credentials=lambda k:([str(fake)],env),scp=local_scp):
        result=flow.finish_map(a,robot,progress=lambda *event:print(*event,flush=True))
        with patch.object(flow,'vm',side_effect=AssertionError('repeated VM processing')), \
             patch.object(flow,'scp',side_effect=AssertionError('duplicate SCP')):
            assert flow.finish_map(a,robot)==result
        assert raw.read_bytes()==b'newer default PCD'
        assert flow.completed_map_yaml(flow.STORE/name)==Path(result['yaml'])
        assert not list(maps.glob('.upload_*'))
        print('PASS offline resume and hashes',json.dumps(result['files']))


if __name__=='__main__':
    run(Path(sys.argv[1]).resolve(),Path(sys.argv[2]).resolve())
