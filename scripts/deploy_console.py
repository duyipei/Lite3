#!/usr/bin/env python3
"""Install a new project-only release; never overwrite an earlier deployment."""
from pathlib import Path
import datetime,json,subprocess,shlex,hashlib
from remote_access import ROOT,connection
stamp=datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
release='/home/ysc/lite3_patrol_project/console_v3/releases/'+stamp
ssh,env=connection()
subprocess.run(ssh+['ysc@10.119.1.171','mkdir -p -- '+shlex.quote(release)],env=env,start_new_session=True,check=True,timeout=20)
files=list((ROOT/'ui/backend').glob('*.py'))+[ROOT/'rviz/factory_rviz_transport.py']
subprocess.run(['rsync','-az','--no-owner','--no-group','-e',shlex.join(ssh)]+[str(p) for p in files]+['ysc@10.119.1.171:'+release+'/'],env=env,start_new_session=True,check=True,timeout=120)
record={'release':release,'files':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in files}}
(ROOT/'results/console_release.json').write_text(json.dumps(record,indent=2)+'\n')
print(release)
