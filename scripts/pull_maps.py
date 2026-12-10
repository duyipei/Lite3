#!/usr/bin/env python3
"""只从 Jetson 下载指定地图到新目录，不上传、不覆盖、不删除。"""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
from remote_access import ROOT, connection

parser=argparse.ArgumentParser()
parser.add_argument('name',help='Jetson system/map 中不含扩展名的地图名')
args=parser.parse_args()
if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,100}',args.name):parser.error('非法地图名')
os.umask(0o077)
stamp=datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
out=ROOT/'maps/incoming'/(stamp+'_'+args.name);out.mkdir(parents=True)
ssh,env=connection()
base='/home/ysc/lite_cog_ros2/system/map/'+args.name
sources=['ysc@10.119.1.171:'+base+suffix for suffix in ['.pcd','.pgm','.yaml']]
with (out/'transfer.log').open('w') as log:
    result=subprocess.run(['rsync','-az','--no-owner','--no-group','-e',shlex.join(ssh)]+sources+[str(out)+'/'],
                          stdout=log,stderr=subprocess.STDOUT,env=env,start_new_session=True)
if result.returncode:raise SystemExit('下载不完整，保留证据：'+str(out))
command='sha256sum -- '+shlex.join([base+s for s in ['.pcd','.pgm','.yaml']])
p=subprocess.run(ssh+['ysc@10.119.1.171',command],stdout=subprocess.PIPE,stderr=subprocess.PIPE,
                 env=env,start_new_session=True,timeout=60,check=True)
records=[]
for line in p.stdout.decode().splitlines():
    digest,source=line.split(None,1);local=out/Path(source).name
    current=hashlib.sha256(local.read_bytes()).hexdigest()
    records.append({'source':source,'local':str(local),'sha256':current,'matches_remote':current==digest})
(out/'verification.json').write_text(json.dumps(records,indent=2))
if not all(r['matches_remote'] for r in records):raise SystemExit('远端文件变化或校验失败：'+str(out))
print(out)
