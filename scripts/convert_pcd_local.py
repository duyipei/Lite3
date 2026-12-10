#!/usr/bin/env python3
"""在虚拟机本地复用原厂 my_octomap 转换；ROS 限于 localhost/domain 83。"""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import math
import numpy as np
import yaml
from PIL import Image

root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument('pcd', type=Path)
args = parser.parse_args()
source = args.pcd.resolve(strict=True)
binary = root / 'map_tools_ws/install/octomap_server/lib/octomap_server/my_octomap'
if not binary.is_file():
    raise SystemExit('先编译 map_tools_ws，并 source scripts/env_map_tools.bash')
stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
out = root / 'results' / ('local_conversion_' + stamp)
out.mkdir(parents=True)
env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='83', ROS_LOG_DIR=str(out/'ros_logs'))
params = {'file_path':str(source),'filter_leaf_size_m':0.05,'frame_id':'map',
          'point_cloud_min_z':0.4,'point_cloud_max_z':1.2,'occupancy_min_z':0.0,
          'occupancy_max_z':1.6,'sensor_model.max_range':100.0,'resolution':0.05,
          'compress_map':True,'latch':True}
(out/'parameters.json').write_text(json.dumps(params,indent=2))
command = [str(binary), '--ros-args']
for key,value in params.items():
    command += ['-p', key+':='+str(value).lower() if isinstance(value,bool) else key+':='+str(value)]
with (out/'converter.log').open('w') as log, (out/'map_saver.log').open('w') as saverlog:
    process = subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    collector = subprocess.Popen([sys.executable,str(root/'scripts/capture_grid_local.py'),
        str(out/'projected_grid.json')],env=env,stdout=saverlog,stderr=subprocess.STDOUT)
    try:
        result = subprocess.run(['/opt/ros/galactic/lib/nav2_map_server/map_saver_cli',
            '-t','/projected_map','-f',str(out/source.stem),'--free','0.25','--occ','0.65',
            '--fmt','pgm','--mode','trinary','--ros-args','-p','save_map_timeout:=120.0',
            '-p','map_subscribe_transient_local:=true'],env=env,stdout=saverlog,
            stderr=subprocess.STDOUT,timeout=140)
        collector.wait(timeout=130)
    finally:
        if collector.poll() is None:
            collector.terminate();collector.wait(timeout=5)
        if process.poll() is None:
            os.killpg(process.pid,signal.SIGINT)
            try:process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGTERM)
                process.wait(timeout=5)
if result.returncode:
    raise SystemExit('转换未完成，请查看 '+str(out))
document=yaml.safe_load((out/(source.stem+'.yaml')).read_text())
im=Image.open(out/(source.stem+'.pgm'));im.load()
grid=json.loads((out/'projected_grid.json').read_text())
# 找回的部署说明明确要求未知灰度 128。Galactic saver 的 205 在 free_thresh=0.25
# 下回读会变为空闲；只修正文件编码，不改变原厂栅格分类和几何。
pixels=np.array(im)
if int(np.count_nonzero(pixels==205)) != grid['counts'].get('-1',0):
    raise SystemExit('未知栅格与原厂输出不一致，保留证据并拒绝验收：'+str(out))
pixels[pixels==205]=128
im=Image.fromarray(pixels);im.save(out/(source.stem+'.pgm'))
q=grid['origin_orientation'];yaw=math.atan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]*q[1]+q[2]*q[2]))
document.update(image=source.stem+'.pgm',resolution=grid['resolution'],
                origin=grid['origin_position'][:2]+[yaw])
(out/(source.stem+'.yaml')).write_text(yaml.safe_dump(document,sort_keys=False))
shutil.copy2(source,out/source.name)
im.save(out/(source.stem+'.png'))
manifest={'source':str(source),'source_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
          'output':str(out),'width':im.width,'height':im.height,'resolution':document['resolution'],
          'origin':document['origin'],'scope':'local static conversion; no robot connection'}
(out/'validation.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
print(json.dumps(manifest,ensure_ascii=False))
