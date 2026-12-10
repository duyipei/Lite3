#!/usr/bin/env python3
"""将人工确认的远端路径拉取到新的私密备份，绝不删除源文件。"""
import datetime
import json
import os
from pathlib import Path
import shlex
import subprocess
from remote_access import ROOT, connection

os.umask(0o077)
stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
target = ROOT / 'backups' / stamp
target.mkdir(parents=True, mode=0o700)
paths = []
vendor = '/home/ysc/lite_cog_ros2/'
paths += [vendor + p for p in ['system/scripts', 'system/backups', 'system/map',
    'slam/src', 'nav/src', 'pipeline/src', 'transfer/src', 'grid_map_foxy/src',
    'ndt_omp/src', 'fast_gicp/src', 'navigation2-foxy/src',
    'driver/mid360_ws/src', 'driver/Livox-SDK2']]
paths += ['/opt/lite3-rtk', '/home/ysc/lite3-rtk-upgrade', '/home/ysc/gps_um982',
          '/home/ysc/.bashrc', '/home/ysc/.profile', '/home/ysc/.bash_history',
          '/home/ysc/.ros_version.sh', '/home/ysc/scripts']
inventory = (ROOT / 'recovery/private/detail02.log').read_text(errors='replace')
entries = inventory.split('### project_inventory\n')[1].split('\n### ', 1)[0].splitlines()
project = '/home/ysc/lite3_patrol_project/'
for line in entries:
    p = line.split('\t')[-1]
    if p.startswith(project):
        rel = p[len(project):]
        if '/' not in rel or rel.split('/')[0] in ['scripts', 'docs', 'config', 'navigation', 'calibration', 'tests']:
            paths.append(p)
        elif rel.startswith(('results/factory_', 'results/lite3_', 'logs/factory_', 'logs/code_sync_')):
            paths.append(p)
    elif p.startswith(vendor + 'system/map_'):
        paths.append(p)
paths += ['/etc/systemd/system/' + p for p in ['lite3-rtk-client.service',
          'lite3-rtk-tunnel.service', 'nav.service', 'transfer_ros2.service', 'realsense_ros2.service',
          'voa_ros2.service', 'lite3-save-rtc.service', 'lite3-save-rtc.timer']]
# --files-from 使用目录项时需显式 -r。-R 保留原始路径；所有原始资料仅本人可访问。
excluded_parts = {'.git', '__pycache__', 'node_modules', 'build', 'log'}
paths = sorted(set(p.lstrip('/') for p in paths
                   if not excluded_parts.intersection(Path(p).parts) and not p.endswith('.pyc')))
listing = target / 'selected_paths.txt'
listing.write_text('\n'.join(paths) + '\n')
ssh, env = connection()
cmd = ['rsync', '-a', '-r', '-z', '-R', '--no-owner', '--no-group', '--safe-links',
       '--exclude=.git/', '--exclude=__pycache__/', '--exclude=node_modules/',
       '--exclude=build/', '--exclude=log/', '--exclude=*.pyc', '--stats',
       '--files-from=' + str(listing), '-e', shlex.join(ssh),
       'ysc@10.119.1.171:/', str(target / 'rootfs') + '/']
(target / 'command.json').write_text(json.dumps(cmd, indent=2))
with (target / 'transfer.log').open('xb') as log:
    result = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
(target / 'transfer_result.json').write_text(json.dumps({'returncode':result.returncode, 'timestamp_utc':stamp}))
(ROOT / 'recovery/latest_backup').write_text(str(target) + '\n')
print('backup=%s; rsync_exit=%s' % (target, result.returncode))
raise SystemExit(result.returncode)
