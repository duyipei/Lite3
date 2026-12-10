#!/usr/bin/env python3
"""Run the console/native Action test in an isolated Jetson localhost domain."""
from pathlib import Path
import base64,datetime,json,shlex,subprocess
from remote_access import ROOT,connection
release=json.loads((ROOT/'results/console_release.json').read_text())['release']
stamp=datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
base='/home/ysc/lite3_patrol_project/console_v3/tests';source=base+'/action_'+stamp+'.py';result=base+'/action_'+stamp+'.json'
encoded=base64.b64encode((ROOT/'ui/tests/isolated_action_roundtrip.py').read_bytes()).decode()
write="from pathlib import Path;import base64;p=Path(%r);p.parent.mkdir(parents=True,exist_ok=True);p.write_bytes(base64.b64decode(%r))"%(source,encoded)
script='set -e\npython3 -c '+shlex.quote(write)+'''
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH
source /opt/ros/foxy/setup.bash >/dev/null
source /home/ysc/lite_cog_ros2/navigation2-foxy/install/setup.bash >/dev/null
source /home/ysc/lite_cog_ros2/nav/install/setup.bash >/dev/null
export ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOG_DIR=/tmp/lite3_TEST_ONLY_action_logs
python3 -u '''+shlex.join([source,release,result])+'\n'
ssh,env=connection();log=ROOT/'results'/('isolated_action_'+stamp+'.log')
with log.open('wb') as stream:
 test=subprocess.run(ssh+['ysc@10.119.1.171','bash --noprofile --norc -s'],input=script.encode(),stdout=stream,stderr=subprocess.STDOUT,env=env,start_new_session=True,timeout=180)
p=subprocess.run(ssh+['ysc@10.119.1.171','cat -- '+shlex.quote(result)],stdout=subprocess.PIPE,stderr=subprocess.PIPE,env=env,start_new_session=True,timeout=20)
if p.returncode:raise SystemExit('Test report unavailable; log: '+str(log))
report=json.loads(p.stdout);(ROOT/'results/isolated_action_result.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2));print('LOG',log)
raise SystemExit(0 if test.returncode==0 and report.get('passed') else 1)
