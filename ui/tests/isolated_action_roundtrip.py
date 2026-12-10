"""TEST_ONLY: actual console adapter + native ROS Action, localhost domain 94.

A mock ActionServer replaces navigation; no motion-control node is connected.
Run on Jetson with Foxy sourced; never run in domain 0.
"""
import argparse,json,os,sys,time,threading,queue,subprocess,tempfile,math,hashlib,signal
from pathlib import Path
parser=argparse.ArgumentParser();parser.add_argument('release');parser.add_argument('output');args=parser.parse_args()
if os.environ.get('ROS_DOMAIN_ID')!='94' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':raise SystemExit('Requires isolated localhost domain 94')
sys.path.insert(0,args.release)
import rclpy,yaml
from rclpy.action import ActionServer,CancelResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile,DurabilityPolicy
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseWithCovarianceStamped,TransformStamped
from tf2_msgs.msg import TFMessage
from hdl_localization.msg import ScanMatchingStatus
from lifecycle_msgs.srv import GetState
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import ParameterValue
from PIL import Image
from factory_rviz_state import load_local_map
from factory_console_model import Decoder,encode_frame
rclpy.init();node=rclpy.create_node('TEST_ONLY_native_navigation_fixture');group=ReentrantCallbackGroup()
root=Path(tempfile.mkdtemp(prefix='lite3_TEST_ONLY_action_'));maps=root/'factory/system/map';maps.mkdir(parents=True)
Image.new('L',(10,10),254).save(maps/'room.pgm');(maps/'room.pcd').write_text('TEST_ONLY metadata; not a navigation point cloud\n')
(maps/'room.yaml').write_text(yaml.safe_dump({'image':'room.pgm','resolution':.5,'origin':[0.,0.,0.],'negate':0,'occupied_thresh':.65,'free_thresh':.25}))
local=load_local_map(maps/'room.yaml');goals=[];canceled=[];initials=[];position=[1.,1.,0.]
map_pub=node.create_publisher(OccupancyGrid,'/map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL));tf_pub=node.create_publisher(TFMessage,'/tf',10);status_pub=node.create_publisher(ScanMatchingStatus,'/status',10)
def init(m):initials.append(m);position[:]=[m.pose.pose.position.x,m.pose.pose.position.y,0.]
node.create_subscription(PoseWithCovarianceStamped,'/initialpose',init,10)
def getstate(req,res):res.current_state.id=3;res.current_state.label='active';return res
def getparams(req,res):
 v=ParameterValue();v.type=4;v.string_value=str(maps/'room.pcd');res.values=[v];return res
node.create_service(GetParameters,'/global_map_server/get_parameters',getparams,callback_group=group)
for name in ['map_server','controller_server','planner_server','bt_navigator']:node.create_service(GetState,'/'+name+'/get_state',getstate,callback_group=group)
def execute(handle):
 goals.append({'x':handle.request.pose.pose.position.x,'y':handle.request.pose.pose.position.y,'frame':handle.request.pose.header.frame_id})
 end=time.monotonic()+25
 while time.monotonic()<end:
  if handle.is_cancel_requested:handle.canceled();canceled.append(True);return NavigateToPose.Result()
  time.sleep(.03)
 handle.abort();return NavigateToPose.Result()
server=ActionServer(node,NavigateToPose,'navigate_to_pose',execute_callback=execute,cancel_callback=lambda g:CancelResponse.ACCEPT,callback_group=group)
start=time.monotonic()
def publish():
 stamp=10000+time.monotonic()-start
 t=TransformStamped();t.header.frame_id='map';t.child_frame_id='base_link';t.header.stamp.sec=int(stamp);t.header.stamp.nanosec=int((stamp-int(stamp))*1e9);t.transform.translation.x=position[0];t.transform.translation.y=position[1];t.transform.rotation.w=1.;tf_pub.publish(TFMessage(transforms=[t]))
 st=ScanMatchingStatus();st.header=t.header;st.has_converged=True;st.matching_error=.05;st.inlier_fraction=.95;status_pub.publish(st)
 m=OccupancyGrid();m.header.frame_id='map';m.info.width=10;m.info.height=10;m.info.resolution=.5;m.info.origin.orientation.w=1.;m.data=[0]*100;map_pub.publish(m)
node.create_timer(.1,publish);executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node);thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
code="import sys;from pathlib import Path;sys.path.insert(0,%r);import factory_console_agent as a;a.PROJECT=Path(%r);a.FACTORY=Path(%r);a.factory_process_status=lambda *args:(True,'TEST_ONLY native Action fixture');a.run()"%(args.release,str(root/'adapter'),str(root/'factory'))
log=(root/'adapter.log').open('wb');child=subprocess.Popen(['/usr/bin/python3','-u','-c',code],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log,env=dict(os.environ,RCUTILS_LOGGING_USE_STDOUT='0'),bufsize=0,start_new_session=True)
packets=queue.Queue();last={};epoch=None;seq=0;replies={}
def reader():
 decoder=Decoder()
 try:
  while True:
   b=os.read(child.stdout.fileno(),65536)
   if not b:break
   for m in decoder.feed(b):packets.put(m)
 except Exception as e:packets.put({'reader_error':str(e)})
threading.Thread(target=reader,daemon=True).start()
def wait(predicate,timeout=25):
 global last,epoch
 end=time.monotonic()+timeout
 while time.monotonic()<end:
  if predicate():return
  try:m=packets.get(timeout=.1)
  except queue.Empty:
   if child.poll() is not None:raise RuntimeError('Adapter exited: '+(root/'adapter.log').read_text(errors='replace')[-1000:])
   continue
  if m.get('type')=='hello':epoch=m['epoch']
  elif m.get('type')=='state':last=m
  elif m.get('type')=='reply':replies[m['id']]=m
 raise RuntimeError('Timeout: '+str(last.get('localization')))
def request(op,**data):
 global seq
 seq+=1;ident='test_'+str(seq);child.stdin.write(encode_frame(dict(data,op=op,id=ident,epoch=epoch,token=last.get('token'))));child.stdin.flush();wait(lambda:ident in replies)
 r=replies[ident]
 if not r['ok']:raise RuntimeError(op+': '+r.get('message',''))
 return r
report={'release':args.release,'scope':'TEST_ONLY ROS localhost domain 94; mock navigation; no motion chain','passed':False}
try:
 wait(lambda:epoch is not None and bool(last));request('select_map',map_name='room',map=local['descriptor'])
 hashes={s:hashlib.sha256((maps/('room.'+s)).read_bytes()).hexdigest() for s in ('pcd','pgm','yaml')};request('verify_map',map_name='room',hashes=hashes)
 wait(lambda:last.get('map_files_verified') and last.get('initialpose_ready') and last.get('navigation_active'))
 ack=request('initialpose',point={'x':1.,'y':1.,'yaw':0.});barrier=ack['initial_tf_sequence']
 wait(lambda:last.get('pose_sequence',0)>barrier and last.get('localization',{}).get('ready'))
 report['initial_message']={'count':len(initials),'frame':initials[-1].header.frame_id,'covariance_nonzero':any(initials[-1].pose.covariance),'raw_tf_stamp_ns':last['pose_stamp_ns'],'unix_initial_stamp_ns':ack['initial_sent_ns'],'sequence_barrier':barrier}
 for point in [{'x':2.,'y':2.,'yaw':0.},{'x':1.,'y':1.,'yaw':0.}]:
  wait(lambda:last.get('pose') is not None and last.get('map_matches') and last.get('localization',{}).get('ready') and last.get('navigation_active'));request('goal',point=point,operator_confirmed=True);wait(lambda:len(goals)>len(canceled));request('cancel');wait(lambda:not last.get('active_goal') and len(canceled)==len(goals))
 report.update(passed=True,goals=goals,cancellations=len(canceled),nodes=node.get_node_names(),velocity_publishers=node.count_publishers('/cmd_vel'),adapter_log=str(root/'adapter.log'))
 if report['velocity_publishers'] or any(n in report['nodes'] for n in ['motion_sender','motion_receiver']):raise RuntimeError('Unexpected motion chain in isolation domain')
except Exception as error:
 report.update(error=str(error),last_state=last,goals=goals,cancellations=len(canceled));raise
finally:
 child.terminate()
 try:child.wait(timeout=4)
 except subprocess.TimeoutExpired:child.kill()
 executor.shutdown(timeout_sec=2);server.destroy();node.destroy_node();rclpy.shutdown();log.close();Path(args.output).write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2))
