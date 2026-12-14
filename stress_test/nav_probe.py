"""Only isolated ComputePathToPose, never NavigateToPose or controller goals."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import time

import numpy as np
import yaml
from stress_test.core import write_json
from stress_test.factory_launch import isolated_environment


def test_endpoints(case):
    """Use a verified clear rectangle inside tile zero: same goal at every scale.

    Tests map-index/planner capacity, not increasing route difficulty or realism.
    """
    spec=json.loads((case/'TEST_ONLY.json').read_text());source=spec['source']
    meta=yaml.safe_load((case/'map.yaml').read_text());resolution=float(meta['resolution'])
    # Read only tile zero, not an 85-million-cell enlarged image as float64.
    image_path=case/'map.pgm'
    with image_path.open('rb') as stream:
        if stream.readline().strip()!=b'P5':raise ValueError('Expected generated binary PGM')
        width,height=map(int,stream.readline().split())
        if stream.readline().strip()!=b'255':raise ValueError('Expected 8-bit PGM')
        offset=stream.tell()
    image=np.memmap(image_path,mode='r',dtype=np.uint8,offset=offset,shape=(height,width))
    pixels=np.array(image[:source['height'],:source['width']],copy=True)
    probability=pixels/255.
    if not meta.get('negate',0):probability=1-probability
    free=probability<float(meta['free_thresh']);margin=max(2,int(math.ceil(.5/resolution)))
    distance=max(3,int(math.ceil(1./resolution)));point=None
    for row in range(margin,free.shape[0]-margin,max(1,margin)):
        for col in range(margin,free.shape[1]-margin-distance,max(1,margin)):
            if free[row-margin:row+margin+1,col-margin:col+distance+margin+1].all():point=(col,row);break
        if point:break
    if point is None:raise ValueError('No known-clear planner test rectangle; no arbitrary goal generated')
    yaw=float(meta['origin'][2]);x0,y0=meta['origin'][:2]
    def world(col,row):
        x=(col+.5)*resolution;y=(free.shape[0]-row-.5)*resolution
        return [x0+x*math.cos(yaw)-y*math.sin(yaw),y0+x*math.sin(yaw)+y*math.cos(yaw)]
    return world(*point),world(point[0]+distance,point[1])


def main():
    isolated_environment()
    parser=argparse.ArgumentParser();parser.add_argument('--case',required=True);parser.add_argument('--output',required=True)
    parser.add_argument('--seconds',type=float,default=600);args=parser.parse_args()
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from nav2_msgs.action import ComputePathToPose
    from geometry_msgs.msg import PoseStamped,TransformStamped
    from tf2_ros import StaticTransformBroadcaster
    from sensor_msgs.msg import PointCloud2
    from hdl_localization.msg import ScanMatchingStatus
    case=Path(args.case);output=Path(args.output);output.mkdir(exist_ok=True,parents=True)
    from rclpy.parameter import Parameter
    replay=os.environ.get('LITE3_STRESS_REPLAY')=='1'
    start,goal=test_endpoints(case);rclpy.init();node=rclpy.create_node('lite3_stress_readonly_planner_probe',
        parameter_overrides=[Parameter('use_sim_time',value=replay)])
    result=dict(test_only=True,ros_domain_id=int(os.environ['ROS_DOMAIN_ID']),motion_commands_sent=False,
                planning_scope='ComputePathToPose on a known-clear 1m route in original tile; not autonomous navigation',
                tf_source='isolated static test pose; does not confirm NDT initialization',attempts=[],ndt_status_samples=0,
                ndt_converged_samples=0,globalmap_received=False,globalmap_points=None,start=start,goal=goal)
    for topic in ('/cmd_vel','/cmd_vel_corrected','/lite3_stress/cmd_vel'):
        if any(i.node_name in ('motion_sender','jetson2motion') for i in node.get_subscriptions_info_by_topic(topic)):
            raise RuntimeError('Motion bridge found in isolated domain; test refused')
    broadcaster=StaticTransformBroadcaster(node)
    if not replay:
        transforms=[]
        for parent,child,xy in [('map','odom',[0.,0.]),('odom','base_link',start)]:
            tf=TransformStamped();tf.header.frame_id=parent;tf.child_frame_id=child;tf.header.stamp=node.get_clock().now().to_msg()
            tf.transform.translation.x=xy[0];tf.transform.translation.y=xy[1];tf.transform.rotation.w=1.;transforms.append(tf)
        broadcaster.sendTransform(transforms)
    else:result['tf_source']='recorded TF / original NDT; no synthetic TF'
    def matching(message):
        result['ndt_status_samples']+=1;result['ndt_converged_samples']+=bool(message.has_converged)
    def map_seen(message):result.update(globalmap_received=True,globalmap_points=message.width*message.height)
    node.create_subscription(ScanMatchingStatus,'/status',matching,qos_profile_sensor_data)
    node.create_subscription(PointCloud2,'/globalmap',map_seen,qos_profile_sensor_data)
    client=ActionClient(node,ComputePathToPose,'/compute_path_to_pose');alive=[True]
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:alive.__setitem__(0,False))
    began=time.monotonic();last=-1e9;future=None;requested=None;phase='idle';last_save=0
    try:
        while rclpy.ok() and alive[0] and time.monotonic()-began<args.seconds:
            now=time.monotonic();rclpy.spin_once(node,timeout_sec=.05)
            if future and future.done():
                try:
                    if phase=='accept':
                        handle=future.result()
                        if not handle.accepted:
                            result['attempts'].append(dict(status='rejected',seconds=now-requested));future=None
                        else:future=handle.get_result_async();phase='result'
                    else:
                        response=future.result();poses=response.result.path.poses
                        result['attempts'].append(dict(status='succeeded' if response.status==4 and len(poses)>1 else 'failed',
                            action_status=response.status,path_points=len(poses),seconds=now-requested));future=None
                except Exception as error:
                    result['attempts'].append(dict(status='exception',reason=str(error),seconds=now-requested));future=None
            if future and now-requested>15:
                result['attempts'].append(dict(status='timeout',seconds=now-requested));break
            if future is None and now-last>=5 and client.server_is_ready():
                command=ComputePathToPose.Goal();command.use_start=True
                for name,xy in [('start',start),('goal',goal)]:
                    pose=PoseStamped();pose.header.frame_id='map';pose.header.stamp=node.get_clock().now().to_msg()
                    pose.pose.position.x=xy[0];pose.pose.position.y=xy[1];pose.pose.orientation.w=1.;setattr(command,name,pose)
                config_path=Path(os.environ.get('LITE3_STRESS_FACTORY','/home/ysc/lite_cog_ros2'))/'nav/src/dr_nav2/config/lite_nav2.yaml'
                config=yaml.safe_load(config_path.read_text());plugins=config.get('planner_server',{}).get('ros__parameters',{}).get('planner_plugins',[])
                command.planner_id=str(plugins[0]) if plugins else ''
                requested=last=now;future=client.send_goal_async(command);phase='accept'
            if now-last_save>1:
                result['elapsed']=now-began;write_json(output/'nav_progress.json',result);last_save=now
    finally:
        result['ndt_matching_check']='observed' if result['ndt_status_samples'] else 'not_exercised_no_scan_replay'
        write_json(output/'nav_result.json',result);client.destroy();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
