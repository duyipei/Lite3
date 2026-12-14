"""Read-only navigation/video/resource observation, including production domain.

No publishers, actions, lifecycle transitions, initial poses or motion commands.
"""
import argparse
import json
from pathlib import Path
import signal
import time

from stress_test.core import Resources


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--seconds',type=float,default=600);args=parser.parse_args()
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from action_msgs.msg import GoalStatusArray
    from hdl_localization.msg import ScanMatchingStatus
    rclpy.init();node=rclpy.create_node('lite3_stress_passive_observer')
    goals={};ndt={'samples':0,'converged':0,'last_seen':None}
    def status(message):
        for entry in message.status_list:goals[bytes(entry.goal_info.goal_id.uuid).hex()]=entry.status
    def matching(message):
        ndt['samples']+=1;ndt['converged']+=bool(message.has_converged);ndt['last_seen']=time.monotonic()
    node.create_subscription(GoalStatusArray,'/navigate_to_pose/_action/status',status,qos_profile_sensor_data)
    node.create_subscription(ScanMatchingStatus,'/status',matching,qos_profile_sensor_data)
    alive=[True]
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:alive.__setitem__(0,False))
    sampler=Resources();start=time.monotonic();last=-1e9
    try:
        while rclpy.ok() and alive[0] and time.monotonic()-start<args.seconds:
            rclpy.spin_once(node,timeout_sec=.05);now=time.monotonic()
            if now-last<1:continue
            row=sampler.sample();row.update(test_only=True,production_observer=True,ndt=dict(ndt),
                navigation_goals={'succeeded':sum(v==4 for v in goals.values()),'canceled':sum(v==5 for v in goals.values()),'aborted':sum(v==6 for v in goals.values()),'observed':len(goals)})
            try:
                runtime=json.loads(Path('/home/ysc/lite3_vision/results/runtime.json').read_text())
                state=Path(runtime['run_dir'])/'status.json';value=json.loads(state.read_text())
                row['vision']={k:value.get(k) for k in ('state','run_id','camera_input_fps','camera_receive_fps','inference_fps','output_fps')}
                row['vision']['status_file_age_seconds']=max(0,time.time()-state.stat().st_mtime)
            except (OSError,KeyError,ValueError):row['vision']=None
            print(json.dumps(row,allow_nan=False),flush=True);last=now
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
