"""Jetson/Foxy test: ONLY domain 96 + /lite3_test/manual_cmd_vel, never /cmd_vel."""
import json
import os
from pathlib import Path
import select
import subprocess
import sys
import time
import uuid

assert os.environ.get('ROS_DOMAIN_ID')=='96','Must run in test domain 96'
import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data


def main():
    root=Path(sys.argv[1]);output=Path(sys.argv[2]);rclpy.init();node=rclpy.create_node('manual_guard_test_receiver')
    rows=[];topic='/lite3_test/manual_guard_regression_cmd_vel'
    sub=node.create_subscription(Twist,topic,lambda m:rows.append(dict(t=time.monotonic(),x=m.linear.x,yaw=m.angular.z)),qos_profile_sensor_data)
    results=[]
    try:
        for case in ['input_eof','heartbeat_timeout']:
            env=dict(os.environ,LITE3_MANUAL_TEST_TOPIC=topic,LITE3_MANUAL_TEST_LOCK='/tmp/lite3_manual_test_'+uuid.uuid4().hex+'.lock')
            p=subprocess.Popen([sys.executable,str(root/'console_manual.py'),'--guard'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,env=env)
            deadline=time.monotonic()+15
            while not select.select([p.stdout],[],[],.1)[0]:
                rclpy.spin_once(node,timeout_sec=0)
                if time.monotonic()>deadline:raise RuntimeError('guardian startup timeout')
            ready=json.loads(p.stdout.readline());assert ready['event']=='ready'
            start=time.monotonic();last=-1.;first=len(rows)
            while time.monotonic()-start<1.6:
                now=time.monotonic()
                if now-last>.1:
                    p.stdin.write((json.dumps(dict(op='drive',x=.15,yaw=.3,deadline=now+.35))+'\n').encode());p.stdin.flush();last=now
                rclpy.spin_once(node,timeout_sec=.02)
            stop_time=time.monotonic()
            if case=='input_eof':p.stdin.close()
            while time.monotonic()-stop_time<2:
                rclpy.spin_once(node,timeout_sec=.02)
                if p.poll() is not None and time.monotonic()-stop_time>.8:break
            segment=rows[first:];nonzero=[r for r in segment if r['x'] or r['yaw']]
            zeros=[r for r in segment if r['t']>=stop_time and r['x']==r['yaw']==0]
            assert nonzero and zeros and p.poll()==0,(case,p.poll(),len(nonzero),len(zeros))
            exit_event=json.loads(p.stdout.readline())
            expected='控制连接断开，已归零' if case=='input_eof' else '手动心跳超时，已归零'
            assert exit_event['reason']==expected,(case,exit_event)
            assert segment[-1]['x']==segment[-1]['yaw']==0
            delay=zeros[0]['t']-stop_time
            results.append(dict(case=case,passed=True,nonzero_samples=len(nonzero),zero_samples=len(zeros),zero_delay_seconds=delay,exit_reason=exit_event['reason']))
            if not p.stdin.closed:p.stdin.close()
            p.stdout.close();p.stderr.close()
        # Real SIGKILL of the TEST guardian; the parent must provide zero-only
        # fallback while retaining the takeover interlock until the tail ends.
        import signal
        sys.path.insert(0,str(root))
        from console_manual import ManualSupervisor
        os.environ['LITE3_MANUAL_TEST_TOPIC']=topic
        os.environ['LITE3_MANUAL_TEST_LOCK']='/tmp/lite3_manual_test_'+uuid.uuid4().hex+'.lock'
        zero_pub=node.create_publisher(Twist,topic,qos_profile_sensor_data)
        supervisor=ManualSupervisor(emergency_zero=lambda:zero_pub.publish(Twist()))
        supervisor.start();first=len(rows);started=time.monotonic();seq=0;last=-1.;nonce=None
        while time.monotonic()-started<15:
            event=supervisor.poll()
            if event and event.get('phase')=='armed':nonce=event['manual_token']
            if nonce and time.monotonic()-last>.1:
                seq+=1;supervisor.drive(dict(arm_id=supervisor.arm_id,manual_token=nonce,sequence=seq,x=.15,yaw=.3));last=time.monotonic()
            rclpy.spin_once(node,timeout_sec=.02)
            if any(r['x'] for r in rows[first:]) and time.monotonic()-started>2:break
        assert supervisor.child and supervisor.phase=='armed'
        stop_time=time.monotonic();os.kill(supervisor.child.pid,signal.SIGKILL)
        while time.monotonic()-stop_time<2:
            supervisor.poll();rclpy.spin_once(node,timeout_sec=.02)
            if not supervisor.busy and time.monotonic()-stop_time>.8:break
        zeros=[r for r in rows[first:] if r['t']>=stop_time and r['x']==r['yaw']==0]
        assert zeros and not supervisor.busy
        results.append(dict(case='guardian_SIGKILL_parent_zero_fallback',passed=True,zero_samples=len(zeros),zero_delay_seconds=zeros[0]['t']-stop_time))
        supervisor.close();node.destroy_publisher(zero_pub)
        result=dict(test_only=True,ros_domain_id=96,topic=topic,physical_commands_sent=False,cases=results)
        output.parent.mkdir(parents=True,exist_ok=True);output.write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
