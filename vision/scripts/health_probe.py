#!/usr/bin/env python3
"""Read-only sensor/vision/TF monitor. Never starts nodes, services or motion."""
import argparse
import json
from pathlib import Path
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2, Imu, CompressedImage
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seconds',type=float,default=20)
    p.add_argument('--output',required=True)
    p.add_argument('--topics',nargs='+',help='Limit subscriptions to investigate observer overhead')
    a=p.parse_args();rclpy.init();node=rclpy.create_node('patrol_vision_readonly_health_probe')
    start=time.monotonic();states={};latest={};subscriptions=[];tf_delays=[];tf_other=0;velocities=[]
    def callback(topic,message):
        nonlocal tf_other
        now=time.monotonic()
        value=states.setdefault(topic,dict(count=0,first=now,last=now,max_gap=0))
        if value['count']:value['max_gap']=max(value['max_gap'],now-value['last'])
        value['count']+=1;value['last']=now
        if isinstance(message,String):
            try:latest[topic]=json.loads(message.data)
            except ValueError:latest[topic]=message.data[:300]
        if isinstance(message,TFMessage):
            wall=time.time()
            for transform in message.transforms:
                stamp=transform.header.stamp.sec+transform.header.stamp.nanosec/1e9
                delay=wall-stamp
                if abs(delay)<3600:
                    if len(tf_delays)<100000:tf_delays.append(delay)
                else:tf_other+=1
        if isinstance(message,Odometry):
            v=message.twist.twist
            if len(velocities)<100000:velocities.append([v.linear.x,v.linear.y,v.angular.z])
    topics=[('/camera/color/image_raw',Image),('/camera/depth/image_rect_raw',Image),
        ('/camera/depth/color/points',PointCloud2),('/rslidar_points',PointCloud2),('/imu/data',Imu),
        ('/tf',TFMessage),('/leg_odom2',Odometry),('/patrol/vision/detections',String),
        ('/patrol/vision/status',String),('/patrol/vision/image_annotated/compressed',CompressedImage)]
    if a.topics:
        unknown=set(a.topics)-{t for t,_ in topics}
        if unknown:p.error('Unknown probe topics: '+', '.join(sorted(unknown)))
        topics=[item for item in topics if item[0] in a.topics]
    before_nodes=node.get_node_names()
    try:
        for topic,kind in topics:
            subscriptions.append(node.create_subscription(kind,topic,lambda m,t=topic:callback(t,m),qos_profile_sensor_data))
        while time.monotonic()-start<a.seconds:rclpy.spin_once(node,timeout_sec=.05)
        duration=time.monotonic()-start
        result=dict(duration_seconds=duration,nodes_before=before_nodes,nodes_after=node.get_node_names(),topics={},latest=latest,
            tf_system_clock_delay_mean_seconds=sum(tf_delays)/len(tf_delays) if tf_delays else None,
            tf_system_clock_delay_max_seconds=max(tf_delays) if tf_delays else None,
            tf_other_clock_samples=tf_other,leg_odom2_max_absolute_twist=[max(abs(v[i]) for v in velocities) for i in range(3)] if velocities else None,
            navigation_test='read-only stationary telemetry; no navigation task or motion command')
        for topic,kind in topics:
            value=states.get(topic,dict(count=0))
            span=value.get('last',0)-value.get('first',0)
            result['topics'][topic]=dict(count=value['count'],hz=(value['count']-1)/span if span>0 else 0,
                max_gap_seconds=value.get('max_gap'),publishers=node.count_publishers(topic))
        Path(a.output).write_text(json.dumps(result,indent=2,allow_nan=False));print(json.dumps(result,allow_nan=False))
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
