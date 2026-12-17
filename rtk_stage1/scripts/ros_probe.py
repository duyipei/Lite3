#!/usr/bin/env python3
"""ROS 2 probe: subscribe to stage-1 topics, collect latest messages, dump JSON."""
import argparse
import datetime
import json
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String


def utc(epoch):
    return datetime.datetime.utcfromtimestamp(epoch).strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3] + 'Z'


def fix_to_dict(msg, recv):
    return dict(
        receive_epoch_s=recv, receive_time_utc=utc(recv),
        header_stamp_s=float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9,
        frame_id=msg.header.frame_id, status=int(msg.status.status), service=str(msg.status.service),
        latitude_deg=float(msg.latitude), longitude_deg=float(msg.longitude),
        ellipsoid_height_m=float(msg.altitude),
        position_covariance=[float(v) for v in msg.position_covariance],
        position_covariance_type=int(msg.position_covariance_type))


def odom_to_dict(msg, recv):
    return dict(
        receive_epoch_s=recv, receive_time_utc=utc(recv),
        header_stamp_s=float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9,
        frame_id=msg.header.frame_id, child_frame_id=msg.child_frame_id,
        pose=dict(position=[float(msg.pose.pose.position.x), float(msg.pose.pose.position.y),
                            float(msg.pose.pose.position.z)],
                  orientation=[float(msg.pose.pose.orientation.x), float(msg.pose.pose.orientation.y),
                               float(msg.pose.pose.orientation.z), float(msg.pose.pose.orientation.w)]))


def pose_stamped_to_dict(msg, recv):
    return dict(
        receive_epoch_s=recv, receive_time_utc=utc(recv),
        header=dict(frame_id=msg.header.frame_id,
                    stamp_s=float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9),
        position=[float(msg.pose.pose.position.x), float(msg.pose.pose.position.y),
                  float(msg.pose.pose.position.z)],
        orientation_xyzw=[float(msg.pose.pose.orientation.x), float(msg.pose.pose.orientation.y),
                          float(msg.pose.pose.orientation.z), float(msg.pose.pose.orientation.w)],
        covariance=[float(v) for v in msg.pose.covariance])


class Probe(Node):
    def __init__(self, args):
        super().__init__('rtk_stage1_probe')
        self.latest = {}
        self.counts = {}
        def handler(name):
            def cb(msg):
                recv = time.time()
                self.counts[name] = self.counts.get(name, 0) + 1
                if name == 'fix':
                    self.latest[name] = fix_to_dict(msg, recv)
                elif name == 'odometry':
                    self.latest[name] = odom_to_dict(msg, recv)
                elif name == 'initialpose':
                    self.latest.setdefault(name + '_all', []).append(pose_stamped_to_dict(msg, recv))
                    self.latest[name] = self.latest[name + '_all'][-1]
                else:
                    try:
                        self.latest[name] = dict(receive_epoch_s=recv, receive_time_utc=utc(recv),
                                                 data=json.loads(msg.data))
                    except ValueError:
                        self.latest[name] = dict(receive_epoch_s=recv, receive_time_utc=utc(recv),
                                                 raw=msg.data)
            return cb
        subs = [
            (NavSatFix, args.fix_topic, 'fix'),
            (String, args.heading_topic, 'heading'),
            (String, args.status_topic, 'status'),
            (String, args.time_topic, 'time_reference'),
            (Odometry, args.odom_topic, 'odometry'),
            (PoseWithCovarianceStamped, args.initialpose_topic, 'initialpose'),
        ]
        for msg_type, topic, name in subs:
            if topic:
                self.create_subscription(msg_type, topic, handler(name), 50)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=4.0)
    ap.add_argument('--fix-topic', default='/gnss/fix')
    ap.add_argument('--heading-topic', default='/gnss/heading')
    ap.add_argument('--status-topic', default='/gnss/status')
    ap.add_argument('--time-topic', default='/gnss/time_reference')
    ap.add_argument('--odom-topic', default='/Odometry')
    ap.add_argument('--initialpose-topic', default='')
    ap.add_argument('--out', default='')
    args = ap.parse_args()
    rclpy.init()
    node = Probe(args)
    t0 = time.time()
    try:
        while time.time() - t0 < args.duration:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        result = dict(schema_version='rtk-stage1/ros_probe/1', generated_at_utc=utc(time.time()),
                      duration_s=args.duration, counts=node.counts, latest=node.latest)
        text = json.dumps(result, indent=2, ensure_ascii=False)
        if args.out:
            with open(args.out, 'w') as stream:
                stream.write(text + '\n')
        print(text)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
