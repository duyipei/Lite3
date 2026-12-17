#!/usr/bin/env python3
"""Lightweight JSONL recorder for synchronized Faster-LIO + GNSS sessions.

Writes receive-time and header-time for every message. Raw topics are also recorded
with rosbag2 by the session script.
"""
import datetime
import json
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String


def utc_iso(epoch):
    return datetime.datetime.utcfromtimestamp(epoch).strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3] + 'Z'


class SyncRecorder(Node):
    def __init__(self):
        super().__init__('rtk_sync_recorder')
        self.declare_parameter('output_dir', '')
        self.declare_parameter('data_source', 'REAL_GNSS_DIAGNOSTIC_ONLY')
        self.declare_parameter('mapping_session', '')
        self.declare_parameter('georeference_eligible', False)
        self.declare_parameter('odom_topic', '/Odometry')
        self.declare_parameter('fix_topic', '/gnss/fix')
        self.declare_parameter('heading_topic', '/gnss/heading')
        self.declare_parameter('status_topic', '/gnss/status')
        self.declare_parameter('time_topic', '/gnss/time_reference')
        self.declare_parameter('path_topic', '/path')
        out = self.get_parameter('output_dir').value
        if not out:
            raise RuntimeError('output_dir parameter is required')
        self.out = Path(out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.data_source = self.get_parameter('data_source').value
        self.mapping_session = self.get_parameter('mapping_session').value or None
        self.georef_eligible = bool(self.get_parameter('georeference_eligible').value)
        self.files = {}
        self.counts = dict(odometry=0, fix=0, heading=0, status=0, time_reference=0, path=0)
        for name in ('odometry', 'fix', 'heading', 'status', 'time_reference', 'path'):
            self.files[name] = (self.out / (name + '.jsonl')).open('w')
        self.started_epoch = time.time()
        self.started_utc = utc_iso(self.started_epoch)
        p = self.get_parameter
        self.create_subscription(Odometry, p('odom_topic').value, self.on_odom, 50)
        self.create_subscription(NavSatFix, p('fix_topic').value, self.on_fix, 20)
        self.create_subscription(String, p('heading_topic').value, self.on_heading, 20)
        self.create_subscription(String, p('status_topic').value, self.on_status, 20)
        self.create_subscription(String, p('time_topic').value, self.on_time, 20)
        self.create_subscription(RosPath, p('path_topic').value, self.on_path, 10)
        self.get_logger().info('sync recorder writing to %s' % self.out)

    def _write(self, name, row):
        stream = self.files[name]
        stream.write(json.dumps(row, ensure_ascii=False) + '\n')
        stream.flush()
        self.counts[name] += 1

    def _tags(self):
        return {
            'data_source': self.data_source,
            'mapping_session': self.mapping_session,
            'georeference_eligible': bool(self.georef_eligible),
        }

    def on_odom(self, msg):
        now = time.time()
        row = dict(self._tags(),
                   receive_epoch_s=now, receive_time_utc=utc_iso(now),
                   header_stamp_s=float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9,
                   header_stamp_sec=int(msg.header.stamp.sec),
                   header_stamp_nanosec=int(msg.header.stamp.nanosec),
                   frame_id=msg.header.frame_id, child_frame_id=msg.child_frame_id,
                   pose=dict(
                       position=[float(msg.pose.pose.position.x), float(msg.pose.pose.position.y),
                                 float(msg.pose.pose.position.z)],
                       orientation=[float(msg.pose.pose.orientation.x), float(msg.pose.pose.orientation.y),
                                    float(msg.pose.pose.orientation.z), float(msg.pose.pose.orientation.w)],
                   ))
        self._write('odometry', row)

    def on_fix(self, msg):
        now = time.time()
        row = dict(self._tags(),
                   receive_epoch_s=now, receive_time_utc=utc_iso(now),
                   header_stamp_s=float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9,
                   frame_id=msg.header.frame_id,
                   status=int(msg.status.status), service=str(msg.status.service),
                   latitude_deg=float(msg.latitude), longitude_deg=float(msg.longitude),
                   ellipsoid_height_m=float(msg.altitude),
                   position_covariance=[float(v) for v in msg.position_covariance],
                   position_covariance_type=int(msg.position_covariance_type))
        self._write('fix', row)

    def _on_json(self, name, msg):
        now = time.time()
        try:
            data = json.loads(msg.data)
        except ValueError:
            data = {'raw': msg.data}
        self._write(name, dict(self._tags(), receive_epoch_s=now,
                               receive_time_utc=utc_iso(now), data=data))

    def on_heading(self, msg):
        self._on_json('heading', msg)

    def on_status(self, msg):
        self._on_json('status', msg)

    def on_time(self, msg):
        self._on_json('time_reference', msg)

    def on_path(self, msg):
        now = time.time()
        poses = list(msg.poses)
        last = None
        if poses:
            last_pose = poses[-1].pose
            last = dict(position=[float(last_pose.position.x), float(last_pose.position.y),
                                  float(last_pose.position.z)],
                        orientation=[float(last_pose.orientation.x), float(last_pose.orientation.y),
                                     float(last_pose.orientation.z), float(last_pose.orientation.w)])
        row = dict(self._tags(), receive_epoch_s=now, receive_time_utc=utc_iso(now),
                   frame_id=msg.header.frame_id, pose_count=len(poses), last_pose=last)
        self._write('path', row)

    def close(self):
        summary = dict(self._tags(), started_utc=self.started_utc,
                       ended_utc=utc_iso(time.time()),
                       output_dir=str(self.out), counts=dict(self.counts))
        for stream in self.files.values():
            try:
                stream.close()
            except Exception:
                pass
        with (self.out / 'recorder_summary.json').open('w') as stream:
            json.dump(summary, stream, indent=2)
        return summary


def main(args=None):
    rclpy.init(args=args)
    node = SyncRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        summary = node.close()
        node.get_logger().info('recorder summary: ' + json.dumps(summary))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
