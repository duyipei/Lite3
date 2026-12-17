#!/usr/bin/env python3
"""ROS 2 GNSS bridge: RTK snapshot file -> /gnss/{fix,heading,status,time_reference}.

Never opens the UM982 serial port; reads only the read-only snapshot published by
the existing lite3-rtk client.
"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import String

from . import bridge_core as core


def _read_boot_id():
    try:
        with open('/proc/sys/kernel/random/boot_id', 'r') as stream:
            return stream.read().strip()
    except OSError:
        return None


class GnssBridge(Node):
    def __init__(self):
        super().__init__('gnss_bridge')
        self.declare_parameter('snapshot_path', '/run/lite3-rtk/latest.json')
        self.declare_parameter('publish_rate_hz', 1.0)
        self.declare_parameter('data_source', 'REAL_GNSS_DIAGNOSTIC_ONLY')
        self.declare_parameter('mapping_session', '')
        self.declare_parameter('georeference_eligible', False)
        self.declare_parameter('fix_topic', '/gnss/fix')
        self.declare_parameter('heading_topic', '/gnss/heading')
        self.declare_parameter('status_topic', '/gnss/status')
        self.declare_parameter('time_reference_topic', '/gnss/time_reference')
        self.declare_parameter('frame_id', 'wgs84')
        p = self.get_parameter
        self.snapshot_path = p('snapshot_path').value
        rate = float(p('publish_rate_hz').value) or 1.0
        self.data_source = p('data_source').value
        self.mapping_session = p('mapping_session').value or None
        self.georef_eligible = bool(p('georeference_eligible').value)
        self.frame_id = p('frame_id').value
        self.boot_id = _read_boot_id()
        self.fix_pub = self.create_publisher(NavSatFix, p('fix_topic').value, 10)
        self.heading_pub = self.create_publisher(String, p('heading_topic').value, 10)
        self.status_pub = self.create_publisher(String, p('status_topic').value, 10)
        self.time_pub = self.create_publisher(String, p('time_reference_topic').value, 10)
        self.timer = self.create_timer(1.0 / rate, self.tick)
        self.last_state = None
        self.get_logger().info('GNSS bridge started snapshot=%s data_source=%s' % (
            self.snapshot_path, self.data_source))

    def _load_snapshot(self):
        try:
            with open(self.snapshot_path, 'r') as stream:
                return json.load(stream)
        except (OSError, ValueError):
            return {}

    def tick(self):
        now_epoch = time.time()
        snap = self._load_snapshot()
        state = core.evaluate_snapshot(
            snap, self.boot_id, time.monotonic(), now_epoch,
            data_source=self.data_source, mapping_session=self.mapping_session,
            georeference_eligible=self.georef_eligible)
        fix_payload = core.build_fix_payload(state)
        fix_msg = NavSatFix()
        fix_msg.header.frame_id = self.frame_id
        # Use GNSS measurement time for header stamp when valid; else publish time.
        stamp_epoch = now_epoch
        if state.get('gnss_time_valid') and state.get('gnss_time'):
            try:
                from .time_sync import parse_iso_utc
                stamp_epoch = parse_iso_utc(state['gnss_time'])
            except (ValueError, TypeError):
                stamp_epoch = now_epoch
        sec = int(stamp_epoch)
        nanosec = int(round((stamp_epoch - sec) * 1e9))
        fix_msg.header.stamp.sec = sec
        fix_msg.header.stamp.nanosec = min(nanosec, 999999999)
        fix_msg.status = NavSatStatus(status=int(fix_payload['status']['status']),
                                      service=int(fix_payload['status'].get('service') or 0))
        fix_msg.latitude = float(fix_payload['latitude'])
        fix_msg.longitude = float(fix_payload['longitude'])
        fix_msg.altitude = float(fix_payload['altitude'])
        fix_msg.position_covariance = [float(v) for v in fix_payload['position_covariance']]
        fix_msg.position_covariance_type = int(fix_payload['position_covariance_type'])
        self.fix_pub.publish(fix_msg)
        heading_doc = core.build_heading_payload(state, now_epoch)
        status_doc = core.build_status_payload(state, now_epoch)
        time_doc = core.build_time_reference_payload(state, now_epoch)
        self.heading_pub.publish(String(data=json.dumps(heading_doc, ensure_ascii=False)))
        self.status_pub.publish(String(data=json.dumps(status_doc, ensure_ascii=False)))
        self.time_pub.publish(String(data=json.dumps(time_doc, ensure_ascii=False)))
        self.last_state = state


def main(args=None):
    rclpy.init(args=args)
    node = GnssBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
