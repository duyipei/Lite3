#!/usr/bin/env python3
"""RTK auto initial-pose node.

Production: publishes PoseWithCovarianceStamped to the factory /initialpose only when
the map georeference is VALID (real outdoor mapping session, confirmed extrinsics,
valid time sync, PCD sha256 match). Refuses otherwise.

Isolated test mode: requires simulation-only georeference and a non-production topic;
refuses to run with topic '/initialpose'.
"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

from . import extrinsics as ext_mod
from . import georeference as geo_mod
from . import initial_pose as init_mod
from .bridge_core import utc_now_iso


class RtkPoseInitializer(Node):
    def __init__(self):
        super().__init__('rtk_pose_initializer')
        self.declare_parameter('map_id', '')
        self.declare_parameter('georeference_file', '')
        self.declare_parameter('extrinsics_file', '')
        self.declare_parameter('pcd_file', '')
        self.declare_parameter('test_mode', False)
        self.declare_parameter('allow_simulation_test', False)
        self.declare_parameter('initialpose_topic', '/initialpose')
        self.declare_parameter('status_topic', '/rtk_stage1/initializer_status')
        self.declare_parameter('fix_topic', '/gnss/fix')
        self.declare_parameter('heading_topic', '/gnss/heading')
        self.declare_parameter('gnss_status_topic', '/gnss/status')
        self.declare_parameter('scan_status_topic', '/status')
        self.declare_parameter('required_consecutive_fixes', 3)
        self.declare_parameter('max_fix_age_s', 5.0)
        self.declare_parameter('max_heading_age_s', 5.0)
        self.declare_parameter('heading_mode', 'relaxed')  # relaxed | strict | fallback
        self.declare_parameter('heading_max_std_deg', 30.0)
        self.declare_parameter('heading_min_baseline_m', 0.05)
        self.declare_parameter('heading_solution_types', 'NARROW_INT,NARROW_FLOAT')
        self.declare_parameter('strict_heading_max_std_deg', 5.0)
        self.declare_parameter('strict_heading_min_baseline_m', 0.2)
        self.declare_parameter('strict_heading_solution_types', 'NARROW_INT')
        self.declare_parameter('heading_smooth_samples', 5)
        self.declare_parameter('allow_assumed_extrinsics', True)
        self.declare_parameter('assumed_antenna_uncertainty_m', 0.5)
        self.declare_parameter('fallback_map_yaw_deg', '')
        self.declare_parameter('fallback_yaw_uncertainty_deg', 45.0)
        self.declare_parameter('level_uncertainty_deg', 5.0)
        self.declare_parameter('publish_once', True)
        self.declare_parameter('confirm_ndt', True)
        p = self.get_parameter
        self.map_id = p('map_id').value
        self.georef_file = p('georeference_file').value
        self.extrinsics_file = p('extrinsics_file').value
        self.pcd_file = p('pcd_file').value
        self.test_mode = bool(p('test_mode').value)
        self.allow_simulation_test = bool(p('allow_simulation_test').value)
        self.initialpose_topic = p('initialpose_topic').value
        self.scan_status_topic = p('scan_status_topic').value
        self.required_consecutive = int(p('required_consecutive_fixes').value)
        self.max_fix_age = float(p('max_fix_age_s').value)
        self.max_heading_age = float(p('max_heading_age_s').value)
        self.publish_once = bool(p('publish_once').value)
        self.confirm_ndt = bool(p('confirm_ndt').value)
        fallback_yaw_raw = p('fallback_map_yaw_deg').value
        try:
            fallback_yaw = float(fallback_yaw_raw) if str(fallback_yaw_raw).strip() != '' else None
        except (TypeError, ValueError):
            fallback_yaw = None
        self.allow_assumed_extrinsics = bool(p('allow_assumed_extrinsics').value)
        self.heading_smooth_samples = max(1, int(p('heading_smooth_samples').value))
        self.config = dict(
            require_fix_type='RTK_FIXED',
            heading_mode=str(p('heading_mode').value),
            heading_max_std_deg=float(p('heading_max_std_deg').value),
            heading_min_baseline_m=float(p('heading_min_baseline_m').value),
            heading_allowed_solution_types=[s.strip() for s in str(p('heading_solution_types').value).split(',') if s.strip()],
            strict_heading_max_std_deg=float(p('strict_heading_max_std_deg').value),
            strict_heading_min_baseline_m=float(p('strict_heading_min_baseline_m').value),
            strict_heading_allowed_solution_types=[s.strip() for s in str(p('strict_heading_solution_types').value).split(',') if s.strip()],
            allow_assumed_extrinsics=self.allow_assumed_extrinsics,
            assumed_antenna_uncertainty_m=float(p('assumed_antenna_uncertainty_m').value),
            fallback_map_yaw_deg=fallback_yaw,
            fallback_yaw_uncertainty_deg=float(p('fallback_yaw_uncertainty_deg').value),
            level_uncertainty_deg=float(p('level_uncertainty_deg').value),
            max_fix_age_s=self.max_fix_age,
        )
        self.status_pub = self.create_publisher(String, p('status_topic').value, 10)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, self.initialpose_topic, 10)
        self.fix = None
        self.fix_key = None
        self.last_counted_fix_key = None
        self.fix_receive_time = None
        self.heading = None
        self.heading_receive_time = None
        self.heading_history = []
        self.gnss_time = None
        self.gnss_status_data = None
        self.gnss_status_receive_time = None
        self.consecutive = 0
        self.published = False
        self.state = 'INIT'
        self.refusal_reasons = []
        self.last_status_key = None
        self.last_status_publish_time = 0.0
        self.pose_extra = {}
        self.ndf_confirmed = False
        self._setup_static_checks()
        self.create_subscription(NavSatFix, p('fix_topic').value, self.on_fix, 10)
        self.create_subscription(String, p('heading_topic').value, self.on_heading, 10)
        self.create_subscription(String, p('gnss_status_topic').value, self.on_gnss_status, 10)
        if self.confirm_ndt and self.scan_status_topic:
            try:
                from hdl_localization.msg import ScanMatchingStatus  # noqa: F401
                self._scan_msg_type = ScanMatchingStatus
                self.create_subscription(ScanMatchingStatus, self.scan_status_topic, self.on_scan_status, 10)
            except Exception:
                self._scan_msg_type = None
        self.timer = self.create_timer(0.5, self.tick)
        self.publish_status(force=True)

    def _setup_static_checks(self):
        self.config_error = None
        self.georef_doc = None
        self.extrinsics_doc = None
        if self.test_mode:
            if not self.allow_simulation_test:
                self.config_error = ['test_mode_requires_allow_simulation_test']
            if self.initialpose_topic == '/initialpose':
                self.config_error = (self.config_error or []) + ['test_mode_must_not_use_production_initialpose_topic']
        else:
            if self.allow_simulation_test:
                self.config_error = ['allow_simulation_test_requires_test_mode']
        if self.config_error:
            self._set_state('REFUSED_CONFIG', self.config_error)
            return
        try:
            if not self.georef_file:
                raise ValueError('georeference_file not set')
            self.georef_doc = geo_mod.load_georeference(self.georef_file)
        except Exception as exc:
            self._set_state('REFUSED_GEOREFERENCE', ['georeference_load_failed:' + str(exc)])
            return
        try:
            if not self.extrinsics_file:
                raise ValueError('extrinsics_file not set')
            self.extrinsics_doc = ext_mod.load_extrinsics(self.extrinsics_file)
        except Exception as exc:
            self._set_state('REFUSED_EXTRINSICS', ['extrinsics_load_failed:' + str(exc)])
            return
        if self.map_id and self.georef_doc.get('map_id') != self.map_id:
            self._set_state('REFUSED_GEOREFERENCE', ['map_id_mismatch'])
            return
        pcd_path = self.pcd_file or (self.georef_doc.get('pcd') or {}).get('path')
        if self.test_mode:
            ok, reasons = geo_mod.validate_georeference(
                self.georef_doc, pcd_path=(self.pcd_file or None),
                extrinsics_doc=self.extrinsics_doc, require_real=False,
                allow_simulation_test=self.allow_simulation_test,
                allow_assumed_extrinsics=self.allow_assumed_extrinsics)
        else:
            ok, reasons = geo_mod.validate_georeference(
                self.georef_doc, pcd_path=pcd_path,
                extrinsics_doc=self.extrinsics_doc, require_real=True,
                allow_simulation_test=False,
                allow_assumed_extrinsics=self.allow_assumed_extrinsics)
        if not ok:
            self._set_state('REFUSED_GEOREFERENCE', reasons)
            return
        self.pcd_path = pcd_path
        self._set_state('WAITING_FOR_RTK', [])

    def _set_state(self, state, reasons=None):
        self.state = state
        self.refusal_reasons = list(reasons or [])

    def publish_status(self, force=False, extra=None):
        now = time.time()
        doc = {
            'schema_version': 'rtk-stage1/initializer_status/1',
            'published_at': utc_now_iso(now),
            'node': 'rtk_pose_initializer',
            'map_id': self.map_id,
            'test_mode': self.test_mode,
            'simulation_test': self.allow_simulation_test,
            'initialpose_topic': self.initialpose_topic,
            'state': self.state,
            'reasons': self.refusal_reasons,
            'consecutive_valid_fixes': self.consecutive,
            'required_consecutive_fixes': self.required_consecutive,
            'pose_published': self.published,
            'ndt_confirmed': self.ndf_confirmed,
        }
        if self.pose_extra:
            doc.update(self.pose_extra)
        if extra:
            doc.update(extra)
        key = json.dumps(doc, sort_keys=True)
        changed = (key != self.last_status_key)
        if not force and not changed and (now - self.last_status_publish_time) < 1.5:
            return
        self.last_status_key = key
        self.last_status_publish_time = now
        self.status_pub.publish(String(data=json.dumps(doc, ensure_ascii=False)))
        if force or changed:
            # rclpy Foxy forbids switching severity on the same logger, so always use info.
            self.get_logger().info('initializer state=%s reasons=%s published=%s' % (
                self.state, self.refusal_reasons, self.published))

    def on_fix(self, msg):
        finite = (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)
                  and math.isfinite(msg.altitude))
        valid = (msg.status.status >= 0) and finite
        cov = None
        if msg.position_covariance_type != 0 and len(msg.position_covariance) == 9:
            cov = [float(v) for v in msg.position_covariance]
        key = (float(msg.header.stamp.sec), int(msg.header.stamp.nanosec),
               int(msg.status.status), str(msg.status.service),
               round(float(msg.latitude), 8) if math.isfinite(msg.latitude) else None,
               round(float(msg.longitude), 8) if math.isfinite(msg.longitude) else None)
        self.fix_key = key
        self.fix = dict(
            position_valid=bool(valid),
            navsat_status=int(msg.status.status),
            navsat_service=int(msg.status.service),
            latitude_deg=(float(msg.latitude) if valid else None),
            longitude_deg=(float(msg.longitude) if valid else None),
            ellipsoid_height_m=(float(msg.altitude) if valid else None),
            position_covariance=cov,
            header_stamp_s=float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9,
        )
        self.fix_receive_time = time.time()

    def on_heading(self, msg):
        try:
            doc = json.loads(msg.data)
        except ValueError:
            return
        self.heading = doc
        self.heading_receive_time = time.time()
        try:
            hval = float(doc.get('heading_deg'))
            if doc.get('valid') and math.isfinite(hval):
                self.heading_history.append((self.heading_receive_time, hval))
                self.heading_history = [(t, v) for t, v in self.heading_history
                                        if self.heading_receive_time - t <= 30.0][-self.heading_smooth_samples:]
        except (TypeError, ValueError):
            pass

    def on_gnss_status(self, msg):
        try:
            doc = json.loads(msg.data)
        except ValueError:
            return
        self.gnss_time = doc.get('gnss_time')
        self.gnss_status_data = doc
        self.gnss_status_receive_time = time.time()

    def on_scan_status(self, msg):
        if self.published and self.confirm_ndt and bool(getattr(msg, 'has_converged', False)):
            if not self.ndf_confirmed:
                self.ndf_confirmed = True
                self._set_state('NDT_CONFIRMED', [])
                self.publish_status(force=True, extra={
                    'matching_error': float(getattr(msg, 'matching_error', float('nan'))),
                    'inlier_fraction': float(getattr(msg, 'inlier_fraction', float('nan'))),
                })

    def tick(self):
        if self.state in ('REFUSED_CONFIG', 'REFUSED_GEOREFERENCE', 'REFUSED_EXTRINSICS'):
            self.publish_status()
            return
        if self.published and (self.publish_once or self.state == 'NDT_CONFIRMED'):
            self.publish_status()
            return
        now = time.time()
        if self.fix is None or self.heading is None:
            self.consecutive = 0
            self._set_state('WAITING_FOR_RTK', ['waiting_for_gnss_messages'])
            self.publish_status()
            return
        if self.fix_receive_time is None or now - self.fix_receive_time > self.max_fix_age:
            self.consecutive = 0
            self._set_state('REFUSED_FIX', ['fix_message_stale'])
            self.publish_status()
            return
        if self.heading_receive_time is None or now - self.heading_receive_time > self.max_heading_age:
            self.consecutive = 0
            self._set_state('REFUSED_HEADING', ['heading_message_stale'])
            self.publish_status()
            return
        fix = dict(self.fix)
        if self.gnss_status_data is None or self.gnss_status_receive_time is None or \
                (now - self.gnss_status_receive_time) > self.max_fix_age:
            self.consecutive = 0
            self._set_state('REFUSED_FIX', ['gnss_status_missing_or_stale'])
            self.publish_status()
            return
        # Exact RTK fix_type/quality comes from /gnss/status JSON (NavSatFix service is a bitmask).
        fix['position_valid'] = bool(fix.get('position_valid') and self.gnss_status_data.get('position_valid'))
        fix['fix_type'] = self.gnss_status_data.get('fix_type') or 'NO_FIX'
        fix['gga_quality'] = self.gnss_status_data.get('gga_quality')
        if self.gnss_time:
            fix['gnss_time'] = self.gnss_time
        heading_eff = dict(self.heading)
        if self.heading_smooth_samples > 1 and len(self.heading_history) > 1:
            # circular mean of recent valid heading samples (static/near-static noise reduction)
            import math as _math
            vals = [v for _, v in self.heading_history[-self.heading_smooth_samples:]]
            sx = sum(_math.sin(_math.radians(v)) for v in vals)
            cx = sum(_math.cos(_math.radians(v)) for v in vals)
            if _math.hypot(sx, cx) > 1e-9:
                heading_eff['heading_deg'] = _math.degrees(_math.atan2(sx, cx)) % 360.0
                heading_eff['heading_smoothed'] = True
                heading_eff['heading_smooth_samples_used'] = len(vals)
        result = init_mod.compute_initial_pose(
            fix, heading_eff, self.georef_doc, self.extrinsics_doc,
            config=self.config, pcd_path=self.pcd_path,
            allow_simulation_test=self.test_mode)
        if result.get('status') != 'POSE_READY':
            self.consecutive = 0
            self.last_counted_fix_key = None
            stage = str(result.get('stage', 'unknown')).upper()
            self._set_state('REFUSED_' + stage, result.get('reasons', []))
            self.publish_status()
            return
        if self.fix_key != self.last_counted_fix_key:
            self.last_counted_fix_key = self.fix_key
            self.consecutive += 1
        if self.consecutive < max(1, self.required_consecutive):
            self._set_state('WAITING_STABLE_FIX', [])
            self.publish_status()
            return
        # Publish PoseWithCovarianceStamped
        stamp = now
        if self.gnss_time:
            from .time_sync import parse_iso_utc
            try:
                stamp = parse_iso_utc(self.gnss_time)
            except (ValueError, TypeError):
                stamp = now
        payload = init_mod.pose_with_covariance_stamped(result, stamp, frame_id='map')
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = payload['header']['frame_id']
        msg.header.stamp.sec = int(payload['header']['stamp']['sec'])
        msg.header.stamp.nanosec = int(payload['header']['stamp']['nanosec'])
        p = payload['pose']['pose']['position']
        q = payload['pose']['pose']['orientation']
        msg.pose.pose.position.x = float(p['x'])
        msg.pose.pose.position.y = float(p['y'])
        msg.pose.pose.position.z = float(p['z'])
        msg.pose.pose.orientation.x = float(q['x'])
        msg.pose.pose.orientation.y = float(q['y'])
        msg.pose.pose.orientation.z = float(q['z'])
        msg.pose.pose.orientation.w = float(q['w'])
        msg.pose.covariance = [float(v) for v in payload['pose']['covariance']]
        self.initialpose_pub.publish(msg)
        self.published = True
        self._set_state('POSE_PUBLISHED', [])
        diag = result.get('diagnostics') or {}
        self.pose_extra = {
            'pose_ready': True,
            'georeference_status': self.georef_doc.get('status'),
            'pose_stamp_s': stamp,
            'yaw_source': diag.get('yaw_source'),
            'heading_mode': diag.get('heading_mode'),
            'extrinsics_status': diag.get('extrinsics_status'),
            'extrinsics_assumed_zero': diag.get('extrinsics_assumed_zero'),
            'warnings': result.get('warnings', []),
            'assumptions': result.get('assumptions', []),
        }
        self.publish_status(force=True, extra=self.pose_extra)
        self.get_logger().info('published initial pose on %s (map_id=%s)' % (
            self.initialpose_topic, self.map_id))


def main(args=None):
    rclpy.init(args=args)
    node = RtkPoseInitializer()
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
