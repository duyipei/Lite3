#!/usr/bin/env python3
"""Isolated ROS 2 E2E test for rtk_pose_initializer (SIMULATION_ONLY, ROS_DOMAIN_ID=97).

Must be run with ROS 2 environment sourced and an isolated domain. Never uses the
production /initialpose topic or real navigation.
"""
import argparse
import copy
import datetime
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PKG = ROOT / 'rtk_stage1_ws' / 'src' / 'rtk_stage1'
if PKG.is_dir() and str(PKG) not in sys.path:
    sys.path.insert(0, str(PKG))

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import String

from rtk_stage1 import DATA_SOURCE_SIMULATION, extrinsics as ext_mod
from rtk_stage1 import georeference as geo_mod
from rtk_stage1 import simulation
from rtk_stage1.heading import heading_to_enu_yaw_deg
from rtk_stage1.time_sync import format_iso_utc, parse_iso_utc
from rtk_stage1.transforms import quat_angle_between, rotmat_to_quat, wrap_deg


def utc(epoch=None):
    dt = datetime.datetime.utcfromtimestamp(epoch if epoch is not None else time.time())
    return dt.strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3] + 'Z'


class Harness:
    def __init__(self):
        self.node = rclpy.create_node('rtk_stage1_isolated_test_harness')
        self.pub_fix = self.node.create_publisher(NavSatFix, '/gnss/fix', 20)
        self.pub_heading = self.node.create_publisher(String, '/gnss/heading', 20)
        self.pub_status = self.node.create_publisher(String, '/gnss/status', 20)
        self.status_msgs = {}
        self.initialpose_msgs = {}
        self.markers = {}

    def subscribe_case(self, status_topic, initialpose_topic):
        self.markers[status_topic] = []
        self.markers[initialpose_topic] = []

        def status_cb(msg):
            try:
                self.markers[status_topic].append(json.loads(msg.data))
            except ValueError:
                pass

        def pose_cb(msg):
            recv = time.time()
            self.markers[initialpose_topic].append(dict(
                receive_epoch_s=recv, receive_time_utc=utc(recv),
                header=dict(frame_id=msg.header.frame_id,
                            stamp_s=float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9),
                position=[float(msg.pose.pose.position.x), float(msg.pose.pose.position.y),
                          float(msg.pose.pose.position.z)],
                orientation_xyzw=[float(msg.pose.pose.orientation.x), float(msg.pose.pose.orientation.y),
                                  float(msg.pose.pose.orientation.z), float(msg.pose.pose.orientation.w)],
                covariance=[float(v) for v in msg.pose.covariance],
            ))
        s1 = self.node.create_subscription(String, status_topic, status_cb, 20)
        s2 = self.node.create_subscription(PoseWithCovarianceStamped, initialpose_topic, pose_cb, 20)
        return s1, s2

    def publish_fix(self, fix):
        msg = NavSatFix()
        msg.header.frame_id = 'wgs84'
        te = fix['gnss_time_epoch']
        msg.header.stamp.sec = int(te)
        msg.header.stamp.nanosec = int(round((te - int(te)) * 1e9))
        msg.status = NavSatStatus(status=int(fix.get('navsat_status', 2)),
                                  service=int(fix.get('navsat_service', 1 if fix.get('position_valid', True) else 0)))
        msg.latitude = float(fix.get('latitude_deg', float('nan')))
        msg.longitude = float(fix.get('longitude_deg', float('nan')))
        msg.altitude = float(fix.get('ellipsoid_height_m', float('nan')))
        cov = fix.get('position_covariance') or [0.0] * 9
        msg.position_covariance = [float(v) for v in cov]
        msg.position_covariance_type = int(fix.get('position_covariance_type', 2 if any(cov) else 0))
        self.pub_fix.publish(msg)

    def publish_heading(self, heading):
        self.pub_heading.publish(String(data=json.dumps(heading, ensure_ascii=False)))

    def publish_status(self, status):
        self.pub_status.publish(String(data=json.dumps(status, ensure_ascii=False)))

    def spin_for(self, seconds, publish_fn=None, rate_hz=2.0):
        t0 = time.time()
        next_pub = t0
        while time.time() - t0 < seconds:
            if publish_fn is not None and time.time() >= next_pub:
                publish_fn()
                next_pub = time.time() + 1.0 / rate_hz
            rclpy.spin_once(self.node, timeout_sec=0.05)


def ros_env():
    env = os.environ.copy()
    assert env.get('ROS_DOMAIN_ID') == '97', 'must run with ROS_DOMAIN_ID=97'
    assert env.get('ROS_LOCALHOST_ONLY') == '1', 'must run with ROS_LOCALHOST_ONLY=1'
    env['RMW_IMPLEMENTATION'] = env.get('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
    return env


def start_node(params, log_path):
    cmd = ['ros2', 'run', 'rtk_stage1', 'rtk_pose_initializer', '--ros-args']
    for key, value in params.items():
        if isinstance(value, bool):
            value = 'true' if value else 'false'
        cmd += ['-p', '%s:=%s' % (key, value)]
    log = open(log_path, 'w')
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                            env=ros_env(), start_new_session=True)
    return proc, log


def stop_node(proc, log):
    if proc is None:
        return
    try:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=6)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(timeout=3)
    except ProcessLookupError:
        pass
    try:
        log.close()
    except Exception:
        pass


def wait_for_state(h, status_topic, wanted_states, timeout=12.0):
    wanted = set(wanted_states)
    t0 = time.time()
    while time.time() - t0 < timeout:
        rclpy.spin_once(h.node, timeout_sec=0.05)
        for msg in h.markers.get(status_topic, []):
            if msg.get('state') in wanted:
                return msg
    return None


def wait_for_any_status(h, status_topic, timeout=15.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        rclpy.spin_once(h.node, timeout_sec=0.05)
        msgs = h.markers.get(status_topic, [])
        if msgs:
            return msgs[-1]
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out-dir', required=True)
    ap.add_argument('--map-id', default='sim_isolated_test')
    args = ap.parse_args()
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    sim_dir = out / 'simulation'
    ext_sim = ROOT / 'rtk_stage1' / 'config' / 'gnss_extrinsics_sim.yaml'
    report, data, doc = simulation.run_simulation_scenario(ext_sim, outdir=str(sim_dir))
    georef_file = sim_dir / 'map_georeference_sim.yaml'
    pcd_file = sim_dir / 'sim_test_map.pcd'
    ext_tr = ext_mod.get_transforms(ext_mod.load_extrinsics(ext_sim), allow_simulation=True)
    idx = 900
    tau, p_map_true, R_map_true, p_enu_b, R_enu_b = data['true_base'][idx]
    gnss_truth = data['gnss_samples'][idx // 10]  # GNSS samples are 1 Hz, true_base 10 Hz
    yaw_enu_deg = math.degrees(math.atan2(R_enu_b[1, 0], R_enu_b[0, 0]))
    heading_deg = wrap_deg(90.0 - yaw_enu_deg - ext_tr['baseline_yaw_offset_deg'])
    gnss_epoch = data['epoch_base'] + tau
    fix = dict(latitude_deg=gnss_truth['latitude_deg'], longitude_deg=gnss_truth['longitude_deg'],
               ellipsoid_height_m=gnss_truth['ellipsoid_height_m'],
               gnss_time_epoch=gnss_epoch, fix_type='RTK_FIXED', navsat_status=2,
               position_covariance=[0.001, 0, 0, 0, 0.001, 0, 0, 0, 0.002],
               position_covariance_type=2)
    heading = dict(schema_version='rtk-stage1/gnss_heading/1', valid=True,
                   heading_deg=heading_deg, heading_std_deg=0.5, baseline_length_m=0.5,
                   solution_status='SOL_COMPUTED', solution_type='NARROW_INT',
                   heading_definition='clockwise_true_north_ANT1_to_ANT2',
                   data_source=DATA_SOURCE_SIMULATION, georeference_eligible=False)
    status = dict(schema_version='rtk-stage1/gnss_status/1', fix_type='RTK_FIXED', gga_quality=4,
                  position_valid=True, gnss_time=format_iso_utc(gnss_epoch),
                  data_source=DATA_SOURCE_SIMULATION, georeference_eligible=False)
    bad_heading = dict(heading, heading_std_deg=12.2, baseline_length_m=0.08)

    node_map_id = doc.get('map_id') or args.map_id
    rclpy.init()
    h = Harness()
    results = {}
    procs = []
    try:
        # Case 1: main simulation pose publication on isolated topic
        status_topic = '/rtk_stage1_test/initializer_status'
        pose_topic = '/rtk_stage1_test/initialpose'
        h.subscribe_case(status_topic, pose_topic)
        log1 = out / 'node_positive.log'
        proc, fh = start_node(dict(
            map_id=node_map_id, georeference_file=str(georef_file),
            extrinsics_file=str(ext_sim), pcd_file=str(pcd_file),
            test_mode=True, allow_simulation_test=True,
            initialpose_topic=pose_topic, status_topic=status_topic,
            required_consecutive_fixes=1, confirm_ndt=False, max_fix_age_s=5.0,
            max_heading_age_s=5.0), log1)
        procs.append((proc, fh))
        wait_for_any_status(h, status_topic, timeout=15.0)
        h.spin_for(0.5)
        # publish synthetic RTK for 4 s
        def pub():
            h.publish_fix(fix)
            h.publish_heading(heading)
            h.publish_status(status)
        h.spin_for(4.0, pub, 2.0)
        poses = h.markers.get(pose_topic, [])
        states = [m.get('state') for m in h.markers.get(status_topic, [])]
        result1 = dict(
            status_states=states,
            pose_messages_received=len(poses),
            pose_published_state=('POSE_PUBLISHED' in states),
        )
        if poses:
            p = poses[-1]
            p_est = np.asarray(p['position'], dtype=float)
            q_est = np.asarray(p['orientation_xyzw'], dtype=float)
            result1.update(
                header_frame_id=p['header']['frame_id'],
                position_map=p['position'],
                orientation_xyzw=p['orientation_xyzw'],
                position_error_vs_truth_m=float(np.linalg.norm(p_est - p_map_true)),
                orientation_error_vs_truth_deg=float(math.degrees(
                    quat_angle_between(q_est, rotmat_to_quat(R_map_true)))),
                covariance_is_finite=bool(all(math.isfinite(v) for v in p['covariance'])),
            )
        result1['ok'] = bool(poses and result1.get('pose_published_state')
                             and result1.get('header_frame_id') == 'map'
                             and result1.get('position_error_vs_truth_m', 9) < 0.35
                             and result1.get('orientation_error_vs_truth_deg', 9) < 1.0)
        results['positive_simulation_publish'] = result1
        stop_node(proc, fh)
        procs.remove((proc, fh))

        # Case 2: production mode refuses simulation georeference
        st_topic = '/rtk_stage1_test/prod_refusal_status'
        po_topic = '/rtk_stage1_test/prod_refusal_initialpose'
        h.subscribe_case(st_topic, po_topic)
        log2 = out / 'node_prod_refuses_sim.log'
        proc, fh = start_node(dict(
            map_id=node_map_id, georeference_file=str(georef_file),
            extrinsics_file=str(ext_sim), pcd_file=str(pcd_file),
            test_mode=False, allow_simulation_test=False,
            initialpose_topic=po_topic, status_topic=st_topic,
            required_consecutive_fixes=1, confirm_ndt=False), log2)
        procs.append((proc, fh))
        st = wait_for_state(h, st_topic, ('REFUSED_GEOREFERENCE',), timeout=15.0)
        h.spin_for(1.0, pub, 2.0)
        rec = dict(
            final_state=(st or {}).get('state') if st else (h.markers[st_topic][-1].get('state') if h.markers[st_topic] else None),
            reasons=(st or {}).get('reasons', []) if st else [],
            pose_messages_received=len(h.markers.get(po_topic, [])),
        )
        rec['ok'] = bool(rec['final_state'] == 'REFUSED_GEOREFERENCE' and rec['pose_messages_received'] == 0)
        results['production_refuses_simulation_georef'] = rec
        stop_node(proc, fh)
        procs.remove((proc, fh))

        # Case 3: invalid formal map georeference (diagnostic-only build -> INSUFFICIENT_DATA)
        diag_geo_dict = copy.deepcopy(doc)
        diag_geo_dict.update(status='INSUFFICIENT_DATA', valid=False, valid_for_simulation_test=False,
                             simulation_only=False, data_source='REAL_GNSS_DIAGNOSTIC_ONLY',
                             georeference_eligible=False, rejection_reasons=['diagnostic_only_data_not_eligible'])
        diag_file = out / 'invalid_production_georeference.yaml'
        geo_mod.write_georeference_yaml(diag_geo_dict, diag_file)
        st_topic = '/rtk_stage1_test/invalid_map_status'
        po_topic = '/rtk_stage1_test/invalid_map_initialpose'
        h.subscribe_case(st_topic, po_topic)
        log3 = out / 'node_invalid_map.log'
        proc, fh = start_node(dict(
            map_id=node_map_id, georeference_file=str(diag_file),
            extrinsics_file=str(ext_sim), pcd_file=str(pcd_file),
            test_mode=False, allow_simulation_test=False,
            initialpose_topic=po_topic, status_topic=st_topic,
            required_consecutive_fixes=1, confirm_ndt=False), log3)
        procs.append((proc, fh))
        st = wait_for_state(h, st_topic, ('REFUSED_GEOREFERENCE',), timeout=15.0)
        rec = dict(final_state=(st or {}).get('state') if st else None,
                   reasons=(st or {}).get('reasons', []) if st else [],
                   pose_messages_received=len(h.markers.get(po_topic, [])))
        rec['ok'] = bool(rec['final_state'] == 'REFUSED_GEOREFERENCE' and rec['pose_messages_received'] == 0)
        results['production_refuses_invalid_map'] = rec
        stop_node(proc, fh)
        procs.remove((proc, fh))

        # Case 4: low-quality heading refused (no yaw=0 fallback)
        st_topic = '/rtk_stage1_test/bad_heading_status'
        po_topic = '/rtk_stage1_test/bad_heading_initialpose'
        h.subscribe_case(st_topic, po_topic)
        log4 = out / 'node_bad_heading.log'
        proc, fh = start_node(dict(
            map_id=node_map_id, georeference_file=str(georef_file),
            extrinsics_file=str(ext_sim), pcd_file=str(pcd_file),
            test_mode=True, allow_simulation_test=True,
            initialpose_topic=po_topic, status_topic=st_topic,
            required_consecutive_fixes=1, confirm_ndt=False,
            heading_max_std_deg=5.0, heading_min_baseline_m=0.2), log4)
        procs.append((proc, fh))
        wait_for_any_status(h, st_topic, timeout=15.0)
        def pub_bad():
            h.publish_fix(fix)
            h.publish_heading(bad_heading)
            h.publish_status(status)
        h.spin_for(4.0, pub_bad, 2.0)
        rclpy.spin_once(h.node, timeout_sec=0.3)
        st = None
        for m in h.markers.get(st_topic, []):
            if m.get('state') == 'REFUSED_HEADING':
                st = m
        rec = dict(final_state=(st or {}).get('state'),
                   reasons=(st or {}).get('reasons', []),
                   pose_messages_received=len(h.markers.get(po_topic, [])))
        rec['ok'] = bool(rec['final_state'] == 'REFUSED_HEADING'
                         and 'heading_std_too_large' in rec['reasons']
                         and 'baseline_too_short' in rec['reasons']
                         and rec['pose_messages_received'] == 0)
        results['low_quality_heading_refused'] = rec
        stop_node(proc, fh)
        procs.remove((proc, fh))

        # Case 5: test_mode refuses production /initialpose topic
        st_topic = '/rtk_stage1_test/config_guard_status'
        h.subscribe_case(st_topic, '/rtk_stage1_test/config_guard_initialpose')
        log5 = out / 'node_config_guard.log'
        proc, fh = start_node(dict(
            map_id=node_map_id, georeference_file=str(georef_file),
            extrinsics_file=str(ext_sim), pcd_file=str(pcd_file),
            test_mode=True, allow_simulation_test=True,
            initialpose_topic='/initialpose', status_topic=st_topic,
            confirm_ndt=False), log5)
        procs.append((proc, fh))
        st = wait_for_state(h, st_topic, ('REFUSED_CONFIG',), timeout=15.0)
        rec = dict(final_state=(st or {}).get('state') if st else None,
                   reasons=(st or {}).get('reasons', []) if st else [])
        rec['ok'] = bool(rec['final_state'] == 'REFUSED_CONFIG')
        results['test_mode_refuses_production_topic'] = rec
        stop_node(proc, fh)
        procs.remove((proc, fh))
    finally:
        for proc, fh in procs:
            stop_node(proc, fh)
        h.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    overall = all(v.get('ok') for v in results.values())
    report = dict(
        schema_version='rtk-stage1/isolated_initializer_test/1',
        generated_at_utc=utc(), data_source=DATA_SOURCE_SIMULATION, simulation_only=True,
        georeference_eligible=False, map_id=node_map_id,
        ros_domain_id=os.environ.get('ROS_DOMAIN_ID'),
        ros_localhost_only=os.environ.get('ROS_LOCALHOST_ONLY'),
        production_initialpose_used=False,
        cases=results, success=overall,
    )
    (out / 'result.json').write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 0 if overall else 1


if __name__ == '__main__':
    raise SystemExit(main())
