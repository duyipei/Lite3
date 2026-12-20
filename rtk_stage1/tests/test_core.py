import math
import sys
from pathlib import Path
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
PKG = ROOT / 'rtk_stage1_ws' / 'src' / 'rtk_stage1'
if str(PKG) not in sys.path:
    sys.path.insert(0, str(PKG))

from rtk_stage1 import bridge_core, extrinsics, geodesy, heading, transforms, time_sync


class GeodesyTests(unittest.TestCase):
    def test_geodetic_ecef_roundtrip(self):
        lat, lon, h = 40.21352707128, 116.24701954875, 82.1285
        ecef = geodesy.geodetic_to_ecef(lat, lon, h)
        lat2, lon2, h2 = geodesy.ecef_to_geodetic(ecef)
        self.assertAlmostEqual(lat, lat2, places=9)
        self.assertAlmostEqual(lon, lon2, places=9)
        self.assertAlmostEqual(h, h2, places=4)

    def test_enu_origin_zero_and_axes(self):
        origin = (40.0, 116.0, 50.0)
        self.assertTrue(np.allclose(geodesy.geodetic_to_enu(40.0, 116.0, 50.0, origin), [0, 0, 0], atol=1e-6))
        north = geodesy.geodetic_to_enu(40.00001, 116.0, 50.0, origin)
        east = geodesy.geodetic_to_enu(40.0, 116.00001, 50.0, origin)
        self.assertGreater(north[1], 1.0)
        self.assertLess(abs(north[0]), 1e-3)
        self.assertGreater(east[0], 0.8)
        self.assertAlmostEqual(north[2], 0.0, places=6)
        self.assertAlmostEqual(east[2], 0.0, places=6)

    def test_ellipsoid_height_roundtrip(self):
        origin = (40.2, 116.2, 60.0)
        enu = np.array([15.5, -22.0, 3.2])
        geodetic = geodesy.enu_to_geodetic(enu, origin)
        back = geodesy.geodetic_to_enu(*geodetic, origin)
        self.assertTrue(np.allclose(enu, back, atol=1e-4))

    def test_invalid_latlon_rejected(self):
        with self.assertRaises(ValueError):
            geodesy.geodetic_to_ecef(91.0, 0.0, 0.0)


class TransformTests(unittest.TestCase):
    def test_quat_rotmat_roundtrip(self):
        q = transforms.rpy_to_quat(0.1, -0.2, 0.7)
        R = transforms.quat_to_rotmat(q)
        q2 = transforms.rotmat_to_quat(R)
        self.assertLess(transforms.quat_angle_between(q, q2), 1e-9)

    def test_slerp_midpoint(self):
        q0 = transforms.rpy_to_quat(0, 0, 0)
        q1 = transforms.rpy_to_quat(0, 0, math.radians(90))
        qm = transforms.quat_slerp(q0, q1, 0.5)
        _, _, yaw = transforms.quat_to_rpy(qm)
        self.assertAlmostEqual(math.degrees(yaw), 45.0, places=6)

    def test_se3_inverse(self):
        R = transforms.rpy_to_quat(0.2, 0.3, -0.4)
        Rm = transforms.quat_to_rotmat(R)
        t = np.array([1.0, -2.0, 3.0])
        Ri, ti = transforms.se3_inverse(Rm, t)
        p = np.array([0.5, 0.2, -0.1])
        self.assertTrue(np.allclose(transforms.se3_apply(Ri, ti, transforms.se3_apply(Rm, t, p)), p, atol=1e-9))


class HeadingTests(unittest.TestCase):
    def test_heading_to_enu_yaw(self):
        self.assertAlmostEqual(heading.heading_to_enu_yaw_deg(90.0), 0.0)
        self.assertAlmostEqual(heading.heading_to_enu_yaw_deg(0.0), 90.0)
        self.assertAlmostEqual(heading.heading_to_enu_yaw_deg(45.0), 45.0)
        self.assertAlmostEqual(heading.heading_to_enu_yaw_deg(360.0), 90.0)
        self.assertAlmostEqual(heading.heading_to_enu_yaw_deg(0.0, 5.0), 85.0)
        self.assertAlmostEqual(abs(heading.heading_to_enu_yaw_deg(270.0)), 180.0)

    def test_quality_rejects_short_baseline_and_bad_std(self):
        ok, reasons = heading.heading_quality_check(True, 1.0, 0.5, 'SOL_COMPUTED', 'NARROW_INT')
        self.assertTrue(ok)
        ok, reasons = heading.heading_quality_check(True, 12.2, 0.08, 'SOL_COMPUTED', 'NARROW_INT')
        self.assertFalse(ok)
        self.assertIn('heading_std_too_large', reasons)
        self.assertIn('baseline_too_short', reasons)
        ok, reasons = heading.heading_quality_check(False, 1.0, 0.5, 'SOL_COMPUTED', 'NARROW_INT')
        self.assertFalse(ok)
        self.assertIn('heading_not_valid', reasons)


class ExtrinsicsTests(unittest.TestCase):
    def setUp(self):
        self.template = extrinsics.load_extrinsics(ROOT / 'rtk_stage1/config/gnss_extrinsics.yaml')
        self.sim = extrinsics.load_extrinsics(ROOT / 'rtk_stage1/config/gnss_extrinsics_sim.yaml')

    def test_template_unconfirmed(self):
        st = extrinsics.extrinsics_status(self.template)
        self.assertFalse(st['usable_for_real_mapping'])
        self.assertFalse(st['usable_for_simulation'])
        with self.assertRaises(extrinsics.ExtrinsicsError):
            extrinsics.get_transforms(self.template, allow_simulation=True)

    def test_template_allowed_as_assumed_zero(self):
        tr = extrinsics.get_transforms(self.template, allow_assumed=True)
        self.assertTrue(tr['assumed_zero'])
        self.assertTrue(tr['unconfirmed'])
        self.assertEqual(tr['status'], 'ASSUMED_ZERO_UNCONFIRMED')
        # Estimated offset from Mid-360 official extrinsic: (0.187-0.20, 0, 0.400+0.30)
        self.assertTrue(np.allclose(tr['t_base_antenna'], [-0.013, 0.0, 0.700]))
        self.assertTrue(np.allclose(tr['antenna_uncertainty_m'], [0.10, 0.10, 0.10]))
        self.assertTrue(np.allclose(tr['q_base_body'], [0, 0, 0, 1]))
        self.assertEqual(tr['baseline_yaw_offset_deg'], 0.0)
        self.assertIn('primary_antenna_offset_unconfirmed_from_config', tr['assumptions'])
        self.assertIn('extrinsics_confirmed_false', tr['assumptions'])
        with self.assertRaises(extrinsics.ExtrinsicsError):
            extrinsics.get_transforms(self.template)

    def test_simulation_only_extrinsics(self):
        with self.assertRaises(extrinsics.ExtrinsicsError):
            extrinsics.get_transforms(self.sim, allow_simulation=False)
        tr = extrinsics.get_transforms(self.sim, allow_simulation=True)
        self.assertTrue(tr['simulation_only'])
        self.assertTrue(np.allclose(tr['t_base_antenna'], [0.25, 0.0, 0.35]))

    def test_antenna_equivalent_static_identity(self):
        tr = extrinsics.get_transforms(self.sim, allow_simulation=True)
        p = np.array([1.0, 2.0, 3.0])
        eq = extrinsics.antenna_equivalent_map_point(p, np.eye(3), tr)
        self.assertTrue(np.allclose(eq, p + np.array([0.25, 0.0, 0.35])))

    def test_antenna_equivalent_rotated(self):
        tr = extrinsics.get_transforms(self.sim, allow_simulation=True)
        R = transforms.rotz(math.radians(90))
        eq = extrinsics.antenna_equivalent_map_point([0, 0, 0], R, tr)
        self.assertTrue(np.allclose(eq, R @ np.array([0.25, 0.0, 0.35])))


class TimeSyncTests(unittest.TestCase):
    def test_clock_offset_estimate(self):
        rng = np.random.RandomState(3)
        stamps = np.arange(100, 130, 0.1)
        offset = 1797409000.0
        recv = stamps + offset + rng.normal(0, 0.01, len(stamps))
        rep = time_sync.estimate_clock_offset(stamps, recv)
        self.assertTrue(rep['valid'])
        self.assertAlmostEqual(rep['offset_s'], offset, delta=0.01)
        self.assertLess(rep['mad_s'], 0.03)

    def test_clock_offset_rejects_jitter(self):
        stamps = np.arange(10.0)
        recv = stamps + np.array([0, 5, 0, 5, 0, 5, 0, 5, 0, 5], dtype=float)
        rep = time_sync.estimate_clock_offset(stamps, recv)
        self.assertFalse(rep['valid'])
        self.assertIn('clock_offset_jitter_too_large', rep['reasons'])

    def test_interpolator_linear_slerp_and_rejections(self):
        q0 = transforms.rpy_to_quat(0, 0, 0)
        q1 = transforms.rpy_to_quat(0, 0, math.radians(60))
        samples = [
            dict(t=10.0, position=[0, 0, 0], orientation=q0),
            dict(t=10.2, position=[2, 0, 0], orientation=q1),
        ]
        interp = time_sync.TrajectoryInterpolator(samples)
        res, reason = interp.sample(10.1, max_gap_s=0.5)
        self.assertIsNone(reason)
        self.assertTrue(np.allclose(res['position'], [1, 0, 0]))
        _, _, yaw = transforms.quat_to_rpy(res['orientation'])
        self.assertAlmostEqual(math.degrees(yaw), 30.0, places=4)
        res, reason = interp.sample(10.3)
        self.assertIsNone(res)
        self.assertEqual(reason, 'query_outside_trajectory')
        res, reason = interp.sample(10.1, max_gap_s=0.05)
        self.assertIsNone(res)
        self.assertEqual(reason, 'pose_gap_too_large')

    def test_match_filters_and_time_alignment(self):
        rng = np.random.RandomState(7)
        offset = 1797409000.0
        t0 = 1797410000.0
        lio = []
        for i in range(401):
            te = t0 + i * 0.025
            lio.append(dict(header_stamp_s=te - offset, receive_epoch_s=te + 0.005 + rng.normal(0, 0.001),
                            position=[te - t0, 0.0, 0.0], orientation=[0, 0, 0, 1]))
        gnss = []
        for k in range(10):
            te = t0 + 0.5 + k
            gnss.append(dict(gnss_time=time_sync.format_iso_utc(te), receive_epoch_s=te + 0.3,
                             position_enu=[te - t0, 0, 0], fix_type='RTK_FIXED',
                             position_valid=True, diff_age_s=1.0, hdop=1.0))
        gnss.append(dict(gnss_time=time_sync.format_iso_utc(t0 + 3.0), receive_epoch_s=t0 + 3.3,
                         position_enu=[3.0, 0, 0], fix_type='RTK_FLOAT', position_valid=True,
                         diff_age_s=1.0, hdop=1.0))
        gnss.append(dict(gnss_time=time_sync.format_iso_utc(t0 + 4.0), receive_epoch_s=t0 + 4.3,
                         position_enu=[4.0, 0, 0], fix_type='RTK_FIXED', position_valid=True,
                         diff_age_s=9.0, hdop=1.0))
        gnss.append(dict(gnss_time=time_sync.format_iso_utc(t0 + 5.0), receive_epoch_s=t0 + 5.3,
                         position_enu=[5.0, 0, 0], fix_type='RTK_FIXED', position_valid=True,
                         diff_age_s=1.0, hdop=9.0))
        gnss.append(dict(gnss_time=time_sync.format_iso_utc(t0 + 6.0), receive_epoch_s=t0 + 6.3,
                         position_enu=[6.0, 0, 0], fix_type='RTK_FIXED', position_valid=False,
                         diff_age_s=1.0, hdop=1.0))
        gnss.append(dict(gnss_time=time_sync.format_iso_utc(t0 + 7.0), receive_epoch_s=t0 + 7.3,
                         position_enu=[7.0, 0, 0], fix_type='RTK_FIXED', position_valid=True,
                         diff_age_s=1.0, hdop=1.0))
        cfg = dict(max_time_gap_s=0.3, max_inlier_ratio=1.0) if False else dict(max_time_gap_s=0.3)
        res = time_sync.match_gnss_to_lio(lio, gnss, cfg)
        self.assertTrue(res['valid'])
        self.assertEqual(res['counts']['matched'], 11)
        self.assertEqual(res['rejection_counts'].get('fix_type_not_allowed'), 1)
        self.assertEqual(res['rejection_counts'].get('diff_age_too_large'), 1)
        self.assertEqual(res['rejection_counts'].get('hdop_too_large'), 1)
        self.assertEqual(res['rejection_counts'].get('position_invalid'), 1)
        first = res['matches'][0]
        self.assertAlmostEqual(first['gnss_time_epoch'] - t0, 0.5, places=3)
        self.assertAlmostEqual(first['position_map'][0], 0.5, delta=0.02)
        self.assertTrue(res['clock']['valid'])


class BridgeCoreTests(unittest.TestCase):
    def _snapshot(self, **overrides):
        snap = {
            'schema_version': 'lite3-rtk/2', 'timestamp': '2026-12-16T08:50:44.633Z',
            'boot_id': 'boot-1', 'snapshot_monotonic_s': 100.0, 'sample_period_s': 1.0,
            'data_stale_after_s': 4.0, 'position_age_s': 0.2, 'measurement_progress_age_s': 0.2,
            'heading_age_s': 0.2, 'position_valid': True, 'data_valid': True, 'stale': False,
            'serial_connected': True, 'fix_type': 'RTK_FIXED', 'reported_fix_type': 'RTK_FIXED',
            'gga_quality': 4, 'caster_connected': True, 'ntrip_state': 'CONNECTED',
            'satellites_used': 20, 'satellites_tracked': 25, 'hdop': 0.9, 'pdop': 1.3, 'vdop': 0.9,
            'diff_age_s': 1.0, 'gnss_time': '2026-12-16T08:50:44.000Z',
            'gnss_time_valid': True, 'gnss_utc_tod': '085044.00',
            'gnss_time_source': 'GPS_week_ms_minus_receiver_leap_seconds',
            'position_received_at': '2026-12-16T08:50:44.081Z',
            'heading_received_at': '2026-12-16T08:50:44.177Z',
            'system_minus_gnss_s': 0.08, 'clock_consistent_with_gnss': True,
            'latitude_deg': 40.21352707128, 'longitude_deg': 116.24701954875,
            'altitude_msl_m': 90.5064, 'geoid_separation_m': -8.3779, 'ellipsoid_height_m': 82.1285,
            'sigma_lat_m': 0.0432, 'sigma_lon_m': 0.0168, 'sigma_alt_m': 0.0403,
            'horizontal_std_rss_m': 0.0463, 'vertical_std_m': 0.0403,
            'covariance_type': 'DIAGONAL_KNOWN',
            'position_covariance_enu_m2': [0.00028224, 0, 0, 0, 0.00186624, 0, 0, 0, 0.00162409],
            'accuracy_source': 'BESTNAVA', 'accuracy_meaning': 'receiver_reported_1sigma',
            'heading_valid': True, 'heading_deg': 271.7854, 'heading_std_deg': 11.5,
            'baseline_length_m': 0.0818, 'heading_solution_status': 'SOL_COMPUTED',
            'heading_solution_type': 'NARROW_INT', 'heading_definition': 'clockwise_true_north_ANT1_to_ANT2',
            'heading_install_yaw_offset_deg': None, 'pitch_deg': -10.0, 'pitch_valid': True,
            'course_over_ground_deg': 184.2, 'rtcm_bytes_written': 123456,
        }
        snap.update(overrides)
        return snap

    def test_fresh_fixed(self):
        st = bridge_core.evaluate_snapshot(self._snapshot(), 'boot-1', 100.4, now_epoch=1797411044.4)
        self.assertTrue(st['position_valid'])
        fix = bridge_core.build_fix_payload(st)
        self.assertEqual(fix['status']['status'], 2)
        self.assertEqual(fix['status']['service'], 1)
        self.assertEqual(fix['fix_type'], 'RTK_FIXED')
        self.assertAlmostEqual(fix['altitude'], 82.1285)
        self.assertEqual(fix['position_covariance_type'], 2)
        self.assertAlmostEqual(fix['position_covariance'][0], 0.00028224)
        hdg = bridge_core.build_heading_payload(st)
        self.assertTrue(hdg['valid'])
        self.assertEqual(hdg['heading_deg'], 271.7854)
        self.assertIsNone(hdg['course_over_ground_deg'])
        st_doc = bridge_core.build_status_payload(st)
        self.assertEqual(st_doc['fix_type'], 'RTK_FIXED')
        self.assertEqual(st_doc['data_source'], 'REAL_GNSS_DIAGNOSTIC_ONLY')
        self.assertFalse(st_doc['georeference_eligible'])
        tr = bridge_core.build_time_reference_payload(st, now_epoch=1797411044.4)
        self.assertEqual(tr['gnss_time'], '2026-12-16T08:50:44.000Z')
        self.assertEqual(tr['position_received_at'], '2026-12-16T08:50:44.081Z')

    def test_stale_snapshot_no_fake_fix(self):
        st = bridge_core.evaluate_snapshot(self._snapshot(), 'boot-1', 110.0)
        self.assertFalse(st['position_valid'])
        self.assertFalse(st['heading_valid'])
        fix = bridge_core.build_fix_payload(st)
        self.assertEqual(fix['status']['status'], -1)
        self.assertTrue(math.isnan(fix['latitude']))
        self.assertTrue(math.isnan(fix['longitude']))
        self.assertTrue(math.isnan(fix['altitude']))
        self.assertEqual(fix['position_covariance_type'], 0)
        self.assertTrue(all(v == 0.0 for v in fix['position_covariance']))
        hdg = bridge_core.build_heading_payload(st)
        self.assertFalse(hdg['valid'])
        self.assertIsNone(hdg['heading_deg'])
        self.assertIsNone(hdg['heading_std_deg'])

    def test_boot_mismatch_and_no_fix(self):
        st = bridge_core.evaluate_snapshot(self._snapshot(), 'other-boot', 100.4)
        self.assertFalse(st['position_valid'])
        snap = self._snapshot(fix_type='NO_FIX', gga_quality=0, position_valid=False, data_valid=False)
        st2 = bridge_core.evaluate_snapshot(snap, 'boot-1', 100.4)
        self.assertFalse(st2['position_valid'])
        self.assertEqual(bridge_core.build_fix_payload(st2)['status']['status'], -1)
        self.assertEqual(bridge_core.build_fix_payload(st2)['status']['service'], 0)

    def test_invalid_heading_not_published_as_yaw(self):
        st = bridge_core.evaluate_snapshot(self._snapshot(heading_valid=False), 'boot-1', 100.4)
        self.assertFalse(st['heading_valid'])
        hdg = bridge_core.build_heading_payload(st)
        self.assertFalse(hdg['valid'])
        self.assertIsNone(hdg['heading_deg'])

    def test_position_stale_within_fresh_snapshot(self):
        st = bridge_core.evaluate_snapshot(self._snapshot(position_age_s=4.5), 'boot-1', 100.4)
        self.assertFalse(st['position_valid'])
        self.assertIn('position_stale', st['reasons'])


if __name__ == '__main__':
    unittest.main()
