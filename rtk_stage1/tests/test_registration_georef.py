import math
import sys
from pathlib import Path
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
PKG = ROOT / 'rtk_stage1_ws' / 'src' / 'rtk_stage1'
if str(PKG) not in sys.path:
    sys.path.insert(0, str(PKG))

from rtk_stage1 import extrinsics, georeference, initial_pose, registration, simulation, transforms


class RegistrationTests(unittest.TestCase):
    def _traj(self, rng, n=120):
        t = np.linspace(0, 60, n)
        return np.column_stack([10 * np.sin(t / 12), 18 * np.cos(t / 15) - 18,
                                0.3 * np.sin(t / 9) + 0.05 * t])

    def test_robust_se3_recovers_tilted_transform_with_outliers(self):
        rng = np.random.RandomState(11)
        P = self._traj(rng)
        R_true = transforms.rotx(math.radians(3.5)) @ transforms.roty(math.radians(-2.0)) @ transforms.rotz(math.radians(35))
        t_true = np.array([120.0, -35.0, 12.0])
        Q = P @ R_true.T + t_true + rng.normal(0, 0.04, P.shape)
        for i in (5, 17, 33, 60, 99):
            Q[i] += rng.uniform(3, 10, 3) * rng.choice([-1, 1], 3)
        rep = registration.robust_se3_registration(P, Q, dict(
            inlier_threshold_m=0.35, max_inlier_rmse_m=0.15,
            max_inlier_p95_m=0.25, max_segment_rmse_m=0.25))
        self.assertTrue(rep['success'], rep)
        Rest = np.asarray(rep['R'])
        rot_err = math.degrees(transforms.quat_angle_between(
            transforms.rotmat_to_quat(Rest), transforms.rotmat_to_quat(R_true)))
        trans_err = float(np.linalg.norm(np.asarray(rep['t']) - t_true))
        self.assertLess(rot_err, 0.5)
        self.assertLess(trans_err, 0.1)
        self.assertEqual(rep['metrics']['outlier_count'], 5)
        self.assertEqual(rep['metrics']['scale_applied'], 1.0)

    def test_degenerate_line_and_stationary_rejected(self):
        line = np.column_stack([np.linspace(0, 10, 20), np.zeros(20), np.zeros(20)])
        rep = registration.robust_se3_registration(line, line + 1.0, {})
        self.assertFalse(rep['success'])
        self.assertEqual(rep['status'], 'DEGENERATE_TRAJECTORY')
        stationary = np.tile(np.array([1.0, 2.0, 3.0]), (20, 1))
        rep2 = registration.robust_se3_registration(stationary, stationary, {})
        self.assertEqual(rep2['status'], 'DEGENERATE_TRAJECTORY')

    def test_non_rigid_scale_is_not_accepted(self):
        rng = np.random.RandomState(5)
        P = self._traj(rng)
        Q = P * 1.15 + np.array([1.0, 2.0, 3.0]) + rng.normal(0, 0.01, P.shape)
        rep = registration.robust_se3_registration(P, Q, dict(
            inlier_threshold_m=0.3, min_inlier_ratio=0.8,
            max_inlier_rmse_m=0.1, max_inlier_p95_m=0.15, max_segment_rmse_m=0.2))
        self.assertFalse(rep['success'])
        self.assertEqual(rep['status'], 'ALIGNMENT_FAILED')


class SimulationGeorefTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.ext_path = ROOT / 'rtk_stage1/config/gnss_extrinsics_sim.yaml'
        cls.report, cls.data, cls.doc = simulation.run_simulation_scenario(cls.ext_path, outdir=None)

    def test_simulation_georef_recovers_transform(self):
        self.assertEqual(self.doc['status'], 'SIMULATION_ONLY')
        self.assertTrue(self.doc['simulation_only'])
        self.assertFalse(self.doc['valid'])
        self.assertFalse(self.doc['georeference_eligible'])
        err = self.report['errors']
        self.assertLess(err['rotation_error_deg'], 1.0)
        self.assertLess(err['translation_error_m'], 0.5)
        res = self.report['residuals']
        self.assertGreater(res['inlier_count'], 100)
        self.assertGreater(res['gnss_rejection_counts'].get('fix_type_not_allowed', 0), 0)
        self.assertGreater(res['gnss_rejection_counts'].get('position_invalid', 0), 0)
        self.assertGreater(res['gnss_rejection_counts'].get('diff_age_too_large', 0), 0)
        self.assertGreater(res['outlier_count_registration'], 0)

    def test_initial_pose_simulation_recovers_truth(self):
        sim = self.report['initial_pose_simulation']
        self.assertEqual(sim['status'], 'POSE_READY', sim)
        self.assertLess(sim['position_error_m'], 0.35)
        self.assertLess(sim['orientation_error_deg'], 1.0)
        neg = self.report['initial_pose_negative_checks']
        self.assertEqual(neg['low_quality_heading']['status'], 'REFUSED')
        self.assertEqual(neg['low_quality_heading']['stage'], 'heading')
        self.assertIn('heading_std_too_large', neg['low_quality_heading']['reasons'])
        self.assertIn('baseline_too_short', neg['low_quality_heading']['reasons'])
        relaxed = neg['noisy_short_baseline_heading_relaxed']
        self.assertEqual(relaxed['status'], 'POSE_READY', relaxed)
        self.assertEqual(relaxed['yaw_source'], 'dual_antenna_heading')
        self.assertIn('relaxed_dual_antenna_heading_used', relaxed['warnings'])
        self.assertLess(relaxed['position_error_m'], 0.35)
        self.assertEqual(neg['simulation_georef_in_production_mode']['status'], 'REFUSED')
        self.assertEqual(neg['no_fix']['stage'], 'fix')

    def test_state_machine_gates(self):
        checks = simulation.run_gate_checks(self.data, self.ext_path)
        for name, item in checks.items():
            self.assertTrue(item['ok'], (name, item))


class InitialPoseEdgeTests(unittest.TestCase):
    def test_heading_never_zero_filled_or_cog(self):
        ext_path = ROOT / 'rtk_stage1/config/gnss_extrinsics_sim.yaml'
        report, data, doc = simulation.run_simulation_scenario(ext_path, outdir=None)
        extr = extrinsics.load_extrinsics(ext_path)
        fix = dict(position_valid=True, fix_type='RTK_FIXED', gga_quality=4,
                   latitude_deg=40.2, longitude_deg=116.24, ellipsoid_height_m=50.0)
        for heading in (dict(valid=False, heading_deg=123.0, heading_std_deg=1.0, baseline_length_m=0.5),
                        dict(valid=True, heading_deg=123.0, heading_std_deg=None, baseline_length_m=0.5),
                        dict(valid=True, heading_deg=123.0, heading_std_deg=1.0, baseline_length_m=None),
                        dict(valid=True, heading_deg=123.0, heading_std_deg=1.0, baseline_length_m=0.5,
                             solution_type='WIDE_FLOAT')):
            res = initial_pose.compute_initial_pose(fix, heading, doc, extr,
                                                    allow_simulation_test=True)
            self.assertEqual(res['status'], 'REFUSED')
            self.assertEqual(res['stage'], 'heading')
            self.assertIsNone(res['pose'])

    def test_relaxed_heading_accepts_noisy_short_baseline_with_warnings(self):
        ext_path = ROOT / 'rtk_stage1/config/gnss_extrinsics_sim.yaml'
        report, data, doc = simulation.run_simulation_scenario(ext_path, outdir=None)
        extr = extrinsics.load_extrinsics(ext_path)
        fix = dict(position_valid=True, fix_type='RTK_FIXED', gga_quality=4,
                   latitude_deg=40.2, longitude_deg=116.24, ellipsoid_height_m=50.0)
        noisy = dict(valid=True, heading_deg=259.6, heading_std_deg=18.6,
                     baseline_length_m=0.085, solution_status='SOL_COMPUTED',
                     solution_type='NARROW_INT')
        relaxed = initial_pose.compute_initial_pose(fix, noisy, doc, extr,
                                                    allow_simulation_test=True)
        self.assertEqual(relaxed['status'], 'POSE_READY', relaxed)
        self.assertEqual(relaxed['diagnostics']['yaw_source'], 'dual_antenna_heading')
        self.assertIn('relaxed_dual_antenna_heading_used', relaxed['warnings'])
        strict_cfg = dict(heading_mode='strict')
        strict = initial_pose.compute_initial_pose(fix, noisy, doc, extr,
                                                   config=strict_cfg,
                                                   allow_simulation_test=True)
        self.assertEqual(strict['status'], 'REFUSED')
        self.assertEqual(strict['stage'], 'heading')
        self.assertIn('heading_std_too_large', strict['reasons'])
        self.assertIn('baseline_too_short', strict['reasons'])
        fallback = initial_pose.compute_initial_pose(
            fix, dict(valid=False), doc, extr,
            config=dict(heading_mode='fallback', fallback_map_yaw_deg=90.0),
            allow_simulation_test=True)
        self.assertEqual(fallback['status'], 'POSE_READY', fallback)
        self.assertEqual(fallback['diagnostics']['yaw_source'], 'fallback_map_yaw')


if __name__ == '__main__':
    unittest.main()
