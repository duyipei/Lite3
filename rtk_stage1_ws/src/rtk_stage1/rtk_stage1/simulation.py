"""Offline SIMULATION_ONLY scenario for stage-1 algorithm validation."""
import json
import math
import time
from pathlib import Path

import numpy as np

from . import DATA_SOURCE_MAPPING, DATA_SOURCE_SIMULATION, DATA_SOURCE_DIAGNOSTIC
from . import extrinsics as ext_mod
from . import geodesy
from . import georeference as geo_mod
from . import initial_pose as init_mod
from .heading import heading_to_enu_yaw_deg
from .png_preview import write_scatter_png
from .time_sync import format_iso_utc
from .trajectory_io import export_matched_csv
from .transforms import (quat_angle_between, quat_to_rotmat, rotmat_to_quat,
                         rotx, roty, rotz, wrap_deg)


def _truth_map_to_enu():
    R = rotx(math.radians(3.0)) @ roty(math.radians(-2.2)) @ rotz(math.radians(42.0))
    t = np.array([20.0, -10.0, 2.5])
    return R, t


def build_simulation_data(extrinsics_doc, seed=20261216):
    rng = np.random.RandomState(seed)
    tr = ext_mod.get_transforms(extrinsics_doc, allow_simulation=True)
    R_true, t_true = _truth_map_to_enu()
    origin_geo = (40.200000, 116.240000, 50.0)
    epoch_base = 1797410000.0
    clock_offset = 1797050000.0  # simulated steady-clock domain offset
    lio_latency = 0.006
    gnss_latency = 0.35
    lio_samples = []
    true_base = []
    w = 2.0 * math.pi / 120.0
    # 10 Hz LIO trajectory over 180 s
    for i in range(1801):
        tau = i * 0.1
        x_enu = 60.0 + 30.0 * math.cos(w * tau)
        y_enu = -40.0 + 22.0 * math.sin(w * tau)
        z_enu = 0.8 * math.sin(1.3 * w * tau) + 0.4 * math.sin(0.5 * w * tau)
        dx = -30.0 * w * math.sin(w * tau)
        dy = 22.0 * w * math.cos(w * tau)
        yaw_enu = math.atan2(dy, dx)
        p_enu_base = np.array([x_enu, y_enu, z_enu])
        R_enu_body = rotz(yaw_enu)
        p_map = R_true.T @ (p_enu_base - t_true)
        R_map_body = R_true.T @ R_enu_body
        true_base.append((tau, p_map, R_map_body, p_enu_base, R_enu_body))
        noise_p = rng.normal(0.0, 0.025, 3)
        noise_angle = rng.normal(0.0, 0.002, 3)
        from .transforms import rpy_to_quat, quat_multiply
        q_noise = rpy_to_quat(noise_angle[0], noise_angle[1], noise_angle[2])
        q_map = quat_multiply(rotmat_to_quat(R_map_body), q_noise)
        te = epoch_base + tau
        lio_samples.append(dict(
            header_stamp_s=te - clock_offset,
            receive_epoch_s=te + lio_latency + float(rng.normal(0.0, 0.002)),
            position=(p_map + noise_p).tolist(),
            orientation=q_map.tolist(),
        ))
    # 1 Hz GNSS antenna samples at the robot position (interpolate true base)
    gnss_samples = []
    outlier_registration_truth = []
    for k in range(181):
        tau = float(k)
        idx = int(round(tau / 0.1))
        _, p_map_b, R_map_b, p_enu_b, R_enu_b = true_base[idx]
        p_enu_ant = p_enu_b + R_enu_b @ tr['t_base_antenna']
        geodetic = geodesy.enu_to_geodetic(p_enu_ant, origin_geo)
        p_enu_from_geo = geodesy.geodetic_to_enu(geodetic[0], geodetic[1], geodetic[2], origin_geo)
        p_enu_meas = p_enu_from_geo + rng.normal(0.0, 0.03, 3)
        te = epoch_base + tau
        fix_type = 'RTK_FIXED'
        position_valid = True
        diff_age = 1.0 + float(rng.normal(0, 0.15))
        hdop = 1.0 + float(rng.normal(0, 0.12))
        is_outlier = False
        if k > 0 and k % 23 == 0:
            fix_type = 'RTK_FLOAT'
        elif k > 0 and k % 29 == 0:
            diff_age = 12.0
        elif k > 0 and k % 31 == 0:
            position_valid = False
            fix_type = 'NO_FIX'
        elif k > 0 and rng.rand() < 0.08:
            is_outlier = True
            direction = rng.normal(size=3)
            direction /= max(1e-9, np.linalg.norm(direction))
            p_enu_meas = p_enu_meas + direction * rng.uniform(1.5, 4.5)
        gnss_samples.append(dict(
            gnss_time=format_iso_utc(te),
            gnss_time_epoch=te,
            receive_epoch_s=te + gnss_latency + float(rng.normal(0, 0.04)),
            position_enu=p_enu_meas.tolist(),
            position_enu_truth=p_enu_ant.tolist(),
            latitude_deg=float(geodetic[0]), longitude_deg=float(geodetic[1]),
            ellipsoid_height_m=float(geodetic[2]),
            altitude_msl_m=float(geodetic[2] - 8.0),
            fix_type=fix_type, position_valid=position_valid,
            gga_quality=(4 if fix_type == 'RTK_FIXED' else (5 if fix_type == 'RTK_FLOAT' else 0)),
            diff_age_s=diff_age, hdop=hdop, satellites_used=20,
            is_outlier=is_outlier,
        ))
    return dict(R_true=R_true, t_true=t_true, origin_geo=origin_geo, epoch_base=epoch_base,
                lio_samples=lio_samples, gnss_samples=gnss_samples, true_base=true_base,
                extrinsics=tr)



def _find_config_file(name):
    here = Path(__file__).resolve()
    for base in list(here.parents) + [Path.cwd()]:
        for candidate in (base / 'rtk_stage1' / 'config' / name,
                          base / 'config' / name):
            if candidate.is_file():
                return candidate
    raise FileNotFoundError('cannot locate config file: ' + name)

def run_simulation_scenario(extrinsics_sim_path, outdir=None, seed=20261216,
                            write_outputs=True):
    out_path = Path(outdir) if outdir else None
    if out_path:
        out_path.mkdir(parents=True, exist_ok=True)
    extrinsics_doc = ext_mod.load_extrinsics(extrinsics_sim_path)
    data = build_simulation_data(extrinsics_doc, seed=seed)
    R_true, t_true = data['R_true'], data['t_true']
    pcd_path = None
    if out_path:
        pcd_path = out_path / 'sim_test_map.pcd'
        pcd_path.write_text('SIMULATION_ONLY placeholder PCD for stage-1 algorithm self-test\n')
    reg_cfg = dict(inlier_threshold_m=0.25, max_inlier_rmse_m=0.10,
                   max_inlier_p95_m=0.18, max_segment_rmse_m=0.20,
                   min_inlier_ratio=0.7, min_inlier_count=6)
    time_cfg = dict(max_time_gap_s=0.3, max_gnss_latency_s=1.5, min_clock_samples=5)
    doc = geo_mod.build_georeference(
        map_id='sim_test_map', map_version='SIMULATION_ONLY',
        pcd_path=str(pcd_path) if pcd_path else None,
        map_frame='map', origin_geodetic=data['origin_geo'],
        lio_samples=data['lio_samples'], gnss_samples=data['gnss_samples'],
        data_source=DATA_SOURCE_SIMULATION, mapping_session=None, outdoor_session=False,
        extrinsics_doc=extrinsics_doc,
        extrinsics_meta={'path': str(extrinsics_sim_path), 'sha256': geo_mod.sha256_file(extrinsics_sim_path),
                         'schema_version': 'rtk-stage1/extrinsics/1',
                         'status': 'SIMULATION_ONLY', 'simulation_only': True},
        registration_config=reg_cfg, time_config=time_cfg)
    report = dict(
        schema_version='rtk-stage1/simulation_report/1',
        data_source=DATA_SOURCE_SIMULATION,
        simulation_only=True,
        georeference_eligible=False,
        generated_at_utc=geo_mod.utc_now_iso(),
        truth=dict(rotation_matrix=R_true.tolist(), translation_m=t_true.tolist(),
                   quaternion_xyzw=rotmat_to_quat(R_true).tolist(),
                   enu_origin=dict(latitude_deg=data['origin_geo'][0],
                                   longitude_deg=data['origin_geo'][1],
                                   height_ellipsoid_m=data['origin_geo'][2])),
        georeference_status=doc['status'],
        registration=doc.get('registration'),
        success=(doc['status'] == 'SIMULATION_ONLY'),
    )
    if doc['status'] == 'SIMULATION_ONLY' and doc.get('map_to_enu'):
        R_est = np.asarray(doc['map_to_enu']['rotation_matrix'], dtype=float)
        t_est = np.asarray(doc['map_to_enu']['translation_m'], dtype=float)
        rot_err = math.degrees(quat_angle_between(rotmat_to_quat(R_est), rotmat_to_quat(R_true)))
        trans_err = float(np.linalg.norm(t_est - t_true))
        report['estimate'] = dict(rotation_matrix=R_est.tolist(), translation_m=t_est.tolist(),
                                  quaternion_xyzw=rotmat_to_quat(R_est).tolist())
        report['errors'] = dict(rotation_error_deg=rot_err, translation_error_m=trans_err)
        metrics = doc['registration']['metrics']
        report['residuals'] = dict(
            rmse_m=metrics['rmse_m'], p95_m=metrics['p95_m'],
            max_inlier_residual_m=metrics['max_inlier_residual_m'],
            inlier_count=metrics['inlier_count'],
            outlier_count_registration=metrics['outlier_count'],
            inlier_ratio=metrics['inlier_ratio'],
            gnss_rejection_counts=doc['registration']['gnss_rejection_counts'],
        )
        # initial pose simulation using the estimated SIMULATION_ONLY georeference
        tr = data['extrinsics']
        idx_sim = 900  # tau = 90 s
        tau, p_map_true, R_map_true, p_enu_b, R_enu_b = data['true_base'][idx_sim]
        p_enu_ant = p_enu_b + R_enu_b @ tr['t_base_antenna']
        geodetic = geodesy.enu_to_geodetic(p_enu_ant, data['origin_geo'])
        yaw_enu_deg = math.degrees(math.atan2(R_enu_b[1, 0], R_enu_b[0, 0]))
        heading_deg = wrap_deg(90.0 - yaw_enu_deg - tr['baseline_yaw_offset_deg'])
        fix = dict(position_valid=True, fix_type='RTK_FIXED', gga_quality=4,
                   latitude_deg=float(geodetic[0]), longitude_deg=float(geodetic[1]),
                   ellipsoid_height_m=float(geodetic[2]),
                   position_covariance_enu_diag=[0.001, 0.001, 0.002])
        heading = dict(valid=True, heading_deg=heading_deg, heading_std_deg=0.5,
                       baseline_length_m=0.5, solution_status='SOL_COMPUTED',
                       solution_type='NARROW_INT')
        init_cfg = dict(heading_max_std_deg=5.0, heading_min_baseline_m=0.2,
                        heading_allowed_solution_types=['NARROW_INT'])
        res = init_mod.compute_initial_pose(fix, heading, doc, extrinsics_doc,
                                            config=init_cfg, pcd_path=str(pcd_path) if pcd_path else None,
                                            allow_simulation_test=True)
        init_report = dict(
            data_source=DATA_SOURCE_SIMULATION, simulation_only=True,
            status=res.get('status'), stage=res.get('stage'), reasons=res.get('reasons'),
            truth_position_map=p_map_true.tolist(),
            truth_quaternion_xyzw=rotmat_to_quat(R_map_true).tolist(),
            truth_yaw_enu_deg=yaw_enu_deg,
            heading_input_deg=heading_deg,
            diagnostics=res.get('diagnostics'),
        )
        if res.get('status') == 'POSE_READY':
            p_est = np.asarray(res['pose']['position'], dtype=float)
            q_est = np.asarray(res['pose']['orientation_xyzw'], dtype=float)
            init_report['estimate_position_map'] = p_est.tolist()
            init_report['estimate_quaternion_xyzw'] = q_est.tolist()
            init_report['position_error_m'] = float(np.linalg.norm(p_est - p_map_true))
            init_report['orientation_error_deg'] = math.degrees(
                quat_angle_between(q_est, rotmat_to_quat(R_map_true)))
            base_enu_recovered = R_true @ p_est + t_true
            init_report['base_enu_error_m'] = float(np.linalg.norm(base_enu_recovered - p_enu_b))
        report['initial_pose_simulation'] = init_report
        # negative initial pose checks
        bad_heading = dict(valid=True, heading_deg=heading_deg, heading_std_deg=12.2,
                           baseline_length_m=0.08, solution_status='SOL_COMPUTED',
                           solution_type='NARROW_INT')
        r_bad_h = init_mod.compute_initial_pose(fix, bad_heading, doc, extrinsics_doc,
                                                config=init_cfg, pcd_path=str(pcd_path) if pcd_path else None,
                                                allow_simulation_test=True)
        r_prod = init_mod.compute_initial_pose(fix, heading, doc, extrinsics_doc,
                                               config=init_cfg, allow_simulation_test=False)
        bad_fix = dict(fix, position_valid=False, fix_type='NO_FIX', gga_quality=0)
        r_bad_fix = init_mod.compute_initial_pose(bad_fix, heading, doc, extrinsics_doc,
                                                  config=init_cfg, pcd_path=str(pcd_path) if pcd_path else None,
                                                  allow_simulation_test=True)
        relaxed_cfg = dict(heading_mode='relaxed', heading_max_std_deg=30.0,
                           heading_min_baseline_m=0.05,
                           heading_allowed_solution_types=['NARROW_INT', 'NARROW_FLOAT'])
        r_relaxed = init_mod.compute_initial_pose(fix, bad_heading, doc, extrinsics_doc,
                                                  config=relaxed_cfg,
                                                  pcd_path=str(pcd_path) if pcd_path else None,
                                                  allow_simulation_test=True)
        report['initial_pose_negative_checks'] = dict(
            low_quality_heading=dict(status=r_bad_h.get('status'), stage=r_bad_h.get('stage'),
                                     reasons=r_bad_h.get('reasons')),
            noisy_short_baseline_heading_relaxed=dict(
                status=r_relaxed.get('status'), stage=r_relaxed.get('stage'),
                reasons=r_relaxed.get('reasons'),
                yaw_source=(r_relaxed.get('diagnostics') or {}).get('yaw_source'),
                warnings=r_relaxed.get('warnings', []),
                position_error_m=(float(np.linalg.norm(
                    np.asarray(r_relaxed['pose']['position'], dtype=float) - p_map_true))
                    if r_relaxed.get('status') == 'POSE_READY' else None)),
            simulation_georef_in_production_mode=dict(status=r_prod.get('status'),
                                                       stage=r_prod.get('stage'),
                                                       reasons=r_prod.get('reasons')),
            no_fix=dict(status=r_bad_fix.get('status'), stage=r_bad_fix.get('stage'),
                        reasons=r_bad_fix.get('reasons')),
        )
        if out_path and write_outputs:
            geo_mod.write_georeference_yaml(doc, out_path / 'map_georeference_sim.yaml')
            matches = doc['registration'].get('matches') if 'matches' in doc['registration'] else None
            # re-run matching only to export matched trajectory CSV via the recorded mapping
            from .time_sync import match_gnss_to_lio
            prepared = []
            for s in data['lio_samples']:
                Rm = quat_to_rotmat(s['orientation'])
                pos_eq = ext_mod.antenna_equivalent_map_point(s['position'], Rm, tr)
                prepared.append(dict(s, position=pos_eq.tolist()))
            mres = match_gnss_to_lio(prepared, data['gnss_samples'], time_cfg)
            # attach regression R/t to export residuals
            reg_view = dict(doc['map_to_enu'], config=reg_cfg)
            reg_view['R'] = R_est.tolist(); reg_view['t'] = t_est.tolist()
            export_matched_csv(mres['matches'], reg_view, out_path / 'matched_trajectory.csv')
            write_scatter_png(out_path / 'alignment_preview.png', [
                {'points': [m['position_enu'] for m in mres['matches']], 'color': (220, 60, 60)},
                {'points': [m['position_map'] for m in mres['matches']], 'color': (60, 120, 220)},
            ])
            report['outputs'] = dict(
                georeference_sim=str(out_path / 'map_georeference_sim.yaml'),
                matched_trajectory_csv=str(out_path / 'matched_trajectory.csv'),
                alignment_preview_png=str(out_path / 'alignment_preview.png'),
                matched_samples=len(mres['matches']))
    report['success'] = bool(report.get('success')) and report.get('initial_pose_simulation', {}).get('status') == 'POSE_READY'
    return report, data, doc


def run_gate_checks(data, extrinsics_sim_path):
    """State-machine gate checks: outdoors-only, diagnostic-only, extrinsics, time, degenerate."""
    checks = {}
    extrinsics_doc = ext_mod.load_extrinsics(extrinsics_sim_path)
    lio = data['lio_samples']
    gnss = data['gnss_samples']
    origin = data['origin_geo']
    base_kwargs = dict(map_id='gate_test', map_version='GATE', pcd_path=None, map_frame='map',
                       origin_geodetic=origin, lio_samples=lio, gnss_samples=gnss,
                       mapping_session='TEST_SESSION')
    reg_cfg = dict(inlier_threshold_m=0.25, max_inlier_rmse_m=0.10,
                   max_inlier_p95_m=0.18, max_segment_rmse_m=0.20, min_inlier_ratio=0.7)
    time_cfg = dict(max_time_gap_s=0.3, max_gnss_latency_s=1.5)

    d_diag = geo_mod.build_georeference(data_source=DATA_SOURCE_DIAGNOSTIC,
                                        outdoor_session=False, extrinsics_doc=extrinsics_doc,
                                        **base_kwargs)
    checks['diagnostic_only_rejected'] = dict(
        status=d_diag['status'], reasons=d_diag['rejection_reasons'],
        ok=(d_diag['status'] == 'INSUFFICIENT_DATA' and 'diagnostic_only_data_not_eligible' in d_diag['rejection_reasons']))

    d_indoor = geo_mod.build_georeference(data_source=DATA_SOURCE_MAPPING,
                                          outdoor_session=False, extrinsics_doc=extrinsics_doc,
                                          **base_kwargs)
    checks['real_mapping_indoor_rejected_outdoor_only'] = dict(
        status=d_indoor['status'], reasons=d_indoor['rejection_reasons'],
        ok=(not d_indoor['valid'] and 'rtk_mapping_outdoor_only' in d_indoor['rejection_reasons']))

    template = ext_mod.load_extrinsics(_find_config_file('gnss_extrinsics.yaml'))
    d_ext_strict = geo_mod.build_georeference(data_source=DATA_SOURCE_MAPPING,
                                              outdoor_session=True, extrinsics_doc=template,
                                              allow_assumed_extrinsics=False, **base_kwargs)
    checks['extrinsics_unconfirmed_strict_mode'] = dict(
        status=d_ext_strict['status'], reasons=d_ext_strict['rejection_reasons'],
        ok=(d_ext_strict['status'] == 'EXTRINSICS_UNCONFIRMED'))
    # assumed-zero extrinsics allowed by default: use data generated with zero lever arm
    # so mismatch is purely about unconfirmed extrinsics records, not lever arm bias.
    zero_sim = json.loads(json.dumps(extrinsics_doc))
    zero_sim['primary_antenna']['translation_m'] = [0.0, 0.0, 0.0]
    zero_sim['primary_antenna']['uncertainty_m'] = [0.01, 0.01, 0.01]
    zero_sim['dual_antenna']['baseline_yaw_offset_deg'] = 0.0
    zero_sim['dual_antenna']['antenna1_to_antenna2_baseline_m'] = 0.5
    zero_data = build_simulation_data(zero_sim)
    # all-null UNCONFIRMED template: every offset falls back to explicit zero assumptions
    null_template = {
        'schema_version': 'rtk-stage1/extrinsics/1', 'status': 'UNCONFIRMED',
        'simulation_only': False,
        'primary_antenna': {'translation_m': None, 'uncertainty_m': None, 'confirmed': False},
        'lio_body_to_base_link': {'translation_m': None, 'rotation_xyzw': None, 'confirmed': False},
        'dual_antenna': {'antenna1_to_antenna2_baseline_m': None,
                         'baseline_yaw_offset_deg': None, 'confirmed': False},
    }
    d_assumed = geo_mod.build_georeference(
        map_id='gate_assumed_extrinsics', map_version='GATE', pcd_path=None, map_frame='map',
        origin_geodetic=origin, lio_samples=zero_data['lio_samples'],
        gnss_samples=zero_data['gnss_samples'], data_source=DATA_SOURCE_MAPPING,
        mapping_session='TEST_SESSION', outdoor_session=True, extrinsics_doc=null_template,
        registration_config=reg_cfg, time_config=time_cfg,
        allow_assumed_extrinsics=True)
    ok_assumed, reasons_assumed = geo_mod.validate_georeference(d_assumed, require_real=True)
    ok_assumed_strict, reasons_assumed_strict = geo_mod.validate_georeference(
        d_assumed, require_real=True, allow_assumed_extrinsics=False)
    checks['extrinsics_assumed_zero_allowed'] = dict(
        status=d_assumed['status'], reasons=d_assumed['rejection_reasons'],
        extrinsics_status=(d_assumed.get('extrinsics') or {}).get('status'),
        assumed_zero=(d_assumed.get('extrinsics') or {}).get('assumed_zero'),
        assumptions=d_assumed.get('assumptions', []),
        validate_ok=ok_assumed, validate_strict_ok=ok_assumed_strict,
        validate_strict_reasons=reasons_assumed_strict,
        ok=(d_assumed['status'] == 'VALID'
            and (d_assumed.get('extrinsics') or {}).get('assumed_zero') is True
            and ok_assumed and not ok_assumed_strict))

    # synthetic unit-test fixture: confirmed extrinsics derived from simulation values,
    # explicitly marked fixture_only; never written as a production map.
    fixture_ext = json.loads(json.dumps(extrinsics_doc))
    fixture_ext['status'] = 'CONFIRMED'
    fixture_ext['simulation_only'] = False
    fixture_ext['unit_test_fixture_only'] = True
    for key in ('primary_antenna', 'lio_body_to_base_link', 'dual_antenna'):
        fixture_ext[key]['confirmed'] = True
    d_time = geo_mod.build_georeference(data_source=DATA_SOURCE_MAPPING, outdoor_session=True,
                                        extrinsics_doc=fixture_ext,
                                        time_config=dict(time_cfg, min_clock_samples=100000),
                                        registration_config=reg_cfg, **base_kwargs)
    checks['time_sync_invalid'] = dict(
        status=d_time['status'], reasons=d_time['rejection_reasons'],
        ok=(d_time['status'] == 'TIME_SYNC_INVALID'))

    # degenerate: collinear trajectory (10 Hz LIO, 1 Hz GNSS)
    line_lio, line_gnss = [], []
    for i in range(600):
        tau = i * 0.1
        te = data['epoch_base'] + tau
        line_lio.append(dict(header_stamp_s=te - 1797050000.0, receive_epoch_s=te + 0.006,
                             position=[float(tau), 0.0, 0.0], orientation=[0, 0, 0, 1]))
    for k in range(60):
        te = data['epoch_base'] + k
        line_gnss.append(dict(gnss_time=format_iso_utc(te), receive_epoch_s=te + 0.35,
                              position_enu=[float(k), 0.0, 0.0], fix_type='RTK_FIXED',
                              position_valid=True, diff_age_s=1.0, hdop=1.0))
    d_deg = geo_mod.build_georeference(map_id='gate_degenerate', map_version='GATE',
                                       pcd_path=None, map_frame='map', origin_geodetic=origin,
                                       lio_samples=line_lio, gnss_samples=line_gnss,
                                       data_source=DATA_SOURCE_MAPPING, mapping_session='TEST_SESSION',
                                       outdoor_session=True, extrinsics_doc=fixture_ext,
                                       registration_config=reg_cfg, time_config=time_cfg)
    checks['degenerate_trajectory_rejected'] = dict(
        status=d_deg['status'], reasons=d_deg['rejection_reasons'],
        ok=(d_deg['status'] == 'DEGENERATE_TRAJECTORY'))

    # valid state-machine path (fixture only, not a production artifact)
    d_valid = geo_mod.build_georeference(data_source=DATA_SOURCE_MAPPING, outdoor_session=True,
                                         extrinsics_doc=fixture_ext,
                                         registration_config=reg_cfg, time_config=time_cfg,
                                         **base_kwargs)
    ok_val, val_reasons = geo_mod.validate_georeference(d_valid, require_real=True)
    checks['valid_path_fixture_only'] = dict(
        status=d_valid['status'], reasons=d_valid['rejection_reasons'],
        fixture_only=True, validate_ok=ok_val, validate_reasons=val_reasons,
        ok=(d_valid['status'] == 'VALID' and ok_val))

    # pcd hash mismatch detection on valid path (synthetic temp file content mismatch)
    import tempfile
    d_valid['pcd']['sha256'] = '0' * 64
    with tempfile.NamedTemporaryFile(suffix='.pcd') as tmp:
        tmp.write(b'pcd content mismatch fixture')
        tmp.flush()
        ok_bad, bad_reasons = geo_mod.validate_georeference(d_valid, pcd_path=tmp.name, require_real=True)
    checks['pcd_sha_mismatch_detected'] = dict(
        validate_ok=ok_bad, reasons=bad_reasons,
        ok=(not ok_bad and 'pcd_sha256_mismatch' in bad_reasons))
    return checks
