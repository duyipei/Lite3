"""RTK auto initial-pose computation (pure logic; publishing handled by node)."""
import math
import numpy as np

from . import DATA_SOURCE_SIMULATION
from . import extrinsics as ext_mod
from . import geodesy
from . import georeference as geo_mod
from .heading import heading_quality_check, heading_to_enu_yaw_deg, heading_to_enu_yaw_rad
from .transforms import rotz, rotmat_to_quat

DEFAULT_CONFIG = dict(
    require_fix_type='RTK_FIXED',
    # relaxed (default, practical for constrained hardware) | strict | fallback
    heading_mode='relaxed',
    heading_max_std_deg=30.0,
    heading_min_baseline_m=0.05,
    heading_allowed_solution_types=['NARROW_INT', 'NARROW_FLOAT'],
    strict_heading_max_std_deg=5.0,
    strict_heading_min_baseline_m=0.2,
    strict_heading_allowed_solution_types=['NARROW_INT'],
    require_solution_types=True,
    allow_assumed_extrinsics=True,
    assumed_antenna_uncertainty_m=0.5,
    fallback_map_yaw_deg=None,
    fallback_yaw_uncertainty_deg=45.0,
    level_uncertainty_deg=5.0,
    max_fix_age_s=5.0,
)


def compute_initial_pose(fix, heading, georef_doc, extrinsics_doc, config=None,
                         pcd_path=None, allow_simulation_test=False):
    """Compute base_link pose in the factory NDT map frame from RTK fix + heading.

    Returns dict(status='POSE_READY'|'REFUSED', reasons=[...], pose=...).
    Never invents yaw (no yaw=0 fallback, never uses course-over-ground).
    """
    cfg = dict(DEFAULT_CONFIG)
    if config:
        cfg.update(config)
    reasons = []
    # 1. georeference validity (production expects VALID real outdoor; test expects SIMULATION_ONLY)
    ok, geo_reasons = geo_mod.validate_georeference(
        georef_doc, pcd_path=pcd_path, extrinsics_doc=None,
        require_real=(not allow_simulation_test),
        allow_simulation_test=allow_simulation_test,
        allow_assumed_extrinsics=cfg['allow_assumed_extrinsics'])
    if not ok:
        return dict(status='REFUSED', stage='georeference', reasons=geo_reasons, pose=None)
    # 2. extrinsics (assumed-zero policy allowed by default; recorded in diagnostics)
    try:
        transforms = ext_mod.get_transforms(
            extrinsics_doc if isinstance(extrinsics_doc, dict) else {},
            allow_simulation=allow_simulation_test,
            allow_assumed=(cfg['allow_assumed_extrinsics'] and not allow_simulation_test))
    except ext_mod.ExtrinsicsError as exc:
        return dict(status='REFUSED', stage='extrinsics',
                    reasons=['extrinsics_unconfirmed'], message=str(exc), pose=None)
    if transforms['simulation_only'] and not allow_simulation_test:
        return dict(status='REFUSED', stage='extrinsics',
                    reasons=['simulation_extrinsics_forbidden'], pose=None)
    # 3. fix validity
    if not isinstance(fix, dict):
        return dict(status='REFUSED', stage='fix', reasons=['fix_missing'], pose=None)
    if fix.get('position_valid') is not True:
        reasons.append('fix_invalid')
    fix_type = fix.get('fix_type')
    if cfg['require_fix_type'] and fix_type != cfg['require_fix_type']:
        reasons.append('fix_type_not_required')
    if fix.get('gga_quality') is not None and fix.get('gga_quality') != 4 and cfg['require_fix_type'] == 'RTK_FIXED':
        reasons.append('gga_quality_not_fixed')
    lat = fix.get('latitude_deg')
    lon = fix.get('longitude_deg')
    h = fix.get('ellipsoid_height_m')
    if h is None:
        h = fix.get('ellipsoid_height')
    for name, val in (('latitude_deg', lat), ('longitude_deg', lon), ('ellipsoid_height_m', h)):
        if val is None:
            reasons.append(name + '_missing')
        else:
            try:
                if not math.isfinite(float(val)):
                    reasons.append(name + '_invalid')
            except (TypeError, ValueError):
                reasons.append(name + '_invalid')
    if reasons:
        return dict(status='REFUSED', stage='fix', reasons=sorted(set(reasons)), pose=None)
    # 4. heading validity/quality.
    # Default relaxed mode: dual-antenna heading with baseline ~8 cm and noisy std is
    # still used as a rough initial yaw (NDT refines it). Warnings + larger covariance
    # are recorded. Strict mode keeps the old 5 deg / 0.2 m gates. Optional fallback
    # map yaw can be configured when heading is unusable entirely.
    if not isinstance(heading, dict):
        heading = {}
    mode = str(cfg.get('heading_mode') or 'relaxed').lower()
    h_reasons = []
    heading_usable = False
    if mode == 'fallback':
        heading_usable = False
        h_reasons = ['heading_mode_fallback']
    else:
        if mode == 'strict':
            max_std = float(cfg['strict_heading_max_std_deg'])
            min_base = float(cfg['strict_heading_min_baseline_m'])
            allowed_types = tuple(cfg['strict_heading_allowed_solution_types'] or ())
        else:
            max_std = float(cfg['heading_max_std_deg'])
            min_base = float(cfg['heading_min_baseline_m'])
            allowed_types = tuple(cfg['heading_allowed_solution_types'] or ())
        heading_usable, h_reasons = heading_quality_check(
            heading.get('valid'),
            heading.get('heading_std_deg'),
            heading.get('baseline_length_m'),
            solution_status=heading.get('solution_status'),
            solution_type=heading.get('solution_type'),
            max_std_deg=max_std,
            min_baseline_m=min_base,
            allowed_solution_types=allowed_types,
            require_solution=cfg['require_solution_types'])
    fallback_yaw = cfg.get('fallback_map_yaw_deg')
    use_fallback = False
    if not heading_usable:
        if fallback_yaw is not None:
            try:
                fallback_yaw = float(fallback_yaw)
                if math.isfinite(fallback_yaw):
                    use_fallback = True
            except (TypeError, ValueError):
                pass
        if not use_fallback:
            return dict(status='REFUSED', stage='heading', reasons=h_reasons or ['heading_not_usable'], pose=None)
    # 5. coordinate conversion
    origin = georef_doc['enu_origin']
    origin_geo = (float(origin['latitude_deg']), float(origin['longitude_deg']),
                  float(origin['height_ellipsoid_m']))
    antenna_enu = geodesy.geodetic_to_enu(float(lat), float(lon), float(h), origin_geo)
    R_map_enu = np.asarray(georef_doc['map_to_enu']['rotation_matrix'], dtype=float).reshape(3, 3)
    t_map_enu = np.asarray(georef_doc['map_to_enu']['translation_m'], dtype=float).reshape(3)
    warnings = list(transforms.get('warnings', []))
    assumptions = list(transforms.get('assumptions', []))
    if transforms.get('assumed_zero'):
        assumptions.append('extrinsics_unconfirmed_used_with_recorded_assumptions')
        warnings.append('initial_pose_uses_unconfirmed_extrinsics_with_assumptions')
    if use_fallback:
        yaw_enu_deg = None
        R_map_base = rotz(math.radians(fallback_yaw))
        R_enu_base = R_map_enu @ R_map_base
        base_enu = antenna_enu - R_enu_base @ transforms['t_base_antenna']
        p_map_base = R_map_enu.T @ (base_enu - t_map_enu)
        q_map_base = rotmat_to_quat(R_map_base)
        yaw_var = math.radians(float(cfg['fallback_yaw_uncertainty_deg'])) ** 2
        yaw_source = 'fallback_map_yaw'
        yaw_enu_rad = math.atan2(R_enu_base[1, 0], R_enu_base[0, 0])
        yaw_enu_deg = math.degrees(yaw_enu_rad)
        warnings.append('heading_unusable_fallback_map_yaw_used')
        assumptions.append('fallback_map_yaw_configured')
    else:
        yaw_enu_deg = heading_to_enu_yaw_deg(heading.get('heading_deg'), transforms['baseline_yaw_offset_deg'])
        yaw_enu_rad = heading_to_enu_yaw_rad(heading.get('heading_deg'), transforms['baseline_yaw_offset_deg'])
        R_enu_base = rotz(yaw_enu_rad)
        base_enu = antenna_enu - R_enu_base @ transforms['t_base_antenna']
        p_map_base = R_map_enu.T @ (base_enu - t_map_enu)
        R_map_base = R_map_enu.T @ R_enu_base
        q_map_base = rotmat_to_quat(R_map_base)
        yaw_var = math.radians(float(heading.get('heading_std_deg'))) ** 2
        yaw_source = 'dual_antenna_heading'
        if mode == 'relaxed':
            warnings.append('relaxed_dual_antenna_heading_used')
            assumptions.append('heading_used_with_relaxed_thresholds')
        if transforms['baseline_yaw_offset_deg'] == 0.0 and not transforms.get('simulation_only'):
            warnings.append('heading_install_yaw_offset_assumed_zero')
    # 6. covariance from receiver-reported ENU covariance + heading std (no fabrication)
    cov_enu_diag = fix.get('position_covariance_enu_diag')
    if cov_enu_diag is None and fix.get('position_covariance') is not None:
        try:
            arr = np.asarray(fix['position_covariance'], dtype=float).reshape(-1)
            if arr.size == 9:
                cov_enu_diag = [float(arr[0]), float(arr[4]), float(arr[8])]
            elif arr.size == 3:
                cov_enu_diag = [float(v) for v in arr]
        except (TypeError, ValueError):
            cov_enu_diag = None
    if cov_enu_diag is not None and len(cov_enu_diag) == 3 and all(
            math.isfinite(float(v)) and float(v) >= 0 for v in cov_enu_diag):
        C_enu = np.diag([float(v) for v in cov_enu_diag])
        C_map = R_map_enu.T @ C_enu @ R_map_enu
        cov_source = 'receiver_reported_covariance_rotated_to_map'
    else:
        C_map = np.zeros((3, 3))
        cov_source = 'unavailable_zero'
    if transforms.get('assumed_zero'):
        # Explicit uncertainty for unconfirmed lever arm / body offset.
        ant_unc = transforms.get('antenna_uncertainty_m')
        if ant_unc is not None:
            u = np.asarray(ant_unc, dtype=float).reshape(3)
            C_map = C_map + np.diag(u ** 2)
            cov_source += '+configured_antenna_uncertainty'
        else:
            C_map = C_map + np.eye(3) * float(cfg['assumed_antenna_uncertainty_m']) ** 2
            cov_source += '+assumed_lever_arm_uncertainty'
    level_var = math.radians(float(cfg['level_uncertainty_deg'])) ** 2
    cov6 = np.zeros((6, 6))
    cov6[0:3, 0:3] = C_map
    cov6[3, 3] = level_var
    cov6[4, 4] = level_var
    cov6[5, 5] = yaw_var
    return dict(
        status='POSE_READY', stage='ready', reasons=[],
        pose=dict(position=p_map_base.tolist(), orientation_xyzw=q_map_base.tolist()),
        pose_matrix_4x4=[
            [float(R_map_base[0, 0]), float(R_map_base[0, 1]), float(R_map_base[0, 2]), float(p_map_base[0])],
            [float(R_map_base[1, 0]), float(R_map_base[1, 1]), float(R_map_base[1, 2]), float(p_map_base[1])],
            [float(R_map_base[2, 0]), float(R_map_base[2, 1]), float(R_map_base[2, 2]), float(p_map_base[2])],
            [0.0, 0.0, 0.0, 1.0],
        ],
        covariance_6x6=cov6.tolist(),
        warnings=warnings,
        assumptions=assumptions,
        diagnostics=dict(
            yaw_enu_deg=yaw_enu_deg,
            yaw_source=yaw_source,
            heading_mode=mode,
            heading_used_deg=(float(heading.get('heading_deg')) if heading.get('heading_deg') is not None else None),
            heading_std_deg=(float(heading.get('heading_std_deg')) if heading.get('heading_std_deg') is not None else None),
            heading_rejection_reasons=h_reasons,
            fallback_map_yaw_deg=(fallback_yaw if use_fallback else None),
            enu_antenna_m=antenna_enu.tolist(),
            enu_base_m=base_enu.tolist(),
            lever_arm_base_m=transforms['t_base_antenna'].tolist(),
            baseline_yaw_offset_deg=transforms['baseline_yaw_offset_deg'],
            extrinsics_status=transforms['status'],
            extrinsics_assumed_zero=bool(transforms.get('assumed_zero', False)),
            extrinsics_unconfirmed=bool(transforms.get('unconfirmed', False)),
            extrinsics_sources=transforms.get('sources'),
            fix_type=fix_type,
            georeference_status=georef_doc.get('status'),
            georeference_data_source=georef_doc.get('data_source'),
            covariance_source=cov_source,
            level_uncertainty_note='roll/pitch variance uses configurable level assumption, not receiver data',
            course_over_ground_used=False,
            warnings=warnings,
            assumptions=assumptions,
        ),
        config=dict(cfg),
        simulation_test=bool(allow_simulation_test),
    )


def pose_with_covariance_stamped(pose_result, stamp_sec, frame_id='map'):
    if pose_result.get('status') != 'POSE_READY':
        return None
    sec = int(stamp_sec)
    nanosec = int(round((float(stamp_sec) - sec) * 1e9))
    if nanosec >= 1000000000:
        sec += 1
        nanosec -= 1000000000
    pos = pose_result['pose']['position']
    ori = pose_result['pose']['orientation_xyzw']
    return dict(
        header=dict(stamp=dict(sec=sec, nanosec=nanosec), frame_id=frame_id),
        pose=dict(
            pose=dict(
                position=dict(x=float(pos[0]), y=float(pos[1]), z=float(pos[2])),
                orientation=dict(x=float(ori[0]), y=float(ori[1]), z=float(ori[2]), w=float(ori[3])),
            ),
            covariance=[float(v) for v in np.asarray(pose_result['covariance_6x6'], dtype=float).reshape(36)],
        ),
    )
