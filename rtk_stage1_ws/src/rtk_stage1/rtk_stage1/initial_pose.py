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
    heading_max_std_deg=5.0,
    heading_min_baseline_m=0.2,
    heading_allowed_solution_types=['NARROW_INT'],
    require_solution_types=True,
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
        allow_simulation_test=allow_simulation_test)
    if not ok:
        return dict(status='REFUSED', stage='georeference', reasons=geo_reasons, pose=None)
    # 2. extrinsics
    try:
        transforms = ext_mod.get_transforms(extrinsics_doc, allow_simulation=allow_simulation_test)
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
    # 4. heading validity/quality (never use course_over_ground or yaw=0)
    if not isinstance(heading, dict):
        return dict(status='REFUSED', stage='heading', reasons=['heading_missing'], pose=None)
    usable, h_reasons = heading_quality_check(
        heading.get('valid'),
        heading.get('heading_std_deg'),
        heading.get('baseline_length_m'),
        solution_status=heading.get('solution_status'),
        solution_type=heading.get('solution_type'),
        max_std_deg=cfg['heading_max_std_deg'],
        min_baseline_m=cfg['heading_min_baseline_m'],
        allowed_solution_types=tuple(cfg['heading_allowed_solution_types'] or ()),
        require_solution=cfg['require_solution_types'])
    if not usable:
        return dict(status='REFUSED', stage='heading', reasons=h_reasons, pose=None)
    # 5. coordinate conversion
    origin = georef_doc['enu_origin']
    origin_geo = (float(origin['latitude_deg']), float(origin['longitude_deg']),
                  float(origin['height_ellipsoid_m']))
    antenna_enu = geodesy.geodetic_to_enu(float(lat), float(lon), float(h), origin_geo)
    R_map_enu = np.asarray(georef_doc['map_to_enu']['rotation_matrix'], dtype=float).reshape(3, 3)
    t_map_enu = np.asarray(georef_doc['map_to_enu']['translation_m'], dtype=float).reshape(3)
    yaw_enu_deg = heading_to_enu_yaw_deg(heading['heading_deg'], transforms['baseline_yaw_offset_deg'])
    yaw_enu_rad = heading_to_enu_yaw_rad(heading['heading_deg'], transforms['baseline_yaw_offset_deg'])
    R_enu_base = rotz(yaw_enu_rad)
    base_enu = antenna_enu - R_enu_base @ transforms['t_base_antenna']
    p_map_base = R_map_enu.T @ (base_enu - t_map_enu)
    R_map_base = R_map_enu.T @ R_enu_base
    q_map_base = rotmat_to_quat(R_map_base)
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
    yaw_var = math.radians(float(heading.get('heading_std_deg'))) ** 2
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
        diagnostics=dict(
            yaw_enu_deg=yaw_enu_deg,
            enu_antenna_m=antenna_enu.tolist(),
            enu_base_m=base_enu.tolist(),
            lever_arm_base_m=transforms['t_base_antenna'].tolist(),
            baseline_yaw_offset_deg=transforms['baseline_yaw_offset_deg'],
            heading_used_deg=float(heading['heading_deg']),
            heading_std_deg=float(heading['heading_std_deg']),
            fix_type=fix_type,
            georeference_status=georef_doc.get('status'),
            georeference_data_source=georef_doc.get('data_source'),
            covariance_source=cov_source,
            level_uncertainty_note='roll/pitch variance uses configurable level assumption, not receiver data',
            course_over_ground_used=False,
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
