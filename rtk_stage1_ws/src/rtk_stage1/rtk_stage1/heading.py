"""UM982 dual-antenna heading conversion and quality gating."""
import math
from .transforms import wrap_deg, rotz, quat_to_rotmat

# Heading definition in the RTK snapshot:
# heading_deg is clockwise from true north of the ANT1 -> ANT2 baseline vector.
# In ENU (x east, y north, z up), a clockwise-from-north heading H corresponds to
# a right-handed yaw about +z of (90 - H) degrees.


def forward_heading_deg(heading_deg, install_yaw_offset_deg=0.0):
    """Direction the robot nose points, clockwise from true north."""
    return wrap_deg(float(heading_deg) + float(install_yaw_offset_deg or 0.0))


def heading_to_enu_yaw_deg(heading_deg, install_yaw_offset_deg=0.0):
    """Vehicle yaw in ENU (radians, right-handed about +z, zero at east)."""
    return wrap_deg(90.0 - forward_heading_deg(heading_deg, install_yaw_offset_deg))


def heading_to_enu_yaw_rad(heading_deg, install_yaw_offset_deg=0.0):
    return math.radians(heading_to_enu_yaw_deg(heading_deg, install_yaw_offset_deg))


def map_orientation_from_enu_yaw(yaw_enu_rad, R_map_to_enu):
    """Orientation of a level base frame expressed in map coordinates.

    p_ENU = R_map_to_enu * p_MAP + t. A level robot with ENU yaw psi has
    R_enu_base = Rz(psi); hence R_map_base = R_map_to_enu^T * Rz(psi).
    Returns 3x3 rotation matrix.
    """
    R_map_to_enu = rotz(0.0) @ __import__('numpy').asarray(R_map_to_enu, dtype=float)
    return R_map_to_enu.T @ rotz(yaw_enu_rad)


def heading_quality_check(heading_valid, heading_std_deg, baseline_length_m,
                          solution_status=None, solution_type=None,
                          max_std_deg=5.0, min_baseline_m=0.2,
                          allowed_solution_types=('NARROW_INT',), require_solution=True):
    """Return (usable, reasons). Never assumes invalid heading means zero yaw."""
    reasons = []
    if heading_valid is not True:
        reasons.append('heading_not_valid')
    if heading_std_deg is None:
        reasons.append('heading_std_missing')
    else:
        try:
            if not math.isfinite(float(heading_std_deg)) or float(heading_std_deg) > float(max_std_deg):
                reasons.append('heading_std_too_large')
        except (TypeError, ValueError):
            reasons.append('heading_std_invalid')
    if baseline_length_m is None:
        reasons.append('baseline_length_missing')
    else:
        try:
            if not math.isfinite(float(baseline_length_m)) or float(baseline_length_m) < float(min_baseline_m):
                reasons.append('baseline_too_short')
        except (TypeError, ValueError):
            reasons.append('baseline_invalid')
    if require_solution:
        if solution_status is not None and str(solution_status).upper() not in ('SOL_COMPUTED', 'SOLUTION_COMPUTED'):
            reasons.append('heading_solution_status_not_computed')
        if allowed_solution_types and solution_type is not None and str(solution_type) not in tuple(allowed_solution_types):
            reasons.append('heading_solution_type_not_allowed')
    return (len(reasons) == 0, reasons)
