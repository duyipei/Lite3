"""GNSS antenna / LIO body extrinsics handling. Never fabricates values."""
import math
from pathlib import Path
import numpy as np
import yaml

from .transforms import quat_normalize, quat_to_rotmat, quat_multiply, quat_conjugate


class ExtrinsicsError(Exception):
    pass


def load_extrinsics(path):
    path = Path(path)
    with path.open('r') as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ExtrinsicsError('extrinsics file is not a mapping: %s' % path)
    if data.get('schema_version') not in (None, 'rtk-stage1/extrinsics/1'):
        raise ExtrinsicsError('unsupported extrinsics schema_version: %r' % data.get('schema_version'))
    data['_source_path'] = str(path)
    return data


def _finite_vec(value, n, name):
    if not isinstance(value, (list, tuple)) or len(value) != n:
        return False
    try:
        return all(math.isfinite(float(v)) for v in value)
    except (TypeError, ValueError):
        return False


def extrinsics_status(extr):
    """Classify an extrinsics document.

    Returns dict(status, simulation_only, usable_for_real_mapping,
                usable_for_simulation, reasons).
    """
    reasons = []
    structural = []
    simulation_only = bool(extr.get('simulation_only', False))
    raw_status = str(extr.get('status', 'UNCONFIRMED')).upper()
    primary = extr.get('primary_antenna') or {}
    lio = extr.get('lio_body_to_base_link') or {}
    dual = extr.get('dual_antenna') or {}
    if not _finite_vec(primary.get('translation_m'), 3, 'primary_antenna.translation_m'):
        structural.append('primary_antenna_translation_missing')
    if primary.get('confirmed') is not True:
        reasons.append('primary_antenna_not_confirmed')
    if not _finite_vec(lio.get('translation_m'), 3, 'lio_body_to_base_link.translation_m'):
        structural.append('lio_body_to_base_link_translation_missing')
    if not _finite_vec(lio.get('rotation_xyzw'), 4, 'lio_body_to_base_link.rotation_xyzw'):
        structural.append('lio_body_to_base_link_rotation_missing')
    else:
        q = np.asarray(lio['rotation_xyzw'], dtype=float)
        if abs(float(np.linalg.norm(q)) - 1.0) > 1e-3:
            structural.append('lio_body_to_base_link_rotation_not_unit')
    if lio.get('confirmed') is not True:
        reasons.append('lio_body_to_base_link_not_confirmed')
    if dual.get('baseline_yaw_offset_deg') is None:
        structural.append('dual_antenna_baseline_yaw_offset_missing')
    else:
        try:
            if not math.isfinite(float(dual['baseline_yaw_offset_deg'])):
                structural.append('dual_antenna_baseline_yaw_offset_invalid')
        except (TypeError, ValueError):
            structural.append('dual_antenna_baseline_yaw_offset_invalid')
    if dual.get('confirmed') is not True:
        reasons.append('dual_antenna_not_confirmed')
    reasons = structural + reasons

    if simulation_only:
        # Explicit synthetic values for algorithm tests only.
        sim_usable = raw_status in ('SIMULATION_ONLY', 'UNCONFIRMED', 'SIMULATION_CONFIRMED') and not structural
        return dict(status=raw_status, simulation_only=True,
                    usable_for_real_mapping=False,
                    usable_for_simulation=sim_usable,
                    reasons=([] if sim_usable else structural))

    real_usable = (raw_status == 'CONFIRMED' and not reasons)
    if raw_status != 'CONFIRMED':
        reasons.insert(0, 'extrinsics_status_%s' % raw_status.lower())
    return dict(status=raw_status, simulation_only=False,
                usable_for_real_mapping=real_usable,
                usable_for_simulation=False,
                reasons=([] if real_usable else reasons))


def get_transforms(extr, allow_simulation=False, allow_assumed=False):
    """Return numeric extrinsics or raise ExtrinsicsError.

    body_in_base_link is the pose of the LIO body frame expressed in base_link:
      p_base = R_base_body * p_body + t_base_body
    primary_antenna.translation_m is the antenna phase center in base_link.

    allow_assumed=True (practical default for constrained hardware): if the
    extrinsics are UNCONFIRMED/incomplete, explicit zero-offset assumptions are
    used and flagged (assumed_zero=True) instead of refusing. No measured values
    are fabricated; supplied numeric fields are still honored.
    """
    st = extrinsics_status(extr)
    assumed_zero = False
    missing_fields = []
    if st['simulation_only']:
        if not allow_simulation:
            raise ExtrinsicsError('simulation extrinsics are not allowed for production use')
        if not st['usable_for_simulation']:
            raise ExtrinsicsError('simulation extrinsics incomplete: ' + ','.join(st['reasons']))
    elif not st['usable_for_real_mapping']:
        if not allow_assumed:
            raise ExtrinsicsError('extrinsics UNCONFIRMED/incomplete: ' + ','.join(st['reasons']))
        assumed_zero = True
        missing_fields = list(st['reasons'])
    primary = extr.get('primary_antenna') or {}
    lio = extr.get('lio_body_to_base_link') or {}
    dual = extr.get('dual_antenna') or {}
    def _vec_or(value, n, default):
        if _finite_vec(value, n, 'x'):
            return np.asarray(value, dtype=float)
        return np.asarray(default, dtype=float)
    t_antenna = _vec_or(primary.get('translation_m'), 3, [0.0, 0.0, 0.0])
    t_body = _vec_or(lio.get('translation_m'), 3, [0.0, 0.0, 0.0])
    if _finite_vec(lio.get('rotation_xyzw'), 4, 'x'):
        q_body = quat_normalize(lio['rotation_xyzw'])
    else:
        q_body = quat_normalize([0.0, 0.0, 0.0, 1.0])
    offset_val = dual.get('baseline_yaw_offset_deg')
    offset_missing = True
    try:
        if offset_val is not None and math.isfinite(float(offset_val)):
            offset = float(offset_val)
            offset_missing = False
        else:
            offset = 0.0
    except (TypeError, ValueError):
        offset = 0.0
    if _finite_vec(primary.get('uncertainty_m'), 3, 'u'):
        ant_unc = np.asarray(primary['uncertainty_m'], dtype=float).reshape(3)
    elif assumed_zero:
        ant_unc = None
    else:
        ant_unc = None
    warnings = []
    assumptions = []
    if assumed_zero:
        warnings.append('extrinsics_unconfirmed_using_assumed_or_estimated_offsets')
        assumptions.append('extrinsics_confirmed_false')
        if _finite_vec(primary.get('translation_m'), 3, 'x'):
            assumptions.append('primary_antenna_offset_unconfirmed_from_config')
        else:
            assumptions.append('primary_antenna_offset_assumed_zero')
        if _finite_vec(lio.get('translation_m'), 3, 'x') and _finite_vec(lio.get('rotation_xyzw'), 4, 'x'):
            assumptions.append('lio_body_to_base_link_unconfirmed_from_config')
        else:
            assumptions.append('lio_body_to_base_link_assumed_identity')
        if offset_missing:
            assumptions.append('dual_antenna_yaw_offset_assumed_zero')
        else:
            assumptions.append('dual_antenna_yaw_offset_unconfirmed_from_config')
    sources = {
        'primary_antenna': primary.get('source'),
        'lio_body_to_base_link': lio.get('source'),
        'dual_antenna': dual.get('source'),
    }
    return dict(
        simulation_only=st['simulation_only'],
        status=('ASSUMED_ZERO_UNCONFIRMED' if assumed_zero else st['status']),
        sources=sources,
        assumed_zero=assumed_zero,
        unconfirmed=bool(assumed_zero or st['status'] != 'CONFIRMED'),
        missing_fields=missing_fields,
        assumptions=assumptions,
        warnings=warnings,
        t_base_antenna=t_antenna,
        antenna_uncertainty_m=ant_unc,
        t_base_body=t_body,
        q_base_body=q_body,
        baseline_yaw_offset_deg=offset,
        baseline_length_m=(float(dual['antenna1_to_antenna2_baseline_m'])
                           if dual.get('antenna1_to_antenna2_baseline_m') is not None else None),
    )


def antenna_equivalent_map_point(p_map_body, R_map_body, transforms):
    """Map-frame point whose rigid transform equals the RTK antenna position.

    p_eq = p_map_body + R_map_body * R_base_body^T * (t_base_antenna - t_base_body)
    """
    R_base_body = quat_to_rotmat(transforms['q_base_body'])
    offset_body = R_base_body.T @ (transforms['t_base_antenna'] - transforms['t_base_body'])
    return np.asarray(p_map_body, dtype=float).reshape(3) + np.asarray(R_map_body, dtype=float) @ offset_body


def base_in_map_from_body(p_map_body, q_map_body, transforms):
    """Pose of base_link in map frame from LIO body pose in map frame."""
    R_map_body = quat_to_rotmat(q_map_body)
    R_base_body = quat_to_rotmat(transforms['q_base_body'])
    R_map_base = R_map_body @ R_base_body.T
    # base origin in body coordinates = -R_base_body^T t_base_body
    p_map_base = np.asarray(p_map_body, dtype=float).reshape(3) + R_map_body @ (
        -R_base_body.T @ transforms['t_base_body'])
    from .transforms import rotmat_to_quat
    return p_map_base, rotmat_to_quat(R_map_base)


def write_template(path):
    content = '''schema_version: rtk-stage1/extrinsics/1
status: UNCONFIRMED
simulation_only: false
base_link_frame: base_link
lio_body_frame: body
# base_link -> GNSS primary antenna phase center; measure on the real robot.
primary_antenna:
  frame: base_link
  translation_m: null
  uncertainty_m: null
  confirmed: false
# pose of the Faster-LIO body (IMU) frame expressed in base_link.
lio_body_to_base_link:
  translation_m: null
  rotation_xyzw: null
  confirmed: false
# UM982 dual-antenna baseline installation.
dual_antenna:
  antenna1_to_antenna2_baseline_m: null
  # forward_heading_clockwise_from_north = heading_deg + baseline_yaw_offset_deg
  baseline_yaw_offset_deg: null
  heading_definition: clockwise_true_north_ANT1_to_ANT2
  confirmed: false
'''
    Path(path).write_text(content)
