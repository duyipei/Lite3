"""Map georeference state machine and document builder.

Statuses follow the stage-1 specification:
UNINITIALIZED, INSUFFICIENT_DATA, DEGENERATE_TRAJECTORY, EXTRINSICS_UNCONFIRMED,
TIME_SYNC_INVALID, ALIGNMENT_FAILED, SIMULATION_ONLY, VALID.
"""
import datetime
import hashlib
import math
import os
from pathlib import Path

import numpy as np
import yaml

from . import (DATA_SOURCE_DIAGNOSTIC, DATA_SOURCE_MAPPING, DATA_SOURCE_SIMULATION,
               OUTDOOR_ONLY_RULE)
from . import extrinsics as ext_mod
from . import geodesy
from . import registration as reg_mod
from . import time_sync
from .transforms import rotmat_to_quat, quat_to_rotmat

SCHEMA_VERSION = 'rtk-stage1/map_georeference/1'
EXTRINSICS_SCHEMA = 'rtk-stage1/extrinsics/1'
STATUSES = ('UNINITIALIZED', 'INSUFFICIENT_DATA', 'DEGENERATE_TRAJECTORY',
            'EXTRINSICS_UNCONFIRMED', 'TIME_SYNC_INVALID', 'ALIGNMENT_FAILED',
            'SIMULATION_ONLY', 'VALID')


def utc_now_iso():
    return datetime.datetime.utcnow().strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3] + 'Z'


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def _base_doc(map_id, map_version, pcd_path, map_frame, origin, data_source,
              mapping_session, outdoor_session):
    pcd_sha = None
    pcd_bytes = None
    if pcd_path:
        p = Path(pcd_path)
        if p.is_file():
            pcd_sha = sha256_file(p)
            pcd_bytes = p.stat().st_size
    lat, lon, h = [float(v) for v in origin]
    return {
        'schema_version': SCHEMA_VERSION,
        'map_id': map_id,
        'map_version': map_version,
        'created_at_utc': utc_now_iso(),
        'pcd': {'path': str(pcd_path) if pcd_path else None, 'sha256': pcd_sha,
                'bytes': pcd_bytes},
        'map_coordinate_frame': map_frame,
        'map_frame_note': ('Factory NDT map frame equals the Faster-LIO map (camera_init) '
                           'coordinates stored in the PCD; /initialpose uses this frame.'),
        'datum': {'name': 'WGS84', 'reference_epoch': geodesy.WGS84_REFERENCE_EPOCH,
                  'reference_epoch_note': 'Service-marked reference epoch (Qianxun configuration); '
                                          'not a measured epoch. Ensure it matches the correction '
                                          'service used outdoors.'},
        'enu_origin': {'latitude_deg': lat, 'longitude_deg': lon,
                       'height_ellipsoid_m': h},
        'map_to_enu': None,
        'enu_to_map': None,
        'extrinsics': None,
        'time_sync': None,
        'registration': None,
        'data_source': data_source,
        'mapping_session': mapping_session,
        'outdoor_session': bool(outdoor_session),
        'georeference_eligible': False,
        'simulation_only': (data_source == DATA_SOURCE_SIMULATION),
        'status': 'UNINITIALIZED',
        'valid': False,
        'valid_for_simulation_test': False,
        'rejection_reasons': [],
        'assumptions': [],
        'warnings': [],
        'notes': [],
    }


def _finish(doc, status, reasons=None, message=None):
    doc['status'] = status
    doc['valid'] = (status == 'VALID')
    doc['valid_for_simulation_test'] = (status == 'SIMULATION_ONLY')
    doc['rejection_reasons'] = list(reasons or [])
    if message:
        doc['status_message'] = message
    return doc


def build_georeference(map_id, map_version, pcd_path, map_frame,
                       origin_geodetic, lio_samples, gnss_samples,
                       data_source, mapping_session=None, outdoor_session=False,
                       extrinsics_doc=None, extrinsics_meta=None,
                       registration_config=None, time_config=None,
                       require_pcd_sha=False, allow_assumed_extrinsics=True):
    """Run qualification, matching, SE(3) registration and build georef document."""
    origin = [float(v) for v in origin_geodetic]
    doc = _base_doc(map_id, map_version, pcd_path, map_frame, origin,
                    data_source, mapping_session, outdoor_session)
    if extrinsics_meta:
        doc['extrinsics'] = dict(extrinsics_meta)
    # --- data qualification ---
    if data_source == DATA_SOURCE_DIAGNOSTIC:
        doc['notes'].append('Window-side REAL_GNSS_DIAGNOSTIC_ONLY data is for hardware/'
                            'interface verification only and cannot be georeferenced.')
        return _finish(doc, 'INSUFFICIENT_DATA', ['diagnostic_only_data_not_eligible'])
    if data_source not in (DATA_SOURCE_MAPPING, DATA_SOURCE_SIMULATION):
        return _finish(doc, 'UNINITIALIZED', ['unknown_data_source'])
    if data_source == DATA_SOURCE_MAPPING:
        if not outdoor_session:
            doc['notes'].append(OUTDOOR_ONLY_RULE)
            return _finish(doc, 'UNINITIALIZED', ['rtk_mapping_outdoor_only'])
        if not mapping_session:
            return _finish(doc, 'UNINITIALIZED', ['mapping_session_missing'])
        if require_pcd_sha and not (doc['pcd'].get('sha256')):
            return _finish(doc, 'INSUFFICIENT_DATA', ['pcd_missing_or_unreadable'])
        doc['georeference_eligible'] = True
    if data_source == DATA_SOURCE_SIMULATION:
        doc['georeference_eligible'] = False
        doc['notes'].append('SIMULATION_ONLY synthetic data; never valid for production navigation.')
    # --- extrinsics gate (assumed-zero policy allowed by default for constrained hardware) ---
    allow_sim = (data_source == DATA_SOURCE_SIMULATION)
    if extrinsics_doc is None and not allow_assumed_extrinsics:
        return _finish(doc, 'EXTRINSICS_UNCONFIRMED', ['extrinsics_missing'])
    extr_used = extrinsics_doc if isinstance(extrinsics_doc, dict) else {}
    try:
        transforms = ext_mod.get_transforms(
            extr_used, allow_simulation=allow_sim,
            allow_assumed=(allow_assumed_extrinsics and data_source == DATA_SOURCE_MAPPING))
    except ext_mod.ExtrinsicsError as exc:
        return _finish(doc, 'EXTRINSICS_UNCONFIRMED', ['extrinsics_unconfirmed'],
                       message=str(exc))
    doc['extrinsics'] = dict(doc['extrinsics'] or {})
    doc['extrinsics'].update({
        'status': transforms['status'],
        'simulation_only': transforms['simulation_only'],
        'assumed_zero': bool(transforms.get('assumed_zero', False)),
        'confirmed': bool(transforms['status'] == 'CONFIRMED' and not transforms['simulation_only']),
        'assumptions': list(transforms.get('assumptions', [])),
        'warnings': list(transforms.get('warnings', [])),
        'schema_version': EXTRINSICS_SCHEMA,
        'primary_antenna_offset_base_link_m': transforms['t_base_antenna'].tolist(),
        'lio_body_in_base_link': {'translation_m': transforms['t_base_body'].tolist(),
                                  'rotation_xyzw': transforms['q_base_body'].tolist()},
        'baseline_yaw_offset_deg': transforms['baseline_yaw_offset_deg'],
        'antenna_uncertainty_m': (transforms['antenna_uncertainty_m'].tolist()
                                  if transforms.get('antenna_uncertainty_m') is not None else None),
        'sources': transforms.get('sources'),
    })
    if transforms.get('assumed_zero'):
        doc['assumptions'] = sorted(set(list(doc.get('assumptions') or []) +
                                        list(transforms.get('assumptions', [])) +
                                        ['extrinsics_confirmed_false']))
        doc['warnings'] = sorted(set(list(doc.get('warnings') or []) +
                                     ['extrinsics_unconfirmed_using_assumed_or_estimated_offsets']))
        doc['notes'].append('Extrinsics UNCONFIRMED: using explicit zero/estimated offset assumptions; '
                            'initial pose is for NDT assistance only and NDT must refine it.')
    doc['strict_validation'] = not (
        data_source == DATA_SOURCE_MAPPING and transforms.get('assumed_zero'))
    # --- prepare antenna-equivalent map samples ---
    lio_prepared = []
    for sample in lio_samples:
        try:
            stamp = float(sample['header_stamp_s'])
            recv = float(sample['receive_epoch_s'])
            pos = np.asarray(sample['position'], dtype=float).reshape(3)
            quat = np.asarray(sample.get('orientation', [0, 0, 0, 1]), dtype=float).reshape(4)
        except (KeyError, TypeError, ValueError):
            continue
        if not (math.isfinite(stamp) and math.isfinite(recv) and np.all(np.isfinite(pos))):
            continue
        R_map_body = quat_to_rotmat(quat)
        pos_eq = ext_mod.antenna_equivalent_map_point(pos, R_map_body, transforms)
        lio_prepared.append(dict(header_stamp_s=stamp, receive_epoch_s=recv,
                                 position=pos_eq, orientation=quat))
    match_result = time_sync.match_gnss_to_lio(lio_prepared, gnss_samples, time_config)
    doc['time_sync'] = dict(
        valid=bool(match_result.get('valid')),
        reasons=match_result.get('reasons', []),
        clock_offset=match_result.get('clock', {}),
        time_basis=(time_config or {}).get('time_basis', 'measurement'),
        live_gnss_measurement_time_used=True,
        local_receive_time_preserved=True,
        synced_matches=len(match_result.get('matches', [])),
        rejection_counts=match_result.get('rejection_counts', {}),
        counts=match_result.get('counts', {}),
        note='Window GNSS timing validates parsing/continuity only, not dynamic sync accuracy.',
    )
    clock = match_result.get('clock', {})
    time_basis = (time_config or {}).get('time_basis', 'measurement')
    if time_basis == 'measurement' and not clock.get('valid', False):
        return _finish(doc, 'TIME_SYNC_INVALID', ['time_sync_invalid'] + list(clock.get('reasons', [])))
    if not match_result.get('matches'):
        return _finish(doc, 'INSUFFICIENT_DATA',
                       ['insufficient_matched_samples'] + list(match_result.get('reasons', [])))
    matches = match_result['matches']
    P = np.array([m['position_map'] for m in matches], dtype=float)
    Q = np.array([m['position_enu'] for m in matches], dtype=float)
    reg = reg_mod.robust_se3_registration(P, Q, registration_config or {})
    doc['registration'] = {
        'success': reg['success'], 'status': reg['status'],
        'samples': reg['inputs']['samples'],
        'metrics': reg.get('metrics', {}),
        'observability': reg.get('observability', {}),
        'criteria': reg.get('criteria'),
        'config': reg.get('config', {}),
        'reasons': reg.get('reasons', []),
        'quality_failures': reg.get('quality_failures', []),
        'time_sync_counts': match_result.get('counts', {}),
        'gnss_rejection_counts': match_result.get('rejection_counts', {}),
    }
    if not reg['success']:
        status = 'DEGENERATE_TRAJECTORY' if reg['status'] == 'DEGENERATE_TRAJECTORY' else 'ALIGNMENT_FAILED'
        return _finish(doc, status, reg.get('reasons', []))
    R = np.asarray(reg['R'], dtype=float).reshape(3, 3)
    t = np.asarray(reg['t'], dtype=float).reshape(3)
    R_inv, t_inv = R.T, -R.T @ t
    doc['map_to_enu'] = {
        'equation': 'p_ENU = R * p_MAP + t',
        'rotation_matrix': R.tolist(),
        'rotation_quaternion_xyzw': rotmat_to_quat(R).tolist(),
        'translation_m': t.tolist(),
    }
    doc['enu_to_map'] = {
        'equation': 'p_MAP = R^T * (p_ENU - t)',
        'rotation_matrix': R_inv.tolist(),
        'rotation_quaternion_xyzw': rotmat_to_quat(R_inv).tolist(),
        'translation_m': t_inv.tolist(),
    }
    doc['georeference_eligible'] = (data_source == DATA_SOURCE_MAPPING and outdoor_session)
    if data_source == DATA_SOURCE_SIMULATION:
        return _finish(doc, 'SIMULATION_ONLY', [],
                       message='Synthetic transform for isolated algorithm testing only.')
    return _finish(doc, 'VALID', [])


def write_georeference_yaml(doc, path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w') as stream:
        yaml.safe_dump(doc, stream, sort_keys=False, allow_unicode=True)


def load_georeference(path):
    with open(path, 'r') as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError('georeference file is not a mapping')
    return data


def validate_georeference(doc, pcd_path=None, extrinsics_doc=None,
                          require_real=True, allow_simulation_test=False,
                          allow_assumed_extrinsics=True):
    """Validate georeference for production or isolated simulation testing."""
    reasons = []
    if not isinstance(doc, dict):
        return False, ['georeference_not_mapping']
    if doc.get('schema_version') != SCHEMA_VERSION:
        reasons.append('georeference_schema_unsupported')
    status = doc.get('status')
    if status not in STATUSES:
        reasons.append('georeference_status_unknown')
    if require_real:
        if status != 'VALID' or doc.get('valid') is not True:
            reasons.append('georeference_not_valid')
        if doc.get('simulation_only') is not False:
            reasons.append('simulation_data_forbidden')
        if doc.get('data_source') != DATA_SOURCE_MAPPING:
            reasons.append('data_source_not_real_mapping_session')
        if doc.get('outdoor_session') is not True:
            reasons.append('rtk_mapping_outdoor_only')
        if doc.get('georeference_eligible') is not True:
            reasons.append('not_georeference_eligible')
        ts = doc.get('time_sync') or {}
        if ts.get('valid') is not True:
            reasons.append('time_sync_invalid')
        ext = doc.get('extrinsics') or {}
        if ext.get('simulation_only') is True:
            reasons.append('extrinsics_unconfirmed')
        elif str(ext.get('status', '')).upper() == 'CONFIRMED' and ext.get('confirmed') is not False:
            pass
        elif allow_assumed_extrinsics and ext.get('assumed_zero') is True:
            pass  # explicit recorded assumption; allowed in practical mode
        else:
            reasons.append('extrinsics_unconfirmed')
    else:
        if not allow_simulation_test:
            reasons.append('simulation_test_mode_not_enabled')
        if doc.get('simulation_only') is not True or status != 'SIMULATION_ONLY':
            reasons.append('not_simulation_only_georeference')
        if doc.get('data_source') != DATA_SOURCE_SIMULATION:
            reasons.append('data_source_not_simulation_only')
    pcd = doc.get('pcd') or {}
    expected_sha = pcd.get('sha256')
    if pcd_path is not None:
        if not expected_sha:
            reasons.append('pcd_sha256_missing')
        elif not Path(pcd_path).is_file():
            reasons.append('pcd_file_missing')
        elif sha256_file(pcd_path) != expected_sha:
            reasons.append('pcd_sha256_mismatch')
    if extrinsics_doc is not None:
        ext_status = ext_mod.extrinsics_status(extrinsics_doc)
        if require_real:
            if not ext_status['usable_for_real_mapping'] and not allow_assumed_extrinsics:
                reasons.append('extrinsics_unconfirmed')
        else:
            if not ext_status['usable_for_simulation']:
                reasons.append('simulation_extrinsics_incomplete')
    for key in ('map_to_enu', 'enu_to_map'):
        block = doc.get(key)
        if not isinstance(block, dict) or 'rotation_matrix' not in block or 'translation_m' not in block:
            reasons.append(key + '_missing')
    if reasons == []:
        return True, []
    return False, sorted(set(reasons))
