"""CSV/JSONL trajectory export helpers."""
import csv
import json
from pathlib import Path


def read_jsonl(path):
    rows = []
    with open(path, 'r') as stream:
        for line in stream:
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except ValueError:
                continue
    return rows


def write_csv(path, columns, rows):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns, extrasaction='ignore')
        writer.writeheader()
        for row in rows:
            writer.writerow({k: ('' if row.get(k) is None else row.get(k)) for k in columns})
    return path


LIO_CSV_COLUMNS = ['header_stamp_s', 'receive_epoch_s', 'receive_time_utc', 'frame_id',
                   'child_frame_id', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw']
RTK_CSV_COLUMNS = ['gnss_time', 'receive_epoch_s', 'receive_time_utc', 'fix_type', 'gga_quality',
                   'position_valid', 'latitude_deg', 'longitude_deg', 'altitude_msl_m',
                   'ellipsoid_height_m', 'diff_age_s', 'hdop', 'satellites_used', 'data_source',
                   'mapping_session', 'georeference_eligible']
MATCHED_CSV_COLUMNS = ['gnss_time', 'gnss_time_epoch', 'gnss_receive_epoch', 'fix_type',
                       'position_map_x', 'position_map_y', 'position_map_z',
                       'position_enu_e', 'position_enu_n', 'position_enu_u',
                       'residual_m', 'inlier', 'orientation_map_qx', 'orientation_map_qy',
                       'orientation_map_qz', 'orientation_map_qw']


def export_lio_csv(odometry_rows, path):
    rows = []
    for row in odometry_rows:
        pose = row.get('pose') or {}
        pos = pose.get('position') or []
        ori = pose.get('orientation') or []
        if len(pos) != 3 or len(ori) != 4:
            continue
        rows.append({
            'header_stamp_s': row.get('header_stamp_s'),
            'receive_epoch_s': row.get('receive_epoch_s'),
            'receive_time_utc': row.get('receive_time_utc'),
            'frame_id': row.get('frame_id'), 'child_frame_id': row.get('child_frame_id'),
            'x': pos[0], 'y': pos[1], 'z': pos[2],
            'qx': ori[0], 'qy': ori[1], 'qz': ori[2], 'qw': ori[3],
        })
    return write_csv(path, LIO_CSV_COLUMNS, rows)


def export_rtk_csv(gnss_rows, path, data_source, mapping_session=None,
                   georeference_eligible=False):
    rows = []
    for row in gnss_rows:
        rows.append({
            'gnss_time': row.get('gnss_time'),
            'receive_epoch_s': row.get('receive_epoch_s'),
            'receive_time_utc': row.get('receive_time_utc'),
            'fix_type': row.get('fix_type'),
            'gga_quality': row.get('gga_quality'),
            'position_valid': row.get('position_valid'),
            'latitude_deg': row.get('latitude_deg'),
            'longitude_deg': row.get('longitude_deg'),
            'altitude_msl_m': row.get('altitude_msl_m'),
            'ellipsoid_height_m': row.get('ellipsoid_height_m'),
            'diff_age_s': row.get('diff_age_s'),
            'hdop': row.get('hdop'),
            'satellites_used': row.get('satellites_used'),
            'data_source': data_source,
            'mapping_session': mapping_session,
            'georeference_eligible': georeference_eligible,
        })
    return write_csv(path, RTK_CSV_COLUMNS, rows)


def export_matched_csv(matches, reg_result, path):
    import numpy as np
    R = np.asarray(reg_result.get('R', np.eye(3)), dtype=float).reshape(3, 3)
    t = np.asarray(reg_result.get('t', np.zeros(3)), dtype=float).reshape(3)
    threshold = None
    cfg = reg_result.get('config') or {}
    if 'inlier_threshold_m' in cfg:
        threshold = float(cfg['inlier_threshold_m'])
    rows = []
    for m in matches:
        p_map = np.asarray(m['position_map'], dtype=float).reshape(3)
        p_enu = np.asarray(m['position_enu'], dtype=float).reshape(3)
        residual = float(np.linalg.norm(R @ p_map + t - p_enu))
        q = m.get('orientation_map')
        if q is None:
            q = [0, 0, 0, 1]
        q = [float(v) for v in q]
        rows.append({
            'gnss_time': m.get('gnss_time'),
            'gnss_time_epoch': m.get('gnss_time_epoch'),
            'gnss_receive_epoch': m.get('gnss_receive_epoch'),
            'fix_type': m.get('fix_type'),
            'position_map_x': float(p_map[0]), 'position_map_y': float(p_map[1]), 'position_map_z': float(p_map[2]),
            'position_enu_e': float(p_enu[0]), 'position_enu_n': float(p_enu[1]), 'position_enu_u': float(p_enu[2]),
            'residual_m': float(residual),
            'inlier': (residual <= threshold) if threshold is not None else '',
            'orientation_map_qx': q[0], 'orientation_map_qy': q[1],
            'orientation_map_qz': q[2], 'orientation_map_qw': q[3],
        })
    return write_csv(path, MATCHED_CSV_COLUMNS, rows)
