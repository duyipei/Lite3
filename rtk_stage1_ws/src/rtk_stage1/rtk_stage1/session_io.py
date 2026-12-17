"""Load recorder JSONL files into georeference pipeline inputs."""
import json
import math
from pathlib import Path

from . import geodesy
from .time_sync import format_iso_utc, parse_iso_utc


def read_jsonl(path):
    rows = []
    p = Path(path)
    if not p.is_file():
        return rows
    with p.open('r') as stream:
        for line in stream:
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except ValueError:
                continue
    return rows


def load_lio_samples(recorder_dir):
    rows = read_jsonl(Path(recorder_dir) / 'odometry.jsonl')
    samples = []
    for r in rows:
        pose = r.get('pose') or {}
        pos = pose.get('position')
        ori = pose.get('orientation')
        if not pos or not ori:
            continue
        samples.append(dict(
            header_stamp_s=r.get('header_stamp_s'),
            receive_epoch_s=r.get('receive_epoch_s'),
            position=pos, orientation=ori,
            frame_id=r.get('frame_id'), child_frame_id=r.get('child_frame_id'),
            receive_time_utc=r.get('receive_time_utc'),
        ))
    return samples


def load_gnss_samples(recorder_dir, origin_geodetic=None):
    """Merge bridge NavSatFix rows with /gnss/status rows into georef GNSS samples.

    Returns (samples, origin_geodetic, info).
    """
    rec = Path(recorder_dir)
    fix_rows = read_jsonl(rec / 'fix.jsonl')
    status_rows = read_jsonl(rec / 'status.jsonl')
    status_list = []
    for r in status_rows:
        data = r.get('data') if isinstance(r.get('data'), dict) else r
        status_list.append((float(r.get('receive_epoch_s', 0.0)), data))
    samples = []
    for r in fix_rows:
        recv = float(r.get('receive_epoch_s', 0.0))
        lat = r.get('latitude_deg')
        lon = r.get('longitude_deg')
        h = r.get('ellipsoid_height_m')
        finite = all(isinstance(v, (int, float)) and math.isfinite(float(v)) for v in (lat, lon, h))
        status = None
        if status_list:
            best = min(status_list, key=lambda item: abs(item[0] - recv))
            if abs(best[0] - recv) <= 1.5:
                status = best[1]
        fix_type = (status or {}).get('fix_type') or r.get('service') or 'NO_FIX'
        service_ok = int(r.get('status', -1)) >= 0
        pos_valid = bool(finite and (int(r.get('status', -1)) >= 0))
        if status is not None and status.get('position_valid') is not True:
            pos_valid = False
        gga_quality = (status or {}).get('gga_quality')
        if gga_quality is None and fix_type == 'RTK_FIXED':
            gga_quality = 4
        gnss_time = (status or {}).get('gnss_time')
        if not gnss_time and r.get('header_stamp_s') is not None:
            gnss_time = format_iso_utc(float(r['header_stamp_s']))
        cov = r.get('position_covariance')
        cov_diag = None
        if isinstance(cov, (list, tuple)) and len(cov) == 9 and int(r.get('position_covariance_type', 0)) != 0:
            diag = [float(cov[0]), float(cov[4]), float(cov[8])]
            if all(math.isfinite(v) and v >= 0 for v in diag):
                cov_diag = diag
        samples.append(dict(
            gnss_time=gnss_time,
            gnss_time_epoch=parse_iso_utc(gnss_time) if gnss_time else None,
            receive_epoch_s=recv,
            receive_time_utc=r.get('receive_time_utc'),
            latitude_deg=(float(lat) if finite else None),
            longitude_deg=(float(lon) if finite else None),
            ellipsoid_height_m=(float(h) if finite else None),
            fix_type=fix_type,
            gga_quality=gga_quality,
            position_valid=pos_valid,
            diff_age_s=(status or {}).get('diff_age_s'),
            hdop=(status or {}).get('hdop'),
            satellites_used=(status or {}).get('satellites_used'),
            position_covariance_enu_diag=cov_diag,
            service=r.get('service'),
        ))
    origin = origin_geodetic
    origin_source = 'provided' if origin else None
    if origin is None:
        for s in samples:
            if (s.get('position_valid') and s.get('fix_type') == 'RTK_FIXED'
                    and s.get('gga_quality') == 4 and s.get('latitude_deg') is not None):
                origin = (s['latitude_deg'], s['longitude_deg'], s['ellipsoid_height_m'])
                origin_source = 'first_eligible_rtk_fixed_sample_permanently_stored'
                break
    if origin is not None:
        origin_t = (float(origin[0]), float(origin[1]), float(origin[2]))
        for s in samples:
            if s.get('latitude_deg') is not None:
                s['position_enu'] = geodesy.geodetic_to_enu(
                    s['latitude_deg'], s['longitude_deg'], s['ellipsoid_height_m'], origin_t).tolist()
            else:
                s['position_enu'] = None
    info = dict(fix_rows=len(fix_rows), status_rows=len(status_rows),
                samples=len(samples), origin_geodetic=list(origin) if origin else None,
                origin_source=origin_source)
    return samples, origin, info


def load_heading_rows(recorder_dir):
    rows = read_jsonl(Path(recorder_dir) / 'heading.jsonl')
    out = []
    for r in rows:
        data = r.get('data') if isinstance(r.get('data'), dict) else {}
        out.append(dict(receive_epoch_s=r.get('receive_epoch_s'),
                        receive_time_utc=r.get('receive_time_utc'), **data))
    return out
