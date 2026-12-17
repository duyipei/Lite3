#!/usr/bin/env python3
"""Read-only collector for REAL_GNSS_DIAGNOSTIC_ONLY window test data.
Never opens the UM982 serial port; only reads /run/lite3-rtk/latest.json.
"""
import argparse, csv, datetime, json, math, os, time
from collections import Counter
from pathlib import Path

DATA_SOURCE = 'REAL_GNSS_DIAGNOSTIC_ONLY'
TAGS = {
    'data_source': DATA_SOURCE,
    'mapping_session': None,
    'georeference_eligible': False,
}
CSV_COLUMNS = [
    'local_receive_time', 'snapshot_timestamp', 'snapshot_age_s', 'fix_type', 'gga_quality',
    'reported_fix_type', 'position_valid', 'data_valid', 'stale', 'serial_connected',
    'caster_connected', 'ntrip_state', 'satellites_used', 'satellites_tracked', 'hdop', 'pdop',
    'vdop', 'diff_age_s', 'position_age_s', 'measurement_progress_age_s', 'gnss_time',
    'position_received_at', 'system_minus_gnss_s', 'clock_consistent_with_gnss',
    'latitude_deg', 'longitude_deg', 'altitude_msl_m', 'geoid_separation_m', 'ellipsoid_height_m',
    'sigma_lat_m', 'sigma_lon_m', 'sigma_alt_m', 'horizontal_std_rss_m', 'vertical_std_m',
    'heading_valid', 'heading_deg', 'heading_std_deg', 'baseline_length_m',
    'heading_solution_status', 'heading_solution_type', 'heading_age_s', 'pitch_deg', 'pitch_valid',
    'course_over_ground_deg', 'rtcm_bytes_received', 'rtcm_bytes_written', 'rtcm_frames_written',
    'rtcm_frames_received', 'serial_disconnect_count', 'ntrip_auth_failures', 'persistence_ok',
    'accuracy_source', 'data_source', 'mapping_session', 'georeference_eligible',
]

def iso_now():
    return datetime.datetime.utcnow().strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3] + 'Z'

def read_snapshot(path):
    import json as _json
    with open(path, 'r') as stream:
        return _json.load(stream)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--snapshot', default='/run/lite3-rtk/latest.json')
    ap.add_argument('--duration', type=float, default=600.0)
    ap.add_argument('--interval', type=float, default=1.0)
    ap.add_argument('--output-root', default='/home/ysc/lite3_patrol_project/rtk_stage1/results/real_gnss_window_test')
    ap.add_argument('--run-id', default=None)
    args = ap.parse_args()
    run_id = args.run_id or datetime.datetime.utcnow().strftime('%Y%m%dT%H%M%SZ')
    out = Path(args.output_root) / ('window_' + run_id)
    out.mkdir(parents=True, exist_ok=False)
    meta = dict(TAGS, run_id=run_id, started_utc=iso_now(), host=os.uname().nodename,
                snapshot_path=args.snapshot, planned_duration_s=args.duration,
                sample_interval_s=args.interval,
                note='Window-side real UM982 data for hardware/interface verification only; '
                     'must not be used as campus map origin or for georeferencing.')
    (out / 'metadata.json').write_text(json.dumps(meta, indent=2) + '\n')
    jsonl_path = out / 'positions.jsonl'
    csv_path = out / 'positions.csv'
    rows = []
    last_snapshot_ts = None
    t0 = time.monotonic()
    with jsonl_path.open('w') as jf, csv_path.open('w', newline='') as cf:
        writer = csv.DictWriter(cf, fieldnames=CSV_COLUMNS, extrasaction='ignore')
        writer.writeheader()
        next_tick = time.monotonic()
        while time.monotonic() - t0 < args.duration:
            receive_iso = iso_now()
            try:
                snap = read_snapshot(args.snapshot)
                read_error = None
            except Exception as exc:
                snap, read_error = {}, repr(exc)
            age = None
            if 'snapshot_monotonic_s' in snap:
                age = max(0.0, time.monotonic() - snap['snapshot_monotonic_s'])
            row = dict(snap)
            row.update(TAGS)
            row['collection_run_id'] = run_id
            row['local_receive_time'] = receive_iso
            row['local_receive_epoch'] = time.time()
            row['snapshot_age_s'] = age
            row['read_error'] = read_error
            row['snapshot_timestamp'] = snap.get('timestamp')
            row['snapshot_new'] = bool(snap.get('timestamp') and snap.get('timestamp') != last_snapshot_ts)
            if snap.get('timestamp'):
                last_snapshot_ts = snap['timestamp']
            jf.write(json.dumps(row, ensure_ascii=False) + '\n')
            if snap:
                csv_row = dict(row)
                for key in CSV_COLUMNS:
                    val = csv_row.get(key)
                    if isinstance(val, float) and (math.isnan(val) or math.isinf(val)):
                        csv_row[key] = ''
                writer.writerow(csv_row)
                cf.flush()
            rows.append(row)
            next_tick += args.interval
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
    # summary
    fix_counts = Counter()
    valid_fixed = 0
    unique_epochs = set()
    sat_used, sat_tracked, hdop, diff_age, pos_age = [], [], [], [], []
    heading_ok = 0
    heading_std, baseline, heading_vals = [], [], []
    rtcm_w = []
    disconn_max = 0
    serial_ok = 0
    pos_valid = 0
    lat_cont = []
    gnss_times = []
    first_ts = last_ts = None
    for r in rows:
        ts = r.get('timestamp')
        if ts:
            first_ts = first_ts or ts
            last_ts = ts
        fix = r.get('fix_type')
        if r.get('position_valid'):
            pos_valid += 1
            fix_counts[fix] += 1
            if fix == 'RTK_FIXED':
                valid_fixed += 1
        else:
            fix_counts['NO_FIX' if fix in (None, 'NO_FIX') else str(fix) + '(invalid)'] += 1
        if ts:
            unique_epochs.add(ts)
        if r.get('gnss_time') and r.get('gnss_time') not in gnss_times:
            gnss_times.append(r.get('gnss_time'))
        if r.get('serial_connected'):
            serial_ok += 1
        for key, dest, cast in (('satellites_used', sat_used, int), ('satellites_tracked', sat_tracked, int),
                                ('hdop', hdop, float), ('diff_age_s', diff_age, float),
                                ('position_age_s', pos_age, float)):
            val = r.get(key)
            if isinstance(val, (int, float)):
                dest.append(val)
        if r.get('heading_valid'):
            heading_ok += 1
        if r.get('heading_std_deg') is not None:
            heading_std.append(r['heading_std_deg'])
        if r.get('baseline_length_m') is not None:
            baseline.append(r['baseline_length_m'])
        if r.get('heading_deg') is not None and r.get('heading_valid'):
            heading_vals.append(r['heading_deg'])
        if isinstance(r.get('rtcm_bytes_written'), (int, float)):
            rtcm_w.append(r['rtcm_bytes_written'])
        if isinstance(r.get('serial_disconnect_count'), int):
            disconn_max = max(disconn_max, r['serial_disconnect_count'])
        if r.get('latitude_deg') is not None and r.get('longitude_deg') is not None:
            lat_cont.append((r['local_receive_epoch'], r['latitude_deg'], r['longitude_deg']))
    def rng(vals):
        return [min(vals), max(vals)] if vals else None
    def med(vals):
        if not vals: return None
        s = sorted(vals); n = len(s)
        return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])
    max_pos_jump = None
    if len(lat_cont) > 1:
        # rough horizontal jump in metres between consecutive distinct samples
        jumps = []
        for (_, la1, lo1), (_, la2, lo2) in zip(lat_cont, lat_cont[1:]):
            dn = (la2 - la1) * 111320.0
            de = (lo2 - lo1) * 111320.0 * math.cos(math.radians(la1))
            jumps.append(math.hypot(dn, de))
        max_pos_jump = max(jumps) if jumps else None
    summary = dict(TAGS, run_id=run_id, started_utc=meta['started_utc'], ended_utc=iso_now(),
                   planned_duration_s=args.duration, sample_count=len(rows),
                   first_snapshot_timestamp=first_ts, last_snapshot_timestamp=last_ts,
                   unique_snapshot_timestamps=len(unique_epochs),
                   unique_gnss_epochs=len(set(gnss_times)),
                   position_valid_samples=pos_valid,
                   fixed_samples=valid_fixed,
                   fix_counts=dict(fix_counts),
                   serial_connected_samples=serial_ok,
                   serial_disconnect_count_max=disconn_max,
                   satellites_used_range=rng(sat_used), satellites_used_median=med(sat_used),
                   satellites_tracked_range=rng(sat_tracked),
                   hdop_range=rng(hdop), diff_age_s_range=rng(diff_age),
                   position_age_s_range=rng(pos_age),
                   heading_valid_samples=heading_ok,
                   heading_deg_distinct=len(set(heading_vals)),
                   heading_std_deg_range=rng(heading_std), heading_std_deg_median=med(heading_std),
                   baseline_length_m_range=rng(baseline),
                   max_horizontal_jump_m=max_pos_jump,
                   rtcm_bytes_written_start=rtcm_w[0] if rtcm_w else None,
                   rtcm_bytes_written_end=rtcm_w[-1] if rtcm_w else None,
                   read_errors=sum(1 for r in rows if r.get('read_error')),
                   snapshot_age_s_range=rng([r['snapshot_age_s'] for r in rows if r.get('snapshot_age_s') is not None]))
    (out / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(summary, ensure_ascii=False, indent=2))

if __name__ == '__main__':
    main()
