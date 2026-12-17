"""Pure snapshot -> GNSS bridge message payloads.

Reads only the existing RTK client snapshot file; never opens the UM982 serial port.
"""
import datetime
import json
import math

from . import DATA_SOURCE_DIAGNOSTIC

FIX_STATUS_NO_FIX = -1
FIX_STATUS_FIX = 0
FIX_STATUS_SBAS_FIX = 1
FIX_STATUS_GBAS_FIX = 2

COVARIANCE_TYPE_UNKNOWN = 0
COVARIANCE_TYPE_DIAGONAL_KNOWN = 2
COVARIANCE_TYPE_KNOWN = 3

STATUS_TO_NAVSAT = {
    'NO_FIX': FIX_STATUS_NO_FIX,
    'SINGLE': FIX_STATUS_FIX,
    'DGPS': FIX_STATUS_SBAS_FIX,
    'RTK_FLOAT': FIX_STATUS_GBAS_FIX,
    'RTK_FIXED': FIX_STATUS_GBAS_FIX,
}

NAN = float('nan')


def utc_now_iso(epoch=None):
    dt = (datetime.datetime.utcfromtimestamp(epoch) if epoch is not None
          else datetime.datetime.utcnow())
    return dt.strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3] + 'Z'


def _finite(value):
    try:
        return value is not None and math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def evaluate_snapshot(snapshot, boot_id, now_monotonic, now_epoch=None,
                      data_source=DATA_SOURCE_DIAGNOSTIC, mapping_session=None,
                      georeference_eligible=False):
    """Evaluate snapshot freshness/validity and build normalized state."""
    if now_epoch is None:
        import time
        now_epoch = time.time()
    reasons = []
    snap = snapshot if isinstance(snapshot, dict) else {}
    if not snap:
        reasons.append('snapshot_empty')
    snap_boot = snap.get('boot_id')
    snap_mono = snap.get('snapshot_monotonic_s')
    age = None
    fresh = False
    if not _finite(snap_mono) or not snap_boot:
        reasons.append('snapshot_missing_timing')
    elif boot_id and snap_boot != boot_id:
        reasons.append('boot_id_mismatch')
    else:
        try:
            age = float(now_monotonic) - float(snap_mono)
        except (TypeError, ValueError):
            age = None
        if age is None or not math.isfinite(age):
            reasons.append('snapshot_age_invalid')
        elif age < -1.0:
            reasons.append('snapshot_from_future')
        else:
            period = snap.get('sample_period_s', 1.0)
            try:
                period = float(period)
            except (TypeError, ValueError):
                period = 1.0
            if age <= max(5.0, period * 3.0):
                fresh = True
            else:
                reasons.append('snapshot_stale')
    limit = snap.get('data_stale_after_s', 4.0)
    try:
        limit = float(limit)
    except (TypeError, ValueError):
        limit = 4.0
    stale_flag = bool(snap.get('stale', False))
    serial_connected = bool(snap.get('serial_connected', False))
    data_valid = False
    position_valid = False
    heading_valid = False
    if fresh:
        pos_age = snap.get('position_age_s')
        prog_age = snap.get('measurement_progress_age_s')
        pos_total_age = ((float(pos_age) if _finite(pos_age) else 0.0) + float(age))
        prog_total_age = ((float(prog_age) if _finite(prog_age) else 0.0) + float(age))
        if pos_total_age > limit or prog_total_age > limit:
            reasons.append('position_stale')
        elif stale_flag:
            reasons.append('snapshot_marked_stale')
        elif not serial_connected:
            reasons.append('serial_not_connected')
        else:
            data_valid = bool(snap.get('data_valid', False))
            if not data_valid:
                reasons.append('data_invalid')
        position_valid = bool(snap.get('position_valid', False)) and data_valid \
            and snap.get('gga_quality') in (1, 2, 3, 4, 5)
        if snap.get('position_valid') and not position_valid:
            reasons.append('position_invalid')
        heading_age = snap.get('heading_age_s')
        heading_total_age = ((float(heading_age) if _finite(heading_age) else 0.0) + float(age))
        heading_valid = bool(snap.get('heading_valid', False)) and heading_total_age <= limit \
            and snap.get('heading_solution_status') in (None, 'SOL_COMPUTED')
        if snap.get('heading_valid') and not heading_valid:
            reasons.append('heading_stale_or_invalid')
    else:
        pos_total_age = None
        prog_total_age = None
        if serial_connected is False:
            reasons.append('serial_not_connected')
    fix_type = snap.get('fix_type', 'NO_FIX')
    if position_valid:
        lat = snap.get('latitude_deg')
        lon = snap.get('longitude_deg')
        h = snap.get('ellipsoid_height_m')
        if not (_finite(lat) and _finite(lon) and _finite(h)):
            position_valid = False
            reasons.append('position_fields_missing')
        elif not (-90.0 <= float(lat) <= 90.0 and -180.0 <= float(lon) <= 180.0):
            position_valid = False
            reasons.append('position_fields_out_of_range')
    state = dict(
        snapshot_present=bool(snap),
        snapshot_timestamp=snap.get('timestamp'),
        snapshot_age_s=age,
        snapshot_fresh=fresh,
        schema_version=snap.get('schema_version'),
        data_source=data_source,
        mapping_session=mapping_session,
        georeference_eligible=bool(georeference_eligible),
        fix_type=fix_type if position_valid or fresh else 'NO_FIX',
        reported_fix_type=snap.get('reported_fix_type'),
        gga_quality=snap.get('gga_quality') if fresh else None,
        position_valid=bool(position_valid),
        data_valid=bool(data_valid),
        stale=bool(stale_flag or not fresh),
        serial_connected=serial_connected,
        caster_connected=bool(snap.get('caster_connected', False)),
        ntrip_state=snap.get('ntrip_state'),
        ntrip_auth_failures=snap.get('ntrip_auth_failures'),
        satellites_used=snap.get('satellites_used') if fresh else None,
        satellites_tracked=snap.get('satellites_tracked') if fresh else None,
        hdop=snap.get('hdop') if fresh else None,
        pdop=snap.get('pdop') if fresh else None,
        vdop=snap.get('vdop') if fresh else None,
        diff_age_s=snap.get('diff_age_s') if fresh else None,
        position_age_s=snap.get('position_age_s') if fresh else None,
        measurement_progress_age_s=snap.get('measurement_progress_age_s') if fresh else None,
        total_position_age_s=(pos_total_age if fresh else None),
        total_measurement_age_s=(prog_total_age if fresh else None),
        heading_valid=bool(heading_valid),
        heading_deg=(float(snap['heading_deg']) if heading_valid and _finite(snap.get('heading_deg')) else None),
        heading_std_deg=(float(snap['heading_std_deg']) if heading_valid and _finite(snap.get('heading_std_deg')) else None),
        baseline_length_m=(float(snap['baseline_length_m']) if heading_valid and _finite(snap.get('baseline_length_m')) else None),
        heading_solution_status=snap.get('heading_solution_status') if heading_valid else None,
        heading_solution_type=snap.get('heading_solution_type') if heading_valid else None,
        heading_definition=(snap.get('heading_definition') if heading_valid else None),
        heading_install_yaw_offset_deg=snap.get('heading_install_yaw_offset_deg'),
        pitch_deg=(snap.get('pitch_deg') if heading_valid and _finite(snap.get('pitch_deg')) else None),
        pitch_valid=bool(heading_valid and snap.get('pitch_valid', False)),
        heading_age_s=snap.get('heading_age_s') if fresh else None,
        course_over_ground_deg=snap.get('course_over_ground_deg') if fresh else None,
        gnss_time=snap.get('gnss_time'),
        gnss_utc_tod=snap.get('gnss_utc_tod'),
        gnss_time_valid=bool(snap.get('gnss_time_valid', False)),
        gnss_time_source=snap.get('gnss_time_source'),
        position_received_at=snap.get('position_received_at'),
        heading_received_at=snap.get('heading_received_at'),
        system_minus_gnss_s=snap.get('system_minus_gnss_s'),
        clock_consistent_with_gnss=snap.get('clock_consistent_with_gnss'),
        accuracy_source=snap.get('accuracy_source'),
        accuracy_meaning=snap.get('accuracy_meaning'),
        sigma_lat_m=snap.get('sigma_lat_m') if position_valid else None,
        sigma_lon_m=snap.get('sigma_lon_m') if position_valid else None,
        sigma_alt_m=snap.get('sigma_alt_m') if position_valid else None,
        horizontal_std_rss_m=snap.get('horizontal_std_rss_m') if position_valid else None,
        vertical_std_m=snap.get('vertical_std_m') if position_valid else None,
        latitude_deg=float(snap['latitude_deg']) if position_valid else None,
        longitude_deg=float(snap['longitude_deg']) if position_valid else None,
        altitude_msl_m=float(snap['altitude_msl_m']) if position_valid and _finite(snap.get('altitude_msl_m')) else None,
        ellipsoid_height_m=float(snap['ellipsoid_height_m']) if position_valid else None,
        geoid_separation_m=snap.get('geoid_separation_m') if position_valid else None,
        covariance_type=snap.get('covariance_type') if position_valid else None,
        position_covariance_enu_m2=snap.get('position_covariance_enu_m2') if position_valid else None,
        rtcm_bytes_received=snap.get('rtcm_bytes_received'),
        rtcm_bytes_written=snap.get('rtcm_bytes_written'),
        rtcm_frames_received=snap.get('rtcm_frames_received'),
        rtcm_frames_written=snap.get('rtcm_frames_written'),
        last_rtcm_received_at=snap.get('last_rtcm_received_at'),
        last_rtcm_written_at=snap.get('last_rtcm_written_at'),
        last_rtcm_received_age_s=snap.get('last_rtcm_received_age_s'),
        serial_disconnect_count=snap.get('serial_disconnect_count'),
        persistence_ok=snap.get('persistence_ok'),
        client_version=snap.get('client_version'),
        run_id=snap.get('run_id'),
        reasons=sorted(set(reasons)),
    )
    return state


def build_fix_payload(state):
    """sensor_msgs/NavSatFix field values.

    Invalid/NO_FIX fixes are published with status=-1 and NaN position; never a fake fix.
    altitude = ellipsoid_height_m (explicit stage-1 requirement).
    covariance is receiver-reported only; never fabricated.
    """
    position_ok = bool(state.get('position_valid'))
    if position_ok:
        status = STATUS_TO_NAVSAT.get(state.get('fix_type'), FIX_STATUS_NO_FIX)
        lat = float(state['latitude_deg'])
        lon = float(state['longitude_deg'])
        alt = float(state['ellipsoid_height_m'])
        cov_type = COVARIANCE_TYPE_UNKNOWN
        cov = [0.0] * 9
        raw_cov = state.get('position_covariance_enu_m2')
        declared = str(state.get('covariance_type') or '').upper()
        if declared == 'DIAGONAL_KNOWN' and isinstance(raw_cov, (list, tuple)) and len(raw_cov) == 9:
            try:
                vals = [float(v) for v in raw_cov]
                diag_idx = (0, 4, 8)
                if all(math.isfinite(v) and v >= 0 for v in vals) and \
                        all(vals[i] == 0.0 for i in range(9) if i not in diag_idx) and \
                        all(vals[i] >= 0.0 for i in diag_idx):
                    cov = vals
                    cov_type = COVARIANCE_TYPE_DIAGONAL_KNOWN
            except (TypeError, ValueError):
                pass
        elif declared == 'KNOWN' and isinstance(raw_cov, (list, tuple)) and len(raw_cov) == 9:
            try:
                vals = [float(v) for v in raw_cov]
                if all(math.isfinite(v) for v in vals):
                    cov = vals
                    cov_type = COVARIANCE_TYPE_KNOWN
            except (TypeError, ValueError):
                pass
    else:
        status = FIX_STATUS_NO_FIX
        lat = lon = alt = NAN
        cov_type = COVARIANCE_TYPE_UNKNOWN
        cov = [0.0] * 9
    # sensor_msgs/NavSatStatus.service is a uint16 bitmask in ROS 2; exact fix_type
    # is preserved in /gnss/status JSON (status.service is only GPS service bit here).
    service_bits = 1 if position_ok else 0
    payload = dict(
        header=dict(frame_id='wgs84', stamp=state.get('_stamp') or dict(sec=0, nanosec=0)),
        status=dict(status=int(status), service=int(service_bits)),
        fix_type=state.get('fix_type') or 'NO_FIX',
        latitude=lat, longitude=lon, altitude=alt,
        position_covariance=cov, position_covariance_type=cov_type,
    )
    return payload


def build_heading_payload(state, now_epoch=None):
    valid = bool(state.get('heading_valid'))
    doc = {
        'schema_version': 'rtk-stage1/gnss_heading/1',
        'published_at': utc_now_iso(now_epoch),
        'data_source': state.get('data_source'),
        'mapping_session': state.get('mapping_session'),
        'georeference_eligible': bool(state.get('georeference_eligible', False)),
        'valid': valid,
        'heading_definition': state.get('heading_definition'),
        'heading_deg': state.get('heading_deg') if valid else None,
        'heading_std_deg': state.get('heading_std_deg') if valid else None,
        'baseline_length_m': state.get('baseline_length_m') if valid else None,
        'solution_status': state.get('heading_solution_status') if valid else None,
        'solution_type': state.get('heading_solution_type') if valid else None,
        'pitch_deg': state.get('pitch_deg') if valid else None,
        'pitch_valid': state.get('pitch_valid') if valid else False,
        'install_yaw_offset_deg': state.get('heading_install_yaw_offset_deg'),
        'course_over_ground_deg': None,
        'gnss_time': state.get('gnss_time') if valid else None,
        'received_at': state.get('heading_received_at') if valid else None,
        'age_s': state.get('heading_age_s') if valid else None,
        'snapshot_age_s': state.get('snapshot_age_s'),
        'reasons': ([] if valid else [r for r in state.get('reasons', [])
                                      if r.startswith('heading') or r in ('snapshot_stale', 'boot_id_mismatch',
                                                                           'snapshot_missing_timing', 'heading_stale_or_invalid')]),
        'note': ('Heading is the UM982 dual-antenna ANT1->ANT2 baseline, clockwise from true north. '
                 'Invalid heading is published with valid=false and null yaw values; never zero-filled.'),
    }
    return doc


def build_status_payload(state, now_epoch=None):
    doc = {
        'schema_version': 'rtk-stage1/gnss_status/1',
        'published_at': utc_now_iso(now_epoch),
        'data_source': state.get('data_source'),
        'mapping_session': state.get('mapping_session'),
        'georeference_eligible': bool(state.get('georeference_eligible', False)),
        'snapshot_timestamp': state.get('snapshot_timestamp'),
        'snapshot_fresh': state.get('snapshot_fresh'),
        'snapshot_age_s': state.get('snapshot_age_s'),
        'fix_type': state.get('fix_type'),
        'reported_fix_type': state.get('reported_fix_type'),
        'gga_quality': state.get('gga_quality'),
        'position_valid': state.get('position_valid'),
        'data_valid': state.get('data_valid'),
        'stale': state.get('stale'),
        'heading_valid': state.get('heading_valid'),
        'serial_connected': state.get('serial_connected'),
        'caster_connected': state.get('caster_connected'),
        'ntrip_state': state.get('ntrip_state'),
        'ntrip_auth_failures': state.get('ntrip_auth_failures'),
        'satellites_used': state.get('satellites_used'),
        'satellites_tracked': state.get('satellites_tracked'),
        'hdop': state.get('hdop'),
        'pdop': state.get('pdop'),
        'vdop': state.get('vdop'),
        'diff_age_s': state.get('diff_age_s'),
        'position_age_s': state.get('position_age_s'),
        'total_position_age_s': state.get('total_position_age_s'),
        'total_measurement_age_s': state.get('total_measurement_age_s'),
        'heading_std_deg': state.get('heading_std_deg'),
        'baseline_length_m': state.get('baseline_length_m'),
        'heading_solution_status': state.get('heading_solution_status'),
        'heading_solution_type': state.get('heading_solution_type'),
        'gnss_time': state.get('gnss_time'),
        'gnss_time_valid': state.get('gnss_time_valid'),
        'position_received_at': state.get('position_received_at'),
        'heading_received_at': state.get('heading_received_at'),
        'system_minus_gnss_s': state.get('system_minus_gnss_s'),
        'clock_consistent_with_gnss': state.get('clock_consistent_with_gnss'),
        'accuracy_source': state.get('accuracy_source'),
        'accuracy_meaning': state.get('accuracy_meaning'),
        'sigma_lat_m': state.get('sigma_lat_m'),
        'sigma_lon_m': state.get('sigma_lon_m'),
        'sigma_alt_m': state.get('sigma_alt_m'),
        'horizontal_std_rss_m': state.get('horizontal_std_rss_m'),
        'vertical_std_m': state.get('vertical_std_m'),
        'altitude_msl_m': state.get('altitude_msl_m'),
        'geoid_separation_m': state.get('geoid_separation_m'),
        'ellipsoid_height_m': state.get('ellipsoid_height_m'),
        'covariance_type': state.get('covariance_type'),
        'rtcm_bytes_received': state.get('rtcm_bytes_received'),
        'rtcm_bytes_written': state.get('rtcm_bytes_written'),
        'rtcm_frames_received': state.get('rtcm_frames_received'),
        'rtcm_frames_written': state.get('rtcm_frames_written'),
        'last_rtcm_received_age_s': state.get('last_rtcm_received_age_s'),
        'serial_disconnect_count': state.get('serial_disconnect_count'),
        'persistence_ok': state.get('persistence_ok'),
        'reasons': state.get('reasons', []),
    }
    return doc


def build_time_reference_payload(state, now_epoch=None):
    if now_epoch is None:
        import time
        now_epoch = time.time()
    return {
        'schema_version': 'rtk-stage1/gnss_time_reference/1',
        'published_at': utc_now_iso(now_epoch),
        'data_source': state.get('data_source'),
        'mapping_session': state.get('mapping_session'),
        'georeference_eligible': bool(state.get('georeference_eligible', False)),
        'gnss_time': state.get('gnss_time'),
        'gnss_utc_tod': state.get('gnss_utc_tod'),
        'gnss_time_valid': state.get('gnss_time_valid'),
        'gnss_time_source': state.get('gnss_time_source'),
        'position_received_at': state.get('position_received_at'),
        'heading_received_at': state.get('heading_received_at'),
        'system_minus_gnss_s': state.get('system_minus_gnss_s'),
        'clock_consistent_with_gnss': state.get('clock_consistent_with_gnss'),
        'position_age_s': state.get('position_age_s'),
        'measurement_progress_age_s': state.get('measurement_progress_age_s'),
        'snapshot_age_s': state.get('snapshot_age_s'),
        'total_position_age_s': state.get('total_position_age_s'),
        'local_system_time_utc': utc_now_iso(now_epoch),
        'local_system_epoch_s': float(now_epoch),
        'note': ('gnss_time is the GNSS measurement time; position_received_at/heading_received_at '
                 'are local receiver times. Local system clock is not modified.'),
    }


def dumps(payload):
    return json.dumps(payload, ensure_ascii=False, allow_nan=True, sort_keys=True)
