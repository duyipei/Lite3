"""Time-domain alignment, interpolation and stale-sample rejection."""
import datetime
import math
import statistics
import numpy as np

from .transforms import quat_normalize, quat_slerp


def parse_iso_utc(text):
    """Parse ISO-8601 timestamp to UTC epoch seconds. Naive means UTC."""
    if isinstance(text, (int, float)):
        return float(text)
    if not isinstance(text, str) or not text:
        raise ValueError('empty timestamp')
    value = text.strip()
    if value.endswith('Z') or value.endswith('z'):
        value = value[:-1] + '+00:00'
    parsed = datetime.datetime.fromisoformat(value)
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=datetime.timezone.utc)
    return parsed.timestamp()


def format_iso_utc(epoch):
    if epoch is None:
        return None
    value = float(epoch)
    stem = datetime.datetime.fromtimestamp(value, tz=datetime.timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.%f')
    return stem[:-3] + 'Z'


def estimate_clock_offset(source_stamps, receive_epochs, min_samples=5,
                          max_bias_jitter_s=0.15, max_residual_s=0.5):
    """Robustly estimate offset so that epoch = source_stamp + offset.

    Uses median(receive - source) and MAD-based residual statistics.
    """
    pairs = []
    for stamp, recv in zip(source_stamps, receive_epochs):
        if stamp is None or recv is None:
            continue
        try:
            stamp_f = float(stamp)
            recv_f = float(recv)
        except (TypeError, ValueError):
            continue
        if math.isfinite(stamp_f) and math.isfinite(recv_f):
            pairs.append((stamp_f, recv_f))
    reasons = []
    if len(pairs) < int(min_samples):
        reasons.append('insufficient_clock_samples')
        return dict(valid=False, reasons=reasons, n=len(pairs), offset_s=None,
                    mad_s=None, max_abs_residual_s=None)
    diffs = np.array([recv - stamp for stamp, recv in pairs], dtype=float)
    offset = float(np.median(diffs))
    residuals = diffs - offset
    abs_res = np.abs(residuals)
    mad = float(np.median(abs_res))
    max_res = float(np.max(abs_res))
    p95 = float(np.percentile(abs_res, 95))
    if not math.isfinite(offset):
        reasons.append('offset_not_finite')
    if mad > float(max_bias_jitter_s):
        reasons.append('clock_offset_jitter_too_large')
    if max_res > float(max_residual_s):
        reasons.append('clock_offset_residual_too_large')
    return dict(valid=(len(reasons) == 0), reasons=reasons, n=len(pairs),
                offset_s=offset, mad_s=mad, max_abs_residual_s=max_res,
                p95_abs_residual_s=p95, residual_s=residuals.tolist())


class TrajectoryInterpolator:
    """Position (linear) + orientation (SLERP) interpolation over a pose trajectory."""

    def __init__(self, samples, timestamp_key='t'):
        cleaned = []
        for sample in samples:
            try:
                t = float(sample[timestamp_key])
                pos = np.asarray(sample['position'], dtype=float).reshape(3)
                quat = quat_normalize(sample.get('orientation', [0, 0, 0, 1]))
            except (KeyError, TypeError, ValueError):
                continue
            if not (math.isfinite(t) and np.all(np.isfinite(pos))):
                continue
            cleaned.append((t, pos, quat))
        cleaned.sort(key=lambda item: item[0])
        # drop duplicate timestamps (keep last)
        dedup = []
        for item in cleaned:
            if dedup and abs(item[0] - dedup[-1][0]) < 1e-9:
                dedup[-1] = item
            else:
                dedup.append(item)
        self.samples = dedup
        self.times = np.array([item[0] for item in dedup], dtype=float)

    def __len__(self):
        return len(self.samples)

    def sample(self, t_query, max_gap_s=0.5, stale_after_s=None):
        """Return interpolated pose dict or (None, reason)."""
        if len(self.samples) < 2:
            return None, 'trajectory_too_short'
        t = float(t_query)
        if not math.isfinite(t):
            return None, 'query_time_invalid'
        if t < self.times[0] - 1e-9 or t > self.times[-1] + 1e-9:
            return None, 'query_outside_trajectory'
        if stale_after_s is not None:
            newest = float(self.times[-1])
            if t - newest > float(stale_after_s):
                return None, 'pose_stale'
        idx = int(np.searchsorted(self.times, t, side='left'))
        if idx < len(self.times) and abs(self.times[idx] - t) <= 1e-9:
            _, pos, quat = self.samples[idx]
            gap = 0.0
            left = right = idx
        else:
            left = idx - 1
            right = idx
            if left < 0 or right >= len(self.times):
                return None, 'query_outside_trajectory'
            t0, t1 = float(self.times[left]), float(self.times[right])
            gap = t1 - t0
            if gap <= 1e-9:
                return None, 'duplicate_neighbor_timestamps'
            if gap > float(max_gap_s):
                return None, 'pose_gap_too_large'
            fraction = (t - t0) / gap
            p0, p1 = self.samples[left][1], self.samples[right][1]
            q0, q1 = self.samples[left][2], self.samples[right][2]
            pos = p0 + fraction * (p1 - p0)
            quat = quat_slerp(q0, q1, fraction)
        return dict(t=t, position=pos, orientation=quat,
                    bracket_gap_s=gap, left_time=float(self.times[left]),
                    right_time=float(self.times[right])), None


def match_gnss_to_lio(lio_samples, gnss_samples, config=None):
    """Match GNSS samples to interpolated LIO poses using GNSS measurement time.

    lio_samples: iterable of dicts with:
        header_stamp_s (source clock, e.g. CLOCK_MONOTONIC)
        receive_epoch_s (local Unix epoch when received)
        position (3, map-frame antenna-equivalent point)
        orientation (4, xyzw map-frame body orientation)
    gnss_samples: iterable of dicts with:
        gnss_time (ISO UTC or epoch), receive_epoch_s, position_enu (3),
        fix_type, position_valid, diff_age_s, hdop, heading_valid optional
    config keys:
        allowed_fix_types ['RTK_FIXED']
        max_diff_age_s 5.0
        max_hdop 3.0
        max_time_gap_s 0.5
        max_gnss_latency_s 2.0
        min_gnss_latency_s -0.5
        min_clock_samples 5
        max_clock_jitter_s 0.15
        max_clock_residual_s 0.5
        time_basis 'measurement' (default) or 'receive'
    """
    cfg = dict(allowed_fix_types=['RTK_FIXED'], max_diff_age_s=5.0, max_hdop=3.0,
               max_time_gap_s=0.5, max_gnss_latency_s=2.0, min_gnss_latency_s=-0.5,
               min_clock_samples=5, max_clock_jitter_s=0.15, max_clock_residual_s=0.5,
               time_basis='measurement')
    if config:
        cfg.update(config)
    lio_clean = []
    source_stamps, receive_epochs = [], []
    for sample in lio_samples:
        try:
            stamp = float(sample['header_stamp_s'])
            recv = float(sample['receive_epoch_s'])
            pos = np.asarray(sample['position'], dtype=float).reshape(3)
            quat = quat_normalize(sample.get('orientation', [0, 0, 0, 1]))
        except (KeyError, TypeError, ValueError):
            continue
        if not (math.isfinite(stamp) and math.isfinite(recv) and np.all(np.isfinite(pos))):
            continue
        lio_clean.append(dict(header_stamp_s=stamp, receive_epoch_s=recv,
                              position=pos, orientation=quat))
        source_stamps.append(stamp)
        receive_epochs.append(recv)
    clock = estimate_clock_offset(source_stamps, receive_epochs,
                                  min_samples=cfg['min_clock_samples'],
                                  max_bias_jitter_s=cfg['max_clock_jitter_s'],
                                  max_residual_s=cfg['max_clock_residual_s'])
    rejection_counts = {}
    def reject(reason):
        rejection_counts[reason] = rejection_counts.get(reason, 0) + 1
    if len(lio_clean) < 2:
        return dict(valid=False, reasons=['insufficient_lio_samples'], matches=[],
                    rejection_counts={'insufficient_lio_samples': 1}, clock=clock,
                    counts=dict(lio_input=len(lio_clean), gnss_input=0, matched=0))
    if cfg['time_basis'] == 'measurement' and not clock['valid']:
        return dict(valid=False, reasons=['time_sync_invalid'] + clock['reasons'],
                    matches=[], rejection_counts={'time_sync_invalid': 1}, clock=clock,
                    counts=dict(lio_input=len(lio_clean), gnss_input=0, matched=0))
    epoch_samples = []
    for item in lio_clean:
        if cfg['time_basis'] == 'receive':
            t_epoch = item['receive_epoch_s']
        else:
            t_epoch = item['header_stamp_s'] + clock['offset_s']
        epoch_samples.append(dict(t=t_epoch, position=item['position'],
                                  orientation=item['orientation'],
                                  header_stamp_s=item['header_stamp_s'],
                                  receive_epoch_s=item['receive_epoch_s']))
    interpolator = TrajectoryInterpolator(epoch_samples)
    allowed = set(cfg['allowed_fix_types'])
    matches = []
    gnss_input = 0
    for raw in gnss_samples:
        gnss_input += 1
        fix_type = raw.get('fix_type')
        if raw.get('position_valid') is not True:
            reject('position_invalid'); continue
        if allowed and fix_type not in allowed:
            reject('fix_type_not_allowed'); continue
        try:
            p_enu = np.asarray(raw['position_enu'], dtype=float).reshape(3)
        except (KeyError, TypeError, ValueError):
            reject('enu_position_missing'); continue
        if not np.all(np.isfinite(p_enu)):
            reject('enu_position_nonfinite'); continue
        try:
            diff_age = raw.get('diff_age_s')
            if diff_age is not None and (not math.isfinite(float(diff_age)) or float(diff_age) > float(cfg['max_diff_age_s'])):
                reject('diff_age_too_large'); continue
        except (TypeError, ValueError):
            reject('diff_age_invalid'); continue
        try:
            hdop = raw.get('hdop')
            if hdop is not None and (not math.isfinite(float(hdop)) or float(hdop) > float(cfg['max_hdop'])):
                reject('hdop_too_large'); continue
        except (TypeError, ValueError):
            reject('hdop_invalid'); continue
        try:
            gnss_time = parse_iso_utc(raw.get('gnss_time'))
        except (ValueError, TypeError):
            reject('gnss_time_invalid'); continue
        recv = raw.get('receive_epoch_s')
        recv_epoch = None
        try:
            if recv is not None:
                recv_epoch = float(recv) if not isinstance(recv, str) else parse_iso_utc(recv)
        except (TypeError, ValueError):
            recv_epoch = None
        if recv_epoch is not None:
            latency = recv_epoch - gnss_time
            if latency < float(cfg['min_gnss_latency_s']):
                reject('gnss_latency_negative'); continue
            if latency > float(cfg['max_gnss_latency_s']):
                reject('gnss_latency_too_large'); continue
        query_t = gnss_time if cfg['time_basis'] == 'measurement' else recv_epoch
        if query_t is None:
            reject('query_time_missing'); continue
        interp, reason = interpolator.sample(query_t, max_gap_s=cfg['max_time_gap_s'])
        if interp is None:
            reject(reason); continue
        matches.append(dict(
            gnss_time=raw.get('gnss_time'),
            gnss_time_epoch=gnss_time,
            gnss_receive_epoch=recv_epoch,
            fix_type=fix_type,
            diff_age_s=raw.get('diff_age_s'),
            hdop=raw.get('hdop'),
            position_enu=p_enu,
            position_map=interp['position'],
            orientation_map=interp['orientation'],
            lio_time_epoch=interp['t'],
            lio_header_stamp_s=interp['header_stamp_s'] if 'header_stamp_s' in interp else None,
            interp_bracket_gap_s=interp['bracket_gap_s'],
            time_difference_s=(recv_epoch - gnss_time) if recv_epoch is not None else None,
        ))
    result = dict(
        valid=(len(matches) > 0),
        reasons=([] if matches else ['no_matched_samples']),
        matches=matches,
        rejection_counts=rejection_counts,
        clock=clock,
        counts=dict(lio_input=len(lio_clean), gnss_input=gnss_input, matched=len(matches)),
        config=dict(cfg),
    )
    return result
