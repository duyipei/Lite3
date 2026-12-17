"""Robust rigid SE(3) registration (no scale, no non-rigid deformation).

Model: p_ENU = R * p_MAP + t, R in SO(3).
"""
import math
import numpy as np

from .transforms import orthonormalize_rotation, rotmat_to_quat

DEFAULT_CONFIG = dict(
    min_samples=10,
    max_iterations=800,
    random_seed=20261216,
    inlier_threshold_m=0.5,
    min_inliers=6,
    min_inlier_ratio=0.6,
    max_inlier_rmse_m=0.35,
    max_inlier_p95_m=0.6,
    max_segment_rmse_m=0.5,
    min_axis_ratio=0.02,
    min_second_std_m=0.2,
    min_extent_m=1.0,
    huber_delta_m=None,
    min_triangle_area_m2=0.25,
)


def weighted_kabsch(P, Q, weights=None):
    """Solve min sum w_i ||R p_i + t - q_i||^2 with R in SO(3) (unit scale)."""
    P = np.asarray(P, dtype=float).reshape(-1, 3)
    Q = np.asarray(Q, dtype=float).reshape(-1, 3)
    if len(P) != len(Q) or len(P) == 0:
        raise ValueError('invalid correspondence arrays')
    if weights is None:
        w = np.ones(len(P), dtype=float)
    else:
        w = np.asarray(weights, dtype=float).reshape(-1)
    w_sum = float(np.sum(w))
    if not math.isfinite(w_sum) or w_sum <= 0:
        raise ValueError('invalid weights')
    w = w / w_sum
    cp = np.sum(P * w[:, None], axis=0)
    cq = np.sum(Q * w[:, None], axis=0)
    Pc = P - cp
    Qc = Q - cq
    H = (Pc * w[:, None]).T @ Qc
    U, S, Vt = np.linalg.svd(H)
    d = np.linalg.det(Vt.T @ U.T)
    D = np.diag([1.0, 1.0, -1.0 if d < 0 else 1.0])
    R = Vt.T @ D @ U.T
    t = cq - R @ cp
    return R, t, S


def pose_observability(points, config=None):
    cfg = dict(DEFAULT_CONFIG)
    if config:
        cfg.update(config)
    P = np.asarray(points, dtype=float).reshape(-1, 3)
    n = len(P)
    if n == 0:
        return dict(n=0, degenerate=True, reasons=['no_points'], eigen_std_m=[0, 0, 0],
                    axis_ratio_2_1=0.0, axis_ratio_3_1=0.0, extent_m=0.0,
                    planar_trajectory=True, full_3d_observable=False)
    centered = P - np.mean(P, axis=0)
    cov = (centered.T @ centered) / max(1, n)
    eigvals = np.linalg.eigvalsh(cov)[::-1]
    eigvals = np.maximum(eigvals, 0.0)
    stds = np.sqrt(eigvals)
    ratio2 = float(stds[1] / stds[0]) if stds[0] > 1e-12 else 0.0
    ratio3 = float(stds[2] / stds[0]) if stds[0] > 1e-12 else 0.0
    extent = float(np.linalg.norm(np.max(P, axis=0) - np.min(P, axis=0)))
    reasons = []
    if n < int(cfg['min_samples']):
        reasons.append('insufficient_samples')
    if stds[0] < 1e-6:
        reasons.append('stationary_points')
    if ratio2 < float(cfg['min_axis_ratio']) or float(stds[1]) < float(cfg['min_second_std_m']):
        reasons.append('collinear_or_insufficient_spread')
    if extent < float(cfg['min_extent_m']):
        reasons.append('spatial_extent_too_small')
    planar = bool(ratio3 < 0.05 or float(stds[2]) < 0.05)
    return dict(n=n, degenerate=(len(reasons) > 0), reasons=reasons,
                eigen_std_m=[float(x) for x in stds],
                axis_ratio_2_1=ratio2, axis_ratio_3_1=ratio3,
                extent_m=extent, planar_trajectory=planar,
                full_3d_observable=(not planar))


def _fit_triplet_sample(rng, n, P, Q, threshold, cfg):
    best = None
    if n < 3:
        return None
    # include exhaustive-ish deterministic candidates when small
    for iteration in range(int(cfg['max_iterations'])):
        idx = rng.choice(n, size=3, replace=False)
        p = P[idx]
        edges = [np.linalg.norm(p[1] - p[0]), np.linalg.norm(p[2] - p[1]), np.linalg.norm(p[2] - p[0])]
        area = 0.5 * float(np.linalg.norm(np.cross(p[1] - p[0], p[2] - p[0])))
        if area < float(cfg['min_triangle_area_m2']):
            continue
        try:
            R, t, _ = weighted_kabsch(p, Q[idx])
        except ValueError:
            continue
        residual = np.linalg.norm(P @ R.T + t - Q, axis=1)
        inliers = residual <= threshold
        count = int(np.sum(inliers))
        score = float(np.median(residual[inliers])) if count else float('inf')
        if best is None or count > best[0] or (count == best[0] and score < best[1]):
            best = (count, score, R, t, inliers)
            if count == n:
                break
    return best


def robust_se3_registration(points_map, points_enu, config=None):
    """RANSAC + Huber-IRLS rigid SE(3) registration.

    Returns a report dict with success flag, estimated R/t/quaternion and metrics.
    """
    cfg = dict(DEFAULT_CONFIG)
    if config:
        cfg.update(config)
    P = np.asarray(points_map, dtype=float).reshape(-1, 3)
    Q = np.asarray(points_enu, dtype=float).reshape(-1, 3)
    if len(P) != len(Q):
        raise ValueError('points_map and points_enu differ in length')
    finite = np.all(np.isfinite(P), axis=1) & np.all(np.isfinite(Q), axis=1)
    P = P[finite]
    Q = Q[finite]
    obs = pose_observability(P, cfg)
    report = dict(success=False, criteria='SE(3) rigid, no scale (scale=1.0)',
                  config=dict(cfg), inputs=dict(samples=int(len(P))),
                  observability=obs, metrics={}, reasons=[])
    if len(P) < int(cfg['min_samples']):
        report['reasons'].append('insufficient_samples')
        report['status'] = 'DEGENERATE_TRAJECTORY'
        return report
    if obs['degenerate']:
        report['reasons'].extend(obs['reasons'])
        report['status'] = 'DEGENERATE_TRAJECTORY'
        return report
    threshold = float(cfg['inlier_threshold_m'])
    rng = np.random.RandomState(int(cfg['random_seed']))
    best = _fit_triplet_sample(rng, len(P), P, Q, threshold, cfg)
    # all-point candidate
    try:
        R0, t0, _ = weighted_kabsch(P, Q)
        r0 = np.linalg.norm(P @ R0.T + t0 - Q, axis=1)
        in0 = r0 <= threshold
        cand = (int(np.sum(in0)), float(np.median(r0[in0])) if np.any(in0) else float('inf'), R0, t0, in0)
        if best is None or cand[0] > best[0] or (cand[0] == best[0] and cand[1] < best[1]):
            best = cand
    except ValueError:
        pass
    if best is None:
        report['reasons'].append('no_valid_triplet')
        report['status'] = 'ALIGNMENT_FAILED'
        return report
    inliers = best[4]
    if int(np.sum(inliers)) < int(cfg['min_inliers']):
        report['reasons'].append('too_few_inliers')
        report['status'] = 'ALIGNMENT_FAILED'
        return report
    R = orthonormalize_rotation(best[2])
    t = np.asarray(best[3], dtype=float)
    delta = float(cfg['huber_delta_m']) if cfg.get('huber_delta_m') is not None else threshold
    weights = np.ones(len(P), dtype=float)
    for _ in range(25):
        residual = np.linalg.norm(P @ R.T + t - Q, axis=1)
        # refine using inliers only, Huber reweighting within inliers
        mask = residual <= threshold
        if int(np.sum(mask)) < int(cfg['min_inliers']):
            break
        w = np.zeros(len(P), dtype=float)
        r_in = residual[mask]
        w[mask] = np.where(r_in <= delta, 1.0, delta / np.maximum(r_in, 1e-12))
        try:
            R_new, t_new, _ = weighted_kabsch(P, Q, weights=w)
        except ValueError:
            break
        R_new = orthonormalize_rotation(R_new)
        change = float(np.linalg.norm(R_new - R)) + float(np.linalg.norm(t_new - t))
        R, t = R_new, t_new
        if change < 1e-9:
            break
    residual = np.linalg.norm(P @ R.T + t - Q, axis=1)
    masks = residual <= threshold
    inlier_res = residual[masks]
    if len(inlier_res) < int(cfg['min_inliers']):
        report['reasons'].append('too_few_inliers_after_refinement')
        report['status'] = 'ALIGNMENT_FAILED'
        return report
    rmse = float(np.sqrt(np.mean(inlier_res ** 2)))
    p95 = float(np.percentile(inlier_res, 95))
    max_res = float(np.max(inlier_res))
    inlier_ratio = float(np.sum(masks) / len(P))
    # temporal/spatial segment residuals (local deformation indicator)
    idx_inlier = np.where(masks)[0]
    segment_rmse = []
    if len(idx_inlier) >= 4:
        chunks = np.array_split(idx_inlier, 4)
        segment_rmse = [float(np.sqrt(np.mean(residual[c] ** 2))) for c in chunks if len(c)]
    max_segment = max(segment_rmse) if segment_rmse else rmse
    metrics = dict(
        inlier_count=int(np.sum(masks)), outlier_count=int(len(P) - np.sum(masks)),
        inlier_ratio=inlier_ratio, rmse_m=rmse, p95_m=p95, max_inlier_residual_m=max_res,
        all_rmse_m=float(np.sqrt(np.mean(residual ** 2))),
        median_inlier_residual_m=float(np.median(inlier_res)),
        segment_rmse_m=segment_rmse,
        max_segment_rmse_m=max_segment,
        non_rigid_deformation_suspected=bool(max_segment > float(cfg['max_segment_rmse_m'])),
        scale_applied=1.0,
    )
    report.update(success=True, R=R.tolist(), t=t.tolist(),
                  quaternion_xyzw=rotmat_to_quat(R).tolist(), metrics=metrics)
    failures = []
    if inlier_ratio < float(cfg['min_inlier_ratio']):
        failures.append('inlier_ratio_too_low')
    if rmse > float(cfg['max_inlier_rmse_m']):
        failures.append('rmse_too_large')
    if p95 > float(cfg['max_inlier_p95_m']):
        failures.append('p95_too_large')
    if metrics['non_rigid_deformation_suspected']:
        failures.append('non_rigid_deformation_suspected')
    report['quality_failures'] = failures
    report['quality_ok'] = (len(failures) == 0)
    if failures:
        report['reasons'].extend(failures)
        report['status'] = 'ALIGNMENT_FAILED'
        report['success'] = False
    else:
        report['status'] = 'OK'
    return report
