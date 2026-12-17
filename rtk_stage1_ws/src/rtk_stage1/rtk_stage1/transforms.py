"""Quaternion (ROS xyzw) and SE(3) helpers using only numpy."""
import math
import numpy as np

EPS = 1e-12


def as_matrix3(value):
    arr = np.asarray(value, dtype=float)
    if arr.shape != (3, 3):
        raise ValueError('expected 3x3 matrix')
    return arr


def quat_identity():
    return np.array([0.0, 0.0, 0.0, 1.0], dtype=float)


def quat_normalize(q):
    q = np.asarray(q, dtype=float).reshape(4)
    n = float(np.linalg.norm(q))
    if not np.isfinite(n) or n < EPS:
        raise ValueError('invalid quaternion')
    return q / n


def quat_to_rotmat(q):
    x, y, z, w = quat_normalize(q)
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array([
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ], dtype=float)


def rotmat_to_quat(R):
    """Stable rotation matrix -> quaternion [x, y, z, w] with w >= 0."""
    R = as_matrix3(R)
    tr = float(np.trace(R))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = quat_normalize([x, y, z, w])
    if q[3] < 0:
        q = -q
    return q


def quat_multiply(a, b):
    ax, ay, az, aw = quat_normalize(a)
    bx, by, bz, bw = quat_normalize(b)
    return quat_normalize([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ])


def quat_conjugate(q):
    x, y, z, w = quat_normalize(q)
    return np.array([-x, -y, -z, w], dtype=float)


def quat_angle_between(a, b):
    """Geodesic angle (radians) between two orientations."""
    a = quat_normalize(a)
    b = quat_normalize(b)
    dot = abs(float(np.dot(a, b)))
    dot = min(1.0, max(-1.0, dot))
    return 2.0 * math.acos(dot)


def quat_slerp(q0, q1, fraction):
    q0 = quat_normalize(q0)
    q1 = quat_normalize(q1)
    t = float(fraction)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    dot = min(1.0, max(-1.0, dot))
    if dot > 0.9995:
        return quat_normalize(q0 + t * (q1 - q0))
    theta0 = math.acos(dot)
    sin0 = math.sin(theta0)
    theta = theta0 * t
    s0 = math.sin(theta0 - theta) / sin0
    s1 = math.sin(theta) / sin0
    return quat_normalize(s0 * q0 + s1 * q1)


def rotz(angle_rad):
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=float)


def roty(angle_rad):
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=float)


def rotx(angle_rad):
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=float)


def rpy_to_quat(roll_rad, pitch_rad, yaw_rad):
    return rotmat_to_quat(rotz(yaw_rad) @ roty(pitch_rad) @ rotx(roll_rad))


def quat_to_rpy(q):
    R = quat_to_rotmat(q)
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return roll, pitch, yaw


def wrap_rad(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def wrap_deg(angle):
    return (angle + 180.0) % 360.0 - 180.0


def se3_compose(Ra, ta, Rb, tb):
    return Ra @ Rb, Ra @ tb + ta


def se3_inverse(R, t):
    R = as_matrix3(R)
    return R.T, -R.T @ np.asarray(t, dtype=float)


def se3_apply(R, t, point):
    return as_matrix3(R) @ np.asarray(point, dtype=float).reshape(3) + np.asarray(t, dtype=float).reshape(3)


def orthonormalize_rotation(R):
    """Project a near-rotation matrix onto SO(3)."""
    U, _, Vt = np.linalg.svd(as_matrix3(R))
    R2 = U @ Vt
    if np.linalg.det(R2) < 0:
        U[:, -1] *= -1.0
        R2 = U @ Vt
    return R2
