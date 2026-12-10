"""
Best-fit orientation for a tool that can only rotate about one axis.

Pure numpy, no ROS. Rotation matrices are 3x3 arrays, quaternions are (x, y, z, w).

The tool orientation can only change as R(theta) = Rot(a, theta) @ R_ee, where a is the
rotation axis in world coordinates. The best theta maximizes trace(R_target.T @ R(theta)),
which is the same as minimizing the remaining rotation angle. With M = R_ee @ R_target.T
and K = skew(a):

    trace(Rot(a, theta) @ M) = const + cos(theta) * A + sin(theta) * B
    A = trace(M) - a.T @ M @ a
    B = trace(K @ M)

so theta = atan2(B, A). If A and B are both ~0 the target differs only by tilt and every
theta is equally good; theta = 0 is returned (keep the current rotation).
"""

import math

import numpy as np


def quaternion_to_matrix(q):
    """Convert a quaternion (x, y, z, w) to a 3x3 rotation matrix."""
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quaternion(R):
    """Convert a 3x3 rotation matrix to a quaternion (x, y, z, w) with w >= 0."""
    R = np.asarray(R, dtype=float)
    trace = np.trace(R)
    if trace > 0:
        s = 2.0 * math.sqrt(trace + 1.0)
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s,
             (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        q = [0.25 * s, (R[0, 1] + R[1, 0]) / s,
             (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        q = [(R[0, 1] + R[1, 0]) / s, 0.25 * s,
             (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else:
        s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s,
             0.25 * s, (R[1, 0] - R[0, 1]) / s]
    q = np.array(q)
    q /= np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def skew(a):
    """Cross-product matrix of a 3-vector."""
    return np.array([[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]])


def rotation_about_axis(axis, theta):
    """Rotation matrix for a rotation of theta (rad) about a unit axis (Rodrigues)."""
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    K = skew(a)
    return np.eye(3) + math.sin(theta) * K + (1.0 - math.cos(theta)) * (K @ K)


def rotation_angle(R_a, R_b):
    """Angle (rad) of the rotation between two orientations."""
    cos_angle = (np.trace(np.asarray(R_a).T @ np.asarray(R_b)) - 1.0) / 2.0
    return math.acos(max(-1.0, min(1.0, cos_angle)))


def best_rotation_about_axis(R_current, R_target, axis, eps=1e-12):
    """
    Return (theta, residual) for the best rotation about axis.

    theta: rotation (rad, in (-pi, pi]) to apply about axis (world frame, pre-multiplied).
    residual: remaining angle (rad) between Rot(axis, theta) @ R_current and R_target.
    """
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    M = np.asarray(R_current) @ np.asarray(R_target).T
    A = np.trace(M) - a @ M @ a
    B = np.trace(skew(a) @ M)
    theta = 0.0 if math.hypot(A, B) < eps else math.atan2(B, A)
    R_best = rotation_about_axis(a, theta) @ R_current
    return theta, rotation_angle(R_best, R_target)


def choose_joint_target(current, delta, lower, upper):
    """
    Pick current + delta + k*2pi within [lower, upper] with the smallest move.

    Returns None if no equivalent angle is within the limits.
    """
    candidates = [current + delta + k * 2.0 * math.pi for k in (-1, 0, 1)]
    valid = [c for c in candidates if lower <= c <= upper]
    if not valid:
        return None
    return min(valid, key=lambda c: abs(c - current))
