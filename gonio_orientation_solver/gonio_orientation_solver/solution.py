"""Goniometer orientation solution as a pure function of frame rotations.

The node (gonio_orientation_solver.py) reads the rotations from TF; a planner
can pass rotations of any robot state. The solution aligns a frame carried by
a goniometer (gonio end effector) with a frame on the gripper (gripper end
effector):

    R_base * R(0, -q2, q3) * R_endeffector_in_chuck
        == R_z_axis * R(q1, 0, 0) * R_gripper_in_toolchanger

with R(alpha, beta, gamma) = Rz(alpha) Ry(beta) Rx(gamma) and q1 the T axis.
"""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares


@dataclass(frozen=True)
class GonioChain:
    """Frames the solution of one goniometer is expressed in."""
    base: str        # rotation in world, before the goniometer joints
    chuck: str       # the gonio end effector is given relative to this frame
    # Joints the values q1, q2, q3 belong to (names in the node's response).
    # q2 turns about y and is stage 2, q3 turns about x and is stage 1, as
    # pm_moveit_server applies them (checked by forward kinematics).
    joint_names: tuple


GONIO_CHAINS = {
    'right': GonioChain('Gonio_Right_Stage_1_Bottom', 'Gonio_Right_Chuck_Origin',
                        ('T_Axis_Joint', 'Gonio_Right_Stage_2_Joint',
                         'Gonio_Right_Stage_1_Joint')),
    'left': GonioChain('Gonio_Left_Base', 'Gonio_Left_Chuck_Origin',
                       ('T_Axis_Joint', 'Gonio_Left_Stage_2_Joint',
                        'Gonio_Left_Stage_1_Joint')),
}
# The gripper end effector is given relative to TOOLCHANGER, the T axis turns
# about z of Z_AXIS (world rotation).
Z_AXIS = 'Z_Axis'
TOOLCHANGER = 't_axis_toolchanger'

INITIAL_GUESSES = (
    (0.0, 0.0, 0.0),
    (np.pi, 0.0, 0.0),
    (-np.pi, 0.0, 0.0),
    (0.0, 0.05, 0.0),
    (0.0, -0.05, 0.0),
    (np.pi, 0.05, 0.0),
    (np.pi, -0.05, 0.0),
)


@dataclass(frozen=True)
class GonioSolution:
    success: bool
    values: tuple = ()   # (q1, q2, q3)
    cost: float = float('inf')


def euler_rotation(alpha, beta, gamma):
    """Rz(alpha) * Ry(beta) * Rx(gamma)."""
    ca, sa = np.cos(alpha), np.sin(alpha)
    cb, sb = np.cos(beta), np.sin(beta)
    cg, sg = np.cos(gamma), np.sin(gamma)
    rz = np.array([[ca, -sa, 0.0], [sa, ca, 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[cb, 0.0, sb], [0.0, 1.0, 0.0], [-sb, 0.0, cb]])
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cg, -sg], [0.0, sg, cg]])
    return rz @ ry @ rx


def quaternion_matrix(x, y, z, w):
    """Rotation matrix of a quaternion, as the node computed it."""
    return np.array([
        [1 - 2 * y**2 - 2 * z**2, 2 * x * y - 2 * w * z, 2 * x * z + 2 * w * y],
        [2 * x * y + 2 * w * z, 1 - 2 * x**2 - 2 * z**2, 2 * y * z - 2 * w * x],
        [2 * x * z - 2 * w * y, 2 * y * z + 2 * w * x, 1 - 2 * x**2 - 2 * y**2],
    ], dtype=np.float64)


def residual(values, base, endeffector_in_chuck, z_axis, gripper_in_toolchanger):
    q1, q2, q3 = values
    gonio = base @ euler_rotation(0.0, -q2, q3) @ endeffector_in_chuck
    gripper = z_axis @ euler_rotation(q1, 0.0, 0.0) @ gripper_in_toolchanger
    return (gonio - gripper).flatten()


def solve_gonio(base, endeffector_in_chuck, z_axis, gripper_in_toolchanger):
    """Joint values (q1, q2, q3) from 3x3 rotation matrices: `base` and
    `z_axis` in world, the gonio end effector relative to the chuck frame, the
    gripper end effector relative to the toolchanger frame. Several initial
    guesses avoid local minima (for example the T axis near +-180 degrees);
    the successful result with the lowest cost is returned."""
    matrices = [np.asarray(m, dtype=np.float64)
                for m in (base, endeffector_in_chuck, z_axis, gripper_in_toolchanger)]
    best = None
    for guess in INITIAL_GUESSES:
        result = least_squares(residual, np.array(guess, dtype=np.float64), method='lm',
                               args=tuple(matrices))
        if result.success and (best is None or result.cost < best.cost):
            best = result
    if best is None:
        return GonioSolution(False)
    return GonioSolution(True, tuple(float(v) for v in best.x), float(best.cost))
