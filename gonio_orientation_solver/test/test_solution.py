"""solve_gonio against the node's former sympy formulation and known solutions."""

import numpy as np
import pytest
import sympy as sp
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from gonio_orientation_solver.solution import (
    INITIAL_GUESSES, euler_rotation, quaternion_matrix, solve_gonio)


def reference(base, endeffector, z_axis, gripper):
    """The equations as the node evaluated them before (sympy, subs/evalf)."""
    q1, q2, q3 = sp.symbols('q1 q2 q3')

    def euler(alpha, beta, gamma):
        rz = sp.Matrix([[sp.cos(alpha), -sp.sin(alpha), 0], [sp.sin(alpha), sp.cos(alpha), 0],
                        [0, 0, 1]])
        ry = sp.Matrix([[sp.cos(beta), 0, sp.sin(beta)], [0, 1, 0],
                        [-sp.sin(beta), 0, sp.cos(beta)]])
        rx = sp.Matrix([[1, 0, 0], [0, sp.cos(gamma), -sp.sin(gamma)],
                        [0, sp.sin(gamma), sp.cos(gamma)]])
        return rz * ry * rx

    gonio = sp.Matrix(base) * euler(0, -q2, q3) * sp.Matrix(endeffector)
    gripper_side = sp.Matrix(z_axis) * euler(q1, 0, 0) * sp.Matrix(gripper)

    def equations(values):
        subs = dict(zip((q1, q2, q3), values))
        return np.array(gonio.subs(subs).evalf() - gripper_side.subs(subs).evalf()
                        ).astype(np.float64).flatten()

    best = None
    for guess in INITIAL_GUESSES:
        result = least_squares(equations, np.array(guess, dtype=np.float64), method='lm')
        if result.success and (best is None or result.cost < best.cost):
            best = result
    return best


def problem(seed):
    """Rotations with a known solution: small tilts as on the robot."""
    rng = np.random.default_rng(seed)

    def tilt(scale):
        return Rotation.from_rotvec(rng.normal(0.0, scale, 3)).as_matrix()

    solution = (rng.uniform(-3.0, 3.0), rng.uniform(-0.1, 0.1), rng.uniform(-0.1, 0.1))
    base, endeffector, z_axis = tilt(0.01), tilt(0.05), tilt(0.01)
    gonio = base @ euler_rotation(0.0, -solution[1], solution[2]) @ endeffector
    gripper = (z_axis @ euler_rotation(solution[0], 0.0, 0.0)).T @ gonio
    return (base, endeffector, z_axis, gripper), solution


@pytest.mark.parametrize('seed', [1, 2, 3])
def test_matches_former_sympy_formulation(seed):
    rotations, _ = problem(seed)
    expected = reference(*rotations)
    result = solve_gonio(*rotations)
    assert result.success and expected.success
    assert result.values == pytest.approx(tuple(expected.x), abs=1e-9)


@pytest.mark.parametrize('seed', range(10, 20))
def test_recovers_known_solution(seed):
    rotations, solution = problem(seed)
    result = solve_gonio(*rotations)
    assert result.success and result.cost < 1e-20
    # T is only defined modulo 2 pi
    assert np.angle(np.exp(1j * (result.values[0] - solution[0]))) == pytest.approx(0, abs=1e-8)
    assert result.values[1:] == pytest.approx(solution[1:], abs=1e-8)


def test_quaternion_matrix_is_the_rotation_matrix():
    q = Rotation.from_rotvec([0.1, -0.2, 0.3]).as_quat()
    assert quaternion_matrix(*q) == pytest.approx(Rotation.from_quat(q).as_matrix(), abs=1e-12)


def test_response_names_follow_the_execution_mapping():
    """pm_moveit_server applies value 3 to stage 1 and value 2 to stage 2."""
    from gonio_orientation_solver.solution import GONIO_CHAINS
    for side in ('right', 'left'):
        names = GONIO_CHAINS[side].joint_names
        assert names[0] == 'T_Axis_Joint'
        assert names[1].endswith('_Stage_2_Joint') and names[2].endswith('_Stage_1_Joint')
