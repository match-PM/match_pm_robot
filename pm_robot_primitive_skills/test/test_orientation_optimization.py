import math

import numpy as np
import pytest

from pm_robot_primitive_skills.py_modules.orientation_optimization import (
    best_rotation_about_axis,
    choose_joint_target,
    matrix_to_quaternion,
    quaternion_to_matrix,
    rotation_about_axis,
    rotation_angle,
)

Z = np.array([0.0, 0.0, 1.0])


def random_rotation(rng):
    q = rng.normal(size=4)
    return quaternion_to_matrix(q / np.linalg.norm(q))


def brute_force_residual(R_current, R_target, axis, steps=20000):
    thetas = np.linspace(-math.pi, math.pi, steps)
    return min(rotation_angle(rotation_about_axis(axis, t) @ R_current, R_target)
               for t in thetas)


def test_quaternion_round_trip():
    rng = np.random.default_rng(0)
    for _ in range(50):
        R = random_rotation(rng)
        assert np.allclose(quaternion_to_matrix(matrix_to_quaternion(R)), R, atol=1e-12)


def test_pure_rotation_about_axis_has_no_residual():
    rng = np.random.default_rng(1)
    R_current = random_rotation(rng)
    R_target = rotation_about_axis(Z, math.radians(37.0)) @ R_current
    theta, residual = best_rotation_about_axis(R_current, R_target, Z)
    assert math.isclose(theta, math.radians(37.0), abs_tol=1e-9)
    assert residual < 1e-9


def test_pure_tilt_keeps_current_rotation():
    R_current = np.eye(3)
    R_target = rotation_about_axis([1.0, 0.0, 0.0], math.radians(5.0))
    theta, residual = best_rotation_about_axis(R_current, R_target, Z)
    assert abs(theta) < 1e-9
    assert math.isclose(residual, math.radians(5.0), abs_tol=1e-9)


def test_rotation_plus_tilt():
    tilt = rotation_about_axis([1.0, 0.0, 0.0], math.radians(3.0))
    R_target = rotation_about_axis(Z, math.radians(-120.0)) @ tilt
    theta, residual = best_rotation_about_axis(np.eye(3), R_target, Z)
    assert math.isclose(theta, math.radians(-120.0), abs_tol=1e-6)
    assert math.isclose(residual, math.radians(3.0), abs_tol=1e-9)


@pytest.mark.parametrize('seed', range(20))
def test_matches_brute_force_with_tilted_axis(seed):
    rng = np.random.default_rng(seed)
    axis = Z + rng.normal(scale=0.05, size=3)
    axis /= np.linalg.norm(axis)
    R_current = random_rotation(rng)
    R_target = random_rotation(rng)
    _, residual = best_rotation_about_axis(R_current, R_target, axis)
    assert residual <= brute_force_residual(R_current, R_target, axis) + 1e-6


def test_choose_joint_target_respects_limits():
    lower, upper = math.radians(-150.0), math.radians(200.0)
    # Simple case: inside limits.
    assert math.isclose(choose_joint_target(0.0, 0.5, lower, upper), 0.5)
    # -170 deg is outside, the equivalent +190 deg is inside.
    target = choose_joint_target(0.0, math.radians(-170.0), lower, upper)
    assert math.isclose(target, math.radians(190.0))
    # +195 deg is inside the limits (its equivalent -165 deg is not), so it is used.
    assert math.isclose(choose_joint_target(0.0, math.radians(195.0), lower, upper),
                        math.radians(195.0))
    # -155 deg / +205 deg are both outside the limits.
    assert choose_joint_target(0.0, math.radians(-155.0), lower, upper) is None
