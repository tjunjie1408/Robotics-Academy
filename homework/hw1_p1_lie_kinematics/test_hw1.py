"""Automated pytest suite for HW1 (Stage P1): Lie groups, PoE FK, and DLS IK."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.linalg import expm

ROOT = Path(__file__).resolve().parents[2]
MR_PATH = ROOT / "resources" / "repos" / "ModernRobotics" / "packages" / "Python"
if str(MR_PATH) not in sys.path:
    sys.path.insert(0, str(MR_PATH))

import modern_robotics as mr  # noqa: E402

from homework.hw1_p1_lie_kinematics.student_todo import (  # noqa: E402
    damped_least_squares_ik,
    poe_forward_kinematics,
    se3_exp,
    so3_exp,
    so3_log,
)


def _skew3(v: np.ndarray) -> np.ndarray:
    return np.array(
        [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]],
        dtype=float,
    )


def _se3_hat(xi: np.ndarray) -> np.ndarray:
    mat = np.zeros((4, 4), dtype=float)
    mat[:3, :3] = _skew3(xi[:3])
    mat[:3, 3] = xi[3:]
    return mat


def _ur5_style_arm() -> tuple[np.ndarray, np.ndarray]:
    """Return (M, S_list) for a 6R UR5-inspired spatial manipulator (in meters)."""
    W1, W2, L1, L2, H1, H2 = 0.109, 0.082, 0.425, 0.392, 0.089, 0.095
    M = np.array(
        [
            [-1.0, 0.0, 0.0, L1 + L2],
            [0.0, 0.0, 1.0, W1 + W2],
            [0.0, 1.0, 0.0, H1 - H2],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
    S_list = np.array(
        [
            [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, -H1, 0.0, 0.0],
            [0.0, 1.0, 0.0, -H1, 0.0, L1],
            [0.0, 1.0, 0.0, -H1, 0.0, L1 + L2],
            [0.0, 0.0, -1.0, -W1, L1 + L2, 0.0],
            [0.0, 1.0, 0.0, H2 - H1, 0.0, L1 + L2],
        ],
        dtype=float,
    ).T
    return M, S_list


def _se3_error_norm(T_curr: np.ndarray, T_target: np.ndarray) -> float:
    T_err = np.linalg.inv(T_curr) @ T_target
    se3_mat = mr.MatrixLog6(T_err)
    twist = mr.se3ToVec(se3_mat)
    return float(np.linalg.norm(twist))


def test_so3_exp_known_basis_rotations() -> None:
    Rx = so3_exp(np.array([np.pi / 2.0, 0.0, 0.0]))
    Ry = so3_exp(np.array([0.0, np.pi / 2.0, 0.0]))
    Rz = so3_exp(np.array([0.0, 0.0, np.pi / 2.0]))

    np.testing.assert_allclose(Rx, [[1, 0, 0], [0, 0, -1], [0, 1, 0]], atol=1e-12)
    np.testing.assert_allclose(Ry, [[0, 0, 1], [0, 1, 0], [-1, 0, 0]], atol=1e-12)
    np.testing.assert_allclose(Rz, [[0, -1, 0], [1, 0, 0], [0, 0, 1]], atol=1e-12)


def test_so3_exp_orthogonality_det_and_small_angle() -> None:
    rng = np.random.default_rng(7)
    samples = [
        np.zeros(3),
        1e-12 * np.array([1.0, -2.0, 3.0]),
        1e-10 * np.array([-0.5, 0.8, 0.2]),
        1e-7 * np.array([0.3, -0.4, 0.85]),
    ]
    for _ in range(25):
        axis = rng.normal(size=3)
        axis /= np.linalg.norm(axis)
        samples.append(axis * rng.uniform(0.0, 2.5))

    for w in samples:
        R = so3_exp(w)
        assert R.shape == (3, 3)
        np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-11)
        np.testing.assert_allclose(np.linalg.det(R), 1.0, atol=1e-11)
        np.testing.assert_allclose(R, expm(_skew3(w)), atol=1e-11)


def test_so3_log_roundtrip_regular_and_small() -> None:
    rng = np.random.default_rng(19)
    omegas = [
        np.zeros(3),
        1e-10 * np.array([1.0, -2.0, 2.0]) / 3.0,
        1e-6 * np.array([-0.4, 0.7, 0.5]),
    ]
    for _ in range(30):
        axis = rng.normal(size=3)
        axis /= np.linalg.norm(axis)
        omegas.append(axis * rng.uniform(0.05, np.pi - 0.05))

    for w in omegas:
        R = so3_exp(w)
        w_rec = so3_log(R)
        assert w_rec.shape == (3,)
        assert np.all(np.isfinite(w_rec))
        np.testing.assert_allclose(w_rec, w, atol=1e-9)
        np.testing.assert_allclose(so3_exp(w_rec), R, atol=1e-10)


@pytest.mark.parametrize(
    "axis",
    [
        np.array([1.0, 0.0, 0.0]),
        np.array([0.0, 1.0, 0.0]),
        np.array([0.0, 0.0, 1.0]),
        np.array([1.0, -1.0, 1.0]) / np.sqrt(3.0),
        np.array([-1.0, 2.0, -2.0]) / 3.0,
        np.array([0.0, 1.0, -1.0]) / np.sqrt(2.0),
    ],
)
def test_so3_log_pi_singularity(axis: np.ndarray) -> None:
    for angle in (np.pi, np.pi - 1e-7):
        w = axis * angle
        R = so3_exp(w)
        w_rec = so3_log(R)
        assert w_rec.shape == (3,)
        assert np.all(np.isfinite(w_rec))
        np.testing.assert_allclose(np.linalg.norm(w_rec), angle, atol=1e-6)
        tol_R = 1e-7 if angle == np.pi else 1e-6
        np.testing.assert_allclose(so3_exp(w_rec), R, atol=tol_R)


def test_se3_exp_matches_scipy_expm() -> None:
    rng = np.random.default_rng(101)
    twists = [
        np.zeros(6),
        np.array([0.0, 0.0, 0.0, 1.2, -3.4, 5.6]),
        np.array([1e-10, -2e-10, 1e-10, 0.7, -0.4, 1.1]),
        np.array([np.pi, 0.0, 0.0, 0.5, 0.2, -0.3]),
    ]
    for _ in range(20):
        twists.append(rng.normal(scale=1.2, size=6))

    for xi in twists:
        T = se3_exp(xi)
        T_ref = expm(_se3_hat(xi))
        assert T.shape == (4, 4)
        np.testing.assert_allclose(T, T_ref, atol=1e-10)
        np.testing.assert_allclose(T[3, :], [0.0, 0.0, 0.0, 1.0], atol=1e-12)
        np.testing.assert_allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-11)
        np.testing.assert_allclose(np.linalg.det(T[:3, :3]), 1.0, atol=1e-11)


def test_poe_forward_kinematics_matches_modern_robotics() -> None:
    # 1. Textbook 3-DOF RRPR chain
    M3 = np.array([[-1, 0, 0, 0], [0, 1, 0, 6], [0, 0, -1, 2], [0, 0, 0, 1]], dtype=float)
    S3 = np.array([[0, 0, 1, 4, 0, 0], [0, 0, 0, 0, 1, 0], [0, 0, -1, -6, 0, -0.1]], dtype=float).T
    q3 = np.array([np.pi / 2.0, 3.0, np.pi])
    np.testing.assert_allclose(poe_forward_kinematics(M3, S3, q3), mr.FKinSpace(M3, S3, q3), atol=1e-11)

    # 2. 6R UR5-inspired arm at home and random poses
    M6, S6 = _ur5_style_arm()
    np.testing.assert_allclose(poe_forward_kinematics(M6, S6, np.zeros(6)), M6, atol=1e-12)

    rng = np.random.default_rng(2026)
    for _ in range(15):
        q6 = rng.uniform(-np.pi, np.pi, size=6)
        np.testing.assert_allclose(poe_forward_kinematics(M6, S6, q6), mr.FKinSpace(M6, S6, q6), atol=1e-11)


def test_damped_least_squares_ik_regular_config() -> None:
    M6, S6 = _ur5_style_arm()
    q_true = np.array([0.45, -1.05, 1.35, -0.82, 1.12, -0.64])
    T_target = mr.FKinSpace(M6, S6, q_true)
    q_init = q_true + np.array([0.25, -0.20, 0.22, -0.18, 0.15, -0.20])

    q_sol = damped_least_squares_ik(M6, S6, T_target, q_init, damping=0.05, max_iters=150, tol=1e-5)
    assert q_sol.shape == (6,)
    assert np.all(np.isfinite(q_sol))
    T_sol = mr.FKinSpace(M6, S6, q_sol)
    assert _se3_error_norm(T_sol, T_target) < 1e-4


def test_damped_least_squares_ik_from_singular_and_unreachable_configs() -> None:
    M6, S6 = _ur5_style_arm()
    # Target reachable from a well-conditioned pose, but initialize at exact arm-straight singularity q=0
    q_true = np.array([0.35, -0.75, 1.05, -0.45, 0.85, -0.30])
    T_target = mr.FKinSpace(M6, S6, q_true)
    q_singular = np.zeros(6)

    q_sol = damped_least_squares_ik(M6, S6, T_target, q_singular, damping=0.08, max_iters=250, tol=1e-4)
    assert q_sol.shape == (6,)
    assert np.all(np.isfinite(q_sol))
    assert np.linalg.norm(q_sol) < 25.0  # must not explode near singularity
    T_sol = mr.FKinSpace(M6, S6, q_sol)
    assert _se3_error_norm(T_sol, T_target) < 1e-3

    # Theoretical SVD bound on a single DLS step at exact singularity: ||dq|| <= ||V_b|| / (2 * lambda)
    lam = 0.2
    T_far = M6.copy()
    T_far[0, 3] = 2.5
    err_norm = _se3_error_norm(M6, T_far)
    q_step = damped_least_squares_ik(M6, S6, T_far, q_singular, damping=lam, max_iters=1, tol=1e-5)
    assert np.all(np.isfinite(q_step))
    step_norm = float(np.linalg.norm(q_step - q_singular))
    assert step_norm <= (0.5 / lam) * err_norm + 1e-6

    # Unreachable target with moderate iterations remains finite (no NaN/Inf blow-up)
    q_unreach = damped_least_squares_ik(M6, S6, T_far, q_singular, damping=0.25, max_iters=40, tol=1e-5)
    assert q_unreach.shape == (6,)
    assert np.all(np.isfinite(q_unreach))
    assert np.linalg.norm(q_unreach) < 100.0
