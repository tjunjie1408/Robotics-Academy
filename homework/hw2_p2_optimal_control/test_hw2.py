"""Automated pytest suite for HW2 (Stage P2 Optimal Control)."""

from __future__ import annotations

import numpy as np
import pytest
from scipy.linalg import solve_discrete_are

from homework.hw2_p2_optimal_control.student_todo import (
    delay_compensated_state_predictor,
    mppi_control_step,
    rk4_step,
    solve_discrete_lqr,
)


def _pendulum_dynamics(x: np.ndarray, u: np.ndarray) -> np.ndarray:
    """Undamped torque-driven simple pendulum (g/l = 9.81, m*l^2 = 1.0)."""
    theta, omega = float(x[0]), float(x[1])
    tau = float(u[0])
    return np.array([omega, -9.81 * np.sin(theta) + tau], dtype=float)


def _pendulum_energy(x: np.ndarray) -> float:
    theta, omega = float(x[0]), float(x[1])
    return 0.5 * omega * omega + 9.81 * (1.0 - np.cos(theta))


def test_rk4_step_energy_conservation() -> None:
    """Classic RK4 should preserve undamped pendulum energy within 1e-4 over 500 steps."""
    x = np.array([1.1, 0.0], dtype=float)
    u = np.array([0.0], dtype=float)
    dt = 0.02
    e0 = _pendulum_energy(x)

    max_drift = 0.0
    for _ in range(500):
        x = rk4_step(_pendulum_dynamics, x, u, dt)
        assert x.shape == (2,)
        max_drift = max(max_drift, abs(_pendulum_energy(x) - e0))

    assert max_drift < 1e-4, f"Energy drift too large: {max_drift:.3e}"


def test_rk4_step_fourth_order_accuracy() -> None:
    """On dx/dt = -x, a single RK4 step matches the 4th-order Taylor polynomial."""
    f = lambda x, _u: -x
    x0 = np.array([2.0], dtype=float)
    u0 = np.array([0.0], dtype=float)
    dt = 0.1
    expected = x0 * (1.0 - dt + dt**2 / 2.0 - dt**3 / 6.0 + dt**4 / 24.0)
    out = rk4_step(f, x0, u0, dt)
    np.testing.assert_allclose(out, expected, atol=1e-12)


def test_solve_discrete_lqr_matches_scipy_dare() -> None:
    """Riccati recursion must recover SciPy's DARE solution and stabilize the plant."""
    dt = 0.05
    A = np.array([[1.0, dt], [0.0, 1.0]], dtype=float)
    B = np.array([[0.5 * dt * dt], [dt]], dtype=float)
    Q = np.diag([10.0, 1.0])
    R = np.array([[0.2]], dtype=float)

    K, P = solve_discrete_lqr(A, B, Q, R, max_iters=1000, tol=1e-11)
    P_ref = solve_discrete_are(A, B, Q, R)
    K_ref = np.linalg.solve(R + B.T @ P_ref @ B, B.T @ P_ref @ A)

    assert K.shape == (1, 2)
    assert P.shape == (2, 2)
    np.testing.assert_allclose(P, P.T, atol=1e-9)
    eigs_p = np.linalg.eigvalsh(P)
    assert np.all(eigs_p > 0.0), f"P must be SPD, got eigenvalues {eigs_p}"
    np.testing.assert_allclose(P, P_ref, rtol=1e-6, atol=1e-6)
    np.testing.assert_allclose(K, K_ref, rtol=1e-6, atol=1e-6)

    spectral_radius = float(np.max(np.abs(np.linalg.eigvals(A - B @ K))))
    assert spectral_radius < 1.0, f"Closed-loop unstable: rho={spectral_radius:.4f}"


def test_solve_discrete_lqr_mimo_system() -> None:
    """Check multi-input coupled system for symmetry, accuracy, and stability."""
    A = np.array(
        [
            [1.0, 0.0, 0.05, 0.0],
            [0.0, 1.0, 0.0, 0.05],
            [0.0, 0.0, 0.96, 0.01],
            [0.0, 0.0, -0.01, 0.96],
        ],
        dtype=float,
    )
    B = np.array([[0.0, 0.0], [0.0, 0.0], [0.05, 0.0], [0.0, 0.05]], dtype=float)
    Q = np.diag([8.0, 6.0, 1.0, 1.0])
    R = np.diag([0.5, 0.8])

    K, P = solve_discrete_lqr(A, B, Q, R, max_iters=1000, tol=1e-11)
    P_ref = solve_discrete_are(A, B, Q, R)
    K_ref = np.linalg.solve(R + B.T @ P_ref @ B, B.T @ P_ref @ A)

    np.testing.assert_allclose(P, P_ref, rtol=1e-5, atol=1e-5)
    np.testing.assert_allclose(K, K_ref, rtol=1e-5, atol=1e-5)
    assert np.max(np.abs(np.linalg.eigvals(A - B @ K))) < 1.0


def test_delay_compensated_state_predictor_empty_history() -> None:
    """Zero-delay history must return a copy equal to the measured state."""
    x_meas = np.array([0.3, -0.7], dtype=float)
    u_hist = np.zeros((0, 1), dtype=float)
    pred = delay_compensated_state_predictor(_pendulum_dynamics, x_meas, u_hist, 0.02)
    np.testing.assert_allclose(pred, x_meas, atol=1e-12)
    assert pred is not x_meas


def test_delay_compensated_state_predictor_matches_ground_truth() -> None:
    """Rolling forward across delayed controls must match ground-truth RK4 rollout."""
    dt = 0.02
    x_meas = np.array([0.4, -0.25], dtype=float)
    u_hist = np.array([[0.8], [0.8], [-0.4], [-0.4], [0.2], [0.5], [0.5], [-0.9]], dtype=float)

    # Ground-truth reference computed directly
    x_ref = x_meas.copy()
    for k in range(len(u_hist)):
        u = u_hist[k]
        k1 = _pendulum_dynamics(x_ref, u)
        k2 = _pendulum_dynamics(x_ref + 0.5 * dt * k1, u)
        k3 = _pendulum_dynamics(x_ref + 0.5 * dt * k2, u)
        k4 = _pendulum_dynamics(x_ref + dt * k3, u)
        x_ref = x_ref + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)

    x_hat = delay_compensated_state_predictor(_pendulum_dynamics, x_meas, u_hist, dt)
    assert x_hat.shape == (2,)
    np.testing.assert_allclose(x_hat, x_ref, atol=1e-12)


def test_mppi_control_step_huge_cost_stability() -> None:
    """Huge constant cost offset (+1e6) must not cause exp underflow or NaN."""
    rng = np.random.default_rng(42)
    horizon, m = 12, 2
    u_nom = np.zeros((horizon, m), dtype=float)
    sigma = np.array([0.4, 0.4], dtype=float)
    target_u = np.array([0.6, -0.3], dtype=float)

    def offset_quad_cost(u_batch: np.ndarray) -> np.ndarray:
        diff = u_batch - target_u[None, None, :]
        return 1e6 + np.sum(diff * diff, axis=(1, 2))

    u0, u_new = mppi_control_step(
        offset_quad_cost,
        u_nom,
        sigma,
        temperature=0.5,
        n_samples=256,
        rng=rng,
    )
    assert u0.shape == (m,)
    assert u_new.shape == (horizon, m)
    assert np.all(np.isfinite(u0))
    assert np.all(np.isfinite(u_new))
    np.testing.assert_allclose(u0, u_new[0], atol=1e-12)

    nom_cost = float(offset_quad_cost(u_nom[None, ...])[0])
    new_cost = float(offset_quad_cost(u_new[None, ...])[0])
    assert new_cost < nom_cost, f"MPPI failed to reduce cost: {new_cost} >= {nom_cost}"


def test_mppi_control_step_improves_linear_system_cost() -> None:
    """MPPI should steer a 1D discrete linear system toward x=0 and reduce cost."""
    rng = np.random.default_rng(7)
    x0 = 2.0
    dt = 0.1
    horizon = 15
    u_nom = np.zeros((horizon, 1), dtype=float)
    sigma = np.array([0.8], dtype=float)

    def linear_rollout_cost(u_batch: np.ndarray) -> np.ndarray:
        # u_batch: (K, H, 1)
        x = np.full(u_batch.shape[0], x0, dtype=float)
        cost = np.zeros(u_batch.shape[0], dtype=float)
        for t in range(u_batch.shape[1]):
            u = u_batch[:, t, 0]
            x = x + dt * u
            cost += 5.0 * x * x + 0.1 * u * u
        cost += 20.0 * x * x
        return cost

    c_before = float(linear_rollout_cost(u_nom[None, ...])[0])
    u_curr = u_nom.copy()
    for _ in range(5):
        u0, u_curr = mppi_control_step(
            linear_rollout_cost,
            u_curr,
            sigma,
            temperature=0.8,
            n_samples=300,
            rng=rng,
        )
        assert u0[0] < 0.0, "Positive initial state requires negative control to move to 0"

    c_after = float(linear_rollout_cost(u_curr[None, ...])[0])
    assert c_after < 0.6 * c_before, f"Expected significant cost reduction: {c_after:.2f} vs {c_before:.2f}"
