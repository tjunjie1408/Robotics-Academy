"""Reference Lie group utilities on SO(2), SE(2), SO(3), SE(3) for chapter visualizations.

Kept strictly inside robotics_lab/ so homework/ student stubs stay clean.
"""

from __future__ import annotations

import numpy as np


def wrap_angle(theta: float | np.ndarray) -> float | np.ndarray:
    """Wrap angle(s) in radians to [-pi, pi)."""
    return (theta + np.pi) % (2.0 * np.pi) - np.pi


def skew3(v: np.ndarray) -> np.ndarray:
    """Map R^3 vector to so(3) skew-symmetric matrix."""
    v = np.asarray(v, dtype=float)
    if v.shape != (3,):
        raise ValueError(f"Expected shape (3,), got {v.shape}")
    return np.array(
        [
            [0.0, -v[2], v[1]],
            [v[2], 0.0, -v[0]],
            [-v[1], v[0], 0.0],
        ],
        dtype=float,
    )


def vee3(S: np.ndarray) -> np.ndarray:
    """Map 3x3 skew-symmetric matrix to R^3 vector."""
    S = np.asarray(S, dtype=float)
    return np.array([S[2, 1], S[0, 2], S[1, 0]], dtype=float)


def so3_exp(omega: np.ndarray) -> np.ndarray:
    """Exponential map so(3) -> SO(3) using Rodrigues' formula with Taylor fallback."""
    omega = np.asarray(omega, dtype=float)
    theta = float(np.linalg.norm(omega))
    W = skew3(omega)
    if theta < 1e-8:
        return np.eye(3) + W + 0.5 * (W @ W)
    W_unit = W / theta
    return np.eye(3) + np.sin(theta) * W_unit + (1.0 - np.cos(theta)) * (W_unit @ W_unit)


def so3_log(R: np.ndarray) -> np.ndarray:
    """Logarithm map SO(3) -> so(3) vector omega in R^3."""
    R = np.asarray(R, dtype=float)
    cos_theta = float(np.clip(0.5 * (np.trace(R) - 1.0), -1.0, 1.0))
    theta = float(np.arccos(cos_theta))
    if theta < 1e-8:
        return 0.5 * vee3(R - R.T)
    if abs(np.pi - theta) < 1e-5:
        # Handle near-pi rotation robustly via diagonal extraction
        diag = np.clip(0.5 * (np.diag(R) + 1.0), 0.0, 1.0)
        axis = np.sqrt(diag)
        k = int(np.argmax(axis))
        if axis[k] > 1e-8:
            for j in range(3):
                if j != k and R[k, j] + R[j, k] < 0:
                    axis[j] = -axis[j]
        axis = axis / np.linalg.norm(axis)
        return theta * axis
    return (theta / (2.0 * np.sin(theta))) * vee3(R - R.T)


def so3_left_jacobian(omega: np.ndarray) -> np.ndarray:
    """Left Jacobian J_l(omega) of SO(3)."""
    omega = np.asarray(omega, dtype=float)
    theta = float(np.linalg.norm(omega))
    W = skew3(omega)
    if theta < 1e-8:
        return np.eye(3) + 0.5 * W + (1.0 / 6.0) * (W @ W)
    theta2 = theta * theta
    return (
        np.eye(3)
        + ((1.0 - np.cos(theta)) / theta2) * W
        + ((theta - np.sin(theta)) / (theta2 * theta)) * (W @ W)
    )


def so3_right_jacobian(omega: np.ndarray) -> np.ndarray:
    """Right Jacobian J_r(omega) = J_l(-omega) of SO(3)."""
    return so3_left_jacobian(-np.asarray(omega, dtype=float))


def se3_hat(xi: np.ndarray) -> np.ndarray:
    """Map twist xi = [omega(3), v(3)] to se(3) 4x4 matrix."""
    xi = np.asarray(xi, dtype=float)
    T = np.zeros((4, 4), dtype=float)
    T[:3, :3] = skew3(xi[:3])
    T[:3, 3] = xi[3:]
    return T


def se3_vee(xi_hat: np.ndarray) -> np.ndarray:
    """Map se(3) 4x4 matrix to twist xi = [omega(3), v(3)]."""
    return np.concatenate([vee3(xi_hat[:3, :3]), xi_hat[:3, 3]])


def se3_exp(xi: np.ndarray) -> np.ndarray:
    """Exponential map se(3) -> SE(3) with twist convention xi = [omega(3), v(3)]."""
    xi = np.asarray(xi, dtype=float)
    omega, v = xi[:3], xi[3:]
    R = so3_exp(omega)
    J_l = so3_left_jacobian(omega)
    T = np.eye(4, dtype=float)
    T[:3, :3] = R
    T[:3, 3] = J_l @ v
    return T


def se3_log(T: np.ndarray) -> np.ndarray:
    """Logarithm map SE(3) -> se(3) twist vector [omega(3), v(3)]."""
    T = np.asarray(T, dtype=float)
    omega = so3_log(T[:3, :3])
    J_l = so3_left_jacobian(omega)
    v = np.linalg.solve(J_l, T[:3, 3])
    return np.concatenate([omega, v])


def adjoint_se3(T: np.ndarray) -> np.ndarray:
    """Compute 6x6 Adjoint matrix Ad_T for twist convention [omega, v]."""
    R = T[:3, :3]
    p = T[:3, 3]
    Ad = np.zeros((6, 6), dtype=float)
    Ad[:3, :3] = R
    Ad[3:, :3] = skew3(p) @ R
    Ad[3:, 3:] = R
    return Ad


def se2_exp(xi: np.ndarray) -> np.ndarray:
    """Exponential map se(2) -> SE(2) for xi = [vx, vy, omega]."""
    vx, vy, w = map(float, xi)
    c, s = np.cos(w), np.sin(w)
    if abs(w) < 1e-8:
        V = np.array([[1.0, -0.5 * w], [0.5 * w, 1.0]], dtype=float)
    else:
        V = np.array([[s / w, -(1.0 - c) / w], [(1.0 - c) / w, s / w]], dtype=float)
    t = V @ np.array([vx, vy], dtype=float)
    return np.array([[c, -s, t[0]], [s, c, t[1]], [0.0, 0.0, 1.0]], dtype=float)


def se2_log(T: np.ndarray) -> np.ndarray:
    """Logarithm map SE(2) -> se(2) vector [vx, vy, omega]."""
    w = float(np.arctan2(T[1, 0], T[0, 0]))
    if abs(w) < 1e-8:
        V_inv = np.array([[1.0, 0.5 * w], [-0.5 * w, 1.0]], dtype=float)
    else:
        A = np.sin(w) / w
        B = (1.0 - np.cos(w)) / w
        det = A * A + B * B
        V_inv = np.array([[A, B], [-B, A]], dtype=float) / det
    v = V_inv @ T[:2, 2]
    return np.array([v[0], v[1], w], dtype=float)


def se2_compose(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Compose two planar poses [x, y, yaw]."""
    ca, sa = np.cos(a[2]), np.sin(a[2])
    return np.array(
        [
            a[0] + ca * b[0] - sa * b[1],
            a[1] + sa * b[0] + ca * b[1],
            float(wrap_angle(a[2] + b[2])),
        ],
        dtype=float,
    )


def se2_inverse(p: np.ndarray) -> np.ndarray:
    """Inverse of planar pose [x, y, yaw]."""
    c, s = np.cos(p[2]), np.sin(p[2])
    return np.array(
        [-(c * p[0] + s * p[1]), s * p[0] - c * p[1], float(wrap_angle(-p[2]))],
        dtype=float,
    )
