"""Pytest suite for Homework 3 (Stage P3): NEES consistency & real TurtleBot4 bag MCL."""

from __future__ import annotations

import numpy as np
import pytest

from robotics_lab.bag_loader import (
    DEFAULT_BAG_TAKE1,
    DEFAULT_MAP_YAML,
    load_occupancy_map,
    load_scans,
)
from robotics_lab.lie_se2_se3 import se2_compose, wrap_angle

from homework.hw3_p3_state_estimation_bag.student_todo import (
    compute_nees,
    esdf_scan_log_likelihood,
    se2_motion_update_with_noise,
    systematic_resample,
)


def test_compute_nees_exact_and_validation() -> None:
    err = np.array([1.0, -2.0, 0.5], dtype=float)
    cov = np.array(
        [
            [2.0, 0.4, 0.0],
            [0.4, 1.5, -0.2],
            [0.0, -0.2, 0.5],
        ],
        dtype=float,
    )
    expected = float(err @ np.linalg.solve(cov, err))
    val = compute_nees(err, cov)
    assert isinstance(val, (float, np.floating))
    assert np.isclose(val, expected, rtol=1e-10, atol=1e-12)
    assert val > 0.0

    # Zero error -> zero NEES
    assert np.isclose(compute_nees(np.zeros(3), cov), 0.0, atol=1e-14)

    # Shape / conditioning validation
    with pytest.raises(ValueError):
        compute_nees(np.zeros((3, 1)), cov)
    with pytest.raises(ValueError):
        compute_nees(np.zeros(2), cov)
    with pytest.raises(ValueError):
        compute_nees(np.zeros(3), np.eye(2))
    with pytest.raises(ValueError):
        compute_nees(np.array([1.0, 0.0]), np.zeros((2, 2)))
    with pytest.raises(ValueError):
        compute_nees(np.array([1.0, 0.0]), np.diag([1.0, -0.5]))


def test_se2_motion_update_zero_noise_exact() -> None:
    rng = np.random.default_rng(42)
    particles = np.array(
        [
            [0.0, 0.0, 0.0],
            [1.5, -2.0, np.pi - 0.1],
            [-3.2, 0.7, -np.pi + 0.05],
        ],
        dtype=float,
    )
    particles_copy = particles.copy()
    odom_prev = np.array([1.0, 2.0, 0.3], dtype=float)
    delta_body = np.array([0.8, 0.0, 0.45], dtype=float)
    odom_curr = se2_compose(odom_prev, delta_body)

    out = se2_motion_update_with_noise(particles, odom_prev, odom_curr, (0.0, 0.0, 0.0, 0.0), rng)
    assert out.shape == particles.shape
    # Input must not be mutated
    assert np.array_equal(particles, particles_copy)

    # Exact forward odometry composition matches SE(2) group compose
    for i in range(len(particles)):
        expected = se2_compose(particles[i], delta_body)
        assert np.allclose(out[i, :2], expected[:2], atol=1e-9)
        assert np.isclose(wrap_angle(out[i, 2] - expected[2]), 0.0, atol=1e-9)


def test_se2_motion_update_noise_scaling() -> None:
    rng = np.random.default_rng(123)
    n_particles = 4000
    particles = np.zeros((n_particles, 3), dtype=float)
    odom_prev = np.array([0.0, 0.0, 0.0], dtype=float)
    odom_curr = np.array([1.0, 0.0, 0.0], dtype=float)

    low_noise = se2_motion_update_with_noise(particles, odom_prev, odom_curr, (0.0, 0.0, 0.01, 0.0), rng)
    high_noise = se2_motion_update_with_noise(particles, odom_prev, odom_curr, (0.0, 0.0, 0.16, 0.0), rng)

    std_low = float(np.std(low_noise[:, 0]))
    std_high = float(np.std(high_noise[:, 0]))
    assert np.isclose(std_low, np.sqrt(0.01), rtol=0.08)
    assert np.isclose(std_high, np.sqrt(0.16), rtol=0.08)
    assert std_high > 3.2 * std_low

    # Rotational noise from a2*trans^2 creates lateral spread
    lat_noise = se2_motion_update_with_noise(particles, odom_prev, odom_curr, (0.0, 0.04, 0.0, 0.0), rng)
    assert float(np.std(lat_noise[:, 1])) > 0.15


def test_esdf_scan_log_likelihood_real_turtlebot4_bag() -> None:
    occ_map = load_occupancy_map(DEFAULT_MAP_YAML)
    scans = load_scans(DEFAULT_BAG_TAKE1, max_scans=1)
    scan0 = scans[0]

    # TurtleBot4 /tf_static reports base_link -> rplidar_link yaw = +pi/2
    raw_angles = scan0.angle_min + np.arange(len(scan0.ranges)) * scan0.angle_increment
    body_angles = raw_angles + np.pi / 2.0

    # Inject explicit NaN and +inf beams to verify robust filtering
    ranges = scan0.ranges.copy()
    ranges[0] = np.nan
    ranges[1] = np.inf
    ranges[2] = -0.5

    # Verified aligned start pose on mac_1st_floor_final vs deliberately wrong poses
    particles = np.array(
        [
            [0.88, 0.13, 0.00],       # well-aligned pose (median wall error ~0.00 m)
            [0.88, 0.13, np.pi],      # reversed 180 deg
            [2.88, 1.63, 0.75],       # shifted 2.5 m into wrong location
            [10.0, -20.0, -1.2],      # far away pose
        ],
        dtype=float,
    )

    # Subsample every 6th ray for speed while keeping rich geometric coverage
    log_lik = esdf_scan_log_likelihood(
        particles,
        ranges[::6],
        body_angles[::6],
        occ_map,
        sigma_hit=0.15,
        z_hit=0.9,
        z_rand=0.1,
        max_range=scan0.range_max,
    )
    assert log_lik.shape == (4,)
    assert np.all(np.isfinite(log_lik))
    # Aligned pose must strictly dominate all wrong poses
    assert log_lik[0] > log_lik[1] + 20.0
    assert log_lik[0] > log_lik[2] + 20.0
    assert log_lik[0] > log_lik[3] + 20.0


def test_esdf_scan_log_likelihood_all_invalid_returns_zeros() -> None:
    occ_map = load_occupancy_map(DEFAULT_MAP_YAML)
    particles = np.zeros((5, 3), dtype=float)
    bad_ranges = np.array([np.nan, np.inf, -1.0, 0.0, 15.0], dtype=float)
    angles = np.linspace(-1.0, 1.0, len(bad_ranges))
    ll = esdf_scan_log_likelihood(particles, bad_ranges, angles, occ_map, max_range=12.0)
    assert ll.shape == (5,)
    assert np.allclose(ll, 0.0)


def test_systematic_resample_degenerate_and_uniform() -> None:
    rng = np.random.default_rng(7)

    # Degenerate spike weight must replicate index 3 every time
    w_spike = np.zeros(20, dtype=float)
    w_spike[3] = 5.0  # intentionally unnormalized
    idx_spike = systematic_resample(w_spike, rng)
    assert idx_spike.shape == (20,)
    assert np.issubdtype(idx_spike.dtype, np.integer)
    assert np.all(idx_spike == 3)

    # Uniform weights must select every particle exactly once
    w_uni = np.ones(50, dtype=float)
    idx_uni = systematic_resample(w_uni, rng)
    assert np.array_equal(np.sort(idx_uni), np.arange(50))

    # Empirical frequency tracks target distribution closely (low variance!)
    probs = np.array([0.5, 0.3, 0.2], dtype=float)
    idx_cat = systematic_resample(np.repeat(probs, 100) / 100.0, rng)
    bins = idx_cat // 100
    counts = np.bincount(bins, minlength=3) / len(idx_cat)
    assert np.allclose(counts, probs, atol=0.02)
