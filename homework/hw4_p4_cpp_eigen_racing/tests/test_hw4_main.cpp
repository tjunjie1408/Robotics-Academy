#ifndef EIGEN_RUNTIME_NO_MALLOC
#define EIGEN_RUNTIME_NO_MALLOC
#endif

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <exception>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

#include "student_todo.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

void expect_true(bool cond, const std::string& msg) {
  if (!cond) {
    throw std::runtime_error("Assertion failed: " + msg);
  }
}

void expect_near(double actual, double expected, double tol, const std::string& msg) {
  if (!std::isfinite(actual) || std::abs(actual - expected) > tol) {
    throw std::runtime_error(
        "Assertion failed (" + msg + "): expected " + std::to_string(expected) +
        ", got " + std::to_string(actual));
  }
}

double angle_diff(double a, double b) {
  return std::atan2(std::sin(a - b), std::cos(a - b));
}

void test_ttc() {
  // 1) Head-on obstacle at 4.0 m, speed 2.0 m/s -> TTC = 2.0 s
  Eigen::VectorXd ranges(5);
  ranges << 0.8, 10.0, 4.0, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN();
  double angle_min = -1.2;
  double angle_inc = 0.6;
  // Rays:
  // i=0: theta=-1.2 rad, r=0.8 -> y=-0.746 m (outside half_width=0.25 m -> ignored!)
  // i=1: theta=-0.6 rad, r=10.0 -> y=-5.646 m (outside -> ignored!)
  // i=2: theta= 0.0 rad, r=4.0 -> y=0.0 m (inside -> TTC = 4.0 / 2.0 = 2.0 s)
  // i=3: inf (ignored)
  // i=4: NaN (ignored)
  double ttc = hw4::compute_min_ttc(ranges, angle_min, angle_inc, 2.0, 0.25);
  expect_near(ttc, 2.0, 1e-9, "head-on corridor TTC");

  // 2) Angled ray inside corridor
  Eigen::VectorXd angled(3);
  angled << 2.0, 1.0, 5.0;
  // theta = -0.1, 0.0, +0.1; with car_half_width = 0.25:
  // i=0: r=2.0, y=-0.1997 (inside), v_close = 4.0*cos(-0.1) -> TTC = 2.0 / (4*cos(0.1))
  // i=1: r=1.0, y=0.0 (inside), TTC = 0.25 s (min!)
  double ttc_min = hw4::compute_min_ttc(angled, -0.1, 0.1, 4.0, 0.25);
  expect_near(ttc_min, 0.25, 1e-9, "angled minimum TTC");

  // 3) Closer obstacle on angled ray inside corridor
  Eigen::VectorXd angled2(2);
  angled2 << 2.0, 3.0;
  // theta = 0.1 (r=2.0 -> y=0.1997 <= 0.25, TTC = 2.0/(5*cos(0.1)))
  // theta = 0.0 (r=3.0 -> TTC = 0.6)
  double expected_angled = 2.0 / (5.0 * std::cos(0.1));
  double ttc_angled = hw4::compute_min_ttc(angled2, 0.1, -0.1, 5.0, 0.25);
  expect_near(ttc_angled, expected_angled, 1e-9, "angled ray closer than center");

  // 4) Zero or negative speed -> +inf
  expect_true(std::isinf(hw4::compute_min_ttc(angled, -0.1, 0.1, 0.0, 0.25)) &&
                  hw4::compute_min_ttc(angled, -0.1, 0.1, 0.0, 0.25) > 0,
              "zero speed must return +inf");
  expect_true(std::isinf(hw4::compute_min_ttc(angled, -0.1, 0.1, -3.0, 0.25)) &&
                  hw4::compute_min_ttc(angled, -0.1, 0.1, -3.0, 0.25) > 0,
              "negative speed must return +inf");

  // 5) Rear rays (cos(theta) <= 0) must be ignored
  Eigen::VectorXd rear(3);
  rear << 0.2, 0.2, 0.2;
  double ttc_rear = hw4::compute_min_ttc(rear, 2.5, 0.3, 5.0, 0.5);
  expect_true(std::isinf(ttc_rear) && ttc_rear > 0, "rear rays must return +inf");
}

void test_se2_interp() {
  // 1) Endpoints alpha = 0 and alpha = 1
  Eigen::Vector3d p0(1.2, -0.8, 0.4);
  Eigen::Vector3d p1(3.5, 2.1, -1.1);
  Eigen::Vector3d at0 = hw4::interpolate_se2_pose(p0, p1, 0.0);
  Eigen::Vector3d at1 = hw4::interpolate_se2_pose(p0, p1, 1.0);
  expect_near(at0.x(), p0.x(), 1e-9, "alpha=0 x");
  expect_near(at0.y(), p0.y(), 1e-9, "alpha=0 y");
  expect_near(angle_diff(at0.z(), p0.z()), 0.0, 1e-9, "alpha=0 yaw");
  expect_near(at1.x(), p1.x(), 1e-9, "alpha=1 x");
  expect_near(at1.y(), p1.y(), 1e-9, "alpha=1 y");
  expect_near(angle_diff(at1.z(), p1.z()), 0.0, 1e-9, "alpha=1 yaw");

  // 2) Shortest-arc wrap across +-pi: +179 deg -> -179 deg at alpha=0.5 => +-180 deg
  Eigen::Vector3d w0(0.0, 0.0, 179.0 * kPi / 180.0);
  Eigen::Vector3d w1(0.0, 0.0, -179.0 * kPi / 180.0);
  Eigen::Vector3d w_mid = hw4::interpolate_se2_pose(w0, w1, 0.5);
  expect_near(w_mid.x(), 0.0, 1e-9, "wrap x");
  expect_near(w_mid.y(), 0.0, 1e-9, "wrap y");
  expect_near(std::abs(angle_diff(w_mid.z(), kPi)), 0.0, 1e-9, "wrap midpoint must be +-pi");

  // 3) Straight-line limit when dtheta == 0
  Eigen::Vector3d l0(2.0, -1.0, 0.5);
  Eigen::Vector3d l1(6.0, 3.0, 0.5);
  Eigen::Vector3d l_q = hw4::interpolate_se2_pose(l0, l1, 0.25);
  expect_near(l_q.x(), 3.0, 1e-9, "zero-dtheta x");
  expect_near(l_q.y(), 0.0, 1e-9, "zero-dtheta y");
  expect_near(angle_diff(l_q.z(), 0.5), 0.0, 1e-9, "zero-dtheta yaw");

  // 4) Exact SE(2) Lie geodesic midpoint for p0=(0,0,0), p1=(1,1,pi/2), alpha=0.5
  // Notice: center of circular arc is (0, 1) with radius 1! Midpoint is (sin(pi/4), 1 - cos(pi/4), pi/4).
  Eigen::Vector3d g0(0.0, 0.0, 0.0);
  Eigen::Vector3d g1(1.0, 1.0, kPi / 2.0);
  Eigen::Vector3d g_mid = hw4::interpolate_se2_pose(g0, g1, 0.5);
  expect_near(g_mid.x(), std::sqrt(0.5), 1e-9, "geodesic arc x");
  expect_near(g_mid.y(), 1.0 - std::sqrt(0.5), 1e-9, "geodesic arc y");
  expect_near(angle_diff(g_mid.z(), kPi / 4.0), 0.0, 1e-9, "geodesic arc yaw");
}

void test_transform_zero_malloc() {
  constexpr int N = 1080;
  Eigen::Matrix2Xd local_pts(2, N);
  Eigen::Matrix2Xd world_pts(2, N);
  for (int i = 0; i < N; ++i) {
    double a = -2.35 + (4.70 * i) / (N - 1);
    double r = 3.0 + 0.8 * std::sin(3.0 * a);
    local_pts(0, i) = r * std::cos(a);
    local_pts(1, i) = r * std::sin(a);
  }

  Eigen::Vector3d pose(4.2, -1.7, 0.65);

  // Dimension mismatch check BEFORE disabling malloc (throwing allocates exception string)
  Eigen::Matrix2Xd wrong_buf(2, N - 1);
  bool threw_invalid = false;
  try {
    hw4::transform_scan_points_se2(pose, local_pts, wrong_buf);
  } catch (const std::invalid_argument&) {
    threw_invalid = true;
  }
  expect_true(threw_invalid, "mismatched output cols must throw std::invalid_argument");

  // Strict real-time zero-malloc section
  Eigen::internal::set_is_malloc_allowed(false);
  try {
    for (int iter = 0; iter < 100; ++iter) {
      hw4::transform_scan_points_se2(pose, local_pts, world_pts);
    }
  } catch (...) {
    Eigen::internal::set_is_malloc_allowed(true);
    throw;
  }
  Eigen::internal::set_is_malloc_allowed(true);

  Eigen::Matrix2d R = Eigen::Rotation2Dd(pose.z()).toRotationMatrix();
  Eigen::Matrix2Xd expected = (R * local_pts).colwise() + pose.head<2>();
  double max_err = (world_pts - expected).cwiseAbs().maxCoeff();
  expect_near(max_err, 0.0, 1e-12, "max transform coordinate error");
}

}  // namespace

int main(int argc, char** argv) {
  std::string filter = (argc >= 2) ? argv[1] : "all";
  int failures = 0;

  auto run_one = [&](const std::string& name, auto fn) {
    if (filter != "all" && filter != name) return;
    try {
      fn();
      std::cout << "[PASS] " << name << "\n";
    } catch (const std::exception& e) {
      std::cerr << "[FAIL] " << name << ": " << e.what() << "\n";
      failures += 1;
    }
  };

  run_one("ttc", test_ttc);
  run_one("se2", test_se2_interp);
  run_one("transform", test_transform_zero_malloc);

  return (failures == 0) ? 0 : 1;
}
