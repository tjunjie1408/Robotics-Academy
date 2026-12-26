"""Pytest runner that builds and executes the C++17/Eigen3 HW4 test suite."""

from __future__ import annotations

import subprocess
from pathlib import Path

import pytest

HW4_DIR = Path(__file__).resolve().parent
BUILD_DIR = Path("/tmp/hw4_student_build")


@pytest.fixture(scope="module")
def hw4_binary() -> Path:
    """Configure and compile the HW4 C++17 test executable via CMake."""
    cfg = subprocess.run(
        ["cmake", "-S", str(HW4_DIR), "-B", str(BUILD_DIR), "-DCMAKE_BUILD_TYPE=Release"],
        capture_output=True,
        text=True,
        check=False,
    )
    if cfg.returncode != 0:
        pytest.fail(f"CMake configure failed:\nSTDOUT:\n{cfg.stdout}\nSTDERR:\n{cfg.stderr}")

    bld = subprocess.run(
        ["cmake", "--build", str(BUILD_DIR), "-j"],
        capture_output=True,
        text=True,
        check=False,
    )
    if bld.returncode != 0:
        pytest.fail(f"CMake build failed:\nSTDOUT:\n{bld.stdout}\nSTDERR:\n{bld.stderr}")

    exe = BUILD_DIR / "test_hw4_main"
    assert exe.exists(), f"Expected compiled binary at {exe}"
    return exe


def _run_case(hw4_binary: Path, case_name: str) -> None:
    res = subprocess.run(
        [str(hw4_binary), case_name],
        capture_output=True,
        text=True,
        timeout=15,
        check=False,
    )
    assert res.returncode == 0, (
        f"HW4 C++ test '{case_name}' failed (exit {res.returncode}).\n"
        f"STDOUT:\n{res.stdout}\nSTDERR:\n{res.stderr}"
    )


def test_compute_min_ttc(hw4_binary: Path) -> None:
    _run_case(hw4_binary, "ttc")


def test_interpolate_se2_pose(hw4_binary: Path) -> None:
    _run_case(hw4_binary, "se2")


def test_transform_scan_points_se2_zero_malloc(hw4_binary: Path) -> None:
    _run_case(hw4_binary, "transform")
