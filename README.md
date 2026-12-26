# Robotics Academy

[![GitHub Pages](https://img.shields.io/badge/GitHub%20Pages-Live%20Book-2563eb)](https://tjunjie1408.github.io/Robotics-Academy/)
[![Quarto](https://img.shields.io/badge/Quarto-1.11%2B-475569)](https://quarto.org/)
[![Python 3.12](https://img.shields.io/badge/Python-3.12%20%7C%20uv-3776AB)](pyproject.toml)
[![C++17 / Eigen3](https://img.shields.io/badge/C%2B%2B17-Eigen3-00599C)](homework/hw4_p4_cpp_eigen_racing/CMakeLists.txt)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

An interactive, visual-first Quarto textbook and automated homework suite following a strict **P1 → P2 → P3 → P4** progression from SciML and systems programming (`ApexPINN`, `RustForge-RL`) into core robotics engineering.

**Read the rendered book online:** <https://tjunjie1408.github.io/Robotics-Academy/>

## Highlights

- **11 Quarto chapters** (`index.qmd` + `01`–`10_*.qmd`) with **offline-bundled KaTeX**, **20 rendered SVG figures**, **8 live HTML5 `<canvas>` sandboxes** (theme-synced light/dark), and **52 self-grading interactive quiz questions** (with `localStorage` persistence and KaTeX-rendered derivations).
- **Real hardware datasets & production references:** Clearpath TurtleBot4 ROS 2 `.db3` bags (`macfirst_floor_take_1`, `take_2`), Olin `mac_1st_floor_final` occupancy grid map, Lynch & Park `ModernRobotics` verification, PRBonn `kinematic-icp` Modern C++17 / `Eigen3` walkthrough, and downscaled F1TENTH `Spielberg` circuit telemetry.
- **4 unspoiled automated homework suites (`HW1–HW4`)** covering Python/NumPy Lie groups, optimal control/MPPI, real-bag ESDF particle filtering, and zero-heap-allocation C++17 / `Eigen3` (`EIGEN_RUNTIME_NO_MALLOC`).

## Curriculum Map (`P1 → P2 → P3 → P4`)

| Stage | Chapter | Core Topics & Interactive Elements |
| :--- | :--- | :--- |
| **Intro** | [`index.qmd`](index.qmd) | Dependency flowchart, `ApexPINN`/`RustForge-RL` bridges, live local resource audit |
| **P1** | [`01_p1_rigid_body_lie_groups.qmd`](01_p1_rigid_body_lie_groups.qmd) | Gimbal lock, `SO(3)`/`SE(3)` exp/log & Taylor/`π` guards, Solà `⊕/⊖` Jacobians · `SE(2)` twist `<canvas>` lab · 5 quizzes |
| **P1** | [`02_p1_kinematics_and_dynamics.qmd`](02_p1_kinematics_and_dynamics.qmd) | PoE FK vs. `ModernRobotics`, manipulability ellipsoids, DLS IK, Euler–Lagrange & Dynamic Bicycle + Pacejka · 2-link IK `<canvas>` lab · 5 quizzes |
| **P2** | [`03_p2_integrators_feedback_lqr.qmd`](03_p2_integrators_feedback_lqr.qmd) | Symplectic vs. Explicit Euler, real TurtleBot4 dead-time SysID (`take_1` → `take_2`), phase margin, DARE LQR · Delayed PD `<canvas>` lab · 5 quizzes |
| **P2** | [`04_p2_trajopt_mpc_contact.qmd`](04_p2_trajopt_mpc_contact.qmd) | Hard Direct Collocation vs. soft penalty, iLQR, delay-compensated MPC, MPPI, contact LCP stick-slip · 80-rollout MPPI `<canvas>` lab · 5 quizzes |
| **P3** | [`05_p3_bayesian_filters_ekf_pf.qmd`](05_p3_bayesian_filters_ekf_pf.qmd) | Barfoot Banana Distribution, ES-EKF, NEES/NIS consistency, real TurtleBot4 MCL on `mac_1st_floor_final` · Kidnapped-robot `<canvas>` lab · 5 quizzes |
| **P3** | [`06_p3_lidar_icp_factor_graphs.qmd`](06_p3_lidar_icp_factor_graphs.qmd) | Bresenham Log-Odds mapping, deskewing, SVD reflection guard, Huber vs. L2 ICP, sparse Pose-Graph SLAM · Step-by-step ICP `<canvas>` lab · 5 quizzes |
| **P4** | [`07_p4_modern_cpp_eigen.qmd`](07_p4_modern_cpp_eigen.qmd) | Rust→C++17 table, `Eigen3` traps (`auto`, aliasing, `EIGEN_RUNTIME_NO_MALLOC`), `kinematic-icp`, live `g++ -O3` vs. NumPy/Python benchmark · Bug-hunt `<canvas>` lab · 5 quizzes |
| **P4** | [`08_p4_ros2_realtime_f1tenth.qmd`](08_p4_ros2_realtime_f1tenth.qmd) | TurtleBot4 QoS audit, zero-copy `unique_ptr`, executors, REP-105 `tf2`, TTC braking, real `Spielberg` circuit race · F1TENTH racing `<canvas>` lab · 5 quizzes |
| **Exam** | [`09_homework_and_quizzes.qmd`](09_homework_and_quizzes.qmd) | Complete `HW1–HW4` specifications & rubrics + 12-question closed-book Capstone Exam |
| **Vault** | [`10_frozen_vault_roadmap.qmd`](10_frozen_vault_roadmap.qmd) | Gated unfreezing tracks: MIT 6.832, Barfoot GP-SLAM, MuJoCo MJX, full Nav2/Gazebo HIL |

## Quick Start (Local Reproduction)

Prerequisites: **Python 3.12**, **`uv`**, **Quarto CLI (`>= 1.5`)**, **`g++` (C++17)**, **`cmake`**, and **`libeigen3-dev`**.

```bash
# 1. Fetch open PDF textbooks, course repositories, real TurtleBot4 bags, and F1TENTH tracks
./scripts/fetch_resources.sh

# 2. Install locked Python environment & editable robotics_lab helpers
uv sync --frozen

# 3. Run the automated homework test suites (HW1-HW4 start as clean TODO stubs)
uv run pytest homework/hw1_p1_lie_kinematics/test_hw1.py
uv run pytest homework/hw2_p2_optimal_control/test_hw2.py
uv run pytest homework/hw3_p3_state_estimation_bag/test_hw3.py
uv run pytest homework/hw4_p4_cpp_eigen_racing/test_hw4_runner.py

# 4. Render the Quarto book locally (writes _book/)
QUARTO_PYTHON=.venv/bin/python quarto render

# 5. Publish rendered _book/ (+ .nojekyll) to the gh-pages branch
./scripts/publish_gh_pages.sh
```

## Resource Provenance Policy

Third-party open PDFs and upstream GitHub repositories (`resources/books/`, `resources/repos/`) are **excluded from Git** and reproduced cleanly via `./scripts/fetch_resources.sh`. Exact source URLs, SHA-256 digests, and pinned commit hashes are recorded in [`resources/RESOURCE_INDEX.md`](resources/RESOURCE_INDEX.md).

## License

Original textbook prose, helpers, visualization scripts, homework templates, and test suites are released under the [MIT License](LICENSE). Third-party textbooks, course materials, and datasets remain under their respective upstream licenses.

## Interactive worked examples

Open **Interactive worked examples** on the book homepage or expand the question beside a chapter equation. Move the slider, select a numbered step, then select a symbol to see the definition used in this section. The source link returns to the original explanation. A second link opens the chapter lab.

[Chapter 2's standalone arm lesson](assets/lessons/arm.html) also works directly in a browser without a Quarto build. Compare **Straight** and **Nearly straight** before changing the damping. The lesson separates the raw joint increment from the applied increment after the 0.35 rad limit. In the original Chapter 2 canvas, turn off **Auto-solve** before choosing a preset to inspect one iteration at a time.

Chapter quizzes provide an optional **Try without scoring** button. The original graded action still saves the selection and displays all explanations. The capstone keeps its original grading flow.

See [the source map and checks](TEACHING_NOTES.md) for assumptions, reproducible examples and tests.
