#!/usr/bin/env bash
set -euo pipefail

ROOT="/home/antigravity/robotics_academy/resources"
BOOKS_DIR="${ROOT}/books"
REPOS_DIR="${ROOT}/repos"
CMU_HW_DIR="${REPOS_DIR}/cmu_16_745_hw"

mkdir -p "${BOOKS_DIR}" "${REPOS_DIR}" "${CMU_HW_DIR}"

download_pdf() {
  local name="$1"
  local url="$2"
  local out="${BOOKS_DIR}/${name}"
  if [[ -s "${out}" ]]; then
    echo "[SKIP] ${name} already exists ($(du -h "${out}" | cut -f1))"
  else
    echo "[DL]   ${name} <- ${url}"
    curl -fL --retry 3 --retry-delay 2 --max-time 180 -o "${out}.tmp" "${url}"
    mv "${out}.tmp" "${out}"
    echo "[OK]   ${name} ($(du -h "${out}" | cut -f1))"
  fi
  head -c 5 "${out}" | grep -q "%PDF-" || { echo "[ERR] ${name} is not a valid PDF"; exit 1; }
}

clone_repo() {
  local target="$1"
  local url="$2"
  if [[ -d "${target}/.git" ]]; then
    echo "[SKIP] ${target} already cloned ($(git -C "${target}" rev-parse --short HEAD))"
  else
    echo "[GIT]  ${target} <- ${url}"
    git clone --depth=1 "${url}" "${target}"
    echo "[OK]   ${target} ($(git -C "${target}" rev-parse --short HEAD))"
  fi
}

echo "=== Downloading open PDF books & papers ==="
download_pdf "MR.pdf" "https://hades.mech.northwestern.edu/images/7/7f/MR.pdf"
download_pdf "sola_micro_lie_theory.pdf" "https://arxiv.org/pdf/1812.01537.pdf"
download_pdf "barfoot_ser24.pdf" "https://asrl.utias.utoronto.ca/~tdb/bib/barfoot_ser24.pdf"

echo "=== Cloning official open-course & dataset repositories ==="
clone_repo "${REPOS_DIR}/ModernRobotics" "https://github.com/NxRLab/ModernRobotics.git"
clone_repo "${REPOS_DIR}/cmu_16_745_notebooks" "https://github.com/Optimal-Control-16-745/lecture-notebooks.git"
clone_repo "${CMU_HW_DIR}/HW1_S25" "https://github.com/Optimal-Control-16-745/HW1_S25.git"
clone_repo "${CMU_HW_DIR}/HW2_S25" "https://github.com/Optimal-Control-16-745/HW2_S25.git"
clone_repo "${CMU_HW_DIR}/HW3_S25" "https://github.com/Optimal-Control-16-745/HW3_S25.git"
clone_repo "${CMU_HW_DIR}/HW4_S25" "https://github.com/Optimal-Control-16-745/HW4_S25.git"
clone_repo "${REPOS_DIR}/robot_localization" "https://github.com/comprobo22/robot_localization.git"
clone_repo "${REPOS_DIR}/f1tenth_gym" "https://github.com/f1tenth/f1tenth_gym.git"
clone_repo "${REPOS_DIR}/f1tenth_racetracks" "https://github.com/f1tenth/f1tenth_racetracks.git"
clone_repo "${REPOS_DIR}/f1tenth_labs" "https://github.com/f1tenth/f1tenth_labs.git"
clone_repo "${REPOS_DIR}/kinematic-icp" "https://github.com/PRBonn/kinematic-icp.git"

echo "=== Generating resources/RESOURCE_INDEX.md ==="
python3 - <<'PY'
import hashlib
import subprocess
from pathlib import Path

root = Path("/home/antigravity/robotics_academy/resources")
books = root / "books"
repos = root / "repos"

lines = [
    "# Robotics Academy Local Resource Index",
    "",
    "All primary P1-P4 open-access textbooks, tutorials, real-robot datasets, and course repositories have been fetched locally with SHA-256 digests and commit hashes recorded below.",
    "",
    "## 1. Open Textbooks & Tutorial PDFs (`resources/books/`)",
    "",
    "| File | Description | Size | SHA-256 (first 16 hex) | Official Source |",
    "| :--- | :--- | ---: | :--- | :--- |",
]

book_meta = [
    ("MR.pdf", "Lynch & Park, *Modern Robotics* Preprint PDF", "https://hades.mech.northwestern.edu/images/7/7f/MR.pdf"),
    ("sola_micro_lie_theory.pdf", "Joan Sola et al., *A micro Lie theory for state estimation in robotics*", "https://arxiv.org/pdf/1812.01537.pdf"),
    ("barfoot_ser24.pdf", "Tim Barfoot, *State Estimation for Robotics* (2nd Ed., 2024)", "https://asrl.utias.utoronto.ca/~tdb/bib/barfoot_ser24.pdf"),
]

for fname, desc, url in book_meta:
    p = books / fname
    size_mb = p.stat().st_size / (1024 * 1024)
    h = hashlib.sha256(p.read_bytes()).hexdigest()[:16]
    lines.append(f"| `{fname}` | {desc} | {size_mb:.2f} MB | `{h}` | [{url}]({url}) |")

lines += [
    "",
    "## 2. Course Code & Real-Robot Dataset Repositories (`resources/repos/`)",
    "",
    "| Local Path | Description | Commit | Remote URL |",
    "| :--- | :--- | :--- | :--- |",
]

repo_meta = [
    ("ModernRobotics", "Lynch & Park official Python/MATLAB kinematics & dynamics library"),
    ("cmu_16_745_notebooks", "CMU 16-745 Optimal Control & RL official lecture notebooks"),
    ("cmu_16_745_hw/HW1_S25", "CMU 16-745 Spring 2025 Homework 1"),
    ("cmu_16_745_hw/HW2_S25", "CMU 16-745 Spring 2025 Homework 2"),
    ("cmu_16_745_hw/HW3_S25", "CMU 16-745 Spring 2025 Homework 3"),
    ("cmu_16_745_hw/HW4_S25", "CMU 16-745 Spring 2025 Homework 4"),
    ("robot_localization", "Olin CompRobo22 real TurtleBot4 `.db3` bags & `mac_1st_floor_final` map"),
    ("f1tenth_gym", "F1TENTH 1:10 autonomous racing simulation environment"),
    ("f1tenth_racetracks", "F1TENTH 20+ downscaled real F1/DTM circuits (including Spielberg)"),
    ("f1tenth_labs", "F1TENTH ROS course lab skeletons & LaTeX handouts"),
    ("kinematic-icp", "University of Bonn PRBonn (Stachniss/Vizzo) Modern C++17 + Eigen3 LiDAR odometry"),
]

for rel, desc in repo_meta:
    rp = repos / rel
    sha = subprocess.check_output(["git", "-C", str(rp), "rev-parse", "--short", "HEAD"], text=True).strip()
    remote = subprocess.check_output(["git", "-C", str(rp), "remote", "get-url", "origin"], text=True).strip()
    lines.append(f"| `repos/{rel}` | {desc} | `{sha}` | [{remote}]({remote}) |")

lines += [
    "",
    "## 3. Companion Lecture Videos & Official Portals (External Links)",
    "",
    "| Stage | Course / Resource | Official Entry |",
    "| :--- | :--- | :--- |",
    "| **P1** | Northwestern *Modern Robotics* video supplements | [modernrobotics.northwestern.edu](https://modernrobotics.northwestern.edu/) |",
    "| **P2** | CMU 16-745 *Optimal Control and RL* (Spring 2025) lectures & YouTube | [optimalcontrol.ri.cmu.edu/lectures/](https://optimalcontrol.ri.cmu.edu/lectures/) |",
    "| **P3** | Cyrill Stachniss (Uni Bonn) *SLAM Course* YouTube playlist | Search `Cyrill Stachniss SLAM Course` (`ipb.uni-bonn.de`) |",
    "| **P4** | Cyrill Stachniss / Ignacio Vizzo *Modern C++* (Uni Bonn 2020) | YouTube search `Modern C++ Ignacio Vizzo Cyrill Stachniss` |",
    "| **P4** | RoboRacer / F1TENTH Autonomous Racing portal (formerly `f1tenth.org`) | [roboracer.ai](https://roboracer.ai/) |",
    "",
]

(root / "RESOURCE_INDEX.md").write_text("\n".join(lines), encoding="utf-8")
print("Wrote", root / "RESOURCE_INDEX.md")
PY

echo "=== DONE ==="
