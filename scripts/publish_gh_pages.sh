#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="/home/antigravity/robotics_academy"
BOOK_DIR="${REPO_ROOT}/_book"
STAGE_DIR="/tmp/robotics_academy_gh_pages"
REMOTE_URL="https://github.com/tjunjie1408/Robotics-Academy.git"

if [[ ! -f "${BOOK_DIR}/index.html" ]]; then
  echo "[ERR] ${BOOK_DIR}/index.html not found. Run quarto render first." >&2
  exit 1
fi

# Ensure clean static output with Jekyll disabled
find "${BOOK_DIR}" -name "__pycache__" -exec rm -rf {} +
find "${BOOK_DIR}" -name "*.pyc" -delete
touch "${BOOK_DIR}/.nojekyll"

rm -rf "${STAGE_DIR}"
mkdir -p "${STAGE_DIR}"
cp -a "${BOOK_DIR}/." "${STAGE_DIR}/"

git -C "${STAGE_DIR}" init -b gh-pages
git -C "${STAGE_DIR}" config user.name "Teo Jun Jie"
git -C "${STAGE_DIR}" config user.email "jasonteo1408@gmail.com"
git -C "${STAGE_DIR}" config commit.gpgsign false
git -C "${STAGE_DIR}" remote add origin "${REMOTE_URL}"

git -C "${STAGE_DIR}" add -A
git -C "${STAGE_DIR}" commit -m "Deploy rendered Quarto book to GitHub Pages"

echo "=== gh-pages commit audit ==="
git -C "${STAGE_DIR}" log -1 --format=fuller
if git -C "${STAGE_DIR}" log -1 --format=%B | grep -iE 'co-authored-by|signed-off-by|antigravity|gemini'; then
  echo "[ERR] Forbidden trailer detected in gh-pages commit!" >&2
  exit 1
fi

echo "=== Pushing gh-pages ==="
git -C "${STAGE_DIR}" push --force origin gh-pages

rm -rf "${STAGE_DIR}"
echo "[OK] Published _book/ to origin/gh-pages"
