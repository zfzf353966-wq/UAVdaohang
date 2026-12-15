#!/usr/bin/env bash
set -euo pipefail
NAV_PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export PYTHONPATH="$NAV_PROJECT_DIR/src" PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cd "$NAV_PROJECT_DIR"
exec /usr/bin/python3 -s -m unittest discover -s tests -p test_vio.py -v
