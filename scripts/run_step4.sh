#!/usr/bin/env bash
set -euo pipefail
NAV_PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export PYTHONPATH="$NAV_PROJECT_DIR/src" PYTHONDONTWRITEBYTECODE=1
export MPLCONFIGDIR="$NAV_PROJECT_DIR/outputs/.matplotlib"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec /usr/bin/python3 -s -m usv_navigation.stage4 "$@"
