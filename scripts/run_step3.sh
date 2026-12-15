#!/usr/bin/env bash
set -euo pipefail
NAV_PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export PYTHONPATH="$NAV_PROJECT_DIR/src"
export PYTHONDONTWRITEBYTECODE=1
export MPLCONFIGDIR="$NAV_PROJECT_DIR/outputs/.matplotlib"
exec /usr/bin/python3 -s -m usv_navigation.stage3 "$@"
