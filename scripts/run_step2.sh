#!/usr/bin/env bash
set -euo pipefail
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export MPLCONFIGDIR="$PROJECT_DIR/outputs/.matplotlib"
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$PROJECT_DIR/src"
exec /usr/bin/python3 -s -m usv_navigation.stage2 "$@"
