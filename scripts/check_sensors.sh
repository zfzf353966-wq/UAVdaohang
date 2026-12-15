#!/usr/bin/env bash
set -euo pipefail
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$PROJECT_DIR/src"
cd "$PROJECT_DIR"
exec /usr/bin/python3 -s -m unittest discover -s tests -p test_sensors.py -v
