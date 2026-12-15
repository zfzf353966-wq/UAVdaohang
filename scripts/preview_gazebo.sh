#!/usr/bin/env bash
# Default visualization now runs the actual PX4 SITL flight, not truth replay.
set -euo pipefail
NAV_PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec bash "$NAV_PROJECT_DIR/scripts/run_px4_flight.sh" "$@"
