#!/usr/bin/env bash
set -euo pipefail
NAV_PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$NAV_PROJECT_DIR/scripts/setup_px4_env.sh"
exec /usr/bin/python3 -s -m usv_navigation.px4_launcher "$@"
