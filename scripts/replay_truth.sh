#!/usr/bin/env bash
set -euo pipefail
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export GZ_SIM_RESOURCE_PATH="$PROJECT_DIR/simulation/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_PARTITION="${USV_GZ_PARTITION:-usv_navigation_preview_${USER}_$$}"
export GZ_HOMEDIR="$PROJECT_DIR/outputs/.gz"
export GZ_LOG_PATH="$PROJECT_DIR/outputs/gazebo_logs"
export QT_LOGGING_RULES='*.debug=false'
export PYTHONNOUSERSITE=1
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$PROJECT_DIR/src${PYTHONPATH:+:$PYTHONPATH}"
export USV_REPLAY_SPEED="${USV_REPLAY_SPEED:-6}"
export USV_REPLAY_HEADLESS=0
for argument in "$@"; do
  if [[ "$argument" == "-s" || "$argument" == "--server" ]]; then
    export USV_REPLAY_HEADLESS=1
  fi
done
cd "$PROJECT_DIR"
echo "X500 真值回放：${USV_REPLAY_SPEED} 倍速；完整航迹原始时长 600 s。"
exec gz sim -r --gui-config "$PROJECT_DIR/simulation/gui.config" "$PROJECT_DIR/simulation/worlds/urban_canyon.sdf" "$@"
