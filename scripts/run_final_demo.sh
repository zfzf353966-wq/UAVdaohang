#!/usr/bin/env bash
set -euo pipefail
NAV_PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ANALYSIS_ONLY=0
WITH_REPORT=0
FLIGHT_ARGUMENTS=()
while (( $# )); do
  case "$1" in
    --analysis-only) ANALYSIS_ONLY=1 ;;
    --with-report) WITH_REPORT=1 ;;
    *) FLIGHT_ARGUMENTS+=("$1") ;;
  esac
  shift
done
export MPLCONFIGDIR="$NAV_PROJECT_DIR/outputs/.matplotlib"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cd "$NAV_PROJECT_DIR"
echo '运行课程导航对照、退化实验与连续性检查……'
bash scripts/run_step4.sh > outputs/step4_run.log 2>&1
bash scripts/check_all.sh > outputs/step4/all_test_results.log 2>&1
tail -4 outputs/step4/all_test_results.log
if [[ "$WITH_REPORT" == 1 ]]; then
  echo '从已保存的扩展实验生成纯文本报告正文……'
  /usr/bin/python3 -s scripts/build_report.py
fi
echo "结果图：$NAV_PROJECT_DIR/outputs/step4/comparison.png"
if [[ "$ANALYSIS_ONLY" == 1 ]]; then
  exit 0
fi
echo '启动 PX4 动力学飞行；机载估计器负责稳飞，课程导航对照已独立完成。'
exec bash "$NAV_PROJECT_DIR/scripts/run_px4_flight.sh" "${FLIGHT_ARGUMENTS[@]}"
