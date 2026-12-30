#!/usr/bin/env bash
# 수집 스택 (안전 노드 + 기록기 + 수집 GUI). 시뮬은 먼저 scripts/sim.sh up
#   scripts/collect.sh            시뮬
#   scripts/collect.sh real:=true 실제 차량
set -euo pipefail
source "$(dirname "$0")/env.sh"
if pgrep -f "[l]ib/(studio_pkg/(collect_studio|drive_studio)|data_collection_pkg/episode_recorder|course_vla/(collect_studio|drive_studio|episode_recorder))" >/dev/null; then
  echo "수집/테스트 GUI 가 이미 떠 있습니다 (같은 노드 2개 = /cmd_vel 쟁탈):"
  pgrep -af "[l]ib/(studio_pkg/(collect_studio|drive_studio)|data_collection_pkg/episode_recorder|course_vla/(collect_studio|drive_studio|episode_recorder))"; exit 1
fi
exec ros2 launch studio_pkg collect.launch.py "$@"
