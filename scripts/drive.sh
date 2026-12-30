#!/usr/bin/env bash
# 안전 노드 + SmolVLA 로컬 추론 (GPU, 없으면 CPU) + 주행 테스트 GUI.
#   scripts/drive.sh --model data/models/<모델> [real:=true]
set -euo pipefail
source "$(dirname "$0")/env.sh"
if pgrep -f "[l]ib/(studio_pkg/(collect_studio|drive_studio)|vla_pkg/smolvla_node|course_vla/(collect_studio|drive_studio|policy_node))" >/dev/null; then
  echo "수집/테스트 GUI 또는 추론 노드가 이미 떠 있습니다:"
  pgrep -af "[l]ib/(studio_pkg/(collect_studio|drive_studio)|vla_pkg/smolvla_node|course_vla/(collect_studio|drive_studio|policy_node))"; exit 1
fi
if [ "${1:-}" = "--model" ]; then
  MODEL="${2:?사용법: scripts/drive.sh --model <모델 폴더>}"; shift 2
  export COURSE_MODEL="$(realpath -m "$MODEL")"
  CK="$COURSE_MODEL"
  [ -f "$CK/config.json" ] || CK="$CK/pretrained_model"
  [ -f "$CK/config.json" ] && [ -f "$CK/model.safetensors" ] || {
    echo "학습한 모델을 찾을 수 없습니다: $MODEL"; exit 1;
  }
  exec ros2 launch studio_pkg drive.launch.py "checkpoint:=$COURSE_MODEL" "$@"
fi
# 직접 checkpoint:=... 를 지정하는 ROS 2 launch 사용도 가능하다.
exec ros2 launch studio_pkg drive.launch.py "$@"
