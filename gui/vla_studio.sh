#!/usr/bin/env bash
# 원클릭: 테스트 GUI. 터미널 1개, 창 닫기 · Ctrl+C = 전부 끔.
#   ./gui/vla_studio.sh                              # 시뮬 + SmolVLA 추론 노드 + 테스트 GUI
#   ./gui/vla_studio.sh --model data/models/<모델>   # 다른 모델
#   ./gui/vla_studio.sh --course online --model data/models/<RUN>   # 11-16 실습 모델 시험 (offline 도, 실차는 --real)
#   ./gui/vla_studio.sh down | status
cd "$(dirname "$0")/.." || exit 1
case "${1:-}" in
  down|status) exec bash scripts/vla_driving.sh "$1" ;;
  *) exec bash scripts/vla_driving.sh up "$@" ;;
esac
