#!/usr/bin/env bash
# 물체 위치 라벨 (시뮬 · 실차 같은 화면). 녹화 뒤 · 학습 전에 한다.
#   ./gui/label_studio.sh data/episodes_offline
cd "$(dirname "$0")/.." || exit 1
source scripts/env.sh
exec ros2 run studio_pkg label_studio "${1:-data/episodes_offline}"
