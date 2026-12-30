#!/usr/bin/env bash
# 원클릭: 학습 스튜디오 (모은 데이터 확인 → Colab 용 zip → Colab 학습 화면 열기 → 받은 모델 가져오기 → 시험 주행). ROS · 시뮬 없이 뜬다.
#   ./gui/train_studio.sh                  # 온라인 과정으로 열림
#   ./gui/train_studio.sh --course offline
cd "$(dirname "$0")/.." || exit 1
source scripts/env.sh
export VLA_DRIVING_WS="$PWD"
exec python3 -m studio_pkg.train_studio "$@"
