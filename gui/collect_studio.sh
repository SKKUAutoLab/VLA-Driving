#!/usr/bin/env bash
# 원클릭: 수집 GUI (시뮬 또는 실차 + 안전 노드 + 기록기 + 수집 GUI). 창 닫기 · Ctrl+C = 전부 끔.
#   ./gui/collect_studio.sh                           # 창에서 시뮬 (온라인 과정) / 실차 (오프라인 과정) 를 고른다
#   ./gui/collect_studio.sh --course offline --real   # 고르는 창 없이 바로 (--course online = 시뮬)
#   ./gui/collect_studio.sh down | status
cd "$(dirname "$0")/.." || exit 1
case "${1:-}" in
  down|status) exec bash scripts/vla_driving.sh "$1" ;;
esac
case " $* " in
  *" --course "*|*" --real "*) ;;
  *)
    CHOICE=$(source scripts/env.sh; python3 -m studio_pkg.collect_choice) || { echo "선택하지 않아 종료합니다."; exit 0; }
    read -ra CHOSEN <<<"$CHOICE"
    set -- "${CHOSEN[@]}" "$@"
    echo "수집 창을 준비합니다. 잠시 기다려 주세요…"
    ;;
esac
exec bash scripts/vla_driving.sh collect "$@"
