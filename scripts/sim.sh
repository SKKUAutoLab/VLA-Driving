#!/usr/bin/env bash
# 시뮬레이터 켜기/끄기/상태.   scripts/sim.sh up | down | status
#
# 같은 시뮬이 두 개 뜨면 /cmd_vel 을 두 차량이 나눠 받는 '유령' 상태가 된다 → up 은 이미 떠 있으면 거부.
# 프로세스 찾기 패턴은 [c]ourse_sim 처럼 대괄호를 쓴다 — 이 스크립트 자신이 걸리지 않게.
set -euo pipefail
source "$(dirname "$0")/env.sh"
LOCK="/tmp/course_vla_sim_${UID}.lock"
LOG="$COURSE_VLA_LOG_DIR/sim.log"

running() { pgrep -f "[c]ourse_sim_track_${UID}.world|[r]os2 launch (simulation_pkg|course_sim)" || true; }

case "${1:-status}" in
  up)
    exec 9>"$LOCK"
    flock -n 9 || { echo "다른 sim.sh 가 실행 중입니다"; exit 1; }
    if [ -n "$(running)" ]; then echo "이미 실행 중:"; running; exit 1; fi
    free_mb=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    if [ "$free_mb" -lt 3000 ]; then
      echo "여유 메모리 ${free_mb} MB — 3 GB 미만이면 시뮬이 멈출 수 있습니다. 다른 프로그램을 닫으세요."; exit 1
    fi
    echo "domain=$ROS_DOMAIN_ID partition=$GZ_PARTITION  log=$LOG"
    setsid ros2 launch simulation_pkg sim.launch.py "${@:2}" >"$LOG" 2>&1 &
    for _ in $(seq 1 40); do
      if ros2 topic list 2>/dev/null | grep -q "^/camera/image_raw$"; then echo "시뮬 준비됨"; exit 0; fi
      sleep 1
    done
    echo "40초 안에 /camera/image_raw 가 안 보입니다. 로그: $LOG"; exit 1
    ;;
  down)
    python3 "$WS/scripts/stop_gazebo_gui.py" "$WS"
    pids=$(running)
    if [ -z "$pids" ]; then echo "실행 중인 시뮬 없음"; exit 0; fi
    # launch 프로세스 그룹째로 끈다 (gz server, 브리지 포함)
    for pid in $pids; do kill -INT -- "-$(ps -o pgid= "$pid" | tr -d ' ')" 2>/dev/null || true; done
    sleep 3
    left=$(running)
    if [ -n "$left" ]; then echo "남은 프로세스 강제 종료: $left"; kill -9 $left 2>/dev/null || true; fi
    echo "종료"
    ;;
  status)
    p=$(running); if [ -n "$p" ]; then echo "실행 중:"; echo "$p"; else echo "꺼져 있음"; fi
    ;;
  *) echo "사용법: $0 up|down|status"; exit 2 ;;
esac
