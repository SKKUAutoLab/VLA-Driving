#!/usr/bin/env bash
# 한 줄로 켜고 끄기.
#
#   scripts/vla_driving.sh up                                  # 시뮬 → SmolVLA 추론 노드 + 테스트 GUI
#   scripts/vla_driving.sh up --model data/models/<모델>       # 다른 모델. 문장 = "Drive in lane N at {speed} speed.", 출력 (v, w)
#   scripts/vla_driving.sh collect                             # 시뮬 → 수집 GUI (안전 노드 + 기록기). 추론 없음
#   scripts/vla_driving.sh collect --course online             # 11-16 실습: 온라인 (1 · 2차선 + 차선변경) → data/episodes_online
#   scripts/vla_driving.sh collect --course offline [--real]   # 11-16 실습: 오프라인 (2차선 + 물체 이동) → data/episodes_online. --real = 실차 (data/episodes_offline, 시뮬 안 띄움)
#   scripts/vla_driving.sh up --course offline --model data/models/<팀 모델> [--real]   # 실습 모델 시험 (문장 목록 = 과정의 시험 문장)
#   --real 과 함께: [--camera 2] [--port /dev/ttyACM0] [--baud 115200]   # 안 적으면 src/common_pkg/config/vehicle.json
#   scripts/vla_driving.sh down                                # 전부 끄기 (시뮬 · 남은 Gazebo 창까지) 후 남은 것 0 확인
#   scripts/vla_driving.sh status
#
# up 은 이 터미널을 붙잡는다. Ctrl+C = down (전부 끔). 로그: data/log/
set -uo pipefail
WS="$(cd "$(dirname "$0")/.." && pwd)"
cd "$WS" || exit 1
source scripts/env.sh

MODEL="data/models/v6-60k"
CHAT="http://127.0.0.1:11434"
# v6-60K 가 학습한 문장 (sant-vla v6). 다른 모델의 기본 문장은 drive_studio.DEFAULT_SENTENCES
V6_SENTENCES="Cruise in the outer lane, at a normal speed.|Cruise in the inner lane, at a normal speed.|Cruise in the outer lane, slowly.|Cruise in the inner lane, slowly.|Cruise in the outer lane, quickly.|Cruise in the inner lane, quickly."
OTHER_SENTENCES="Drive in lane 2 at normal speed.|Drive in lane 1 at normal speed.|Drive in lane 2 at slow speed.|Drive in lane 1 at slow speed.|Drive in lane 2 at fast speed.|Drive in lane 1 at fast speed."

# 찾는 패턴은 [g]z 처럼 대괄호 — 이 스크립트가 자기 자신을 찾지 않게
PATTERNS=('gz sim -r -[s]' 'gz sim -[g] --gui-config' 'lib/(studio_pkg/[d]rive_studio|course_vla/[d]rive_studio)' 'lib/(studio_pkg/[c]ollect_studio|course_vla/[c]ollect_studio)'
          'lib/(data_collection_pkg/[e]pisode_recorder|course_vla/[e]pisode_recorder)' 'lib/(vla_pkg/[s]afety_node|course_vla/[s]afety_node)' 'lib/(vla_pkg/[s]molvla_node|course_vla/[p]olicy_node)'
          'lib/(serial_communication_pkg/[s]erial_sender_node|course_vla/[v]ehicle_node)' 'lib/(camera_perception_pkg/[i]mage_publisher_node|course_vla/[c]amera_node)'
          '(simulation_pkg|course_vla)\.[n]pc_car' '[r]os2 launch (studio_pkg|simulation_pkg|course_vla|course_sim)')

# 실차: 이 노트북 안에서만 통신한다. 같은 와이파이의 다른 노트북도 도메인 42 를 써서, 막지 않으면 남의 /cmd_vel 이 차를 움직인다
real_env() {
  if pgrep -f 'gz sim -r -[s]' >/dev/null; then echo "[VLA-Driving] 시뮬이 떠 있습니다. 실차와 같은 토픽이라 먼저 ./gui/vla_studio.sh down"; exit 1; fi
  export COURSE_ROS_DOMAIN_ID="${COURSE_REAL_DOMAIN_ID:-43}" ROS_DOMAIN_ID="${COURSE_REAL_DOMAIN_ID:-43}"    # 같은 PC 의 시뮬 (42) 명령이 차로 가지 않게
  if [ "$ROS_DISTRO" = humble ]; then export ROS_LOCALHOST_ONLY=1; else export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; fi
  echo "[VLA-Driving] 실차: 카메라 + 시리얼 노드를 띄웁니다 (시뮬 없음, 통신은 이 노트북 안에서만)"
}

status() {
  local any=0
  for p in "${PATTERNS[@]}"; do
    local n; n=$(pgrep -c -f "$p")
    printf '  %-34s %s\n' "${p//[\[\]]/}" "$n"
    [ "$n" -gt 0 ] && any=1
  done
  if bash scripts/chat.sh check; then echo "  대화 모델 ($CHAT): 연결됨"; else echo "  대화 모델 ($CHAT): 없음"; fi
  return $any
}

down() {
  echo "[VLA-Driving] 끄는 중…"
  bash scripts/stop.sh >/dev/null 2>&1
  pkill -f '(simulation_pkg|course_vla)\.[n]pc_car' 2>/dev/null
  bash scripts/sim.sh down >/dev/null 2>&1
  for pid in $(pgrep -f 'gz sim -[g] --gui-config'); do kill -9 "$pid" 2>/dev/null; done
  # 11-06: 시뮬 launch 가 먼저 죽으면 이것들이 남아 시뮬 잠금을 쥔다 (다음 up 이 '다른 sim.sh 가 실행 중' 으로 거부)
  pkill -f '(simulation_pkg|course_sim)/[c]lock_throttle_node' 2>/dev/null; pkill -f '(simulation_pkg|course_sim)/[a]ckermann_cmd_adapter_node' 2>/dev/null; pkill -f '[p]arameter_bridge' 2>/dev/null
  for _ in $(seq 1 20); do
    left=0
    for p in "${PATTERNS[@]}"; do pgrep -f "$p" >/dev/null && left=1; done
    if [ "$left" = 0 ]; then
      echo "[VLA-Driving] 전부 꺼짐"
      return 0
    fi
    sleep 0.5
  done
  echo "[VLA-Driving] 아직 남은 것:"; status; return 1
}

up() {
  local VARGS=() trim_deg
  while [ $# -gt 0 ]; do
    case "$1" in
      --model) MODEL="$2"; OTHER=1; shift 2 ;;
      --course) COURSE="$2"; OTHER=1; shift 2 ;;
      --real) REAL=1; shift ;;
      --camera|--port|--baud) VARGS+=("${1#--}:=$2"); shift 2 ;;
      --v6) V6=1; shift ;;
      *) echo "모르는 옵션: $1"; exit 2 ;;
    esac
  done
  # 모델을 가져오거나 학습한 뒤 평가한다. 잘못된 경로로 시뮬을 켜지 않는다.
  local ck="$MODEL"
  [ -f "$ck/config.json" ] || ck="$ck/pretrained_model"
  if [ ! -f "$ck/config.json" ] || [ ! -f "$ck/model.safetensors" ]; then
    echo "[VLA-Driving] 학습 스튜디오에서 모델을 가져오거나 --model data/models/<모델> 을 지정하세요."
    return 1
  fi
  if [ ! -x "$WS/.venv-policy/bin/python" ]; then
    echo "[VLA-Driving] 추론 환경이 없습니다. ./install.sh --policy-only"
    return 1
  fi
  # 시작 단계에는 아직 추론 노드 프로세스가 없으므로 pgrep 검사만으로는 중복 실행을 막을 수 없다.
  exec 8>"$COURSE_VLA_LOG_DIR/evaluation.lock" || return 1
  if ! flock -n 8; then
    echo "[VLA-Driving] 모델 평가가 이미 시작 중이거나 실행 중입니다."
    return 1
  fi
  if [ -f "$MODEL/action_format.txt" ] &&
     [ "$(cat "$MODEL/action_format.txt")" = se2 ]; then
    V6=1
  fi
  if [ -n "${V6:-}" ]; then
    ARGS=(action_format:=se2 "sentences:=$V6_SENTENCES")
  elif [ -n "${COURSE:-}" ]; then
    CS=$(python3 -c "from common_pkg import commands as C; print('|'.join(C.COURSES['$COURSE']['test_sentences']))") || { echo "모르는 과정: $COURSE (online | offline)"; exit 2; }
    ARGS=(action_format:=vw "sentences:=$CS")
  elif [ -n "${OTHER:-}" ] && [ -z "${V6:-}" ]; then
    ARGS=(action_format:=vw "sentences:=$OTHER_SENTENCES")
  else
    ARGS=(action_format:=se2 "sentences:=$V6_SENTENCES")
  fi
  if [ -n "${REAL:-}" ]; then
    real_env
    ARGS+=(real:=true "${VARGS[@]}")
    if [ -f "$MODEL/training_source.txt" ] &&
       [ "$(cat "$MODEL/training_source.txt")" = sim ]; then
      ARGS+=(policy_speed_scale:=1.30)
      echo "[VLA-Driving] 시뮬 학습 모델의 실차 평가: 정책 속도 명령 ×1.30"
      if [ -n "${V6:-}" ] && [ -f "$MODEL/real_path_left_offset_m.txt" ]; then
        path_offset=$(cat "$MODEL/real_path_left_offset_m.txt")
        ARGS+=("se2_path_left_offset_m:=$path_offset")
        echo "[VLA-Driving] 실차 정책 경로 오프셋: ${path_offset} m (왼쪽 +)"
      elif [ -f "$MODEL/real_steer_trim_deg.txt" ]; then
        trim_deg=$(cat "$MODEL/real_steer_trim_deg.txt")
        ARGS+=("policy_steer_trim_deg:=$trim_deg")
        echo "[VLA-Driving] 실차 정책 조향 보정: ${trim_deg}° (왼쪽 +)"
      fi
    fi
  fi
  if pgrep -f 'lib/(studio_pkg/[d]rive_studio|course_vla/[d]rive_studio)|lib/(studio_pkg/[c]ollect_studio|course_vla/[c]ollect_studio)|lib/(vla_pkg/[s]molvla_node|course_vla/[p]olicy_node)' >/dev/null; then
    echo "[VLA-Driving] 이미 떠 있는 GUI/추론 노드가 있습니다. 먼저 ./gui/vla_studio.sh down"; status; exit 1
  fi
  bash scripts/chat.sh start 8>&- || true
  if bash scripts/chat.sh check; then
    echo "[VLA-Driving] 대화 모델: $CHAT"
  else
    echo "[VLA-Driving] 대화 모델 연결 안 됨: $CHAT (로컬 설치: ./install.sh --chat-only)"
  fi
  # 2. 시뮬 (떠 있으면 그대로 씀 — GUI 가 켤 때 물체를 지우고 차를 2차선 출발선으로 옮긴다). 실차는 시뮬 없음
  if [ -n "${REAL:-}" ]; then
    :
  elif pgrep -f 'gz sim -r -[s]' >/dev/null; then
    echo "[VLA-Driving] 시뮬: 이미 떠 있음 (재사용)"
  else
    bash scripts/sim.sh up || exit 1
  fi
  # 3. SmolVLA 추론 노드 + GUI. Ctrl+C 또는 창이 닫혀 launch 가 끝나면 전부 끈다
  trap 'trap - INT TERM EXIT; down' INT TERM EXIT
  bash scripts/drive.sh --model "$MODEL" "${ARGS[@]}"
}

collect() {
  if pgrep -f 'lib/(studio_pkg/[d]rive_studio|course_vla/[d]rive_studio)|lib/(studio_pkg/[c]ollect_studio|course_vla/[c]ollect_studio)|lib/(vla_pkg/[s]molvla_node|course_vla/[p]olicy_node)' >/dev/null; then
    echo "[VLA-Driving] 이미 떠 있는 GUI/추론 노드가 있습니다. 먼저 ./gui/vla_studio.sh down"; status; exit 1
  fi
  local LA=()
  while [ $# -gt 0 ]; do
    case "$1" in
      --course) LA+=("course:=$2"); shift 2 ;;
      --real) REAL=1; LA+=(real:=true); shift ;;
      --camera|--port|--baud) LA+=("${1#--}:=$2"); shift 2 ;;
      *) LA+=("$1"); shift ;;
    esac
  done
  if [ -n "${REAL:-}" ]; then real_env
  elif pgrep -f 'gz sim -r -[s]' >/dev/null; then echo "[VLA-Driving] 시뮬: 이미 떠 있음 (재사용)"; else bash scripts/sim.sh up || exit 1; fi
  trap 'trap - INT TERM EXIT; down' INT TERM EXIT
  bash scripts/collect.sh "${LA[@]}"
}

case "${1:-status}" in
  up) shift; up "$@" ;;
  collect) shift; collect "$@" ;;
  down) down ;;
  status) status; exit 0 ;;
  *) echo "사용법: $0 up [--course online|offline] [--model 폴더] [--v6] [--real] | collect [--course online|offline] [--real] | down | status"; exit 2 ;;
esac
