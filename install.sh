#!/usr/bin/env bash
# 강좌 실습에 필요한 것을 한 번에 설치한다.  (Ubuntu 22.04, 처음 한 번)
#
#   ./install.sh              전부: apt(ROS 2·Gazebo·파이썬 패키지) → pip(PySide6 등) → colcon build → SmolVLA 추론 환경
#                             (NVIDIA GPU 가 있으면 CUDA torch, 없으면 CPU torch — GPU 없는 노트북도 시뮬에서 모델 시험 가능)
#   ./install.sh --check      아무것도 설치하지 않고 무엇이 있고 없는지만 확인
#   ./install.sh --no-policy  SmolVLA 추론 환경(.venv-policy)은 건너뜀 — 모델 시험을 하지 않는 노트북
#   ./install.sh --policy-only  SmolVLA 추론 환경만
#   ./install.sh --chat-only    로컬 Ollama와 EXAONE 대화 모델만
#
# Gazebo Classic (gazebo11) 이 이미 있는 노트북
#   시뮬은 늘 Gazebo Harmonic 을 쓴다. Harmonic 을 그냥 넣으면 apt 가 Classic 과 ROS 연동 패키지 (gazebo_ros) 를 지운다
#   (둘 다 gz 명령을 가진다). 그래서 Classic 이 보이면 gz 명령을 따로 떼어 낸 Classic (OSRF PPA gazebo11-gz-cli) 과
#   Harmonic 을 한 번에 넣는다 → 둘 다 남고, gz 는 Harmonic · gz11 은 Classic 이 된다. gazebo · gzserver · gzclient 는 그대로다.
#   ALLOW_REMOVE_CLASSIC=1 ./install.sh   Classic 을 지워도 될 때 (PPA 를 쓰지 않음)
#
# 설치되는 것
#   apt  : 22.04 → ros-humble-desktop, gz-harmonic (OSRF 저장소), ros-humble-ros-gzharmonic (Humble 용 Harmonic 브리지),
#                  python3-gz-transport13, python3-gz-msgs10 (gz 파이썬 모듈)
#                  22.04 기본 Gazebo 는 Fortress(ignition) 라서 우리 코드(gz.msgs · Harmonic)와 맞지 않는다. Harmonic 을 따로 넣는다.
#          공통 → colcon, python3-venv/pip, python3-opencv, python3-numpy, python3-xlib,
#                  python3-pil, libxcb-cursor0 (PySide6 창 띄우기에 필요), zip, unzip, git
#   pip  : PySide6==6.11.1 (수집·테스트 GUI, apt 패키지 없음), python-xlib  — 사용자 영역(~/.local)
#          버전 고정 이유: PySide6 새 버전이 더 높은 glibc 를 요구하면 22.04(glibc 2.35)에서 깨진다. 6.11.1 은 glibc 2.34 이상.
#   빌드 : colcon build --symlink-install  (src/ 아래 ROS 2 패키지)
#   SmolVLA 추론 환경 : .venv-policy/ 에 lerobot[smolvla]==0.4.4 (+ torch: GPU 있으면 CUDA, 없으면 CPU 빌드)
#                    Colab 과 같은 lerobot 버전. SmolVLA 노드만 이 가상환경에서 실행한다.
#
# 10-15 이 노트북(RTX 4060 8 GB) 기준: SmolVLA 추론 환경 설치에 약 15분(받는 양 약 7 GB). 학생에게는 강좌 전에 미리 하도록.
set -eo pipefail
WS="$(cd "$(dirname "$0")" && pwd)"
MODE="all"
for a in "$@"; do
  case "$a" in
    --check) MODE="check" ;; --no-policy) MODE="nopolicy" ;; --policy-only) MODE="policy" ;; --chat-only) MODE="chat" ;;
    --keep-classic) ;;                      # 예전 옵션. 이제 늘 Classic 을 지우지 않는다
    *) echo "사용법: $0 [--check | --no-policy | --policy-only | --chat-only]"; exit 2 ;;
  esac
done

. /etc/os-release
if [ "$ID" != ubuntu ] || [ "$VERSION_ID" != 22.04 ]; then
  echo "지원하지 않는 운영체제: $PRETTY_NAME (Ubuntu 22.04 필요)" >&2
  exit 2
fi
ROS_SETUP="/opt/ros/humble/setup.bash"
APT_ETC="/etc/apt"
CLASSIC_PPA="ppa:openrobotics/gazebo11-gz-cli"

APT_PKGS=(ros-humble-desktop gz-harmonic ros-humble-ros-gzharmonic python3-gz-transport13 python3-gz-msgs10
          python3-colcon-common-extensions python3-venv python3-pip python3-opencv python3-numpy
          python3-xlib python3-pil python3-serial libxcb-cursor0 zip unzip git curl zstd)
PIP_PKGS=("PySide6==6.11.1" "python-xlib")
# 깔려 있는 Gazebo Classic 패키지 (Ubuntu 저장소 이름 gazebo · libgazebo*, OSRF 이름 gazebo11 · libgazebo11*, ROS gazebo_ros)
classic_pkgs() {
  dpkg-query -W -f='${Package} ${Status}\n' 'gazebo*' 'libgazebo*' 'ros-*-gazebo-*' 2>/dev/null \
    | awk '/ install ok installed$/ {print $1}' | grep -Ev '^gazebo11-gz-cli$' || true
}
# 함께 설치할 때 지울 Classic 패키지. gazebo11 묶음으로 이름만 바뀌는 것은 뺀다. 모의 실행이 안 되면 "apt 오류"
classic_lost_by() {
  local out
  out=$(LC_ALL=C apt-get -s install "$@" 2>&1) || { echo "apt 오류: $(grep -m1 '^E:' <<<"$out")"; return 0; }
  awk '/^Remv / {print $2}' <<<"$out" | grep -E '^(gazebo|libgazebo|ros-[a-z]+-gazebo)' \
    | grep -Evx 'gazebo|gazebo-common|gazebo-plugin-base|libgazebo-dev|gazebo11-gz-cli' | tr '\n' ' ' || true
}

ROS_KEY_ID="C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654"
# apt 목록 갱신. 예전에 ROS 를 깐 노트북은 저장소 키가 만료돼 있다 (EXPKEYSIG) → 새 키로 바꾸고 다시 갱신한다
apt_update() {
  local log tmp path paths
  log=$(mktemp); sudo apt-get update 2>&1 | tee "$log"
  if ! grep -q "EXPKEYSIG ${ROS_KEY_ID: -16}" "$log"; then rm -f "$log"; return 0; fi
  echo "== ROS 저장소 키가 만료됨 → 새 키로 갱신"
  tmp=$(mktemp -d)
  curl -fsSL --max-time 30 --retry 3 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o "$tmp/ros.asc" \
    || { echo "ROS 키를 내려받지 못했습니다. 인터넷 연결을 확인하세요." >&2; exit 4; }
  gpg --homedir "$tmp" --show-keys --with-colons "$tmp/ros.asc" 2>/dev/null | grep -q "^fpr:.*:$ROS_KEY_ID:" \
    || { echo "받은 ROS 키가 올바르지 않습니다. 인터넷 연결을 확인하세요." >&2; exit 4; }
  gpg --homedir "$tmp" --dearmor <"$tmp/ros.asc" >"$tmp/ros.gpg" 2>/dev/null
  # 저장소 설정이 가리키는 키 파일을 바꾼다. 가리키는 파일이 없으면 apt 공용 키 폴더에 넣는다
  paths=$(grep -rhE 'packages\.ros\.org' "$APT_ETC/sources.list" "$APT_ETC/sources.list.d" 2>/dev/null \
            | grep -v '^#' | grep -oE 'signed-by=[^] ]+' | cut -d= -f2 | tr ',' '\n' | sort -u || true)
  for path in ${paths:-$APT_ETC/trusted.gpg.d/ros-archive-keyring.gpg}; do
    case "$path" in *.asc) sudo install -m 644 "$tmp/ros.asc" "$path" ;; *) sudo install -m 644 "$tmp/ros.gpg" "$path" ;; esac
    echo "  새 키: $path"
  done
  rm -rf "$tmp"
  sudo apt-get update 2>&1 | tee "$log"
  if grep -q "EXPKEYSIG ${ROS_KEY_ID: -16}" "$log"; then
    echo "ROS 저장소 키를 갱신하지 못했습니다. 아래 결과를 강사에게 보내 주세요: grep -rn packages.ros.org $APT_ETC/sources.list*" >&2; exit 4
  fi
  rm -f "$log"
}
ok()   { printf '  [OK]   %s\n' "$*"; }
miss() { printf '  [없음] %s\n' "$*"; MISSING=1; }

check() {
  MISSING=0
  echo "== 운영체제"
  ok "Ubuntu $VERSION_ID → ROS 2 Humble"
  echo "== apt"
  for p in "${APT_PKGS[@]}"; do
    if dpkg -s "$p" >/dev/null 2>&1; then ok "$p"; continue; fi
    # apt 이름은 없어도 다른 경로(pip 등)로 들어와 동작하면 통과
    case "$p" in
      python3-colcon-common-extensions) command -v colcon >/dev/null && { ok "$p (colcon 명령 있음)"; continue; } ;;
      python3-venv) python3 -c "import ensurepip, venv" >/dev/null 2>&1 && { ok "$p (venv 동작)"; continue; } ;;
      python3-serial) python3 -c "import serial" >/dev/null 2>&1 && { ok "$p (pip 로 설치됨)"; continue; } ;;
      python3-xlib) python3 -c "import Xlib" >/dev/null 2>&1 && { ok "$p (pip 로 설치됨)"; continue; } ;;
      libxcb-cursor0) python3 -c "import PySide6,os,sys;sys.exit(0 if os.path.exists(os.path.join(os.path.dirname(PySide6.__file__),'Qt/lib/libxcb-cursor.so.0')) else 1)" >/dev/null 2>&1 \
                        && { ok "$p (PySide6 휠에 들어 있음)"; continue; } ;;
    esac
    miss "$p"
  done
  echo "== 시스템 파이썬 모듈 (ROS 노드·GUI)"
  for m in rclpy cv2 numpy PySide6 Xlib PIL serial; do
    if [ -f "$ROS_SETUP" ]; then
      (source "$ROS_SETUP" && python3 -c "import $m") >/dev/null 2>&1 && ok "$m" || miss "$m"
    else python3 -c "import $m" >/dev/null 2>&1 && ok "$m" || miss "$m"; fi
  done
  (source "$ROS_SETUP" 2>/dev/null && python3 -c "import gz.transport13, gz.msgs10") >/dev/null 2>&1 \
    && ok "gz 파이썬 모듈 (물체 · 움직이는 차)" \
    || miss "gz 파이썬 모듈 (python3-gz-transport13 · python3-gz-msgs10)"
  command -v gz >/dev/null && gz sim --versions 2>/dev/null | grep -q '^8\.' && ok "Gazebo Harmonic (gz sim 8)" \
    || { [ -f "$ROS_SETUP" ] && (source "$ROS_SETUP" && gz sim --versions 2>/dev/null | grep -q '^8\.') && ok "Gazebo Harmonic (gz sim 8, ROS 경로)"; } \
    || miss "Gazebo Harmonic (gz sim 8) — 22.04 기본 Fortress(ign) 로는 안 됨"
  local cl; cl=$(classic_pkgs | tr '\n' ' ')
  if [ -n "$cl" ]; then
    if command -v gz11 >/dev/null; then echo "  [참고] Gazebo Classic 함께 있음 (Classic 의 gz 명령은 gz11): $cl"
    else echo "  [참고] Gazebo Classic 이 있음: $cl"
         echo "         ./install.sh 는 Classic 을 지우지 않고 Harmonic 을 함께 설치한다"; fi
  fi
  echo "== 빌드"
  [ -f "$WS/install/setup.bash" ] && ok "install/ (colcon build 됨)" || miss "colcon build 안 됨"
  echo "== GPU · SmolVLA 추론 환경"
  if command -v nvidia-smi >/dev/null && nvidia-smi >/dev/null 2>&1; then
    ok "NVIDIA GPU: $(nvidia-smi --query-gpu=name,memory.total --format=csv,noheader | head -1)"
  else
    echo "  [참고] NVIDIA GPU 없음 — 학습은 Colab, 모델 시험은 CPU 추론 (묶음당 수 초, 반응이 늦음)"
  fi
  if [ -x "$WS/.venv-policy/bin/python" ] && (source "$ROS_SETUP" && "$WS/.venv-policy/bin/python" -c "import rclpy, cv2, lerobot, torch; from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy") >/dev/null 2>&1; then
    ok ".venv-policy: $("$WS/.venv-policy/bin/python" -c 'import lerobot,torch;print("lerobot",lerobot.__version__,"torch",torch.__version__,"cuda",torch.cuda.is_available())')"
  else miss ".venv-policy (lerobot) — 모델 시험(추론)과 로컬 학습에 필요 → ./install.sh --policy-only"; fi
  echo "== 로컬 대화 모델"
  bash "$WS/scripts/chat.sh" check && ok "Ollama · EXAONE 3.5 7.8B" \
    || miss "로컬 대화 모델 확인 실패 — ./install.sh --chat-only"
  echo "== 여유"
  echo "  디스크 $(df -h "$WS" | awk 'NR==2{print $4}') 남음, RAM $(awk '/MemTotal/{printf "%.0f GB", $2/1048576}' /proc/meminfo)"
  [ "$MISSING" = 0 ] && echo "모두 준비됨." || echo "없는 것이 있습니다 → ./install.sh"
}

install_apt() {
  echo "== apt (sudo 비밀번호를 물을 수 있습니다)"
  if [ ! -f "$ROS_SETUP" ]; then
    # ROS 2 공식 설치 순서 (docs.ros.org Humble · Ubuntu deb packages)
    sudo apt-get update
    sudo apt-get install -y software-properties-common curl
    sudo add-apt-repository -y universe
    VER=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | awk -F'"' '{print $4}')
    curl -L -o /tmp/ros2-apt-source.deb \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${VER}/ros2-apt-source_${VER}.$(. /etc/os-release && echo "$VERSION_CODENAME")_all.deb"
    sudo dpkg -i /tmp/ros2-apt-source.deb
  fi
  if [ ! -f /etc/apt/sources.list.d/gazebo-stable.list ]; then
    # Gazebo Harmonic 은 22.04 기본 저장소에 없다 → OSRF 저장소 (gazebosim.org Harmonic · Ubuntu binary 설치 순서)
    sudo apt-get install -y curl lsb-release gnupg
    sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
      | sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null
  fi
  apt_update
  local keep=() lost
  if [ -n "$(classic_pkgs)" ] && [ "${ALLOW_REMOVE_CLASSIC:-0}" != 1 ]; then
    echo "== Gazebo Classic 이 있음 → 지우지 않고 Harmonic 을 함께 설치"
    # 있던 ROS 연동 패키지를 함께 적어야 apt 가 지우지 않고 남긴다
    mapfile -t keep < <(classic_pkgs | grep -E '^ros-' || true)
    keep+=(gazebo11)
    classic_pkgs | grep -Eqx 'libgazebo(11)?-dev' && keep+=(libgazebo11-dev)
    if ! command -v gz11 >/dev/null; then
      sudo apt-get install -y software-properties-common
      sudo add-apt-repository -y "$CLASSIC_PPA"
      sudo apt-get update
    fi
  fi
  if [ "${ALLOW_REMOVE_CLASSIC:-0}" != 1 ]; then
    lost=$(classic_lost_by "${keep[@]}" "${APT_PKGS[@]}")
    if [ -n "$lost" ]; then
      if [ "${#keep[@]}" -gt 0 ] && ! command -v gz11 >/dev/null; then sudo add-apt-repository -y --remove "$CLASSIC_PPA"; fi
      echo "  [멈춤] apt 가 Gazebo Classic 을 지우거나 설치할 수 없는 상태입니다: $lost"
      echo "         아직 지워진 것은 없습니다. Classic 을 지워도 되면: ALLOW_REMOVE_CLASSIC=1 ./install.sh"
      exit 3
    fi
  fi
  sudo apt-get install -y "${keep[@]}" "${APT_PKGS[@]}"
}

install_pip() {
  echo "== pip (사용자 영역)"
  # ROS 노드가 시스템 파이썬을 쓰므로 --user 로 넣는다.
  # 22.04 기본 pip(22.0)는 이 옵션을 몰라 오류로 멈추므로, pip 가 옵션을 알 때만 붙인다.
  local extra=()
  python3 -m pip install --help 2>/dev/null | grep -q -- '--break-system-packages' && extra=(--break-system-packages)
  python3 -m pip install --user "${extra[@]}" "${PIP_PKGS[@]}"
}

build_ws() {
  echo "== colcon build"
  (cd "$WS" && source "$ROS_SETUP" && colcon build --symlink-install)
}

install_policy() {
  local gpu=1
  if ! command -v nvidia-smi >/dev/null || ! nvidia-smi >/dev/null 2>&1; then gpu=0; fi
  [ -x "$WS/.venv-policy/bin/python" ] || python3 -m venv "$WS/.venv-policy"
  "$WS/.venv-policy/bin/pip" install --upgrade pip
  if [ "$gpu" = 1 ]; then
    echo "== SmolVLA 추론 환경 .venv-policy (lerobot 0.4.4 · CUDA, 약 7 GB · 15분)"
  else
    # GPU 없는 노트북 (온라인 과정): 학습은 Colab 에서 하고, 시뮬 시험만 CPU 로 추론한다.
    # CUDA 빌드 torch 를 받지 않도록 CPU 빌드를 먼저 설치한다 (lerobot 0.4.4: torch<2.11, torchvision<0.26).
    echo "== SmolVLA 추론 환경 .venv-policy (lerobot 0.4.4 · CPU — NVIDIA GPU 없음)"
    "$WS/.venv-policy/bin/pip" install "torch>=2.2.1,<2.11" "torchvision>=0.21,<0.26" \
      --index-url https://download.pytorch.org/whl/cpu
  fi
  "$WS/.venv-policy/bin/pip" install "lerobot[smolvla]==0.4.4"
  (source "$ROS_SETUP" && "$WS/.venv-policy/bin/python" -c "import rclpy, cv2, lerobot, torch; from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy; print('lerobot', lerobot.__version__, 'torch', torch.__version__, 'cuda', torch.cuda.is_available()); raise SystemExit(0 if torch.cuda.is_available() or $gpu == 0 else 'NVIDIA GPU가 있지만 PyTorch에서 CUDA를 사용할 수 없습니다.')")
  [ "$gpu" = 1 ] || echo "  [참고] CPU 추론 환경입니다. 로컬 학습은 할 수 없고 Colab 에서 학습한 모델을 시뮬에서 시험합니다."
}

case "$MODE" in
  check)    check ;;
  policy)   install_policy; check ;;
  chat)     bash "$WS/scripts/chat.sh" install ;;
  nopolicy) install_apt; install_pip; build_ws; bash "$WS/scripts/chat.sh" install; check ;;
  all)      install_apt; install_pip; build_ws; install_policy; bash "$WS/scripts/chat.sh" install; check ;;
esac
