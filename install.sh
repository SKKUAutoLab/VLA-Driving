#!/usr/bin/env bash
# 강좌 실습에 필요한 것을 한 번에 설치한다.  (Ubuntu 22.04, 처음 한 번)
#
#   ./install.sh              전부: apt(ROS 2·Gazebo·파이썬 패키지) → pip(PySide6 등) → colcon build → SmolVLA 추론 환경
#                             (NVIDIA GPU 가 있으면 CUDA torch, 없으면 CPU torch — GPU 없는 노트북도 시뮬에서 모델 시험 가능)
#   ./install.sh --check      아무것도 설치하지 않고 무엇이 있고 없는지만 확인
#   ./install.sh --no-policy  SmolVLA 추론 환경(.venv-policy)은 건너뜀 — 모델 시험을 하지 않는 노트북
#   ./install.sh --policy-only  SmolVLA 추론 환경만
#   ./install.sh --chat-only    로컬 Ollama와 EXAONE 대화 모델만
#   ./install.sh --keep-classic 22.04 에 Gazebo Classic(gazebo11)이 깔려 있을 때, Classic 을 지우지 않고 Harmonic 을 같이 넣는다
#                               (OSRF 의 gazebo11-gz-cli PPA 로 Classic 을 올림 → Classic 의 gz 명령은 gz11 이 되고 gz 는 Harmonic)
#   옵션은 함께 써도 된다: ./install.sh --no-policy --keep-classic
#
# Gazebo Classic (11-24)
#   gz-harmonic 은 gazebo11 과 같은 gz 명령을 써서 그냥 설치하면 apt 가 Classic 과 그 의존 패키지를 지운다
#   (gazebosim.org Harmonic 설치 문서의 경고). 그래서 22.04 에서 Classic 이 보이면 설치 전에 apt 모의 실행으로
#   지워질 것을 확인하고, 지워지는 Classic 패키지가 있으면 멈춘다. 고르는 길:
#     --keep-classic          Classic 유지 (gazebo · gzserver · gzclient · ROS gazebo_ros 는 그대로, gz 대신 gz11)
#     ALLOW_REMOVE_CLASSIC=1  Classic 을 지워도 됨 (강좌만 쓸 때)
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
KEEP_CLASSIC=0
for a in "$@"; do
  case "$a" in
    --check) MODE="check" ;; --no-policy) MODE="nopolicy" ;; --policy-only) MODE="policy" ;; --chat-only) MODE="chat" ;;
    --keep-classic) KEEP_CLASSIC=1 ;;
    *) echo "사용법: $0 [--check | --no-policy | --policy-only | --chat-only] [--keep-classic]"; exit 2 ;;
  esac
done

. /etc/os-release
if [ "$ID" != ubuntu ] || [ "$VERSION_ID" != 22.04 ]; then
  echo "지원하지 않는 운영체제: $PRETTY_NAME (Ubuntu 22.04 필요)" >&2
  exit 2
fi
ROS_SETUP="/opt/ros/humble/setup.bash"

APT_PKGS=(ros-humble-desktop gz-harmonic ros-humble-ros-gzharmonic python3-gz-transport13 python3-gz-msgs10
          python3-colcon-common-extensions python3-venv python3-pip python3-opencv python3-numpy
          python3-xlib python3-pil python3-serial libxcb-cursor0 zip unzip git curl zstd)
PIP_PKGS=("PySide6==6.11.1" "python-xlib")
# 깔려 있는 Gazebo Classic 패키지 (Ubuntu 저장소 이름 gazebo · libgazebo*, OSRF 이름 gazebo11 · libgazebo11*, ROS gazebo_ros)
classic_pkgs() {
  dpkg-query -W -f='${Package} ${Status}\n' 'gazebo*' 'libgazebo*' 'ros-*-gazebo-*' 2>/dev/null \
    | awk '/ install ok installed$/ {print $1}' | grep -Ev '^gazebo11-gz-cli$' || true
}
# apt 모의 실행에서 지워질 Classic 패키지 (gazebo11-gz-cli 는 Harmonic 이 gz 명령을 가져가며 지우는 것이 정상)
classic_removed_by() {
  apt-get -s install "$@" 2>/dev/null | awk '/^Remv / {print $2}' \
    | grep -E '^(gazebo|libgazebo|ros-[a-z]+-gazebo)' | grep -Ev '^gazebo11-gz-cli$' | tr '\n' ' ' || true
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
    if command -v gz11 >/dev/null; then echo "  [참고] Gazebo Classic 함께 있음 (gz11 명령 — Classic 유지 상태): $cl"
    else echo "  [주의] Gazebo Classic 이 깔려 있음: $cl"
         echo "         그냥 설치하면 apt 가 Classic 을 지운다 → 유지하려면 ./install.sh --keep-classic"; fi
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
  sudo apt-get update
  if [ -n "$(classic_pkgs)" ]; then
    echo "== Gazebo Classic 이 깔려 있음: $(classic_pkgs | tr '\n' ' ')"
    if [ "$KEEP_CLASSIC" = 1 ] && ! command -v gz11 >/dev/null; then
      # gazebosim.org "Installing Gazebo11 side by side with new Gazebo" 순서
      echo "  Classic 유지: gazebo11-gz-cli PPA 로 Classic 을 올린다 (gz 명령을 따로 떼어 낸 판)"
      sudo add-apt-repository -y ppa:openrobotics/gazebo11-gz-cli
      sudo apt-get update
      local rm1; rm1=$(classic_removed_by gazebo11)
      if [ -n "$rm1" ]; then
        echo "  [멈춤] PPA 의 gazebo11 을 넣으면 지워지는 패키지가 있다: $rm1"
        echo "         자동으로 처리하지 않는다. 위 패키지를 확인한 뒤 직접 정리하거나 Docker 로 Classic 을 쓰는 것을 권한다."
        exit 3
      fi
      sudo apt-get install -y gazebo11
    fi
    local rm2; rm2=$(classic_removed_by "${APT_PKGS[@]}")
    if [ -n "$rm2" ] && [ "${ALLOW_REMOVE_CLASSIC:-0}" != 1 ]; then
      echo "  [멈춤] Harmonic 을 넣으면 apt 가 지우는 Classic 패키지: $rm2"
      echo "         Classic 을 계속 쓰려면:   ./install.sh --keep-classic"
      echo "         지워도 되면 (강좌만 씀): ALLOW_REMOVE_CLASSIC=1 ./install.sh"
      exit 3
    fi
  fi
  sudo apt-get install -y "${APT_PKGS[@]}"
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
