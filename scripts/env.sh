# 모든 스크립트가 source 한다. 이 PC 에서 다른 시뮬(sant-vla 등)이 돌고 있어도 섞이지 않게
# ROS 도메인과 Gazebo 파티션을 따로 쓴다. 다른 터미널에서 ros2 topic 을 볼 때도 이걸 source 할 것.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID="${COURSE_ROS_DOMAIN_ID:-42}"
export GZ_PARTITION="${COURSE_GZ_PARTITION:-course_vla}"
export COURSE_VLA_LOG_DIR="${COURSE_VLA_LOG_DIR:-$WS/data/log}"
ROS_DISTRO_DIR="/opt/ros/humble"
# ROS setup 스크립트는 정의 안 된 변수를 읽는다 → set -u 인 스크립트에서 source 하면 죽는다
case $- in *u*) _env_had_u=1; set +u ;; *) _env_had_u=0 ;; esac
# shellcheck disable=SC1091
source "$ROS_DISTRO_DIR/setup.bash"
if [ -f "$WS/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$WS/install/setup.bash"
else
  echo "[env] install/ 가 없습니다. 먼저: cd $WS && colcon build --symlink-install" >&2
fi
mkdir -p "$COURSE_VLA_LOG_DIR"
[ "$_env_had_u" = 1 ] && set -u
unset _env_had_u
