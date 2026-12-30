#!/usr/bin/env bash
# 수집 GUI · 테스트 GUI · 평가 노드를 끈다. 시뮬은 그대로 둔다 (시뮬은 scripts/sim.sh down).
#
#   scripts/stop.sh
#
# 찾는 패턴은 [c]ollect 처럼 대괄호를 쓴다 — 이 스크립트(와 부른 쪽)가 자기 자신을 찾아 죽이지 않게.
pkill -INT -f '[r]os2 launch (studio_pkg|course_vla) (collect|drive).launch.py' 2>/dev/null
pkill -INT -f 'lib/(studio_pkg/[d]rive_studio|course_vla/[d]rive_studio)' 2>/dev/null
# 10-16: 테스트 GUI 는 닫힐 때 물체를 지우고 차를 2차선 출발선으로 옮긴다 (몇 초) — 강제 종료 전에 기다린다
for _ in $(seq 1 20); do pgrep -f 'lib/(studio_pkg/[d]rive_studio|course_vla/[d]rive_studio)' >/dev/null || break; sleep 0.5; done
sleep 1
pkill -9 -f 'lib/(studio_pkg/[c]ollect_studio|course_vla/[c]ollect_studio)' 2>/dev/null
pkill -9 -f 'lib/(studio_pkg/[d]rive_studio|course_vla/[d]rive_studio)' 2>/dev/null
pkill -f 'lib/(data_collection_pkg/[e]pisode_recorder|course_vla/[e]pisode_recorder)' 2>/dev/null
pkill -f 'data_collection_pkg.[d]rive_log_node' 2>/dev/null      # 실차 주행 자동 기록: 쓰던 기록을 닫고 끝난다
pkill -INT -f 'lib/(serial_communication_pkg/[s]erial_sender_node|course_vla/[v]ehicle_node)' 2>/dev/null      # 실차: 정지 값을 보내고 끝난다
pkill -f 'lib/(camera_perception_pkg/[i]mage_publisher_node|course_vla/[c]amera_node)' 2>/dev/null
pkill -f 'lib/(vla_pkg/[s]afety_node|course_vla/[s]afety_node)' 2>/dev/null
pkill -f 'lib/(vla_pkg/[s]molvla_node|course_vla/[p]olicy_node)' 2>/dev/null
# GUI 에 끼워 넣은 Gazebo 화면은 GUI 를 강제로 끄면 남는다
WS="$(cd "$(dirname "$0")/.." && pwd)"
python3 "$WS/scripts/stop_gazebo_gui.py" "$WS"
for pid in $(pgrep -f 'gz sim -g --gui-config [/].*(simulation_pkg|course_sim)'); do kill -9 "$pid" 2>/dev/null; done
for _ in $(seq 1 20); do
  pgrep -f 'lib/(studio_pkg/[c]ollect_studio|course_vla/[c]ollect_studio)|lib/(studio_pkg/[d]rive_studio|course_vla/[d]rive_studio)|lib/(data_collection_pkg/[e]pisode_recorder|course_vla/[e]pisode_recorder)|lib/(vla_pkg/[s]afety_node|course_vla/[s]afety_node)|lib/(vla_pkg/[s]molvla_node|course_vla/[p]olicy_node)|lib/(serial_communication_pkg/[s]erial_sender_node|course_vla/[v]ehicle_node)|lib/(camera_perception_pkg/[i]mage_publisher_node|course_vla/[c]amera_node)' >/dev/null \
    || { echo "꺼짐"; exit 0; }
  sleep 0.5
done
echo "아직 남은 것:"; pgrep -af 'lib/(studio_pkg|data_collection_pkg|vla_pkg|camera_perception_pkg|serial_communication_pkg|course_vla)/[a-z_]*'
exit 1
