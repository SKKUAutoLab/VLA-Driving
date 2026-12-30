"""시뮬 전용 도구: 차량을 출발 위치로 되돌린다. 실제 차량 모드에서는 쓰지 않는다."""

import json
import math
import os
import re
from pathlib import Path
import shutil
import subprocess

# 출발선 0.2 m 뒤, 트랙 진행 방향(-x). 모델 원점 기준이며 코끝은 2.4 m 앞.
# y 는 track_lanes.json 의 각 차선 정중앙 (x = 3.7 지점).
START_POSES = {
    1: (3.7, 21.311, -1.570740),   # 11-06 새 트랙: 코끝이 T1 선 약 0.5 m 앞 (sant-vla gz_reset 과 같은 x)
    2: (3.7, 24.593, -1.570740),
}


def gz_bin():
    return shutil.which("gz") or "gz"


def model_pose(name):
    """Return Gazebo's model position and yaw, or None if it cannot be read."""
    try:
        result = subprocess.run([gz_bin(), "model", "-m", name, "-p"],
                                capture_output=True, text=True, timeout=5, check=True)
        pose_lines = result.stdout.partition("Pose [ XYZ (m) ] [ RPY (rad) ]:")[2]
        position, rotation = re.findall(r"\[([^\]\n]+)\]", pose_lines)[:2]
        x, y, z = map(float, position.split())
        _, _, yaw = map(float, rotation.split())
        return x, y, z, yaw
    except (OSError, subprocess.SubprocessError, ValueError):
        return None


def set_ego_pose(x, y, yaw, model="ego_vehicle", timeout_ms=2000):
    """gz set_pose 서비스로 순간이동. 성공하면 True.

    주의: 순간이동 직전에 /cmd_vel_raw 를 0 으로 만들어야 한다 — 안 그러면 이동 직후
    남아 있던 속도로 튀어 나간다. GUI 가 정지 상태로 바꾼 뒤 이 함수를 부른다.
    """
    qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
    req = (f'name: "{model}", position: {{x: {x}, y: {y}, z: 0.0127}}, '
           f'orientation: {{x: 0, y: 0, z: {qz}, w: {qw}}}')
    # gz 서비스 응답이 가끔 돌아오지 않는다 (sim.log "error sending response: Host unreachable", 10-15 평가 중단)
    # → 몇 번 다시 보낸다. 같은 자세를 다시 보내는 것이라 두 번 적용돼도 문제없다.
    for _ in range(4):
        try:
            out = subprocess.run(
                [gz_bin(), "service", "-s", "/world/default/set_pose",
                 "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                 "--timeout", str(max(timeout_ms, 4000)), "--req", req],
                capture_output=True, text=True, timeout=max(timeout_ms, 4000) / 1000.0 + 3.0)
        except subprocess.TimeoutExpired:
            continue
        if "data: true" in out.stdout:
            return True
    return False


def reset_to_start(lane=2):
    return set_ego_pose(*START_POSES[lane])


def load_track_lanes():
    """평가·화면용 차선 중심선 {"lane1": [[x, y], ...], "lane2": [...]}."""
    candidates = [Path(__file__).resolve().parents[1] / "config" / "track_lanes.json"]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(Path(get_package_share_directory("simulation_pkg")) / "config" / "track_lanes.json")
    except Exception:
        pass
    for path in candidates:
        if path.exists():
            data = json.loads(path.read_text())
            return {k: data[k] for k in ("lane1", "lane2")}
    return None


def nearest_lane(lanes, x, y):
    """(차선 번호, 그 차선 중심선까지 거리). 차선변경 성공 판정에 쓴다."""
    best = None
    for name, pts in lanes.items():
        d = min(math.hypot(px - x, py - y) for px, py in pts)
        if best is None or d < best[1]:
            best = (int(name[-1]), d)
    return best
