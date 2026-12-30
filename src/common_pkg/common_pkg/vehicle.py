"""실차 변환 · 시리얼 (ROS 와 무관한 부분, 단위 시험 가능).

차로 보내는 글: "s{조향 -7~7}l{왼쪽 PWM}r{오른쪽 PWM}\\n"  (SKKUAutoLab/ros2_autonomous_vehicle_book 과 같음, 조향 + = 오른쪽)

/cmd_vel 단위 = 시뮬과 같은 값 (v 1.5 = 보통, w 는 축거 2.86 m · 최대 조향 37° 기준)
  - 조향 단계 = atan(축거·w/v) / 37° × 7. 선배 시뮬 (VLA_Simulation simulation_sender_node) 의 ±7 ↔ ±0.6458 rad 를 거꾸로 한 것.
  - PWM = pwm_start + |v| × pwm_per_unit. 51 = 선배 시뮬의 255 ↔ 5 m/s.
  실차에는 엔코더가 없어 v 는 실제 m/s 가 아니라 '명령 속도' 다. 수집과 주행이 같은 변환을 쓰므로 모델은 이 값을 배운다.
"""

import glob
import json
import math
from pathlib import Path

from common_pkg import commands as C

STOP_V = 0.05            # 이보다 작으면 정지 (조향도 가운데)
TOPIC_STATUS = "/vehicle/status"
FLAGS = {1: "명령 끊김 정지", 2: "조향 고장 (안 움직임)", 4: "가변저항 값 범위 밖", 8: "PWM 안 되는 핀"}


def load_config(path=""):
    candidates = [Path(path).expanduser()] if path else [Path(__file__).resolve().parents[1] / "config" / "vehicle.json"]
    if not path:
        try:
            from ament_index_python.packages import get_package_share_directory
            candidates.append(Path(get_package_share_directory("common_pkg")) / "config" / "vehicle.json")
        except Exception:
            pass
    for p in candidates:
        if p.exists():
            return json.loads(p.read_text())
    raise FileNotFoundError(f"실차 설정이 없습니다: {candidates}")


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def steer_angle(v, w):
    """(v, w) → 앞바퀴 각 (rad, + = 왼쪽). 후진이면 부호가 저절로 맞는다."""
    if abs(v) < STOP_V:
        return 0.0
    return clamp(math.atan(C.VEHICLE_WHEEL_BASE * w / v), -C.VEHICLE_MAX_STEER, C.VEHICLE_MAX_STEER)


def speed_pwm(v, cfg):
    """v → -255~255 (연구실 교재 단위, + = 전진). 화면 표시와 차로 보내는 값이 같은 식을 쓴다."""
    if abs(v) < STOP_V:
        return 0
    pwm = cfg["pwm_start"] + abs(v) * cfg["pwm_per_unit"]
    pwm = int(round(min(pwm, cfg["pwm_max"], 255)))
    return -pwm if v < 0 else pwm


def to_serial(v, w, cfg, *, stationary_steer_angle=0.0, steer_trim_angle=0.0):
    """(v, w) → (조향 단계, 왼쪽 PWM, 오른쪽 PWM)."""
    if not all(map(math.isfinite, (v, w, stationary_steer_angle, steer_trim_angle))):
        return 0, 0, 0
    if abs(v) < STOP_V:
        if v != 0.0 or w != 0.0:
            return 0, 0, 0
        return steering_step(stationary_steer_angle, cfg), 0, 0
    step = steering_step(steer_angle(v, w) + steer_trim_angle, cfg)
    pwm = speed_pwm(v, cfg)
    return step, pwm * int(cfg["left_sign"]), pwm * int(cfg["right_sign"])


def steering_step(angle, cfg):
    limit = int(cfg["steer_steps"])
    angle = clamp(angle, -C.VEHICLE_MAX_STEER, C.VEHICLE_MAX_STEER)
    step = int(round(cfg["steer_sign"] * angle / C.VEHICLE_MAX_STEER * limit))
    return clamp(step, -limit, limit)


def frame(steer, left, right):
    """교재 protocol_convert_func_lib.convert_serial_message 와 같음."""
    return f"s{int(steer)}l{int(left)}r{int(right)}\n"


def parse_telemetry(line):
    """'P512 M-2 A-2 L0 R0 F1' → dict (우리 driving.ino 만 보낸다). 아니면 None."""
    try:
        d = {tok[0]: int(tok[1:]) for tok in line.split()}
        return {"pot": d["P"], "steer_now": d["M"], "steer_target": d["A"],
                "left": d["L"], "right": d["R"], "flags": d["F"]}
    except (ValueError, KeyError, IndexError):
        return None


def flag_text(flags):
    return ", ".join(t for bit, t in FLAGS.items() if flags & bit)


def find_port(port="auto"):
    """auto = 아두이노로 보이는 포트 하나. 없거나 여럿이면 RuntimeError."""
    if port != "auto":
        return port
    ports = sorted(glob.glob("/dev/ttyACM*")) or sorted(glob.glob("/dev/ttyUSB*"))
    if len(ports) == 1:
        return ports[0]
    if not ports:
        raise RuntimeError("아두이노 포트가 없습니다 (USB 케이블 확인)")
    raise RuntimeError(f"포트가 여럿입니다: {', '.join(ports)} → --port 로 고르세요")


def open_serial(port, baud):
    """열기. 다른 프로그램이 쓰는 중이거나 권한이 없으면 이유를 담은 RuntimeError."""
    import serial
    try:
        return serial.Serial(port, int(baud), timeout=0, write_timeout=0.2, exclusive=True)
    except serial.SerialException as e:
        text = str(e)
        if "Permission" in text:
            text = f"{port} 권한 없음 → sudo usermod -aG dialout $USER 뒤 다시 로그인"
        elif "lock" in text or "Resource temporarily" in text:
            text = f"{port} 를 다른 프로그램이 쓰는 중입니다"
        raise RuntimeError(text) from e


def list_cameras():
    """[(번호, 이름)] — 노트북 내장 카메라와 USB 카메라를 이름으로 구별한다."""
    out = []
    for p in sorted(glob.glob("/sys/class/video4linux/video*"), key=lambda s: int(s.rsplit("video", 1)[1])):
        if (Path(p) / "index").exists() and (Path(p) / "index").read_text().strip() != "0":
            continue                                     # 같은 카메라의 메타데이터 장치
        out.append((int(p.rsplit("video", 1)[1]), (Path(p) / "name").read_text().strip()))
    return out
