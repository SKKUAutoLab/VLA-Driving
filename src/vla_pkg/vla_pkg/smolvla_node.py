"""SmolVLA ROS 2 노드: 영상·지시문으로 로컬 추론 (CUDA GPU, 없으면 CPU) 및 주행 명령 생성.

추론은 별도 스레드에서 실행한다. 문장/모드 변경 시 이전 행동을 버리고,
행동 큐가 비면 감속 정지한다. 최종 안전 제어는 safety_node가 담당한다.
"""
import json
import math
import os
import sys
from pathlib import Path
import threading
import time

import cv2
import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float64, String
from geometry_msgs.msg import Twist

from vla_pkg import chat_command
from vla_pkg.smolvla_inference import SmolVLAInference
from common_pkg import commands as C
from common_pkg.drive_logic import approach, limit_rate
from common_pkg.ros_utils import image_to_bgr

# sant-vla smolvla_demo.sh · vla_bridge_node 의 값 (--online 의 v6 전용)
SE2_BASE_LOOKAHEAD, SE2_LOOKAHEAD_GAIN, SE2_MAX_LOOKAHEAD, SE2_NEAR_ARC = 1.2, 0.5, 3.0, 0.9
SE2_BOOST_LO, SE2_BOOST_HI, SE2_BRAKE_DECEL = 0.05, 0.10, 0.8
SE2_MAX_CURVATURE = math.tan(0.6) / 2.86
SIM_MAX_STEER = math.radians(16.0)
SIM_STEER_RATE = math.radians(45.0)
SIM_STEER_FILTER_GAIN = 0.35
SIM_STEER_DEADBAND = math.radians(3.0)


class PolicyNode(Node):
    def __init__(self):
        super().__init__("vla_policy")
        model = self.declare_parameter("checkpoint", os.environ.get("COURSE_MODEL", ""),
                                       ParameterDescriptor(read_only=True)).value
        probe = self.declare_parameter("probe", "", ParameterDescriptor(read_only=True)).value
        if not model:
            raise ValueError("학습한 모델을 지정하세요: --ros-args -p checkpoint:=data/models/<모델>")
        self.get_logger().info(f"SmolVLA 모델 로드 중: {model}")
        self.inference = SmolVLAInference(model, probe_path=probe)
        self.checkpoint = str(self.inference.checkpoint)
        self._worker = None
        self.timeout_ms = int(self.declare_parameter("timeout_ms", 3000).value)
        # 10-16 lg1: 정지 게이트를 끌 수 있게 (C 시험 = 게이트 없이 정책 스스로 서는가). 실행 중 ros2 param set 으로 바꿀 수 있다
        self.declare_parameter("stop_gate", True)
        # 10-18 lg1 진단 (가): 묶음은 요청한 순간 기준인데 받는 데 시간이 걸린다 → 그 사이 지난 스텝만큼 앞을 건너뛰고 실행.
        #   기본 끔 (지금까지의 평가와 같게). 실행 중 ros2 param set /vla_policy skip_latency true
        self.declare_parameter("skip_latency", False)
        self.refill_at = int(self.declare_parameter("refill_at", 5).value)
        self.execute_steps = int(self.declare_parameter("execute_steps", 10).value)
        # 11-06 --online: sant-vla v6 는 (dx, dy, dyaw) 0.1 s 변위 · 상태 [speed, yaw_rate, 0]. 기본 "vw" 는 지금까지와 같다
        self.action_format = self.declare_parameter("action_format", "vw").value
        # 11-13 상태 입력 비교: yaw_rate 칸에 앞바퀴 조향각 (/front_steer_cmd) 을 넣는다 (convert --steer-in-yaw 로 학습한 모델만)
        self.state_steer = bool(self.declare_parameter("state_steer", False).value)
        self.steer = 0.0
        self.smooth_sim_steering = self.declare_parameter("smooth_sim_steering", False).value
        self.sim_steer_angle = 0.0
        # 11-06: v6 묶음의 앞 1 s 는 거의 안 꺾고 뒤로 갈수록 꺾는다 (같은 굽은 길에서 앞 10 줄 0.01~0.03 rad/s, 30 줄 약 0.1).
        #   앞만 되풀이 실행하면 직진만 한다 → sant-vla 데모 브리지와 같게: 경로 전체로 곡률을 읽고 0.6 s 마다 새 묶음을 섞는다
        self.declare_parameter("se2_max_speed", 2.25)                                     # v6 차선 무접촉 기록 (sant-vla 20260807_1517). 실행 중 바꾼다
        self.se2_refill = int(self.declare_parameter("se2_refill", 24).value)             # refill_at 0.8 × 30 줄
        self.se2_overlap = int(self.declare_parameter("se2_overlap", 5).value)            # splice_overlap
        self.se2_speed_window = int(self.declare_parameter("se2_speed_window", 15).value)   # 속도를 평균할 앞 줄 수 (15 = 1.5 s)
        self.se2_alat = float(self.declare_parameter("se2_alat", 0.6).value)              # curv_slow_alat. 0 이하 = 곡선 속도 상한 끔 (11-06 사용자 확인용)
        self.se2_curve_drop = float(self.declare_parameter("se2_curve_drop", 0.0).value)   # 11-06 사용자: 곡선에서 줄이는 속도의 최댓값 (m/s). 0 이하 = 제한 없음 (alat 상한 그대로)
        self.se2_boost = float(self.declare_parameter("se2_boost", 1.1).value)            # v6 차선 무접촉 기록의 부스트
        # 차선변경 중 속도 배율. 11-06 진단: 브리지의 0.5 를 옮겼더니 2→1 이 8 초 동안 옆으로 안 움직여 콘 앞까지 갔다 (1.0 이면 앞 약 9 m 부터 움직임, 4/4)
        self.declare_parameter("se2_change_factor", 1.0)
        self.se2_change_s = float(self.declare_parameter("se2_change_s", 8.0).value)      # lane_change_max_s (좌표가 없어 시간으로만 푼다)
        self.se2_change_t = None

        # 실차: 엔코더가 없어 /odom 이 없다 → 속도 · 회전 · 멈춘 시간 칸을 0 으로 보낸다 (실차 녹화와 같게). 영상이 끊기면 부르지 않는다
        self.no_odom = bool(self.declare_parameter("no_odom", False).value)
        path_offset = float(self.declare_parameter("se2_path_left_offset_m", 0.0).value)
        self.se2_path_left_offset_m = path_offset if self.no_odom else 0.0
        self.image_t = 0.0
        self.image = None
        self.odom = None
        self.front = C.LIDAR_MAX      # 11-21 라이다 제거: state 의 front_distance 칸은 늘 이 값 (학습 변환에서 0 으로 지움)
        self.instruction = ""
        self.forward_object_goal = False
        self.mode = "manual"
        self.queue = []
        self.queue_task = None
        self.pending = False
        self.generation = 0        # 문장·모드가 바뀌면 증가 → 늦게 온 응답은 버린다
        self.v = 0.0
        self.goal = None           # (bearing, dist, standoff, 받은 시각)
        self.goal_text = "none"
        self.hold = False          # 정지 게이트
        self.standstill = 0.0
        self.stats = {"latency_ms": None, "underruns": 0, "requests": 0, "errors": 0,
                      "last_error": ""}
        self.lock = threading.Lock()

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Image, C.TOPIC_IMAGE, self.on_image,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, C.TOPIC_ODOM, lambda m: setattr(self, "odom", m), 10)
        if self.state_steer:
            self.create_subscription(Float64, "/front_steer_cmd", lambda m: setattr(self, "steer", float(m.data)), 10)
        self.create_subscription(String, C.TOPIC_INSTRUCTION, self.on_instruction, latched)
        self.create_subscription(String, C.TOPIC_DRIVE_MODE, self.on_mode, latched)
        self.create_subscription(String, C.TOPIC_GOAL, self.on_goal, 10)
        self.pub_cmd = self.create_publisher(Twist, C.TOPIC_CMD_RAW, 10)
        self.pub_status = self.create_publisher(String, "/policy/status", 10)
        # 11-10 채팅 "뭐가 보여?": 주행 중이 아니어도 한 번 추론해 판독기 값만 받는다 (행동은 버림). 결과는 /policy/status 의 probe
        self.create_subscription(String, "/policy/look", self.on_look, 10)
        self.create_timer(1.0 / C.RECORD_HZ, self.tick)
        self.add_on_set_parameters_callback(self._on_params)
        self.get_logger().info(f"SmolVLA 준비 완료: {self.checkpoint}")

    def _on_params(self, params):
        """행동 형식 변경 시 이전 행동을 폐기한다."""
        for p in params:
            if p.name == "action_format" and p.value != self.action_format:      # 11-06 v6 (se2) ↔ p2 (vw). 옛 형식 줄이 남지 않게 큐를 비운다
                self.action_format = str(p.value)
                self.flush()
            elif p.name == "se2_alat":                                             # 11-06 S 자 시험: 재시작 없이 곡선 감속을 바꾼다
                self.se2_alat = float(p.value)
            elif p.name == "se2_curve_drop":
                self.se2_curve_drop = float(p.value)
        return SetParametersResult(successful=True)

    # -------------------------------------------------------- 입력
    def on_image(self, msg):
        self.image, self.image_t = msg, time.monotonic()

    def can_request(self):
        if self.no_odom:
            return self.image is not None and time.monotonic() - self.image_t < 0.5
        return self.image is not None and self.odom is not None

    def on_goal(self, msg):
        g = C.parse_goal(msg.data)
        if g is None:                      # 도착 뒤 목표 노드가 "none" 을 내도 선 채로 있는다
            self.goal = None
            self.goal_text = "none"
            return
        if self.goal is None:
            self.hold = False              # 새 목표
        self.goal = (*g, self.now())
        self.goal_text = msg.data
        # 게이트는 받는 즉시 건다: 목표 노드는 도착하면 "standoff 안 목표" 바로 뒤에 "none" 을 내므로,
        # 10 Hz tick 에서만 보면 그 사이에 목표가 지워져 게이트가 안 걸린다 (10-15 p1 첫 평가 P1)
        if g[1] < g[2] + 0.005 and not self.hold and self.gate_on():      # 메시지 반올림(소수 셋째 자리) 여유
            self.hold = True
            self.flush()

    def gate_on(self):
        return bool(self.get_parameter("stop_gate").value)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def current_goal(self):
        if self.goal is None or self.now() - self.goal[3] > C.GOAL_STALE_S:
            return None
        return self.goal[:3]

    def on_instruction(self, msg):
        if msg.data != self.instruction:
            if self.action_format == "se2" and self.instruction and self.odom is not None and self.odom.twist.twist.linear.x > 0.5:
                self.se2_change_t = time.monotonic()      # 달리다가 문장이 바뀜 = 차선변경: 천천히
            self.instruction = msg.data
            intent = chat_command.parse(self.instruction)
            self.forward_object_goal = bool(intent and intent.act == "goto")
            self.hold = False
            self.flush()

    def on_mode(self, msg):
        if msg.data != self.mode:
            self.mode = msg.data
            self.hold = False
            self.flush()
            self.v = self.odom.twist.twist.linear.x if self.odom else 0.0
            self.sim_steer_angle = 0.0

    def flush(self):
        with self.lock:
            self.queue = []
            self.generation += 1

    # -------------------------------------------------------- 10 Hz
    def tick(self):
        if self.odom is not None:
            self.standstill = C.next_standstill(self.standstill, self.odom.twist.twist.linear.x,
                                                1.0 / C.RECORD_HZ)
        goal = self.current_goal()
        if goal is not None and goal[1] < goal[2] + 0.005 and not self.hold and self.gate_on():
            self.hold = True
            self.flush()
        if self.mode != "vla":
            self.publish_status()
            return
        with self.lock:
            refill = self.se2_refill if self.action_format == "se2" else self.get_parameter("refill_at").value   # 10-18: 실행 중 바꿀 수 있게
            need = len(self.queue) <= refill and not self.pending
            action = self.queue.pop(0) if self.queue else None
            if action is not None and self.action_format == "se2":
                action = self.se2_command(action, list(self.queue))
        if not self.hold and need and self.can_request() and self.instruction:
            self.request()
        if self.hold:                                   # 정지 게이트: 정책을 부르지 않고 선다
            v, w = limit_rate(self.v, 0.0, 1.0 / C.RECORD_HZ), 0.0
        elif action is None:
            self.stats["underruns"] += 1
            v, w = limit_rate(self.v, 0.0, 1.0 / C.RECORD_HZ), 0.0   # 큐가 비면 감속
        else:
            requested_speed, w = action[:2]
            if self.smooth_sim_steering and self.forward_object_goal:
                if requested_speed < 0.0:
                    requested_speed = w = 0.0
                v = limit_rate(max(0.0, self.v), requested_speed, 1.0 / C.RECORD_HZ)
            else:
                v = limit_rate(self.v, requested_speed, 1.0 / C.RECORD_HZ)
        if self.smooth_sim_steering and self.action_format == "vw":
            min_speed = 0.0 if self.forward_object_goal else -C.SIM_MAX_SPEED
            v = max(min_speed, min(C.SIM_MAX_SPEED, v))
            if self.hold or action is None or abs(v) < 0.05:
                self.sim_steer_angle = w = 0.0
            else:
                # Rate-limit the equivalent front-wheel angle, then restore yaw rate.
                # Preserve the requested curvature when the speed cap is active.
                requested_speed = action[0]
                steering_speed = requested_speed if abs(requested_speed) > C.SIM_MAX_SPEED and requested_speed * v > 0 else v
                target = math.atan(C.VEHICLE_WHEEL_BASE * w / steering_speed)
                target = max(-SIM_MAX_STEER, min(SIM_MAX_STEER, target))
                if abs(target) < SIM_STEER_DEADBAND:
                    target = 0.0
                # Attenuate short alternating corrections without slowing sustained turns.
                target = self.sim_steer_angle + SIM_STEER_FILTER_GAIN * (target - self.sim_steer_angle)
                self.sim_steer_angle = approach(self.sim_steer_angle, target,
                                               SIM_STEER_RATE, SIM_STEER_RATE, 1.0 / C.RECORD_HZ)
                w = v * math.tan(self.sim_steer_angle) / C.VEHICLE_WHEEL_BASE
        self.v = v
        self.last_cmd = (round(float(v), 3), round(float(w), 3))      # 11-24: 대화 답이 VLA 행동을 말하도록 상태에 싣는다
        out = Twist()
        out.linear.x = float(v)
        out.angular.z = float(w)
        self.pub_cmd.publish(out)
        self.publish_status()

    def se2_command(self, a, rest):
        """(dx, dy, dyaw) 줄 + 남은 경로 → (v, w). sant-vla vla_bridge_node 의 track_mode=preview 를 옮긴 것 (xtrack 은 좌표가 필요해 뺐다)."""
        dt = 1.0 / C.RECORD_HZ
        # 11-06: 줄별 속도를 쓰면 0.7 s 마다 새 묶음의 느린 앞부분으로 속도가 툭 떨어진다 (1.46 Hz, 사용자: 툭툭 당겨짐) → 앞 경로 평균
        window = ([a] + rest)[:self.se2_speed_window]
        v_raw = sum(float(r[0]) for r in window) / len(window) / dt
        lim = self.get_parameter("se2_max_speed").value
        v = max(-lim, min(lim, v_raw))
        if self.se2_change_t is not None:
            if time.monotonic() - self.se2_change_t < self.se2_change_s:
                v *= self.get_parameter("se2_change_factor").value
            else:
                self.se2_change_t = None
        path = [a] + rest
        lookahead = min(SE2_MAX_LOOKAHEAD, SE2_BASE_LOOKAHEAD + SE2_LOOKAHEAD_GAIN * abs(v))
        arc = yaw = 0.0
        x = y = 0.0
        offset = self.se2_path_left_offset_m if v > 0.0 else 0.0
        near_arc = near_yaw = None
        for dx, dy, dyaw in path:
            if offset:
                c, s = math.cos(yaw), math.sin(yaw)
                x += c * dx - s * dy
                y += s * dx + c * dy
            arc += math.hypot(dx, dy)
            yaw += dyaw
            if near_arc is None and arc >= SE2_NEAR_ARC:
                near_arc, near_yaw = arc, yaw
            if arc >= lookahead:
                break
        if arc < 0.5 * SE2_BASE_LOOKAHEAD:                # 거의 안 움직임: 그대로
            return [v, float(a[2]) / dt]
        k = yaw / arc
        if near_arc:
            k_near = near_yaw / near_arc
            if k_near * k < 0.0 or abs(k_near) > abs(k):   # 가까운 쪽이 반대거나 더 급하면 가까운 쪽
                k = k_near
        t = min(1.0, max(0.0, (abs(k) - SE2_BOOST_LO) / (SE2_BOOST_HI - SE2_BOOST_LO)))
        k *= 1.0 + (self.se2_boost - 1.0) * t
        if offset:
            # Shift the preview point along the predicted path's left normal.
            shifted_x = x - offset * math.sin(yaw)
            shifted_y = y + offset * math.cos(yaw)
            distance_sq = x * x + y * y
            shifted_distance_sq = shifted_x * shifted_x + shifted_y * shifted_y
            if min(distance_sq, shifted_distance_sq) > 1e-4:
                # Keep the original follower and add only the preview curvature change.
                k += 2.0 * shifted_y / shifted_distance_sq - 2.0 * y / distance_sq
        k = max(-SE2_MAX_CURVATURE, min(SE2_MAX_CURVATURE, k))
        if self.se2_alat > 0.0:
            cap = self.se2_speed_cap(path)
            if cap is None and abs(k) > 1e-4:
                cap = math.sqrt(self.se2_alat / abs(k))
            if cap is not None and abs(v) > cap:
                if self.se2_curve_drop > 0.0:
                    cap = max(cap, abs(v) - self.se2_curve_drop)
                v = math.copysign(cap, v)
        return [v, k * v]

    def se2_speed_cap(self, path):
        """앞 경로의 곡률로 굽이 전에 미리 줄이는 속도 상한 (브리지 _speed_cap_ahead)."""
        if len(path) < 3:
            return None
        s, cap = 0.0, None
        for (dx, dy, dyaw), (dx2, dy2, dyaw2) in zip(path, path[1:]):
            ds = math.hypot(dx, dy)
            seg = ds + math.hypot(dx2, dy2)
            s += ds
            if seg < 1e-3:
                continue
            k = abs(dyaw + dyaw2) / seg
            if k < 1e-4:
                continue
            now = math.sqrt(self.se2_alat / k + 2.0 * SE2_BRAKE_DECEL * max(0.0, s - ds))
            cap = now if cap is None else min(cap, now)
        return cap

    def se2_splice(self, chunk):
        """새 묶음을 남은 큐 앞부분에 섞어 넣는다 (lock 안에서 부른다, 브리지 ActionQueue.splice)."""
        n = min(self.se2_overlap, len(self.queue), len(chunk))
        for i in range(n):
            w = (i + 1) / (n + 1)
            chunk[i] = [(1.0 - w) * o + w * c for o, c in zip(self.queue[i], chunk[i])]
        self.queue = chunk

    def on_look(self, msg):
        self.look_task = msg.data if msg.data != "look" else ""     # 주행 전이면 GUI 문장 칸의 문장으로 추론
        if not self.can_request():
            return
        with self.lock:
            busy = self.pending
        if not busy:
            self.request(look=True)

    def request(self, look=False):
        tw = self.odom.twist.twist if self.odom is not None else Twist()
        if self.action_format == "se2":
            state = [float(tw.linear.x), float(tw.angular.z), 0.0]
        else:
            state = [float(tw.linear.x), float(tw.angular.z), float(self.front),
                     *C.goal_state(self.current_goal()), float(self.standstill)]
            if self.state_steer:
                state[1] = float(self.steer)
        self.stats["state"] = [round(x, 3) for x in state]      # 11-06: 실제로 보낸 입력 (감시 주행 비교)
        ok, jpeg = cv2.imencode(".jpg", image_to_bgr(self.image), [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            return
        with self.lock:
            self.pending = True
            gen = -1 if look else self.generation          # look: 행동은 어느 세대와도 안 맞아 버려진다
        task = self.instruction or (getattr(self, "look_task", "") if look else "")
        payload = {"jpeg": jpeg.tobytes(), "state": state, "task": C.normalize_instruction(task), "seed": 0}
        self._worker = threading.Thread(target=self._call, args=(payload, gen), daemon=True)
        self._worker.start()

    def _call(self, payload, gen):
        t0 = time.monotonic()
        try:
            chunk, probe = self.inference.predict(payload["jpeg"], payload["state"], payload["task"], payload["seed"])
            lat = time.monotonic() - t0
            if lat * 1000 > self.timeout_ms:
                raise TimeoutError(f"추론 시간 초과: {lat:.2f}초")
            if probe is not None:
                self.stats["probe"] = {**probe, "wall": time.time()}
            skip = int(round(lat * C.RECORD_HZ)) if self.get_parameter("skip_latency").value else 0
            se2 = self.action_format == "se2"
            actions = [list(map(float, a[:3])) for a in chunk][skip:] if se2 else \
                [list(map(float, a[:2])) for a in chunk][skip: skip + self.execute_steps]
            self.stats["latency_ms"] = round(lat * 1000.0, 1)
            self.stats["skipped"] = skip
            self.stats["requests"] += 1
            self.stats["last_error"] = ""
            with self.lock:
                if gen == self.generation:     # 그 사이 문장/모드가 바뀌었으면 버린다
                    if se2:
                        self.se2_splice(actions)
                    else:
                        self.queue = actions
        except Exception as exc:              # 모델 추론 오류 · 타임아웃 · 형식 오류
            self.stats["errors"] += 1
            self.stats["last_error"] = f"{type(exc).__name__}: {exc}"[:160]
        finally:
            with self.lock:
                self.pending = False

    def publish_status(self):
        with self.lock:
            q = len(self.queue)
        self.pub_status.publish(String(data=json.dumps(
            {"mode": self.mode, "queue": q, "checkpoint": self.checkpoint,
             "goal": self.goal_text if self.current_goal() else "none", "hold": self.hold,
             "instruction": self.instruction, "cmd": getattr(self, "last_cmd", None), **self.stats}, ensure_ascii=False)))


def main():
    # ROS/GUI는 시스템 Python, SmolVLA 노드만 모델용 가상환경에서 실행한다.
    python = Path(os.environ.get("COURSE_POLICY_PYTHON", C.workspace_dir() / ".venv-policy/bin/python")).absolute()
    if Path(sys.prefix).resolve() != python.parent.parent.resolve():
        if not python.is_file():
            raise SystemExit("SmolVLA 실행 환경이 없습니다. ./install.sh --policy-only 를 실행하세요.")
        os.execv(str(python), [str(python), *sys.argv])
    rclpy.init()
    node = None
    from rclpy.executors import ExternalShutdownException
    try:
        node = PolicyNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.pub_cmd.publish(Twist())
            if node._worker is not None:
                node._worker.join(timeout=3.0)
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
