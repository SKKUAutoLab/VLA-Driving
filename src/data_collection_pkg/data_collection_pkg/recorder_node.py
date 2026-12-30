"""에피소드 기록기. 수집 GUI 가 /recorder/control 로 시작·저장·폐기를 지시한다.

저장 형식 (한 에피소드 = 폴더 하나)

    data/episodes/<YYYYmmdd_HHMMSS>_<tag>/
        meta.json        스키마, 출처(sim/real), 필드 이름, 주기
        frames/000000.jpg ...
        steps.jsonl      10 Hz 한 줄씩:
            {"i", "t", "image", "image_age",
             "state": [speed, yaw_rate, front_distance, goal_bearing, goal_dist, standstill_s],
             "goal": "rel:..." | "none",              ← /vla/goal 원문 (목표 출처 확인용)
             "action": [linear_x, angular_z],       ← 차량에 실제로 들어간 /cmd_vel
             "action_raw": [...],                   ← 조작자가 낸 /cmd_vel_raw
             "instruction": "Drive in lane 1 at fast speed.",
             "safety": "ok" | "watchdog" | ...,
             "pose": [x, y, yaw] | null}            ← 평가·화면 전용, 학습 입력 아님

학습 프레임 주기(10 Hz)로 바로 기록한다. 매 스텝은 그 순간의 최신 영상·상태·명령을 묶고,
영상이 MAX_IMAGE_AGE_S 보다 오래됐으면 그 스텝을 건너뛴다(건너뛴 수는 meta 에 남는다).
안전 노드가 막은 스텝도 지우지 않고 표시만 한다 — 변환할 때 버릴지 정한다.

제어 메시지 (std_msgs/String, JSON)
    {"cmd": "start", "tag": "team3"}   새 에피소드
    {"cmd": "save"}                     닫고 보관
    {"cmd": "discard"}                  닫고 삭제
"""

from concurrent.futures import ThreadPoolExecutor
import datetime
import json
import os
from pathlib import Path
import shutil

import cv2
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from common_pkg import commands as C
from data_collection_pkg import dataset
from common_pkg.ros_utils import image_to_bgr, yaw_of

SCHEMA = "course_vla/episode/1"


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class EpisodeRecorder(Node):
    def __init__(self):
        super().__init__("episode_recorder")
        self.root = Path(os.path.expanduser(self.declare_parameter(
            "data_dir", C.collection_data_dir("sim")).value))
        self.source = self.declare_parameter("source", "sim").value   # sim | real
        # 폴더는 수집 출처 기준, 과정은 meta 에 따로 보관 (변환이 상태 칸을 고른다).
        self.course = self.declare_parameter("course", "").value
        prof = C.course_profile(self.course)
        if prof:
            self.root = Path(C.collection_data_dir(self.source))
        elif self.source == "real":
            self.root = Path(C.real_data_dir(str(self.root)))
        self.vehicle, self.vehicle_t = None, 0.0      # 실차 노드 상태 (/vehicle/status)
        self.jpeg_quality = int(self.declare_parameter("jpeg_quality", 90).value)

        self.image = None          # (stamp_s, msg)
        self.odom = None
        self.front = C.LIDAR_MAX      # 11-21 라이다 제거: state 의 front_distance 칸은 늘 이 값 (학습 변환에서 0 으로 지움)
        self.cmd = Twist()
        self.cmd_raw = Twist()
        self.pose = None
        self.instruction = ""
        self.safety = "unknown"
        self.goal = None           # (bearing, dist, standoff, 받은 시각)
        self.standstill = 0.0

        self.episode = None        # 기록 중이면 dict
        self.writer = ThreadPoolExecutor(max_workers=2)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Image, C.TOPIC_IMAGE, self.on_image, qos_profile_sensor_data)
        self.create_subscription(Odometry, C.TOPIC_ODOM, lambda m: setattr(self, "odom", m), 10)
        self.create_subscription(Twist, C.TOPIC_CMD, lambda m: setattr(self, "cmd", m), 10)
        self.create_subscription(Twist, C.TOPIC_CMD_RAW, lambda m: setattr(self, "cmd_raw", m), 10)
        self.create_subscription(PoseStamped, C.TOPIC_EGO_POSE, self.on_pose, 10)
        self.create_subscription(String, C.TOPIC_INSTRUCTION, self.on_instruction, latched)
        self.create_subscription(String, C.TOPIC_SAFETY_STATUS, self.on_safety, 10)
        self.create_subscription(String, C.TOPIC_GOAL, self.on_goal, 10)
        self.create_subscription(String, C.TOPIC_RECORDER_CONTROL, self.on_control, 10)
        if self.source == "real":
            self.create_subscription(String, "/vehicle/status", self.on_vehicle, 10)
        self.pub_status = self.create_publisher(String, C.TOPIC_RECORDER_STATUS, latched)
        self.create_timer(1.0 / C.RECORD_HZ, self.tick)
        self.publish_status("idle")
        self.get_logger().info(f"recorder ready → {self.root}")

    # ------------------------------------------------------------ 입력
    def on_image(self, msg):
        self.image = (stamp_s(msg.header.stamp), msg)

    def on_pose(self, msg):
        p = msg.pose
        self.pose = [p.position.x, p.position.y, yaw_of(p.orientation)]

    def on_instruction(self, msg):
        self.instruction = msg.data

    def on_goal(self, msg):
        g = C.parse_goal(msg.data)
        self.goal = None if g is None else (*g, self.get_clock().now().nanoseconds * 1e-9)

    def current_goal(self, now):
        """GOAL_STALE_S 안에 받은 목표만 쓴다 (목표 노드가 죽었는데 옛 목표가 라벨에 남지 않게)."""
        if self.goal is None or now - self.goal[3] > C.GOAL_STALE_S:
            return None
        return self.goal[:3]

    def on_safety(self, msg):
        try:
            self.safety = json.loads(msg.data).get("reason", "unknown")
        except ValueError:
            self.safety = "unknown"

    def on_vehicle(self, msg):
        try:
            self.vehicle, self.vehicle_t = json.loads(msg.data), self.get_clock().now().nanoseconds * 1e-9
        except ValueError:
            self.vehicle = None

    def on_control(self, msg):
        try:
            req = json.loads(msg.data)
        except ValueError:
            self.get_logger().error(f"잘못된 제어 메시지: {msg.data!r}")
            return
        cmd = req.get("cmd")
        if cmd == "start":
            self.start(req.get("tag", ""), req.get("meta") or {}, req.get("mission", ""))
        elif cmd == "save":
            self.finish(keep=True)
        elif cmd == "discard":
            self.finish(keep=False)

    # ------------------------------------------------------------ 에피소드
    def start(self, tag, extra=None, mission=""):
        name_for_mission = dataset.mission_name(mission)
        if mission and not name_for_mission:
            self.publish_status("error", reason="사용할 수 없는 미션 폴더 이름입니다")
            return
        if self.course == "offline" and dataset.offline_task(extra or {}) == "object":
            point = (extra or {}).get("point") or {}
            objects = point.get("objects", [])
            if not point.get("target_model") or not any(o.get("model") == point["target_model"] for o in objects):
                self.publish_status("error", reason="물체 배치/목표 메타데이터가 없습니다")
                return
        if self.episode is not None:
            self.finish(keep=True)
        # 실차에는 오도메트리가 없다 (엔코더 없음, 11-05) → 실차는 카메라만 있으면 녹화한다 (속도 칸 0)
        if self.image is None or (self.odom is None and self.source != "real"):
            self.publish_status("error", reason="카메라/오도메트리 신호가 아직 없습니다")
            return
        if not self.instruction:
            self.publish_status("error", reason="문장(/vla/instruction)이 아직 없습니다")
            return
        name = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        if tag:
            name += "_" + "".join(ch if ch.isalnum() else "_" for ch in tag)
        root = dataset.mission_dir(self.root, name_for_mission) if name_for_mission else self.root
        path = root / name
        try:
            (path / "frames").mkdir(parents=True, exist_ok=False)
        except OSError as exc:
            self.publish_status("error", reason=f"녹화 폴더 생성 실패: {exc}")
            return
        meta = {
            "schema": SCHEMA, "source": self.source, "created": name,
            "record_hz": C.RECORD_HZ, "state_fields": list(C.STATE_FIELDS),
            "action_fields": list(C.ACTION_FIELDS),
            "speed_tiers": C.SPEED_TIERS,
            "course": self.course,
            **(extra or {}),          # 목표물 에피소드: 물체 종류·자리 (goto_objects.meta_for)
        }
        # 11-04 lst: 서 있다가 이어지는 에피소드는 실제 멈춰 있던 시간부터 센다 (추론 때 정책이 보는 값과 같게)
        self.standstill = float(meta.get("standstill0", 0.0))
        self.episode = {"path": path, "meta": meta, "steps": open(path / "steps.jsonl", "w"),
                        "i": 0, "skipped_stale": 0, "t0": None, "sentences": {}}
        self.publish_status("recording")
        self.get_logger().info(f"기록 시작: {path}")

    def finish(self, keep):
        ep = self.episode
        if ep is None:
            return
        self.episode = None
        ep["steps"].close()
        self.writer.shutdown(wait=True)                 # 남은 JPEG 를 다 쓴 뒤 닫는다
        self.writer = ThreadPoolExecutor(max_workers=2)
        if keep and ep["i"] > 0:
            ep["meta"].update(steps=ep["i"], skipped_stale=ep["skipped_stale"],
                              sentences=ep["sentences"])
            (ep["path"] / "meta.json").write_text(
                json.dumps(ep["meta"], ensure_ascii=False, indent=2))
            self.publish_status("saved", path=str(ep["path"]), steps=ep["i"])
            self.get_logger().info(f"저장: {ep['path']} ({ep['i']} steps)")
        else:
            shutil.rmtree(ep["path"], ignore_errors=True)
            self.publish_status("discarded")
            self.get_logger().info(f"폐기: {ep['path']}")

    # ------------------------------------------------------------ 10 Hz
    def tick(self):
        ep = self.episode
        if ep is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        t_img, img = self.image
        age = now - t_img
        if age > C.MAX_IMAGE_AGE_S or age < -0.05:
            ep["skipped_stale"] += 1
            return
        if ep["t0"] is None:
            ep["t0"] = now
        i = ep["i"]
        rel = f"frames/{i:06d}.jpg"
        self.writer.submit(self.write_jpeg, ep["path"] / rel, img)
        tw = self.odom.twist.twist if self.odom is not None else Twist()    # 실차: 측정 속도 없음 → 0
        if self.odom is not None:            # 실차는 속도를 몰라 멈춘 시간도 0 으로 둔다 (정책 노드와 같게)
            self.standstill = C.next_standstill(self.standstill, tw.linear.x, 1.0 / C.RECORD_HZ)
        goal = self.current_goal(now)
        gb, gd = C.goal_state(goal)
        row = {
            "i": i, "t": round(now - ep["t0"], 4), "image": rel, "image_age": round(age, 4),
            "state": [round(tw.linear.x, 4), round(tw.angular.z, 4), round(self.front, 3),
                      round(gb, 4), round(gd, 3), round(self.standstill, 2)],
            "goal": C.format_goal(*goal) if goal else "none",
            "action": [round(self.cmd.linear.x, 4), round(self.cmd.angular.z, 4)],
            "action_raw": [round(self.cmd_raw.linear.x, 4), round(self.cmd_raw.angular.z, 4)],
            "instruction": self.instruction,
            "safety": self.safety,
            "pose": [round(v, 4) for v in self.pose] if self.pose else None,
        }
        if self.source == "real":
            # 차가 실제로 받은 값. 시리얼이 끊긴 스텝은 명령이 실행되지 않았으므로 safety 로 표시 → 변환에서 빠진다
            veh = self.vehicle if self.vehicle and now - self.vehicle_t < 0.5 else {}
            row["vehicle"] = {k: veh.get(k) for k in ("steer", "left", "right", "reason", "car")}
            if row["safety"] == "ok" and veh.get("reason") != "ok":
                row["safety"] = "vehicle_" + str(veh.get("reason", "off"))
        ep["steps"].write(json.dumps(row) + "\n")
        ep["i"] += 1
        ep["sentences"][self.instruction] = ep["sentences"].get(self.instruction, 0) + 1
        if i % 10 == 0:
            self.publish_status("recording", steps=ep["i"], seconds=round(row["t"], 1),
                                skipped=ep["skipped_stale"])

    def write_jpeg(self, path, msg):
        try:
            cv2.imwrite(str(path), image_to_bgr(msg),
                        [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        except Exception as exc:          # 스레드 안의 예외는 조용히 사라지므로 로그로 남긴다
            self.get_logger().error(f"JPEG 저장 실패 {path}: {exc}")

    def publish_status(self, state, **extra):
        self.pub_status.publish(String(data=json.dumps({"state": state, **extra},
                                                       ensure_ascii=False)))


def main():
    rclpy.init()
    node = EpisodeRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finish(keep=True)     # Ctrl-C 로 꺼도 기록 중이던 것은 남긴다
        node.destroy_node()
        rclpy.try_shutdown()
