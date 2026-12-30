"""실차 VLA 주행 자동 기록 (분석용, 학습 데이터 아님).   python3 -m data_collection_pkg.drive_log_node

/drive/mode 가 vla 인 동안만 10 Hz 로 저장한다. 주행 한 번 = 폴더 하나.

    data/drive_logs/<YYYYmmdd>/<HHMMSS>_<모델>/
        meta.json        모델, 속도 배율, 조향 보정, 문장별 스텝 수, 차량 오류 수, 끝난 이유
        frames/000000.jpg ...
        steps.jsonl      수집 에피소드와 같은 이름의 칸 + "policy" (추론 상태)
            image        새 영상이 없으면 null (카메라가 끊긴 순간도 줄은 남긴다)
            action_raw   모델이 낸 명령 (/cmd_vel_raw)     action  안전 노드를 지난 명령 (/cmd_vel)
            vehicle      아두이노로 보낸 조향 단계 · PWM 과 차가 알려 온 값 (pot, steer_now, flags)

토픽을 듣기만 한다. 디스크가 부족하거나 저장에 실패하면 기록만 멈추고 주행은 그대로 둔다. 옛 기록을 지우지 않는다.
"""

import datetime
import json
from pathlib import Path
import queue
import shutil
import threading

import cv2
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import Image
from std_msgs.msg import String

from common_pkg import commands as C
from common_pkg import vehicle as V
from common_pkg.ros_utils import image_to_bgr

SCHEMA = "course_vla/drive_log/1"
MIN_FREE_GB = 20.0
QUEUE_MAX = 50                 # 저장이 5 초 넘게 밀리면 새 스텝을 버린다 (메모리가 계속 늘지 않게)
FRESH_S = 0.5
POLICY_KEYS = ("queue", "latency_ms", "skipped", "underruns", "requests", "errors", "last_error", "hold")


class DriveLogNode(Node):
    def __init__(self):
        super().__init__("drive_log")
        self.root = Path(self.declare_parameter("log_dir", str(C.DATA_DIR / "drive_logs")).value).expanduser()
        self.min_free_gb = float(self.declare_parameter("min_free_gb", MIN_FREE_GB).value)
        number = ParameterDescriptor(dynamic_typing=True)       # 1 과 1.0 을 모두 받는다
        self.info = {"model": self.declare_parameter("checkpoint", "").value,
                     "policy_speed_scale": float(self.declare_parameter("policy_speed_scale", 1.0, number).value),
                     "policy_steer_trim_deg": float(self.declare_parameter("policy_steer_trim_deg", 0.0, number).value)}
        self.mode, self.instruction = "manual", ""
        self.image = None                        # (받은 시각, msg)
        self.cmd = self.cmd_raw = None           # (받은 시각, [v, w])
        self.latest = {}                         # safety · vehicle · policy → (받은 시각, dict)
        self.log = None                          # 기록 중인 주행 (저장 스레드와 함께 쓰는 dict)
        self.jobs = queue.Queue()
        self.writer = threading.Thread(target=self.write_loop, daemon=True)
        self.writer.start()

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Image, C.TOPIC_IMAGE, lambda m: setattr(self, "image", (self.now(), m)),
                                 qos_profile_sensor_data)
        self.create_subscription(Twist, C.TOPIC_CMD, lambda m: self.on_twist("cmd", m), 10)
        self.create_subscription(Twist, C.TOPIC_CMD_RAW, lambda m: self.on_twist("cmd_raw", m), 10)
        self.create_subscription(String, C.TOPIC_INSTRUCTION, lambda m: setattr(self, "instruction", m.data), latched)
        self.create_subscription(String, C.TOPIC_DRIVE_MODE, self.on_mode, latched)
        for name, topic in (("safety", C.TOPIC_SAFETY_STATUS), ("vehicle", V.TOPIC_STATUS), ("policy", "/policy/status")):
            self.create_subscription(String, topic, lambda m, name=name: self.on_json(name, m), 10)
        self.create_timer(1.0 / C.RECORD_HZ, self.tick)
        self.get_logger().info(f"실차 VLA 주행 자동 기록 준비 → {self.root}")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------ 입력
    def on_twist(self, name, msg):
        setattr(self, name, (self.now(), [round(msg.linear.x, 4), round(msg.angular.z, 4)]))

    def on_json(self, name, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, dict):
            self.latest[name] = (self.now(), data)

    def on_mode(self, msg):
        if msg.data == self.mode:
            return
        self.mode = msg.data
        if self.mode == "vla":
            self.start()
        else:
            self.finish(f"mode_{self.mode}")

    # ------------------------------------------------------------ 주행 한 번
    def free_gb(self):
        folder = self.root
        while not folder.exists():
            folder = folder.parent
        return shutil.disk_usage(folder).free / 1e9

    def start(self):
        try:
            free = self.free_gb()
            if free < self.min_free_gb:
                self.get_logger().warn(f"주행 기록 안 함: 남은 공간 {free:.0f} GB < {self.min_free_gb:.0f} GB")
                return
            t = datetime.datetime.now()
            model = Path(self.info["model"]).name or "model"
            base = self.root / t.strftime("%Y%m%d") / f"{t:%H%M%S}_{model}"
            path, n = base, 2
            while path.exists():
                path, n = base.with_name(f"{base.name}_{n}"), n + 1
            (path / "frames").mkdir(parents=True)
            meta = {"schema": SCHEMA, "source": "real", "created": t.isoformat(timespec="milliseconds"),
                    "record_hz": C.RECORD_HZ, "action_fields": list(C.ACTION_FIELDS), **self.info}
            log = {"path": path, "meta": meta, "steps": open(path / "steps.jsonl", "w", encoding="utf-8"),
                   "failed": False, "i": 0, "t0": self.now(), "last_image": None, "dropped": 0,
                   "no_image": 0, "sentences": {}, "vehicle_stops": {}}
            self.write_meta(log, "recording")            # 전원이 꺼져도 어떤 모델인지는 남는다
        except OSError as exc:
            self.get_logger().error(f"주행 기록 시작 실패 (주행은 계속): {exc}")
            return
        self.log = log
        self.get_logger().info(f"주행 기록 시작: {path}")

    def finish(self, reason):
        log, self.log = self.log, None
        if log is not None:
            self.jobs.put((log, None, None, reason))     # 앞의 스텝을 다 쓴 뒤 닫는다

    # ------------------------------------------------------------ 10 Hz
    def fresh(self, name, now):
        t, data = self.latest.get(name, (0.0, {}))
        return data if now - t < FRESH_S else {}

    def tick(self):
        log = self.log
        if log is None:
            return
        if log["failed"]:
            self.finish("write_error")
            return
        if log["i"] and log["i"] % 100 == 0 and self.free_gb() < self.min_free_gb:
            self.get_logger().warn("주행 기록 중지: 남은 공간이 부족합니다 (주행은 계속)")
            self.finish("disk_low")
            return
        if self.jobs.qsize() >= QUEUE_MAX:
            log["dropped"] += 1
            return
        now, i = self.now(), log["i"]
        image, age = None, None
        if self.image is not None:
            age = round(now - self.image[0], 4)
            if self.image is not log["last_image"]:
                image = log["last_image"] = self.image
        if image is None:
            log["no_image"] += 1
        vehicle, policy = self.fresh("vehicle", now), self.fresh("policy", now)
        reason = vehicle.get("reason", "off")
        if reason != "ok":
            log["vehicle_stops"][reason] = log["vehicle_stops"].get(reason, 0) + 1
        log["sentences"][self.instruction] = log["sentences"].get(self.instruction, 0) + 1
        row = {"i": i, "t": round(now - log["t0"], 4),
               "image": f"frames/{i:06d}.jpg" if image else None, "image_age": age,
               "action": self.cmd[1] if self.cmd and now - self.cmd[0] < FRESH_S else None,
               "action_raw": self.cmd_raw[1] if self.cmd_raw and now - self.cmd_raw[0] < FRESH_S else None,
               "instruction": self.instruction, "safety": self.fresh("safety", now).get("reason", "unknown"),
               "vehicle": {k: vehicle.get(k) for k in ("connected", "steer", "left", "right", "reason", "car")},
               "policy": {k: policy.get(k) for k in POLICY_KEYS}}
        log["i"] += 1
        self.jobs.put((log, row, image[1] if image else None, None))

    # ------------------------------------------------------------ 저장 스레드
    def write_meta(self, log, ended):
        meta = {**log["meta"], "ended": ended, "steps": log["i"], "seconds": round(log["i"] / C.RECORD_HZ, 1),
                "steps_without_new_image": log["no_image"], "dropped_steps": log["dropped"],
                "sentences": log["sentences"], "vehicle_stop_steps": log["vehicle_stops"]}
        (log["path"] / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")

    def write_loop(self):
        while True:
            job = self.jobs.get()
            if job is None:
                return
            log, row, msg, ended = job
            try:
                if ended is not None:
                    try:
                        log["steps"].close()
                    finally:
                        self.write_meta(log, ended)
                    self.get_logger().info(f"주행 기록 저장: {log['path']} ({log['i']} 스텝, {ended})")
                elif not log["failed"]:
                    if msg is not None:
                        ok, jpeg = cv2.imencode(".jpg", image_to_bgr(msg), [cv2.IMWRITE_JPEG_QUALITY, 90])
                        if not ok:
                            raise OSError("JPEG 변환 실패")
                        (log["path"] / row["image"]).write_bytes(jpeg.tobytes())
                    log["steps"].write(json.dumps(row, ensure_ascii=False) + "\n")
                    log["steps"].flush()
            except Exception as exc:                     # 디스크 오류 등: 이 주행의 기록만 멈춘다
                if not log["failed"]:
                    self.get_logger().error(f"주행 기록 실패 (주행은 계속): {exc}")
                log["failed"] = True

    def close(self):
        self.finish("shutdown")
        self.jobs.put(None)
        self.writer.join(timeout=4.0)


def main():
    rclpy.init()
    node = DriveLogNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
