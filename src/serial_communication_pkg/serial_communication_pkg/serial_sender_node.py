"""실차 노드: /cmd_vel → 아두이노 시리얼.  (교재 serial_sender_node + 정지 · 재연결 처리)

    ros2 run serial_communication_pkg serial_sender_node --ros-args -p port:=/dev/ttyACM0 -p baud:=115200

- 20 Hz 로 늘 보낸다. /cmd_vel 이 timeout_s 동안 끊기면 정지 값을 보낸다 (아두이노도 0.5 초 끊기면 스스로 선다).
- 연결 직후 · 재연결 직후에는 정지 명령을 한 번 받기 전까지 움직이지 않는다 (키를 누른 채 다시 꽂혀 갑자기 출발하는 것 방지).
- 모델이 운전할 때 (/drive/mode = vla) 후진 명령은 0 으로 막는다.
- 상태: /vehicle/status (JSON)
"""

import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from common_pkg import commands as C
from common_pkg import vehicle as V

BOOT_S = 2.0          # 포트를 열면 아두이노가 다시 시작한다
RETRY_S = 1.0


class VehicleNode(Node):
    def __init__(self):
        super().__init__("vehicle")
        self.cfg = V.load_config(self.declare_parameter("config", "").value)
        self.cfg["port"] = self.declare_parameter("port", "").value or self.cfg["port"]
        self.cfg["baud"] = self.declare_parameter("baud", 0).value or self.cfg["baud"]
        self.timeout_s = float(self.declare_parameter("timeout_s", 0.5).value)
        self.policy_speed_scale = float(self.declare_parameter("policy_speed_scale", 1.0).value)
        self.policy_steer_trim = math.radians(self.declare_parameter("policy_steer_trim_deg", 0.0).value)
        self.ser = None
        self.port = ""
        self.error = ""
        self.ready_t = 0.0             # 이때부터 보낸다
        self.retry_t = 0.0
        self.armed = False
        self.cmd = None                # (속도, 회전속도, 정차 조향각, 수신 시각)
        self.mode = "manual"
        self.rx = b""
        self.tele, self.tele_t = None, 0.0
        self.sent = (0, 0, 0)
        self.last_stop_reason = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Twist, C.TOPIC_CMD, self.on_cmd, 10)
        self.create_subscription(String, C.TOPIC_DRIVE_MODE, lambda m: setattr(self, "mode", m.data), latched)
        self.pub = self.create_publisher(String, V.TOPIC_STATUS, 10)
        self.create_timer(1.0 / C.CONTROL_HZ, self.tick)
        self.n = 0

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z, msg.angular.y, time.monotonic())

    # -------------------------------------------------------- 연결
    def connect(self, now):
        if now < self.retry_t:
            return
        self.retry_t = now + RETRY_S
        try:
            port = V.find_port(self.cfg["port"])
            self.ser = V.open_serial(port, self.cfg["baud"])
        except Exception as e:
            if str(e) != self.error:
                self.get_logger().warn(str(e))
            self.error = str(e)
            return
        self.port, self.error = port, ""
        self.armed, self.tele, self.rx = False, None, b""
        self.ready_t = now + BOOT_S
        self.get_logger().info(f"시리얼 연결 {port} @{self.cfg['baud']}")

    def drop(self, e):
        self.get_logger().error(f"시리얼 끊김: {e}")
        self.error, self.armed, self.sent = f"시리얼 끊김: {e}", False, (0, 0, 0)
        try:
            self.ser.close()
        except Exception:
            pass
        self.ser = None
        self.retry_t = time.monotonic() + RETRY_S

    # -------------------------------------------------------- 20 Hz
    def target(self, now):
        """→ (조향, 왼, 오른, 이유)."""
        if self.cmd is None:
            return 0, 0, 0, "no_command"
        v, w, stationary_steer_angle, t = self.cmd
        if now - t > self.timeout_s:
            return 0, 0, 0, "cmd_timeout"
        if not self.armed:
            if abs(v) < V.STOP_V:
                self.armed = True
            return 0, 0, 0, "ok" if self.armed else "release_key"
        if v < 0 and self.mode == "vla":
            return 0, 0, 0, "no_reverse"
        if self.mode == "vla":
            v *= self.policy_speed_scale
            w *= self.policy_speed_scale
        steer, left, right = V.to_serial(
            v, w, self.cfg,
            stationary_steer_angle=stationary_steer_angle if self.mode == "manual" else 0.0,
            steer_trim_angle=self.policy_steer_trim if self.mode == "vla" else 0.0,
        )
        if self.tele and now - self.tele_t < 1.0 and self.tele["flags"] & 6:     # 조향 고장 · 가변저항 이상: 꺾지 못하므로 세운다
            return steer, 0, 0, "car_fault"
        return steer, left, right, "ok"

    def tick(self):
        now = time.monotonic()
        reason = "disconnected"
        if self.ser is None:
            self.connect(now)
        elif now < self.ready_t:
            reason = "booting"
        else:
            steer, left, right, reason = self.target(now)
            try:
                self.ser.write(V.frame(steer, left, right).encode())
                self.sent = (steer, left, right)
                self.read(now)
            except Exception as e:                     # SerialException · 쓰기 시간 초과 · OSError
                self.drop(e)
                reason = "disconnected"
        stop_reason = reason if reason in ("cmd_timeout", "car_fault") else None
        if stop_reason != self.last_stop_reason:
            self.last_stop_reason = stop_reason
            if stop_reason:
                flags = self.tele["flags"] if stop_reason == "car_fault" else 0
                self.get_logger().warn(f"구동 정지: {stop_reason} (flags={flags})")
        self.n += 1
        if self.n % 2 == 0:                            # 10 Hz
            self.publish(reason, now)

    def read(self, now):
        data = self.ser.read(512)
        self.rx = (self.rx + data)[-1024:]
        while b"\n" in self.rx:
            line, self.rx = self.rx.split(b"\n", 1)
            t = V.parse_telemetry(line.decode(errors="ignore").strip())
            if t:
                self.tele, self.tele_t = t, now

    def publish(self, reason, now):
        tele = self.tele if self.tele and now - self.tele_t < 1.0 else None
        self.pub.publish(String(data=json.dumps({
            "connected": self.ser is not None, "reason": reason, "armed": self.armed,
            "port": self.port, "baud": self.cfg["baud"], "error": self.error,
            "steer": self.sent[0], "left": self.sent[1], "right": self.sent[2],
            "car": tele, "flags": V.flag_text(tele["flags"]) if tele else ""}, ensure_ascii=False)))

    def stop(self):
        if self.ser is None:
            return
        try:
            for _ in range(3):
                self.ser.write(V.frame(0, 0, 0).encode())
                time.sleep(0.05)
            self.ser.close()
        except Exception:
            pass


def main():
    rclpy.init()
    node = VehicleNode()
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
