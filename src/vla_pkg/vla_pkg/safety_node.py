"""안전 노드. /cmd_vel 을 발행하는 유일한 노드.

    /cmd_vel_raw (조작 GUI 또는 정책) ──► [safety] ──► /cmd_vel (차량)

명령이 watchdog_s 동안 끊기면 정지한다 — GUI 가 죽어도 차가 계속 가지 않게.
11-16: 앞바퀴 조향 차라서 회전을 |ω| ≤ |v|·tan(최대 조향각)/축거 로 자른다 (서 있으면 ω = 0). COURSE_STEER=diff 면 끔.
11-21: 라이다 근접 정지를 뺐다 (시뮬 · 실차 모두 라이다를 쓰지 않음). 앞 물체에 서는 것은 모델과 비상 정지 버튼 몫.
"""

from copy import deepcopy
import json
import math
import os

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String

from common_pkg import commands as C


class SafetyNode(Node):
    def __init__(self):
        super().__init__("safety")
        self.watchdog_s = float(self.declare_parameter("watchdog_s", 0.5).value)
        self.ackermann = bool(self.declare_parameter(
            "ackermann", os.environ.get("COURSE_STEER", "ackermann") != "diff").value)
        self.wheel_base = float(self.declare_parameter("wheel_base", C.VEHICLE_WHEEL_BASE).value)
        self.max_speed = float(self.declare_parameter("max_speed", 0.0).value)
        self.max_steer = float(self.declare_parameter("max_steer", C.VEHICLE_MAX_STEER).value)

        self.last_cmd = Twist()
        self.last_cmd_time = None
        self.watchdog_active = False

        self.pub_cmd = self.create_publisher(Twist, C.TOPIC_CMD, 10)
        self.pub_status = self.create_publisher(String, C.TOPIC_SAFETY_STATUS, 10)
        self.create_subscription(Twist, C.TOPIC_CMD_RAW, self.on_cmd, 10)
        self.create_timer(1.0 / C.CONTROL_HZ, self.tick)
        self.get_logger().info(
            f"safety: watchdog {self.watchdog_s:.1f} s, "
            + (f"앞바퀴 조향 한계 (축거 {self.wheel_base} m, 최대 {math.degrees(self.max_steer):.0f}°)" if self.ackermann else "조향 한계 없음 (diff)"))

    def speed_limit(self, cmd):
        if self.max_speed <= 0.0 or abs(cmd.linear.x) <= self.max_speed:
            return cmd
        out = deepcopy(cmd)
        out.linear.x = math.copysign(self.max_speed, cmd.linear.x)
        out.angular.z *= self.max_speed / abs(cmd.linear.x)
        return out

    def steer_limit(self, cmd):
        """앞바퀴 조향 차가 낼 수 있는 회전으로 자른다. → (명령, 잘랐는지)."""
        if not self.ackermann:
            return cmd, False
        w_max = abs(cmd.linear.x) * math.tan(self.max_steer) / self.wheel_base
        if abs(cmd.angular.z) <= w_max:
            return cmd, False
        out = Twist()
        out.linear.x = cmd.linear.x
        out.angular.z = math.copysign(w_max, cmd.angular.z)
        return out, True

    def on_cmd(self, msg):
        self.last_cmd = msg
        self.last_cmd_time = self.get_clock().now()

    def tick(self):
        now = self.get_clock().now()
        out = Twist()
        reason = "ok"
        if self.last_cmd_time is None:
            reason = "no_command"
        elif (now - self.last_cmd_time).nanoseconds * 1e-9 > self.watchdog_s:
            reason = "watchdog"
        else:
            out = self.last_cmd
        watchdog_active = reason == "watchdog"
        if watchdog_active and not self.watchdog_active:
            self.get_logger().warn("구동 정지: watchdog (GUI/정책 주행 명령 끊김)")
        self.watchdog_active = watchdog_active
        out, clipped = self.steer_limit(self.speed_limit(out))
        self.pub_cmd.publish(out)
        self.pub_status.publish(String(data=json.dumps(
            {"reason": reason, "steer_clip": clipped})))


def main():
    rclpy.init()
    node = SafetyNode()
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # launch 가 끌 때 (Ctrl+C · 창 닫기)
        pass
    finally:
        if rclpy.ok():                                       # 이미 꺼진 뒤 publish 하면 RCLError (10-16 종료 로그)
            node.pub_cmd.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
