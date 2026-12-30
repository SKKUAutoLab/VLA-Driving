"""GUI 와 ROS 를 잇는 연결부. ROS 콜백은 위젯을 절대 만지지 않는다.

ROS 스레드는 최신값만 잠금 아래 저장하고, GUI 는 QTimer 로 읽어 간다(sant-vla 대시보드와 같은 원칙).
"""

import collections
import json
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from common_pkg import commands as C
from common_pkg.ros_utils import yaw_of


class RosLink:
    def __init__(self, node_name):
        if not rclpy.ok():
            rclpy.init()
        self.node = Node(node_name)
        self.lock = threading.Lock()
        self.latest = {
            "image": None, "image_wall": 0.0,
            "top_image": None, "top_image_wall": 0.0,
            "odom": None, "odom_wall": 0.0,
            "pose": None,
            "safety": {}, "recorder": {"state": "offline"}, "recorder_wall": 0.0,
            "policy": {}, "policy_wall": 0.0,
            "vehicle": {}, "vehicle_wall": 0.0,
        }
        n = self.node
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_subscription(Image, C.TOPIC_IMAGE, self._image, qos_profile_sensor_data)
        # 차량 위 근접 탑뷰 (화면용, 모델 입력 아님). 실제 차량에는 없을 수 있다.
        n.create_subscription(Image, "/ego_top_camera/image_raw",
                              lambda m: self._set(top_image=m, top_image_wall=time.monotonic()),
                              qos_profile_sensor_data)
        n.create_subscription(Odometry, C.TOPIC_ODOM, self._odom, 10)
        n.create_subscription(PoseStamped, C.TOPIC_EGO_POSE, self._pose, 10)
        n.create_subscription(String, C.TOPIC_SAFETY_STATUS, self._safety, 10)
        n.create_subscription(String, C.TOPIC_RECORDER_STATUS, self._recorder, latched)
        n.create_subscription(String, "/policy/status", self._policy, 10)
        n.create_subscription(String, "/vehicle/status", self._vehicle, 10)      # 실차 노드
        # GUI 칸에 쓴 것과 똑같이 처리할 문장 (점검 스크립트용)
        self._chat_lines = collections.deque(maxlen=10)
        self._sentence_lines = collections.deque(maxlen=10)
        n.create_subscription(String, "/drive_studio/chat", lambda m: self._chat_lines.append(m.data), 10)
        n.create_subscription(String, "/drive_studio/sentence", lambda m: self._sentence_lines.append(m.data), 10)
        self.pub_cmd = n.create_publisher(Twist, C.TOPIC_CMD_RAW, 10)
        self.pub_instruction = n.create_publisher(String, C.TOPIC_INSTRUCTION, latched)
        self.pub_recorder = n.create_publisher(String, C.TOPIC_RECORDER_CONTROL, 10)
        self.pub_mode = n.create_publisher(String, C.TOPIC_DRIVE_MODE, latched)
        self.pub_goal = n.create_publisher(String, C.TOPIC_GOAL, 10)
        self.pub_look = n.create_publisher(String, "/policy/look", 10)          # 11-10 채팅 "뭐가 보여?"
        # 10-15 수집 GUI 가 CPU 109 %, 주행 명령 20 Hz → 12.9 Hz 로 밀려 안전 노드 watchdog 이 차를 세웠다.
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(n)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        try:
            self.executor.spin()
        except Exception:
            pass

    # -------------------------------------------------------- 콜백 (ROS 스레드)
    def _set(self, **kv):
        with self.lock:
            self.latest.update(kv)

    def _image(self, msg):
        self._set(image=msg, image_wall=time.monotonic())

    def _odom(self, msg):
        self._set(odom=msg, odom_wall=time.monotonic())

    def _pose(self, msg):
        p = msg.pose
        self._set(pose=(p.position.x, p.position.y, yaw_of(p.orientation)))

    def _json(self, key, msg, wall_key=None):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        kv = {key: data}
        if wall_key:
            kv[wall_key] = time.monotonic()
        self._set(**kv)

    def _safety(self, msg):
        self._json("safety", msg)

    def _recorder(self, msg):
        self._json("recorder", msg, "recorder_wall")

    def _policy(self, msg):
        self._json("policy", msg, "policy_wall")

    def _vehicle(self, msg):
        self._json("vehicle", msg, "vehicle_wall")

    # -------------------------------------------------------- GUI 쪽에서 부르는 것
    def snapshot(self):
        with self.lock:
            return dict(self.latest)

    def _publish(self, pub, msg):
        # 10-16: 창이 닫힌 뒤(close 후) 포커스 해제 등으로 들어온 publish 는 버린다 (InvalidHandle 예외 방지)
        if getattr(self, "closed", False):
            return
        pub.publish(msg)

    def send_cmd(self, v, w, *, stationary_steer_angle=0.0):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        # /cmd_vel_raw → /cmd_vel: 실차 수동 정차 조향각(rad). angular.z는 회전속도.
        msg.angular.y = float(stationary_steer_angle)
        self._publish(self.pub_cmd, msg)

    def send_look(self, sentence=""):
        self._publish(self.pub_look, String(data=sentence or "look"))

    def send_instruction(self, text):
        self._publish(self.pub_instruction, String(data=text))

    def send_recorder(self, **req):
        self._publish(self.pub_recorder, String(data=json.dumps(req, ensure_ascii=False)))

    def send_mode(self, mode):
        self._publish(self.pub_mode, String(data=mode))

    def send_goal(self, text):
        """"rel:<bearing>,<dist>,<standoff>" 또는 "none" (commands.format_goal)."""
        self._publish(self.pub_goal, String(data=text))

    def pop_chat(self):
        out = []
        while self._chat_lines:
            out.append(self._chat_lines.popleft())
        return out

    def pop_sentence(self):
        out = []
        while self._sentence_lines:
            out.append(self._sentence_lines.popleft())
        return out

    def close(self):
        if getattr(self, "closed", False):
            return
        try:
            self.send_cmd(0.0, 0.0)
            self.closed = True
            self.executor.shutdown(timeout_sec=1.0)
            self.node.destroy_node()
        finally:
            rclpy.try_shutdown()
