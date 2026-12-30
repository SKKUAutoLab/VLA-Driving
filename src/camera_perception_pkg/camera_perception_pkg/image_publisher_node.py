"""실차 카메라 노드: USB 카메라 → /camera/image_raw (bgr8 640x480, 시뮬과 같은 토픽).

    ros2 run camera_perception_pkg image_publisher_node --ros-args -p camera:=2     # 번호 · 이름 일부 · 동영상 파일
"""

import array
import threading
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Image

from common_pkg import commands as C
from common_pkg import vehicle as V


class CameraNode(Node):
    def __init__(self):
        super().__init__("camera")
        cfg = V.load_config(self.declare_parameter("config", "").value)
        self.source = str(self.declare_parameter("camera", "").value or cfg["camera"])
        self.size = (int(cfg["camera_width"]), int(cfg["camera_height"]))
        self.fps, self.hz = float(cfg["camera_fps"]), float(cfg["camera_hz"])
        self.pub = self.create_publisher(Image, C.TOPIC_IMAGE, QoSProfile(depth=1))
        self.running = True
        self.get_logger().info("카메라 목록: " + (", ".join(f"{i}={n}" for i, n in V.list_cameras()) or "없음"))
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    def open(self):
        src, live = self.source, True
        if not src.isdigit():
            hits = [i for i, n in V.list_cameras() if src.lower() in n.lower()]
            if hits:
                src = str(hits[0])
        if src.isdigit():
            cap = cv2.VideoCapture(int(src), cv2.CAP_V4L2)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.size[0])
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
            cap.set(cv2.CAP_PROP_FPS, self.fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        else:
            cap, live = cv2.VideoCapture(src), False
        return cap, live

    def loop(self):
        last_error = ""
        while self.running:
            cap, live = self.open()
            if not cap.isOpened():
                if last_error != self.source:
                    self.get_logger().error(f"카메라 {self.source} 를 열 수 없습니다 (--camera 번호 확인)")
                    last_error = self.source
                time.sleep(1.0)
                continue
            last_error = ""
            self.get_logger().info(f"카메라 {self.source} 열림")
            self.capture(cap, live)
            cap.release()

    def capture(self, cap, live):
        last, fails = 0.0, 0
        while self.running:
            ok, img = cap.read()
            if not ok:
                if not live:
                    return                             # 동영상 끝 → 처음부터
                fails += 1
                if fails > 10:
                    self.get_logger().error("카메라 영상이 끊겼습니다. 다시 엽니다")
                    return
                time.sleep(0.02)
                continue
            fails = 0
            now = time.monotonic()
            if not live:
                time.sleep(max(0.0, 1.0 / self.hz - (now - last)))
            elif now - last < 1.0 / self.hz - 0.010:
                continue
            last = time.monotonic()
            stamp = self.get_clock().now().to_msg()
            if (img.shape[1], img.shape[0]) != self.size:
                img = cv2.resize(img, self.size)
            m = Image()
            m.header.stamp = stamp
            m.header.frame_id = "camera"
            m.height, m.width, m.encoding, m.step = img.shape[0], img.shape[1], "bgr8", img.shape[1] * 3
            m.data = array.array("B", img.tobytes())   # bytes 를 그대로 넣으면 rclpy 가 값마다 검사해 느리다
            try:
                self.pub.publish(m)
            except Exception:                          # 끄는 중
                return


def main():
    rclpy.init()
    node = CameraNode()
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.running = False
        node.thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
