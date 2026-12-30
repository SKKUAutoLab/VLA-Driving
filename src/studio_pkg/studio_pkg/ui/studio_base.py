"""수집 GUI · 테스트 GUI 의 공통 창.

    ┌──────────────── 01 Simulation (Gazebo 3D, --no-sim 이면 숨김) ─┐ ┌ 사이드바 ──────┐
    │                                                                │ │ 연결 · 지표     │
    ├──────────── 02 전방 카메라 (모델 입력) ────────────────────────┤ │ (하위 클래스)  │
    └────────────────────────────────────────────────────────────────┘ └────────────────┘

하위 클래스는 build_sidebar(layout) 과 on_tick(snapshot, dt) 만 채운다.
"""

import os
import signal
import time

from PySide6.QtCore import QEvent, QObject, Qt, QTimer
from PySide6.QtWidgets import (QApplication, QGridLayout, QHBoxLayout, QLineEdit, QMainWindow,
                               QScrollArea, QSplitter, QVBoxLayout, QWidget)

from common_pkg import commands as C
from studio_pkg.ui.style import STYLE, card, label, install_font_controls
from studio_pkg.ui.widgets import CameraView, ros_image_to_qimage

STEER_LEFT = {Qt.Key_A, Qt.Key_Left}
STEER_RIGHT = {Qt.Key_D, Qt.Key_Right}


class KeyFilter(QObject):
    """앱 전체 키 입력을 가로챈다 — Gazebo 3D 화면이 포커스를 가져가도 조작이 끊기지 않게.
    글자 입력칸(QLineEdit)에 포커스가 있을 때는 건드리지 않는다."""

    def __init__(self, window):
        super().__init__(window)
        self.window = window
        self.held = set()

    def eventFilter(self, obj, event):
        kind = event.type()
        if kind not in (QEvent.KeyPress, QEvent.KeyRelease):
            if kind == QEvent.ApplicationDeactivate:
                self.held.clear()          # 창 밖으로 나가면 누르던 키는 뗀 것으로
            return False
        if isinstance(QApplication.focusWidget(), QLineEdit):
            return False
        key = event.key()
        if kind == QEvent.KeyPress:
            if event.isAutoRepeat():
                return key in STEER_LEFT | STEER_RIGHT
            self.held.add(key)
            return self.window.on_key(key)
        self.held.discard(key)
        return key in STEER_LEFT | STEER_RIGHT

    def steering(self):
        return bool(self.held & STEER_LEFT), bool(self.held & STEER_RIGHT)


class StudioBase(QMainWindow):
    TITLE = "VLA Studio"
    SIDEBAR_TITLE = "STUDIO"

    def __init__(self, link, use_sim=True):
        super().__init__()
        self.link = link
        self.use_sim = use_sim
        self.setWindowTitle(self.TITLE)
        self.resize(1500, 940)
        self.setMinimumSize(1080, 760)
        self.setStyleSheet(STYLE)

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(12, 12, 12, 8)
        main = QSplitter(Qt.Horizontal)
        main.setChildrenCollapsible(False)
        left = QSplitter(Qt.Vertical)
        left.setChildrenCollapsible(False)

        self.gazebo = None
        if use_sim:
            from ament_index_python.packages import get_package_share_directory
            from studio_pkg.ui.gazebo_panel import GazeboPanel
            scene, scene_layout = card("01  Simulation")
            config = os.path.join(get_package_share_directory("simulation_pkg"),
                                  "gui", "studio_gazebo.config")
            self.gazebo = GazeboPanel(config)
            self.gazebo.setMinimumHeight(280)
            scene_layout.addWidget(self.gazebo, 1)
            left.addWidget(scene)

        lower = QSplitter(Qt.Horizontal)
        cam_card, cam_layout = card("02  전방 카메라", "모델이 보는 영상 그대로")
        self.camera = CameraView()
        cam_layout.addWidget(self.camera, 1)
        lower.addWidget(cam_card)
        left.addWidget(lower)
        left.setSizes([560, 330] if use_sim else [0, 900])
        main.addWidget(left)

        sidebar = QWidget()
        sidebar.setMinimumWidth(380)
        side = QVBoxLayout(sidebar)
        side.setContentsMargins(0, 0, 0, 0)
        side.setSpacing(8)
        head, head_layout = card(self.SIDEBAR_TITLE)
        self.connection = label("● 연결 대기", "warn")
        head_layout.addWidget(self.connection)
        grid = QGridLayout()
        grid.setHorizontalSpacing(14)
        self.metrics = {}
        for i, (key, title) in enumerate((("speed", "차량 속도"), ("target", "목표 속도"), ("safety", "안전"))):
            grid.addWidget(label(title, "muted"), 2 * (i // 2), i % 2)
            value = label("—", "metric")
            self.metrics[key] = value
            grid.addWidget(value, 2 * (i // 2) + 1, i % 2)
        head_layout.addLayout(grid)
        side.addWidget(head)
        self.build_sidebar(side)
        side.addStretch()
        # 카드가 많아지면(수집 GUI 의 목표물 카드 등) 버튼이 0 높이로 눌린다 → 스크롤로 감싼다
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        scroll.setMinimumWidth(400)
        scroll.setStyleSheet("QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; }")
        scroll.setWidget(sidebar)
        main.addWidget(scroll)
        main.setSizes([1100, 400])
        root.addWidget(main, 1)
        self.footer = label("", "muted")
        root.addWidget(self.footer)

        self.keys = KeyFilter(self)
        QApplication.instance().installEventFilter(self.keys)
        self.last_tick = time.monotonic()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(int(1000 / C.CONTROL_HZ))
        install_font_controls(self)

    # ------------------------------------------------ 하위 클래스가 채우는 부분
    def build_sidebar(self, layout):
        raise NotImplementedError

    def on_tick(self, snap, dt):
        raise NotImplementedError

    def on_key(self, key):
        """처리했으면 True."""
        return False

    def target_speed_text(self):
        return "—"

    # ------------------------------------------------ 공통 갱신 (20 Hz)
    def _tick(self):
        now = time.monotonic()
        dt = min(0.2, now - self.last_tick)
        self.last_tick = now
        snap = self.link.snapshot()
        fresh = {k: now - snap[f"{k}_wall"] < 1.0 for k in ("image", "odom")}
        missing = [name for k, name in (("image", "카메라"), ("odom", "오도메트리")) if not fresh[k]]
        if missing:
            self.connection.setText("● 신호 없음: " + ", ".join(missing))
            self.connection.setObjectName("warn")
        else:
            self.connection.setText("● 카메라 · 오도메트리 연결됨")
            self.connection.setObjectName("status")
        self.connection.style().polish(self.connection)
        if snap["image"] is not None and fresh["image"]:
            self.camera.note = ""
            self.camera.set_frame(ros_image_to_qimage(snap["image"]))
        if snap["odom"] is not None:
            self.metrics["speed"].setText(f"{snap['odom'].twist.twist.linear.x:.2f} m/s")
        self.metrics["target"].setText(self.target_speed_text())
        self.metrics["safety"].setText(snap["safety"].get("reason", "—"))
        self.on_tick(snap, dt)

    def closeEvent(self, event):
        self.timer.stop()
        if self.gazebo is not None:
            self.gazebo.stop()
        self.link.close()
        super().closeEvent(event)


def run(window_cls, node_name):
    """두 GUI 의 공통 main. --no-sim 이면 Gazebo 화면 없이(실제 차량) 띄운다."""
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-sim", action="store_true", help="실제 차량: Gazebo 화면·리셋 끄기")
    args, _ros_args = ap.parse_known_args()
    if not args.no_sim:
        os.environ.setdefault("QT_QPA_PLATFORM", "xcb")   # Gazebo 창을 끼워 넣으려면 X11
    from studio_pkg.ros_link import RosLink
    app = QApplication([])
    link = RosLink(node_name)
    window = window_cls(link, use_sim=not args.no_sim)
    window.show()
    signal.signal(signal.SIGINT, lambda *_: window.close())
    keepalive = QTimer()               # Ctrl-C 가 Qt 루프 안에서도 먹히게
    keepalive.timeout.connect(lambda: None)
    keepalive.start(200)
    app.exec()
