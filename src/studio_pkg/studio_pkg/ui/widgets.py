"""두 GUI 가 함께 쓰는 화면 부품: 카메라, 주행 목표 패드."""

from PySide6.QtCore import QRectF, Qt, Signal
from PySide6.QtGui import QColor, QImage, QPainter
from PySide6.QtWidgets import QButtonGroup, QGridLayout, QHBoxLayout, QPushButton, QWidget

from common_pkg import commands as C
from studio_pkg.ui.style import label


def ros_image_to_qimage(msg):
    """sensor_msgs/Image(rgb8/bgr8) → QImage (복사본)."""
    if msg.encoding == "rgb8":
        fmt = QImage.Format_RGB888
    elif msg.encoding == "bgr8":
        fmt = QImage.Format_BGR888
    else:
        return QImage()
    return QImage(bytes(msg.data), msg.width, msg.height, msg.step, fmt).copy()


class CameraView(QWidget):
    def __init__(self, note="카메라 신호 대기 중"):
        super().__init__()
        self.frame = QImage()
        self.note = note
        self.overlay = ""
        self.setMinimumSize(240, 150)

    def set_frame(self, image):
        self.frame = image
        self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#080e19"))
        top = 28 if self.note else 0
        if not self.frame.isNull():
            view = self.rect().adjusted(0, top, 0, 0)
            size = self.frame.size().scaled(view.size(), Qt.KeepAspectRatio)
            rect = QRectF((self.width() - size.width()) / 2,
                          view.y() + (view.height() - size.height()) / 2,
                          size.width(), size.height())
            p.drawImage(rect, self.frame)
            if self.overlay:
                p.fillRect(QRectF(rect.x() + 8, rect.bottom() - 34, rect.width() - 16, 26),
                           QColor(8, 14, 25, 190))
                p.setPen(QColor("#6de3ce"))
                p.drawText(QRectF(rect.x() + 16, rect.bottom() - 34, rect.width() - 32, 26),
                           Qt.AlignVCenter, self.overlay)
        if self.note:
            p.fillRect(0, 0, self.width(), top, QColor("#142133"))
            p.setPen(QColor("#a8b9d0"))
            p.drawText(self.rect().adjusted(10, 5, -10, 0), Qt.AlignTop, self.note)


class GoalPad(QWidget):
    """주행 목표 버튼: 차선(1/2) · 속도 단 · 정지/출발. 바뀔 때마다 goal_changed 를 낸다.

    단축키 (창이 직접 처리): 1/2 차선, Q/W/E 속도 단, Space 정지/출발.
    """
    goal_changed = Signal(object)

    def __init__(self, goal=None):
        super().__init__()
        self.goal = goal or C.DriveGoal()
        grid = QGridLayout(self)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setHorizontalSpacing(6)
        grid.setVerticalSpacing(6)

        grid.addWidget(label("차선", "muted"), 0, 0)
        self.lane_group = QButtonGroup(self)
        lanes = QHBoxLayout()
        for lane in C.LANES:
            b = QPushButton(f"{lane}차선  [{lane}]")
            b.setCheckable(True)
            self.lane_group.addButton(b, lane)
            lanes.addWidget(b)
        grid.addLayout(lanes, 0, 1)

        grid.addWidget(label("속도", "muted"), 1, 0)
        self.speed_group = QButtonGroup(self)
        speeds = QHBoxLayout()
        self.speed_keys = {}
        for idx, (key, key_hint) in enumerate(zip(C.SPEED_TIERS, "QWE")):
            b = QPushButton(f"{C.SPEED_LABEL_KO[key]}  [{key_hint}]")
            b.setCheckable(True)
            self.speed_group.addButton(b, idx)
            self.speed_keys[idx] = key
            speeds.addWidget(b)
        grid.addLayout(speeds, 1, 1)

        self.go_button = QPushButton("출발  [Space]")
        self.go_button.setObjectName("primary")
        self.go_button.clicked.connect(self.toggle_stop)
        grid.addWidget(self.go_button, 2, 0, 1, 2)

        self.goto_button = QPushButton("목표물로 가기 모드  [G]")
        self.goto_button.setCheckable(True)
        self.goto_button.clicked.connect(lambda: self.set_goal(goto=not self.goal.goto))
        grid.addWidget(self.goto_button, 3, 0, 1, 2)

        self.lane_group.idClicked.connect(lambda lane: self.set_goal(lane=lane))
        self.speed_group.idClicked.connect(lambda i: self.set_goal(speed=self.speed_keys[i]))
        self.refresh()

    def set_goal(self, lane=None, speed=None, stopped=None, goto=None, arrived=None):
        g = self.goal
        goto = g.goto if goto is None else goto
        if goto != g.goto:
            arrived, stopped = True, True          # 모드를 바꿀 때는 항상 선 상태에서 시작
        self.goal = C.DriveGoal(lane if lane is not None else g.lane,
                                speed if speed is not None else g.speed,
                                stopped if stopped is not None else g.stopped,
                                goto,
                                arrived if arrived is not None else g.arrived)
        self.refresh()
        self.goal_changed.emit(self.goal)

    def toggle_stop(self):
        if self.goal.goto:                         # 목표물 모드: 문장은 그대로, 가기/서기만
            self.set_goal(arrived=not self.goal.arrived)
        else:
            self.set_goal(stopped=not self.goal.stopped)

    def refresh(self):
        self.lane_group.button(self.goal.lane).setChecked(True)
        idx = list(C.SPEED_TIERS).index(self.goal.speed)
        self.speed_group.button(idx).setChecked(True)
        self.goto_button.setChecked(self.goal.goto)
        for b in self.lane_group.buttons():
            b.setEnabled(not self.goal.goto)
        held = self.goal.arrived if self.goal.goto else self.goal.stopped
        if held:
            self.go_button.setText("출발  [Space]")
            self.go_button.setObjectName("primary")
        else:
            self.go_button.setText(("도착 · 서기" if self.goal.goto else "정지") + "  [Space]")
            self.go_button.setObjectName("stop")
        self.go_button.style().unpolish(self.go_button)
        self.go_button.style().polish(self.go_button)

    def handle_key(self, key):
        """창의 keyPressEvent 에서 넘겨받는다. 처리했으면 True."""
        mapping = {Qt.Key_1: dict(lane=1), Qt.Key_2: dict(lane=2)}
        for idx, k in enumerate((Qt.Key_Q, Qt.Key_W, Qt.Key_E)):
            mapping[k] = dict(speed=self.speed_keys[idx])
        if key in mapping:
            self.set_goal(**mapping[key])
            return True
        if key == Qt.Key_Space:
            self.toggle_stop()
            return True
        if key == Qt.Key_G:
            self.set_goal(goto=not self.goal.goto)
            return True
        return False
