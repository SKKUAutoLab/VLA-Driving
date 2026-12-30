"""sant-vla Driving Studio 에서 가져온 두 위젯 (2026-10-15).

DriveCameraView  전방 카메라. 클릭하면 수동주행 (W/S 가감속, A/D 조향, Space 정지).
                 Esc 또는 다른 곳 클릭 = 해제. 수동주행 중 R = 녹화 시작, Enter = 저장, Backspace = 폐기.
BevView          위에서 본 지도(차선·궤적·물체). '지도에 추가' 후 클릭 = 물체 놓기,
                 물체 클릭 = 선택, 드래그 = 이동, Delete = 제거.

이 위젯들은 키·마우스 상태와 신호만 낸다. Gazebo·ROS 와 이야기하는 것은 창(collect_studio)이 한다.
"""

from collections import deque
import math
import time

from PySide6.QtCore import QPointF, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QFont, QPainter, QPainterPath, QPen, QPolygonF
from PySide6.QtWidgets import QWidget

from studio_pkg.ui.widgets import CameraView

DRIVE_KEYS = {Qt.Key_W, Qt.Key_A, Qt.Key_S, Qt.Key_D, Qt.Key_Space}
RECORD_KEYS = {Qt.Key_R: "start", Qt.Key_Return: "save", Qt.Key_Enter: "save", Qt.Key_Backspace: "discard"}
LANE_KEYS = {Qt.Key_1: 1, Qt.Key_2: 2}


class DriveCameraView(CameraView):
    """전방 카메라 = 수동주행 패드. 키 상태만 들고 있고, 속도·조향 계산은 창이 한다."""
    drive_focus = Signal(bool)
    record_key = Signal(str)          # "start" | "save" | "discard"
    lane_key = Signal(int)            # 1 | 2: 멈추지 않고 차선 문장만 바꾼다
    space_pressed = Signal()
    speed_step = Signal(int)
    steer_step = Signal(int)

    def __init__(self):
        super().__init__()
        # 눌린 키. 진짜 '뗌'(자동 반복 아님) 또는 포커스를 잃을 때만 지운다:
        # X11 은 마지막에 누른 키만 자동 반복하므로 "1초 반복 없음 = 뗌" 규칙은 W+A 에서 A 를 놓친다.
        self.held = {}
        self.drive_text = ""
        self.limit_width_to_frame = True
        self.setFocusPolicy(Qt.ClickFocus)
        self.setToolTip("클릭하면 수동주행: W/S 가속·감속, A/D 조향, Space 정지\n"
                        "R 녹화 시작 · Enter 저장 · Backspace 폐기\n"
                        "다른 곳을 클릭하거나 Esc 를 누르면 수동주행이 꺼집니다.")

    def resizeEvent(self, event):
        # 10-16: 칸 너비를 영상 비율(640x480 = 4:3)에 맞춘다
        super().resizeEvent(event)
        if not self.limit_width_to_frame:
            return
        aspect = (self.frame.width() / self.frame.height()) if not self.frame.isNull() and self.frame.height() else 4 / 3
        top = 28 if self.note else 0
        want = max(self.minimumWidth(), int((self.height() - top) * aspect))
        if self.maximumWidth() != want:
            self.setMaximumWidth(want)

    def mousePressEvent(self, event):
        event.accept()                # 부모 카드로 넘기면 창이 '다른 곳 클릭'으로 보고 바로 해제한다

    def focusInEvent(self, event):
        super().focusInEvent(event)
        if event.reason() != Qt.MouseFocusReason:
            # 창이 다시 활성화될 때 Qt 가 포커스를 돌려준다 — 카메라를 클릭했을 때만 주행 시작
            QTimer.singleShot(0, self.clearFocus)
            return
        self.drive_focus.emit(True)
        self.update()

    def focusOutEvent(self, event):
        super().focusOutEvent(event)
        self.held.clear()
        self.drive_focus.emit(False)
        self.update()

    def keyPressEvent(self, event):
        key = event.key()
        if key == Qt.Key_Escape:
            self.clearFocus()
        elif key in DRIVE_KEYS:
            self.held[key] = time.monotonic()
            if not event.isAutoRepeat():
                if key == Qt.Key_Space:
                    self.space_pressed.emit()
                elif key == Qt.Key_W:
                    self.speed_step.emit(1)
                elif key == Qt.Key_S:
                    self.speed_step.emit(-1)
                elif key == Qt.Key_A:
                    self.steer_step.emit(1)
                elif key == Qt.Key_D:
                    self.steer_step.emit(-1)
        elif key in RECORD_KEYS and not event.isAutoRepeat():
            self.record_key.emit(RECORD_KEYS[key])
        elif key in LANE_KEYS and not event.isAutoRepeat():
            self.lane_key.emit(LANE_KEYS[key])
        else:
            super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        if event.key() in DRIVE_KEYS:
            if not event.isAutoRepeat():
                self.held.pop(event.key(), None)
        else:
            super().keyReleaseEvent(event)

    def paintEvent(self, event):
        super().paintEvent(event)
        if not self.hasFocus():
            return
        p = QPainter(self)
        p.setPen(QPen(QColor("#6de3ce"), 3))
        p.setBrush(Qt.NoBrush)
        p.drawRect(self.rect().adjusted(1, 1, -2, -2))
        p.fillRect(0, self.height() - 26, self.width(), 26, QColor("#0f3a37"))
        p.setPen(QColor("#d8fff8"))
        p.drawText(self.rect().adjusted(10, 0, -10, -6), Qt.AlignBottom | Qt.AlignLeft,
                   self.drive_text or "수동주행 · W/S 가감속 · A/D 조향 · Space 정지 · Esc = 해제")


# 지도에 그릴 물체 크기 (반지름 또는 반폭, m). 그리기 전용.
FOOTPRINT = {"ob_box": (.5, .5), "ob_barrel": (.35, .35), "ob_person": (.25, .25), "ob_barrier": (.25, 1.2)}


class BevView(QWidget):
    obstacle_add = Signal(str, float, float)      # model, world x, y
    ego_move = Signal(float, float, float)       # world x, y, yaw
    obstacle_move = Signal(str, float, float)     # entity, world x, y
    obstacle_remove = Signal(str)                 # entity
    obstacle_selected = Signal(str)               # entity ("" = 선택 없음)
    place_done = Signal()

    def __init__(self, lanes):
        super().__init__()
        self.place_model = None
        self.selected = None
        self.drag_ob = None
        self.ego_drag_origin = None
        self.ego_preview = None
        self._press_pos = None
        self._frame = None
        self.setFocusPolicy(Qt.ClickFocus)
        self.lanes = lanes or {}
        self.pose = None
        self.trail = deque(maxlen=1800)
        self.obstacles = []          # [{"entity", "model", "x", "y", "label"}]
        self.rotated = True
        self.follow = False
        self.zoom = 1.0
        self.pan = QPointF()
        self.drag = None
        self.setMinimumSize(260, 160)
        self.setMouseTracking(True)

    def reset_view(self):
        self.zoom = 1.0
        self.pan = QPointF()
        self.update()

    def wheelEvent(self, event):
        self.zoom = max(0.5, min(12.0, self.zoom * (1.15 if event.angleDelta().y() > 0 else 1 / 1.15)))
        self.update()

    def to_world(self, pos):
        if not self._frame:
            return None
        cx, cy, scale = self._frame
        dx = (pos.x() - self.width() / 2 - self.pan.x()) / scale
        dy = (self.height() / 2 - pos.y() + self.pan.y()) / scale
        if self.rotated:
            dx, dy = -dy, dx
        return cx + dx, cy + dy

    def obstacle_at(self, pos):
        w = self.to_world(pos)
        if w is None:
            return None
        best, best_d = None, 1.5
        for ob in self.obstacles:
            d = math.hypot(ob["x"] - w[0], ob["y"] - w[1])
            if d < best_d:
                best, best_d = ob, d
        return best

    def ego_at(self, pos):
        world = self.to_world(pos)
        if world is None or self.pose is None:
            return False
        return math.hypot(world[0] - self.pose[0], world[1] - self.pose[1]) * self._frame[2] <= 11

    def set_place_model(self, model):
        self.place_model = model
        self.setCursor(Qt.CrossCursor if model else Qt.ArrowCursor)
        self.update()

    def mousePressEvent(self, event):
        if event.button() != Qt.LeftButton:
            return
        self._press_pos = event.position()
        if self.place_model:
            w = self.to_world(event.position())
            if w is not None:
                model, self.place_model = self.place_model, None
                self.setCursor(Qt.ArrowCursor)
                self.obstacle_add.emit(model, w[0], w[1])
                self.place_done.emit()
            return
        if self.ego_at(event.position()):
            self.selected = "ego_vehicle"
            self.obstacle_selected.emit(self.selected)
            self.ego_drag_origin = tuple(self.pose)
            self.ego_preview = self.ego_drag_origin
            self.setCursor(Qt.ClosedHandCursor)
            self.update()
            return
        hit = self.obstacle_at(event.position())
        if hit is not None:
            self.drag_ob = self.selected = hit["entity"]
            self.obstacle_selected.emit(self.selected)
            self.setCursor(Qt.ClosedHandCursor)
            self.update()
        else:
            self.drag = event.position()

    def mouseMoveEvent(self, event):
        if self.ego_drag_origin is not None:
            world = self.to_world(event.position())
            if world is not None:
                self.ego_preview = (*world, self.ego_drag_origin[2])
                self.update()
        elif self.drag_ob is not None:
            w = self.to_world(event.position())
            for ob in self.obstacles:
                if ob["entity"] == self.drag_ob and w is not None:
                    ob["x"], ob["y"] = w
            self.update()
        elif self.drag is not None:
            self.pan += event.position() - self.drag
            self.drag = event.position()
            self.update()
        elif not self.place_model:
            hit = self.ego_at(event.position()) or self.obstacle_at(event.position())
            self.setCursor(Qt.OpenHandCursor if hit else Qt.ArrowCursor)

    def mouseReleaseEvent(self, event):
        if event.button() != Qt.LeftButton:
            return
        if self.ego_drag_origin is not None:
            yaw = self.ego_drag_origin[2]
            self.ego_drag_origin = self.ego_preview = None
            self.setCursor(Qt.ArrowCursor)
            world = self.to_world(event.position())
            if world is not None and (event.position() - self._press_pos).manhattanLength() > 4:
                self.ego_move.emit(*world, yaw)
            self.update()
        elif self.drag_ob is not None:
            entity, self.drag_ob = self.drag_ob, None
            self.setCursor(Qt.ArrowCursor)
            moved = self._press_pos is not None and (event.position() - self._press_pos).manhattanLength() > 4
            w = self.to_world(event.position())
            if moved and w is not None:
                self.obstacle_move.emit(entity, w[0], w[1])
        elif self.selected and self._press_pos is not None and \
                (event.position() - self._press_pos).manhattanLength() <= 4:
            self.selected = None
            self.obstacle_selected.emit("")
            self.update()
        self.drag = None
        self._press_pos = None

    def keyPressEvent(self, event):
        if event.key() == Qt.Key_Escape and self.place_model:
            self.set_place_model(None)
            self.place_done.emit()
        elif event.key() in (Qt.Key_Delete, Qt.Key_Backspace) and self.selected not in (None, "ego_vehicle"):
            entity, self.selected = self.selected, None
            self.obstacle_selected.emit("")
            self.obstacle_remove.emit(entity)
        else:
            super().keyPressEvent(event)

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#0c1523"))
        points = [v for lane in self.lanes.values() for v in lane]
        if not points:
            p.setPen(QColor("#9aacbf"))
            p.drawText(self.rect(), Qt.AlignCenter, "차선 지도 없음 · config/track_lanes.json 확인")
            return
        xs, ys = zip(*points)
        cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
        ex, ey = max(xs) - min(xs) + 10, max(ys) - min(ys) + 10       # 잔디까지 보이게 여유
        if self.rotated:
            ex, ey = ey, ex
        scale = min((self.width() - 30) / max(1, ex), (self.height() - 30) / max(1, ey)) * self.zoom
        follow_pose = self.ego_drag_origin or self.pose
        if self.follow and follow_pose:
            cx, cy = follow_pose[:2]
        self._frame = (cx, cy, scale)

        def pt(x, y):
            dx, dy = x - cx, y - cy
            if self.rotated:
                dx, dy = dy, -dx
            return QPointF(self.width() / 2 + dx * scale + self.pan.x(),
                           self.height() / 2 - dy * scale + self.pan.y())

        p.setPen(QPen(QColor("#172538"), 1))
        for v in range(-60, 61, 5):
            p.drawLine(pt(v, -60), pt(v, 60))
            p.drawLine(pt(-60, v), pt(60, v))

        def path_line(values, color, width, closed=False):
            values = list(values)
            if not values:
                return
            path = QPainterPath(pt(*values[0]))
            for point in values[1:]:
                path.lineTo(pt(*point))
            if closed:
                path.closeSubpath()
            p.setPen(QPen(QColor(color), width, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            p.setBrush(Qt.NoBrush)
            p.drawPath(path)

        for lane, values in self.lanes.items():
            path_line(values, "#202e41", max(4, 3.1 * scale), True)
            path_line(values, "#85a7d5" if lane == "lane2" else "#647994", 1.5, True)
        p.setFont(QFont("Noto Sans CJK KR", 8))
        for ob in self.obstacles:
            x, y = ob["x"], ob["y"]
            hx, hy = FOOTPRINT.get(ob["model"], (.4, .4))
            yaw = ob.get("yaw", 0.0)
            cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
            corners = [pt(x + dx * cos_yaw - dy * sin_yaw, y + dx * sin_yaw + dy * cos_yaw)
                       for dx, dy in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))]
            active = ob["entity"] in (self.drag_ob, self.selected)
            p.setPen(QPen(QColor("#ffffff" if active else "#ffead0"), 2 if active else 1))
            p.setBrush(QColor("#ff8c42"))
            p.drawPolygon(QPolygonF(corners))
            p.setPen(QColor("#ffead0"))
            p.drawText(pt(x, y) + QPointF(7, -7), ob.get("label", ob["model"]))
        path_line(self.trail, "#59b9f7", 3)
        ego_pose = self.ego_preview or self.pose
        if ego_pose:
            x, y, yaw = ego_pose
            p.save()
            p.translate(pt(x, y))
            p.rotate((90 if self.rotated else 0) - math.degrees(yaw - math.pi / 2))
            p.setPen(QPen(QColor("#ffffff" if self.selected == "ego_vehicle" else "#d8fff8"),
                          2.5 if self.selected == "ego_vehicle" else 1.5))
            p.setBrush(QColor("#38bfa9"))
            p.drawPolygon(QPolygonF([QPointF(11, 0), QPointF(-7, -6), QPointF(-4, 0), QPointF(-7, 6)]))
            p.restore()
        p.setPen(QPen(QColor("#8c9db5"), 2))
        p.drawLine(QPointF(14, self.height() - 16), QPointF(14 + 5 * scale, self.height() - 16))
        p.drawText(QPointF(14, self.height() - 23), "5 m")
        if self.place_model:
            p.fillRect(0, 0, self.width(), 24, QColor("#1d3a2f"))
            p.setPen(QColor("#9ff2c9"))
            p.drawText(self.rect().adjusted(8, 4, -8, 0), Qt.AlignTop | Qt.AlignLeft,
                       f"지도를 클릭해 놓기 · {self.place_model} · Esc 취소")
