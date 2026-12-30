"""물체 위치 라벨 화면.   ./gui/label_studio.sh <에피소드 폴더>

물체 에피소드 (meta.json 의 point) 마다
  1. 출발 장면에서 물체마다 상자를 그린다 (끌기). 물체는 1 · 2 · 3 키 또는 버튼. 다 그리면 마지막 장면으로 넘어간다.
  2. 마지막 장면에서 목표 물체 상자를 한 번 더 그린다 → 추적.
  3. Z/X 로 넘기며 확인. 틀린 곳은 그 장면에서 다시 그리고, 물체가 나간 곳은 [이 장면부터 화면 밖]. 고치면 저절로 다시 추적한다 (Space = 직접 추적).
  4. [저장 · 다음] (S).
추적은 data_collection_pkg.labeling (영상만). 저장 = 에피소드 폴더의 labels.json → colab/convert_to_lerobot.py 가 방향 정답으로 쓴다.
"""

import json
import os
import sys
import threading
from pathlib import Path

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QImage, QPainter, QPen
from PySide6.QtWidgets import (QApplication, QHBoxLayout, QLabel, QListWidget, QListWidgetItem, QMainWindow, QPushButton,
                               QSlider, QVBoxLayout, QWidget)

from data_collection_pkg import labeling as L
from studio_pkg.ui import i18n
from studio_pkg.ui.style import STYLE, card, label, install_font_controls

COLORS = ("#ff6b6b", "#4dd2ff", "#ffd24d")
NAMES = {"go_cone_red": "빨간 꼬깔", "ob_box": "상자", "parked_car": "차", "go_chair": "의자", "go_person": "사람", "go_dog": "인형"}


class Canvas(QWidget):
    drawn = Signal(tuple)                 # (x, y, w, h) 영상 좌표

    def __init__(self):
        super().__init__()
        self.img, self.boxes, self.start, self.cur = None, [], None, None
        self.color = COLORS[0]
        self.setMinimumSize(640, 480)

    def scale(self):
        if self.img is None:
            return 1.0, 0.0, 0.0
        s = min(self.width() / self.img.width(), self.height() / self.img.height())
        return s, (self.width() - s * self.img.width()) / 2, (self.height() - s * self.img.height()) / 2

    def to_img(self, p):
        s, ox, oy = self.scale()
        return (max(0.0, min(self.img.width(), (p.x() - ox) / s)), max(0.0, min(self.img.height(), (p.y() - oy) / s)))

    def mousePressEvent(self, e):
        if self.img is not None and e.button() == Qt.LeftButton:
            self.start = self.cur = self.to_img(e.position())

    def mouseMoveEvent(self, e):
        if self.start:
            self.cur = self.to_img(e.position())
            self.update()

    def mouseReleaseEvent(self, e):
        if not self.start:
            return
        a, b = self.start, self.to_img(e.position())
        self.start = self.cur = None
        x, y, w, h = min(a[0], b[0]), min(a[1], b[1]), abs(a[0] - b[0]), abs(a[1] - b[1])
        self.update()
        if w >= 5 and h >= 5:
            self.drawn.emit((x, y, w, h))

    def paintEvent(self, _e):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#080e19"))
        if self.img is None:
            return
        s, ox, oy = self.scale()
        p.drawImage(QRectF(ox, oy, self.img.width() * s, self.img.height() * s), self.img)
        for (x, y, w, h), color, key, text in self.boxes:
            p.setPen(QPen(QColor(color), 3 if key else 1.5, Qt.SolidLine if key else Qt.DashLine))
            p.drawRect(QRectF(ox + x * s, oy + y * s, w * s, h * s))
            p.drawText(QPointF(ox + x * s + 2, oy + y * s - 4), text)
        if self.start and self.cur:
            p.setPen(QPen(QColor(self.color), 2))
            a, b = self.start, self.cur
            p.drawRect(QRectF(ox + min(a[0], b[0]) * s, oy + min(a[1], b[1]) * s, abs(a[0] - b[0]) * s, abs(a[1] - b[1]) * s))


class LabelStudio(QMainWindow):
    tracked = Signal(object, object, object)         # (에피소드, labels, boxes) 또는 (에피소드, None, 오류)

    def __init__(self, root):
        super().__init__()
        i18n.install()
        self.root = Path(root)
        self.ep, self.meta, self.keys, self.boxes, self.lab = None, None, {}, {}, None
        self.n = self.s = self.e = self.k = 0
        self.track_keys = None                           # 지금 추적 중인 표시 (끝났을 때 그 사이 고친 것이 있는지 비교)
        self.models, self.sel, self.busy, self.dirty, self.stale = [], 0, False, False, False
        self.setWindowTitle("VLA Studio · 물체 라벨")
        self.resize(1400, 860)
        self.setStyleSheet(STYLE)
        central = QWidget()
        self.setCentralWidget(central)
        lay = QHBoxLayout(central)
        left, l1 = card("에피소드", "✓ = 저장됨")
        self.list = QListWidget()
        self.list.setFocusPolicy(Qt.NoFocus)
        self.list.currentItemChanged.connect(lambda it, _p: it and self.open(it.data(Qt.UserRole)))
        l1.addWidget(self.list, 1)
        left.setMinimumWidth(300)
        lay.addWidget(left)
        mid, l2 = card("화면", "끌어서 상자 · 1 2 3 = 물체 · Z/X = 이전/다음 장면 · Shift = 10 장 · A = 출발 장면")
        self.canvas = Canvas()
        self.canvas.drawn.connect(self.add_key)
        l2.addWidget(self.canvas, 1)
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setFocusPolicy(Qt.NoFocus)
        self.slider.valueChanged.connect(self.show_frame)
        l2.addWidget(self.slider)
        lay.addWidget(mid, 1)
        right, l3 = card("물체")
        right.setMinimumWidth(300)
        self.obj_buttons = []
        for i in range(3):
            b = QPushButton("")
            b.setCheckable(True)
            b.setFocusPolicy(Qt.NoFocus)
            b.clicked.connect(lambda _c=False, j=i: self.select(j))
            self.obj_buttons.append(b)
            l3.addWidget(b)
        self.sentence = label("", "sentence")
        self.sentence.setWordWrap(True)
        l3.addWidget(self.sentence)
        self.guide = label("", "warn")
        self.guide.setWordWrap(True)
        l3.addWidget(self.guide)
        for text, fn in (("출발 장면으로  A", lambda: self.slider.setValue(self.s)), ("마지막 장면으로", lambda: self.slider.setValue(self.e)),
                         ("이 장면부터 화면 밖", self.mark_out), ("이 장면 표시 지우기", self.del_key)):
            b = QPushButton(text)
            b.setFocusPolicy(Qt.NoFocus)
            b.clicked.connect(lambda _c=False, f=fn: f())
            l3.addWidget(b)
        self.save_button = QPushButton("저장 · 다음  S")
        self.save_button.setObjectName("primary")
        self.save_button.setFocusPolicy(Qt.NoFocus)
        self.save_button.clicked.connect(lambda: self.save())
        l3.addWidget(self.save_button)
        self.status = QLabel("")
        self.status.setWordWrap(True)
        l3.addWidget(self.status)
        l3.addStretch()
        lay.addWidget(right)
        self.tracked.connect(self.on_tracked)
        self.fill()
        install_font_controls(self)

    # ------------------------------------------------------------ 목록
    def fill(self):
        for mp in sorted(self.root.glob("*/meta.json")):
            m = json.loads(mp.read_text())
            if m.get("point"):
                it = QListWidgetItem()
                it.setData(Qt.UserRole, str(mp.parent))
                self.list.addItem(it)
                self.mark(it)
        if self.list.count() == 0:
            self.guide.setText(f"물체 에피소드가 없습니다: {self.root}\n수집 GUI 에서 '이 녹화는 물체 에피소드' 를 켜고 녹화하세요")
            return
        todo = [i for i in range(self.list.count()) if not (Path(self.list.item(i).data(Qt.UserRole)) / "labels.json").exists()]
        self.list.setCurrentRow(todo[0] if todo else 0)

    def mark(self, it):
        ep = Path(it.data(Qt.UserRole))
        m = json.loads((ep / "meta.json").read_text())
        t = m["point"].get("target_model")
        it.setText(f"{'✓' if (ep / 'labels.json').exists() else '  '} {ep.name[4:15]} · {NAMES.get(t, t)}")

    def open(self, path):
        if self.ep and self.dirty:
            self.save(advance=False)
        self.ep = Path(path)
        self.meta = json.loads((self.ep / "meta.json").read_text())
        rows = [json.loads(x) for x in open(self.ep / "steps.jsonl") if x.strip()]
        self.n = L.n_frames(self.ep)
        mv = [i for i, r in enumerate(rows) if r["action"][0] > 0.05]
        self.s = max(0, mv[0] - 1) if mv else 0
        self.e = min(self.n - 1, mv[-1] + 10) if mv else self.n - 1
        self.models = [o["model"] for o in self.meta["point"]["objects"]][:3]
        self.target = self.meta["point"].get("target_model")
        self.load = L.frame_loader(self.ep)
        self.lab = L.load_labels(self.ep)
        self.keys = {m: {} for m in self.models}
        self.boxes = {m: {} for m in self.models}
        self.dirty, self.stale = False, False
        if self.lab:
            for m, ks in self.lab["keys"].items():
                self.keys[m] = {int(k): (None if v is None else tuple(v)) for k, v in ks.items()}
            self.run_track()
        self.sentence.setText(f"“{rows[0]['instruction'] if rows else ''}”  목표: {NAMES.get(self.target, self.target)}")
        self.slider.blockSignals(True)
        self.slider.setRange(0, max(0, self.n - 1))
        self.slider.blockSignals(False)
        self.slider.setValue(self.s)
        self.select(0)
        self.show_frame(self.s)
        self.status.setText("")

    # ------------------------------------------------------------ 표시
    def select(self, j):
        if j >= len(self.models):
            return
        self.sel = j
        for i, b in enumerate(self.obj_buttons):
            b.setVisible(i < len(self.models))
            if i < len(self.models):
                m = self.models[i]
                b.setText(f"{i + 1}  {NAMES.get(m, m)}{' (목표)' if m == self.target else ''} · 표시 {len(self.keys.get(m, {}))}")
                b.setChecked(i == j)
                b.setStyleSheet(f"border-left: 6px solid {COLORS[i]};")
        self.canvas.color = COLORS[j]
        self.update_guide()

    def update_guide(self):
        miss = [m for m in self.models if not any(v for v in self.keys[m].values())]
        if miss:
            t = "출발 장면에서 상자 그리기: " + ", ".join(NAMES.get(m, m) for m in miss)
        elif len([v for v in self.keys[self.target].values() if v]) < 2:
            t = "마지막 장면에서 목표 상자를 한 번 더 그리기"
        elif self.busy:
            t = "추적 중…"
        elif self.stale or not any(self.boxes.values()):
            t = "Space 를 눌러 추적하세요"
        else:
            t = "넘겨 보며 확인한 뒤 [저장 · 다음]"
        self.guide.setText(t)

    def add_key(self, box):
        if not self.ep:
            return
        m = self.models[self.sel]
        self.keys[m][self.k] = box
        self.dirty = self.stale = True
        miss = [i for i, x in enumerate(self.models) if not any(v for v in self.keys[x].values())]
        if miss:
            self.select(miss[0])
        elif len([v for v in self.keys[self.target].values() if v]) < 2:
            self.select(self.models.index(self.target))
            if self.k == self.s:
                self.slider.setValue(self.e)
        else:
            self.select(self.sel)
            self.run_track()
        self.show_frame(self.k)

    def mark_out(self):
        self.keys[self.models[self.sel]][self.k] = None
        self.dirty = self.stale = True
        self.select(self.sel)
        self.run_track()

    def del_key(self):
        """직접 그린 상자 · 화면 밖 표시만 지운다. 추적 상자 (점선) 는 표시가 아니라서 안내만 한다."""
        if not self.ep:
            return
        m = self.models[self.sel]
        if self.k not in self.keys[m]:
            self.show_frame(self.k)
            name = NAMES.get(m, m)
            self.status.setText(f"{name}: 점선은 자동 추적 상자라 지울 표시가 없습니다. 없애려면 [이 장면부터 화면 밖] 을 쓰세요"
                                if self.k in self.boxes[m] else f"{name}: 이 장면에 지울 표시가 없습니다")
            return
        del self.keys[m][self.k]
        self.dirty = self.stale = True
        if not any(self.keys.values()):                  # 표시가 하나도 없으면 추적할 것도 없다
            self.boxes, self.lab = {x: {} for x in self.models}, None
        elif any(self.boxes.values()):
            self.run_track()
        self.select(self.sel)
        self.show_frame(self.k)

    def show_frame(self, k):
        self.k = k
        img = self.load(k) if self.ep else None
        if img is None:
            return
        h, w = img.shape[:2]
        self.canvas.img = QImage(img.data, w, h, 3 * w, QImage.Format_BGR888).copy()
        self.canvas.boxes = []
        for i, m in enumerate(self.models):
            key = self.keys[m].get(k)
            box = key or self.boxes[m].get(k)
            if box:
                self.canvas.boxes.append((box, COLORS[i], bool(key), NAMES.get(m, m)))
        self.canvas.update()
        part = "정지" if k < self.s or k > self.e else "주행"
        self.status.setText(f"장면 {k} / {self.n - 1} ({part}) · 학습 구간 {self.s}~{self.e}")

    # ------------------------------------------------------------ 추적 · 저장
    def run_track(self):
        if self.busy or not any(self.keys.values()):     # 추적 중에 고친 것은 on_tracked 가 다시 추적한다
            return
        self.busy = True
        self.update_guide()
        ep, keys, hfov = self.ep, {m: dict(k) for m, k in self.keys.items()}, self.hfov()
        self.track_keys = keys

        def work():
            try:
                lab, boxes = L.build(ep, keys, hfov)
                self.tracked.emit(ep, lab, boxes)
            except Exception as ex:
                self.tracked.emit(ep, None, str(ex))
        threading.Thread(target=work, daemon=True).start()

    def hfov(self):
        if self.meta.get("source") != "real":
            return L.HFOV_DEG
        from common_pkg import vehicle as V
        return float(V.load_config().get("camera_hfov_deg", L.HFOV_DEG))

    def on_tracked(self, ep, lab, boxes):
        self.busy = False
        if ep != self.ep or self.track_keys != self.keys:    # 추적하는 사이 에피소드를 넘겼거나 표시를 고쳤다 → 지금 것으로 다시
            self.run_track()
            self.update_guide()
            return
        if lab is None:
            self.status.setText(f"추적 실패: {boxes}")
            return
        self.lab, self.boxes, self.stale = lab, {m: boxes.get(m, {}) for m in self.models}, False
        self.show_frame(self.k)
        self.select(self.sel)

    def save(self, advance=True):
        miss = [NAMES.get(m, m) for m in self.models if not any(v for v in self.keys[m].values())]
        if miss or self.busy:
            self.status.setText("저장 안 함: " + ("추적 중입니다" if self.busy else "상자가 없는 물체 " + ", ".join(miss)))
            return
        if self.stale or self.lab is None:
            self.lab, boxes = L.build(self.ep, self.keys, self.hfov())
            self.boxes, self.stale = boxes, False
        L.save(self.ep, self.lab)
        self.dirty = False
        it = self.list.currentItem()
        for i in range(self.list.count()):
            if self.list.item(i).data(Qt.UserRole) == str(self.ep):
                self.mark(self.list.item(i))
        if advance and self.list.row(it) + 1 < self.list.count():
            self.list.setCurrentRow(self.list.row(it) + 1)
        else:
            self.status.setText("저장했습니다")

    def keyPressEvent(self, e):
        k, big = e.key(), 10 if e.modifiers() & Qt.ShiftModifier else 1
        if k in (Qt.Key_1, Qt.Key_2, Qt.Key_3):
            self.select(k - Qt.Key_1)
        elif k == Qt.Key_Z:
            self.slider.setValue(self.k - big)
        elif k == Qt.Key_X:
            self.slider.setValue(self.k + big)
        elif k == Qt.Key_A:
            self.slider.setValue(self.s)
        elif k == Qt.Key_Space:
            self.run_track()
        elif k == Qt.Key_S:
            self.save()
        else:
            super().keyPressEvent(e)


def main():
    import signal
    root = os.path.expanduser(sys.argv[1]) if len(sys.argv) > 1 else "data/episodes_offline"
    app = QApplication([])
    w = LabelStudio(root)
    w.show()
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    app.exec()


if __name__ == "__main__":
    main()
