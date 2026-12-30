"""수집 GUI 를 열기 전에 시뮬 / 실차를 고르는 창.   python3 -m studio_pkg.collect_choice

고른 쪽의 수집 옵션을 표준 출력에 한 줄로 낸다 (gui/collect_studio.sh 가 읽는다). 그냥 닫으면 종료 코드 1.
"""
import sys

from PySide6.QtCore import QSettings, Qt
from PySide6.QtGui import QKeySequence, QShortcut
from PySide6.QtWidgets import QApplication, QHBoxLayout, QPushButton, QSizePolicy, QVBoxLayout, QWidget

from studio_pkg.ui.style import FONT_SCALE_MAX, FONT_SCALE_MIN, label, scaled_style

# 색은 학습 스튜디오의 시뮬 · 실차 버튼과 같다
CHOICES = (
    ("시뮬", "온라인 과정\n1·2차선 주행과 차선 변경", "--course online", "#4d9fff", "#061a33"),
    ("실차", "오프라인 과정\n2차선 주행과 물체 이동", "--course offline --real", "#ffcf4d", "#332500"),
)


class CollectChoice(QWidget):
    def __init__(self):
        super().__init__()
        self.args = None
        self.setWindowTitle("VLA Studio · 데이터 수집")
        try:
            percent = int(QSettings("VLA-Driving", "appearance").value("font_scale", 100))
        except (TypeError, ValueError):
            percent = 100
        percent = max(FONT_SCALE_MIN, min(FONT_SCALE_MAX, percent))       # 다른 창에서 고른 글자 크기를 따른다
        self.setStyleSheet(scaled_style(percent))
        lay = QVBoxLayout(self)
        lay.setContentsMargins(28, 24, 28, 24)
        lay.setSpacing(16)
        title = label("어디에서 데이터를 수집할까요?", "sentence")
        title.setAlignment(Qt.AlignCenter)
        lay.addWidget(title)
        row = QHBoxLayout()
        row.setSpacing(16)
        self.buttons = []
        for name, info, args, back, text in CHOICES:
            column = QVBoxLayout()
            b = QPushButton(name)
            b.setStyleSheet(f"QPushButton {{ background: {back}; color: {text}; border: 2px solid {back}; "
                            f"font-size: {round(22 * percent / 100)}px; font-weight: 700; }}"
                            "QPushButton:hover, QPushButton:focus { border-color: #ffffff; }")
            b.setMinimumSize(round(200 * percent / 100), round(90 * percent / 100))
            b.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
            b.clicked.connect(lambda _=False, a=args: self.choose(a))
            note = label(info, "muted")
            note.setAlignment(Qt.AlignCenter)
            column.addWidget(b, 1)
            column.addWidget(note)
            row.addLayout(column, 1)
            self.buttons.append(b)
        lay.addLayout(row, 1)
        QShortcut(QKeySequence(Qt.Key_Escape), self, self.close)

    def choose(self, args):
        self.args = args
        self.close()


def main():
    app = QApplication(sys.argv)
    w = CollectChoice()
    w.show()
    app.exec()
    if w.args is None:
        sys.exit(1)
    print(w.args)


if __name__ == "__main__":
    main()
