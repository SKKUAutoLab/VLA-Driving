"""sant-vla Driving Studio 와 같은 화면 양식 (색·카드·버튼)."""

import re

from PySide6.QtCore import QSettings, Qt
from PySide6.QtWidgets import QFrame, QLabel, QPushButton, QToolBar, QVBoxLayout

STYLE = """
QMainWindow, QWidget { background: #0b1220; color: #e5edf8;
  font-family: 'Noto Sans CJK KR', 'DejaVu Sans'; font-size: 12px; }
QFrame#card { background: #111c2c; border: 1px solid #243247; border-radius: 12px; }
QFrame#card QLabel { background: transparent; border: none; }
QLabel#muted { color: #8c9db5; font-size: 11px; }
QLabel#section { font-size: 13px; font-weight: 700; }
QLabel#metric { font-size: 15px; font-weight: 600; }
QLabel#sentence { font-size: 15px; font-weight: 700; color: #6de3ce; }
QLabel#status { color: #6de3ce; padding: 6px 10px; background: #142d32; border-radius: 8px; }
QLabel#warn { color: #ffcf8a; padding: 6px 10px; background: #3a2a14; border-radius: 8px; }
QLabel#rec { color: #ffb8bd; padding: 6px 10px; background: #572633; border-radius: 8px;
  font-weight: 700; }
QPushButton { background: #1c2c42; border: 1px solid #30435d; border-radius: 7px;
  padding: 7px 12px; font-weight: 600; }
QPushButton:hover { background: #2b405d; border-color: #7895bb; }
QPushButton:pressed, QPushButton:checked { background: #255b65; border-color: #6de3ce; }
QPushButton:disabled { color: #65748b; background: #152033; }
QPushButton#primary { background: #67dfcb; color: #082322; border: none; }
QPushButton#stop { background: #572633; color: #ffb8bd; border: 1px solid #944451; }
QPushButton#target { background: #4d9fff; color: #061a33; border: none; min-width: 44px; }
QPushButton#target:checked { background: #ffcf4d; color: #332500; border: none; }
QLineEdit, QComboBox, QSpinBox { background: #0c1626; border: 1px solid #354960;
  border-radius: 9px; padding: 7px; selection-background-color: #296d75; }
QLineEdit:focus { border-color: #6de3ce; }
QTextBrowser, QPlainTextEdit { background: #111c2c; border: none; padding: 8px; }
QProgressBar { background: #243247; border: 1px solid #354960; border-radius: 6px; min-height: 14px; }
QProgressBar::chunk { background: #67dfcb; border-radius: 5px; }
QSplitter::handle { background: #0b1220; width: 8px; height: 8px; }
QTabWidget::pane { border: none; }
QTabBar::tab { background: #111c2c; padding: 9px 14px; color: #8c9db5; }
QTabBar::tab:selected { color: #6de3ce; border-bottom: 2px solid #6de3ce; }
QScrollBar:vertical { background: #111c2c; width: 7px; }
QScrollBar::handle:vertical { background: #354960; border-radius: 3px; min-height: 25px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
"""


def label(text, name=None):
    result = QLabel(text)
    if name:
        result.setObjectName(name)
    return result


def card(title, subtitle=None):
    frame = QFrame()
    frame.setObjectName("card")
    layout = QVBoxLayout(frame)
    layout.setContentsMargins(14, 12, 14, 12)
    layout.setSpacing(8)
    layout.addWidget(label(title, "section"))
    if subtitle:
        info = label(subtitle, "muted")
        info.setWordWrap(True)
        layout.addWidget(info)
    return frame, layout


FONT_SCALE_MIN = 90
FONT_SCALE_MAX = 200
FONT_SCALE_STEP = 10
FONT_SCALE_PRESETS = (100, 150, 200)


def scaled_style(percent):
    """Scale every explicit font size in the shared stylesheet, without changing colors or camera geometry."""
    return re.sub(r"font-size:\s*(\d+)px", lambda m: f"font-size: {round(int(m[1]) * percent / 100)}px", STYLE)


def install_font_controls(window):
    """Add persistent, window-wide text-size controls (shared by every studio)."""
    settings = QSettings("VLA-Driving", "appearance")
    try:
        initial = int(settings.value("font_scale", 100))
    except (TypeError, ValueError):
        initial = 100
    bar = QToolBar("글자 크기", window)
    bar.setObjectName("font_scale_toolbar")
    bar.setMovable(False)
    bar.setFloatable(False)
    window.addToolBar(Qt.TopToolBarArea, bar)
    title = QLabel("글자 크기")
    smaller = QPushButton("A−")
    larger = QPushButton("A+")
    preset = QPushButton("100%")
    smaller.setToolTip("전체 GUI 글자 크기 줄이기")
    larger.setToolTip("전체 GUI 글자 크기 키우기")
    preset.setToolTip("글자 크기 빠른 변경: 100% → 150% → 200% → 100%")
    for widget in (title, smaller, preset, larger):
        bar.addWidget(widget)
    for button in (smaller, preset, larger):
        button.setFocusPolicy(Qt.NoFocus)

    def apply(percent):
        percent = max(FONT_SCALE_MIN, min(FONT_SCALE_MAX, int(percent)))
        window.ui_font_scale = percent
        window.setStyleSheet(scaled_style(percent))
        preset.setText(f"{percent}%")
        # QToolBar's widget actions can retain their original size after a style change.
        # Reserve the measured text width so high zoom levels never crop the controls.
        for widget in (title, smaller, preset, larger):
            widget.setMinimumSize(0, 0)
            widget.ensurePolished()
            metrics = widget.fontMetrics()
            pad_x, pad_y = (32, 18) if isinstance(widget, QPushButton) else (8, 4)
            widget.setMinimumSize(metrics.horizontalAdvance(widget.text()) + pad_x,
                                  metrics.height() + pad_y)
            widget.updateGeometry()
        bar.updateGeometry()
        smaller.setEnabled(percent > FONT_SCALE_MIN)
        larger.setEnabled(percent < FONT_SCALE_MAX)
        settings.setValue("font_scale", percent)
        settings.sync()
        hook = getattr(window, "on_ui_font_scale", None)
        if hook:
            hook(percent)

    smaller.clicked.connect(lambda: apply(window.ui_font_scale - FONT_SCALE_STEP))
    larger.clicked.connect(lambda: apply(window.ui_font_scale + FONT_SCALE_STEP))
    def cycle_preset():
        apply(next((v for v in FONT_SCALE_PRESETS if v > window.ui_font_scale), FONT_SCALE_PRESETS[0]))

    preset.clicked.connect(cycle_preset)
    apply(initial)
    return bar
