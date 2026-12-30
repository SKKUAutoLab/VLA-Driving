"""데이터 수집 GUI (sant-vla Driving Studio 양식, 2026-10-15).   ros2 run studio_pkg collect_studio [--no-sim]

    ┌──────────── 01 Simulation (Gazebo 3D) ────────────┐ ┌ 사이드바 ─────────────────┐
    ├── 02 BEV 지도 ──────┬── 03 차량 카메라 ────────────┤ │ 연결·지표·시점·출발 위치   │
    │ 물체 놓기/옮기기/지우기 │ 전방(클릭=수동주행) · 탑뷰   │ │ 물체                       │
    └─────────────────────┴──────────────────────────────┘ │ 학습 녹화 (문장·녹화)      │
                                                             │ 수집 현황                  │
                                                             └────────────────────────────┘
학생이 하는 일
  1. 지도에 물체를 놓는다: [지도에 추가] → 지도 클릭. 물체 클릭 = 선택, 드래그 = 이동, Delete = 제거.
  2. 문장을 고르거나 직접 쓴다 → 녹화되는 모든 스텝에 이 문장이 붙는다 (학습 때 모델이 듣는 문장).
  3. 전방 카메라를 클릭하면 수동주행: W 가속, S 감속, A/D 조향, Space 급정지.
     카메라를 클릭한 상태에서 R = 녹화 시작, Enter = 저장, Backspace = 폐기.
     수동주행 중 1 / 2 = 멈추지 않고 1차선 / 2차선 문장으로 바꾼다 (녹화는 이어서).
  4. (시뮬) 온라인 과정의 [차선변경 수집] 칸은 바퀴 수만 정하면 운전 · 녹화를 혼자 한다. 1 · 2차선 주행은 수동으로 모은다.

이 창은 정책을 실행하지 않는다 (모델이 운전한 행동이 학습 데이터에 섞이지 않게 테스트 GUI 와 분리).
"""

import glob
import json
import math
import os
import random
import re
import subprocess
import threading
import time

from PySide6.QtCore import QEvent, QObject, QSettings, Qt, QTimer, Signal
from PySide6.QtWidgets import (QApplication, QCheckBox, QComboBox, QGridLayout,
                               QHBoxLayout, QInputDialog, QLineEdit, QMainWindow, QPushButton, QScrollArea,
                               QSplitter, QTextBrowser, QVBoxLayout, QWidget)

from common_pkg import commands as C
from data_collection_pkg import dataset
from common_pkg.drive_logic import MAX_YAW_RATE, STEER_RATE, STEER_RETURN, approach
from studio_pkg.ui import i18n
from studio_pkg.ui.drive_widgets import BevView, DriveCameraView
from studio_pkg.ui.style import STYLE, card, label, install_font_controls
from studio_pkg.ui.widgets import CameraView, ros_image_to_qimage

DATA_DIR = C.collection_data_dir("sim")
# 놓은 물체 목록. 창을 다시 열어도 시뮬에 남은 물체를 알고 지울 수 있게 파일로 둔다
# (10-15: 메모리에만 두었더니 창을 다시 띄운 뒤 '지우기'가 이전 물체를 못 지웠다).
REGISTRY = str(C.DATA_DIR / "log" / "objects.json")
ENTITY_PREFIXES = ("obj", "goto_target")
LANESTOP_LAP_M = 148.0     # 11-04 lst: 2차선 한 바퀴 길이
LANESTOP_MARGIN_M = 12.0   # 출발 · 끝에서 이만큼은 정지 안 함
LANESTOP_PER_LAP = 3
LANESTOP_HOLD_S = 6.0      # 선 뒤 기다리는 시간. standstill_s 상한(3.5 s)보다 길게
PRESETS = ("Drive in lane 2 at normal speed.", "Go to the object.", "Stop.")


def load_sentence_groups():
    """config/sentences.json: 같은 뜻 다른 표현 묶음 (train 표현은 학습용, test 표현은 시험용)."""
    from pathlib import Path
    candidates = [Path(__file__).resolve().parents[1] / "config" / "sentences.json"]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(Path(get_package_share_directory("studio_pkg")) / "config" / "sentences.json")
    except Exception:
        pass
    for path in candidates:
        if path.exists():
            return json.loads(path.read_text())["groups"]
    return [{"key": "preset", "ko": "기본", "train": list(PRESETS), "test": []}]
MODEL_LABEL = {"go_cone_red": "빨간 꼬깔", "go_cone_blue": "파란 꼬깔", "ob_box": "상자", "ob_barrel": "드럼통",
               "go_chair": "의자", "go_hydrant": "소화전", "go_trashbin": "쓰레기통", "go_dino_5": "공룡",
               "go_triceratops": "로봇", "ob_person": "사람", "go_dog": "강아지 인형", "go_horse": "말",
               "go_cone_yellow": "노란 꼬깔", "go_cone_white": "흰 꼬깔", "ob_barrier": "바리케이드",
               "parked_car": "차", "go_person": "성인 남성", "go_person_female": "성인 여성"}
REAL_OBJECT_PRESETS = {"parked_car": "car", "go_cone_red": "red cone", "go_person": "person"}
BOOK_PWM_STEP = 10
BOOK_PWM_MAX = 250

FORWARD_MAX = 3.0                 # m/s, 수동주행 W
REVERSE_MAX = FORWARD_MAX         # m/s, 수동주행 S (10-16 사용자: 1.0 은 너무 느림 → 전진과 같게). 녹화 중에는 후진 금지 (후진을 배우면 안 되므로)
STOP_BEARING = 27.0               # 오라클 목표물 정지 방위 (oracle.STOP_BEARING_DEG 와 같음)
FOLLOW_OFFSET = (0.0, 7.0, 8.5)   # 차량 추적 시점: 프리우스 로컬 (+X 왼쪽, +Y 뒤, Z 위). 10-15: 앞바퀴가 보이게 더 위에서


def gz(service, reqtype, req, timeout_ms=3000):
    from simulation_pkg.sim_tools import gz_bin
    try:
        out = subprocess.run([gz_bin(), "service", "-s", service, "--reqtype", reqtype,
                              "--reptype", "gz.msgs.Boolean", "--timeout", str(timeout_ms), "--req", req],
                             capture_output=True, text=True, timeout=timeout_ms / 1000 + 3)
    except subprocess.TimeoutExpired:
        return False
    return "data: true" in out.stdout


def quat(yaw):
    return f"orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}"


class Bus(QObject):
    message = Signal(str)
    synced = Signal(object)           # 시작할 때 시뮬에서 읽은 물체 목록
    object_yaw = Signal(str, float)
    add_failed = Signal(str)          # 만들기에 실패한 entity — 목록에서 뺀다


# 11-16 실습 과정 (--course online | offline). None = 지금까지의 연구용 수집 화면 그대로
COURSE = None


def oracle_names():
    """COURSE_ORACLE_NAMES="go_cone_red=red cone,ob_box=box,parked_car=car,go_person=person,go_dog=doll" → {모델: 이름}.
    없으면 과정 설정의 이름 (오프라인), 그것도 없으면 {} (점 목표 수집)."""
    text = os.environ.get("COURSE_ORACLE_NAMES", "")
    if text:
        return dict(p.split("=", 1) for p in text.split(","))
    return dict((COURSE or {}).get("oracle_names", {}))


def standoff_jitter():
    """COURSE_ORACLE_STANDOFF_JITTER=0.5 → 에피소드마다 정지 거리를 ±0.5 m 안에서 무작위 (물체 크기 하나에 정지를 외우지 않게)."""
    j = float(os.environ.get("COURSE_ORACLE_STANDOFF_JITTER", "0") or 0)
    return random.uniform(-j, j) if j else 0.0


def oracle_k():
    """이름 수집 장면 하나의 물체 수."""
    return int(os.environ.get("COURSE_ORACLE_K", (COURSE or {}).get("oracle_k", 3)))


class CollectStudio(QMainWindow):
    TITLE = "VLA Studio · 데이터 수집"
    STEP_MANUAL_CONTROLS = True
    METRIC4 = "녹화"                      # 상태 칸 네 번째 지표 (테스트 GUI 는 '정책 지연')

    def __init__(self, link, use_sim=True):
        super().__init__()
        i18n.install()                    # 11-18 한영 전환: 위젯 글은 한국어로 쓰고 영어일 때 바꿔 보인다
        self.link = link
        self.use_sim = use_sim
        self.sentence = PRESETS[0]
        self.manual = False
        self.step_manual_controls = self.STEP_MANUAL_CONTROLS
        from common_pkg import vehicle as V
        self.vcfg = V.load_config()
        if use_sim:                       # 시뮬은 255 까지. 실차는 vehicle.json 의 pwm_max
            self.vcfg["pwm_max"] = 255
        if self.step_manual_controls:
            # 최고 속도를 넘는 값은 쌓이지 않게
            self.manual_pwm_limit = (V.speed_pwm(C.SIM_MAX_SPEED, self.vcfg) if use_sim
                                     else min(BOOK_PWM_MAX, int(self.vcfg["pwm_max"])))
        self.manual_pwm = 0
        self.manual_steer_step = 0
        self.expr_turn = {}               # 1 · 2 키로 바꾸는 차선 문장의 표현 차례 (lane_sentence)
        self.v = self.w = 0.0
        self.objects = []                 # [{"entity", "model", "x", "y", "label"}] — GUI 스레드에서만
        self.next_id = 1
        self.last_obj = None              # 정지 안내용: 마지막으로 놓은 물체
        self.placer = None
        self.last_instruction_pub = 0.0
        self.bus = Bus()
        self.bus.message.connect(lambda t: self.footer.setText(t))
        self.bus.synced.connect(self.on_synced)
        self.bus.add_failed.connect(self.on_add_failed)
        self.bus.object_yaw.connect(self.update_object_yaw)
        self.gz_lock = threading.Lock()

        self.setWindowTitle(self.TITLE + (f" · {COURSE['title']}" if COURSE else ""))
        self.resize(1540, 960)
        self.setMinimumSize(1080, 780)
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
        if use_sim and os.environ.get("COURSE_GAZEBO_GUI", "1") == "1":
            from ament_index_python.packages import get_package_share_directory
            from studio_pkg.ui.gazebo_panel import GazeboPanel
            scene, scene_layout = card("01  Simulation")
            self.gazebo = GazeboPanel(os.path.join(get_package_share_directory("simulation_pkg"),
                                                   "gui", "studio_gazebo.config"))
            self.gazebo.setMinimumHeight(260)
            self.gazebo.ready.connect(lambda: QTimer.singleShot(800, lambda: self.view("top")))
            scene_layout.addWidget(self.gazebo, 1)
            left.addWidget(scene)

        lower = QSplitter(Qt.Horizontal)
        lower.setChildrenCollapsible(False)
        bev_card, bev_layout = card("03  BEV · 지도", "휠 = 확대 · 물체 끌기 = 이동 · Delete = 제거")
        tools = QHBoxLayout()
        follow = QPushButton("차량 중심")
        follow.setCheckable(True)
        follow.toggled.connect(lambda on: setattr(self.bev, "follow", on))
        whole = QPushButton("전체 지도")
        whole.clicked.connect(lambda: (follow.setChecked(False), self.bev.reset_view()))
        rotate = QPushButton("지도 회전")
        rotate.clicked.connect(lambda: (setattr(self.bev, "rotated", not self.bev.rotated), self.bev.update()))
        for b in (follow, whole, rotate):
            tools.addWidget(b)
        self.entity_rotation_buttons = []
        if use_sim:
            for text, angle in (("↶ 15°", 15), ("↷ 15°", -15)):
                button = QPushButton(text)
                button.setToolTip("지도에서 선택한 자차 또는 물체 회전")
                button.setEnabled(False)
                button.clicked.connect(lambda _checked, delta=angle: self.rotate_selected(delta))
                tools.addWidget(button)
                self.entity_rotation_buttons.append(button)
        tools.addStretch()
        bev_layout.addLayout(tools)
        from simulation_pkg.sim_tools import load_track_lanes
        self.bev = BevView(load_track_lanes())
        if use_sim:
            self.bev.ego_move.connect(self.move_ego)
            self.bev.setToolTip("자차나 물체를 드래그해 이동하고, 선택한 뒤 ↶ / ↷ 버튼으로 회전합니다.")
        self.bev.obstacle_add.connect(self.obstacle_add)
        self.bev.obstacle_move.connect(self.obstacle_move)
        self.bev.obstacle_remove.connect(self.obstacle_remove)
        self.bev.obstacle_selected.connect(self.on_selected)
        bev_layout.addWidget(self.bev, 1)

        # 11-24 사용자: 라이다 칸이 빠진 빈자리에 차량 위 탑뷰 (시뮬 /ego_top_camera, 화면용 · 모델 입력 아님)
        cam_card, cam_layout = card("02  차량 카메라", "전방 = 모델 입력 · 클릭 = 수동주행")
        row = QHBoxLayout()
        self.camera = DriveCameraView()
        self.camera.limit_width_to_frame = not use_sim
        self.camera.note = "전방"
        self.camera.drive_focus.connect(self.set_manual)
        self.camera.record_key.connect(self.record_action)
        self.camera.lane_key.connect(self.manual_lane)
        if self.step_manual_controls:
            self.camera.speed_step.connect(self.change_manual_speed)
            self.camera.steer_step.connect(self.change_manual_steering)
            self.camera.space_pressed.connect(self.manual_space_pressed)
            self.camera.setToolTip("클릭하면 수동주행: W/S 속도 단계 · A/D 조향 단계 · Space 즉시 정지\n"
                                   "R 녹화 시작 · Enter 저장 · Backspace 폐기 · Esc 해제")
        self.top_view = CameraView("탑뷰")
        row.addWidget(self.camera, 1)
        row.addWidget(self.top_view, 1)
        if not use_sim:                          # 실차에는 탑뷰 카메라 · 위치가 없다
            self.top_view.hide()
            bev_card.hide()
        cam_layout.addLayout(row, 1)
        lower.addWidget(cam_card)
        lower.addWidget(bev_card)                # 11-06 사용자: 지도를 카메라 오른쪽으로 (물체 칸과 가깝게)
        lower.setSizes([760, 380])
        left.addWidget(lower)
        if self.gazebo is not None:
            left.setSizes([560, 360])
        main.addWidget(left)

        sidebar = QWidget()
        side = QVBoxLayout(sidebar)
        side.setContentsMargins(0, 0, 0, 0)
        side.setSpacing(8)
        self.build_status(side)
        if not use_sim:
            self.build_vehicle(side)
        if use_sim and (not COURSE or COURSE["objects"]):   # 온라인 실습(차선만) · 실차(물체를 트랙에 직접 놓음)는 지도 물체 칸이 없다
            self.build_objects(side)
        if COURSE and COURSE.get("oracle_names"):  # 11-25 물체 이름 학습: 시뮬 · 실차 같은 칸
            self.build_layout(side)
        self.build_record(side)
        if use_sim:
            self.build_oracle(side)
        self.build_summary(side)
        side.addStretch()
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        scroll.setMinimumWidth(410)
        scroll.setStyleSheet("QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; }")
        scroll.setWidget(sidebar)
        main.addWidget(scroll)
        main.setSizes([1100, 430])
        root.addWidget(main, 1)
        self.footer = label("카메라 클릭 = 수동주행 · R = 녹화", "muted")
        root.addWidget(self.footer)
        self.fill_expressions()                  # 첫 묶음의 첫 [학습] 표현 (footer 가 있어야 함)

        QApplication.instance().installEventFilter(self)
        self.publish_instruction()
        self.refresh_summary()
        if use_sim:
            threading.Thread(target=self.sync_from_sim, daemon=True).start()
            # COURSE_ORACLE_AUTOSTART="2차선 바퀴,목표물[,정지 바퀴,1차선 바퀴,차선변경 바퀴]" — 창을 띄우고 10초 뒤 오라클 수집을 자동으로 시작 (원격 실행용)
            auto = os.environ.get("COURSE_ORACLE_AUTOSTART", "")
            if auto:
                vals = [int(v) for v in auto.split(",")]      # 11-04: 세 번째 값 = 정지 바퀴 (lst)
                self.or_laps.setValue(vals[0])
                self.or_goto.setValue(vals[1])
                self.or_stop.setValue(vals[2] if len(vals) > 2 else 0)
                self.or_lane1.setValue(vals[3] if len(vals) > 3 else 0)      # 11-16: 네 번째 = 1차선 바퀴, 다섯 번째 = 차선변경 바퀴
                self.or_change.setValue(vals[4] if len(vals) > 4 else 0)
                QTimer.singleShot(10000, self.oracle_begin)
        self.last_image_wall = 0.0
        self.last_tick = time.monotonic()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(int(1000 / C.CONTROL_HZ))
        install_font_controls(self)
        i18n.apply(self)

    def toggle_lang(self):
        """[한국어 | English] 전환. 화면 글 전체를 바꾼다 (모델에 넣는 문장은 바꾸지 않는다)."""
        i18n.set_lang("ko" if i18n.is_en() else "en", self)
        self.lang_button.setText("한국어" if i18n.is_en() else "English")

    # ================================================= 사이드바
    def build_status(self, side):
        head, lay = card("DATA COLLECTION")
        top = QHBoxLayout()
        self.connection = label("● 연결 대기", "warn")
        top.addWidget(self.connection, 1)
        self.lang_button = QPushButton("한국어" if i18n.is_en() else "English")     # 누르면 바뀔 언어를 보인다
        self.lang_button.setToolTip("화면 언어 전환 (한국어 ↔ English)")
        self.lang_button.clicked.connect(self.toggle_lang)
        top.addWidget(self.lang_button)
        stop = QPushButton("■ 정지")
        stop.setObjectName("stop")
        stop.clicked.connect(self.emergency_stop)
        top.addWidget(stop)
        lay.addLayout(top)
        grid = QGridLayout()
        grid.setHorizontalSpacing(14)
        self.metrics = {}
        for i, (key, title) in enumerate((("speed", "차량 속도"), ("drive", "운전"),
                                         ("safety", "안전"), ("rec", self.METRIC4))):
            grid.addWidget(label(title, "muted"), 2 * (i // 2), i % 2)
            value = label("—", "metric")
            self.metrics[key] = value
            grid.addWidget(value, 2 * (i // 2) + 1, i % 2)
        lay.addLayout(grid)
        if self.use_sim:
            sim_controls = [("시뮬레이션", (("일시정지", "pause"), ("재개", "play")))]
            if self.gazebo is not None:
                sim_controls.insert(0, ("시점", (("전체 탑뷰", "top"), ("차량 추적", "ego"))))
            for group, items in sim_controls:
                r = QHBoxLayout()
                r.addWidget(label(group, "muted"))
                for title, action in items:
                    b = QPushButton(title)
                    b.setStyleSheet("padding: 5px 8px;")
                    b.clicked.connect(lambda _=False, a=action: self.view(a))
                    r.addWidget(b)
                r.addStretch()
                lay.addLayout(r)
            r = QHBoxLayout()
            r.addWidget(label("출발 위치", "muted"))
            for lane in C.LANES:
                b = QPushButton(f"{lane}차선 출발선")
                b.setStyleSheet("padding: 5px 8px;")
                b.clicked.connect(lambda _=False, l=lane: self.reset(l))
                r.addWidget(b)
            r.addStretch()
            lay.addLayout(r)
        side.addWidget(head)

    # ---- 11-25 실차: 시리얼 상태와 수동 최고 속도
    def build_vehicle(self, side):
        from common_pkg import vehicle as V
        box, lay = card("실차", "조향 + = 오른쪽 · PWM 은 모터 세기")
        self.vehicle_status = label("● 실차 노드 대기", "warn")
        self.vehicle_status.setWordWrap(True)
        lay.addWidget(self.vehicle_status)
        self.vehicle_value = label("—", "muted")
        self.vehicle_value.setWordWrap(True)
        lay.addWidget(self.vehicle_value)
        if self.step_manual_controls:
            lay.addWidget(label(f"W/S · PWM 10씩 변경 · 상한 {self.manual_pwm_limit}", "muted"))
        else:
            r = QHBoxLayout()
            r.addWidget(label("수동 속도 (W)", "muted"))
            self.manual_speed = QComboBox()
            for key, v in C.SPEED_TIERS.items():
                pwm = abs(V.to_serial(v, 0.0, self.vcfg)[1])
                self.manual_speed.addItem(f"{C.SPEED_LABEL_KO[key]} · PWM {pwm}", v)
            i = list(C.SPEED_TIERS).index(self.vcfg.get("manual_speed", "normal"))
            self.manual_speed.setCurrentIndex(i)
            r.addWidget(self.manual_speed, 1)
            lay.addLayout(r)
        side.addWidget(box)

    def update_vehicle(self, snap, now):
        st = snap["vehicle"]
        alive = now - snap["vehicle_wall"] < 1.0
        reason = {"ok": "", "booting": "아두이노 준비 중", "release_key": "키를 떼면 준비됩니다", "no_command": "명령 없음",
                  "cmd_timeout": "명령 끊김 · 정지", "no_reverse": "모델 후진 막음"}.get(st.get("reason"), st.get("reason"))
        if not alive:
            text, ok = "● 실차 노드 없음", False
        elif not st.get("connected"):
            text, ok = f"● 시리얼 안 됨 · {st.get('error', '')}", False
        elif st.get("flags"):
            text, ok = f"● 차 이상 · {st['flags']}", False
        elif reason:
            text, ok = f"● {reason}", False
        elif st.get("car") is None:
            text, ok = "● 연결됨 · 차에서 오는 값 없음 (끊김 정지가 없는 아두이노 코드일 수 있음)", False
        else:
            text, ok = f"● 연결됨 · {st.get('port')} {st.get('baud')}", True
        self.vehicle_status.setText(text)
        style_name = "status" if ok else "warn"
        if self.vehicle_status.objectName() != style_name:
            self.vehicle_status.setObjectName(style_name)
            self.vehicle_status.style().polish(self.vehicle_status)
        car = st.get("car") or {}
        self.vehicle_value.setText(
            f"보냄: 조향 {st.get('steer', 0):+d} · PWM {st.get('left', 0)} / {st.get('right', 0)}"
            + (f"\n차: 조향 {car['steer_now']:+d} · 가변저항 {car['pot']}" if car else "") if alive else "—")

    def build_objects(self, side):
        box, lay = card("물체", "[지도에 추가] → 지도 클릭")
        if self.use_sim:
            from simulation_pkg import goto_objects as G
            self.G = G
            r = QHBoxLayout()
            self.model_box = QComboBox()
            for model in G.TRAIN_MODELS:
                self.model_box.addItem(MODEL_LABEL.get(model, model), model)
            for model in G.TEST_MODELS:
                if model == "ob_person":
                    continue
                self.model_box.addItem(MODEL_LABEL.get(model, model), model)
            for model in ("parked_car", "go_person", "go_person_female"):
                self.model_box.addItem(MODEL_LABEL[model], model)
            r.addWidget(self.model_box, 1)
            self.place_button = QPushButton("지도에 추가")
            self.place_button.setCheckable(True)
            self.place_button.toggled.connect(
                lambda on: self.bev.set_place_model(self.model_box.currentData() if on else None))
            self.bev.place_done.connect(lambda: self.place_button.setChecked(False))
            r.addWidget(self.place_button)
            lay.addLayout(r)
            r = QHBoxLayout()
            self.remove_button = QPushButton("선택 제거")
            self.remove_button.setEnabled(False)
            self.remove_button.clicked.connect(self.remove_selected)
            r.addWidget(self.remove_button)
            clear = QPushButton("전부 치우기")
            clear.clicked.connect(self.clear_objects)
            r.addWidget(clear)
            rnd = QPushButton("앞 잔디에 무작위")
            rnd.setToolTip("차 앞 잔디에 물체 하나")
            rnd.clicked.connect(self.place_random)
            r.addWidget(rnd)
            lay.addLayout(r)
            self.obj_info = label("물체 없음", "muted")
            self.obj_info.setWordWrap(True)
            lay.addWidget(self.obj_info)
            self.random_queue = []
        else:
            lay.addWidget(label("실제 차량: 물체는 트랙에 직접 놓습니다.", "muted"))
        side.addWidget(box)

    # ---- 11-25 물체 에피소드 (시뮬 · 실차 같은 방식): 놓은 물체와 목표를 적는다. 방향 정답은 녹화 뒤 ./gui/label_studio.sh 에서
    def build_layout(self, side):
        box, lay = card("물체 에피소드", "놓은 물체를 왼쪽부터 · 목표를 고르면 문장이 들어감")
        self.layout_on = QCheckBox("이 녹화는 물체 에피소드")
        self.layout_on.toggled.connect(lambda _on: self.layout_changed())
        lay.addWidget(self.layout_on)
        r = QHBoxLayout()
        self.slots = []
        self.layout_names = REAL_OBJECT_PRESETS | dict(COURSE["oracle_names"])
        self.layout_labels = dict(MODEL_LABEL)
        if not self.use_sim:
            self.layout_labels["go_cone_red"] = "꼬깔"
            self.layout_labels["go_person"] = "사람"       # 실차는 여러 사람 (남녀 · 옷차림) 이 번갈아 선다. 문장은 어차피 "person"
            settings = QSettings("VLA-Driving", "collection_objects")
            for noun in settings.value("names", [], type=list):
                self.layout_names[noun] = noun
        for name in ("왼쪽", "가운데", "오른쪽"):
            cb = QComboBox()
            cb.addItem(f"{name} 없음", None)
            for model in self.layout_names:
                cb.addItem(self.layout_labels.get(model, model), model)
            cb.activated.connect(lambda _i: self.layout_selection_changed())
            self.slots.append(cb)
            r.addWidget(cb, 1)
        lay.addLayout(r)
        r = QHBoxLayout()
        r.addWidget(label("목표", "muted"))
        self.target_box = QComboBox()
        self.target_box.activated.connect(lambda _i: self.layout_selection_changed(target_only=True))
        r.addWidget(self.target_box, 1)
        lay.addLayout(r)
        if not self.use_sim:
            add_object = QPushButton("물체 추가")
            add_object.clicked.connect(self.add_layout_object)
            lay.addWidget(add_object)
        self.layout_info = label("물체를 고르면 물체 녹화가 자동으로 켜집니다.", "muted")
        self.layout_info.setWordWrap(True)
        lay.addWidget(self.layout_info)
        side.addWidget(box)

    def add_layout_object(self):
        text, accepted = QInputDialog.getText(self, "물체 추가", "영어 물체 이름 (예: bucket)")
        if not accepted:
            return
        noun = " ".join(text.lower().split())
        if not re.fullmatch(r"[a-z][a-z0-9-]*(?: [a-z0-9][a-z0-9-]*)*", noun) or len(noun) > 60:
            self.layout_info.setText("영어 물체 이름을 입력하세요 (예: bucket).")
            return
        if noun in self.layout_names.values():
            self.layout_info.setText(f"{noun}은 이미 목록에 있습니다.")
            return
        self.layout_names[noun] = noun
        settings = QSettings("VLA-Driving", "collection_objects")
        settings.setValue("names", [*settings.value("names", [], type=list), noun])
        for cb in self.slots:
            cb.addItem(noun, noun)
        self.layout_info.setText(f"{noun} 추가됨 · 왼쪽, 가운데, 오른쪽 목록에서 선택하세요.")

    def layout_models(self):
        return [cb.currentData() for cb in self.slots if cb.currentData()]

    def layout_selection_changed(self, target_only=False):
        # 배치를 선택하면 체크박스를 따로 누르지 않아도 물체 녹화로 전환한다.
        if self.layout_models() and not self.layout_on.isChecked():
            self.layout_on.setChecked(True)
        elif target_only:
            self.layout_sentence()
        else:
            self.layout_changed()

    def layout_changed(self):
        now = self.target_box.currentData()
        self.target_box.clear()
        for m in self.layout_models():
            self.target_box.addItem(self.layout_labels.get(m, m), m)
        i = self.target_box.findData(now)
        self.target_box.setCurrentIndex(max(0, i) if self.target_box.count() else -1)
        self.layout_sentence()

    def layout_counts(self):
        """지금까지 저장한 물체 에피소드: {목표: 수}."""
        out = {}
        for ep in dataset.iter_episodes(dataset.mission_dir(DATA_DIR, dataset.mission_name(self.mission.text()))):
            try:
                p = dataset.episode_metadata(ep).get("point")
            except ValueError:
                continue
            if p:
                out[p.get("target_model")] = out.get(p.get("target_model"), 0) + 1
        return out

    def layout_sentence(self):
        """목표에 맞는 문장. 표현 5 가지를 저장한 수에 따라 차례로 (오라클 수집과 같은 문장 꼴)."""
        t = self.target_box.currentData()
        if not self.layout_on.isChecked() or not t:
            self.layout_info.setText("물체 이동 녹화는 배치와 목표를 선택하세요." if self.layout_on.isChecked()
                                     else "물체 녹화 꺼짐")
            return
        n = self.layout_counts()
        # 수동 수집은 실차와 시뮬에서 동일한 명령 문장 사용.
        self.set_sentence(f"Go to the {self.layout_names[t]}.")
        self.layout_info.setText("저장한 수: " + " · ".join(
            f"{self.layout_labels.get(m, m)} {n.get(m, 0)}" for m in self.layout_models()
        ))

    def layout_point(self):
        """→ (meta["point"] 또는 None, 시작하면 안 되는 이유)."""
        if not getattr(self, "layout_on", None) or not self.layout_on.isChecked():
            return None, ""
        models, t = self.layout_models(), self.target_box.currentData()
        if not models:
            return None, "놓은 물체를 고르세요"
        if len(set(models)) != len(models):
            return None, "같은 물체가 두 번 있습니다"
        if not t:
            return None, "목표를 고르세요"
        words = {self.layout_names[t], COURSE["oracle_alt"].get(t, self.layout_names[t])}
        others = [self.layout_names[m] for m in models if m != t]
        text = C.normalize_instruction(self.sentence)
        match = lambda word: re.search(rf"(?<!\w){re.escape(word)}(?!\w)", text)
        matches = [m for word in sorted(words) for m in [match(word)] if m]
        if not matches:
            return None, f"문장에 목표 이름이 없습니다 ({' 또는 '.join(sorted(words))})"
        target_match = max(matches, key=lambda m: len(m.group()))
        remaining = text[:target_match.start()] + " " + text[target_match.end():]
        if any(re.search(rf"(?<!\w){re.escape(w)}(?!\w)", remaining) for w in others):
            return None, "문장에 다른 물체 이름이 있습니다"
        objects = [{"model": cb.currentData(), "noun": self.layout_names[cb.currentData()], "slot": s}
                   for s, cb in zip(("left", "center", "right"), self.slots) if cb.currentData()]
        if self.use_sim:
            # 지도에서 실제 배치한 물체 좌표를 함께 기록해야 프레임별 방위 생성 가능.
            if self.link.snapshot()["pose"] is None:
                return None, "시뮬 차량 위치 신호를 기다리세요"
            for obj in objects:
                matches = [o for o in self.objects if o["model"] == obj["model"]]
                if len(matches) != 1:
                    return None, f"지도에 {obj['noun']}을 정확히 하나 놓으세요"
                obj.update(x=matches[0]["x"], y=matches[0]["y"])
        return {"objects": objects, "target_model": t, "by": "gui"}, ""

    def build_record(self, side):
        box, lay = card("학습 녹화", "녹화에 지금 문장이 붙습니다")
        # 문장 묶음 (config/sentences.json): 같은 뜻의 여러 표현. [학습]/[시험] 표시.
        self.groups = load_sentence_groups()
        if COURSE:                                 # 과정의 문장 묶음만, 과정에 적힌 순서로 (학생은 문장을 직접 써도 된다)
            by_key = {g["key"]: g for g in self.groups}
            self.groups = [by_key[k] for k in COURSE["groups"] if k in by_key]
        r = QHBoxLayout()
        offline = COURSE is C.COURSES["offline"]
        if offline:
            preferred = [f"Go to the {noun}." for noun in REAL_OBJECT_PRESETS.values()]
            self.groups = [
                {**g, "train": list(dict.fromkeys(preferred + g["train"]))}
                if g["key"] == "goto_name" else g
                for g in self.groups
            ]
        r.addWidget(label("수집 과제" if offline else "문장 묶음", "muted"))
        self.group_box = QComboBox()
        for g in self.groups:
            task = "object" if g["key"] == "goto_name" else g["key"]
            title = dataset.OFFLINE_TASKS.get(task, g["ko"]) if offline else g["ko"]
            self.group_box.addItem(title, g["key"])
        r.addWidget(self.group_box, 1)
        lay.addLayout(r)
        r = QHBoxLayout()
        r.addWidget(label("표현", "muted"))
        self.expr_box = QComboBox()
        self.expr_box.activated.connect(lambda _i: self.set_sentence(self.expr_box.currentData()))
        r.addWidget(self.expr_box, 1)
        lay.addLayout(r)
        self.group_box.currentIndexChanged.connect(self.fill_expressions)
        self.random_expr = QCheckBox("[학습] 표현 무작위")
        self.random_expr.setToolTip("끄면 고른 표현만 씀 · [시험] 표현은 제외")
        lay.addWidget(self.random_expr)
        r = QHBoxLayout()
        self.sentence_edit = QLineEdit(self.sentence)
        self.sentence_edit.setPlaceholderText("학습 문장 (영어 권장)")
        self.sentence_edit.returnPressed.connect(lambda: self.set_sentence(self.sentence_edit.text()))
        r.addWidget(self.sentence_edit, 1)
        apply = QPushButton("문장 적용")
        apply.clicked.connect(lambda: self.set_sentence(self.sentence_edit.text()))
        r.addWidget(apply)
        lay.addLayout(r)
        self.sentence_label = label("", "sentence")
        self.sentence_label.setWordWrap(True)
        lay.addWidget(self.sentence_label)
        r = QHBoxLayout()
        r.addWidget(label("폴더 이름", "muted"))
        # 지난번 이름을 채우지 않는다: 다른 미션 폴더에 섞여 녹화되지 않게 매번 직접 적는다 (자동 시작 수집만 환경변수로)
        self.mission = QLineEdit(os.environ.get("COURSE_ORACLE_MISSION", "") if os.environ.get("COURSE_ORACLE_AUTOSTART") else "")
        self.last_saved_path = None
        self.mission.setPlaceholderText("폴더 이름을 설정하세요")
        self.mission.setToolTip("학습 스튜디오에서도 같은 폴더 이름을 입력하세요")
        self.mission.editingFinished.connect(self.refresh_summary)
        r.addWidget(self.mission, 1)
        lay.addLayout(r)
        r = QHBoxLayout()
        self.btn_start = QPushButton("● 녹화 시작  R")
        self.btn_start.setObjectName("primary")
        self.btn_start.clicked.connect(lambda: self.record_action("start"))
        self.btn_save = QPushButton("저장  Enter")
        self.btn_save.clicked.connect(lambda: self.record_action("save"))
        self.btn_discard = QPushButton("폐기  ⌫")
        self.btn_discard.setObjectName("stop")
        self.btn_discard.clicked.connect(lambda: self.record_action("discard"))
        for b in (self.btn_start, self.btn_save, self.btn_discard):
            r.addWidget(b)
        lay.addLayout(r)
        self.rec_status = label("기록기 연결 대기", "warn")
        self.rec_status.setWordWrap(True)
        lay.addWidget(self.rec_status)
        side.addWidget(box)

    def build_oracle(self, side):
        from PySide6.QtWidgets import QSpinBox
        change_only = bool(COURSE) and tuple(COURSE["oracle"]) == ("change",)     # 온라인 과정: 1 · 2차선은 수동으로 모은다
        box, lay = card("차선변경 수집" if change_only else "오라클 수집 (시뮬)", "바퀴 수만 정하면 운전 · 녹화 자동")
        # 작업마다 (이름, 칸 key, 기본 수). 11-16 온라인 실습: 1차선 한 바퀴 · 차선변경 바퀴
        # (차선변경 바퀴 = 한 바퀴 안에서 문장을 두 번 바꾼다: 2 → 1 → 2 또는 1 → 2 → 1, 녹화는 이어서)
        specs = (("2차선 바퀴", "lane2", "or_laps", 10, 50), ("목표물", "goto_name", "or_goto", 50, 1000),
                 ("정지 바퀴", "lanestop", "or_stop", 0, 50), ("1차선 바퀴", "lane1", "or_lane1", 0, 50),
                 ("차선변경 바퀴", "change", "or_change", 10 if change_only else 0, 50))
        shown = set(COURSE["oracle"]) if COURSE else {"lane2", "goto_name", "lanestop", "lane1", "change"}
        r = QHBoxLayout()
        for k, (name, key, attr, default, top) in enumerate(specs):
            sb = QSpinBox()
            sb.setRange(0, top)
            sb.setValue(default if key in shown else 0)
            setattr(self, attr, sb)
            if key in shown:                       # 과정에 없는 작업은 칸을 만들지 않는다 (수는 0)
                r.addWidget(label(name, "muted"))
                r.addWidget(sb)
            if k == 2:
                r.addStretch()
                lay.addLayout(r)
                r = QHBoxLayout()
        r.addStretch()
        lay.addLayout(r)
        r = QHBoxLayout()
        self.or_start = QPushButton("▶ 차선변경 수집 시작" if change_only else "▶ 오라클 수집 시작")
        self.or_start.setObjectName("primary")
        self.or_start.clicked.connect(self.oracle_begin)
        stop = QPushButton("■ 중단 (녹화 폐기)")
        stop.setObjectName("stop")
        stop.clicked.connect(lambda: self.oracle_end("중단했습니다", keep=False))
        r.addWidget(self.or_start)
        r.addWidget(stop)
        lay.addLayout(r)
        self.or_status = label("대기", "muted")
        self.or_status.setWordWrap(True)
        lay.addWidget(self.or_status)
        side.addWidget(box)

    def manual_lane(self, lane):
        """수동주행 중 1 · 2 키: 카메라 포커스를 유지한 채 (차를 멈추지 않고) 그 차선 문장으로 바꾼다. 녹화는 이어진다."""
        group = next((g for g in self.groups if g["key"] == f"lane{lane}"), None)
        if not self.manual or group is None or self.sentence in group["train"] + group["test"]:
            return
        self.set_sentence(self.lane_sentence({"lane_n": self.expr_turn}, lane))

    def driver_text(self):
        if getattr(self, "orun", None):
            return "자동 수집"
        if getattr(self, "vla", False):
            return "VLA"
        return "수동" if self.manual else "—"

    # ---- 오라클 수집: 작업 큐를 20 Hz tick 에서 한 단계씩 진행한다
    def oracle_begin(self):
        from simulation_pkg.oracle import LaneOracle
        from simulation_pkg.sim_tools import load_track_lanes
        if getattr(self, "orun", None):
            return
        if not dataset.mission_name(self.mission.text()) and not os.environ.get("COURSE_ORACLE_AUTOSTART"):
            self.or_status.setText("먼저 폴더 이름을 설정하세요.")      # 빈칸이면 미션 폴더 밖에 바로 저장된다
            self.mission.setFocus()
            return
        self.camera.clearFocus()
        lanes = load_track_lanes()
        self.oracles = {1: LaneOracle(lanes["lane1"]), 2: LaneOracle(lanes["lane2"])}
        self.oracle = self.oracles[2]
        tasks = (["lane"] * self.or_laps.value() + ["lane1"] * self.or_lane1.value() + ["change"] * self.or_change.value()
                 + ["goto"] * self.or_goto.value()
                 + ["lanestop"] * self.or_stop.value())
        self.orun = {"tasks": tasks, "i": -1, "phase": "next", "t": time.monotonic(), "done": 0,
                     "first_lane": True}
        # 같은 폴더에 이어서 모으면 출발 차선 (2 → 1 → 2 …) 과 문장 표현의 차례도 이어 간다
        mission = dataset.mission_name(self.mission.text())
        root = dataset.mission_dir(DATA_DIR, mission) if mission else DATA_DIR
        done = len(glob.glob(os.path.join(root, "*_oracle_change", "meta.json")))
        self.orun["chg"] = done
        self.orun["lane_n"] = {"lane1": done * 3 // 2, "lane2": done * 3 // 2}
        if COURSE and oracle_names():               # 11-16: 다시 띄워도 조합 · 문장 꼴 차례를 이어 간다 (물체마다 같은 수)
            n_obj = {}
            for mp in glob.glob(os.path.join(dataset.mission_dir(DATA_DIR, dataset.mission_name(self.mission.text())), "*", "meta.json")):
                try:
                    m = json.load(open(mp)).get("point") or {}
                except Exception:
                    continue
                if m.get("target_model"):
                    n_obj[m["target_model"]] = n_obj.get(m["target_model"], 0) + 1
            self.orun["name_i"] = sum(n_obj.values()) // max(oracle_k(), 1)
            self.orun["tpl_n"] = n_obj
        self.random_expr.setChecked(False)
        self.or_start.setEnabled(False)

    def lane_sentence(self, o, lane):
        """그 차선 묶음의 [학습] 표현을 차례로 (차선마다 따로 센다)."""
        key = f"lane{lane}"
        exprs = next((g["train"] for g in self.groups if g["key"] == key), None) or [f"Drive in lane {lane} at normal speed."]
        n = o.setdefault("lane_n", {}).get(key, 0)
        o["lane_n"][key] = n + 1
        return exprs[n % len(exprs)]

    def oracle_goal(self, b, d, o):
        if not oracle_names():                              # 이름 문장 수집은 목표 채널 0
            self.link.send_goal(C.format_goal(math.radians(b), d, o["standoff"]))

    def name_place(self, o):
        """이름 수집 장면 준비 (11-07: 응답 유실 때 물체가 겹치거나 남은 채 녹화된 433 ep 를 버렸다).
        전부 치움 → 3 개 놓음 → 시뮬 목록이 정확히 그 3 개인지 확인. GUI 상태는 건드리지 않고 결과만 o["placed"] 에 둔다."""
        r = {"ok": False, "why": "시도 안 함"}
        try:
            if o.get("pair") is None:
                o["pair"] = [*self.name_scene_next(o), 0]
                # 11-09 B2: COURSE_FIXED_YAW=1 이면 한 장면의 녹화마다 물체 방향을 같게 (출발 화면이 같아야 문장만이 목표를 가른다)
                o["pair_yaw"] = [random.uniform(-math.pi, math.pi) for _ in o["pair"][1]] if os.environ.get("COURSE_FIXED_YAW") else None
            objs = o["pair"][1]
            with self.gz_lock:
                for _ in range(3):
                    left = self.G.sweep_ours()
                    if left:
                        r["why"] = f"못 치움 {left}"
                        continue
                    placed = []
                    for j, (m, x, y) in enumerate(objs):
                        e = f"obj{self.next_id}"
                        self.next_id += 1
                        placed.append({"entity": e, "model": m, "x": x, "y": y, "label": MODEL_LABEL.get(m, m)})
                        if not self.G.spawn_checked(m, x, y, o["pair_yaw"][j] if o.get("pair_yaw") else random.uniform(-math.pi, math.pi), e):
                            r["why"] = f"못 놓음 {e}"
                    time.sleep(1.0)                         # 늦게 처리된 요청까지 목록에 나오게
                    ours = self.name_entities()
                    if ours == {ob["entity"] for ob in placed}:
                        r = {"ok": True, "objects": placed}
                        break
                    r["why"] = f"시뮬 목록 {ours}, 놓은 것 {[ob['entity'] for ob in placed]}"
        except Exception as e:                              # 스레드에서 죽으면 tick 이 영영 기다린다
            r = {"ok": False, "why": repr(e)}
        o["placed"] = r

    def name_scene_next(self, o):
        """이름 수집 장면. 물체 1 개면 물체를 차례로, k 개면 k 개 조합 (5C3 = 10) 을 차례로 돌려
        물체마다 목표가 같은 수가 되게 한다 (11-16; 장면 안에서는 물체마다 한 번씩 목표)."""
        models, k = tuple(oracle_names()), oracle_k()
        i = o.get("name_i", 0)
        o["name_i"] = i + 1
        plan = os.environ.get("COURSE_ORACLE_LAYOUT_FILE")
        if plan:
            with open(plan, encoding="utf-8") as src:
                return json.load(src)[i]
        if k == 1:
            return self.G.name_scene((models[i % len(models)],), k=1)
        # 11-16 정정: 폐기된 녹화는 다시 찍지 않아 물체별 수가 19 ~ 23 으로 벌어졌다.
        # → 저장된 수 (디스크) 가 가장 적은 k 개로 장면을 만든다 (같으면 차례). 폐기된 물체는 다음 장면에 다시 들어간다.
        n = self.target_counts()
        order = sorted(range(len(models)), key=lambda j: (n.get(models[j], 0), (j - i) % len(models)))
        # COURSE_ORACLE_DIST="7.5,20" (출발 거리 범위 m, 물체마다 무작위)
        # COURSE_ORACLE_SEP="10,20" (물체끼리 최소 방위 간격 °, 장면마다 이 범위에서 무작위 — 한 값이면 고정)
        dist = os.environ.get("COURSE_ORACLE_DIST")
        dist = tuple(float(v) for v in dist.split(",")) if dist else (7.5, 12.5)
        sep = os.environ.get("COURSE_ORACLE_SEP")
        if sep:
            lo, hi = (float(v) for v in (sep.split(",") * 2)[:2])
            self.G.POINT_MIN_SEP_DEG = random.uniform(lo, hi)
        return self.G.name_scene(tuple(models[j] for j in sorted(order[:k])), k=k, dist=dist)

    def target_counts(self):
        """지금 과정 폴더에 저장된 이름 에피소드의 목표 물체별 수."""
        n = {}
        for mp in glob.glob(os.path.join(dataset.mission_dir(DATA_DIR, dataset.mission_name(self.mission.text())), "*", "meta.json")):
            try:
                m = (json.load(open(mp)).get("point") or {}).get("target_model")
            except Exception:
                continue
            if m:
                n[m] = n.get(m, 0) + 1
        return n

    def name_sentence(self, o, model, names):
        """이름 문장. 과정 설정에 문장 꼴이 있으면 물체마다 차례로 돌린다 (11-16 오프라인), 없으면 'Go to the <이름>.'."""
        tpl = (COURSE or {}).get("oracle_templates")
        if not tpl or os.environ.get("COURSE_ORACLE_NAMES"):
            return f"Go to the {names[model]}."
        k = o.setdefault("tpl_n", {}).get(model, 0)
        o["tpl_n"][model] = k + 1
        alt = COURSE.get("oracle_alt", {}).get(model, names[model])
        return tpl[k % len(tpl)].format(a=names[model], b=alt)

    def name_entities(self):
        names = self.G.model_names()
        return None if names is None else {n for n in names if n.startswith(("obj", "pt_obj", "goto_target"))}

    def name_verify(self, o):
        o["post"] = self.name_entities() == o["want"]

    def oracle_end(self, text, keep=False):
        if not getattr(self, "orun", None):
            return
        if self.link.snapshot()["recorder"].get("state") == "recording":
            self.link.send_recorder(cmd="save" if keep else "discard")
        self.orun = None
        self.link.send_goal("none")
        self.v = self.w = 0.0
        self.or_start.setEnabled(True)
        self.or_status.setText(text)
        QTimer.singleShot(1500, self.refresh_summary)

    def oracle_cut(self, o, sentence, segment, standstill0=0.0):
        """lanestop: 문장이 바뀌는 순간 에피소드를 끊는다 (recorder start = 앞 에피소드 저장 + 새 에피소드, 빈틈 없음).
        행동 청크(3 s)가 문장 경계를 넘지 않게 — 안 끊으면 '정지' 프레임의 정답에 재출발이, '주행' 프레임의 정답에 감속이 섞인다."""
        self.set_sentence(sentence)
        self.link.send_recorder(cmd="start", tag=o["tag"], mission=dataset.mission_name(self.mission.text()),
                                meta={"sentence_at_start": sentence, "sentence_group": "lanestop", "objects": [], "driver_at_start": "oracle",
                                      "lanestop": {"lap": o["lap"], "segment": segment, "dist_m": round(o["dist"], 1)},
                                      "standstill0": standstill0})

    def oracle_step(self, snap, dt):
        """오라클이 이번 tick 의 (목표 속도, 각속도) 를 정하고 단계를 넘긴다. None = 오라클 안 씀."""
        o = self.orun
        pose = snap["pose"]
        if o is None or pose is None:
            return None
        now = time.monotonic()
        rec = snap["recorder"].get("state")
        speed = snap["odom"].twist.twist.linear.x if snap["odom"] is not None else self.v
        kind = o["tasks"][o["i"]] if 0 <= o["i"] < len(o["tasks"]) else None
        ph = o["phase"]
        v_or, w_or = getattr(self, "oracles", {}).get(o.get("lane", 2), self.oracle).command(pose)
        if ph == "next":                                    # 앞 에피소드 정리 후 다음 작업 준비
            if abs(speed) > 0.05:
                return 0.0, 0.0
            o["i"] += 1
            if o["i"] >= len(o["tasks"]):
                self.oracle_end(f"끝: 에피소드 {o['done']}개 저장")
                return 0.0, 0.0
            kind = o["tasks"][o["i"]]
            if kind in ("lane", "lanestop", "lane1", "change"):
                # 10-15 사용자: 한 바퀴 = 출발선 → 출발선, 바퀴마다 다른 표현 (그 차선 묶음의 [학습] 표현을 차례로)
                self.clear_objects() if self.objects else None
                o["tag"] = {"lane": "oracle_lane2", "lanestop": "oracle_lanestop", "lane1": "oracle_lane1",
                            "change": "oracle_change"}[kind]
                if kind == "change":                       # 차선변경 바퀴: 출발 차선을 번갈아 (2 → 1 → 2, 1 → 2 → 1)
                    o["chg"] = o.get("chg", 0) + 1
                    o["lane"] = 2 if o["chg"] % 2 else 1
                else:
                    o["lane"] = 1 if kind == "lane1" else 2
                o["lap_sentence"] = self.lane_sentence(o, o["lane"])
                self.set_sentence(o["lap_sentence"])
                o["lap"] = o.get("lap", 0) + 1
                if kind == "change":                       # 바꾸는 자리 2 곳 (출발 · 끝 근처와 서로 30 m 안은 피함)
                    rng = random.Random()                  # 수집할 때마다 · 학생마다 다른 자리
                    L = 128.3 if o["lane"] == 1 else 148.1
                    while True:
                        sw = sorted(rng.uniform(15.0, L - 30.0) for _ in range(2))
                        if sw[1] - sw[0] >= 30.0:
                            break
                    o["switch"] = sw
                if kind == "lanestop":                     # 11-04 lst: 바퀴를 세 칸으로 나눠 칸마다 정지 한 번 (자리는 시드로 고정)
                    rng = random.Random(20261104 + o["lap"])
                    a, b = LANESTOP_MARGIN_M, LANESTOP_LAP_M - LANESTOP_MARGIN_M
                    w = (b - a) / LANESTOP_PER_LAP
                    o["stops"] = [a + w * (k + rng.random()) for k in range(LANESTOP_PER_LAP)]
                from simulation_pkg.sim_tools import START_POSES, reset_to_start
                threading.Thread(target=reset_to_start, args=(o["lane"],), daemon=True).start()
                o["start_xy"] = START_POSES[o["lane"]][:2]
                o["dist"], o["last"] = 0.0, None
                o["spawned"], o["spawn_failed"] = True, False      # 차선 바퀴는 기다릴 물체가 없다
            else:
                if oracle_names():                          # 이름 수집: 치우기 · 놓기 · 확인을 한 스레드에서 끝까지 (name_place)
                    o["phase"], o["t"], o["placed"] = "nameplace", now, None
                    threading.Thread(target=self.name_place, args=(o,), daemon=True).start()
                    return 0.0, 0.0
                # 10-15 18시 (sant-vla g5d 이식): 차는 바닥 판 아무 곳, 물체 3 개 중 하나가 목표.
                # 목표는 /vla/goal [방위, 거리] 로 정책에 들어간다 — 여기서는 시뮬 좌표로 만든 정답(라벨 전용).
                # 문장은 하나로 고정: 어느 물체인지는 목표 채널이 말한다.
                # 10-15 p1: 지울 때 gz 응답이 가끔 유실돼 물체가 남았다 (98 ep 수집 뒤 obj* 10 개 잔류).
                # → 시뮬에 남은 우리 물체를 전부 치우고(끝날 때까지 기다림) 다음 장면을 놓는다
                o["phase"], o["t"], o["cleared"] = "clearwait", now, False
                self.objects.clear()
                self.last_obj = None

                def sweep():
                    with self.gz_lock:
                        for _ in range(3):
                            left = self.sim_entities() or []
                            if not left:
                                break
                            for n in left:
                                gz("/world/default/remove", "gz.msgs.Entity", f'name: "{n}", type: MODEL')
                    o["cleared"] = True
                threading.Thread(target=sweep, daemon=True).start()
                return 0.0, 0.0
            o["phase"], o["t"], o["seen_ok"] = "settle", now, False
            return 0.0, 0.0
        if ph == "nameplace":                               # 시뮬 안 물체가 정확히 이 장면의 3 개가 된 뒤에만 넘어간다
            r = o["placed"]
            if r is None:
                return 0.0, 0.0
            if not r["ok"]:
                o["place_fails"] = o.get("place_fails", 0) + 1
                print(f"[oracle] 장면 놓기 실패 {o['place_fails']}: {r.get('why')}", flush=True)
                if o["place_fails"] >= 5:
                    print("[oracle] 장면 놓기 5 번 연속 실패 — 중단", flush=True)
                    self.oracle_end("장면 놓기 실패 — 중단")
                    return 0.0, 0.0
                o["i"] -= 1
                o["phase"] = "next"
                return 0.0, 0.0
            o["place_fails"] = 0
            names = oracle_names()
            (sx, sy, syaw), objs, info, t = o["pair"]
            o["pair"][3] = t + 1
            if t + 1 == len(objs):
                o["pair"] = None
            self.objects = r["objects"]
            self.bev.obstacles = self.objects
            self.bev.update()
            self.save_registry()
            target = self.objects[t]
            self.last_obj = target
            o["target"] = target
            o["standoff"] = C.standoff(self.G.POINT_FLEET[target["model"]][1]) + standoff_jitter()
            o["scene"] = info
            o["want"] = {ob["entity"] for ob in self.objects}
            o["start"], o["pose_t"] = (sx, sy, syaw), now
            o["tag"] = "oracle_point"
            self.set_sentence(self.name_sentence(o, target["model"], names))
            from simulation_pkg.sim_tools import set_ego_pose
            threading.Thread(target=set_ego_pose, args=(sx, sy, syaw), daemon=True).start()
            o["spawned"], o["spawn_failed"] = True, False
            o["phase"], o["t"], o["seen_ok"] = "settle", now, False
            return 0.0, 0.0
        if ph == "clearwait":                               # 물체 치우기 끝 → 점 목표 장면 놓기
            if not o.get("cleared"):
                if now - o["t"] > 30.0:
                    self.oracle_end("물체 치우기가 끝나지 않습니다 — 중단")
                return 0.0, 0.0
            names = oracle_names()
            if names:                                       # 이름 문장 수집: 한 장면의 물체마다 한 번씩 (목표 채널 없음)
                quota = int(os.environ.get("COURSE_ORACLE_QUOTA", "0") or 0)   # 물체마다 이 수가 되면 그 물체는 더 안 찍음
                cnt = self.target_counts() if quota else {}
                for _ in range(8):
                    if o.get("pair") is None:
                        o["pair"] = [*self.name_scene_next(o), 0]
                    (sx, sy, syaw), objs, info, t = o["pair"]
                    o["pair"][3] = t + 1
                    if t + 1 == len(objs):
                        o["pair"] = None
                    if not quota or cnt.get(objs[t][0], 0) < quota:
                        break
                else:
                    self.oracle_end(f"물체마다 {quota} 개 다 모음 — 끝")
                    return 0.0, 0.0
            else:
                (sx, sy, syaw), objs, t, info = self.G.point_scene()
            from simulation_pkg.sim_tools import set_ego_pose
            threading.Thread(target=set_ego_pose, args=(sx, sy, syaw), daemon=True).start()
            for i, (m, ox, oy) in enumerate(objs):
                self.obstacle_add(m, ox, oy)
                if i == t:
                    target = self.last_obj
            self.last_obj = target
            o["target"] = target
            o["standoff"] = C.standoff(self.G.POINT_FLEET[target["model"]][1]) + standoff_jitter()
            o["scene"] = info
            o["tag"] = "oracle_point"
            self.set_sentence(self.name_sentence(o, target["model"], names) if names else C.GOTO_SENTENCE)
            # 10-15: 물체 생성은 비동기라 녹화가 먼저 시작돼 0~2 번 프레임에 목표가 없는 에피소드가 있었다
            # (첫 프레임에 목표 없음). 시뮬 목록에 다 보일 때까지 기다린 뒤 녹화한다.
            want = {ob["entity"] for ob in self.objects}
            o["spawned"], o["spawn_failed"] = False, False

            def wait_spawned():
                for _ in range(20):
                    names = set(self.sim_entities() or [])
                    if want <= names:
                        o["spawned"] = True
                        return
                    time.sleep(0.5)
                o["spawn_failed"] = True
            threading.Thread(target=wait_spawned, daemon=True).start()
            o["phase"], o["t"], o["seen_ok"] = "settle", now, False
            return 0.0, 0.0
        if ph == "skip":                                    # 자리 못 찾음: 3초 달리고 같은 작업 다시
            if now - o["t"] > 3.0:
                o["i"] -= 1
                o["phase"] = "next"
            return v_or, w_or
        if ph == "settle":                                  # 물체 생성·문장 전달 기다림
            if o.get("spawn_failed"):                       # 물체가 끝내 안 생김: 이 작업은 다시
                o["i"] -= 1
                o["phase"] = "next"
                return 0.0, 0.0
            st = o.get("start")
            if st and math.hypot(pose[0] - st[0], pose[1] - st[1]) >= 0.3:    # 이름 수집: 차가 출발 자리에 온 뒤 1.5 초를 센다
                o["t"] = now
                if now - o["pose_t"] > 3.0:
                    from simulation_pkg.sim_tools import set_ego_pose
                    threading.Thread(target=set_ego_pose, args=st, daemon=True).start()
                    o["pose_t"] = now
                return 0.0, 0.0
            if now - o["t"] > 1.5 and o.get("spawned", True):
                self.record_action("start")
                o["phase"], o["t"] = "recstart", now
            return 0.0, 0.0
        if ph == "recstart":                                # 0.5 초 서 있는 장면 뒤 출발
            if kind == "goto":                               # 첫 프레임부터 목표 채널이 있어야 한다 (g5d 와 같음)
                ob = o["target"]
                b, d = self.G.bearing_distance(pose, (ob["x"], ob["y"]))
                self.oracle_goal(b, d, o)
            if rec == "recording" and now - o["t"] > 0.5:
                o["phase"], o["t"] = "drive", now
            elif now - o["t"] > 5.0:
                self.oracle_end("기록기가 녹화를 시작하지 않았습니다 — 중단")
            return 0.0, 0.0
        if ph == "drive":
            if kind in ("lane", "lanestop", "lane1", "change"):
                if o["last"] is not None:
                    o["dist"] += math.hypot(pose[0] - o["last"][0], pose[1] - o["last"][1])
                o["last"] = pose[:2]
                if kind == "lanestop" and o["stops"] and o["dist"] >= o["stops"][0]:
                    o["stops"].pop(0)
                    self.oracle_cut(o, "Stop.", "stop")
                    o["phase"], o["t"] = "lanehold", None
                    return 0.0, w_or
                if kind == "change" and o["switch"] and o["dist"] >= o["switch"][0]:
                    o["switch"].pop(0)                     # 문장만 바꾼다 (녹화는 이어서). 차는 새 차선 중심선을 따라간다
                    o["lane"] = 3 - o["lane"]
                    self.set_sentence(self.lane_sentence(o, o["lane"]))
                back = math.hypot(pose[0] - o["start_xy"][0], pose[1] - o["start_xy"][1])
                if o["dist"] >= 100.0 and back < 2.0:      # 출발선으로 돌아옴: 달리는 중에 저장
                    self.record_action("save")
                    o["done"] += 1
                    o["phase"] = "next"
                    return 0.0, w_or
            else:
                # 목표 쪽으로 곧장 (pure pursuit 목표 = 물체 중심). 남은 거리에 맞춰 감속하고 standoff 에서 선다
                # (정지는 게이트 = 코드. 정책 노드도 같은 standoff 에서 선다)
                ob = o["target"]
                b, d = self.G.bearing_distance(pose, (ob["x"], ob["y"]))
                self.oracle_goal(b, d, o)
                if d < o["standoff"]:
                    o["phase"], o["t"] = "hold", None
                    return 0.0, 0.0
                if now - o["t"] > 40.0 or abs(b) > 80.0:
                    self.record_action("discard")
                    self.link.send_goal("none")
                    o["phase"] = "next"
                    return 0.0, 0.0
                v_g = max(0.4, min(1.5, 0.5 * (d - o["standoff"]) + 0.3))      # 가까울수록 천천히
                w_or = max(-0.8, min(0.8, 2.0 * v_g * math.sin(math.radians(b)) / max(d, 3.0)))
                v_or = v_g
            self.or_status.setText(f"{o['i'] + 1}/{len(o['tasks'])} · {dict(lane='2차선 한 바퀴', lanestop='정지 바퀴', lane1='1차선 한 바퀴', change='차선변경 바퀴').get(kind, '목표물')} "
                                   f"· 저장 {o['done']}")
            return v_or, w_or
        if ph == "lanehold":                                # lanestop: 차선 중심을 보며 감속 → 서서 기다림 → 다시 출발
            if o["t"] is None and abs(speed) < 0.05:
                o["t"] = now
            if o["t"] is not None and now - o["t"] > LANESTOP_HOLD_S:
                self.oracle_cut(o, o["lap_sentence"], "drive", C.STANDSTILL_CAP)
                o["phase"], o["t"], o["last"] = "drive", now, pose[:2]
                return v_or, w_or
            return 0.0, w_or
        if ph == "hold":                                    # 선 뒤 2초 그대로 녹화
            if kind == "goto" and pose is not None:          # 서 있는 동안에도 목표 채널은 계속 (라벨)
                ob = o["target"]
                b, d = self.G.bearing_distance(pose, (ob["x"], ob["y"]))
                self.oracle_goal(b, d, o)
            if o["t"] is None and abs(speed) < 0.05:
                o["t"] = now
            if o["t"] is not None and now - o["t"] > 2.0:
                if o.get("start"):                          # 이름 수집: 끝날 때도 시뮬 안 물체가 그대로여야 저장
                    if "post" not in o:
                        o["post"] = None
                        threading.Thread(target=self.name_verify, args=(o,), daemon=True).start()
                        return 0.0, 0.0
                    if o["post"] is None:
                        return 0.0, 0.0
                    if not o.pop("post"):
                        print("[oracle] 녹화 끝에 시뮬 물체가 장면과 다름 — 폐기", flush=True)
                        self.link.send_goal("none")
                        self.record_action("discard")
                        o["phase"] = "next"
                        return 0.0, 0.0
                self.link.send_goal("none")
                self.record_action("save")
                o["done"] += 1
                o["phase"] = "next"
            return 0.0, 0.0
        return 0.0, 0.0

    def build_summary(self, side):
        box, lay = card("수집 현황", "선택한 미션의 문장별 프레임 수")
        self.summary = QTextBrowser()
        self.summary.setMinimumHeight(170)
        lay.addWidget(self.summary)
        b = QPushButton("새로 고침")
        b.clicked.connect(self.refresh_summary)
        lay.addWidget(b)
        side.addWidget(box)

    # ================================================= 문장
    def fill_expressions(self, _i=None):
        g = self.groups[self.group_box.currentIndex()]
        self.expr_box.clear()
        for t in g["train"]:
            self.expr_box.addItem(f"[학습] {t}", t)
        for t in g["test"]:
            self.expr_box.addItem(f"[시험] {t}", t)
        if g["train"]:
            self.set_sentence(g["train"][0])

    def set_sentence(self, text):
        text = " ".join(text.split())
        if not text:
            return
        self.sentence = text
        self.sentence_edit.setText(text)
        self.publish_instruction()
        if any(text in g["test"] for g in getattr(self, "groups", [])):
            self.footer.setText(f"⚠ “{text}” 는 [시험] 표현")
        else:
            self.footer.setText(f"문장: “{text}”")

    def publish_instruction(self):
        self.link.send_instruction(self.sentence)
        self.last_instruction_pub = time.monotonic()
        self.sentence_label.setText(f"“{self.sentence}”")

    # ================================================= 녹화
    def record_action(self, what):
        state = self.link.snapshot()["recorder"].get("state")
        recording = state == "recording"
        if what == "start" and not recording:
            mission = dataset.mission_name(self.mission.text())
            o = getattr(self, "orun", None)
            if not mission and not o:
                self.footer.setText("녹화 전에 폴더 이름을 설정하세요.")
                return
            group = self.groups[self.group_box.currentIndex()]
            layout_point, why = self.layout_point() if not o else (None, "")
            if why:
                self.footer.setText(f"녹화 안 함: {why}")
                return
            if not o and COURSE is C.COURSES["offline"] and not layout_point and (
                    group["key"] == "goto_name" or dataset.offline_task({"sentence_at_start": self.sentence}) == "object"):
                self.footer.setText("녹화 안 함: 물체 에피소드에서 배치와 목표를 설정하세요.")
                return
            if self.random_expr.isChecked() and group["train"] and not layout_point:
                self.set_sentence(random.choice(group["train"]))
            # 묶음은 화면에서 고른 것이 아니라 실제 문장으로 찾는다 (10-15: 오라클 목표물 에피소드가 "lane2" 로 기록됨)
            key = next((g["key"] for g in self.groups if self.sentence in g["train"] + g["test"]), "custom")
            meta = {"sentence_at_start": self.sentence, "sentence_group": key,
                    "objects": [{k: o[k] for k in ("model", "x", "y")} for o in self.objects],
                    # 누가 운전했나 (자동 수집 = oracle)
                    "driver_at_start": "oracle" if getattr(self, "orun", None) else "manual"}
            if o and o.get("target") is not None and 0 <= o["i"] < len(o["tasks"]) and o["tasks"][o["i"]] == "goto":
                # 점 목표 오라클: 목표 물체·standoff·출발 방위/거리 (평가·분석용, 학습 입력 아님)
                meta["point"] = {**o["scene"], "target_model": o["target"]["model"], "standoff": round(o["standoff"], 3)}
            elif layout_point:
                meta["point"] = layout_point
            if COURSE is C.COURSES["offline"]:
                selected = "object" if group["key"] == "goto_name" else "lane2"
                meta["offline_task"] = "object" if layout_point else dataset.offline_task(meta) or selected
            self.link.send_recorder(cmd="start", tag=o["tag"] if o else "", mission=mission, meta=meta)
            point = meta.get("point")
            detail = (f"목표 {point['target_model']} · 배치 {len(point['objects'])}개" if point
                      else f"물체 {len(self.objects)}개")
            self.footer.setText(f"녹화 시작 · {detail} · 문장 “{self.sentence}”")
        elif what in ("save", "discard") and recording:
            self.link.send_recorder(cmd="save" if what == "save" else "discard")
            if hasattr(self, "layout_on"):
                QTimer.singleShot(1600, self.layout_sentence)       # 다음 녹화의 문장 표현으로

    def refresh_summary(self):
        mission = dataset.mission_name(self.mission.text())
        if not mission:
            self.summary.setPlainText("폴더 이름을 설정하면 수집 현황을 볼 수 있습니다.")
            return
        root = dataset.mission_dir(DATA_DIR, mission)
        s = dataset.summarize(root) if self.use_sim else dataset.summarize_real_collection(root)
        lines = [f"<b>에피소드 {s['episodes']}개 · {s['steps'] / C.RECORD_HZ / 60:.1f}분</b><br>"]
        for sentence, n in sorted(s["frames"].items(), key=lambda kv: -kv[1]):
            lines.append(f"<span style='color:#8c9db5'>{n:6d}</span> &nbsp;{sentence}<br>")
        ev = s["events"]
        lines.append(f"<br>실제 출발 {ev.get('moving_start', 0)} · 실제 정지 {ev.get('moving_stop', 0)}<br>")
        self.summary.setHtml("".join(lines))

    # ================================================= 수동주행 (전방 카메라 클릭)
    def set_manual(self, on):
        self.manual = on
        if on:
            self.link.send_mode("manual")
            self.footer.setText("수동주행 중 · 다른 곳을 클릭하거나 Esc 로 해제")
        else:
            self.stop_manual_speed()
            self.footer.setText("수동주행 해제 · 정지")

    def change_manual_speed(self, delta):
        if not self.manual or Qt.Key_Space in self.camera.held:
            return
        limit = self.manual_pwm_limit
        recording = self.link.snapshot()["recorder"].get("state") == "recording"
        minimum = 0 if recording else -limit
        self.manual_pwm = max(minimum, min(limit, self.manual_pwm + delta * BOOK_PWM_STEP))

    def change_manual_steering(self, delta):
        if not self.manual or Qt.Key_Space in self.camera.held:
            return
        limit = int(self.vcfg["steer_steps"])
        self.manual_steer_step = max(-limit, min(limit, self.manual_steer_step + delta))

    def manual_space_pressed(self):
        if self.manual:
            self.stop_manual_speed()

    def stop_manual_speed(self):
        self.manual_pwm = 0
        self.manual_steer_step = 0
        self.v = self.w = 0.0
        self.link.send_cmd(0.0, 0.0)

    def eventFilter(self, obj, event):
        # 전방 카메라 밖을 클릭하면 수동주행 해제 (sant-vla 와 같음)
        if (event.type() == QEvent.MouseButtonPress and self.camera.hasFocus()
                and isinstance(obj, QWidget) and obj is not self.camera):
            self.camera.clearFocus()
        # 주의: 키 입력은 앱 필터에 QWindow 한 번, 위젯 한 번 — 두 번 들어온다. 키 처리는 카메라 위젯에서만.
        return False

    def speed_text(self, v):
        """속도 표시는 연구실 교재와 같은 -255~255. 내부 명령과 학습 데이터는 m/s 그대로."""
        from common_pkg import vehicle as V
        return f"{V.speed_pwm(v, self.vcfg)} / 255"

    def manual_steer_angle(self):
        return C.VEHICLE_MAX_STEER * self.manual_steer_step / int(self.vcfg["steer_steps"])

    def drive_step_book(self, recording):
        if not self.manual:
            return
        if recording and self.manual_pwm < 0:
            self.stop_manual_speed()
        pwm = self.manual_pwm
        self.v = 0.0
        if pwm:
            from common_pkg import vehicle as V
            # 기존 차량 변환에 PWM을 역산해 ROS 속도 명령으로 기록한다.
            speed = (abs(pwm) - self.vcfg["pwm_start"]) / self.vcfg["pwm_per_unit"]
            if self.use_sim:
                speed = min(C.SIM_MAX_SPEED, speed)
            self.v = math.copysign(max(V.STOP_V, speed), pwm)
        step = self.manual_steer_step
        self.w = self.v * math.tan(self.manual_steer_angle()) / C.VEHICLE_WHEEL_BASE
        side = f"왼쪽 {step}단" if step > 0 else f"오른쪽 {-step}단" if step < 0 else "정면"
        self.camera.drive_text = (f"수동주행 · 속도 {self.speed_text(self.v)} · {side} · W/S 속도 · A/D 조향 · "
                                  "Space 정지 · R 녹화 · Enter 저장 · Esc 해제")

    def drive_step(self, dt, recording):
        if self.step_manual_controls:
            self.drive_step_book(recording)
            return
        held = set(self.camera.held) if self.manual else set()
        if not self.manual:
            target = 0.0
        elif Qt.Key_Space in held:
            target = 0.0
            if not self.use_sim:                 # 실차: 줄이지 않고 바로 0
                self.v = self.w = 0.0
        elif Qt.Key_W in held and Qt.Key_S not in held:
            target = FORWARD_MAX if self.use_sim else float(self.manual_speed.currentData())
        elif Qt.Key_S in held and Qt.Key_W not in held:
            target = 0.0 if (recording or self.v > 0.05) else -(REVERSE_MAX if self.use_sim else float(self.manual_speed.currentData()))
        else:
            target = max(0.0, self.v - 1.5 * dt) if self.v >= 0 else min(0.0, self.v + 1.5 * dt)
        self.v = approach(self.v, target, C.ACCEL_LIMIT, C.DECEL_LIMIT if self.v >= 0 else C.ACCEL_LIMIT, dt)
        steer = (Qt.Key_A in held) - (Qt.Key_D in held)
        reach = MAX_YAW_RATE * min(1.0, abs(self.v) / 1.0)      # 느릴 때는 덜 꺾인다 (차처럼)
        rate, back = STEER_RATE, STEER_RETURN
        if not self.use_sim:                     # 실차: 바퀴 끝까지 manual_steer_time_s 초. 끝을 넘겨 쌓이지 않게 조향 한계까지만
            reach = abs(self.v) * math.tan(C.VEHICLE_MAX_STEER) / C.VEHICLE_WHEEL_BASE
            rate = back = max(0.05, reach) / max(0.1, float(self.vcfg["manual_steer_time_s"]))
            self.w = max(-reach, min(reach, self.w))
        # 10-16: self.w 는 핸들 각이 아니라 회전 속도(yaw rate)다. 후진에서 같은 부호를 쓰면 어댑터가 핸들을 반대로 꺾는다
        # (A = 왼쪽 회전 → 후진 중 바퀴는 오른쪽). 차처럼 A 는 늘 바퀴를 왼쪽으로: 후진이면 회전 방향을 뒤집는다.
        if self.v < 0:
            steer = -steer
        if steer > 0:
            self.w = approach(self.w, reach, rate, back, dt)
        elif steer < 0:
            self.w = approach(self.w, -reach, back, rate, dt)
        else:
            self.w = approach(self.w, 0.0, back, back, dt)
        if abs(self.v) < 0.05:
            self.w = 0.0
        if self.manual:
            side = {1: "왼쪽", -1: "오른쪽", 0: "직진"}[steer if self.v >= 0 else -steer]   # 화면엔 누른 키 기준
            self.camera.drive_text = (f"수동주행 · 속도 {self.speed_text(self.v)} · {side} · W/S 가감속 · Space 정지 · A/D 조향 · "
                                      f"R 녹화 · Enter 저장 · ⌫ 폐기 · Esc 해제")

    def emergency_stop(self):
        self.stop_manual_speed()
        self.camera.clearFocus()

    # ================================================= 시뮬: 시점·리셋·물체
    def view(self, action):
        if not self.use_sim:
            return
        pose = self.link.snapshot()["pose"]
        def job():
            if action in ("pause", "play"):
                gz("/world/default/control", "gz.msgs.WorldControl",
                   "pause: " + ("true" if action == "pause" else "false"))
                return
            gz("/gui/follow", "gz.msgs.StringMsg", 'data: ""')
            if action == "top":
                aspect = self.gazebo.width() / max(1, self.gazebo.height() - 50) if self.gazebo else 1.5
                h = max(58.14, 43.71 * max(aspect, 0.5)) / 2 * 1.06
                # 바닥 판 중심 위에서 내려다봄 (sant-vla top_camera_pose 와 같은 자세)
                gz("/gui/move_to/pose", "gz.msgs.GUICamera",
                   "pose: {position: {x: 0, y: 0, z: %g} orientation: {x: -0.7071 y: 0 z: 0.7071 w: 0}}" % h)
            elif pose is not None:
                gz("/gui/follow", "gz.msgs.StringMsg", 'data: "ego_vehicle"')
                gz("/gui/follow/offset", "gz.msgs.Vector3d", "x: %g y: %g z: %g" % FOLLOW_OFFSET)
        threading.Thread(target=job, daemon=True).start()

    def move_ego(self, x, y, yaw):
        if not self.use_sim:
            return
        if getattr(self, "orun", None) or self.link.snapshot()["recorder"].get("state") == "recording":
            self.footer.setText("녹화나 자동 수집을 마친 뒤 자차를 옮기세요.")
            return
        from simulation_pkg.sim_tools import set_ego_pose
        self.emergency_stop()
        self.bev.trail.clear()
        self._gz_job(lambda: set_ego_pose(x, y, yaw), "자차 위치 이동")

    def rotate_selected(self, degrees):
        entity = self.bev.selected
        if not self.use_sim or not entity:
            return
        if getattr(self, "orun", None) or self.link.snapshot()["recorder"].get("state") == "recording":
            self.footer.setText("녹화나 자동 수집을 마친 뒤 회전하세요.")
            return
        if entity == "ego_vehicle":
            self.emergency_stop()
            self.bev.trail.clear()

        from simulation_pkg.sim_tools import model_pose

        def rotate():
            pose = model_pose(entity)
            if pose is None:
                return False
            x, y, z, yaw = pose
            yaw += math.radians(degrees)
            req = f'name: "{entity}", position: {{x: {x}, y: {y}, z: {z}}}, {quat(yaw)}'
            ok = gz("/world/default/set_pose", "gz.msgs.Pose", req)
            if ok and entity != "ego_vehicle":
                self.bus.object_yaw.emit(entity, yaw)
            return ok

        self._gz_job(rotate, f"회전: {'자차' if entity == 'ego_vehicle' else entity}")

    def update_object_yaw(self, entity, yaw):
        obj = next((o for o in self.objects if o["entity"] == entity), None)
        if obj is not None:
            obj["yaw"] = yaw
            self.bev.update()

    def reset(self, lane):
        from simulation_pkg.sim_tools import reset_to_start
        self.emergency_stop()
        def job():
            ok = reset_to_start(lane)
            self.bus.message.emit(f"{lane}차선 출발선으로 이동 " + ("완료" if ok else "실패 (gz 서비스 응답 없음)"))
        threading.Thread(target=job, daemon=True).start()
        self.bev.trail.clear()

    def _gz_job(self, fn, done_text, on_fail=None):
        def worker():
            with self.gz_lock:
                ok = fn()
            self.bus.message.emit(done_text if ok else done_text + " — 실패 (gz 서비스 응답 없음)")
            if not ok and on_fail:
                on_fail()
        threading.Thread(target=worker, daemon=True).start()

    # ---- 물체 목록: 파일 ↔ 시뮬 맞추기
    def save_registry(self):
        from pathlib import Path
        path = Path(REGISTRY).expanduser()
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(".tmp")
        tmp.write_text(json.dumps([{k: o[k] for k in ("entity", "model", "x", "y")} for o in self.objects],
                                  ensure_ascii=False))
        tmp.replace(path)

    @staticmethod
    def sim_entities():
        """시뮬에 있는 우리 물체 이름들 (gz model --list)."""
        from simulation_pkg.sim_tools import gz_bin
        try:
            out = subprocess.run([gz_bin(), "model", "--list"], capture_output=True, text=True, timeout=15).stdout
        except subprocess.TimeoutExpired:
            return None
        names = [line.strip()[2:] for line in out.splitlines() if line.strip().startswith("- ")]
        return [n for n in names if n.startswith(ENTITY_PREFIXES)]

    def sync_from_sim(self):
        from pathlib import Path
        from simulation_pkg.sim_tools import model_pose
        try:
            saved = {o["entity"]: o for o in json.loads(Path(REGISTRY).expanduser().read_text())}
        except (OSError, ValueError, KeyError, TypeError):
            saved = {}
        names = self.sim_entities()
        if names is None:
            return
        found = []
        for n in names:
            o = dict(saved.get(n) or {"entity": n, "model": "?"})
            pose = model_pose(n)
            if pose is not None:
                o["x"], o["y"], _, o["yaw"] = pose
            elif "x" not in o:
                continue
            found.append(o)
        self.bus.synced.emit(found)

    def on_synced(self, found):
        known = {o["entity"] for o in self.objects}
        for o in found:
            if o["entity"] not in known:
                o["label"] = MODEL_LABEL.get(o["model"], "이전 물체")
                self.objects.append(o)
        nums = [int(o["entity"][3:]) for o in self.objects if o["entity"][3:].isdigit()]
        self.next_id = max([self.next_id - 1] + nums) + 1
        self.bev.obstacles = self.objects
        self.bev.update()
        self.save_registry()
        if found:
            self.footer.setText(f"시뮬에 남아 있던 물체 {len(found)}개를 지도에 불러왔습니다")

    def on_add_failed(self, entity):
        self.objects = [o for o in self.objects if o["entity"] != entity]
        self.bev.obstacles = self.objects
        self.bev.update()
        self.save_registry()

    def obstacle_add(self, model, x, y):
        entity = f"obj{self.next_id}"
        self.next_id += 1
        yaw = random.uniform(-math.pi, math.pi)
        ob = {"entity": entity, "model": model, "x": x, "y": y, "yaw": yaw, "label": MODEL_LABEL.get(model, model)}
        self.objects.append(ob)
        self.last_obj = ob
        self.bev.obstacles = self.objects
        self.bev.update()
        req = (f'sdf_filename: "model://{model}", name: "{entity}", allow_renaming: false, '
               f'pose: {{position: {{x: {x}, y: {y}, z: 0.0}}, {quat(yaw)}}}')
        self.save_registry()
        self._gz_job(lambda: gz("/world/default/create", "gz.msgs.EntityFactory", req),
                     f"물체 추가: {ob['label']} ({entity})",
                     on_fail=lambda: self.bus.add_failed.emit(entity))

    def obstacle_move(self, entity, x, y):
        ob = next((o for o in self.objects if o["entity"] == entity), None)
        if ob is None:
            return
        ob["x"], ob["y"] = x, y
        self.last_obj = ob
        self.save_registry()
        from simulation_pkg.sim_tools import model_pose

        def move():
            pose = model_pose(entity)
            if pose is None:
                return False
            _, _, z, yaw = pose
            req = f'name: "{entity}", position: {{x: {x}, y: {y}, z: {z}}}, {quat(yaw)}'
            return gz("/world/default/set_pose", "gz.msgs.Pose", req)

        self._gz_job(move, f"물체 이동: {ob['label']}")

    def obstacle_remove(self, entity):
        ob = next((o for o in self.objects if o["entity"] == entity), None)
        self.objects = [o for o in self.objects if o["entity"] != entity]
        if self.bev.selected == entity:
            self.bev.selected = None
            self.on_selected("")
        self.bev.obstacles = self.objects
        self.save_registry()
        if self.last_obj is ob:
            self.last_obj = self.objects[-1] if self.objects else None
        self.bev.update()
        self._gz_job(lambda: gz("/world/default/remove", "gz.msgs.Entity", f'name: "{entity}", type: MODEL'),
                     f"물체 제거: {ob['label'] if ob else entity}")

    def on_selected(self, entity):
        for button in self.entity_rotation_buttons:
            button.setEnabled(bool(entity))
        if not hasattr(self, "remove_button"):
            return
        removable = bool(entity) and entity != "ego_vehicle"
        self.remove_button.setEnabled(removable)
        self.remove_button.setText(f"제거 · {entity}" if removable else "선택 제거")

    def remove_selected(self):
        entity, self.bev.selected = self.bev.selected, None
        self.on_selected("")
        if entity and entity != "ego_vehicle":
            self.obstacle_remove(entity)

    def clear_objects(self):
        """목록에 있는 것 + 시뮬에 남은 우리 물체(obj*, goto_target) 전부."""
        for ob in list(self.objects):
            self.obstacle_remove(ob["entity"])
        def sweep():
            with self.gz_lock:
                left = self.sim_entities() or []
                for n in left:
                    gz("/world/default/remove", "gz.msgs.Entity", f'name: "{n}", type: MODEL')
                rest = self.sim_entities()
            self.bus.message.emit("물체를 모두 치웠습니다" if rest == [] else f"남은 물체: {rest}")
        threading.Thread(target=sweep, daemon=True).start()

    def place_random(self):
        pose = self.link.snapshot()["pose"]
        if pose is None:
            self.footer.setText("차량 위치(/ego_pose)를 아직 못 받았습니다")
            return
        if self.placer is None:
            self.placer = self.G.Placer()
        spot = self.placer.place(pose[:2], pose[2] - math.pi / 2)
        if spot is None:
            self.footer.setText("앞 잔디에 자리 없음 · 조금 더 가서 다시")
            return
        if not self.random_queue:
            self.random_queue = list(self.G.TRAIN_MODELS)
            random.shuffle(self.random_queue)
        self.obstacle_add(self.random_queue.pop(), spot[0], spot[1])

    # ================================================= 20 Hz
    def tick(self):
        now = time.monotonic()
        dt = min(0.2, now - self.last_tick)
        self.last_tick = now
        snap = self.link.snapshot()
        rec = snap["recorder"]
        state = rec.get("state", "offline")
        recording = state == "recording"

        if getattr(self, "orun", None):
            orc = self.oracle_step(snap, dt)
        else:
            orc = None
        if orc is not None:
            # 오라클도 사람과 같은 가감속·조향 변화 한계를 지난다
            self.v = approach(self.v, orc[0], C.ACCEL_LIMIT, C.DECEL_LIMIT, dt)
            self.w = approach(self.w, orc[1] if abs(self.v) > 0.05 else 0.0, STEER_RATE, STEER_RATE, dt)
        else:
            self.drive_step(dt, recording)
        if self.sends_manual_cmd():
            if self.step_manual_controls and self.manual and self.v == 0.0:
                self.link.send_cmd(0.0, 0.0, stationary_steer_angle=self.manual_steer_angle())
            else:
                self.link.send_cmd(self.v, self.w)   # 안전 노드 watchdog 갱신
        if now - self.last_instruction_pub > 1.0:
            self.publish_instruction()           # 늦게 뜬 기록기도 문장을 받게

        fresh = {k: now - snap[f"{k}_wall"] < 1.0 for k in ("image", "odom")}
        if self.use_sim:
            missing = [n for k, n in (("image", "카메라"), ("odom", "오도메트리")) if not fresh[k]]
            good = "● 카메라 · 오도메트리 연결됨"
        else:                                    # 실차에는 오도메트리가 없다
            missing = [] if fresh["image"] else ["카메라"]
            good = "● 카메라 연결됨"
            self.update_vehicle(snap, now)
            self.metrics["speed"].setText(self.speed_text(self.v))
        self.connection.setText("● 신호 없음: " + ", ".join(missing) if missing else good)
        style_name = "warn" if missing else "status"
        if self.connection.objectName() != style_name:
            self.connection.setObjectName(style_name)
            self.connection.style().polish(self.connection)
        if snap["image"] is not None and fresh["image"] and snap["image_wall"] != self.last_image_wall:
            self.camera.set_frame(ros_image_to_qimage(snap["image"]))
            self.last_image_wall = snap["image_wall"]
        if snap.get("top_image") is not None and now - snap["top_image_wall"] < 1.0 and self.top_view.isVisible():
            self.top_view.set_frame(ros_image_to_qimage(snap["top_image"]))
        if snap["odom"] is not None:
            self.metrics["speed"].setText(self.speed_text(snap["odom"].twist.twist.linear.x))
        self.metrics["drive"].setText(self.driver_text())
        self.metrics["safety"].setText(snap["safety"].get("reason", "—"))
        if snap["pose"] is not None:
            self.bev.pose = snap["pose"]
            if not self.bev.trail or math.hypot(self.bev.trail[-1][0] - snap["pose"][0],
                                                self.bev.trail[-1][1] - snap["pose"][1]) > 0.2:
                self.bev.trail.append(snap["pose"][:2])
            self.bev.update()
            self.update_obj_info(snap["pose"])

        self.update_record_ui(snap, now)

    def sends_manual_cmd(self):
        """수집 GUI 는 늘 /cmd_vel_raw 를 낸다. 테스트 GUI 는 VLA 주행 중에는 내지 않는다(정책 노드가 낸다)."""
        return True

    def update_record_ui(self, snap, now):
        rec = snap["recorder"]
        state = rec.get("state", "offline")
        recording = state == "recording"
        self.metrics["rec"].setText(f"● {rec.get('seconds', 0):.0f}초" if recording else "—")
        if now - snap["recorder_wall"] > 5.0 and state == "offline":
            text, name = "기록기(recorder) 없음 — collect 런치를 확인하세요", "warn"
        elif recording:
            text = (f"● 녹화 중  {rec.get('seconds', 0):.0f}초 · {rec.get('steps', 0)}스텝 · "
                    f"건너뜀 {rec.get('skipped', 0)}")
            name = "rec"
        elif state == "error":
            text, name = f"시작 실패: {rec.get('reason', '')}", "warn"
        elif state == "saved":
            path = rec.get("path")
            if path != self.last_saved_path:
                self.last_saved_path = path
                self.refresh_summary()
            text, name = f"저장됨: {rec.get('steps', 0)}스텝 → {rec.get('path', '')}", "status"
        elif state == "discarded":
            text, name = "폐기했습니다", "status"
        else:
            text, name = "대기 중 — 전방 카메라 클릭 후 R, 또는 [녹화 시작]", "status"
        self.rec_status.setText(text)
        style_name = name
        if self.rec_status.objectName() != style_name:
            self.rec_status.setObjectName(style_name)
            self.rec_status.style().polish(self.rec_status)
        self.mission.setReadOnly(recording or bool(getattr(self, "orun", None)))
        self.btn_start.setEnabled(not recording)
        self.btn_save.setEnabled(recording)
        self.btn_discard.setEnabled(recording)

    def update_obj_info(self, pose):
        if not self.use_sim or not hasattr(self, "obj_info"):     # 온라인 실습: 물체 칸 없음
            return
        if self.last_obj is None:
            self.obj_info.setText(f"물체 {len(self.objects)}개")
            return
        ob = self.last_obj
        b, d = self.G.bearing_distance(pose, (ob["x"], ob["y"]))
        text = f"마지막 물체 {ob['label']} · {'오른쪽' if b < 0 else '왼쪽'} {abs(b):.0f}° · {d:.1f} m"
        name = "muted"
        moving = abs(self.v) > 0.1
        if moving and 24.0 <= abs(b) <= 31.0 and d < 12.0:
            text += "  ← 지금 정지 (화면 끝)"
            name = "warn"
        elif moving and abs(b) > 31.0 and d < 12.0:
            text += "  ← 화면 밖 (늦음)"
            name = "warn"
        self.obj_info.setText(f"물체 {len(self.objects)}개 · " + text)
        self.obj_info.setObjectName(name)
        self.obj_info.style().polish(self.obj_info)

    def closeEvent(self, event):
        self.timer.stop()
        self.link.send_cmd(0.0, 0.0)
        if self.gazebo is not None:
            self.gazebo.stop()
        self.link.close()
        super().closeEvent(event)


def main():
    import argparse
    import os
    import signal
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-sim", action="store_true", help="실제 차량: Gazebo 화면·리셋·물체 끄기")
    ap.add_argument("--course", default="", help="실습 과정: online (1 · 2차선 + 차선변경) | offline (2차선 + 물체 이동)")
    args, _ros = ap.parse_known_args()
    global COURSE, DATA_DIR
    COURSE = C.course_profile(args.course)
    DATA_DIR = C.collection_data_dir("real" if args.no_sim else "sim")
    if not args.no_sim:
        os.environ.setdefault("QT_QPA_PLATFORM", "xcb")   # Gazebo 창을 끼워 넣으려면 X11
    from studio_pkg.ros_link import RosLink
    app = QApplication([])
    link = RosLink("collect_studio")
    window = CollectStudio(link, use_sim=not args.no_sim)
    window.show()
    # 11-25: 창을 화면에 꽉 차게 (최대화). 화면 없이 도는 수집 (QT_QPA_PLATFORM=offscreen) 은 원래 크기 그대로.
    # showMaximized() 는 이 데스크톱 (GNOME · X11) 에서 무시되어, 창이 뜬 뒤에 최대화 상태를 준다
    if app.platformName() != "offscreen":
        QTimer.singleShot(300, lambda: window.setWindowState(window.windowState() | Qt.WindowMaximized))
    signal.signal(signal.SIGINT, lambda *_: window.close())
    keep = QTimer()
    keep.start(200)
    keep.timeout.connect(lambda: None)                 # 파이썬 시그널 처리 기회
    app.exec()


if __name__ == "__main__":
    main()
