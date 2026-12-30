"""주행 테스트 GUI (sant-vla Driving Studio 양식, 2026-10-15).   ros2 run studio_pkg drive_studio [--no-sim]

수집 GUI(collect_studio)와 같은 화면(01 시뮬 · 02 차량 카메라(전방 + 탑뷰) · 03 BEV 지도)에 다음을 더한 것:
  - 04 학습한 문장 (확인용, 11-18): 모델이 배운 문장 목록과 지금 모델에 넣는 문장. 여기서는 차를 움직이지 않는다.
  - 05 대화 (11-18 사용자: 동작은 대화에서 전부, 한국어 · 영어): 주행 · 정지 · 차선 변경 · 물체로 가기는
    chat_command 가 규칙으로 동작을 고르고 그 동작의 **학습한 문장 하나를 그대로** 정책에 넣는다 (모델이 들은 문장을 답에 함께 보인다).
    동작 말이 아니면 글 모델(EXAONE)이 차 상태만 보고 답한다. 비상 정지 · Esc · [정지] = 모델을 거치지 않고 바로 세움.
  - 화면 언어: [English | 한국어] 버튼 (ui/i18n.py). 모델에 넣는 문장은 언어와 상관없이 학습한 영어 문장.
  - 기록은 data/log/drive_studio.log 에 남는다.
  - 위치 초기화: [1차선/2차선 출발선] (사이드바 위쪽), 물체 놓기·옮기기·지우기는 수집 GUI 와 같다.

이 창에는 녹화 기능이 없다 (모델이 운전한 행동이 학습 데이터에 섞이지 않게).
"""

import html
import math
import os
import queue
import re
import threading
import time

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (QCheckBox, QComboBox, QHBoxLayout, QLineEdit, QPushButton, QRadioButton, QTextBrowser)

from vla_pkg import chat_command as CC
from studio_pkg.chat_assistant import TEXT_MODEL, ChatAssistant
from common_pkg.commands import SIM_MAX_SPEED
from studio_pkg.collect_studio import CollectStudio
from studio_pkg.ui import i18n
from studio_pkg.ui.style import card, label
from PySide6.QtWidgets import QListWidget

NPC_MANUAL_SPEED_STEP = 0.2
NPC_MANUAL_STEER_STEPS = 7
NPC_MANUAL_PERIOD_S = 0.25           # 누르는 동안 이 간격으로 다시 쓴다 (npc_car 는 1 초 넘게 안 오면 멈춘다)
# 11-10 "뭐가 보여?" → s50 내부 값 판독기 (smolvla_node probe 파라미터). 주행 중이 아니어도 한 번 추론해 읽는다
_ARRIVAL_RE = re.compile(r"^(?:도착했(?:어|나요|습니까|지)|다\s*왔(?:어|나요)|돡했어|(?:did we|have we)\s+(?:get there|arrive)|are we there)\s*[?!.]*$", re.I)
_SIM_GOTO_MODELS = {
    "box": ("ob_box",), "car": ("parked_car", "npc_car"), "person": ("go_person", "go_person_female", "ob_person"),
    "doll": ("go_dog",), "chair": ("go_chair",), "red cone": ("go_cone_red",),
    "blue object": ("go_cone_blue",), "yellow object": ("go_cone_yellow",),
    "white object": ("go_cone_white",),
}
_LOOK_RE = re.compile(r"(뭐가?\s*(보여|보이|있)|무엇이\s*(보여|보이)|보이는\s*(게|것|거)|앞에\s*(뭐|무엇)|what\s+do\s+you\s+see|what.*see)", re.I)
_PROBE_KO = {"go_cone_red": "빨간 꼬깔", "ob_box": "상자", "parked_car": "주차된 차", "go_person": "사람", "go_dog": "강아지 인형"}
_SIDE_KO = {"left": "왼쪽", "center": "정면", "right": "오른쪽"}


def probe_text(pr):
    """판독기 값 → 한 문장. 13 m 넘거나 확신이 낮으면 종류는 단정하지 않는다 (사전 등록 20261110_2239: 13 m 밖 종류 48 %)."""
    name = _PROBE_KO.get(pr["cls"], pr["cls"])
    side, d = _SIDE_KO.get(pr["side"], pr["side"]), pr["dist_m"]
    if d > 13.0 or pr["cls_p"] < 0.6:
        what = f"물체(종류는 확실하지 않음, 가장 가까운 후보 {name} {pr['cls_p']:.2f})"
    else:
        what = name
    last = what[-1]
    josa = "이" if "가" <= last <= "힣" and (ord(last) - 0xAC00) % 28 else "가"     # 받침 있으면 이
    return (f"VLA 내부 값 판독: {side} 약 {d:.0f} m 앞에 {what}{josa} 보입니다. "
            f"(종류 확신 {pr['cls_p']:.2f} · 방향 확신 {pr['side_p']:.2f}. 물체 하나가 보이는 장면으로만 학습한 판독기라, 물체가 없거나 여러 개면 틀릴 수 있습니다)")


# 11-24: 조건이 붙은 말 (대화 해석기는 조건을 버리고 동작만 실행한다 → 답에서 그 사실을 알린다)
_COND_RE = re.compile(r"(\bwhen\b|\bif\b|\bonce\b|\buntil\b|\bafter\b|\bbefore\b|보이면|나오면|있으면|되면|만나면|전에|후에|까지)", re.I)
_STOP_RE = re.compile(r"^\s*(정지|멈춰|멈춰줘|그만|서|세워|stop|halt|cancel)\s*[.!]?\s*$", re.I)
DEFAULT_SENTENCES = "|".join(f"Drive in lane {n} at {s} speed." for n in (1, 2) for s in ("slow", "normal", "fast"))


def load_trained_sentences(fallback):
    """모델이 학습한 문장 → (목록, 출처). 모델 폴더(COURSE_MODEL)의 trained_sentences.json (변환이 남긴 것) 이 있으면 그것,
    없으면 실행 설정의 문장 목록 (--sentences). 프레임이 많은 문장이 앞 (명령이 같은 동작이면 앞의 것을 고른다)."""
    import json
    model = os.environ.get("COURSE_MODEL", "")
    for path in ([os.environ["COURSE_TRAINED_SENTENCES"]] if os.environ.get("COURSE_TRAINED_SENTENCES") else []) + \
            ([os.path.join(model, "trained_sentences.json"), os.path.join(model, "pretrained_model", "trained_sentences.json"), os.path.join(os.path.dirname(model), "trained_sentences.json")] if model else []):
        try:
            with open(path) as f:
                rows = json.load(f).get("sentences", [])
        except (OSError, ValueError):
            continue
        rows = sorted(rows, key=lambda r: -int(r.get("frames", 0)))
        out = [r["sentence"] for r in rows if r.get("sentence")]
        if out:
            return out, "모델 폴더의 trained_sentences.json"
    return [s for s in fallback.split("|") if s.strip()], "실행 설정의 시험 문장 (모델 폴더에 학습 문장 목록 없음)"


WORLD_MODELS = {"ground", "ego_vehicle", "top_camera"}      # track.world 에 원래 있는 것 — 나머지는 놓은 물체


def world_extras():
    """시뮬에 있는 모델 중 월드 기본 모델이 아닌 것 (GUI 가 놓은 obj*, 평가가 놓은 pt_obj* 등 전부)."""
    import subprocess
    from simulation_pkg.sim_tools import gz_bin
    try:
        out = subprocess.run([gz_bin(), "model", "--list"], capture_output=True, text=True, timeout=15).stdout
    except subprocess.TimeoutExpired:
        return []
    names = [line.strip()[2:] for line in out.splitlines() if line.strip().startswith("- ")]
    return [n for n in names if n not in WORLD_MODELS]


def cleanup_scene(when=""):
    """시뮬에서 월드 기본 모델이 아닌 것을 모두 지우고 차를 2차선 출발선으로. → (지운 수, 출발선 성공 여부)"""
    from studio_pkg.collect_studio import gz
    from simulation_pkg.sim_tools import reset_to_start
    names = world_extras()
    for n in names:
        gz("/world/default/remove", "gz.msgs.Entity", f'name: "{n}", type: MODEL')
    left = world_extras()
    for n in left:                                   # remove 응답이 가끔 유실된다 (goto_objects.sweep_ours 와 같은 이유)
        gz("/world/default/remove", "gz.msgs.Entity", f'name: "{n}", type: MODEL')
    ok = reset_to_start(2)
    print(f"[drive_studio] {when} 정리: 물체 {len(names)}개 지움 (남은 것 {world_extras()}), "
          f"2차선 출발선 {'완료' if ok else '실패'}", flush=True)
    return len(names), ok


class DriveStudio(CollectStudio):
    TITLE = "VLA Studio · 주행 테스트"
    METRIC4 = "정책 지연"

    def __init__(self, link, use_sim=True, chat_host="http://127.0.0.1:11434", sentences=DEFAULT_SENTENCES):
        self.vla = False
        self.chat_log = []
        self.drive_sentences, self.sentence_source = load_trained_sentences(sentences)
        self.drive_npc = False                    # 카메라를 클릭할 때 조종할 차: False = 내 차 · True = 앞차
        self.npc_driving = False                  # 지금 앞차를 조종 중
        self._npc_manual_t = 0.0
        self._npc_manual_speed = 0.0
        self._npc_manual_steer = 0
        self.assistant = ChatAssistant(chat_host)
        self._replies = queue.Queue()             # 대화 스레드 → GUI 스레드
        self._thinking = 0
        self._object_run = None
        super().__init__(link, use_sim)
        self.footer.setText("대화로 조작 · 카메라 클릭 = 수동 · Esc = 비상 정지")
        self.add_reason("대화 모델", f"{TEXT_MODEL} @ {chat_host}")
        self.add_reason("학습 문장", f"{len(self.drive_sentences)}개 · {self.sentence_source}")
        i18n.apply(self)

    # ================================================= 사이드바 (수집용 카드 대신)
    def build_record(self, side):
        if self.use_sim:
            self.build_npc(side)
        drive, dl = card("04  학습한 문장 (확인용)",
                         "확인용 · 동작은 대화에서")
        self.sentence_list = QListWidget()           # 확인용: 고르거나 눌러도 차는 그대로
        self.sentence_list.addItems(self.drive_sentences)
        self.sentence_list.setSelectionMode(QListWidget.NoSelection)
        self.sentence_list.setFocusPolicy(Qt.NoFocus)
        self.sentence_list.setMaximumHeight(min(150, 24 * len(self.drive_sentences) + 8))
        dl.addWidget(self.sentence_list)
        src = label(f"학습 문장 출처: {self.sentence_source}", "muted")
        src.setWordWrap(True)
        dl.addWidget(src)
        r = QHBoxLayout()
        self.now_sentence = label("지금 모델에 넣는 문장: 없음 (정지 · 수동)", "sentence")
        self.now_sentence.setWordWrap(True)
        r.addWidget(self.now_sentence, 1)
        stop = QPushButton("정지")
        stop.setObjectName("stop")
        stop.clicked.connect(self.emergency_stop)
        r.addWidget(stop)
        dl.addLayout(r)
        side.addWidget(drive)
        drive.hide()        # 11-24 사용자: 학습한 문장 칸은 화면에서 뺌 (목록은 대화 명령이 그대로 씀, 기록에는 출처 · 넣은 문장이 남음)
        chat, cl = card("04  대화", "말로 시키기 (한국어 · 영어)")
        # 11-24 사용자: 대화 글자 크기 조절 (가− / 가+, 다음 실행에도 기억)
        r = QHBoxLayout()
        r.addStretch()
        r.addWidget(label("글자", "muted"))
        for text, step in (("가−", -1), ("가+", 1)):
            b = QPushButton(text)
            b.setFixedWidth(44)
            b.clicked.connect(lambda _=False, d=step: self.set_chat_font(self.chat_px + d))
            r.addWidget(b)
        cl.addLayout(r)
        self.chat = QTextBrowser()
        self.chat.setMinimumHeight(220)
        cl.addWidget(self.chat)
        r = QHBoxLayout()
        self.entry = QLineEdit()
        self.entry.setPlaceholderText("예: 주행 시작 · 차선 바꿔 · 정지")
        self.entry.returnPressed.connect(self.send_entry)
        r.addWidget(self.entry, 1)
        send = QPushButton("전송 ↗")
        send.clicked.connect(self.send_entry)
        r.addWidget(send)
        cl.addLayout(r)
        self.direct_instruction = QCheckBox("영어 지시를 모델에 직접 전달 (시뮬)")
        self.direct_instruction.setVisible(self.use_sim)
        self.direct_instruction.setToolTip("예: Go to the green robot. 학습 목록을 거치지 않고 시험합니다.")
        cl.addWidget(self.direct_instruction)
        self.chat_status = label("", "muted")
        cl.addWidget(self.chat_status)
        from PySide6.QtCore import QSettings
        self._settings = QSettings("course_vla", "drive_studio")
        self.chat_px = 13
        self.set_chat_font(int(self._settings.value("chat_px", 13)))
        # CollectStudio.set_sentence 가 쓰는 칸 (화면에는 안 보임)
        self.sentence_edit = QLineEdit()
        self.sentence_edit.hide()
        self.random_expr = QCheckBox()
        self.random_expr.hide()
        self.tag = QLineEdit()
        self.tag.hide()
        # 코드가 값을 쓰므로 숨긴 채 둔다. 정책 지연은 DATA COLLECTION 칸, 정책 문장은 data/log/drive_studio.log
        self.policy_status = label("SmolVLA 모델 로드 대기", "warn")
        self.policy_status.hide()
        self.sentence_label = label("", "muted")
        self.sentence_label.hide()
        side.addWidget(chat, 1)                     # 남는 세로는 채팅이 차지

    # ================================================= 움직이는 차 (10-16)
    # 물체 칸에서 '움직이는 차' 를 골라 [지도에 추가] → 지도 클릭 = 그 근처 차선(1·2 중 가까운 쪽)에 정방향으로 놓는다.
    # 지우기 = 지도에서 선택 → [선택 제거] (또는 전부 치우기). 차마다 조종 프로세스 하나 (simulation_pkg.npc_car).
    # 학생 차에는 아무 값도 넘기지 않는다 — 카메라로만 본다.
    NPC_MODEL = "npc_car"

    def build_npc(self, side):
        box, lay = card("움직이는 차", "앞차 선택 → 전방 카메라 클릭 → W/S 속도 · A/D 조향")
        r = QHBoxLayout()
        for text, cmd in (("출발", "start"), ("차선 변경", "lane"), ("정지", "stop")):
            b = QPushButton(text)
            b.clicked.connect(lambda _c=False, c=cmd: self.npc_command(c))
            r.addWidget(b)
        lay.addLayout(r)
        r = QHBoxLayout()
        r.addWidget(label("카메라 클릭 = 조종할 차", "muted"))
        me, other = QRadioButton("내 차"), QRadioButton("앞차")
        me.setChecked(True)
        other.toggled.connect(lambda on: setattr(self, "drive_npc", on))
        r.addWidget(me)
        r.addWidget(other)
        r.addStretch(1)
        lay.addLayout(r)
        self.npc_status = label("움직이는 차 없음", "muted")
        self.npc_status.setWordWrap(True)
        lay.addWidget(self.npc_status)
        self.npcs = {}                       # entity → {"proc", "lane", "moving"}
        self._npc_seq = 1
        self._npc_poll = 0.0
        side.addWidget(box)
        if hasattr(self, "model_box"):
            self.model_box.addItem("움직이는 차", self.NPC_MODEL)

    def _lane_snap(self, x, y):
        """클릭한 점 → (차선, x, y, 모델 yaw). 진행 방향 = 학생 차 출발 방향과 같은 바퀴 방향."""
        from simulation_pkg.oracle import LaneOracle
        from simulation_pkg.sim_tools import START_POSES, load_track_lanes
        lanes = load_track_lanes()
        best = None
        for lane in (1, 2):
            o = LaneOracle(lanes[f"lane{lane}"])
            n = len(o.pts)
            i = min(range(n), key=lambda k: (o.pts[k][0] - x) ** 2 + (o.pts[k][1] - y) ** 2)
            d = math.hypot(o.pts[i][0] - x, o.pts[i][1] - y)
            sx, sy, syaw = START_POSES[lane]
            j = min(range(n), key=lambda k: (o.pts[k][0] - sx) ** 2 + (o.pts[k][1] - sy) ** 2)
            sh = syaw - math.pi / 2
            step = 1 if o.tan[j][0] * math.cos(sh) + o.tan[j][1] * math.sin(sh) >= 0 else -1
            if best is None or d < best[0]:
                yaw = math.atan2(o.tan[i][1] * step, o.tan[i][0] * step) + math.pi / 2   # 프리우스 메시: 정면 = 모델 -y
                best = (d, lane, o.pts[i][0], o.pts[i][1], yaw)
        return best[1:]

    def obstacle_add(self, model, x, y):
        if model != self.NPC_MODEL:
            return super().obstacle_add(model, x, y)
        import subprocess
        import sys
        from studio_pkg.collect_studio import gz, quat
        lane, px, py, yaw = self._lane_snap(x, y)
        entity = f"npc{self._npc_seq}"
        self._npc_seq += 1
        ob = {"entity": entity, "model": model, "x": px, "y": py, "yaw": yaw, "label": f"움직이는 차 {entity[3:]}"}
        self.objects.append(ob)
        self.last_obj = ob
        self.bev.obstacles = self.objects
        self.bev.update()
        self.save_registry()
        proc = subprocess.Popen([sys.executable, "-m", "simulation_pkg.npc_car", entity, str(lane)], start_new_session=True)
        self.npcs[entity] = {"proc": proc, "lane": lane, "moving": False}
        req = (f'sdf_filename: "model://{model}", name: "{entity}", allow_renaming: false, '
               f'pose: {{position: {{x: {px}, y: {py}, z: 0.0}}, {quat(yaw)}}}')
        self._gz_job(lambda: gz("/world/default/create", "gz.msgs.EntityFactory", req),
                     f"움직이는 차 추가: {lane}차선 ({entity})", on_fail=lambda: self.bus.add_failed.emit(entity))
        self.add_reason("움직이는 차 추가", f"{entity}: {lane}차선 (장면용 · 정책 입력 아님)")
        self.show_npc_status()

    def rotate_selected(self, degrees):
        npc = getattr(self, "npcs", {}).get(self.bev.selected)
        if npc and (npc["moving"] or self.npc_driving):
            self.footer.setText("움직이는 차를 정지시킨 뒤 회전하세요.")
            return
        super().rotate_selected(degrees)

    def obstacle_move(self, entity, x, y):
        if entity not in getattr(self, "npcs", {}):
            return super().obstacle_move(entity, x, y)
        from studio_pkg.collect_studio import gz, quat
        lane, px, py, yaw = self._lane_snap(x, y)
        self.npc_send(entity, f"lane {lane}")
        self.npcs[entity]["lane"] = lane
        req = f'name: "{entity}", position: {{x: {px}, y: {py}, z: 0.0}}, {quat(yaw)}'
        self._gz_job(lambda: gz("/world/default/set_pose", "gz.msgs.Pose", req), f"움직이는 차 이동: {lane}차선")
        self.show_npc_status()

    def obstacle_remove(self, entity):
        npc = getattr(self, "npcs", {}).pop(entity, None)
        if npc is not None:
            self.npc_send(entity, "quit")
            if npc["proc"].poll() is None:
                npc["proc"].terminate()
        super().obstacle_remove(entity)
        if npc is not None:
            self.show_npc_status()

    def npc_send(self, entity, cmd):
        import subprocess
        from simulation_pkg.sim_tools import gz_bin
        subprocess.Popen([gz_bin(), "topic", "-t", f"/{entity}/command", "-m", "gz.msgs.StringMsg", "-p", f'data: "{cmd}"'],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def npc_command(self, cmd):
        """[출발] · [차선 변경] · [정지] — 지도에서 고른 차가 움직이는 차면 그 차만, 아니면 전부."""
        if not self.npcs:
            self.npc_status.setText("먼저 물체 칸에서 '움직이는 차' 를 지도에 추가하세요")
            return
        sel = getattr(self.bev, "selected", None)
        targets = [sel] if sel in self.npcs else list(self.npcs)
        for e in targets:
            if cmd == "start":
                from pathlib import Path
                (Path(os.environ.get("COURSE_VLA_LOG_DIR", "/tmp")) / f"{e}.manual.json").unlink(missing_ok=True)
            self.npc_send(e, cmd)
            n = self.npcs[e]
            if cmd == "lane":
                n["lane"] = 1 if n["lane"] == 2 else 2
            n["moving"] = {"start": True, "stop": False}.get(cmd, n["moving"])
        self.show_npc_status()

    def change_manual_speed(self, delta):
        if not self.npc_driving:
            return super().change_manual_speed(delta)
        if Qt.Key_Space not in self.camera.held:
            self._npc_manual_speed = round(max(-SIM_MAX_SPEED, min(
                SIM_MAX_SPEED, self._npc_manual_speed + delta * NPC_MANUAL_SPEED_STEP)), 2)
            self.npc_manual_tick(force=True)

    def change_manual_steering(self, delta):
        if not self.npc_driving:
            return super().change_manual_steering(delta)
        if Qt.Key_Space not in self.camera.held:
            self._npc_manual_steer = max(-NPC_MANUAL_STEER_STEPS, min(
                NPC_MANUAL_STEER_STEPS, self._npc_manual_steer + delta))
            self.npc_manual_tick(force=True)

    def manual_space_pressed(self):
        if not self.npc_driving:
            return super().manual_space_pressed()
        self._npc_manual_speed = 0.0
        self._npc_manual_steer = 0
        self.npc_manual_tick(force=True)

    def npc_manual_tick(self, force=False):
        speed, steer = self._npc_manual_speed, self._npc_manual_steer
        if force or time.monotonic() - self._npc_manual_t >= NPC_MANUAL_PERIOD_S:
            self.npc_write_manual(speed, steer / NPC_MANUAL_STEER_STEPS)
        self.camera.drive_text = f"앞차 · 속도 {self.speed_text(speed)} · 조향 {steer:+d}단 · W/S · A/D · Space 정지"

    def npc_write_manual(self, v, turn):
        """지도에서 고른 움직이는 차, 없으면 전부."""
        import json
        import os
        sel = getattr(self.bev, "selected", None)
        d = os.environ.get("COURSE_VLA_LOG_DIR", "/tmp")
        for e in ([sel] if sel in self.npcs else list(self.npcs)):
            tmp = os.path.join(d, f"{e}.manual.json.tmp")
            with open(tmp, "w") as f:
                json.dump({"v": v, "turn": turn, "t": time.time()}, f)
            os.replace(tmp, os.path.join(d, f"{e}.manual.json"))
            self.npcs[e]["moving"] = "수동"
        self._npc_manual_t = time.monotonic()

    def show_npc_status(self):
        if not self.npcs:
            self.npc_status.setText("움직이는 차 없음")
            return
        self.npc_status.setText(" · ".join(f"{e[3:]}번 {n['lane']}차선 {'수동' if n['moving'] == '수동' else '주행' if n['moving'] else '정지'}"
                                           for e, n in self.npcs.items()))

    def poll_npc_positions(self, now):
        """조종 프로세스가 쓰는 자세 파일 → 지도 위 위치 (2 Hz)."""
        if not getattr(self, "npcs", None) or now - self._npc_poll < 0.5:
            return
        import json
        import os
        self._npc_poll = now
        d = os.environ.get("COURSE_VLA_LOG_DIR", "/tmp")
        moved = False
        for ob in self.objects:
            if ob["entity"] in self.npcs:
                try:
                    with open(os.path.join(d, f"{ob['entity']}.pose.json")) as f:
                        pose = json.load(f).get("pose")
                except (OSError, ValueError):
                    continue
                if pose:
                    ob["x"], ob["y"], ob["yaw"] = pose
                    moved = True
        if moved:
            self.bev.update()

    def fill_expressions(self, _i=None):
        from studio_pkg.collect_studio import load_sentence_groups
        self.groups = load_sentence_groups()
        if not self.chat_log or not getattr(self, "sentence", None):
            self.set_sentence(self.drive_sentences[0])

    def set_sentence(self, text):
        footer = i18n.source(self.footer)                # 화면 언어가 영어여도 원문(한국어)을 되돌려 놓는다
        super().set_sentence(text)
        self.footer.setText(footer)                     # 수집 GUI 의 '녹화' 안내 문구는 여기선 안 맞다

    def publish_instruction(self):
        super().publish_instruction()
        self.sentence_label.setText(f"정책 문장: “{self.sentence}”")
        self.show_now_sentence()

    def show_now_sentence(self):
        """04 칸: 지금 모델에 넣는 문장 표시 + 목록에서 굵게."""
        if not hasattr(self, "now_sentence"):
            return
        on = self.vla and self.sentence
        self.now_sentence.setText(f"지금 모델에 넣는 문장: “{self.sentence}”" if on else "지금 모델에 넣는 문장: 없음 (정지 · 수동)")
        for i in range(self.sentence_list.count()):
            it = self.sentence_list.item(i)
            f = it.font()
            f.setBold(bool(on) and it.text() == self.sentence)
            it.setFont(f)

    def build_oracle(self, side):
        pass                                             # 테스트 GUI 에는 오라클 수집이 없다

    def build_summary(self, side):
        pass

    def refresh_summary(self):
        pass

    def record_action(self, what):
        pass                                             # 녹화 없음 (R/Enter/Backspace 무시)

    def manual_lane(self, lane):
        pass                                             # 1 · 2 키는 수집 GUI 전용 (문장은 대화에서 고른다)

    # ================================================= 채팅 · Reasoning
    def add_chat(self, role, text):
        colors = {"user": "#6de3ce", "assistant": "#dce7f7", "system": "#8c9db5", "error": "#ffb8bd"}
        names = {"user": "YOU", "assistant": "VLA", "system": "STUDIO", "error": i18n.tr("알림")}
        if role in {"system", "error"}:
            text = i18n.tr(str(text))                    # 코드가 쓴 안내 글은 화면 언어로 (대화 답은 입력한 언어로 이미 씀)
        if role in {"user", "assistant", "error"}:
            self.record_event(("입력: " if role == "user" else "") + str(text))
        align = "right" if role == "user" else "left"
        self.chat_log.append(f'<p align="{align}" style="color:{colors[role]}; margin-top:10px">'
                             f'<b>{names[role]}</b><br>{html.escape(str(text))}</p>')
        self.chat.setHtml("".join(self.chat_log[-60:]))
        self.chat.verticalScrollBar().setValue(self.chat.verticalScrollBar().maximum())

    def set_chat_font(self, px):
        """대화 칸 · 입력 칸 글자 크기 (10 ~ 28 px)."""
        self.chat_px = max(10, min(28, int(px)))
        effective_px = round(self.chat_px * getattr(self, "ui_font_scale", 100) / 100)
        self.chat.setStyleSheet(f"font-size: {effective_px}px;")
        self.entry.setStyleSheet(f"font-size: {effective_px}px;")
        self._settings.setValue("chat_px", self.chat_px)

    def on_ui_font_scale(self, _percent):
        if hasattr(self, "chat_px"):
            self.set_chat_font(self.chat_px)

    def add_reason(self, head, text=""):
        """판단 과정은 화면에 띄우지 않고 data/log/drive_studio.log 에 남긴다 (11-06 사용자: Reasoning 칸 뺌)."""
        self.log_line(f"{head} · {text}" if text else head)

    def record_event(self, text):
        self.log_line(text)

    def log_line(self, text):
        try:
            with open(os.path.join(os.environ.get("COURSE_VLA_LOG_DIR", "/tmp"), "drive_studio.log"), "a") as f:
                f.write(f"{time.strftime('%H:%M:%S')} {text}\n")
        except OSError:
            pass

    def send_entry(self):
        text = " ".join(self.entry.text().split())
        if not text:
            return
        self.entry.clear()
        self.send_chat(text)

    def send_chat(self, text):
        self.add_chat("user", text)
        if _ARRIVAL_RE.fullmatch(text.strip()):
            self.add_chat("assistant", self.arrival_reply())
            return
        if _STOP_RE.match(text) and not self.vla:          # 서 있을 때 "정지" = 그냥 확인
            self.emergency_stop()
            self.say(text, ("차를 세웠습니다 (이미 서 있었음).", "I stopped (I was already standing still)."), "정지했습니다.", "Stopped.")
            return
        if _LOOK_RE.search(text):
            self._thinking += 1
            self.chat_status.setText("VLA 판독 중…")
            sent = self.sentence if self.vla else (self.drive_sentences[0] if self.drive_sentences else "")
            threading.Thread(target=lambda: self._replies.put(self.look_reply(sent)), daemon=True).start()
            return
        intent = CC.parse(text)
        if self.use_sim and self.direct_instruction.isChecked() and (not intent or intent.act not in ("stop", "estop")):
            if CC.is_korean(text):
                self.add_chat("assistant", "직접 전달할 영어 지시를 써 주세요. 예: Go to the green robot.")
            else:
                self.start_observed_policy(text, text, intent)
            return
        if intent is not None:
            self.run_command(intent, text)
            return
        self._thinking += 1
        self.chat_status.setText("답을 쓰는 중…")
        state = self.state_text()
        threading.Thread(target=lambda: self._replies.put(self.assistant.reply(text, state, en=i18n.is_en())), daemon=True).start()

    def run_command(self, intent, text):
        """대화 명령 → 학습한 문장 하나를 그대로 정책에. 답에는 고른 동작과 모델이 받은 문장을 함께 보인다."""
        ko = not i18n.is_en()                  # 11-24: 답 언어 = 화면 언어 토글
        if intent.act == "estop":
            self.emergency_stop()
            self.say(text, ("비상 정지로 차를 바로 세웠습니다.", "I made an emergency stop."), "비상 정지했습니다.", "Emergency stop.")
            return
        sent, why = CC.pick(intent, self.drive_sentences, self.sentence if self.vla else None, requested=text)
        self.add_reason("대화 명령", f"“{text}” → {intent} → {sent or why}")
        if intent.act == "stop" and (sent is None or not self.vla):
            self.emergency_stop()                         # 학습한 정지 문장이 없으면 GUI 가 바로 세운다
            self.say(text, ("차를 세웠습니다.", "I stopped."), "정지했습니다.", "Stopped.")
            return
        if sent is None and intent.act == "goto":
            if self.use_sim and not _COND_RE.search(text):
                if not CC.is_korean(text):
                    self.start_observed_policy(text, text, intent)
                    return
                if not CC.is_korean(intent.noun):
                    self.start_observed_policy(text, f"Go to the {intent.noun}.", intent)
                    return
            self.say(text, ("학습 문장에 해당 물체가 없습니다.", "No trained sentence matches that object."),
                     "학습 문장에 없는 물체예요. 시뮬에서는 영어 지시를 직접 전달해 시험할 수 있어요." if self.use_sim else
                     "이 모델의 학습 문장에 그 물체가 없어요.",
                     "This object is outside the training list. You can test it with a direct English instruction in simulation." if self.use_sim else
                     "That object is outside the model’s training list.")
            return
        if sent is None:
            msg = CC.NOT_TRAINED.get(why, ("그 동작은 이 모델이 배운 문장으로 고를 수 없습니다.", "No trained sentence matches that action."))
            self.add_chat("assistant", msg[0 if ko else 1] + " " + CC.HELP[0 if ko else 1])
            return
        if intent.act == "stop":
            self.start_policy(sent)
            self.say(text, ("서는 중입니다.", "I am stopping."), "세우는 중입니다.", "Stopping.")
        else:
            self.start_observed_policy(text, sent, CC.resolved(intent, sent))

    def start_observed_policy(self, text, sent, intent):
        self.last_object_intent = intent if intent and intent.act == "goto" else None
        self.start_policy(sent)
        if self.last_object_intent is not None:
            self._object_run = {"started": time.monotonic(), "intent": intent, "sent": self.sentence,
                                "had_drive": False, "result": None, "since": None}
        self.observe(text, self.sentence, intent)

    OBSERVE_S = 3.5

    def observe(self, text, sent, intent):
        snap = self.link.snapshot()
        if getattr(self, "_obs", None) is not None:
            self._thinking -= 1
        self._obs = observation = {"t0": time.monotonic(), "text": text, "sent": sent, "intent": intent,
                                   "cmds": [], "pose0": snap.get("pose")}
        self._thinking += 1
        self.chat_status.setText("VLA 움직임 보는 중…")
        QTimer.singleShot(int(self.OBSERVE_S * 1000), lambda: self.finish_observe(observation))

    def lane_offsets(self, pose):
        """시뮬 차선 중심선까지 거리 (화면 · 답 전용, 모델 입력 아님). 실차 · 좌표 없으면 None."""
        lanes = getattr(self.bev, "lanes", None) or {}
        if pose is None or not lanes:
            return None
        out = {}
        for k in (1, 2):
            pts = lanes.get(f"lane{k}") or []
            best = 1e9
            for (ax, ay), (bx, by) in zip(pts, pts[1:] + pts[:1]):
                dx, dy = bx - ax, by - ay
                L2 = dx * dx + dy * dy or 1e-9
                t = max(0.0, min(1.0, ((pose[0] - ax) * dx + (pose[1] - ay) * dy) / L2))
                best = min(best, math.hypot(ax + t * dx - pose[0], ay + t * dy - pose[1]))
            out[k] = best
        return out

    def finish_observe(self, ob):
        if self._obs is not ob:
            return
        self._obs = None
        self._thinking = max(0, self._thinking - 1)
        if not self.vla or self.sentence != ob["sent"]:
            return
        intent = ob["intent"]
        if intent is None or intent.act == "goto":
            self.describe_object_attempt(ob)
            return
        ko = not i18n.is_en()
        cmds = [c for c in ob["cmds"] if c]
        v = sum(c[0] for c in cmds) / len(cmds) if cmds else 0.0
        w = sum(c[1] for c in cmds) / len(cmds) if cmds else 0.0
        o0, o1 = self.lane_offsets(ob["pose0"]), self.lane_offsets(self.link.snapshot().get("pose"))
        tgt = ob["intent"].lane
        if ko:
            facts = [f"지시를 받고 {self.OBSERVE_S:.0f} 초 동안 VLA 가 낸 명령: 평균 속도 {v:.1f} m/s, 회전 {w:+.2f} rad/s "
                     f"({'왼쪽' if w > 0.05 else '오른쪽' if w < -0.05 else '거의 직진'})."]
            if o0 and o1:
                near = min(o1, key=o1.get)
                facts.append(f"차 위치: 지금 {near}차선 중심선에서 {o1[near]:.1f} m (처음 1차선 {o0[1]:.1f} m · 2차선 {o0[2]:.1f} m → "
                             f"지금 1차선 {o1[1]:.1f} m · 2차선 {o1[2]:.1f} m).")
                if tgt:
                    d = o0[tgt] - o1[tgt]
                    facts.append(f"요청한 {tgt}차선 쪽으로 {d:+.1f} m " + ("다가감." if d > 0.2 else "멀어짐." if d < -0.2 else "거의 변화 없음."))
        else:
            facts = [f"VLA commands in the {self.OBSERVE_S:.0f} s after the instruction: mean speed {v:.1f} m/s, turn {w:+.2f} rad/s "
                     f"({'left' if w > 0.05 else 'right' if w < -0.05 else 'about straight'})."]
            if o0 and o1:
                near = min(o1, key=o1.get)
                facts.append(f"Position: now {o1[near]:.1f} m from the lane {near} centre line "
                             f"(lane 1 {o0[1]:.1f} → {o1[1]:.1f} m, lane 2 {o0[2]:.1f} → {o1[2]:.1f} m).")
                if tgt:
                    d = o0[tgt] - o1[tgt]
                    facts.append(f"Moved {d:+.1f} m towards the requested lane {tgt}.")
        # 채팅에는 관찰한 주행 상태만 간단히 전달한다.
        if not cmds:
            summ = ("VLA 가 아직 명령을 내지 않았습니다.", "The VLA has not output any command yet.")
        elif v < 0.2:
            summ = ("서 있거나 거의 멈춰 있습니다.", "Standing still or nearly stopped.")
        elif o0 and o1 and tgt:
            d = o0[tgt] - o1[tgt]
            if o1[tgt] <= 0.8:
                summ = (f"요청한 {tgt}차선 안에서 달리고 있습니다.", f"Driving inside the requested lane {tgt}.")
            elif d > 0.2:
                summ = (f"{tgt}차선 쪽으로 옮겨 가는 중입니다 (아직 도착 안 함).", f"Moving towards lane {tgt} (not there yet).")
            elif d < -0.2:
                summ = (f"요청한 {tgt}차선에서 멀어지고 있습니다.", f"Moving away from the requested lane {tgt}.")
            else:
                cur = min(o1, key=o1.get)
                summ = (f"아직 {cur}차선에 그대로 있습니다 ({tgt}차선으로 옮기기 시작하지 않음).",
                        f"Still in lane {cur} (has not started moving to lane {tgt}).")
        else:
            summ = ("주행 중입니다.", "Driving.")
        done = ("[요약] " if ko else "[Summary] ") + summ[0 if ko else 1] + " " + " ".join(facts if cmds else []) + \
            (f" [모델에 넣은 문장] {ob['sent']}" if ko else f" [Sentence given to the model] {ob['sent']}")
        reply = summ[0 if ko else 1]
        m = _COND_RE.search(ob["text"])
        if m:
            cond = ob["text"][m.start():].strip()
            done += (f" [전달 안 됨] 사용자 말의 조건 '{cond}' 은 VLA 에 전달되지 않았습니다 (이 모델은 조건을 배우지 않음)." if ko
                     else f" [Not passed on] The condition '{cond}' was not given to the VLA (this model never learned conditions).")
            reply += (" 추가 조건은 주행 모델에 전달되지 않았습니다." if ko
                      else " The additional condition was not passed to the driving model.")
        self.add_reason("VLA 행동", done)
        self.assistant.history.append({"role": "user", "content": ob["text"]})
        self.assistant.history.append({"role": "assistant", "content": reply})
        self.add_chat("assistant", reply)

    def target_measurement(self, intent, pose):
        if not self.use_sim or intent is None or pose is None:
            return None
        from simulation_pkg.goto_objects import POINT_FLEET
        from common_pkg.commands import standoff

        noun = intent.noun.removeprefix("the ")
        models = _SIM_GOTO_MODELS.get(noun, ())
        matches = [obj for obj in self.objects if obj["model"] in models]
        if len(matches) != 1:
            return None
        target = matches[0]
        dx, dy = target["x"] - pose[0], target["y"] - pose[1]
        bearing = (math.atan2(dy, dx) - (pose[2] - math.pi / 2) + math.pi) % (2 * math.pi) - math.pi
        radius = POINT_FLEET.get("parked_car" if target["model"] == "npc_car" else target["model"])
        return math.hypot(dx, dy), math.degrees(bearing), standoff(radius[1]) if radius else None

    def arrival_reply(self):
        snap = self.link.snapshot()
        intent = getattr(self, "last_object_intent", None)
        target = self.target_measurement(intent, snap.get("pose"))
        ko = not i18n.is_en()
        if target is None:
            return ("지도에서 마지막 지시의 목표를 하나로 특정할 수 없어서 도착 여부를 확인할 수 없어요." if self.use_sim else
                    "실차에서는 목표까지의 거리와 정지 여부를 확인할 위치 정보가 없어요.") if ko else \
                   "I can't verify arrival without an unambiguous target position."
        distance, bearing, _ = target
        if self.object_arrived(snap, target, time.monotonic()):
            return "지도 기준으로 목표 앞에 도착해 멈췄어요." if ko else "The map shows the car stopped in front of the target."
        direction = ("왼쪽" if bearing > 15 else "오른쪽" if bearing < -15 else "정면") if ko else \
                    ("left" if bearing > 15 else "right" if bearing < -15 else "ahead")
        return (f"아직 도착을 확인하지 못했어요. 지도에서 목표는 {direction} {distance:.1f}m에 있어요." if ko else
                f"Arrival isn't confirmed yet. The map puts the target {distance:.1f} m away, {direction}.")

    @staticmethod
    def object_arrived(snap, target, now):
        if target is None or snap.get("odom") is None or now - snap.get("odom_wall", 0.0) >= 1.0:
            return False
        distance, bearing, standoff = target
        return (standoff is not None and abs(bearing) <= 15.0 and abs(distance - standoff) <= 1.0
                and abs(snap["odom"].twist.twist.linear.x) < 0.10)

    def report_object_outcome(self, snap, now):
        run = self._object_run
        if run is None or not self.vla:
            return
        if self.sentence != run["sent"]:
            self._object_run = None
            return
        result = None
        if self.use_sim:
            target = self.target_measurement(run["intent"], snap.get("pose"))
            if snap.get("odom_wall", 0.0) > run["started"] and self.object_arrived(snap, target, now):
                result = ("목표물 앞에 도착해서 멈췄어요.", "I've arrived and stopped in front of the target.")
        else:
            vehicle = snap.get("vehicle") or {}
            wall = snap.get("vehicle_wall", 0.0)
            car = vehicle.get("car")
            if run["started"] < wall and now - wall < 0.5:
                if vehicle.get("reason") == "car_fault":
                    result = ("조향 오류로 구동이 중단됐어요. 도착 여부는 확인하지 못했어요.",
                              "A steering fault interrupted drive. Arrival is unverified.")
                elif car is not None and vehicle.get("reason") in ("ok", "no_reverse"):
                    if car["left"] or car["right"]:
                        run["had_drive"] = True
                    elif run["had_drive"]:
                        result = ("모터 출력이 0으로 유지되고 있어요. 목표 앞에 도착했는지는 확인하지 못했어요.",
                                  "Motor output is staying at zero. Arrival is unverified.")
        if result != run["result"]:
            run["result"], run["since"] = result, now
        if result is not None and now - run["since"] >= 1.0:
            self._object_run = None
            if getattr(self, "_obs", None) is not None:
                self._obs = None
                self._thinking = max(0, self._thinking - 1)
            self.add_chat("assistant", result[1 if i18n.is_en() else 0])

    def describe_object_attempt(self, observation):
        pose0, pose1 = observation["pose0"], self.link.snapshot().get("pose")
        distance = math.dist(pose0[:2], pose1[:2]) if pose0 is not None and pose1 is not None else None
        commands = observation["cmds"]
        intent = observation["intent"]
        subject_ko = CC.describe(intent, True) if intent else "입력한 지시"
        subject_en = CC.describe(intent, False) if intent else "the requested action"
        if distance is not None:
            if distance < 0.15:
                outcome = ("관찰한 동안 차는 거의 움직이지 않았어요.", "The car barely moved during the observation.")
            else:
                outcome = (f"차 위치가 {distance:.1f}m 바뀌었어요. 목표에 도착했는지는 확인되지 않았어요.",
                           f"The car moved {distance:.1f} m. Arrival at the target is unverified.")
        elif commands:
            v = sum(cmd[0] for cmd in commands) / len(commands)
            outcome = (f"정책이 평균 {v:+.2f}의 전진·후진 명령을 냈어요. 실제 이동은 확인할 수 없어요.",
                       f"The policy issued a mean speed command of {v:+.2f}. Actual movement is unverified.")
        else:
            outcome = ("관찰 시간 동안 주행 명령을 확인하지 못했어요.",
                       "No drive command was observed during the observation window.")
        target0 = self.target_measurement(intent, pose0)
        target1 = self.target_measurement(intent, pose1)
        if target0 is not None and target1 is not None:
            before, initial_bearing, _ = target0
            after, final_bearing, _ = target1
            side_ko = "왼쪽" if final_bearing > 15 else "오른쪽" if final_bearing < -15 else "정면"
            side_en = "left" if final_bearing > 15 else "right" if final_bearing < -15 else "ahead"
            if before - after < 0.15:
                motion_ko = "관찰한 동안 목표에 가까워지지 않았어요."
                motion_en = "The car did not get closer during the observation."
            else:
                motion_ko = f"목표에 {before - after:.1f}m 가까워졌어요."
                motion_en = f"The car moved {before - after:.1f} m closer."
            outcome = (f"{motion_ko} 지도에서 목표는 {side_ko} {after:.1f}m에 있어요.",
                       f"{motion_en} The map puts the target {after:.1f} m away, {side_en}.")
            self.add_reason("목표 방위", f"{initial_bearing:+.1f}° → {final_bearing:+.1f}° (왼쪽 +)")
        reply = (f"{subject_ko} 지시를 보냈어요. {outcome[0]}",
                 f"I sent the instruction to {subject_en}. {outcome[1]}" if intent else
                 f"I sent the requested instruction. {outcome[1]}")
        self.add_reason("VLA 행동", f"{observation['sent']} · {reply[0]}")
        self.say(observation["text"], reply, *reply)

    def say(self, text, done, fallback_ko, fallback_en):      # done = (한국어 사실, 영어 사실)
        """동작은 이미 했다. 답은 글 모델이 대화처럼 한 문장으로 (안 되면 짧은 기본 문구)."""
        ko = not i18n.is_en()                  # 11-24: 답 언어 = 화면 언어 토글 (입력 언어와 상관없이)
        fallback = fallback_ko if ko else fallback_en
        done = done[0 if ko else 1]
        state = self.state_text()
        self._thinking += 1
        self.chat_status.setText("답을 쓰는 중…")
        threading.Thread(target=lambda: self._replies.put(self.assistant.ack(text, done, state, en=not ko) or fallback),
                         daemon=True).start()

    def look_reply(self, sentence):
        """정책 노드에 한 번 추론을 부탁하고 (/policy/look), 그 뒤 온 판독 값을 기다린다 (최대 5 초)."""
        t0 = time.time()
        self.link.send_look(sentence)
        for _ in range(50):
            time.sleep(0.1)
            pr = (self.link.snapshot().get("policy") or {}).get("probe")
            if pr and pr.get("wall", 0) >= t0:
                return probe_text(pr)
        return "VLA 판독 값을 받지 못했습니다. 현재 모델에 판독기가 설정되어 있지 않습니다."

    def start_policy(self, text):
        """문장을 그대로 정책에 넣는다. 처음이면 VLA 주행을 켜고, 주행 중이면 입력만 바뀐다."""
        text = " ".join(text.split())
        if not text:
            return
        self._object_run = None
        self.set_sentence(text)
        self.add_reason("정책 문장", f"“{text}”")
        if not self.vla:
            self.set_vla(True)
        else:
            self.publish_instruction()

    def drain_replies(self):
        while True:
            try:
                out = self._replies.get_nowait()
            except queue.Empty:
                break
            self._thinking = max(0, self._thinking - 1)
            if out is None:
                self.add_chat("error", i18n.tr("대화 모델 답을 받지 못했습니다 (서버 연결 확인). 주행에는 영향이 없습니다."))
            else:
                self.add_chat("assistant", out)
        if not getattr(self, "_obs", None):
            self.chat_status.setText("답을 쓰는 중…" if self._thinking else "")

    def state_text(self):
        snap = self.link.snapshot()
        odom = snap.get("odom")
        speed = abs(odom.twist.twist.linear.x) if odom is not None else 0.0
        return ", ".join([f"속도 {speed:.1f} m/s ({'정지해 있음' if speed < 0.05 else '움직이는 중'})",
                          f"VLA 주행 중, 문장 “{self.sentence}”" if self.vla else "수동 모드(모델이 운전하지 않음)"])

    def vla_was_on(self):
        return getattr(self, "_vla_prev", False)

    def set_vla(self, on):
        self._vla_prev, self.vla = self.vla, on
        if on:
            self.camera.clearFocus()
            self.v = self.w = 0.0
            self.publish_instruction()
            self.link.send_mode("vla")
            self.record_event(f"VLA 주행 시작 · “{self.sentence}”")
        else:
            self._object_run = None
            if self.vla_was_on():
                self.record_event("수동 / 정지")
            self.link.send_mode("manual")
            self.link.send_cmd(0.0, 0.0)
        self.show_now_sentence()

    def set_manual(self, on):
        if on and self.drive_npc:
            if self.npcs:                                # 앞차 조종: 내 차는 건드리지 않는다 (VLA 면 그대로 달린다)
                self.npc_driving = True
                self.manual_space_pressed()
                self.footer.setText("앞차 조종 중 · 내 차는 그대로 · 다른 곳을 클릭하거나 Esc 로 해제")
                return
            self.add_chat("system", "움직이는 차가 없어 내 차를 수동 조종합니다")
        if not on and self.npc_driving:
            self.npc_driving = False
            if self.npcs:
                self.npc_write_manual(0.0, 0)            # 키를 뗀 것으로
            self.camera.drive_text = ""
            self.footer.setText("앞차 조종 해제 · 앞차는 감속해 멈춥니다")
            self.show_npc_status()
            return
        if on and self.vla:
            self.set_vla(False)                          # 카메라를 클릭하면 수동으로
            self.add_chat("system", "수동주행으로 바꿈 (전방 카메라 클릭)")
        super().set_manual(on)

    def sends_manual_cmd(self):
        return not self.vla

    def emergency_stop(self):
        if self.vla:
            self.add_chat("error", "비상 정지")
        self.set_vla(False)
        super().emergency_stop()

    def on_key(self, key):
        from PySide6.QtCore import Qt
        if key == Qt.Key_Escape:
            self.emergency_stop()
            return True
        return False

    def keyPressEvent(self, event):
        from PySide6.QtCore import Qt
        if event.key() == Qt.Key_Escape:
            self.emergency_stop()
        else:
            super().keyPressEvent(event)

    def reset(self, lane):
        self.set_vla(False)
        super().reset(lane)
        self.add_chat("system", f"{lane}차선 출발선으로 위치 초기화 (정지 · 수동)")

    def closeEvent(self, event):
        """10-16 사용자: 창을 끄면 남은 물체를 모두 지우고 차를 2차선 출발선으로 (다음 시험이 깨끗한 장면에서 시작).

        정리는 따로 띄운 프로세스가 한다: 창 안에서 하면 gz 호출 동안 창이 멈춰 '응답하지 않음' 이 뜨고,
        scripts/stop.sh 가 기다리다 강제 종료하면 정리가 중간에 끊겼다 (10-16 13:3x). 켤 때도 한 번 더 정리한다 (sync_from_sim).
        """
        sim_alive = time.monotonic() - self.link.snapshot().get("odom_wall", 0.0) < 3.0   # 시뮬이 없으면 gz 를 기다리지 않는다
        if self.use_sim and sim_alive and not getattr(self, "_cleaned", False):
            import subprocess
            import sys
            self._cleaned = True
            self.timer.stop()
            self.link.send_mode("manual")
            self.link.send_cmd(0.0, 0.0)
            self.objects = []
            self.save_registry()
            subprocess.Popen([sys.executable, "-c", "from studio_pkg.drive_studio import cleanup_scene; cleanup_scene('종료')"],
                             start_new_session=True)
        for n in getattr(self, "npcs", {}).values():
            if n["proc"].poll() is None:
                n["proc"].terminate()
        super().closeEvent(event)

    def sync_from_sim(self):
        """(수집 GUI 는 지난 물체를 다시 불러오지만) 테스트 GUI 는 켤 때 장면을 비우고 2차선 출발선에서 시작한다.
        지난번에 정리 없이 꺼졌어도(강제 종료 등) 깨끗하게 시작하도록."""
        n, ok = cleanup_scene("시작")
        self.objects = []
        self.save_registry()
        self.bus.message.emit(f"시작 정리: 물체 {n}개 지움 · 2차선 출발선 {'완료' if ok else '실패'}")


    # ================================================= 20 Hz (녹화 대신 정책 상태)
    def update_record_ui(self, snap, now):
        self.poll_npc_positions(now)
        if self.npc_driving:
            self.npc_manual_tick()
        for text in self.link.pop_chat():
            self.send_chat(text)
        for text in self.link.pop_sentence():
            self.start_policy(text)
        pol = snap.get("policy") or {}
        self.report_object_outcome(snap, now)
        observation = getattr(self, "_obs", None)
        policy_wall = snap.get("policy_wall", 0.0)
        if (observation and policy_wall > observation["t0"] and self.vla and pol.get("mode") == "vla"
                and pol.get("instruction") == observation["sent"] and pol.get("cmd")
                and policy_wall != observation.get("last_sample")):
            observation["cmds"].append(pol["cmd"])
            observation["last_sample"] = policy_wall
        self.drain_replies()
        alive = now - snap.get("policy_wall", 0.0) < 3.0
        lat = pol.get("latency_ms")
        self.metrics["rec"].setText(f"{lat:.0f} ms" if alive and lat else "—")
        if not alive:
            text, name = "SmolVLA 모델 준비 중 — 터미널 로그를 확인하세요", "warn"
        elif pol.get("last_error"):
            text, name = f"SmolVLA 추론 오류: {pol.get('last_error')}", "warn"
        else:
            text = (f"SmolVLA (로컬 GPU) · {('VLA 주행' if self.vla else '수동')} · "
                    f"행동 남은 수 {pol.get('queue', 0)} · 빈 구간 {pol.get('underruns', 0)}")
            name = "status"
        self.policy_status.setText(text)
        self.policy_status.setObjectName(name)
        self.policy_status.style().polish(self.policy_status)


def main():
    import argparse
    import os
    import signal
    from PySide6.QtWidgets import QApplication
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-sim", action="store_true", help="실제 차량: Gazebo 화면·리셋·물체 끄기")
    ap.add_argument("--sentences", default=DEFAULT_SENTENCES, help="주행 문장 목록, | 로 구분")
    args, _ros = ap.parse_known_args()
    import faulthandler
    faulthandler.register(signal.SIGUSR1, all_threads=True)   # 멈췄을 때: kill -USR1 <pid> → 모든 스레드 스택을 stderr 로
    if not args.no_sim:
        os.environ.setdefault("QT_QPA_PLATFORM", "xcb")
    from studio_pkg.ros_link import RosLink
    app = QApplication([])
    link = RosLink("drive_studio")
    window = DriveStudio(link, use_sim=not args.no_sim, sentences=args.sentences)
    window.show()
    # 11-25: 창을 화면에 꽉 차게 (최대화). 화면 없이 도는 수집 (QT_QPA_PLATFORM=offscreen) 은 원래 크기 그대로.
    # showMaximized() 는 이 데스크톱 (GNOME · X11) 에서 무시되어, 창이 뜬 뒤에 최대화 상태를 준다
    if app.platformName() != "offscreen":
        QTimer.singleShot(300, lambda: window.setWindowState(window.windowState() | Qt.WindowMaximized))
    signal.signal(signal.SIGINT, lambda *_: window.close())
    keep = QTimer()
    keep.start(200)
    keep.timeout.connect(lambda: None)
    app.exec()


if __name__ == "__main__":
    main()
