"""11-16 학생용 학습 스튜디오 (노트북). ROS 없이 뜬다.

    ./gui/train_studio.sh            (또는 ros2 run studio_pkg train_studio)

한 화면에서
1. 데이터: 과정 (online · offline) 의 수집 폴더를 보고 문장별 · 물체별 수와 경고를 보인다.
2. 학습: 로컬 CUDA GPU에서 실행하거나 Colab에 올릴 ZIP을 만든다.
3. 모델: 로컬에서 학습하거나 Colab에서 가져온 모델로 시험 주행
   (scripts/vla_driving.sh up --course <과정> --model data/models/<RUN> [--real]) 을 띄운다.
"""
import hashlib
import json
import os
import pathlib
import re
import shutil
import signal
import subprocess
import sys
import webbrowser
import zipfile
from datetime import datetime, timedelta

from PySide6.QtCore import QProcess, Qt, QTimer
from PySide6.QtWidgets import (QApplication, QCheckBox, QComboBox, QFileDialog, QGridLayout, QHBoxLayout, QLabel, QLineEdit, QListWidget, QListWidgetItem,
                               QMainWindow, QMessageBox, QPlainTextEdit, QProgressBar, QPushButton, QScrollArea, QSpinBox, QTableWidget, QTableWidgetItem,
                               QWidget, QHeaderView)

from common_pkg import commands as C
from data_collection_pkg import dataset
from studio_pkg.ui.style import STYLE, card, label, install_font_controls

WS = C.workspace_dir()
# 11-25: 학생은 본인 계정의 Colab 에 제공 노트북을 올려서 쓴다 (저장소가 비공개라 github 주소로는 Colab 에서 열리지 않는다).
COLAB_URL = "https://colab.research.google.com/"
NOTEBOOKS = {course: WS / "colab" / f"train_{course}.ipynb" for course in C.COURSES}

# Proportional GUI fonts distort tqdm's text bar. Read its actual step counters instead.
TRAIN_PROGRESS = re.compile(r"Training:\s*\d+%\|[^|]*\|\s*(\d+)\s*/\s*(\d+)\s*\[([^\]]*)\]")
ANSI_ESCAPE = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")


def _seconds(text):
    """tqdm 시간 '12:34' · '1:02:03' → 초. 아직 모르면 ('?') None."""
    parts = text.strip().split(":")
    if not 2 <= len(parts) <= 3 or not all(part.isdigit() for part in parts):
        return None
    seconds = 0
    for part in parts:
        seconds = seconds * 60 + int(part)
    return seconds


def _duration(seconds):
    hours, minutes = divmod(max(0, int(round(seconds / 60))), 60)
    if hours:
        return f"{hours}시간 {minutes}분"
    return f"{minutes}분" if minutes else "1분 미만"


def training_eta(timing, now=None):
    """tqdm 의 '경과<남음, 속도' → '남은 시간 약 … · 예상 종료 …'. 남은 시간을 아직 모르면 '계산 중'."""
    elapsed, _, rest = timing.partition("<")
    remaining = _seconds(rest.split(",")[0])
    if remaining is None:
        return "남은 시간 계산 중" if "?" in rest else timing
    end = (now or datetime.now()) + timedelta(seconds=remaining)
    day = "" if end.date() == (now or datetime.now()).date() else "내일 " if (end.date() - (now or datetime.now()).date()).days == 1 else f"{end:%m-%d} "
    text = f"남은 시간 약 {_duration(remaining)} · 예상 종료 {day}{end:%H:%M}"
    done = _seconds(elapsed)
    return text if done is None else f"{text} · 경과 {_duration(done)}"


def md5(path):
    h = hashlib.md5()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def unpack_model_zip(path, dst):
    """Colab 에서 받은 모델 zip → dst/pretrained_model/ . 두 구조를 받는다 (11-25).
      pretrained_model/…        colab/train_offline.ipynb (버튼 화면) 가 만드는 <RUN>_policy.zip
      <폴더>/model.safetensors  체크포인트 폴더 하나만 든 zip (colab/train_online.ipynb 가 만드는 vla_t4_checkpoint_008000.zip 의 checkpoint-008000/)
    """
    with zipfile.ZipFile(path) as z:
        names = z.namelist()
        if any(n.endswith("pretrained_model/model.safetensors") for n in names):
            dst.mkdir(parents=True, exist_ok=True)
            z.extractall(dst)
            return
        weights = [n for n in names if n.rsplit("/", 1)[-1] == "model.safetensors"]
        if not weights:
            raise ValueError("zip 안에 model.safetensors 가 없습니다")
        if len(weights) > 1:
            raise ValueError("zip 안에 모델이 여러 개입니다 — 체크포인트 하나만 든 zip 을 고르세요")
        prefix = weights[0][:-len("model.safetensors")]
        files = [n for n in names if n.startswith(prefix) and n[len(prefix):] and "/" not in n[len(prefix):]]
        if prefix + "config.json" not in files:
            raise ValueError(f"zip 의 {prefix or '맨 위'} 에 config.json 이 없습니다 (체크포인트 폴더가 아님)")
        out = dst / "pretrained_model"
        out.mkdir(parents=True, exist_ok=True)
        for n in files:
            with z.open(n) as src, open(out / n[len(prefix):], "wb") as f:
                shutil.copyfileobj(src, f, 1 << 20)


def model_zip_course(path):
    """zip 의 pretrained_model/ 옆 course.txt (data/models/<모델> 폴더를 그대로 묶은 zip) → 'online' | 'offline' | None."""
    with zipfile.ZipFile(path) as z:
        for n in z.namelist():
            if n.rsplit("/", 1)[-1] == "course.txt" and "pretrained_model/" not in n:
                course = z.read(n).decode("utf-8", "replace").strip()
                if course in C.COURSES:
                    return course
    return None


class TrainStudio(QMainWindow):
    def __init__(self, course="online", real_data=False):
        super().__init__()
        self.setWindowTitle("VLA Studio · 학습")
        self.resize(1180, 820)
        self.proc = None
        self.local_proc = QProcess(self)
        self.local_proc.setProcessChannelMode(QProcess.MergedChannels)
        self.local_proc.readyReadStandardOutput.connect(self.read_local_training)
        self.local_proc.finished.connect(self.local_training_finished)
        self.local_proc.errorOccurred.connect(self.local_training_error)
        self.local_stopping = False
        self._local_output_buffer = b""
        # 물체 방향 라벨 화면 (studio_pkg.label_studio). 창을 닫으면 데이터 요약을 다시 읽는다.
        self.label_proc = QProcess(self)
        self.label_proc.setProcessChannelMode(QProcess.ForwardedChannels)
        self.label_proc.finished.connect(self.label_finished)
        self.label_proc.errorOccurred.connect(self.label_error)
        self.label_root = None
        self.evaluation_pid = None
        self.evaluation_log = WS / "data" / "log" / "train_studio_up.log"
        self.evaluation_timer = QTimer(self)
        self.evaluation_timer.setInterval(1000)
        self.evaluation_timer.timeout.connect(self.check_evaluation)
        root = QWidget()
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.NoFrame)
        scroll.setWidget(root)
        self.setCentralWidget(scroll)
        # 격자: 윗줄 = 1 · 3 번 칸, 아랫줄 = 2 번 칸 · 기록. 같은 줄의 칸은 높이가 같다 (11-25: 1 · 3 번 칸 아래가 어긋나 있었음)
        lay = QGridLayout(root)
        lay.setColumnStretch(0, 3)
        lay.setColumnStretch(1, 2)
        lay.setRowStretch(0, 3)
        lay.setRowStretch(1, 1)

        # 1. 데이터
        f, l = card("1. 모은 데이터", "문장 · 물체별 수")
        row = QHBoxLayout()
        self.course = QComboBox()
        for k, p in C.COURSES.items():
            self.course.addItem(p["title"], k)
        self.course.setCurrentIndex(max(0, self.course.findData(course)))
        self.team = QLineEdit()
        self.team.setPlaceholderText("폴더 이름을 설정하세요")
        b_ref = QPushButton("새로고침")
        b_dir = QPushButton("폴더 선택")
        b_dir.setToolTip("학습할 미션 폴더를 선택하면 이름이 자동으로 입력됩니다.")
        row.addWidget(self.course, 3)
        row.addWidget(self.team, 2)
        row.addWidget(b_ref)
        row.addWidget(b_dir)
        l.addLayout(row)
        self.real_data = QCheckBox("실차 녹화 데이터 (해제: 시뮬)")
        self.real_data.setChecked(real_data or course == "offline")
        self.real_data.setToolTip("체크: data/episodes_offline (실차) · 해제: data/episodes_online (시뮬)")
        l.addWidget(self.real_data)
        self.offline_task = QComboBox()
        for key in ("combined", "lane2", "object"):
            title = dataset.OFFLINE_TASKS[key]
            self.offline_task.addItem(title if key == "combined" else f"{title}만", key)
        l.addWidget(self.offline_task)
        self.summary = label("", "muted")
        self.summary.setWordWrap(True)
        l.addWidget(self.summary)
        self.table = QTableWidget(0, 3)
        self.table.setHorizontalHeaderLabels(["문장", "에피소드", "프레임"])
        self.table.horizontalHeader().setSectionResizeMode(0, QHeaderView.Stretch)
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        l.addWidget(self.table, 1)
        self.warn = label("", "warn")
        self.warn.setWordWrap(True)
        l.addWidget(self.warn)
        self.b_label = QPushButton("물체 방향 라벨 달기")
        self.b_label.setToolTip("선택한 미션의 물체 에피소드에 상자를 그려 방향 정답 (labels.json) 을 만듭니다.")
        self.b_label.hide()
        l.addWidget(self.b_label)
        lay.addWidget(f, 0, 0)

        # 2. 학습
        f, l = card("2. 학습", "로컬 NVIDIA GPU 또는 Colab")
        row = QHBoxLayout()
        self.local_steps = QSpinBox()
        self.local_steps.setRange(1, 1000000)
        self.local_steps.setValue(10000)
        self.local_batch = QSpinBox()
        self.local_batch.setRange(1, 128)
        self.local_batch.setValue(4)
        self.local_save_every = QSpinBox()
        self.local_save_every.setRange(0, 1000000)
        self.local_save_every.setSingleStep(1000)
        self.local_save_every.setValue(0)
        self.local_save_every.setToolTip("이 스텝마다 중간 모델도 등록합니다 (예: 40000 스텝 · 10000 → 이름_10k, 이름_20k, 이름_30k, 이름_40k).\n0 = 중간 저장 안 함 (마지막 모델만 등록).")
        self.local_full = QLabel("전체 모델 학습 (VLM + Expert)")
        self.local_full.setWordWrap(True)
        self.local_full.setToolTip("모든 주행·물체 과제에서 비전 인코더와 언어 모델, Expert를 함께 학습합니다.")
        row.addWidget(QLabel("스텝"))
        row.addWidget(self.local_steps)
        row.addWidget(QLabel("배치"))
        row.addWidget(self.local_batch)
        row.addWidget(QLabel("중간 저장 (0 = 안 함)"))
        row.addWidget(self.local_save_every)
        row.addWidget(self.local_full)
        row.addStretch()
        l.addLayout(row)
        row = QHBoxLayout()
        self.local_name = QLineEdit()
        self.local_name.setToolTip("비워 두면 미션 폴더 이름을 사용합니다. 뒤에 학습 스텝이 붙습니다 (예: Test6_20k). 이미 있으면 Test6_20k_v2 로 저장합니다.")
        row.addWidget(QLabel("모델 이름"))
        row.addWidget(self.local_name, 1)
        l.addLayout(row)
        row = QHBoxLayout()
        self.b_local = QPushButton("로컬 학습 시작")
        self.b_local.setObjectName("primary")
        self.b_local_stop = QPushButton("학습 중지")
        self.b_local_stop.setEnabled(False)
        row.addWidget(self.b_local)
        row.addWidget(self.b_local_stop)
        l.addLayout(row)
        row = QHBoxLayout()
        self.b_pack = QPushButton("Colab 용 zip 만들기")
        self.b_pack.setObjectName("primary")
        b_up = QPushButton("zip 폴더 열기")
        b_colab = QPushButton("Colab 학습 화면 열기")
        row.addWidget(self.b_pack)
        row.addWidget(b_up)
        row.addWidget(b_colab)
        l.addLayout(row)
        self.pack_info = label("", "muted")
        self.pack_info.setWordWrap(True)
        self.pack_info.setTextInteractionFlags(Qt.TextSelectableByMouse)
        l.addWidget(self.pack_info)
        lay.addWidget(f, 1, 0)

        # 3. 모델
        f, l = card("3. 모델 · 평가", "등록된 모델로 주행 평가")
        self.b_import = QPushButton("받은 모델 가져오기 (zip)")
        l.addWidget(self.b_import)
        row = QHBoxLayout()
        row.addWidget(QLabel("모델 표시"))
        self.model_online = QCheckBox("온라인 (시뮬)")
        self.model_offline = QCheckBox("오프라인 (실차)")
        for check in (self.model_online, self.model_offline):
            check.setChecked(True)
            check.setToolTip("학습 데이터 출처를 우선 사용하며, 출처 정보가 없으면 기존 모델 분류를 사용합니다.")
            row.addWidget(check)
        row.addStretch(1)
        l.addLayout(row)
        self.models = QListWidget()
        l.addWidget(self.models, 1)
        row = QHBoxLayout()
        self.real = QPushButton()                 # 켜짐 = 실차 (노랑), 꺼짐 = 시뮬 (파랑). 글자와 색은 지금 선택된 쪽
        self.real.setObjectName("target")
        self.real.setCheckable(True)
        self.real.toggled.connect(self.show_target)
        self.real.setChecked(real_data)
        self.show_target(self.real.isChecked())
        self.b_up = QPushButton("모델 평가")
        self.b_up.setObjectName("primary")
        self.b_down = QPushButton("끄기")
        self.b_down.setObjectName("stop")
        row.addStretch(1)
        row.addWidget(self.real)
        row.addWidget(self.b_up)
        row.addWidget(self.b_down)
        l.addLayout(row)
        lay.addWidget(f, 0, 1)

        f, l = card("기록")
        self.progress_text = QLabel("학습 대기 중")
        self.progress_text.setWordWrap(True)
        self.local_progress = QProgressBar()
        self.local_progress.setRange(0, 100)
        self.local_progress.setValue(0)
        self.local_progress.setTextVisible(False)
        l.addWidget(self.progress_text)
        l.addWidget(self.local_progress)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(5000)
        l.addWidget(self.log)
        lay.addWidget(f, 1, 1)

        b_ref.clicked.connect(self.refresh)
        b_dir.clicked.connect(self.pick_data_dir)
        b_up.clicked.connect(lambda: self.open_dir(WS / "data" / "upload"))
        b_colab.clicked.connect(self.open_colab)
        self.course.currentIndexChanged.connect(self.course_changed)
        self.real_data.toggled.connect(self.load_mission)
        self.team.editingFinished.connect(self.refresh)
        self.team.textChanged.connect(self.update_local_name_hint)
        self.offline_task.currentIndexChanged.connect(self.refresh)
        self.b_label.clicked.connect(self.open_label_studio)
        self.b_pack.clicked.connect(self.pack)
        self.b_local.clicked.connect(self.start_local_training)
        self.b_local_stop.clicked.connect(self.stop_local_training)
        self.b_import.clicked.connect(self.import_model)
        self.model_online.toggled.connect(self.refresh_models)
        self.model_offline.toggled.connect(self.refresh_models)
        self.b_up.clicked.connect(self.drive_up)
        self.b_down.clicked.connect(self.drive_down)
        self.load_mission()
        self.update_local_name_hint()
        install_font_controls(self)

    # ------------------------------------------------------------ 공통
    def say(self, text):
        self.log.appendPlainText(text.rstrip())

    def key(self):
        return self.course.currentData()

    def course_data_dir(self):
        return C.collection_data_dir("real" if self.real_data.isChecked() else "sim")

    def selected_episodes(self, root):
        return list(dataset.select_episodes(root, self.key(),
                                            "real" if self.real_data.isChecked() else "sim"))

    def course_changed(self):
        # 오프라인 과정은 실차 녹화로 학습한다 (오프라인 시뮬은 강의 제공 모델로 시험만). 강사는 해제해 시뮬 데이터를 볼 수 있다.
        self.real_data.blockSignals(True)
        self.real_data.setChecked(self.key() == "offline")
        self.real_data.blockSignals(False)
        self.load_mission()

    def load_mission(self):
        # 지난번 미션을 채우지 않는다: 학습할 폴더는 매번 직접 고른다.
        self.team.clear()
        self.refresh()

    def data_dir(self):
        name = dataset.mission_name(self.team.text())
        return dataset.mission_dir(self.course_data_dir(), name) if name else None

    def pick_data_dir(self):
        base = pathlib.Path(self.course_data_dir())
        base.mkdir(parents=True, exist_ok=True)
        chosen = QFileDialog.getExistingDirectory(
            self, "학습할 미션 폴더 선택", str(base), QFileDialog.ShowDirsOnly)
        if not chosen:
            return
        path = pathlib.Path(chosen).resolve()
        # 미션은 출처별 수집 폴더 바로 아래에 있다. 다른 출처를 고르면 체크도 맞춘다.
        roots = {pathlib.Path(C.collection_data_dir(source)).resolve(): source
                 for source in ("sim", "real")}
        source = roots.get(path.parent)
        if source is None or dataset.mission_name(path.name) != path.name:
            QMessageBox.warning(self, "미션 폴더 선택",
                                "data/episodes_online 또는 data/episodes_offline 바로 아래의 미션 폴더를 선택하세요.")
            return
        self.real_data.setChecked(source == "real")
        self.team.setText(path.name)
        self.refresh()

    def open_dir(self, p):
        p.mkdir(parents=True, exist_ok=True)
        subprocess.Popen(["xdg-open", str(p)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def open_colab(self):
        webbrowser.open(COLAB_URL)
        notebook = NOTEBOOKS[self.key()]
        self.open_dir(notebook.parent)
        self.say(f"Colab 열기: {COLAB_URL}\n  본인 Google 계정으로 로그인 → [노트 업로드] → {notebook}"
                 "\n  (노트북이 있는 폴더도 함께 열었습니다)")

    # ------------------------------------------------------------ 1. 데이터
    def refresh(self):
        root = self.data_dir()
        self.offline_task.setVisible(self.selected_task() is not None)
        if root is None:
            self.table.setRowCount(0)
            source = "실차" if self.real_data.isChecked() else "시뮬"
            self.summary.setText(f"{source} 데이터 · {self.course_data_dir()}\n미션 폴더를 선택하거나 이름을 입력하세요.")
            self.warn.hide()
            self.b_label.hide()
            self.refresh_models()
            return
        eps = self.selected_episodes(root)
        task = self.selected_task()
        counts = ""
        if task:
            groups = dataset.offline_episode_groups(eps)
            counts = " · ".join(
                f"{dataset.OFFLINE_TASKS.get(key, '미분류')} {len(items)}개 / "
                f"{sum(dataset.episode_metadata(ep).get('steps', 0) for ep in items):,}프레임"
                for key, items in groups.items() if key or items
            )
            if task != "combined":
                eps = groups[task]
        s = dataset.summarize(root, eps)
        per_ep = {}
        for ep in eps:
            first = next(iter(dataset.read_steps(ep)), None)
            if first:
                per_ep[first["instruction"]] = per_ep.get(first["instruction"], 0) + 1
        self.table.setRowCount(0)
        for text, n in sorted(s["frames"].items(), key=lambda kv: -kv[1]):
            r = self.table.rowCount()
            self.table.insertRow(r)
            for c, v in enumerate((text, per_ep.get(text, 0), n)):
                it = QTableWidgetItem(str(v))
                if c:
                    it.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                self.table.setItem(r, c, it)
        warns = dataset.warnings(s, self.key())
        extra = ""
        labelable = pending = 0                # 라벨 화면이 여는 에피소드 (point 있음) · 그중 방향 정답이 아직 없는 것
        if task in ("object", "combined") and eps:
            st = dataset.object_stats(groups["object"])
            names = {**C.COURSES["offline"]["oracle_names"], "go_chair": "chair"}
            if st["targets"]:
                extra = " · 목표 물체별 " + ", ".join(f"{names[m]} {st['targets'].get(m, 0)}" for m in names)
            warns += dataset.object_warnings(st)
            missing_layout = todo = 0
            for ep in groups["object"]:
                meta = dataset.episode_metadata(ep)
                point = meta.get("point") or {}
                has_labels = any((ep / name).is_file() for name in ("labels.json", "object_bearings.json"))
                if not point:
                    missing_layout += 1
                else:
                    labelable += 1
                has_pose_labels = (meta.get("source") != "real" and bool(point.get("objects"))
                                   and all("x" in ob and "y" in ob for ob in point["objects"]))
                if not has_labels and not has_pose_labels:
                    todo += 1
                    pending += bool(point)
            if missing_layout:
                warns.append(f"물체 배치/목표 정보 없는 에피소드 {missing_layout}개 (수집 당시 point 누락)")
            if todo:
                hint = " → 아래 [물체 방향 라벨 달기]" if pending else ""
                warns.append(f"물체 방향 라벨 없는 에피소드 {todo}개 (행동 학습만 가능){hint}")
        source = "실차" if self.real_data.isChecked() else "시뮬"
        self.summary.setText(f"{source} 데이터 · {root} · 에피소드 {s['episodes']} 개 · 프레임 {s['steps']} 개 ({s['steps'] / 600:.1f} 분){extra}")
        if counts:
            self.summary.setText(self.summary.text() + "\n" + counts)
        self.warn.setText("\n".join(f"⚠ {w}" for w in warns) if warns else "경고 없음")
        self.warn.setVisible(True)
        self.label_root = root
        self.b_label.setText(f"물체 방향 라벨 달기 ({pending}개 남음)" if pending else "물체 방향 라벨 보기 · 수정")
        self.b_label.setObjectName("primary" if pending else "")
        self.b_label.setStyleSheet(self.b_label.styleSheet())          # objectName 에 따른 스타일 다시 적용
        self.b_label.setVisible(labelable > 0)
        self.b_label.setEnabled(self.label_proc.state() == QProcess.NotRunning)
        self.refresh_models()

    def open_label_studio(self):
        if self.label_proc.state() != QProcess.NotRunning or self.label_root is None:
            return
        self.b_label.setEnabled(False)
        self.say(f"라벨 화면 열기 · {self.label_root}\n  상자를 그리고 [저장 · 다음] 을 누른 뒤 창을 닫으면 이 화면이 갱신됩니다.")
        self.label_proc.setWorkingDirectory(str(WS))
        self.label_proc.start(sys.executable, ["-m", "studio_pkg.label_studio", str(self.label_root)])

    def label_finished(self, code, status):
        if code != 0 or status != QProcess.NormalExit:
            self.say(f"라벨 화면이 비정상 종료되었습니다 (코드 {code}).")
        self.refresh()

    def label_error(self, error):
        if error == QProcess.FailedToStart:
            self.say("라벨 화면을 실행하지 못했습니다.")
            self.refresh()

    # ------------------------------------------------------------ 2. Colab zip
    def selected_task(self):
        return self.offline_task.currentData() if self.key() == "offline" else None

    def pack(self):
        team = dataset.mission_name(self.team.text())
        if not team:
            QMessageBox.warning(self, "미션 폴더 이름", "사용할 수 있는 미션 폴더 이름을 입력하세요.")
            return
        if self.proc and self.proc.state() != QProcess.NotRunning:
            return
        root = self.data_dir()
        if not self.selected_episodes(root):
            QMessageBox.warning(self, "녹화 데이터", "선택한 폴더에 저장된 에피소드가 없습니다.")
            return
        self.b_pack.setEnabled(False)
        self.say(f"zip 만드는 중: {team} · {self.key()}")
        self.proc = QProcess(self)
        self.proc.setProcessChannelMode(QProcess.MergedChannels)
        self.proc.readyReadStandardOutput.connect(lambda: self.say(bytes(self.proc.readAllStandardOutput()).decode(errors="replace")))
        course, task = self.key(), self.selected_task()
        self.proc.finished.connect(lambda code, _s: self.pack_done(code, team, course, task))
        args = ["-m", "data_collection_pkg.pack_for_colab",
                "--team", team, "--course", course, "--episodes", str(root),
                "--source", "real" if self.real_data.isChecked() else "sim"]
        if task:
            args += ["--task", task]
        self.proc.start(sys.executable, args)

    def pack_done(self, code, team, course, task):
        self.b_pack.setEnabled(True)
        z = WS / "data" / "upload" / dataset.episode_zip_name(team, course, task)
        if code != 0 or not z.exists():
            self.pack_info.setText("zip 을 만들지 못했습니다 — 기록을 보세요")
            return
        upload_hint = (
            "Colab 왼쪽 파일 패널의 세션 저장소에 이 ZIP을 올리고 4번 셀에서 선택하세요"
            if course == "offline" else "Google Drive에 이 ZIP을 올리고 Colab 노트북에서 선택하세요"
        )
        self.pack_info.setText(f"{z}\n{z.stat().st_size / 2**20:.0f} MB · md5 {md5(z)}\n{upload_hint}")

    def local_mission_name(self):
        return dataset.mission_name(self.team.text())

    def update_local_name_hint(self):
        self.local_name.setPlaceholderText(self.local_mission_name() or "자동 이름")

    def start_local_training(self):
        if self.local_proc.state() != QProcess.NotRunning:
            return
        root = self.data_dir()
        if root is None or not self.selected_episodes(root):
            QMessageBox.warning(self, "녹화 데이터", "학습할 에피소드가 담긴 미션 폴더를 선택하세요.")
            return
        custom_name = self.local_name.text().strip()
        name = dataset.mission_name(custom_name) if custom_name else self.local_mission_name()
        if custom_name and name != custom_name:
            QMessageBox.warning(self, "모델 이름", "모델 이름에는 글자, 숫자, 밑줄, 하이픈을 사용하세요.")
            return
        python = WS / ".venv-policy" / "bin" / "python"
        if not os.access(python, os.X_OK):
            QMessageBox.warning(
                self, "로컬 학습 환경",
                "저장소 폴더에서 ./install.sh --policy-only 를 실행하세요.",
            )
            return
        args = [
            "-u", "-m", "studio_pkg.train_local", str(root.resolve()),
            "--course", self.key(), "--source", "real" if self.real_data.isChecked() else "sim",
            "--steps", str(self.local_steps.value()), "--batch-size", str(self.local_batch.value()),
            "--save-every", str(self.local_save_every.value()),
        ]
        if name:
            args.extend(["--model-name", name])
        if self.selected_task():
            args.extend(["--task", self.selected_task()])
        self.local_stopping = False
        self._local_output_buffer = b""
        self.local_progress.setRange(0, self.local_steps.value())
        self.local_progress.setValue(0)
        self.progress_text.setText(f"데이터 준비 중 · 0 / {self.local_steps.value():,} 스텝")
        self.b_local.setEnabled(False)
        self.b_local_stop.setEnabled(True)
        self.say(f"로컬 전체 모델 학습 준비 중 (VLM + Expert) · {root}")
        self.local_proc.setWorkingDirectory(str(WS))
        self.local_proc.start(str(python), args)

    def read_local_training(self, final=False):
        self.consume_local_output(bytes(self.local_proc.readAllStandardOutput()), final=final)

    def consume_local_output(self, data, final=False):
        """Separate tqdm's carriage-return updates from persistent training log lines."""
        parts = re.split(rb"[\r\n]+", self._local_output_buffer + data)
        self._local_output_buffer = b"" if final else parts.pop()
        logs = []
        for raw in parts:
            line = ANSI_ESCAPE.sub("", raw.decode(errors="replace"))
            match = TRAIN_PROGRESS.search(line)
            if match:
                step, total = int(match[1]), int(match[2])
                if total > 0:
                    step = max(0, min(step, total))
                    self.local_progress.setRange(0, total)
                    self.local_progress.setValue(step)
                    phase = "모델 저장 중" if step == total else "학습 중"
                    timing = "마무리 중" if step == total else training_eta(match[3])
                    self.progress_text.setText(
                        f"{phase} · {100 * step / total:.1f}% · {step:,} / {total:,} 스텝 · {timing}")
                line = (line[:match.start()] + line[match.end():]).strip()
            if line.strip():
                logs.append(line)
        if logs:
            self.say("\n".join(logs))

    def stop_local_training(self):
        if self.local_proc.state() == QProcess.NotRunning:
            return
        self.local_stopping = True
        self.b_local_stop.setEnabled(False)
        pid = self.local_proc.processId()
        if pid <= 0:
            self.local_proc.kill()
            return
        try:
            os.killpg(pid, signal.SIGTERM)
        except ProcessLookupError:
            self.local_proc.terminate()

    def local_training_finished(self, code, status):
        self.read_local_training(final=True)
        self.b_local.setEnabled(True)
        self.b_local_stop.setEnabled(False)
        if code == 0 and status == QProcess.NormalExit:
            self.local_progress.setValue(self.local_progress.maximum())
            self.progress_text.setText(f"학습 완료 · 100% · {self.local_progress.maximum():,} 스텝")
            self.refresh_models()
            self.say("로컬 학습 완료 · 모델 목록에서 평가할 수 있습니다.")
        elif self.local_stopping:
            self.progress_text.setText(f"학습 중지 · {self.local_progress.value():,} / {self.local_progress.maximum():,} 스텝")
            self.say("로컬 학습을 중지했습니다.")
        else:
            self.progress_text.setText(f"학습 실패 · {self.local_progress.value():,} / {self.local_progress.maximum():,} 스텝")
            self.say(f"로컬 학습 실패 · 종료 코드 {code} · 위 기록을 확인하세요.")

    def local_training_error(self, error):
        if error == QProcess.FailedToStart:
            self.progress_text.setText("학습 시작 실패")
            self.say(f"로컬 학습을 시작할 수 없습니다. {self.local_proc.errorString()}")
            self.b_local.setEnabled(True)
            self.b_local_stop.setEnabled(False)

    def closeEvent(self, event):
        if self.local_proc.state() != QProcess.NotRunning:
            QMessageBox.information(self, "로컬 학습 실행 중", "학습이 끝나거나 학습 중지 후에 창을 닫을 수 있습니다.")
            event.ignore()
            return
        if self.label_proc.state() != QProcess.NotRunning:
            QMessageBox.information(self, "라벨 화면 실행 중", "라벨 화면에서 저장한 뒤 그 창을 먼저 닫으세요.")
            event.ignore()
            return
        super().closeEvent(event)

    # ------------------------------------------------------------ 3. 모델
    def refresh_models(self):
        current = self.models.currentItem()
        selected = current.data(Qt.UserRole) if current is not None else None
        visible_courses = {course for course, check in (("online", self.model_online),
                                                         ("offline", self.model_offline))
                           if check.isChecked()}
        self.models.clear()
        for d in sorted((WS / "data" / "models").glob("*/pretrained_model/model.safetensors"), key=os.path.getmtime, reverse=True):
            run = d.parent.parent
            c = (run / "course.txt").read_text().strip() if (run / "course.txt").exists() else ""
            source_path = run / "training_source.txt"
            source = source_path.read_text().strip() if source_path.is_file() else ""
            label_path = run / "course_label.txt"
            old_label = label_path.read_text().strip() if label_path.is_file() else c
            # 표시용 분류와 평가에 필요한 실습 과정은 서로 독립적이다.
            course_label = {"sim": "online", "real": "offline"}.get(source, old_label or c)
            if course_label not in visible_courses and not (
                    course_label not in ("online", "offline") and len(visible_courses) == 2):
                continue
            course_label = course_label or "미분류"
            item = QListWidgetItem(f"{run.name}" + (f"   ({course_label})" if course_label else ""))
            item.setData(Qt.UserRole, (run.name, c))
            self.models.addItem(item)
            if item.data(Qt.UserRole) == selected:
                self.models.setCurrentItem(item)

    def import_model(self):
        path, _ = QFileDialog.getOpenFileName(self, "받은 모델 zip (Colab · 강의 제공 모델)", str(pathlib.Path("~/Downloads").expanduser()), "zip (*.zip)")
        if not path:
            return
        run = pathlib.Path(path).stem.replace("_policy", "")
        dst = WS / "data" / "models" / run
        if (dst / "pretrained_model").exists():
            if QMessageBox.question(self, "같은 이름", f"{dst} 가 이미 있습니다. 덮어쓸까요?") != QMessageBox.Yes:
                return
        try:
            zip_course = model_zip_course(path)
            unpack_model_zip(path, dst)
        except Exception as e:
            QMessageBox.warning(self, "가져오기 실패", str(e))
            return
        # 강의 제공 모델처럼 zip 에 과정이 적혀 있으면 그것을, 없으면 (Colab zip) 지금 고른 과정을 기록한다.
        course = zip_course or self.key()
        (dst / "course.txt").write_text(course + "\n")
        if zip_course and zip_course != self.key():
            self.say(f"  zip 에 기록된 과정 ({zip_course}) 으로 등록했습니다")
        self.say(f"가져옴: {dst} · md5 {md5(path)} (Colab 화면의 md5 와 같아야 합니다)")
        if not any((d / "trained_sentences.json").exists() for d in (dst, dst / "pretrained_model")):
            self.say("  zip 에 학습 문장 목록 (trained_sentences.json) 이 없습니다 — 테스트 GUI 는 과정의 시험 문장 목록을 씁니다")
        self.refresh_models()

    def show_target(self, real):
        self.real.setText("실차" if real else "시뮬")
        self.real.setToolTip("지금: 실차로 평가 (시뮬 안 띄움) · 누르면 시뮬로 바뀝니다" if real else
                             "지금: 시뮬로 평가 · 누르면 실차로 바뀝니다")

    def drive_up(self):
        if self.evaluation_pid is not None:
            return
        it = self.models.currentItem()
        if it is None:
            QMessageBox.information(self, "모델", "시험할 모델을 고르세요.")
            return
        run, model_course = it.data(Qt.UserRole)
        course = model_course if model_course in C.COURSES else self.key()
        args = ["up", "--course", course, "--model", f"data/models/{run}"] + (["--real"] if self.real.isChecked() else [])
        log = self.evaluation_log
        log.parent.mkdir(parents=True, exist_ok=True)
        self.say(f"모델 평가 시작 · 첫 실행에서 모델을 내려받는 동안 창이 늦게 열릴 수 있습니다. (기록 {log})")
        launch = 'log="$1"; shift; exec bash scripts/vla_driving.sh "$@" >> "$log" 2>&1 < /dev/null'
        ok, pid = QProcess.startDetached("bash", ["-c", launch, "evaluation", str(log), *args], str(WS))
        if not ok:
            self.say("시작 못 함")
            return
        self.evaluation_pid = pid
        self.b_up.setEnabled(False)
        self.b_up.setText("평가 실행 중")
        self.real.setEnabled(False)               # 도는 동안은 실행한 쪽을 그대로 보여 준다
        self.evaluation_timer.start()

    def check_evaluation(self):
        if pathlib.Path(f"/proc/{self.evaluation_pid}").exists():
            return
        self.evaluation_timer.stop()
        self.evaluation_pid = None
        self.b_up.setEnabled(True)
        self.b_up.setText("모델 평가")
        self.real.setEnabled(True)
        try:
            with self.evaluation_log.open("rb") as stream:
                stream.seek(max(0, stream.seek(0, os.SEEK_END) - 4096))
                lines = stream.read().decode(errors="replace").splitlines()
        except OSError:
            self.say(f"모델 평가가 종료됐습니다. 로그를 열 수 없습니다: {self.evaluation_log}")
        else:
            self.say("모델 평가가 종료됐습니다.\n" + "\n".join(lines[-15:]))

    def drive_down(self):
        out = subprocess.run(["bash", "scripts/vla_driving.sh", "down"], cwd=WS, capture_output=True, text=True)
        self.say((out.stdout or out.stderr).strip().splitlines()[-1] if (out.stdout or out.stderr) else "끔")


def main():
    course = "online"
    for i, a in enumerate(sys.argv):
        if a == "--course" and i + 1 < len(sys.argv):
            course = sys.argv[i + 1]
    app = QApplication(sys.argv)
    w = TrainStudio(course, real_data="--real" in sys.argv)
    w.show()
    if os.environ.get("TRAIN_STUDIO_SHOT"):                  # 화면 확인용: 그림 저장 후 끝
        QTimer.singleShot(800, lambda: (w.grab().save(os.environ["TRAIN_STUDIO_SHOT"]), app.quit()))
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
