"""수집 · 학습 · 추론이 함께 쓰는 약속(계약). 이 파일 하나만 고치면 셋이 같이 바뀐다.

문장 설계 원칙: **문장은 "지금 원하는 상태"를 말한다. "바꿔라" 같은 변화를 말하지 않는다.**

    나쁜 예  "Speed up."         → 가속이 끝난 뒤에도 라벨이 남아 같은 문장에 정속 주행이 붙는다
    좋은 예  "Drive in lane 1 at fast speed."
             → 2차선에 있는데 이 문장이 나오면 그 자체가 차선변경 데이터가 된다
             → 정지 상태에서 이 문장이 나오면 그 자체가 출발 데이터가 된다

그래서 학생이 누르는 버튼은 (목표 차선, 속도 단, 정지) 세 가지 상태뿐이고,
차선변경 · 속도 증감 · 출발/정지는 상태가 바뀌는 순간에 저절로 기록된다.
학생은 조향만 직접 한다. 속도는 고른 단에 맞춰 자동으로 따라간다(라벨과 행동이 어긋나지 않게).

SmolVLA 의 언어 모델(SmolVLM)은 영어로 학습되어 있어 모델에 들어가는 문장은 영어다.
GUI 에는 한국어 표시를 같이 보여준다.
"""

from dataclasses import dataclass
import os
from pathlib import Path

# ---------------------------------------------------------------- 속도 단
# m/s. 시뮬 차량(프리우스 크기) 기준. 실제 차량은 config 에서 덮어쓴다.
SPEED_TIERS = {
    "slow": 1.0,
    "normal": 1.5,
    "fast": 2.0,
}
SPEED_LABEL_KO = {"slow": "느리게", "normal": "보통", "fast": "빠르게"}

LANES = (1, 2)

# 가감속 한계 (m/s^2). 수동 수집과 정책 출력이 같은 한계를 지나가야 학습 행동이 재현된다.
ACCEL_LIMIT = 0.8
DECEL_LIMIT = 1.5


# 문장 정규화 (10-15 15시~): 소문자, 앞뒤 공백·끝 문장부호 제거, 공백 하나로.
# "go to the object" 와 "Go to the object." 가 모델에 똑같이 들어가게 한다. 학습 변환·SmolVLA 노드가 같은 규칙을 쓴다.
# 이 규칙 이전에 학습한 모델(o1, team1_1k_fp16)은 원래 문장 그대로 학습했으므로 정확한 원문에만 맞다.
def normalize_instruction(text):
    text = " ".join(str(text).split()).lower()
    return text.rstrip(" .!?")


# 목표물로 가기 (2026-10-15): 트랙 옆 잔디의 물체 하나로 가서 트랙 위에서 선다.
# 문장은 도착해 서 있는 동안에도 그대로다 — "목표에 왔으면 선다"까지가 이 문장의 행동이다.
GOTO_SENTENCE = "Go to the object."


@dataclass(frozen=True)
class DriveGoal:
    """학생이 GUI 에서 고르는 상태. 이것이 곧 학습 라벨이다."""
    lane: int = 2
    speed: str = "normal"
    stopped: bool = True     # 출발 전에는 정지 상태로 시작
    goto: bool = False       # 목표물 모드: 문장은 GOTO_SENTENCE 하나
    arrived: bool = True     # 목표물 모드에서 '도착해 섬'(속도 0). 문장은 바뀌지 않는다

    def sentence(self) -> str:
        """모델에 들어가는 문장 (영어)."""
        if self.goto:
            return GOTO_SENTENCE
        if self.stopped:
            return "Stop."
        return f"Drive in lane {self.lane} at {self.speed} speed."

    def sentence_ko(self) -> str:
        if self.goto:
            return "목표물로 가기 · " + ("서 있음" if self.arrived else "가는 중")
        if self.stopped:
            return "정지"
        return f"{self.lane}차선 · {SPEED_LABEL_KO[self.speed]}"

    def target_speed(self) -> float:
        if self.goto:
            return 0.0 if self.arrived else SPEED_TIERS[self.speed]
        return 0.0 if self.stopped else SPEED_TIERS[self.speed]


def all_sentences():
    """데이터셋 요약에서 '한 번도 안 모은 문장'을 찾을 때 쓴다."""
    out = [DriveGoal(stopped=True).sentence()]
    for lane in LANES:
        for speed in SPEED_TIERS:
            out.append(DriveGoal(lane, speed, False).sentence())
    out.append(GOTO_SENTENCE)
    return out


# ---------------------------------------------------------------- 관측 상태
# observation.state 에 들어가는 값. **월드 좌표(위치)는 절대 넣지 않는다**:
# 오프라인 트랙에는 위치 센서가 없고, 위치가 들어간 모델은
# "트랙 어디쯤이면 이렇게 꺾는다"는 자리 습관을 배운다 (sant-vla r44 에서 확인).
STATE_FIELDS = (
    "speed",            # m/s, odom
    "yaw_rate",         # rad/s, odom
    "front_distance",   # 11-21 라이다 제거: 늘 LIDAR_MAX (칸은 옛 데이터 · 모델과 형식을 맞추려고 남김. 두 과정 모두 학습 때 0)
    "goal_bearing",     # rad, 왼쪽 +. 목표 없으면 0  ← sant-vla g5d 의 목표 채널 (2026-10-15 이식)
    "goal_dist",        # m, 차 원점 → 목표 중심. 목표 없으면 0
    "standstill_s",     # s, 멈춰 있던 시간 (STANDSTILL_CAP 에서 자름). 이미지·속도만으로는 안 보이는 "얼마나 서 있었나"
)

# ---------------------------------------------------------------- 목표 채널 (2026-10-15, sant-vla g5d 이식)
# "가리킨 점으로 가서 서기". 정책은 문장이 아니라 [goal_bearing, goal_dist] 를 보고 그쪽으로 조향한다.
# 목표를 만드는 쪽:
#   - 수집(시뮬 오라클): 시뮬 좌표로 계산한 정답 — 라벨로만 쓴다 (사용자 10-15 허용)
#                         **시뮬 좌표로 만든 목표를 주행 때 정책에 넣으면 실험 무효** (실차에는 좌표가 없다)
# 메시지: std_msgs/String  "rel:<bearing_rad>,<dist_m>,<standoff_m>"  또는 "none"
TOPIC_GOAL = "/vla/goal"
GOAL_STALE_S = 1.5        # 이보다 오래된 목표는 없는 것으로 본다
GOAL_MAX_DIST = 12.5      # 정책에 들어가는 거리 상한 (g5d 학습 범위 3.85~12.5 m)
STANDSTILL_V = 0.15       # 이보다 느리면 '서 있음'
STANDSTILL_CAP = 3.5      # standstill_s 상한 (g5d 와 같음)
GOAL_EGO_HALF = 2.3       # 차 원점 → 코끝 (g5d 교사 상수, sant-vla goto_layout.EGO_HALF_LEN)
GOAL_STOP_GAP = 1.2       # 코끝 → 물체 표면 (g5d 와 같음)


def standoff(obj_radius):
    """목표 중심까지 이 거리 안에 들어오면 선다 (정지 게이트 — 정차는 코드가 한다, 정책은 조향)."""
    return GOAL_EGO_HALF + GOAL_STOP_GAP + obj_radius


def format_goal(bearing, dist, stand):
    return f"rel:{bearing:.4f},{dist:.3f},{stand:.3f}"


def parse_goal(text):
    """→ (bearing, dist, standoff) 또는 None."""
    if not text or not text.startswith("rel:"):
        return None
    try:
        b, d, s = (float(v) for v in text[4:].split(","))
    except ValueError:
        return None
    return b, d, s


def goal_state(goal):
    """정책에 들어가는 [goal_bearing, goal_dist]. 목표 없으면 [0, 0] (g5d: '곧장 갈 곳 없음')."""
    if goal is None:
        return [0.0, 0.0]
    return [goal[0], min(goal[1], GOAL_MAX_DIST)]


def next_standstill(prev, speed, dt):
    """기록기 · 정책 노드 · 변환이 같은 규칙으로 센다."""
    return min(STANDSTILL_CAP, prev + dt) if abs(speed) < STANDSTILL_V else 0.0
# 주의: 정지 상태(speed=0)에서 출발하는 장면이 데이터에 적으면
# 모델이 "지금 속도 0 → 출력도 0" 을 배워 출발하지 못한다. 수집 요약이 이를 경고한다.

# ---------------------------------------------------------------- 실습 과정 (2026-11-16)
# 온라인 = 시뮬에서 1 · 2차선 주행과 차선변경. 오프라인 = 2차선 주행과 물체 이동 (실제 트랙, 시뮬로 먼저 — 같은 코드).
# 과정마다: 수집 GUI 의 문장 묶음 · 물체 칸 · 오라클 작업, 에피소드 폴더, 학습 때 0 으로 둘 상태 칸.
#   - 온라인 상태 = 속도 + 멈춰 있던 시간 (lane2-30laps 2차선 10/10, 11-12).
#   - 오프라인 상태 = 없음 (실차에 엔코더 · 위치가 없다. 상태 없이도 2차선 10/10 (l30s0) · 물체 앞 서기 59/60 (s0), 11-12).
#   colab/convert_to_lerobot.py 의 COURSE_ZERO_STATE 가 같은 값을 가진다 (Colab 에는 ROS 패키지가 없다).
def workspace_dir():
    configured = os.environ.get("VLA_DRIVING_WS")
    if configured:
        return Path(configured).expanduser().resolve()
    for directory in Path(__file__).resolve().parents:
        if (directory / "scripts" / "vla_driving.sh").is_file():
            return directory
    return Path.cwd()


DATA_DIR = workspace_dir() / "data"


COURSES = {
    "online": {
        "title": "온라인 실습 · 1 · 2차선 주행과 차선변경",
        "groups": ("lane2", "lane1", "stop"),
        "objects": False,
        "oracle": ("change",),        # 1 · 2차선 주행은 학생이 수동으로 모은다
        "data_dir": str(DATA_DIR / "episodes_online"),
        "zero_state": ("yaw_rate", "front_distance", "goal_bearing", "goal_dist"),
        "test_sentences": ("Drive in lane 2 at normal speed.", "Drive in lane 1 at normal speed.", "Stop."),
    },
    "offline": {
        "title": "오프라인 실습 · 2차선 주행과 물체 이동",
        "groups": ("lane2", "goto_name"),   # 정지 문장은 수집하지 않는다: 학습한 정지 문장이 없으면 주행 화면이 "정지" 명령에 바로 세운다
        "objects": True,
        "oracle": ("lane2", "goto_name"),
        "data_dir": str(DATA_DIR / "episodes_online"),
        "zero_state": STATE_FIELDS,
        "test_sentences": ("Drive in lane 2 at normal speed.", "Go to the box.", "Go to the car.", "Go to the person.",
                           "Go to the red cone.", "Stop."),
        # 오라클 이름 수집 (시뮬 확인용): 장면마다 물체 3 개, 물체마다 한 번씩 목표 (11-16 오후: 1 개면 '그냥 물건 앞으로' 만 배운다).
        # 3 개 조합은 5C3 = 10 가지를 차례로 → 10 장면 (30 ep) 마다 물체마다 목표 6 번으로 같다.
        # 학습은 반사실 이름 손실 (문장의 이 이름을 장면 속 다른 물체 이름으로 바꿈) 이라 문장에 아래 이름 중 하나가 있어야 한다.
        "oracle_names": {"go_cone_red": "red cone", "ob_box": "box", "parked_car": "car", "go_person": "person", "go_dog": "doll"},
        "oracle_alt": {"go_cone_red": "red traffic cone", "ob_box": "cardboard box", "parked_car": "parked car",
                       "go_person": "standing person", "go_dog": "toy dog"},
        # 물체마다 이 문장 꼴을 차례로 (학생이 여러 표현을 쓰는 것 흉내)
        "oracle_templates": ("Go to the {a}.", "Drive to the {a}.", "Head toward the {b}.", "Stop in front of the {a}.",
                             "Find the {b} and go there."),
        "oracle_k": 3,
        "name_cf": True,               # 학습 때 반사실 이름 손실 (colab/train_ground.py, 변환 --ground-labels)
    },
}


def collection_data_dir(source="sim"):
    """저장 폴더는 수집 출처 기준, 학습 과정은 meta.json의 course로 구분한다."""
    if source not in ("sim", "real"):
        raise ValueError(f"모르는 녹화 출처: {source}")
    return str(DATA_DIR / ("episodes_offline" if source == "real" else "episodes_online"))


def real_data_dir(path):
    """실차 수집 기본 폴더. 기존 사용자 지정 경로는 유지."""
    p = Path(path)
    if p.name in ("episodes", "episodes_online", "episodes_offline"):
        return str(p.with_name("episodes_offline"))
    return str(p) + "_real"


def course_profile(name):
    """→ 과정 설정 dict, 없거나 빈 이름이면 None (지금까지의 연구용 수집 · 테스트)."""
    if not name:
        return None
    if name not in COURSES:
        raise ValueError(f"모르는 과정: {name} (online | offline)")
    return COURSES[name]


# 11-21 라이다 제거 (시뮬 · 실차 모두 안 씀). state 의 front_distance 칸에 넣는 고정값 (예전 라이다 최대 거리)
LIDAR_MAX = 12.0

# ---------------------------------------------------------------- 행동
ACTION_FIELDS = ("linear_x", "angular_z")   # /cmd_vel 그대로 (m/s, rad/s)

# ---------------------------------------------------------------- 주기
RECORD_HZ = 10.0          # 학습 프레임 주기 = 정책 실행 주기
CONTROL_HZ = 20.0         # 조작 명령 발행 주기
# 11-16 앞바퀴 조향 (애커만) 한계. 안전 노드가 /cmd_vel 의 회전을 |ω| ≤ |v|·tan(최대 조향각)/축거 로 자른다
# (제자리 회전 없음 · 최소 반경 = 축거/tan(최대 조향각)). 지금 값 = 프리우스 (시뮬 차, 반경 3.8 m). 실차 값은 나중에.
# COURSE_STEER=diff 면 자르지 않는다 (11-16 전 모델 · 데이터와 같은 조건).
SIM_MAX_SPEED = 5.0          # m/s, 시뮬 차 모두 (= 255, vehicle.json 의 pwm_per_unit 51)
VEHICLE_WHEEL_BASE = 2.86     # m
VEHICLE_MAX_STEER = 0.6458    # rad (37°)
MAX_IMAGE_AGE_S = 0.15    # 기록 시 이보다 오래된 영상이면 그 스텝을 버린다

# ---------------------------------------------------------------- 토픽
TOPIC_IMAGE = "/camera/image_raw"
TOPIC_ODOM = "/odom"
TOPIC_EGO_POSE = "/ego_pose"            # 평가·화면 전용
TOPIC_CMD_RAW = "/cmd_vel_raw"          # 조작/정책 → 안전 노드
TOPIC_CMD = "/cmd_vel"                  # 안전 노드 → 차량
TOPIC_INSTRUCTION = "/vla/instruction"  # std_msgs/String, transient_local
TOPIC_SAFETY_STATUS = "/safety/status"
TOPIC_RECORDER_CONTROL = "/recorder/control"
TOPIC_RECORDER_STATUS = "/recorder/status"
TOPIC_DRIVE_MODE = "/drive/mode"        # "manual" | "vla"
