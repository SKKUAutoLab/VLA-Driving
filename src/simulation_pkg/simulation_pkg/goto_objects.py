"""시뮬 전용: '목표물로 가기' 수집·평가용 물체를 트랙 바깥 잔디(2차선 오른쪽)에 놓고 치운다.

설계 (2026-10-15)
  - 물체는 항상 2차선 바깥 잔디 위. 차는 트랙 위에 남아 물체 옆(조금 앞)에서 선다.
    학습과 시험에서 바뀌는 것이 '물체 종류' 하나뿐이도록 학습 물체도 같은 자리에 놓는다.
  - 학습 물체 5종은 색·모양이 서로 다르게 고른다. 한 종류만 쓰면 그 모양에만 반응하도록 배운다.
  - 시험 물체는 학습에 한 번도 쓰지 않는다 (비슷한 것: 파란 꼬깔·쓰레기통 / 많이 다른 것: 공룡·로봇·사람·동물).
  - 정지 기준: 물체가 전방 카메라 화면 오른쪽 끝(약 25~30°)에 걸려 보일 때.
    카메라 시야가 좌우 약 31° 라 '바로 옆'에서는 물체가 화면 밖이다 — 모델은 지난 화면을 기억하지 못한다.
"""

import json
import math
import random
import subprocess

from simulation_pkg.sim_tools import gz_bin, load_track_lanes

TRAIN_MODELS = ("go_cone_red", "ob_box", "ob_barrel", "go_chair", "go_hydrant")
TEST_MODELS = ("go_cone_blue", "go_trashbin", "go_dino_5", "go_triceratops", "ob_person", "go_dog", "go_horse")
NAME_KO = {"go_cone_red": "빨간 꼬깔", "ob_box": "상자", "ob_barrel": "드럼통", "go_chair": "의자",
           "go_hydrant": "소화전", "go_cone_blue": "파란 꼬깔", "go_trashbin": "쓰레기통",
           "go_dino_5": "공룡", "go_triceratops": "로봇", "ob_person": "사람", "go_dog": "강아지 인형",
           "go_horse": "말"}
ENTITY = "goto_target"

# ---------------------------------------------------------------- 점 목표 (2026-10-15, sant-vla g5d 이식)
# 이름 · 반지름은 sant-vla goto_layout.FLEET 와 같다.
POINT_FLEET = {
    "go_cone_red": ("red cone", 0.45, "train"), "go_cone_yellow": ("yellow cone", 0.45, "train"),
    "go_cone_white": ("white cone", 0.45, "train"), "go_cone_blue": ("blue cone", 0.45, "train"),
    "ob_box": ("box", 0.8, "train"), "ob_barrel": ("barrel", 0.5, "train"),
    "ob_barrier": ("barrier", 0.9, "train"), "go_dog": ("dog", 0.55, "train"),
    "go_horse": ("horse", 0.7, "train"), "go_hydrant": ("fire hydrant", 0.3, "train"),
    "go_chair": ("chair", 0.4, "train"), "go_trashbin": ("trash can", 0.45, "train"),
    # 학습에 안 쓰는 물체 (시험 전용)
    "go_dino_5": ("dinosaur", 1.2, "test"), "go_triceratops": ("robot", 0.6, "test"),
    "ob_person": ("person", 0.4, "test"),
    # 11-03 '주차' 영상 전용 (학습 · 평가 시드에 안 들어감): 반지름 = 반폭, 길이는 eval_minimal.ego_clearance 에서 따로
    "parked_car": ("car", 2.0, "vehicle"),     # 반길이: 방향이 무작위라 길이 쪽으로 다가가도 닿지 않게 (11-07)
    "go_person": ("person", 0.5, "name"),      # Fuel Standing person
    "go_person_female": ("person", 0.5, "name"),  # Fuel FemaleVisitor
}
POINT_TRAIN = tuple(m for m, v in POINT_FLEET.items() if v[2] == "train")
POINT_TEST = tuple(m for m, v in POINT_FLEET.items() if v[2] == "test")
POINT_HALF_FOV_DEG = 25.0     # 출발 때 물체 방위 범위 (카메라 반쪽 시야 31° 안쪽)
POINT_MIN_SEP_DEG = 10.0      # 물체끼리 방위 간격
PATH_CLEAR_M = 1.3            # 목표 가는 길(차 원점 → 목표 직선)에서 다른 물체 표면까지 최소 여유 (회피는 학습 안 함)

# 바닥 판(track.world 의 ground, 90° 돌림) 범위. 이 밖은 회색 빈 땅이라 물체를 두지 않는다.
GROUND_X = 43.71084 / 2
GROUND_Y = 58.1364 / 2
LANE_HALF = 1.7            # 1·2차선 중심 간격 3.4 m 의 절반 = 2차선 중심에서 바깥 가장자리까지
OBJ_CLEAR = 0.9            # 가장자리에서 물체 중심까지 최소 여유 (물체 반지름 + 여백)
CAMERA_EDGE_DEG = 28.0     # 정지 안내: 이 각도쯤이면 물체가 화면 오른쪽 끝


def _gz(service, reqtype, req, timeout_ms=4000, tries=3):
    # 응답이 가끔 유실된다 (sim_tools.set_ego_pose 참고) → 다시 보낸다
    for _ in range(tries):
        try:
            out = subprocess.run([gz_bin(), "service", "-s", service, "--reqtype", reqtype,
                                  "--reptype", "gz.msgs.Boolean", "--timeout", str(timeout_ms), "--req", req],
                                 capture_output=True, text=True, timeout=timeout_ms / 1000.0 + 3.0)
        except subprocess.TimeoutExpired:
            continue
        if "data: true" in out.stdout:
            return True
    return False


def remove(entity=ENTITY):
    return _gz("/world/default/remove", "gz.msgs.Entity", f'name: "{entity}", type: MODEL')


def model_names():
    """시뮬에 있는 모델 이름들 (gz model --list). 실패하면 None."""
    try:
        out = subprocess.run([gz_bin(), "model", "--list"], capture_output=True, text=True, timeout=20).stdout
    except subprocess.TimeoutExpired:
        return None
    return [l.strip()[2:] for l in out.splitlines() if l.strip().startswith("- ")]


def spawn_checked(model, x, y, yaw, entity):
    """spawn 응답이 유실돼도 실제로 생겼으면 성공 (10-15 p1 재평가 P8 에서 '물체 놓기 실패' 로 중단)."""
    if spawn(model, x, y, yaw, entity=entity):
        return True
    names = model_names()
    if names is not None and entity in names:
        return True
    return spawn(model, x, y, yaw, entity=entity)


def sweep_ours(prefixes=("obj", "pt_obj", ENTITY), tries=3):
    """시뮬에 남은 우리 물체(수집 GUI obj*, 평가 pt_obj*, goto_target)를 전부 지운다. → 남은 이름 목록.
    gz 의 remove 응답이 가끔 유실돼 물체가 남는다 (10-15 p1: 수집 98 ep 뒤 10 개 잔류)."""
    left = []
    for _ in range(tries):
        try:
            out = subprocess.run([gz_bin(), "model", "--list"], capture_output=True, text=True, timeout=20).stdout
        except subprocess.TimeoutExpired:
            continue
        names = [l.strip()[2:] for l in out.splitlines() if l.strip().startswith("- ")]
        left = [n for n in names if n.startswith(prefixes)]
        if not left:
            return []
        for n in left:
            remove(n)
    return left


def spawn(model, x, y, yaw, entity=ENTITY):
    qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
    req = (f'sdf_filename: "model://{model}", name: "{entity}", allow_renaming: false, '
           f'pose: {{position: {{x: {x}, y: {y}, z: 0.0}}, orientation: {{x: 0, y: 0, z: {qz}, w: {qw}}}}}')
    return _gz("/world/default/create", "gz.msgs.EntityFactory", req)


class Placer:
    """2차선 중심선을 따라 '차 앞 d m, 바깥쪽 잔디' 자리를 고른다."""

    def __init__(self):
        lanes = load_track_lanes()
        if lanes is None:
            raise RuntimeError("track_lanes.json 을 찾지 못했습니다")
        self.pts = lanes["lane2"]
        n = len(self.pts)
        cx = sum(p[0] for p in self.pts) / n
        cy = sum(p[1] for p in self.pts) / n
        self.tan, self.out = [], []
        for i in range(n):
            a, b = self.pts[i - 1], self.pts[(i + 1) % n]
            tx, ty = b[0] - a[0], b[1] - a[1]
            L = math.hypot(tx, ty) or 1e-6
            tx, ty = tx / L, ty / L
            nx, ny = -ty, tx
            if nx * (self.pts[i][0] - cx) + ny * (self.pts[i][1] - cy) < 0:   # 트랙 중심에서 멀어지는 쪽
                nx, ny = -nx, -ny
            self.tan.append((tx, ty))
            self.out.append((nx, ny))
        self.seg = [math.hypot(self.pts[(i + 1) % n][0] - self.pts[i][0],
                               self.pts[(i + 1) % n][1] - self.pts[i][1]) for i in range(n)]

    def _room(self, i):
        """i 번째 점에서 바깥쪽으로 바닥 판 끝까지 남은 거리."""
        (px, py), (nx, ny) = self.pts[i], self.out[i]
        best = 99.0
        for p, n, lim in ((px, nx, GROUND_X), (py, ny, GROUND_Y)):
            if abs(n) > 1e-6:
                t = ((lim if n > 0 else -lim) - p) / n
                best = min(best, t)
        return best

    def place(self, ego_xy, heading, rng=random, ahead=(12.0, 25.0), lateral=(2.5, 4.5)):
        """→ (x, y, info) 또는 None. ego 진행 방향으로 ahead m 앞, 2차선 중심에서 lateral m 바깥."""
        n = len(self.pts)
        i0 = min(range(n), key=lambda i: math.hypot(self.pts[i][0] - ego_xy[0], self.pts[i][1] - ego_xy[1]))
        hx, hy = math.cos(heading), math.sin(heading)
        step = 1 if self.tan[i0][0] * hx + self.tan[i0][1] * hy >= 0 else -1
        for _ in range(30):
            d_goal = rng.uniform(*ahead)
            i, d = i0, 0.0
            while d < d_goal:
                d += self.seg[i if step > 0 else (i - 1) % n]
                i = (i + step) % n
            room = self._room(i) - 0.7
            lo = LANE_HALF + OBJ_CLEAR
            hi = min(lateral[1], room)
            if hi < max(lo, lateral[0]):
                continue                                   # 잔디가 좁은 곳 → 다른 거리로 다시
            off = rng.uniform(max(lo, lateral[0]), hi)
            x = self.pts[i][0] + self.out[i][0] * off
            y = self.pts[i][1] + self.out[i][1] * off
            return x, y, {"ahead_m": round(d, 2), "lateral_m": round(off, 2), "lane2_index": i}
        return None


# 트랙 위 학습 자리 (2차선 중심 기준, +면 바깥 = 오른쪽). 10-15 사용자 설계: 학습은 트랙 위 물체로,
# 잔디 위 물체는 시험에서만 — 배운 두 동작(차선 주행 + 물체로 가기)을 새 상황에서 합쳐 쓰는지 본다.
TRACK_LATERALS = {"왼쪽(1차선)": -3.4, "왼쪽 가운데(차선 사이)": -1.7, "가운데(2차선)": 0.0, "오른쪽(2차선 바깥쪽)": 0.8}
NOSE_M = 2.4               # 모델 원점에서 코끝까지
STOP_GAP_M = 1.5           # 물체 앞 이만큼 남기고 선다 (코끝 기준)


def place_on_track(placer, ego_xy, heading, rng=random, ahead=(10.0, 20.0)):
    """→ (x, y, info). 2차선 중심선을 따라 ahead m 앞, TRACK_LATERALS 중 하나 (±0.3 m)."""
    n = len(placer.pts)
    i0 = min(range(n), key=lambda i: math.hypot(placer.pts[i][0] - ego_xy[0], placer.pts[i][1] - ego_xy[1]))
    hx, hy = math.cos(heading), math.sin(heading)
    step = 1 if placer.tan[i0][0] * hx + placer.tan[i0][1] * hy >= 0 else -1
    d_goal = rng.uniform(*ahead)
    i, d = i0, 0.0
    while d < d_goal:
        d += placer.seg[i if step > 0 else (i - 1) % n]
        i = (i + step) % n
    name, lat = rng.choice(list(TRACK_LATERALS.items()))
    lat += rng.uniform(-0.3, 0.3)
    x = placer.pts[i][0] + placer.out[i][0] * lat
    y = placer.pts[i][1] + placer.out[i][1] * lat
    return x, y, {"ahead_m": round(d, 2), "lateral_m": round(lat, 2), "slot": name, "lane2_index": i}


def lane2_start(placer, rng=random):
    """2차선 중심선의 무작위 점 + 진행 방향 → (x, y, gz_yaw). gz 차체 yaw = 진행 방향 + 90°."""
    i = rng.randrange(len(placer.pts))
    tx, ty = placer.tan[i]
    # 진행 방향: START_POSES[2] 쪽과 같은 방향으로 도는 쪽을 고른다
    from simulation_pkg.sim_tools import START_POSES
    sx, sy, syaw = START_POSES[2]
    j = min(range(len(placer.pts)), key=lambda k: math.hypot(placer.pts[k][0] - sx, placer.pts[k][1] - sy))
    h0 = syaw - math.pi / 2
    sign = 1 if placer.tan[j][0] * math.cos(h0) + placer.tan[j][1] * math.sin(h0) >= 0 else -1
    heading = math.atan2(sign * ty, sign * tx)
    return placer.pts[i][0], placer.pts[i][1], heading + math.pi / 2


# 10-15 12:30 사용자: 물체로 가기는 차가 차선 위만이 아니라 잔디·회색 주차 구역 등 아무 곳에서나 출발하고,
# 물체도 왼쪽·정면·오른쪽 등 여러 방향에 둔다. → 바닥 판 전체에서 출발, 방향 무작위, 물체는 카메라 시야 안.
SLOTS = {"왼쪽": 20.0, "정면": 0.0, "오른쪽": -20.0}      # 출발 때 물체 방위 (deg, +왼쪽), ±6°
EDGE_MARGIN = 1.5                                       # 바닥 판 끝에서 물체·차 중심까지 여유


def random_scene(rng=random, dist=(8.0, 15.0)):
    """→ (start (x, y, gz_yaw), object (x, y), info). 차·물체 모두 바닥 판 안."""
    for _ in range(500):
        x = rng.uniform(-GROUND_X + 3.0, GROUND_X - 3.0)
        y = rng.uniform(-GROUND_Y + 3.0, GROUND_Y - 3.0)
        heading = rng.uniform(-math.pi, math.pi)
        slot, base = rng.choice(list(SLOTS.items()))
        b = math.radians(base + rng.uniform(-6.0, 6.0))
        d = rng.uniform(*dist)
        ox, oy = x + d * math.cos(heading + b), y + d * math.sin(heading + b)
        if abs(ox) > GROUND_X - EDGE_MARGIN or abs(oy) > GROUND_Y - EDGE_MARGIN:
            continue
        return (x, y, heading + math.pi / 2), (ox, oy), {"slot": slot, "bearing0_deg": round(math.degrees(b), 1),
                                                          "dist0_m": round(d, 2)}
    raise RuntimeError("자리를 못 찾음")


def point_scene(rng=random, models=POINT_TRAIN, k=3, dist=(5.0, 12.5)):
    """점 목표 장면: 차는 바닥 판 아무 곳 · 아무 방향, 물체 k 개(이름이 서로 다름)는 카메라 시야 안.
    → (start (x, y, gz_yaw), objects [(model, x, y)], target index, info)
    sant-vla g5d 학습(goto_layout.sample_layout)과 같은 범위: 5~12.5 m, 방위 ±25°, 서로 10° 이상."""
    for _ in range(2000):
        x = rng.uniform(-GROUND_X + 3.0, GROUND_X - 3.0)
        y = rng.uniform(-GROUND_Y + 3.0, GROUND_Y - 3.0)
        heading = rng.uniform(-math.pi, math.pi)
        picks, nouns = [], set()
        for m in rng.sample(list(models), len(models)):
            if POINT_FLEET[m][0] not in nouns:
                picks.append(m)
                nouns.add(POINT_FLEET[m][0])
            if len(picks) == k:
                break
        objs, ok = [], True
        for m in picks:
            for _try in range(50):
                b = math.radians(rng.uniform(-POINT_HALF_FOV_DEG, POINT_HALF_FOV_DEG))
                d = rng.uniform(*dist)
                if all(abs(b - ob) >= math.radians(POINT_MIN_SEP_DEG) for _m, ob, _d in objs):
                    break
            else:
                ok = False
                break
            objs.append((m, b, d))
        if not ok:
            continue
        xy = [(m, x + d * math.cos(heading + b), y + d * math.sin(heading + b)) for m, b, d in objs]
        if any(abs(ox) > GROUND_X - EDGE_MARGIN or abs(oy) > GROUND_Y - EDGE_MARGIN for _m, ox, oy in xy):
            continue
        t = rng.randrange(k)
        # 목표 가는 길을 다른 물체가 막지 않게 (g5d P4t #8: 목표 옆 쓰레기통과 충돌)
        tb, td = objs[t][1], objs[t][2]
        blocked = False
        for i, (m, b, d) in enumerate(objs):
            if i == t:
                continue
            along = d * math.cos(b - tb)
            side = abs(d * math.sin(b - tb))
            if 0.0 < along < td + 1.0 and side < POINT_FLEET[m][1] + PATH_CLEAR_M + 1.0:
                blocked = True
        if blocked:
            continue
        return (x, y, heading + math.pi / 2), xy, t, {
            "bearing0_deg": round(math.degrees(tb), 1), "dist0_m": round(td, 2),
            "objects": [{"model": m, "noun": POINT_FLEET[m][0], "x": round(ox, 3), "y": round(oy, 3)}
                        for m, ox, oy in xy], "target": t}
    raise RuntimeError("자리를 못 찾음")


def name_scene(models, rng=random, k=3, dist=(7.5, 12.5)):
    """이름 시험 장면: 물체 k 개, 어느 쪽으로 가도 다른 물체가 길을 막지 않고 겹치지 않는다. → (출발, 물체 목록, info).
    가까운 쪽 7.5 m: 차량 standoff 5.5 m + 판정 1.0 m 안에서 출발하지 않게. 어느 쪽이 목표인지는 부르는 쪽이 정한다."""
    picks = rng.sample(list(models), k)                 # 조합을 먼저 고른다: 자리 찾기로 거르면 큰 차량이 적게 나온다
    for _ in range(5000):
        (x, y, gz_yaw), objs, _t, info = point_scene(rng, models=picks, k=k, dist=dist)
        clear = True
        for i, (ma, ax, ay) in enumerate(objs):
            ta, da = math.atan2(ay - y, ax - x), math.hypot(ax - x, ay - y)
            for j, (mb, bx, by) in enumerate(objs):
                if i == j:
                    continue
                if math.hypot(ax - bx, ay - by) < POINT_FLEET[ma][1] + POINT_FLEET[mb][1] + 1.0:
                    clear = False
                tb, db = math.atan2(by - y, bx - x), math.hypot(bx - x, by - y)
                along, side = db * math.cos(tb - ta), abs(db * math.sin(tb - ta))
                if 0.0 < along < da + 1.0 and side < POINT_FLEET[mb][1] + 1.3:     # 차 반폭 약 0.9 + 여유 0.4
                    clear = False
        if clear:
            return (x, y, gz_yaw), objs, {k2: v for k2, v in info.items() if k2 == "objects"}
    raise RuntimeError("이름 시험 장면 자리를 못 찾음")


def bearing_distance(ego_pose, obj_xy):
    """ego_pose = (x, y, gz_yaw). 프리우스 코끝은 모델 -y → 진행 방향 = yaw - 90°.
    → (물체 방위각 deg, 왼쪽 +, 거리 m)"""
    x, y, yaw = ego_pose
    heading = yaw - math.pi / 2
    dx, dy = obj_xy[0] - x, obj_xy[1] - y
    b = math.atan2(dy, dx) - heading
    b = (b + math.pi) % (2 * math.pi) - math.pi
    return math.degrees(b), math.hypot(dx, dy)


def meta_for(model, xy, info, split):
    return {"task": "goto", "object": model, "object_ko": NAME_KO.get(model, model), "split": split,
            "object_xy": [round(xy[0], 3), round(xy[1], 3)], **info}


if __name__ == "__main__":                       # 자리 고르기만 확인 (시뮬 불필요)
    p = Placer()
    from simulation_pkg.sim_tools import START_POSES
    x, y, yaw = START_POSES[2]
    print(json.dumps([p.place((x, y), yaw - math.pi / 2) for _ in range(3)], indent=1))
