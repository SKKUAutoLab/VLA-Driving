"""물체 위치 표시 → 자동 추적 → 화면 방향 (시뮬 · 실차 같은 코드, ROS 없음, 좌표를 쓰지 않음).

사람은 몇 장면에 물체 상자를 그린다 (표시). 그 사이는 영상만 보고 추적한다.
    labels.json = {"schema", "width", "height", "hfov_deg",
                   "keys":    {모델: {"장면": [x, y, w, h] | null}},      ← 사람이 그린 것 (null = 이 장면부터 화면 밖)
                   "centers": {모델: {"장면": 상자 가운데 x}}}            ← 추적 결과 (화면 안인 장면만). 학습 정답 방향은 여기서만 나온다
방향 (deg, 왼쪽 +) = atan((화면 가운데 x − 상자 가운데 x) / 초점 거리).  같은 식이 colab/convert_to_lerobot.py 에도 있다.
"""

import json
import math
from pathlib import Path

import cv2

SCHEMA = "course_vla/labels/1"
HFOV_DEG = 62.2            # 시뮬 전방 카메라 (1.0856 rad). 실차는 config/vehicle.json 의 camera_hfov_deg
EDGE = 2                   # 상자가 화면 좌우 끝에 닿으면 화면 밖으로 본다


def bearing(cx, width, hfov_deg):
    f = width / 2 / math.tan(math.radians(hfov_deg) / 2)
    return math.degrees(math.atan2(width / 2 - cx, f))


def make_tracker():
    t = cv2.TrackerMIL
    return t.create() if hasattr(t, "create") else cv2.TrackerMIL_create()


def _run(load, a, b, box):
    """장면 a 의 상자에서 b 까지 (b < a 면 거꾸로). → {장면: 상자}. 화면 끝에 닿으면 거기서 멈춘다 (a 는 포함)."""
    step = 1 if b >= a else -1
    img = load(a)
    if img is None:
        return {}
    h, w = img.shape[:2]
    x, y, bw, bh = (int(round(v)) for v in box)
    x, y = max(0, min(w - 4, x)), max(0, min(h - 4, y))
    bw, bh = max(4, min(w - x, bw)), max(4, min(h - y, bh))
    out = {a: (x, y, bw, bh)}
    if a == b:
        return out
    cv2.setRNGSeed(1)                              # MIL 은 난수를 쓴다 → 다시 해도 같은 결과
    tr = make_tracker()
    tr.init(img, (x, y, bw, bh))
    for k in range(a + step, b + step, step):
        img = load(k)
        if img is None:
            break
        ok, r = tr.update(img)
        if not ok or r[0] <= EDGE or r[0] + r[2] >= w - EDGE:
            break
        out[k] = tuple(float(v) for v in r)
    return out


def track(load, n, keys):
    """keys {장면: 상자 | None} → {장면: 상자}.  두 표시 사이는 앞에서 · 뒤에서 추적한 것을 거리에 따라 섞는다."""
    keys = {int(k): v for k, v in keys.items()}
    ks = sorted(keys)
    out = {}
    if not ks:
        return out
    if keys[ks[0]] is not None and ks[0] > 0:
        out.update(_run(load, ks[0], 0, keys[ks[0]]))
    for i, a in enumerate(ks):
        b = ks[i + 1] if i + 1 < len(ks) else None
        if b is None:
            if keys[a] is not None:
                out.update(_run(load, a, n - 1, keys[a]))
            continue
        fwd = _run(load, a, b - 1, keys[a]) if keys[a] is not None else {}
        bwd = _run(load, b, a + 1, keys[b]) if keys[b] is not None else {}
        for k in range(a, b):
            f, r = fwd.get(k), bwd.get(k)
            if f and r:
                t = (k - a) / (b - a)
                out[k] = tuple((1 - t) * p + t * q for p, q in zip(f, r))
            elif f or r:
                out[k] = f or r
    for k in ks:
        if keys[k] is None:
            out.pop(k, None)
        else:
            out[k] = tuple(float(v) for v in keys[k])
    return out


def frame_loader(ep):
    """에피소드 폴더 → load(장면) (마지막 몇 장을 기억)."""
    ep = Path(ep)
    cache = {}

    def load(k):
        if k not in cache:
            if len(cache) > 400:
                cache.clear()
            cache[k] = cv2.imread(str(ep / "frames" / f"{k:06d}.jpg"))
        return cache[k]
    return load


def n_frames(ep):
    return len(list((Path(ep) / "frames").glob("*.jpg")))


def build(ep, keys, hfov_deg=HFOV_DEG):
    """keys {모델: {장면: 상자 | None}} → (labels dict, {모델: {장면: 상자}})."""
    load, n = frame_loader(ep), n_frames(ep)
    img = load(0)
    boxes = {m: track(load, n, ks) for m, ks in keys.items()}
    lab = {"schema": SCHEMA, "width": int(img.shape[1]), "height": int(img.shape[0]), "hfov_deg": hfov_deg,
           "keys": {m: {str(k): (None if v is None else [round(float(x), 1) for x in v]) for k, v in sorted(ks.items())}
                    for m, ks in keys.items()},
           "centers": {m: {str(k): round(bx[0] + bx[2] / 2, 1) for k, bx in sorted(b.items())} for m, b in boxes.items()}}
    return lab, boxes


def save(ep, lab):
    (Path(ep) / "labels.json").write_text(json.dumps(lab, ensure_ascii=False))


def load_labels(ep):
    p = Path(ep) / "labels.json"
    return json.loads(p.read_text()) if p.exists() else None
