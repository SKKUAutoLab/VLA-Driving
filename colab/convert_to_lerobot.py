#!/usr/bin/env python3
"""수집한 에피소드 폴더 → LeRobotDataset (Colab 에서 실행. ROS 불필요).

    python convert_to_lerobot.py episodes/ out_dataset/ --repo-id course/team3

입력 형식은 data_collection_pkg/recorder_node.py 참조. 여기서 정하는 것:
  - 어떤 스텝을 버릴지 (안전 정지가 끼어든 스텝, 계약에 없는 문장)
  - 카메라 키 이름 (observation.images.front → 학습 때 camera1 로 rename)

lerobot 0.4.x 기준 (add_frame 에 task 를 frame 안에 넣는다). 버전이 다르면 아래 add() 를 고친다.
"""

import argparse
import json
import math
from pathlib import Path
import shutil
import sys

CAM_KEY = "observation.images.front"
FPS = 10

# 11-16 실습 과정: 학습 때 0 으로 둘 상태 칸 (common_pkg/commands.py COURSES 와 같은 값 — Colab 에는 ROS 패키지가 없다).
#   에피소드 meta.json 의 "course" 를 보고 저절로 고른다. --zero-state 를 주면 그것이 먼저다.
#   online  = 속도 + 멈춰 있던 시간만 남김 (lane2-30laps 2차선 10/10)
#   offline = 전부 0 (실차에 엔코더 · 위치가 없다. lane2-nostate-30laps 10/10 · stop1-nostate-50 59/60)
_ALL_STATE = "speed,yaw_rate,front_distance,goal_bearing,goal_dist,standstill_s"
COURSE_ZERO_STATE = {"online": "yaw_rate,front_distance,goal_bearing,goal_dist", "offline": _ALL_STATE}
# 11-16 오후: 오프라인은 물체 3 개 중 말한 물체 → 반사실 이름 손실 (train_ground.py) 을 쓰므로 정답 방위 파일을 저절로 만든다
COURSE_NAME_CF = {"offline"}


# --name-tasks: 물체마다 문장 5 개를 차례로 돌려 넣는다 (주행 데이터는 문장과 무관). 시험 전용 문장은 일부러 없다.
NAME_NOUNS = {"go_cone_red": ("red cone", "red traffic cone"), "ob_box": ("box", "cardboard box"), "parked_car": ("car", "parked car"),
              "go_person": ("person", "standing person"), "go_dog": ("doll", "toy dog"), "go_chair": ("chair", "chair")}

# 11-12 o60n: VLM 이 뜻을 모르는 지어낸 이름 (--nonce-names / GROUND_NONCE=1 / --nonce). 물체 · 순번은 그대로, 단어만 바꾼다
NONCE_NOUNS = {"go_cone_red": ("toma", "toma object"), "ob_box": ("blicket", "blicket object"), "parked_car": ("dax", "dax object"),
               "go_person": ("wug", "wug object"), "go_dog": ("fep", "fep object")}

def name_task(model, i, names=None):
    a, b = (NAME_NOUNS if names is None else names)[model]
    return (f"Go to the {a}.", f"Drive to the {a}.", f"Head toward the {b}.", f"Stop in front of the {a}.", f"Find the {b} and go there.")[i % 5]


def write_sentences(out, repo_id, stats):
    """학습한 문장 전체를 데이터셋 폴더에 남긴다: trained_sentences.json · trained_sentences.csv (모델에 들어간 그대로의 정규화된 문장)."""
    import csv
    rows = [{"sentence": k, "episodes": v["episodes"], "frames": v["frames"]} for k, v in sorted(stats.items())]
    (out / "trained_sentences.json").write_text(json.dumps({"dataset": repo_id, "sentences": rows}, ensure_ascii=False, indent=1),
                                                 encoding="utf-8")
    with open(out / "trained_sentences.csv", "w", newline="", encoding="utf-8-sig") as fp:
        w = csv.DictWriter(fp, fieldnames=["sentence", "episodes", "frames"])
        w.writeheader()
        w.writerows(rows)
    print(f"학습 문장 {len(rows)} 개 → {out / 'trained_sentences.json'}")


def normalize_instruction(text):
    text = " ".join(str(text).split()).lower()
    return text.rstrip(" .!?")
    # common_pkg/commands.py 와 같은 규칙 (Colab 에는 ROS 패키지가 없어 여기 다시 둔다)


def _target_bearing(meta, r):
    """말한 물체의 방위 (deg, 왼쪽 +) · 거리. simulation_pkg.goto_objects.bearing_distance 와 같은 식 (gz yaw − 90° = 진행 방향)."""
    import math
    P = meta.get("point") or {}
    tgt = next((o for o in P.get("objects", []) if o["model"] == P.get("target_model")), None)
    if tgt is None or not r.get("pose"):
        return (0.0, 0.0, 0.0)
    x, y, yaw = r["pose"]
    dx, dy = tgt["x"] - x, tgt["y"] - y
    b = math.atan2(dy, dx) - (yaw - math.pi / 2)
    b = (b + math.pi) % (2 * math.pi) - math.pi
    return (math.degrees(b), math.hypot(dx, dy), 1.0)


def _object_bearings(meta, r, slots=3):
    """장면 물체마다 (NAME_NOUNS 순번, 방위 deg 왼쪽 +). 빈 칸은 (−1, 0)."""
    import math
    keys = list(NAME_NOUNS)
    out = []
    for o in (meta.get("point") or {}).get("objects", [])[:slots]:
        x, y, yaw = r["pose"]
        b = math.atan2(o["y"] - y, o["x"] - x) - (yaw - math.pi / 2)
        out.append((float(keys.index(o["model"])) if o["model"] in keys else -1.0, math.degrees((b + math.pi) % (2 * math.pi) - math.pi)))
    return out + [(-1.0, 0.0)] * (slots - len(out))


def read_object_bearings(episode):
    path = episode / "object_bearings.json"
    if not path.is_file():
        return None
    labels = json.loads(path.read_text(encoding="utf-8"))
    target = labels["target"]
    frames = labels["frames"]
    if not isinstance(target, str) or not target.strip() or not isinstance(frames, dict):
        raise ValueError(f"Invalid object bearings: {path}")
    for image, objects in frames.items():
        if not isinstance(objects, dict) or any(
            not name.strip() or not isinstance(bearing, (int, float)) or not -180 <= bearing <= 180
            for name, bearing in objects.items()
        ):
            raise ValueError(f"Invalid object bearings: {path}, {image}")
    return labels


def image_bearings(ep):
    """화면 정답 (labels.json, 시뮬 · 실차 공통. data_collection_pkg/labeling.py 와 같은 식): {모델: {장면: 방향 deg 왼쪽 +}}. 없으면 None."""
    import math
    p = ep / "labels.json"
    if not p.exists():
        return None
    L = json.loads(p.read_text())
    f = L["width"] / 2 / math.tan(math.radians(L["hfov_deg"]) / 2)
    return {m: {int(k): math.degrees(math.atan2(L["width"] / 2 - cx, f)) for k, cx in c.items()} for m, c in L["centers"].items()}




def label_source(mode, meta, image_labels, annotation):
    if mode != "pose":
        if image_labels is not None:
            return "image"
        if mode == "auto" and annotation is not None:
            return "bearing"
    objects = (meta.get("point") or {}).get("objects", [])
    if mode != "image" and meta.get("source") != "real" and objects and all(
        "x" in obj and "y" in obj for obj in objects
    ):
        return "pose"
    return "none"


def frame_ground_labels(meta, row, source, bearings, class_ids, slots):
    target = (meta.get("point") or {}).get("target_model")
    if source == "pose" and row.get("pose"):
        label = _target_bearing(meta, row)
        objects = _object_bearings(meta, row, slots)
        return label, objects, class_ids.get(target, -1) if label[2] else -1

    angles = {}
    if source == "image":
        frame = int(Path(row["image"]).stem)
        angles = {model: frames[frame] for model, frames in bearings.items() if frame in frames}
    elif source == "bearing":
        target = bearings["target"]
        angles = bearings["frames"].get(row["image"], {})
    objects = [(class_ids[name], angle) for name, angle in angles.items() if name in class_ids]
    objects = objects[:slots] + [(-1, 0)] * max(0, slots - len(objects))
    if target in angles and target in class_ids:
        return (angles[target], 0., 1.), objects, class_ids[target]
    return (0., 0., 0.), objects, -1


def read_steps(ep):
    with open(ep / "steps.jsonl") as f:
        return [json.loads(line) for line in f if line.strip()]


def steer_from_cmd(v, w, wheel_base=2.86, max_steer=0.6458, min_speed=1.0e-3):
    """simulation_pkg ackermann_cmd_adapter_node 와 같은 식 (시뮬 앞바퀴 각도, rad)."""
    if abs(v) < min_speed:
        return 0.0
    return max(-max_steer, min(max_steer, math.atan(wheel_base * w / v)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("episodes", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--repo-id", default="course/vla_drive")
    ap.add_argument("--keep-safety-steps", action="store_true",
                    help="안전 정지가 끼어든 스텝도 넣는다 (기본: 버림 — 라벨은 '주행'인데 행동은 '정지'라서)")
    ap.add_argument("--no-videos", action="store_true", help="mp4 대신 이미지로 저장 (느리지만 디코더 문제 없음)")
    ap.add_argument("--trim-still", action="store_true",
                    help="점 목표 에피소드의 앞뒤 서 있는 프레임을 뺀다 (처음 움직이기 1 프레임 전 ~ 마지막 움직임 2 프레임 뒤). "
                         "물체로 가기(점 목표)는 정지를 게이트(코드)가 하므로 '서 있기'를 배울 필요가 없다 — "
                         "10-15 p1: 서 있는 프레임 34 %% 로 학습하자 정책이 게이트 전에 멈추고 출발도 느렸다")
    ap.add_argument("--keep-after", type=int, default=2,
                    help="--trim-still 일 때 마지막 움직임 뒤에 남길 프레임 수 (기본 2 = p2). 10-16 lg1: 10 (= 1 s) — "
                         "게이트 없이 '도착하면 서 있기' 를 배우게")
    ap.add_argument("--zero-state", default="",
                    help="쉼표로 상태 필드 이름 (예: yaw_rate,front_distance). 그 값을 0 으로 저장한다 (11-09: yaw_rate 지름길). "
                         "학습 통계의 표준편차가 0 이 되므로 smolvla_node가 추론 때도 자동으로 0 으로 둔다")
    ap.add_argument("--steer-in-yaw", action="store_true",
                    help="11-13 상태 입력 비교: yaw_rate 칸에 '조향각' 을 넣는다. 조향각 = 직전 프레임 /cmd_vel 을 시뮬 "
                         "ackermann_cmd_adapter 와 같은 식 atan(2.86 w / v) (±0.6458, |v| < 1e-3 이면 0) 으로 바꾼 값 = 앞바퀴 각도. "
                         "추론 때는 policy_node state_steer:=true 가 /front_steer_cmd 를 같은 칸에 넣는다")
    ap.add_argument("--constant-task", default=None, help="모든 프레임의 문장을 이 문장으로 (문장 없이 학습한 대조군)")
    ap.add_argument("--nonce-names", action="store_true", help="11-12 o60n: --name-tasks 의 물체 이름을 지어낸 단어로 (NONCE_NOUNS)")
    ap.add_argument("--name-tasks", action="store_true", help="이름 시험: meta 의 목표 물체로 문장 5 개를 돌려 넣는다")
    ap.add_argument("--ground-labels", action="store_true",
                    help="11-11 g300: 프레임마다 말한 물체의 방위(deg, 왼쪽 +)를 out/ground_labels.npy 에 저장 (데이터셋 index 순서). 보조 손실용")
    ap.add_argument("--label-source", choices=("auto", "image", "pose"), default="auto",
                    help="11-25 물체 방향 정답: image = labels.json (화면에서 그린 상자 + 추적, 좌표 안 읽음), pose = 시뮬 좌표, "
                         "auto = labels.json → object_bearings.json → 시뮬 좌표")
    ap.add_argument("--head-frames", type=int, default=0,
                    help="점 목표 에피소드를 출발 1 프레임 전부터 이 프레임 수만 남긴다 (문장이 필요한 출발 구간만 학습)")
    args = ap.parse_args()
    if args.nonce_names:
        NAME_NOUNS.update(NONCE_NOUNS)

    import numpy as np
    from PIL import Image
    try:
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
    except ImportError:
        from lerobot.common.datasets.lerobot_dataset import LeRobotDataset

    episodes = sorted(p.parent for p in args.episodes.glob("*/meta.json"))
    if not episodes:
        sys.exit(f"에피소드가 없습니다: {args.episodes}/*/meta.json")
    meta0 = json.loads((episodes[0] / "meta.json").read_text())
    courses = {json.loads((ep / "meta.json").read_text()).get("course", "") for ep in episodes}
    if len(courses) > 1:
        sys.exit(f"다른 실습 과정의 에피소드가 섞였습니다: {sorted(courses)} — 과정마다 폴더를 따로 올리세요")
    course = courses.pop()
    if course and not args.zero_state:
        args.zero_state = COURSE_ZERO_STATE[course]
    if course in COURSE_NAME_CF:
        args.ground_labels = True
    print(f"실습 과정: {course or '(없음)'} · 0 으로 둘 상태 칸: {args.zero_state or '(없음)'}")
    first = read_steps(episodes[0])[0]
    h, w = np.asarray(Image.open(episodes[0] / first["image"])).shape[:2]

    features = {
        CAM_KEY: {"dtype": "image" if args.no_videos else "video",
                  "shape": (h, w, 3), "names": ["height", "width", "channels"]},
        "observation.state": {"dtype": "float32", "shape": (len(meta0["state_fields"]),),
                              "names": meta0["state_fields"]},
        "action": {"dtype": "float32", "shape": (len(meta0["action_fields"]),),
                   "names": meta0["action_fields"]},
    }
    if args.out.exists():
        shutil.rmtree(args.out)
    ds = LeRobotDataset.create(repo_id=args.repo_id, fps=FPS, root=args.out,
                               features=features, use_videos=not args.no_videos)

    kept = dropped = 0
    ground_objs = []                       # --ground-labels: 프레임마다 장면 물체 3 칸 (NAME_NOUNS 순번, 방위 deg; 없으면 −1, 0) — 11-11 반사실 이름
    annotations = {}
    if args.ground_labels and args.label_source == "auto":
        annotations = {ep: read_object_bearings(ep) for ep in episodes if not (ep / "labels.json").is_file()}
    image_names = dict(NAME_NOUNS)
    if args.ground_labels:
        for ep in episodes:
            meta = json.loads((ep / "meta.json").read_text())
            for obj in (meta.get("point") or {}).get("objects", []):
                if obj.get("model") and obj.get("noun"):
                    image_names.setdefault(obj["model"], (obj["noun"], obj["noun"]))
    class_names = list(image_names)
    labeled_names = set()
    for annotation in annotations.values():
        if annotation:
            labeled_names.add(annotation["target"])
            for row in annotation["frames"].values():
                labeled_names.update(row)
    real_names = sorted(labeled_names)
    model_ids = {name: i for i, name in enumerate(class_names)}
    real_ids = {name: len(class_names) + i for i, name in enumerate(real_names)}
    slots = max(3, max((len(row) for annotation in annotations.values() if annotation
                        for row in annotation["frames"].values()), default=0))
    ground_targets = []
    ground = []                            # --ground-labels: (목표 방위 deg, 목표 거리 m, 유효 1/0) — add_frame 순서 = 데이터셋 index
    name_counts = {}
    cf_check = {}                          # 물체 에피소드: 문장에 목표 이름 있음 / 없음 / 위치 없음 (실차)
    label_kind = {}                        # 물체 에피소드의 방향 정답: 화면 / 좌표 / 없음
    sentence_stats = {}                    # 학습 문장 → 에피소드 · 프레임 수 (trained_sentences.json/csv)
    for ep in episodes:
        meta = json.loads((ep / "meta.json").read_text())
        if meta["state_fields"] != meta0["state_fields"]:
            sys.exit(f"상태 필드가 다른 에피소드가 섞였습니다: {ep}")
        n = 0
        rows = read_steps(ep)
        annotation = annotations.get(ep)
        image_labels = image_bearings(ep) if args.ground_labels and args.label_source != "pose" else None
        source = label_source(args.label_source, meta, image_labels, annotation)
        bearings = annotation if source == "bearing" else image_labels
        class_ids = real_ids if source == "bearing" else model_ids
        if args.ground_labels and (meta.get("point") or annotation):
            kind = {"image": "화면", "bearing": "방위", "pose": "좌표", "none": "없음"}[source]
            label_kind[kind] = label_kind.get(kind, 0) + 1
        if args.steer_in_yaw:   # 11-13: 직전 명령의 앞바퀴 각도 (정답 첫 줄을 그대로 새지 않게 한 프레임 앞)
            yi = meta0["state_fields"].index("yaw_rate")
            prev = None
            for r in rows:
                st = list(r["state"]); st[yi] = steer_from_cmd(*prev) if prev else 0.0
                r["state"] = st; prev = r["action"]
        task = args.constant_task
        if args.name_tasks and not task and meta.get("point"):   # 11-12: 차선 녹화(물체 없음)가 섞이면 원래 문장 그대로
            model = meta["point"]["target_model"]
            if model in image_names:
                task = name_task(model, name_counts.get(model, 0), image_names)
                name_counts[model] = name_counts.get(model, 0) + 1
        # 점 목표(물체로 가기) 에피소드만 자른다. 차선 주행의 "Stop." · 출발 장면은 서 있는 프레임 자체가 배울 행동이다
        point_goal = meta.get("point") is not None or any(r.get("goal", "none") != "none" for r in rows)
        if args.trim_still and point_goal:
            moving = [i for i, r in enumerate(rows) if r["action"][0] > 0.05]
            rows = rows[max(0, moving[0] - 1): moving[-1] + 1 + args.keep_after] if moving else []
        if args.head_frames and point_goal:
            moving = [i for i, r in enumerate(rows) if r["action"][0] > 0.05]
            rows = rows[max(0, moving[0] - 1): moving[0] - 1 + args.head_frames] if moving else []
        if args.ground_labels and (meta.get("point") or annotation):
            if source == "bearing":
                names = (annotation["target"],)
            else:
                names = image_names.get((meta.get("point") or {}).get("target_model"), ())
            text = normalize_instruction(task or (rows[0]["instruction"] if rows else ""))
            cf_check.setdefault("ok" if any(normalize_instruction(name) in text for name in names) else "no", []).append(text)
            if source == "none" or (source == "pose" and not any(row.get("pose") for row in rows)):
                cf_check.setdefault("unlabeled", []).append(ep.name)
        ep_tasks = set()
        zero_idx = [meta0["state_fields"].index(f) for f in args.zero_state.split(",") if f]
        for r in rows:
            if not args.keep_safety_steps and r.get("safety") not in ("ok", None):
                dropped += 1
                continue
            img = np.asarray(Image.open(ep / r["image"]).convert("RGB"))
            text = normalize_instruction(task or r["instruction"])
            if args.ground_labels:
                label, objects, target_id = frame_ground_labels(meta, r, source, bearings, class_ids, slots)
                ground.append(label)
                ground_objs.append(objects)
                ground_targets.append(target_id)
            ds.add_frame({CAM_KEY: img,
                          "observation.state": np.asarray([0.0 if k in zero_idx else v for k, v in enumerate(r["state"])], dtype=np.float32),
                          "action": np.asarray(r["action"], dtype=np.float32),
                          "task": text})
            st = sentence_stats.setdefault(text, {"episodes": 0, "frames": 0})
            st["frames"] += 1
            ep_tasks.add(text)
            n += 1
        for text in ep_tasks:
            sentence_stats[text]["episodes"] += 1
        if n:
            ds.save_episode()
            kept += n
        print(f"  {ep.name}: {n} frames")
    if hasattr(ds, "finalize"):
        ds.finalize()
    write_sentences(args.out, args.repo_id, sentence_stats)
    if args.ground_labels:
        np.save(args.out / "ground_labels.npy", np.asarray(ground, dtype=np.float32))
        np.save(args.out / "ground_objs.npy", np.asarray(ground_objs, dtype=np.float32))
        np.save(args.out / "ground_targets.npy", np.asarray(ground_targets, dtype=np.int32))
        names = [list(image_names[name]) for name in class_names] + [[name, name] for name in real_names]
        (args.out / "ground_names.json").write_text(json.dumps(names, ensure_ascii=False), encoding="utf-8")
        paired = sum(target >= 0 and sum(cls >= 0 for cls, _ in objects) >= 2
                     for target, objects in zip(ground_targets, ground_objs))
        print(f"반사실 후보 {paired} 프레임")
        print(f"ground_labels {len(ground)} (유효 {int(sum(g[2] for g in ground))})")
        print(f"물체 방향 정답: {label_kind} · 다른 물체도 보이는 프레임 {sum(1 for o in ground_objs if sum(c >= 0 for c, _ in o) >= 2)}")
        n_ok, bad = len(cf_check.get("ok", [])), cf_check.get("no", [])
        if n_ok or bad:
            print(f"이름 바꾸기: 물체 에피소드 {n_ok + len(bad)}개 중 문장에 물체 이름 있음 {n_ok}")
        if bad:
            print("  ! 물체 이름이 없는 문장 (이 에피소드는 이름 바꾸기에서 빠짐, 쓸 수 있는 이름: "
                  + ", ".join(a for a, _ in NAME_NOUNS.values()) + "):")
            for t in sorted(set(bad))[:10]:
                print(f"    - {t}")
        if cf_check.get("unlabeled"):
            print(f"  ! 방향 정답이 없는 물체 에피소드 {len(cf_check['unlabeled'])} 개 — 이름 학습 (문장 두 개) 에서 빠짐. 라벨 화면 (./gui/label_studio.sh) 에서 상자를 그리세요")
    print(f"완료: {len(episodes)} episodes, {kept} frames, 버린 스텝 {dropped} → {args.out}")


if __name__ == "__main__":
    main()
