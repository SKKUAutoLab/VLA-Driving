"""에피소드 폴더 요약 · 검사. 수집 GUI 의 '수집 현황'과 data_collection_pkg.pack_for_colab 가 같이 쓴다.

모델은 데이터에 있는 장면만 배운다. 그래서 학습 전에 '무엇을 몇 번 보여줬는지'를 센다:
  - 문장별 프레임 수            : 한 번도 안 모은 문장은 명령해도 반응할 근거가 없다
  - 출발 장면 (정지 → 주행)     : 적으면 "속도 0 이면 계속 0" 을 배워 출발하지 못한다
  - 정지 장면 (주행 → 정지)
  - 차선변경 장면 (목표 차선이 바뀐 순간)
  - 속도 단 변경 장면
"""

from collections import Counter
import json
from pathlib import Path
import re

from common_pkg import commands as C

# 이보다 적으면 경고. 근거 있는 숫자가 아니라 시작점이다 — 사전 실험으로 고칠 것.
MIN_FRAMES_PER_SENTENCE = 300
MIN_EVENTS = 10

_DRIVE = re.compile(r"Drive in lane (\d) at (\w+) speed\.")


def parse(sentence):
    """문장 → (stopped, lane, speed). 모르는 문장이면 None."""
    if sentence == "Stop.":
        return (True, None, None)
    m = _DRIVE.fullmatch(sentence)
    if m:
        return (False, int(m.group(1)), m.group(2))
    return None


def mission_name(value):
    if not isinstance(value, str):
        return ""
    name = "".join(ch if ch.isalnum() or ch in "_-" else "_" for ch in value.strip())
    return name if len(name.encode("utf-8")) <= 200 and any(ch.isalnum() for ch in name) else ""


def mission_dir(root, name):
    return Path(root) / name


def iter_episodes(root):
    root = Path(root).expanduser()
    if not root.is_dir():
        return
    for meta in sorted(root.glob("*/meta.json")):
        yield meta.parent


OFFLINE_TASKS = {"lane2": "2차선 주행", "object": "물체 이동", "combined": "통합"}


def offline_task(meta):
    """Use the recorded task first, then recognize known legacy episode formats."""
    task = meta.get("offline_task")
    if task in ("lane2", "object"):
        return task
    group = meta.get("sentence_group")
    if group == "goto_name" or (meta.get("point") or {}).get("target_model"):
        return "object"
    if group in ("lane2", "stop"):
        return "lane2"
    sentence = C.normalize_instruction(meta.get("sentence_at_start") or "").lower()
    if re.search(r"\b(?:lane\s*(?:2|two)|second lane|outer lane)\b|2차선", sentence):
        return "lane2"
    if sentence.startswith(("go to ", "drive to ", "head toward ", "stop in front of ", "find ")):
        return "object"
    return None


def episode_metadata(episode):
    return json.loads((Path(episode) / "meta.json").read_text(encoding="utf-8"))


def select_episodes(root, course=None, source=None):
    """공유 수집 폴더에서 학습 단위(과정 및 수집 출처)를 분리한다."""
    for ep in iter_episodes(root):
        meta = episode_metadata(ep)
        if course and meta.get("course") not in (None, "", course):
            continue
        if source and meta.get("source") not in (None, "", source):
            continue
        yield ep


def offline_episode_groups(episodes):
    groups = {task: [] for task in ("lane2", "object", None)}
    for episode in episodes:
        groups[offline_task(episode_metadata(episode))].append(episode)
    return groups


def episode_zip_name(team, course, task=None):
    parts = (team, course, task, "episodes")
    return "_".join(part for part in parts if part) + ".zip"


def read_steps(episode):
    with open(Path(episode) / "steps.jsonl") as f:
        for line in f:
            line = line.strip()
            if line:
                yield json.loads(line)


def summarize_real_collection(root):
    """Recorded counts for the collection UI. Real recordings have no odometry."""
    frames = Counter()
    episodes = list(iter_episodes(root))
    steps = 0
    for ep in episodes:
        meta = episode_metadata(ep)
        if "steps" in meta and isinstance(meta.get("sentences"), dict):
            frames.update(meta["sentences"])
            steps += meta["steps"]
        else:
            for row in read_steps(ep):
                frames[row["instruction"]] += 1
                steps += 1
    return {"episodes": len(episodes), "steps": steps, "frames": frames, "events": {}}


def summarize(root, episodes=None):
    """root 아래 전체, 또는 episodes 로 준 폴더들만."""
    frames = Counter()
    events = Counter()
    unknown = Counter()
    steps_total = 0
    blocked = 0
    n_episodes = 0
    for ep in (episodes if episodes is not None else iter_episodes(root)):
        n_episodes += 1
        prev = None
        still = None                     # 실제 속도 기준 출발·정지 (같은 문장 안에서 서고 가는 것도 센다)
        for row in read_steps(ep):
            steps_total += 1
            v = row["state"][0]
            if still is None:
                still = v < 0.05
            elif still and v > 0.3:
                events["moving_start"] += 1
                still = False
            elif not still and v < 0.05:
                events["moving_stop"] += 1
                still = True
            s = row["instruction"]
            frames[s] += 1
            if row.get("safety") not in ("ok", None):
                blocked += 1
            cur = parse(s)
            if cur is None:
                unknown[s] += 1
            elif prev is not None and cur != prev:
                if prev[0] and not cur[0]:
                    events["start"] += 1
                elif not prev[0] and cur[0]:
                    events["stop"] += 1
                elif not cur[0]:
                    if cur[1] != prev[1]:
                        events["lane_change"] += 1
                    if cur[2] != prev[2]:
                        events["speed_change"] += 1
            prev = cur if cur is not None else prev
    return {"episodes": n_episodes, "steps": steps_total, "frames": dict(frames),
            "events": dict(events), "unknown": dict(unknown), "safety_blocked": blocked}


def object_stats(episodes):
    """11-16 오프라인: 물체 에피소드의 목표 물체별 수 · 물체 이름이 없는 문장 (반사실 이름 손실은 문장 속 이름을 바꾼다).
    → {"targets": {모델: 수}, "no_name": {문장: 수}, "objects_per_scene": {물체 수: 에피소드 수}}"""
    prof = C.COURSES["offline"]
    forms = {m: (prof["oracle_names"][m], prof["oracle_alt"][m]) for m in prof["oracle_names"]}
    forms["go_chair"] = ("chair",)
    targets, no_name, per = Counter(), Counter(), Counter()
    real_without_target = real_paired_frames = 0
    for ep in episodes:
        try:
            meta = json.loads((Path(ep) / "meta.json").read_text())
        except Exception:
            continue
        p = meta.get("point") or {}
        if meta.get("source") == "real":
            image_file = Path(ep) / "labels.json"
            bearing_file = Path(ep) / "object_bearings.json"
            if image_file.is_file():
                labels = json.loads(image_file.read_text(encoding="utf-8"))
                centers = labels.get("centers", {})
                target = p.get("target_model")
                other_frames = set().union(*(frames for model, frames in centers.items() if model != target))
                paired = len(other_frames.intersection(centers.get(target, {})))
            else:
                labels = json.loads(bearing_file.read_text(encoding="utf-8")) if bearing_file.is_file() else {}
                target = labels.get("target")
                paired = sum(target in row and len(row) > 1 for row in labels.get("frames", {}).values())
            real_paired_frames += paired
            real_without_target += paired == 0
            continue
        if not p.get("target_model"):
            continue
        targets[p["target_model"]] += 1
        per[len(p.get("objects", []))] += 1
        rows = [next(iter(read_steps(ep)), None)]
        rows = [r for r in rows if r]
        text = (rows[0]["instruction"] if rows else "").lower()
        if not any(f in text for f in forms.get(p["target_model"], ())):
            no_name[rows[0]["instruction"] if rows else ""] += 1
    return {"targets": dict(targets), "no_name": dict(no_name), "objects_per_scene": dict(per),
            "real_without_target": real_without_target, "real_paired_frames": real_paired_frames}


def object_warnings(st):
    out = []
    if st.get("real_paired_frames"):
        out.append(f"실차 반사실 이름 학습 후보 {st['real_paired_frames']}프레임 (목표와 다른 물체의 방위가 모두 기록됨).")
    if st.get("real_without_target"):
        out.append(f"실차 녹화 {st['real_without_target']}개는 영상·지시 문장·주행 명령으로 학습합니다. "
                   "같은 화면에 목표와 다른 물체의 방위 라벨을 함께 기록하면 반사실 이름 학습에도 사용됩니다.")
    if not st["targets"]:
        return out or ["목표 물체 라벨이 있는 시뮬 녹화가 없습니다."]
    if st["objects_per_scene"].get(1):
        out.append(f"물체 1 개 장면 {st['objects_per_scene'][1]} 개 — 1 개면 '그냥 물건 앞으로' 만 배웁니다. 물체 3 개를 놓고 모으세요")
    names = {**C.COURSES["offline"]["oracle_names"], "go_chair": "chair"}
    counts = [st["targets"][m] for m in names if m in st["targets"]]
    if counts and max(counts) > 1.5 * max(min(counts), 1):
        out.append("목표 물체별 수가 고르지 않습니다: " + ", ".join(f"{names[m]} {st['targets'].get(m, 0)}" for m in names))
    if st["no_name"]:
        out.append(f"물체 이름이 없는 문장 {sum(st['no_name'].values())} 개 (쓸 수 있는 이름: {', '.join(names.values())}) — "
                   "이 에피소드는 이름 구별 학습에서 빠집니다: " + "; ".join(list(st["no_name"])[:3]))
    return out


def warnings(summary, course=None):
    out = []
    if summary["episodes"] == 0:
        return ["아직 저장된 에피소드가 없습니다."]
    if course:
        # 11-16 실습 과정: 학생이 문장을 직접 쓴다 → 고정 문장 목록과 비교하지 않고, 모은 문장마다 양만 본다
        for s, n in sorted(summary["frames"].items(), key=lambda kv: kv[1]):
            if n < MIN_FRAMES_PER_SENTENCE:
                out.append(f"적음 ({n}장): \"{s}\" — 이 문장은 학습 근거가 거의 없습니다")
        if course == "online" and not any("lane 1" in s.lower() or "first lane" in s.lower() or "inner lane" in s.lower()
                                          for s in summary["frames"]):
            out.append("1차선 문장이 없습니다 — 1차선 주행 · 차선변경을 배울 근거가 없습니다")
        if summary["safety_blocked"]:
            out.append(f"안전 정지가 끼어든 스텝 {summary['safety_blocked']}개 (변환 시 제외 대상)")
        return out
    for s in C.all_sentences():
        n = summary["frames"].get(s, 0)
        if n == 0:
            out.append(f"한 번도 안 모은 문장: \"{s}\"")
        elif n < MIN_FRAMES_PER_SENTENCE:
            out.append(f"적음 ({n}장): \"{s}\"")
    labels = {"start": "출발(정지→주행)", "stop": "정지(주행→정지)",
              "lane_change": "차선변경", "speed_change": "속도 단 변경"}
    for key, name in labels.items():
        n = summary["events"].get(key, 0)
        if n < MIN_EVENTS:
            out.append(f"{name} 장면 {n}회 — {MIN_EVENTS}회 이상 권장")
    if summary["unknown"]:
        out.append(f"계약에 없는 문장 {sum(summary['unknown'].values())}장 (commands.py 와 다름)")
    if summary["safety_blocked"]:
        out.append(f"안전 정지가 끼어든 스텝 {summary['safety_blocked']}개 (변환 시 제외 대상)")
    return out


def main():
    import argparse
    ap = argparse.ArgumentParser(description="에피소드 수집 현황")
    ap.add_argument("root", nargs="?", default=str(C.DATA_DIR / "episodes_online"))
    args = ap.parse_args()
    s = summarize(args.root)
    print(f"에피소드 {s['episodes']}개 · 스텝 {s['steps']}개 ({s['steps'] / C.RECORD_HZ / 60:.1f}분)")
    for sentence in C.all_sentences():
        print(f"  {s['frames'].get(sentence, 0):6d}  {sentence}")
    print("장면:", s["events"])
    for w in warnings(s):
        print("  ⚠", w)


if __name__ == "__main__":
    main()
