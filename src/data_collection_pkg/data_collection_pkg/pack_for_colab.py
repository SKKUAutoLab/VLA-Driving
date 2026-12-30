#!/usr/bin/env python3
"""에피소드 → Colab 업로드용 zip.  (ROS 없이 실행 가능)

    python3 -m data_collection_pkg.pack_for_colab --team team3
    → data/upload/team3_episodes.zip  (이 파일을 구글 드라이브 vla_course/ 에 올린다)
    python3 -m data_collection_pkg.pack_for_colab --team team3 --course offline   # 11-16 실습: 시뮬 기본 폴더 (data/episodes_online)

zip 안: episodes/  convert_to_lerobot.py  train_fp16.py  train_ground.py  summary.txt
경고가 있어도 묶기는 한다. 경고는 '이대로 학습하면 무엇이 안 될지'를 미리 알려 주는 것이다.
"""

import argparse
from pathlib import Path
import sys
import zipfile

from common_pkg import commands as C
from data_collection_pkg import dataset

ROOT = C.workspace_dir()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--team", required=True)
    ap.add_argument("--course", default="", help="실습 과정 online | offline → 그 과정의 에피소드 폴더")
    ap.add_argument("--episodes", default=None, help="에피소드 폴더 (기본: 과정 폴더, 과정이 없으면 data/episodes)")
    ap.add_argument("--source", choices=("sim", "real"), help="수집 출처 (기본 경로 선택 및 필터)")
    ap.add_argument("--only", nargs="*", help="이 이름이 들어간 에피소드만 (예: team3)")
    ap.add_argument("--task", choices=dataset.OFFLINE_TASKS, help="오프라인 과제별 필터")
    args = ap.parse_args()
    if args.task and args.course != "offline":
        ap.error("--task를 쓰려면 --course offline을 지정하세요.")

    prof = C.course_profile(args.course)
    src = Path(args.episodes or C.collection_data_dir(args.source or "sim")).expanduser()
    eps = [ep for ep in dataset.select_episodes(src, args.course, args.source)
           if not args.only or any(k in ep.name for k in args.only)]
    groups = dataset.offline_episode_groups(eps) if args.course == "offline" else {}
    if args.task and args.task != "combined":
        eps = groups[args.task]
    if not eps:
        sys.exit(f"묶을 에피소드가 없습니다: {src}")

    s = dataset.summarize(src, eps)
    lines = [f"에피소드 {s['episodes']}개 · 스텝 {s['steps']}개"]
    # 11-16: 학생이 직접 쓴 문장도 그대로 보인다 (모은 문장 전부, 많은 순)
    lines += [f"{n:6d}  {x}" for x, n in sorted(s["frames"].items(), key=lambda kv: -kv[1])]
    lines += [f"장면: {s['events']}"] + [f"⚠ {w}" for w in dataset.warnings(s, args.course or None)]
    if args.task == "combined":
        for task, items in groups.items():
            frames = sum(dataset.episode_metadata(ep).get("steps", 0) for ep in items)
            lines.append(f"{dataset.OFFLINE_TASKS.get(task, '미분류')}: {len(items)}개 · {frames}프레임")
    if args.course == "offline" and args.task != "lane2" and groups["object"]:
        st = dataset.object_stats(groups["object"])
        if st["targets"]:
            lines += [f"시뮬 물체 목표별: {st['targets']} · 장면 물체 수: {st['objects_per_scene']}"]
        lines += [f"⚠ {w}" for w in dataset.object_warnings(st)]
    summary = "\n".join(lines)
    print(summary)

    out = ROOT / "data" / "upload" / dataset.episode_zip_name(args.team, args.course, args.task)
    out.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(out, "w", zipfile.ZIP_STORED) as z:     # JPEG 는 이미 압축됨
        for ep in eps:
            for f in sorted(ep.rglob("*")):
                if f.is_file():
                    z.write(f, Path("episodes") / f.relative_to(src))
        z.write(ROOT / "colab" / "convert_to_lerobot.py", "convert_to_lerobot.py")
        z.write(ROOT / "colab" / "train_fp16.py", "train_fp16.py")      # T4 용 fp16 학습 (노트북 5단계)
        z.write(ROOT / "colab" / "train_ground.py", "train_ground.py")  # 11-16 오프라인: 반사실 이름 손실 (train_fp16 이 저절로 씀)
        z.writestr("summary.txt", summary + "\n")
    print(f"\n→ {out} ({out.stat().st_size / 1e6:.0f} MB, 에피소드 {len(eps)}개)")


if __name__ == "__main__":
    main()
