#!/usr/bin/env python3
"""Convert, train, and register a model using the laptop's CUDA environment."""
import argparse
from datetime import datetime
import errno
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from common_pkg import commands as C
from data_collection_pkg import dataset

WS = C.workspace_dir()


def step_suffix(step):
    return f"_{step // 1000}k" if step % 1000 == 0 else f"_{step}"


def free_version(models, base, suffixes, version=1):
    """이번 학습의 이름이 하나도 겹치지 않는 가장 작은 번호. 1 = 번호 없음 (Test6_20k), 2 부터 Test6_20k_v2."""
    while any(os.path.lexists(models / model_dir_name(base, x, version)) for x in suffixes):
        version += 1
    return version


def model_dir_name(base, suffix, version):
    return base + suffix + (f"_v{version}" if version > 1 else "")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episodes", type=Path)
    parser.add_argument("--course", choices=("online", "offline"), required=True)
    parser.add_argument("--task", choices=tuple(dataset.OFFLINE_TASKS), default="combined")
    parser.add_argument("--source", choices=("sim", "real"), required=True)
    parser.add_argument("--steps", type=int, default=10000)
    parser.add_argument("--batch-size", type=int, default=2)
    parser.add_argument("--full", action="store_true", help=argparse.SUPPRESS)  # 호환용: 항상 전체 학습
    parser.add_argument("--object-name-templates", type=int, choices=(1, 5), default=1, help="시뮬 물체별 학습 문장 수")
    parser.add_argument("--model-name", help="모델 목록과 저장 폴더에 사용할 이름")
    parser.add_argument("--save-every", type=int, default=0,
                        help="이 스텝마다 중간 모델도 등록 (0 = 마지막 모델만). 예: 40000 스텝 · 10000 → 이름_10k, _20k, _30k, _40k")
    args = parser.parse_args()
    if args.steps < 1 or args.batch_size < 1:
        parser.error("스텝과 배치는 1 이상이어야 합니다.")
    if args.save_every < 0:
        parser.error("저장 간격은 0 이상이어야 합니다.")
    save_every = args.save_every if 0 < args.save_every < args.steps else 0

    if args.model_name is not None and (
        not args.model_name or dataset.mission_name(args.model_name) != args.model_name
    ):
        parser.error("모델 이름에는 글자, 숫자, 밑줄, 하이픈을 사용하세요.")

    episodes = list(dataset.select_episodes(args.episodes, args.course, args.source))
    if args.course == "offline" and args.task != "combined":
        episodes = dataset.offline_episode_groups(episodes)[args.task]
    if not episodes:
        raise SystemExit(f"선택한 조건에 학습할 에피소드가 없습니다. {args.episodes}")

    import torch

    if not torch.cuda.is_available():
        raise SystemExit("로컬 학습에 사용할 NVIDIA CUDA GPU를 찾지 못했습니다.")
    print(f"GPU {torch.cuda.get_device_name()} · 에피소드 {len(episodes)}개", flush=True)
    run = f"{args.course}_local_{datetime.now():%Y%m%d_%H%M%S_%f}"
    work = WS / "data" / "training" / run
    raw = work / "episodes"
    converted = work / "dataset"
    output = work / "out"
    raw.mkdir(parents=True)
    for episode in episodes:
        (raw / episode.name).symlink_to(episode.resolve(), target_is_directory=True)

    colab = WS / "colab"
    repo_id = f"course/{run}"
    env = os.environ.copy()
    env.setdefault("PYTORCH_CUDA_ALLOC_CONF", "expandable_segments:True")
    env.setdefault("OMP_NUM_THREADS", "4")
    env.setdefault("MKL_NUM_THREADS", "4")

    # gcf300x retained speed and standstill. Apply to pure simulated object
    # datasets, including those selected via the combined-task GUI option.
    sim_objects = (args.source == "sim" and args.course == "offline" and
                   len(dataset.offline_episode_groups(episodes)["object"]) == len(episodes))
    state_args = ["--zero-state", "yaw_rate,front_distance,goal_bearing,goal_dist"] if sim_objects else []
    if sim_objects and args.object_name_templates == 5:
        state_args.append("--name-tasks")
    print(f"데이터 변환 중 · {work}", flush=True)
    subprocess.run([
        sys.executable, "-u", str(colab / "convert_to_lerobot.py"), str(raw), str(converted),
        "--repo-id", repo_id, "--trim-still", "--keep-after", "10", *state_args,
    ], cwd=WS, env=env, check=True)

    print(f"전체 모델 학습 시작 (VLM + Expert) · {args.steps:,}스텝 · 배치 {args.batch_size}", flush=True)
    options = [
        "--policy.train_expert_only=false", "--policy.freeze_vision_encoder=false",
        "--policy.optimizer_lr=1e-4", "--policy.scheduler_warmup_steps=1000",
        "--policy.scheduler_decay_steps=30000",
    ]
    trainer = colab / "train_fp16.py"
    labels = converted / "ground_labels.npy"
    # 방향 보조 손실 무게: 시뮬 물체 전용 (gcf300x) 과 실차는 2.0, 그 밖 (시뮬 통합) 은 0.5.
    ground_w = "2.0" if sim_objects or args.source == "real" else "0.5"
    if sim_objects:
        state_std = json.loads((converted / "meta/stats.json").read_text())["observation.state"]["std"]
        if not labels.is_file() or not (state_std[0] > 0 and state_std[5] > 0 and all(v == 0 for v in state_std[1:5])):
            raise SystemExit(f"gcf300x 변환 검증 실패: 방향 라벨 및 상태 표준편차 확인 {state_std}")
        env.update(GROUND_CF="1", GROUND_CF_VISION_GRAD="1")
        print(f"gcf300x · W=2.0 · 상태 표준편차 {state_std}", flush=True)
    if labels.is_file():
        env["GROUND_W"] = ground_w               # BF16 이 없는 GPU 의 train_fp16.py 도 같은 무게를 쓴다
    if torch.cuda.is_bf16_supported() and labels.is_file():
        trainer = colab / "train_ground.py"
        env.update(
            ACCELERATE_MIXED_PRECISION="no",
            GROUND_LABELS=str(labels),
            GROUND_CF="1",
            GROUND_CF_VISION_GRAD="1",
        )
        print(f"물체 학습 · 기본 BF16 VLM · 이름 변경 시 비전 인코더까지 학습 · 방향 보조 손실 W={ground_w}", flush=True)
    subprocess.run([
        sys.executable, "-u", str(trainer),
        "--policy.path=lerobot/smolvla_base", f"--dataset.repo_id={repo_id}",
        f"--dataset.root={converted}", "--dataset.video_backend=pyav",
        '--rename_map={"observation.images.front": "observation.images.camera1"}',
        "--policy.empty_cameras=2", "--policy.chunk_size=30", "--policy.n_action_steps=30",
        "--policy.device=cuda", "--policy.use_amp=true", "--policy.push_to_hub=false",
        f"--batch_size={args.batch_size}", f"--steps={args.steps}", f"--save_freq={save_every or args.steps}",
        "--num_workers=2", "--seed=1000", "--wandb.enable=false", f"--log_freq={50 if sim_objects else 100}",
        f"--output_dir={output}", f"--job_name={run}", *options,
    ], cwd=WS, env=env, check=True)

    # 중간 모델 (--save-every) 도 마지막 모델도 <이름>_10k, <이름>_20k 처럼 스텝을 붙인다. 이미 있으면 한 학습의 모델 모두에 _v2 를 붙인다.
    checkpoints = output / "checkpoints"
    to_register = []
    for step in (range(save_every, args.steps, save_every) if save_every else ()):
        found = [d for d in checkpoints.iterdir() if d.name.isdigit() and int(d.name) == step]
        if not found:
            raise SystemExit(f"{step:,}스텝 체크포인트를 찾지 못했습니다. {checkpoints}")
        to_register.append((step_suffix(step), found[0] / "pretrained_model"))
    to_register.append((step_suffix(args.steps), checkpoints / "last" / "pretrained_model"))
    models = WS / "data" / "models"
    models.mkdir(parents=True, exist_ok=True)
    base = args.model_name or run
    version = free_version(models, base, [suffix for suffix, _ in to_register])
    for suffix, model in to_register:
        if not all((model / name).is_file() for name in ("model.safetensors", "config.json")):
            raise SystemExit(f"완성된 체크포인트를 찾지 못했습니다. {model}")
        config = json.loads((model / "config.json").read_text(encoding="utf-8"))
        if config.get("train_expert_only") is not False or config.get("freeze_vision_encoder") is not False:
            raise SystemExit("전체 모델 학습 설정과 다른 체크포인트가 생성되었습니다. 모델 등록을 중단합니다.")
        with tempfile.TemporaryDirectory(prefix=".local-", dir=models) as staging:
            staged = Path(staging) / run
            shutil.copytree(model, staged / "pretrained_model")
            shutil.copy2(converted / "trained_sentences.json", staged)
            (staged / "course.txt").write_text(args.course + "\n")
            (staged / "training_source.txt").write_text(args.source + "\n")
            while True:
                destination = models / model_dir_name(base, suffix, version)
                try:
                    if os.path.lexists(destination):
                        raise FileExistsError(errno.EEXIST, os.strerror(errno.EEXIST), destination)
                    staged.rename(destination)
                    break
                except OSError as error:                 # 등록하는 사이 같은 이름이 생겼다 → 다음 번호
                    if error.errno not in (errno.EEXIST, errno.ENOTEMPTY):
                        raise
                    version = free_version(models, base, [suffix], version + 1)
        print(f"모델 등록 완료 · {destination}", flush=True)


if __name__ == "__main__":
    try:
        # Keep conversion, training, and their workers in one cancellable group.
        if os.getpgrp() != os.getpid():
            os.setsid()
        main()
    except subprocess.CalledProcessError as error:
        raise SystemExit(f"로컬 학습 작업이 종료됐습니다. 종료 코드 {error.returncode}") from None
