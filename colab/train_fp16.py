#!/usr/bin/env python3
"""lerobot-train 과 같지만, Colab T4 (bf16 하드웨어 없음) 에 맞게 SmolVLM2 의 수 형식을 바꾼다. 인자는 lerobot-train 과 똑같다.

    python train_fp16.py --policy.path=lerobot/smolvla_base ... (lerobot-train 인자 그대로)

lerobot 0.4.4 SmolVLA 는 VLM 을 torch_dtype="bfloat16" 으로 고정해 불러온다. T4 는 bf16 을 흉내 내서 계산해
같은 4096 행렬곱이 fp16 11.9 ms, fp32 39.6 ms, bf16 75.6 ms 다 (10-15 측정).

모든 과정(차선 주행과 물체 이동, 로컬 및 Colab)은 전체 모델 학습으로 고정한다.
VLM과 Expert의 원본 가중치를 fp32로 두고, 계산은 fp16 자동 혼합 정밀도로 한다.
비전 인코더 또는 VLM을 동결하라는 옵션은 명시적으로 거부한다.
주의: loss 가 nan 이 되면 이 방법은 쓰지 않는다.

11-16 오후: --dataset.root 안에 ground_labels.npy 가 있으면 (변환이 오프라인 과정에서 저절로 만든다) 반사실 이름 손실
(train_ground.py, gcf300 방식: 같은 프레임에 장면 속 다른 물체 이름 문장을 한 번 더 넣고 그 물체 방위만 맞히게) 을 켠다.
GROUND_W (기본 0.5 = gcf300) 로 무게를 바꾸고, GROUND_W=0 이면 끈다.
"""
import json
import os
import sys
from pathlib import Path


FULL_FLAGS = ("--policy.train_expert_only", "--policy.freeze_vision_encoder")


def full_training_args(argv):
    """항상 전체 학습 옵션을 명시하고, 동결 요청은 실패시킨다."""
    result = []
    config_path = None
    i = 0
    while i < len(argv):
        arg = argv[i]
        key, sep, value = arg.partition("=")
        if key in FULL_FLAGS:
            if not sep:
                i += 1
                value = argv[i] if i < len(argv) else ""
            if value.strip().lower() not in ("false", "0"):
                raise SystemExit(f"전체 모델 학습만 지원합니다: {key}=false")
        else:
            result.append(arg)
            if key == "--config_path":
                config_path = value if sep else (argv[i+1] if i+1 < len(argv) else None)
        i += 1
    if config_path:
        policy = json.loads(Path(config_path).read_text(encoding="utf-8")).get("policy", {})
        if policy and (policy.get("train_expert_only") is True or policy.get("freeze_vision_encoder") is True):
            raise SystemExit("기존 Expert-only/동결 체크포인트는 이어 학습할 수 없습니다. 전체 모델로 새 학습을 시작하세요.")
    return [*result, *(f"{flag}=false" for flag in FULL_FLAGS)]


sys.argv[1:] = full_training_args(sys.argv[1:])
# Accelerator가 fp16 autocast + GradScaler를 사용한다.
os.environ["ACCELERATE_MIXED_PRECISION"] = "fp16"

import torch
from lerobot.policies.smolvla import smolvlm_with_expert as swe

_orig_init = swe.SmolVLMWithExpertModel.__init__


def _init_dtype(self, *args, **kwargs):
    _orig_init(self, *args, **kwargs)
    if self.train_expert_only or self.freeze_vision_encoder:
        raise RuntimeError("전체 모델 학습 설정 오류: VLM/비전 인코더가 동결되었습니다.")
    self.to(torch.float32)


swe.SmolVLMWithExpertModel.__init__ = _init_dtype

_root = next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--dataset.root=")), None)
NAME_CF = bool(_root) and os.path.exists(os.path.join(_root, "ground_labels.npy")) and os.environ.get("GROUND_W", "0.5") != "0"
if NAME_CF:
    os.environ.setdefault("GROUND_LABELS", os.path.join(_root, "ground_labels.npy"))
    os.environ.setdefault("GROUND_W", "0.5")
    os.environ.setdefault("GROUND_CF", "1")
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import train_ground  # noqa: E402,F401  (가져오면 SmolVLAPolicy 의 손실 · 머리를 바꾼다)

from lerobot.scripts.lerobot_train import main  # noqa: E402

if __name__ == "__main__":
    print(f"[train_fp16] 전체 모델 학습 (VLM + Expert): fp32 가중치 + fp16 혼합 정밀도"
          f" · 반사실 이름 손실 {'켬 (W ' + os.environ['GROUND_W'] + ')' if NAME_CF else '끔'}", flush=True)
    sys.exit(main())
