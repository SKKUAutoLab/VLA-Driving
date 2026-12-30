"""11-11 g300: lerobot-train 에 '말한 물체 위치' 보조 손실을 붙여 SmolVLA 를 학습한다.
사전 등록: sant-vla/docs/experiments/강좌_1_물체로가기/3_VLA전체학습_1107-/20261111_*_g300-grounding-aux-loss-prereg.md

    GROUND_LABELS=dataset/ground_labels.npy GROUND_W=0.1 python train_ground.py <lerobot-train 인자 그대로>

무엇을 더하나
- VLM 16 층 출력 중 카메라 영상 토큰 64 개 (접두부 앞 64 칸; 접두부 안은 영상 · 문장이 서로 본다) 위에 작은 머리를 단다.
  토큰마다 960 → 32, 펼쳐 2048 → (방위 회귀 1, 왼 · 가운데 · 오른 3).
- 정답 = 문장이 말한 물체의 방위 (convert_to_lerobot.py --ground-labels, 데이터셋 index 순서).
  방위 회귀: clip(b, ±45°) / 30, smooth L1. 방향: b > 8° 왼 · b < −8° 오른 · 나머지 가운데, 교차 엔트로피.
- 전체 손실 = 원래 행동 손실 + GROUND_W × (회귀 + 방향).
- 머리는 policy.ground_head 로 저장된다. 추론 모델 로드 시 이 학습 전용 키는 무시된다.
GROUND_SHUFFLE=1 이면 정답을 프레임끼리 섞는다 (대조).

11-11 저녁 GROUND_CF=1 (반사실 이름, 사전 등록 20261111_*_gcf300-*): g300 · g300h 는 머리조차 이름을 안 썼다
(학습 프레임 81 % 가 '정면 물체 = 목표' 라 영상만으로 풀림). 그래서 같은 프레임에 장면 속 **다른 물체 이름** 을 넣은
문장으로 접두부를 한 번 더 계산하고, 정답을 그 물체의 방위로 둔다. 영상이 같고 이름만 다르니 이름을 안 읽으면 풀 수 없다.
- 문장: 배치의 task (전처리 뒤, 소문자 · 끝 줄바꿈) 에서 목표 이름 (NAME_NOUNS 긴 꼴 먼저) 을 다른 물체의 같은 꼴로 바꾼다.
- 토큰: 전처리와 같게 (SmolVLM2 토크나이저, 오른쪽 채움 longest, 최대 48).
- 손실: 행동 + W × (진짜 이름 보조 + 바꾼 이름 보조). 바꾼 이름 쪽은 행동 손실이 없다 (그 시연이 없다).
- 정답: dataset/ground_objs.npy (convert_to_lerobot.py --ground-labels).

11-12 GROUND_CF_WRONG=1 (대조, 사전 등록 20261112_*_gcfr300-*): 반사실 패스는 그대로 (같은 문장 바꾸기 · 같은 계산량) 두고,
바꾼 문장의 정답 방위만 장면 속 물체 중 무작위 하나 (말한 물체와 무관) 로 준다. 이름과 방위의 짝만 없앤다.

11-16 Colab 판 (colab/train_ground.py, train_fp16.py 가 저절로 가져옴): T4 한도 14.7 GB 에서 batch 4 가 메모리 부족이라
반사실 패스의 영상 인코더는 기울기 없이 계산한다 (GROUND_CF_VISION_GRAD=1 이면 원래대로). 영상이 같은 프레임이라
영상 쪽 기울기는 진짜 문장 패스에서 받고, 반사실 패스는 언어 · 층 쪽으로만 기울기가 흐른다."""
import json
import os
from pathlib import Path
import re
import sys

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from lerobot.policies.smolvla import modeling_smolvla as M
from lerobot.policies.smolvla import smolvlm_with_expert as E

LAB = np.load(os.environ["GROUND_LABELS"]).astype(np.float32)        # (N, 3) = 방위 deg, 거리 m, 유효
if os.environ.get("GROUND_SHUFFLE") == "1":
    LAB = LAB[np.random.default_rng(0).permutation(len(LAB))]
W = float(os.environ.get("GROUND_W", "0.1"))
CF = os.environ.get("GROUND_CF") == "1"
CF_WRONG = os.environ.get("GROUND_CF_WRONG") == "1"
OBJ = np.load(os.path.join(os.path.dirname(os.environ["GROUND_LABELS"]), "ground_objs.npy")).astype(np.float32) if CF else None
NAME_NOUNS = {"go_cone_red": ("red cone", "red traffic cone"), "ob_box": ("box", "cardboard box"), "parked_car": ("car", "parked car"),
              "go_person": ("person", "standing person"), "go_dog": ("doll", "toy dog")}     # convert_to_lerobot.py 와 같음
# 11-12 o60n: VLM 이 뜻을 모르는 지어낸 이름 (--nonce-names / GROUND_NONCE=1 / --nonce). 물체 · 순번은 그대로, 단어만 바꾼다
NONCE_NOUNS = {"go_cone_red": ("toma", "toma object"), "ob_box": ("blicket", "blicket object"), "parked_car": ("dax", "dax object"),
               "go_person": ("wug", "wug object"), "go_dog": ("fep", "fep object")}
if os.environ.get("GROUND_NONCE") == "1":
    NAME_NOUNS.update(NONCE_NOUNS)
GROUND_DIR = Path(os.environ["GROUND_LABELS"]).parent
names_file = GROUND_DIR / "ground_names.json"
CLASS_NAMES = list(NAME_NOUNS.values())
if names_file.is_file():
    dataset_names = json.loads(names_file.read_text(encoding="utf-8"))
    CLASS_NAMES = CLASS_NAMES + dataset_names[len(CLASS_NAMES):] if os.environ.get("GROUND_NONCE") == "1" else dataset_names
targets_file = GROUND_DIR / "ground_targets.npy"
TARGETS = np.load(targets_file) if CF and targets_file.is_file() else None
_tok = {}
_rng = np.random.default_rng(1)
_rng2 = np.random.default_rng(2)
N_IMG = int(os.environ.get("GROUND_NIMG", "64"))
print(f"[ground] 반사실 이름 {CF} · 대조(정답 무작위) {CF_WRONG} · objs {None if OBJ is None else OBJ.shape}", flush=True)
print(f"[ground] labels {LAB.shape} 유효 {int(LAB[:, 2].sum())} · W {W} · 영상 토큰 {N_IMG} · shuffle {os.environ.get('GROUND_SHUFFLE', '0')}", flush=True)
LAB_T = None


class GroundHead(nn.Module):
    def __init__(self, d=960, k=32, n=N_IMG):
        super().__init__()
        self.proj = nn.Linear(d, k)
        self.drop = nn.Dropout(0.1)
        self.reg = nn.Linear(n * k, 1)
        self.side = nn.Linear(n * k, 3)

    def forward(self, x):                      # x (B, n, 960)
        h = self.drop(self.proj(x).flatten(1))
        return self.reg(h).squeeze(1), self.side(h)


# 1) 학습 forward 의 접두부 출력을 잡는다 (fill_kv_cache=False, 접두부 · 행동 함께 계산하는 호출)
_cap = {}
_orig_vwe_fwd = E.SmolVLMWithExpertModel.forward


def _vwe_fwd(self, *a, **k):
    out = _orig_vwe_fwd(self, *a, **k)
    if not k.get("fill_kv_cache") and torch.is_grad_enabled():
        _cap["prefix"] = out[0][0]
    return out


E.SmolVLMWithExpertModel.forward = _vwe_fwd

# 2) 정책에 머리를 단다 (옵티마이저가 policy.parameters() 로 잡도록 __init__ 에서)
_orig_init = M.SmolVLAPolicy.__init__


def _init(self, *a, **k):
    _orig_init(self, *a, **k)
    self.ground_head = GroundHead()


M.SmolVLAPolicy.__init__ = _init

# 3) 손실에 보조 손실을 더한다
_orig_fwd = M.SmolVLAPolicy.forward
_step = {"n": 0}


def _swap_text(text, tgt, other):
    """목표 이름 → 다른 물체 이름 (긴 꼴 먼저). 못 바꾸면 None."""
    ta, tb = CLASS_NAMES[tgt]
    oa, ob = CLASS_NAMES[other]
    for original, replacement in sorted(((tb, ob), (ta, oa)), key=lambda item: len(item[0]), reverse=True):
        suffix = r"(?!\w)"
        if re.search(r"[가-힣]$", original):
            suffix = r"(?=(?:으로|로|에게|한테|에|을|를|은|는|이|가)?(?!\w))"
        pattern = r"(?<!\w)" + re.escape(original) + suffix
        swapped, matches = re.subn(pattern, lambda _: replacement.lower(), text, count=1, flags=re.IGNORECASE)
        if matches and swapped.casefold() != text.casefold():
            return swapped
    return None


def _aux(head, pre, b, valid):
    reg, side = head(pre[:, :N_IMG].float())
    y_reg = b.clamp(-45, 45) / 30.0
    y_side = torch.where(b > 8, 0, torch.where(b < -8, 2, 1)).long()
    den = valid.sum().clamp(min=1)
    l_reg = (F.smooth_l1_loss(reg, y_reg, reduction="none") * valid).sum() / den
    l_side = (F.cross_entropy(side, y_side, reduction="none") * valid).sum() / den
    acc = (((side.argmax(1) == y_side).float() * valid).sum() / den).item()
    return l_reg, l_side, acc


def _cf_prefix(self, batch, texts):
    """바꾼 문장으로 접두부만 다시 계산 (추론의 fill_kv_cache 경로와 같은 호출)."""
    from transformers import AutoTokenizer
    from lerobot.policies.smolvla.modeling_smolvla import make_att_2d_masks
    if "t" not in _tok:
        _tok["t"] = AutoTokenizer.from_pretrained(self.config.vlm_model_name)
    dev = next(self.parameters()).device
    t = _tok["t"](texts, padding="longest", padding_side="right", max_length=self.config.tokenizer_max_length,
                  truncation=True, return_tensors="pt")
    lang, lmask = t["input_ids"].to(dev), t["attention_mask"].to(dev).bool()
    images, img_masks = self.prepare_images(batch)
    state = self.prepare_state(batch)
    vwe = self.model.vlm_with_expert
    if os.environ.get("GROUND_CF_VISION_GRAD") != "1":
        orig = vwe.embed_image
        def _nograd(img):
            with torch.no_grad():
                return orig(img)
        vwe.embed_image = _nograd
        try:
            pe, pm, pa = self.model.embed_prefix(images, img_masks, lang, lmask, state=state)
        finally:
            del vwe.embed_image                     # 인스턴스 속성을 지워 클래스 메서드로 되돌린다
    else:
        pe, pm, pa = self.model.embed_prefix(images, img_masks, lang, lmask, state=state)
    att = make_att_2d_masks(pm, pa)
    pos = torch.cumsum(pm, dim=1) - 1
    out, _ = self.model.vlm_with_expert.forward(attention_mask=att, position_ids=pos, past_key_values=None,
                                                inputs_embeds=[pe, None], use_cache=False, fill_kv_cache=True)
    return out[0]


def _fwd(self, batch, noise=None, time=None, reduction="mean"):
    global LAB_T
    _cap.clear()
    loss, d = _orig_fwd(self, batch, noise=noise, time=time, reduction=reduction)
    pre = _cap.get("prefix")
    if pre is None or "index" not in batch:
        raise RuntimeError(f"[ground] 접두부 출력 또는 index 없음 (prefix {pre is not None}, keys {sorted(batch)[:12]})")
    if LAB_T is None or LAB_T.device != pre.device:
        LAB_T = torch.from_numpy(LAB).to(pre.device)
    idx = batch["index"].long().view(-1)
    lab = LAB_T[idx]
    l_reg, l_side, acc = _aux(self.ground_head, pre, lab[:, 0], lab[:, 2])
    aux = l_reg + l_side
    d["ground_reg"], d["ground_side"], d["ground_acc"] = l_reg.item(), l_side.item(), acc
    msg = ""
    if CF:
        objs = OBJ[idx.cpu().numpy()]                                   # (B, 3, 2)
        texts, bs, ok = [], [], []
        for i, (row_id, task) in enumerate(zip(idx.cpu().tolist(), batch["task"])):
            row = objs[i]
            target_id = -1 if TARGETS is None else TARGETS[row_id]
            ti = (int(np.argmax(row[:, 0] == target_id)) if target_id >= 0 else
                  int(np.argmin([abs(b - LAB[row_id, 0]) if c >= 0 else np.inf for c, b in row])))
            others = [j for j, (c, _) in enumerate(row) if c >= 0 and j != ti]
            sw, bearing = None, 0.
            if LAB[row_id, 2] and others:
                j = int(_rng.choice(others))
                sw = _swap_text(task, int(row[ti, 0]), int(row[j, 0]))
                if sw:
                    if CF_WRONG:
                        j = int(_rng2.choice(np.flatnonzero(row[:, 0] >= 0)))
                    bearing = float(row[j, 1])
            texts.append(sw or task)
            bs.append(bearing)
            ok.append(float(sw is not None))
        pre2 = _cf_prefix(self, batch, texts)
        b2 = torch.tensor(bs, device=pre.device); v2 = torch.tensor(ok, device=pre.device)
        c_reg, c_side, c_acc = _aux(self.ground_head, pre2, b2, v2)
        aux = aux + c_reg + c_side
        d["cf_reg"], d["cf_side"], d["cf_acc"], d["cf_ok"] = c_reg.item(), c_side.item(), c_acc, float(v2.mean())
        msg = f" | 바꾼 이름 reg {c_reg.item():.3f} side {c_side.item():.3f} acc {c_acc:.2f} 바꿈 {int(v2.sum())}/{len(bs)}"
        if _step["n"] == 0:
            print(f"[ground] 예: {batch['task'][0]!r} → {texts[0]!r} (방위 {bs[0]:.1f})", flush=True)
    _step["n"] += 1
    if _step["n"] % 200 == 1:
        print(f"[ground] call {_step['n']} act {d['loss']:.4f} reg {l_reg.item():.3f} side {l_side.item():.3f} acc {acc:.2f}{msg}", flush=True)
    return loss + W * aux, d


M.SmolVLAPolicy.forward = _fwd

if __name__ == "__main__":
    from lerobot.scripts.lerobot_train import main
    main()
