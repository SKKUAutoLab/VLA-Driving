"""SmolVLA 체크포인트를 현재 ROS 2 노드 프로세스에서 추론한다."""
from pathlib import Path
import io
import time

from common_pkg import commands as C


def checkpoint_path(path):
    checkpoint = Path(path).expanduser()
    if not checkpoint.is_absolute():
        checkpoint = C.workspace_dir() / checkpoint
    if not (checkpoint / "config.json").is_file():
        checkpoint = checkpoint / "pretrained_model"
    if not all((checkpoint / f).is_file() for f in ("config.json", "model.safetensors")):
        raise ValueError(f"SmolVLA 체크포인트를 찾을 수 없습니다: {path} (config.json, model.safetensors 필요)")
    return checkpoint.resolve()


class SmolVLAInference:
    """모델, 전처리기, 후처리기를 한 번 로드해 행동 묶음을 생성한다."""

    def __init__(self, checkpoint, probe_path="", warmup=3):
        import numpy as np
        import torch
        from PIL import Image
        from safetensors import safe_open
        from safetensors.torch import load_file
        from lerobot.configs.policies import PreTrainedConfig
        from lerobot.policies.factory import make_pre_post_processors
        from lerobot.policies.smolvla import smolvlm_with_expert as swe
        from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy

        self.np, self.torch, self.Image = np, torch, Image
        # CUDA GPU가 없으면 (온라인 과정 학생 노트북) CPU에서 FP32로 추론한다. 느리지만 시뮬레이션 시험은 가능하다.
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.cuda = self.device.type == "cuda"
        if not self.cuda:
            print(f"SmolVLA: CUDA GPU 없음 → CPU 추론 ({torch.get_num_threads()} 스레드, 묶음당 수 초 걸릴 수 있음)", flush=True)
        self.checkpoint = checkpoint_path(checkpoint)
        cfg = PreTrainedConfig.from_pretrained(str(self.checkpoint))
        cfg.device = str(self.device)

        # 전체 학습 FP32 체크포인트와 BF16 체크포인트의 저장 정밀도를 각각 유지한다.
        with safe_open(str(self.checkpoint / "model.safetensors"), framework="pt") as weights:
            vlm_key = next((k for k in weights.keys()
                            if k.startswith("model.vlm_with_expert.vlm.") and k.endswith("weight")), None)
            dtype = weights.get_slice(vlm_key).get_dtype() if vlm_key else None
        self.full_precision = not cfg.train_expert_only and dtype == "F32"
        if self.full_precision:
            original_init = swe.SmolVLMWithExpertModel.__init__

            def init_fp32(model, *args, **kwargs):
                original_init(model, *args, **kwargs)
                model.to(torch.float32)

            swe.SmolVLMWithExpertModel.__init__ = init_fp32
            try:
                policy = SmolVLAPolicy.from_pretrained(str(self.checkpoint), config=cfg)
            finally:
                swe.SmolVLMWithExpertModel.__init__ = original_init
        else:
            policy = SmolVLAPolicy.from_pretrained(str(self.checkpoint), config=cfg)

        policy = policy.to(self.device)
        if not self.cuda:
            policy = policy.float()   # CPU의 FP16/BF16 연산은 느리거나 지원되지 않는다
        self.policy = policy.eval()
        # 저장된 전처리기는 학습 장치 (cuda) 를 기억하므로 현재 장치로 덮어쓴다.
        device_override = {"device_processor": {"device": str(self.device)}}
        self.pre, self.post = make_pre_post_processors(self.policy.config, str(self.checkpoint),
                                                       preprocessor_overrides=device_override,
                                                       postprocessor_overrides=device_override)
        self.camera = next(k for k in self.policy.config.input_features if k.startswith("observation.images."))
        self.state_dim = self.policy.config.input_features["observation.state"].shape[0]
        self.const_state = {}
        for f in self.checkpoint.glob("policy_preprocessor_step_*_normalizer_processor.safetensors"):
            stats = load_file(str(f))
            if "observation.state.mean" in stats:
                self.state_dim = int(stats["observation.state.mean"].shape[0])
            if "observation.state.std" in stats:
                std, mean = stats["observation.state.std"].tolist(), stats["observation.state.mean"].tolist()
                self.const_state = {i: mean[i] for i in range(min(self.state_dim, len(std))) if std[i] < 1e-6}

        self.probe = self._make_probe(probe_path) if probe_path else None
        print(f"SmolVLA: {self.checkpoint}, {dtype or 'unknown'}, {self.device}, state {self.state_dim}", flush=True)
        # 첫 요청 지연을 줄이되 초기화 중에는 차량 명령을 발행하지 않는다.
        buf = io.BytesIO()
        Image.fromarray(np.full((480, 640, 3), 128, np.uint8)).save(buf, format="JPEG")
        for i in range(max(1, int(warmup))):
            t = time.monotonic()
            actions, _ = self.predict(buf.getvalue(), [0.0] * self.state_dim, "Stop.", 0)
            print(f"warmup {i + 1}: {(time.monotonic() - t) * 1000:.0f} ms, chunk {actions.shape}", flush=True)

    def predict(self, jpeg, state, task, seed=0):
        torch = self.torch
        state = list(state)[:self.state_dim]
        state += [0.0] * (self.state_dim - len(state))
        for i, v in self.const_state.items():
            state[i] = v
        torch.manual_seed(int(seed))
        img = self.np.array(self.Image.open(io.BytesIO(jpeg)).convert("RGB"))
        batch = {
            self.camera: (torch.from_numpy(img).permute(2, 0, 1).float() / 255.0).unsqueeze(0),
            "observation.state": torch.tensor(state, dtype=torch.float32).unsqueeze(0),
            "task": [C.normalize_instruction(task)],
        }
        with torch.inference_mode(), torch.autocast("cuda", dtype=torch.float16, enabled=self.cuda and self.full_precision):
            out = self.post(self.policy.predict_action_chunk(self.pre(batch)))
            observation = self.probe() if self.probe is not None else None
        actions = out.squeeze(0).float().cpu().numpy()[:, :3]
        if actions.ndim != 2 or actions.shape[1] < 2 or not self.np.isfinite(actions).all():
            raise ValueError("SmolVLA 행동 출력의 형식 또는 수치가 올바르지 않습니다.")
        return actions, observation

    def _make_probe(self, path):
        """선택적 내부 영상 토큰 판독 (판독기 파일을 지정한 경우만)."""
        torch = self.torch
        P = torch.load(path, map_location=self.device, weights_only=False)
        W = {k: v.to(self.device).float() for k, v in P["state"].items()}
        mu = torch.tensor(P["mu"], device=self.device).float()
        sd = torch.tensor(P["sd"], device=self.device).float()
        cap = {}
        vwe = self.policy.model.vlm_with_expert
        forward, embed_image = vwe.forward, vwe.embed_image

        def capture_forward(*args, **kwargs):
            out = forward(*args, **kwargs)
            if kwargs.get("fill_kv_cache"):
                cap["prefix"] = out[0][0]
            return out

        def capture_image(*args, **kwargs):
            e = embed_image(*args, **kwargs)
            cap["n_img"] = e.shape[1]
            return e

        vwe.forward, vwe.embed_image = capture_forward, capture_image

        def read():
            x = (cap["prefix"][0, :cap["n_img"]].float() - mu) / sd
            h = (x @ W["proj.weight"].T + W["proj.bias"]).flatten()
            pc = torch.softmax(h @ W["cls.weight"].T + W["cls.bias"], 0)
            ps = torch.softmax(h @ W["side.weight"].T + W["side.bias"], 0)
            d = float(h @ W["dist.weight"][0] + W["dist.bias"][0]) * P["ds"] + P["dm"]
            k, j = int(pc.argmax()), int(ps.argmax())
            return {"cls": P["classes"][k], "cls_p": float(pc[k]), "side": ["left", "center", "right"][j],
                    "side_p": float(ps[j]), "dist_m": round(d, 2)}

        return read
