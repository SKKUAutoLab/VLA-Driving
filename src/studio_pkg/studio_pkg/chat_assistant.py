"""주행 테스트 GUI 의 대화 도우미 (글 모델 EXAONE, ollama). 이 모듈은 차를 움직이지 않는다.

영상은 보지 않는다: 차 상태만 받아 답한다. 답이 틀려도 주행에는 영향이 없다.
실패하면 None — GUI 가 알림으로 대신한다.
"""
import collections
import json
import re
import urllib.request

TEXT_MODEL = "exaone3.5:7.8b"

PERSONA = (
    "당신은 강좌용 소형 자율주행차(시뮬레이션)에 타고 있는 대화 상대입니다. 자연스러운 존댓말로 1~3문장 답합니다. "
    "목록, 번호, 마크다운, 이모지는 쓰지 않습니다.\n"
    "주어진 사실에 없는 이유나 장면을 지어내지 않습니다. 잘 모르면 모른다고 합니다.\n"
    "배경 지식: 주행 모델은 VLA(Vision-Language-Action) 모델 SmolVLA 로, 카메라 영상과 영어 문장을 받아 경로를 냅니다. "
    "차를 움직이는 말(주행 시작, 차선 변경, 물체로 가기, 정지)은 GUI 의 명령 해석기가 따로 받아 학습한 문장으로 바꿔 모델에 넣습니다. "
    "당신에게 온 말은 동작 명령이 아니라고 판단된 것입니다. "
    "당신은 주행 모델이 아니고, 카메라 영상을 보지 못하며, 차를 움직이지 못합니다. "
    "멈추라고 하거나 비상 정지 버튼을 누르면 차가 섭니다.\n"
    "규칙: 화면에 무엇이 보이는지 물으면 볼 수 없다고 답합니다. 차가 움직이는지는 [차 상태]만 따릅니다. "
    "차를 움직이겠다고 약속하지 않습니다. 강의 일정, 사람, 날씨처럼 알 수 없는 사실은 모른다고 말합니다. 답만 출력합니다.")

# 답에 "가겠습니다" 류가 섞이면 지운다: 대화로는 차가 안 움직인다
PROMISE_RE = re.compile(r"(갈게|가겠|찾으러 가|둘게|요청하겠|지시해 드|변경해 드|가 볼게|가볼게|이동하겠|이동할게|출발하겠|출발할게|움직이겠|세우겠|하도록\s*하겠|이동할\s*예정|"
                        r"I will (go|drive|head)|I'll (go|drive|head))", re.I)
HANGUL_RE = re.compile(r"[가-힣]")
EMOJI_RE = re.compile("[\U0001F300-\U0001FAFF☀-➿]")
MOVE_HINT = "차를 움직이려면 '주행 시작', '2차선으로', '차선 바꿔', '상자로 가', '정지' 처럼 말해 주세요."
MOVE_HINT_EN = "To move the car, say things like 'start driving', 'lane 2', 'change lanes', 'go to the box' or 'stop'."


# 11-24 사용자: 동작 명령에도 정해진 문구 대신 대화처럼 답한다. 동작은 GUI 가 이미 했고, 글 모델은 그 사실만 받아 한 문장으로 말한다.
ACK_PERSONA = (
    "당신은 강좌용 소형 자율주행차(시뮬레이션)입니다. 운전은 VLA 모델이 카메라 영상과 [모델에 넣은 문장] 만 보고 합니다. "
    "[VLA 행동] 의 [요약] 이 사실입니다. 요약의 뜻을 바꾸지 말고, 차의 입장에서 1인칭 존댓말 한두 문장으로 자연스럽게 다시 말합니다. "
    "요약이 '옮겨 가는 중' 이면 '완료' 라고 하지 않고, '아직 움직이지 않음' 이면 움직인다고 하지 않습니다. "
    "[전달 안 됨] 이 있으면 그 조건은 따르지 않았다고 한 번 알려 줍니다. "
    "요약에 없는 것 (무엇을 봤는지, 이유, 약속, 앞으로의 계획) 은 말하지 않습니다. "
    "목록, 마크다운, 이모지, 따옴표는 쓰지 않습니다. 답만 출력합니다.")


def _shots(pairs):
    out = []
    for q, a in pairs:
        out += [{"role": "user", "content": f"[VLA 행동]\n{q}"}, {"role": "assistant", "content": a}]
    return out


# 요약을 바꾸지 않고 말로 옮기는 예 (11-24: 예 없이 두면 '완료' · '살피겠습니다' 를 지어냈다)
ACK_SHOTS_KO = _shots([
    ("[요약] 1차선 쪽으로 옮겨 가는 중입니다 (아직 도착 안 함). 평균 속도 1.7 m/s, 회전 +0.15 rad/s (왼쪽).",
     "네, 지금 1차선 쪽으로 옮겨 가고 있어요."),
    ("[요약] 아직 2차선에 그대로 있습니다 (1차선으로 옮기기 시작하지 않음). 평균 속도 1.8 m/s.",
     "아직 2차선에 있어요. 1차선으로는 옮기기 시작하지 않았습니다."),
    ("[요약] 요청한 2차선 안에서 달리고 있습니다. 평균 속도 1.9 m/s. [전달 안 됨] 사용자 말의 조건 '횡단보도가 보이면' 은 VLA 에 전달되지 않았습니다.",
     "2차선에서 달리고 있어요. 다만 '횡단보도가 보이면' 이라는 조건은 저한테 전달되지 않아서 따르지 않았어요."),
])
ACK_SHOTS_EN = _shots([
    ("[Summary] Moving towards lane 1 (not there yet). Mean speed 1.7 m/s, turn +0.15 rad/s (left).",
     "Okay, I'm moving over towards lane 1 now."),
    ("[Summary] Still in lane 2 (has not started moving to lane 1). Mean speed 1.8 m/s.",
     "I'm still in lane 2 and haven't started moving to lane 1 yet."),
    ("[Summary] Driving inside the requested lane 2. Mean speed 1.9 m/s. [Not passed on] The condition 'when you see a crosswalk' was not given to the VLA.",
     "I'm driving in lane 2. The 'when you see a crosswalk' part never reached me, so I didn't follow it."),
])


def answer_ko(text, en=None):
    """답할 언어. en 을 주면 그것 (11-24: 화면 언어 토글), 안 주면 사용자 말의 언어."""
    return (not en) if en is not None else bool(HANGUL_RE.search(text or ""))


def lang_hint(text, en=None):
    return ("사용자가 어떤 언어로 말해도 반드시 한국어로만 답하세요." if answer_ko(text, en)
            else "IMPORTANT: Reply in English only, even if the user writes in Korean. Do not use any Korean.")


def system(persona, text, en):
    return {"role": "system", "content": persona + "\n" + lang_hint(text, en)}


class ChatAssistant:
    def __init__(self, host, model=TEXT_MODEL, num_ctx=4096, timeout_s=60.0):
        self.host, self.model, self.num_ctx, self.timeout_s = host.rstrip("/"), model, num_ctx, timeout_s
        self.history = collections.deque(maxlen=8)

    def _chat(self, messages, temperature=0.6):
        payload = {"model": self.model, "stream": False, "keep_alive": "15m", "messages": messages,
                   "options": {"temperature": temperature, "num_predict": 220, "num_ctx": self.num_ctx}}
        req = urllib.request.Request(f"{self.host}/api/chat", data=json.dumps(payload).encode("utf-8"),
                                     headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=self.timeout_s) as r:
            body = json.loads(r.read().decode("utf-8"))
        return ((body.get("message") or {}).get("content") or "").strip()

    def ack(self, text, done, state, en=None):
        """동작 명령에 대한 한 문장 답. done = GUI 가 이미 한 일 (한국어 사실 문장). 실패하면 None."""
        # 11-24: 사용자 원문은 주지 않는다 (원문의 조건 · 물체를 행동처럼 지어냈다). 사실 (VLA 행동) 만 말로 바꾸게 한다
        user = {"role": "user", "content": f"[VLA 행동]\n{done}\n({lang_hint(text, en)})"}
        try:
            shots = ACK_SHOTS_KO if answer_ko(text, en) else ACK_SHOTS_EN
            out = " ".join(self._chat([system(ACK_PERSONA, text, en), *shots, user], temperature=0.4).split())
        except Exception:                                   # noqa: BLE001
            return None
        out = EMOJI_RE.sub("", out).strip().strip('"“”')
        if not out or answer_ko(text, en) != bool(HANGUL_RE.search(out)):     # 정한 언어로 쓴 답만
            return None
        out = " ".join(re.split(r"(?<=[.!?])\s+", out)[:2])   # 두 문장까지
        if len(out) > 280 or PROMISE_RE.search(out):
            return None
        self.history.append({"role": "user", "content": text})
        self.history.append({"role": "assistant", "content": out})
        return out

    def reply(self, text, state, en=None):
        user = {"role": "user", "content": f"[차 상태]\n{state}\n[사용자]\n{text}\n({lang_hint(text, en)})"}
        try:
            out = " ".join(self._chat([system(PERSONA, text, en), *self.history, user]).split())
        except Exception:                                   # noqa: BLE001
            return None
        out = EMOJI_RE.sub("", out).strip()
        if out and answer_ko(text, en) != bool(HANGUL_RE.search(out)):     # 화면 언어와 다르게 답했으면 번역 한 번
            try:
                to = "Korean (polite 존댓말)" if answer_ko(text, en) else "English"
                out = " ".join(self._chat([{"role": "system", "content": f"Translate the user's text into natural {to}. Output only the translation."},
                                           {"role": "user", "content": out}]).split())
            except Exception:                               # noqa: BLE001
                return None
        if not out:
            return None
        if PROMISE_RE.search(out):
            sents = [s for s in re.split(r"(?<=[.!?])\s+", out) if not PROMISE_RE.search(s)]
            out = " ".join(sents + [MOVE_HINT if answer_ko(text, en) else MOVE_HINT_EN])
        self.history.append({"role": "user", "content": text})
        self.history.append({"role": "assistant", "content": out})
        return out
