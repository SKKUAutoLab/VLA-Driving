"""대화창 명령 → 모델이 학습한 문장 (11-18 사용자: 동작은 대화에서 전부, 한국어 · 영어 둘 다).

VLA 는 학습한 영어 문장만 알아듣는다. 그래서 대화에 쓴 말(학습하지 않은 표현 · 한국어)을 규칙으로 읽어
'무슨 동작인지' 만 고르고, 그 동작에 맞는 **학습한 문장 하나를 그대로** 모델에 넣는다.
  - 모델이 들은 것은 학습한 문장이다. 대화 표현을 모델이 이해한 것이 아니다 (화면에 실제 입력 문장을 함께 보여 준다).
  - 규칙이라 네트워크 · 글 모델 없이 된다 (실차 · 오프라인에서도 같음).

    parse("주행 시작해줘")                → Intent("drive")
    pick(Intent, 학습 문장들, 지금 문장)   → (문장 | None, 이유)
"""
import re
from dataclasses import dataclass

HANGUL = re.compile(r"[가-힣]")


def is_korean(text):
    return bool(HANGUL.search(text or ""))


@dataclass
class Intent:
    act: str                 # estop (비상 정지, 모델 거치지 않음) | stop | drive | change | goto
    lane: int = None
    speed: str = None        # slow | normal | fast
    noun: str = None         # goto: box | car | person | red cone | doll ...


# ---------------------------------------------------------------- 대화 말 읽기
_ESTOP = re.compile(r"(비상|긴급|급정지|\bemergency\b|\be-?stop\b)", re.I)
_STOP = re.compile(r"(정지|멈춰|멈추|그만|세워|브레이크|^\s*서\s*[.!]?\s*$|서\s*줘|\bstop\b|\bhalt\b|\bbrake\b|\bcancel\b|\bfreeze\b)", re.I)
_CHANGE = re.compile(r"(차선\s*(을|를)?\s*(변경|바꿔|바꾸|옮겨|옮기)|옆\s*차선|다른\s*차선|차선\s*변경|"
                     r"change\s+(the\s+)?lanes?|switch\s+(the\s+)?lanes?|other\s+lane|lane\s+change|move\s+over)", re.I)
_LANE1 = re.compile(r"(1\s*차선|일\s*차선|첫\s*번?째\s*차선|안쪽|왼쪽\s*차선|\blane\s*(1|one)\b|\bfirst\s+lane\b|\binner\b|\bleft\s+lane\b)", re.I)
_LANE2 = re.compile(r"(2\s*차선|이\s*차선|두\s*번?째\s*차선|바깥|오른쪽\s*차선|\blane\s*(2|two)\b|\bsecond\s+lane\b|\bouter\b|\bright\s+lane\b)", re.I)
_SLOW = re.compile(r"(천천히|느리게|느린|살살|속도\s*(를)?\s*(줄|낮)|\bslow(ly|er)?\b|\bgently\b)", re.I)
_FAST = re.compile(r"(빠르게|빨리|빠른|속도\s*(를)?\s*(올|높)|\bfast(er)?\b|\bquick(ly|er)?\b|\bhurry\b|\bspeed\s+up\b)", re.I)
_NORMAL = re.compile(r"(보통|평소|\bnormal(ly)?\b|\bsteady\b)", re.I)
_DRIVE = re.compile(r"(주행|출발|시작|달려|달리|가자|가\s*줘|운전|앞으로|움직여|ㄱㄱ|고고|"
                    r"\bgo\b|\bstart\b|\bdrive\b|\bdriving\b|\bmove\b|\blet'?s\s+go\b|\bkeep\s+going\b|\bresume\b)", re.I)
# 물체 이름: (대화 말 정규식, 학습 문장의 이름, 학습 문장에서 같은 물체로 볼 다른 이름들)
_NOUNS = (
    (r"(빨간\s*)?(꼬깔|콘|고깔|라바콘)|\b(red\s+)?(traffic\s+)?cone\b", "red cone", ("red cone", "traffic cone", "cone")),
    (r"상자|박스|\bbox\b|\bcardboard\b", "box", ("box", "cardboard box")),
    (r"주차된\s*차|자동차|승용차|차량|(?<![0-9일이두한])차(?!선|량|례|이\s*없)|\bcar\b|\bvehicle\b", "car", ("car", "parked car", "vehicle")),
    (r"의자|\bchair\b", "chair", ("chair",)),
    (r"사람|보행자|\bperson\b|\bman\b|\bwoman\b|\bpedestrian\b|\bhuman\b", "person", ("person", "standing person")),
    (r"인형|강아지|\bdoll\b|\btoy\b|\bdog\b|\bpuppy\b", "doll", ("doll", "toy dog")),
)
_GOTO_VERB = re.compile(r"(가|이동|앞|옆|찾아|향해|데려|\bgo\b|\bdrive\b|\bhead\b|\btake\b|\bfind\b|\bmove\b|"
                        r"\bpull\s+up\b|\bstop\s+(in\s+front|next|beside|at|by)\b|\bto\s+the\b|\btoward)", re.I)
_UNKNOWN_GOTO_EN = re.compile(r"^(?:go|drive|head|move)\s+(?:to|towards?)\s+(.+?)[.!]*$", re.I)
_UNKNOWN_GOTO_KO = re.compile(r"^(.+?)(?:쪽으로|으로|로)\s*(?:가|이동해|향해)(?:\s*줘|주세요|세요)?[.!]*$")
_GREEN_ROBOT = re.compile(r"^(?:초록색|초록|녹색)\s*로봇$")
_COLOR_OBJECT = re.compile(r"^(빨간색|빨간|붉은색|붉은|파란색|파란|노란색|노란|초록색|초록|녹색|흰색|하얀|검은색|검은)\s*(?:물체|물건)$")
_COLORS = {"빨간": "red", "붉은": "red", "파란": "blue", "노란": "yellow",
           "초록": "green", "녹": "green", "흰": "white", "하얀": "white", "검은": "black"}
_QUESTION = re.compile(r"(\?|뭐야|뭔가|무엇|왜|어떻게|어때|언제|누구|알려|설명|\bwhat\b|\bwhy\b|\bhow\b|\bwho\b|\bexplain\b)", re.I)


def find_noun(text):
    for pat, noun, _ in _NOUNS:
        if re.search(pat, text, re.I):
            return noun
    return None


def parse(text):
    """→ Intent 또는 None (동작 말이 아님 → 대화 모델에게)."""
    t = " ".join((text or "").split())
    if not t:
        return None
    if _ESTOP.search(t):
        return Intent("estop")
    noun = find_noun(t)
    if noun and _GOTO_VERB.search(t) and not _QUESTION.search(t):
        return Intent("goto", noun=noun)
    if _STOP.search(t) and not _QUESTION.search(t) and not (noun and _GOTO_VERB.search(t)):
        return Intent("stop")
    speed = "slow" if _SLOW.search(t) else "fast" if _FAST.search(t) else "normal" if _NORMAL.search(t) else None
    lane = 1 if _LANE1.search(t) else 2 if _LANE2.search(t) else None
    if _CHANGE.search(t):
        return Intent("change", lane=lane, speed=speed)
    if _QUESTION.search(t):
        return None
    if not (lane or speed):
        target = _UNKNOWN_GOTO_EN.fullmatch(t) or _UNKNOWN_GOTO_KO.fullmatch(t)
        if target:
            noun = target[1].strip().casefold().removeprefix("the ")
            if _GREEN_ROBOT.fullmatch(noun):
                noun = "green robot"
            elif color := _COLOR_OBJECT.fullmatch(noun):
                noun = f"{_COLORS[color[1].removesuffix('색')]} object"
            return Intent("goto", noun=noun)
    if lane or speed or _DRIVE.search(t):
        return Intent("drive", lane=lane, speed=speed)
    return None


# ---------------------------------------------------------------- 학습한 문장 읽기
_S_LANE1 = re.compile(r"\b(lane\s*(1|one)|first\s+lane|inner\s+lane|left\s+lane)\b", re.I)
_S_LANE2 = re.compile(r"\b(lane\s*(2|two)|second\s+lane|outer\s+lane|right(-hand)?\s+lane)\b", re.I)
_S_SLOW = re.compile(r"\bslow(ly)?\b", re.I)
_S_FAST = re.compile(r"\b(fast|quick(ly)?)\b", re.I)
_S_STOP = re.compile(r"^\s*(stop|halt)\b[.!]?\s*$", re.I)
_S_GOTO = re.compile(r"^\s*(go|drive)\s+to\b", re.I)


def sentence_lane(s):
    return 1 if _S_LANE1.search(s) else 2 if _S_LANE2.search(s) else None


def sentence_speed(s):
    return "slow" if _S_SLOW.search(s) else "fast" if _S_FAST.search(s) else "normal"


def sentence_noun(s):
    low = s.lower()
    for _, noun, names in _NOUNS:
        if any(re.search(rf"\b{re.escape(n)}\b", low) for n in names):
            return noun
    return None


def kinds(sentences):
    """학습 문장 → {'lane': [...], 'goto': {noun: [...]}, 'stop': [...]} (주어진 순서 유지 = 먼저 온 것이 우선)."""
    out = {"lane": [], "goto": {}, "stop": []}
    for s in sentences:
        if _S_STOP.match(s):
            out["stop"].append(s)
        else:
            noun = sentence_noun(s)
            if not noun and (match := _UNKNOWN_GOTO_EN.fullmatch(s.strip())):
                noun = match[1].casefold().removeprefix("the ")
            if noun:
                out["goto"].setdefault(noun, []).append(s)
            elif not _S_GOTO.match(s):
                out["lane"].append(s)
    return out


_NOUN_KO = {"box": "상자", "car": "차", "chair": "의자", "person": "사람", "red cone": "빨간 꼬깔", "doll": "인형", "green robot": "초록색 로봇",
            **{f"{en} object": f"{ko} 물체" for en, ko in (
                ("red", "빨간색"), ("blue", "파란색"), ("yellow", "노란색"),
                ("green", "초록색"), ("white", "흰색"), ("black", "검은색"))}}


def _ro(word):
    """조사 (으)로: 받침 없거나 ㄹ 받침이면 '로', 아니면 '으로'."""
    last = word[-1] if word else ""
    if "가" <= last <= "힣":
        jong = (ord(last) - 0xAC00) % 28
        return word + ("로" if jong in (0, 8) else "으로")
    return word + "(으)로"


def describe(intent, ko):
    """동작을 사람 말로 (대화 답에 씀)."""
    sp = {"slow": ("천천히", "slowly"), "fast": ("빠르게", "fast"), "normal": ("보통 속도로", "at normal speed")}
    if intent.act == "goto":
        return f"{_ro(_NOUN_KO.get(intent.noun, intent.noun))} 이동" if ko else f"go to the {intent.noun}"
    lane = f"{intent.lane}차선" if ko else f"lane {intent.lane}"
    s = sp.get(intent.speed or "", ("", ""))[0 if ko else 1]
    if intent.act == "change":
        return f"{_ro(lane)} 차선 변경" if ko else f"change to {lane}"
    return " ".join(x for x in ((f"{lane} 주행" if ko else f"drive in {lane}"), s) if x) if intent.lane else \
        (" ".join(x for x in (("주행" if ko else "drive"), s) if x))


def pick(intent, sentences, current=None, requested=""):
    """동작 → (학습한 문장 하나, 이유). 학습한 문장 중에 맞는 것이 없으면 (None, 이유)."""
    k = kinds(sentences)
    if intent.act == "stop":                     # 학습한 정지 문장이 있으면 모델이 서게, 없으면 GUI 가 바로 세운다
        return (k["stop"][0], "") if k["stop"] else (None, "no_stop")
    if intent.act == "goto":
        cands = k["goto"].get(intent.noun, [])
        if not cands:
            return None, "no_noun"
        exact = requested.strip().casefold().rstrip(".!")
        for sentence in cands:
            if sentence.strip().casefold().rstrip(".!") == exact:
                return sentence, ""
        go = [s for s in cands if _S_GOTO.match(s)]
        return (go or cands)[0], ""
    lanes = k["lane"]
    if not lanes:
        return None, "no_lane"
    cur_lane = sentence_lane(current) if current else None
    cur_speed = sentence_speed(current) if current and sentence_lane(current) else None
    lane = intent.lane
    if intent.act == "change" and lane is None:
        lane = {1: 2, 2: 1}.get(cur_lane, 1)
    if lane is None:
        lane = cur_lane or (2 if any(sentence_lane(s) == 2 for s in lanes) else None)
    speed = intent.speed or cur_speed or "normal"
    pool = [s for s in lanes if lane is None or sentence_lane(s) == lane]
    if not pool:
        return None, "no_lane_n"
    best = [s for s in pool if sentence_speed(s) == speed]
    if intent.speed and not best:
        return None, "no_speed"
    return (best or pool)[0], ""


def resolved(intent, sentence):
    """고른 문장에서 실제 차선 · 속도를 읽어 답에 쓸 Intent (예: '주행 시작' → 2차선 보통)."""
    if intent.act in ("drive", "change") and sentence:
        return Intent(intent.act, lane=sentence_lane(sentence), speed=intent.speed and sentence_speed(sentence))
    return intent


NOT_TRAINED = {
    "no_noun": ("이 모델이 배운 문장에 그 물체 이름이 없습니다. 차는 그대로입니다.",
                "The model was not trained on that object name. The car stays as it is."),
    "no_lane": ("이 모델은 차선 주행 문장을 배우지 않았습니다. 차는 그대로입니다.",
                "The model was not trained on lane-driving sentences. The car stays as it is."),
    "no_lane_n": ("이 모델은 그 차선의 문장을 배우지 않았습니다. 차는 그대로입니다.",
                  "The model was not trained on that lane. The car stays as it is."),
    "no_speed": ("이 모델은 그 속도의 문장을 배우지 않았습니다. 차는 그대로입니다.",
                 "The model was not trained on that speed. The car stays as it is."),
}

HELP = ("차를 움직이려면 이렇게 말해 보세요: 주행 시작 · 2차선으로 · 천천히 · 차선 바꿔 · 상자로 가 · 정지",
        "To move the car, try: start driving · lane 2 · slowly · change lanes · go to the box · stop")
