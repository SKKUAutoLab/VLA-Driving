"""GUI 한국어 ↔ 영어 전환 (11-18 사용자: 한영 토글로 GUI 전체를 원하는 언어로).

코드의 화면 글은 한국어로 쓰고, 영어일 때만 바꿔 보여 준다.
  - install(): QLabel · 버튼 · 입력칸 안내 · 툴팁 · 창 제목의 setText 류를 감싸, 원래 한국어를 위젯에 적어 두고 지금 언어로 보여 준다.
  - apply(root): 생성자에서 넣은 글까지 포함해 모든 위젯을 지금 언어로 다시 칠한다 (토글할 때).
  - tr(text): 그려서 쓰는 글 (카메라 위 안내 등) 과 대화 답에 직접 쓴다.
번역은 ① 통째로 같은 글 ② '{}' 가 든 꼴 (숫자 · 이름은 그대로, 안의 글도 다시 번역) ③ ' · ' 로 나눈 조각별 순서. 없으면 한국어 그대로.
"""
import functools
import os
import re

LANG = os.environ.get("COURSE_UI_LANG", "ko")          # ko | en
_KO = "_i18n_ko"

EN = {
    "글자 크기": "Font size", "전체 GUI 글자 크기 줄이기": "Decrease GUI text size",
    "전체 GUI 글자 크기 키우기": "Increase GUI text size",
    "글자 크기 빠른 변경: 100% → 150% → 200% → 100%": "Cycle text size: 100% → 150% → 200% → 100%",
    # ---- 공통 창 (studio_base · collect_studio)
    "01  Simulation": "01  Simulation",
    "02  전방 카메라": "02  Front camera", "02  차량 카메라": "02  Vehicle cameras",
    "왼쪽 = 전방 (모델 입력 그대로 · 클릭하면 수동주행) · 오른쪽 = 탑뷰 (화면용)": "Left = front (exactly the model input · click for manual driving) · Right = top view (display only)",
    "탑뷰 · 모델 입력 아님": "Top view · not a model input", "모델이 보는 영상 그대로": "Exactly what the model sees",
    "● 연결 대기": "● Waiting for connection", "● 카메라 · 오도메트리 연결됨": "● Camera · odometry connected",
    "● 카메라 연결됨": "● Camera connected", "실차": "Real vehicle", "조향 + = 오른쪽 · PWM 은 모터 세기": "Steer + = right · PWM = motor power",
    "● 실차 노드 대기": "● Waiting for vehicle node", "● 실차 노드 없음": "● No vehicle node", "● 시리얼 안 됨 · {}": "● Serial not connected · {}",
    "● 차 이상 · {}": "● Vehicle fault · {}", "● 연결됨 · {}": "● Connected · {}", "수동 속도 (W)": "Manual speed (W)",
    "● 신호 없음: ": "● No signal: ", "카메라": "camera", "오도메트리": "odometry",
    "차량 속도": "Vehicle speed", "목표 속도": "Target speed", "운전": "Driver", "안전": "Safety",
    "카메라 신호 대기 중": "Waiting for camera signal", "출발  [Space]": "Start  [Space]",
    "목표물로 가기 모드  [G]": "Go-to-target mode  [G]", "차선": "Lane", "{}차선  [{}]": "Lane {}  [{}]",
    "속도": "Speed", "도착 · 서기": "Arrived · stop", "정지": "Stop",
    "클릭하면 수동주행: W/S 가속·감속, A/D 조향, Space 정지\nR 녹화 시작 · Enter 저장 · Backspace 폐기\n다른 곳을 클릭하거나 Esc 를 누르면 수동주행이 꺼집니다.":
        "Click for manual driving: W/S accelerate/brake, A/D steer, Space stop\nR start recording · Enter save · Backspace discard\nClick elsewhere or press Esc to leave manual driving.",
    "수동주행 · W/S 가감속 · A/D 조향 · Space 정지 · Esc = 해제": "Manual · W/S speed · A/D steer · Space stop · Esc = release",
    "차선 지도 없음 · config/track_lanes.json 확인": "No lane map · check config/track_lanes.json",
    "지도를 클릭해 놓기 · {} · Esc 취소": "Click the map to place · {} · Esc cancel",
    "Gazebo 연결을 준비하고 있습니다…": "Preparing Gazebo connection…", "3D 뷰 다시 연결": "Reconnect 3D view",
    "Gazebo 3D 뷰 연결 중…\n시뮬레이터가 준비되면 화면이 표시됩니다.": "Connecting Gazebo 3D view…\nThe view appears when the simulator is ready.",
    "Gazebo 뷰 연결이 종료되었습니다.\n로그: {}": "Gazebo view connection ended.\nLog: {}",
    "3D 뷰를 시작하지 못했습니다.\n{}": "Could not start the 3D view.\n{}", "3D 창 연결 실패: {}": "3D window connection failed: {}",
    "3D 창 연결이 끊겼습니다: {}": "3D window disconnected: {}", "3D 뷰 연결 시간이 초과되었습니다.\n로그: {}": "3D view connection timed out.\nLog: {}",
    "3D 통합 뷰는 X11/XWayland가 필요합니다.\nQT_QPA_PLATFORM=xcb로 실행해 주세요.": "The embedded 3D view needs X11/XWayland.\nRun with QT_QPA_PLATFORM=xcb.",
    # 물체 이름
    "빨간 꼬깔": "red cone", "파란 꼬깔": "blue cone", "상자": "box", "드럼통": "drum", "의자": "chair", "소화전": "hydrant",
    "쓰레기통": "trash can", "공룡": "dinosaur", "로봇": "robot", "사람": "person", "강아지 인형": "toy dog", "말": "horse",
    "노란 꼬깔": "yellow cone", "흰 꼬깔": "white cone", "바리케이드": "barricade", "주차된 차": "parked car", "서 있는 사람": "standing person",
    "이전 물체": "previous object", "기본": "default",
    "VLA Studio · 데이터 수집": "VLA Studio · Data collection", "녹화": "Recording",
    "전방 카메라 · 클릭하면 수동주행": "Front camera · click for manual driving",
    "마지막 물체 {} · {} {}° · {} m": "Last object {} · {} {}° · {} m",
    "03  BEV · 지도": "03  BEV · Map", "휠 확대 · 드래그 이동 · 물체 클릭 = 선택, 드래그 = 이동, Delete = 제거":
        "Wheel = zoom · drag = pan · click object = select, drag = move, Delete = remove",
    "차량 중심": "Follow car", "전체 지도": "Whole map", "지도 회전": "Rotate map",
    "모델 입력 그대로 · 클릭하면 수동주행": "Exactly the model input · click for manual driving",
    "전방 카메라를 클릭하면 수동주행 · 문장을 고르고 R 로 녹화": "Click the front camera for manual driving · pick a sentence and press R to record",
    "■ 정지": "■ Stop", "물체": "Objects", "[지도에 추가] → 지도 클릭. 잔디 위에도 놓을 수 있습니다.": "[Add to map] → click the map. Objects can go on the grass too.",
    "지도에 추가": "Add to map", "선택 제거": "Remove selected", "전부 치우기": "Clear all", "앞 잔디에 무작위": "Random on grass ahead",
    "2차선 바깥 잔디, 차 앞 12~25 m 에 학습용 물체 하나를 놓습니다 (5종을 고르게 돌림).":
        "Places one training object on the grass outside lane 2, 12–25 m ahead (cycles the 5 kinds).",
    "물체 없음": "No objects", "물체 {}개": "{} objects", "물체 {}개 · ": "{} objects · ", "제거 · {}": "Remove · {}",
    "{} (학습용)": "{} (training)", "{} (시험용)": "{} (test)", "{} (물체 앞 서기)": "{} (stop in front)",
    "실제 차량: 물체는 트랙에 직접 놓습니다.": "Real vehicle: place objects on the track by hand.",
    "시점": "View", "시뮬레이션": "Simulation", "전체 탑뷰": "Top view", "차량 추적": "Follow car", "일시정지": "Pause", "재개": "Resume",
    "출발 위치": "Start position", "{}차선 출발선": "Lane {} start line",
    "{}차선 출발선으로 이동 ": "Moved to lane {} start line ", "완료": "done", "실패 (gz 서비스 응답 없음)": "failed (no gz service reply)",
    " — 실패 (gz 서비스 응답 없음)": " — failed (no gz service reply)",
    "물체 추가: {} ({})": "Object added: {} ({})", "물체 이동: {}": "Object moved: {}", "물체 제거: {}": "Object removed: {}",
    "물체를 모두 치웠습니다": "All objects cleared", "남은 물체: {}": "Objects left: {}",
    "시뮬에 남아 있던 물체 {}개를 지도에 불러왔습니다": "Loaded {} objects left in the simulator onto the map",
    "차량 위치(/ego_pose)를 아직 못 받았습니다": "Vehicle pose (/ego_pose) not received yet",
    "앞쪽 잔디가 좁아 자리를 못 찾았습니다 — 조금 더 가서 다시": "Not enough grass ahead — drive a bit further and try again",
    "  ← 지금 정지 (화면 끝)": "  ← stopped now (end of view)", "  ← 화면 밖 (늦음)": "  ← off screen (late)",
    "수동주행 중 · 다른 곳을 클릭하거나 Esc 로 해제": "Manual driving · click elsewhere or press Esc to release",
    "수동주행 해제 · 정지": "Manual driving off · stopped",
    "수동주행 · 속도 {} · {} · W/S 가감속 · Space 정지 · A/D 조향 · R 녹화 · Enter 저장 · ⌫ 폐기 · Esc 해제":
        "Manual · speed {} · {} · W/S speed · Space stop · A/D steer · R record · Enter save · ⌫ discard · Esc release",
    "왼쪽": "left", "오른쪽": "right", "직진": "straight", "정면": "ahead",
    # 수집 카드 (수집 GUI)
    "학습 녹화": "Training recording", "녹화되는 모든 스텝에 지금 문장이 붙습니다. 녹화 중에 문장을 바꿔도 됩니다.":
        "Every recorded step gets the current sentence. You may change it while recording.",
    "녹화할 때마다 이 묶음의 [학습] 표현 중 하나를 무작위로": "Pick a random [train] phrasing from this group for each recording",
    "학습 문장 (영어 권장: SmolVLA 언어 모델이 영어)": "Training sentence (English recommended: SmolVLA's language model is English)",
    "문장 적용": "Apply sentence", "문장 묶음": "Sentence group", "표현": "Phrasing", "폴더 이름": "Folder name",
    "선택 · 예: lane2, goto  →  data/episodes/날짜_시간_이름": "Optional · e.g. lane2, goto  →  data/episodes/date_time_name",
    "저장 폴더 이름 뒤에 붙습니다. 비우면 날짜_시간 만 씁니다.": "Appended to the save folder name. Empty = date_time only.",
    "● 녹화 시작  R": "● Start recording  R", "저장  Enter": "Save  Enter", "폐기  ⌫": "Discard  ⌫",
    "기록기 연결 대기": "Waiting for recorder", "[학습] {}": "[train] {}", "[시험] {}": "[test] {}",
    "⚠ “{}” 는 [시험] 표현입니다 — 녹화에 쓰면 나중에 시험용으로 못 씁니다": "⚠ “{}” is a [test] phrasing — recording with it spoils it for testing",
    "문장: “{}” — 지금부터 녹화되는 스텝에 붙습니다": "Sentence: “{}” — attached to steps recorded from now",
    "녹화 시작 · 물체 {}개 · 문장 “{}”": "Recording · {} objects · sentence “{}”",
    "● {}초": "● {} s", "기록기(recorder) 없음 — collect 런치를 확인하세요": "No recorder — check the collect launch",
    "● 녹화 중  {}초 · {}스텝 · 건너뜀 {}": "● Recording  {} s · {} steps · skipped {}", "시작 실패: {}": "Start failed: {}",
    "저장됨: {}스텝 → {}": "Saved: {} steps → {}", "폐기했습니다": "Discarded",
    "대기 중 — 전방 카메라 클릭 후 R, 또는 [녹화 시작]": "Idle — click the front camera then R, or [Start recording]",
    "차선변경 수집": "Lane-change collection", "▶ 차선변경 수집 시작": "▶ Start lane-change collection",
    "자동 수집": "Auto collection", "VLA": "VLA",
    "오라클 수집 (시뮬)": "Oracle collection (sim)", "▶ 오라클 수집 시작": "▶ Start oracle collection", "■ 중단 (녹화 폐기)": "■ Abort (discard)",
    "대기": "Idle", "2차선 바퀴": "Lane 2 lap", "목표물": "Target", "정지 바퀴": "Stop lap", "1차선 바퀴": "Lane 1 lap", "차선변경 바퀴": "Lane change lap",
    "2차선 한 바퀴": "one lap in lane 2", "1차선 한 바퀴": "one lap in lane 1", "{}/{} · {} · 저장 {}": "{}/{} · {} · saved {}",
    "중단했습니다": "Aborted", "끝: 에피소드 {}개 저장": "Done: {} episodes saved", "장면 놓기 실패 — 중단": "Scene placement failed — aborted",
    "물체 치우기가 끝나지 않습니다 — 중단": "Objects not cleared — aborted", "물체마다 {} 개 다 모음 — 끝": "Collected {} per object — done",
    "기록기가 녹화를 시작하지 않았습니다 — 중단": "Recorder did not start — aborted",
    "수집 현황": "Collection summary", "저장된 에피소드 전체 · 문장별 프레임 수": "All saved episodes · frames per sentence",
    "새로 고침": "Refresh", "<b>에피소드 {}개 · {}분</b><br>": "<b>{} episodes · {} min</b><br>",
    "<br>실제 출발 {} · 실제 정지 {}<br>": "<br>real starts {} · real stops {}<br>",
    # ---- 주행 테스트 GUI (drive_studio)
    "VLA Studio · 주행 테스트": "VLA Studio · Driving test", "정책 지연": "Policy latency",
    "04  학습한 문장 (확인용)": "04  Trained sentences (reference)",
    "모델이 배운 문장입니다. 여기서는 차를 움직이지 않습니다 — 동작은 아래 대화에서 한국어 · 영어로 말하면 됩니다.":
        "Sentences the model was trained on. This list does not move the car — give commands in the chat below, in Korean or English.",
    "학습 문장 출처: {}": "Sentence source: {}", "모델 폴더의 trained_sentences.json": "trained_sentences.json in the model folder",
    "실행 설정의 시험 문장 (모델 폴더에 학습 문장 목록 없음)": "test sentences from the launch settings (no trained-sentence list in the model folder)",
    "지금 모델에 넣는 문장: “{}”": "Sentence now given to the model: “{}”", "지금 모델에 넣는 문장: 없음 (정지 · 수동)": "Sentence now given to the model: none (stopped · manual)",
    "05  대화": "05  Chat",
    "주행 · 정지 · 차선 변경 · 물체로 가기를 말로 시킵니다 (한국어 · 영어). 학습하지 않은 표현도 동작을 골라 그 동작의 학습 문장을 모델에 넣습니다. 질문에는 글 모델이 답합니다.":
        "Command driving, stopping, lane changes and going to objects in words (Korean or English). Untrained phrasings are mapped to an action, and that action's trained sentence goes to the model. Questions are answered by the text model.",
    "예: 주행 시작 · 2차선으로 · 차선 바꿔 · 상자로 가 · 정지 · VLA 가 뭐야?": "e.g. start driving · lane 2 · change lanes · go to the box · stop · what is a VLA?",
    "전송 ↗": "Send ↗", "SmolVLA 모델 로드 대기": "Waiting for SmolVLA model", "움직이는 차": "Moving car",
    "물체 칸에서 '움직이는 차' 를 골라 지도에 추가 · 지우기는 지도에서 선택 → 선택 제거. 학생 차는 카메라로만 봅니다. 아래에서 '앞차' 를 고르고 전방 카메라를 클릭하면 W/A/S/D 로 조종합니다 (키를 떼면 멈춤). [출발] = 다시 차선 따라가기.":
        "Pick 'Moving car' in Objects and add it to the map · to delete, select it on the map → Remove selected. The student car sees it only through the camera. Choose 'Lead car' below and click the front camera to drive it with W/A/S/D (stops when keys are released). [Start] = follow the lane again.",
    "움직이는 차 없음": "No moving car", "움직이는 차 {}": "Moving car {}", "움직이는 차 추가: {}차선 ({})": "Moving car added: lane {} ({})",
    "움직이는 차 이동: {}차선": "Moving car moved: lane {}", "움직이는 차 (차선 따라 주행)": "Moving car (follows lane)",
    "출발": "Start", "차선 변경": "Change lane", "카메라 클릭 = 조종할 차": "Camera click = car to drive", "내 차": "My car", "앞차": "Lead car",
    "먼저 물체 칸에서 '움직이는 차' 를 지도에 추가하세요": "First add a 'Moving car' to the map from Objects",
    "{}번 {}차선 {}": "#{} lane {} {}", "수동": "manual", "주행": "driving",
    "앞차 조종 · W 가속 · S 감속 · A/D 조향 · Space 정지 · Esc = 해제 (내 차는 그대로)": "Driving lead car · W accel · S brake · A/D steer · Space stop · Esc = release (my car unchanged)",
    "앞차 조종 중 · 내 차는 그대로 · 다른 곳을 클릭하거나 Esc 로 해제": "Driving lead car · my car unchanged · click elsewhere or Esc to release",
    "앞차 조종 해제 · 앞차는 감속해 멈춥니다": "Lead car released · it slows to a stop",
    "움직이는 차가 없어 내 차를 수동으로 조종합니다. 앞차를 조종하려면 물체 칸에서 '움직이는 차' 를 먼저 놓으세요.":
        "No moving car, so you are driving your own car manually. To drive a lead car, place a 'Moving car' from Objects first.",
    "수동주행으로 바꿈 (전방 카메라 클릭)": "Switched to manual driving (front camera click)", "비상 정지": "Emergency stop",
    "답을 쓰는 중…": "Writing a reply…", "VLA 판독 중…": "Reading VLA probe…", "정지했습니다.": "Stopped.",
    "{}차선 출발선으로 위치 초기화 (정지 · 수동)": "Reset to lane {} start line (stopped · manual)",
    "시작 정리: 물체 {}개 지움 · 2차선 출발선 {}": "Startup cleanup: removed {} objects · lane 2 start line {}", "실패": "failed",
    "정책 노드 없음 — ./gui/vla_studio.sh 로 띄웠는지 확인": "No policy node — check it was started with ./gui/vla_studio.sh",
    "SmolVLA 추론 오류: {}": "SmolVLA inference error: {}", "SmolVLA (로컬 GPU) · {} · 행동 남은 수 {} · 빈 구간 {}": "SmolVLA (local GPU) · {} · queued actions {} · underruns {}",
    "VLA 주행": "VLA driving", "대화 모델 답을 받지 못했습니다 (서버 연결 확인). 주행에는 영향이 없습니다.":
        "No reply from the chat model (check the server connection). Driving is not affected.",
    "VLA 판독 값을 받지 못했습니다. 현재 모델에 판독기가 설정되어 있지 않습니다.":
        "No VLA probe reading. No probe is configured for this model.",
    "대화로 주행 · 정지 · 차선 변경 · 물체로 가기 (한국어 · 영어) · 전방 카메라 클릭 = 수동주행 · Esc = 비상 정지":
        "Chat drives, stops, changes lanes and goes to objects (Korean · English) · front camera click = manual · Esc = emergency stop",
    "알림": "Notice", "한국어": "한국어", "English": "English",
    "화면 언어 전환 (한국어 ↔ English)": "Switch screen language (한국어 ↔ English)",
    "{} · 온라인 실습 · 1 · 2차선 주행과 차선변경": "{} · Online practice · lane 1 · 2 driving and lane change",
    "{} · 오프라인 실습 · 2차선 주행과 물체 이동": "{} · Offline practice · lane 2 driving and going to objects",
    "정책 문장: “{}”": "Policy sentence: “{}”",
    # 11-24 짧게 줄인 설명
    "휠 = 확대 · 물체 끌기 = 이동 · Delete = 제거": "Wheel = zoom · drag object = move · Delete = remove",
    "전방 = 모델 입력 · 클릭 = 수동주행": "Front = model input · click = manual",
    "04  대화": "04  Chat", "글자": "Text", "가−": "A−", "가+": "A+", "탑뷰": "Top view", "전방": "Front",
    "[지도에 추가] → 지도 클릭": "[Add to map] → click the map",
    "녹화에 지금 문장이 붙습니다": "The current sentence is attached to the recording",
    "[학습] 표현 무작위": "Random [train] phrasing",
    "끄면 고른 표현만 씀 · [시험] 표현은 제외": "Off = only the chosen phrasing · [test] phrasings excluded",
    "학습 문장 (영어 권장)": "Training sentence (English recommended)",
    "폴더 이름 (선택)": "Folder name (optional)",
    "날짜_시간 뒤에 붙음": "Appended after date_time",
    "차 앞 잔디에 물체 하나": "One object on the grass ahead",
    "바퀴 수만 정하면 운전 · 녹화 자동": "Set the laps · drives and records by itself",
    "차선 따라 운전 · 녹화는 R · W/A/S/D = 수동": "Follows the lane · R to record · W/A/S/D = manual",
    "카메라 클릭 = 수동주행 · R = 녹화": "Click camera = manual · R = record",
    "앞 잔디에 자리 없음 · 조금 더 가서 다시": "No room on the grass ahead · drive on and retry",
    "대화로 조작 · 카메라 클릭 = 수동 · Esc = 비상 정지": "Control by chat · click camera = manual · Esc = emergency stop",
    "확인용 · 동작은 대화에서": "For reference · act via chat",
    "말로 시키기 (한국어 · 영어)": "Tell it what to do (Korean · English)",
    "예: 주행 시작 · 차선 바꿔 · 정지": "e.g. start driving · change lane · stop",
    "'앞차' 고르고 카메라 클릭 = W/A/S/D 조종": "Pick 'lead car', click camera = W/A/S/D control",
    "앞차 조종 · W/S/A/D · Esc 해제": "Lead car · W/S/A/D · Esc to release",
    "움직이는 차가 없어 내 차를 수동 조종합니다": "No moving car · driving my car manually",
    "⚠ “{}” 는 [시험] 표현": "⚠ “{}” is a [test] phrasing",
    "문장: “{}”": "Sentence: “{}”",
    "● 신호 없음: {}": "● No signal: {}", "물체 {}개 · {}": "{} objects · {}", "{}차선 출발선으로 이동 {}": "Moved to lane {} start line: {}",
}

_PATTERNS = None


def _patterns():
    global _PATTERNS
    if _PATTERNS is None:
        _PATTERNS = []
        for ko, en in EN.items():
            if "{}" in ko:
                # 꼴에 ' · ' 가 없으면 빈칸이 ' · ' 를 넘어가지 못하게 (이어 붙인 여러 조각을 한 꼴로 잘못 읽지 않게)
                grp = "(.*?)" if " · " in ko else "((?:(?! · ).)*?)"
                rx = "^" + grp.join(re.escape(p) for p in ko.split("{}")) + "$"
                _PATTERNS.append((re.compile(rx, re.S), en, ko.count("{}")))
        _PATTERNS.sort(key=lambda p: -len(p[0].pattern))      # 긴(구체적인) 꼴 먼저
    return _PATTERNS


@functools.lru_cache(maxsize=4096)
def _tr_en(text, depth=0):
    if not text or not re.search(r"[가-힣]", text):
        return text
    if text in EN:
        return EN[text]
    stripped = text.strip()
    if stripped in EN and stripped != text:
        return text.replace(stripped, EN[stripped])
    if depth < 3:
        for rx, en, n in _patterns():
            m = rx.match(text)
            if m:
                out = en
                for g in m.groups():
                    out = out.replace("{}", _tr_en(g, depth + 1), 1)
                return out
        for sep in (" · ", ", ", "\n"):
            if sep in text:
                return sep.join(_tr_en(p, depth + 1) for p in text.split(sep))
    return text


def tr(text):
    return _tr_en(text) if LANG == "en" else text


def is_en():
    return LANG == "en"


# ---------------------------------------------------------------- 위젯 감싸기
_installed = False


def install():
    """Qt 위젯의 글 넣는 함수를 감싼다 (앱에서 한 번)."""
    global _installed
    if _installed:
        return
    _installed = True
    from PySide6.QtWidgets import QAbstractButton, QGroupBox, QLabel, QLineEdit, QWidget

    def wrap(cls, name, key):
        orig = getattr(cls, name)

        def f(self, text, *a):
            try:
                self.setProperty(key, text)
            except RuntimeError:
                pass
            return orig(self, tr(text) if isinstance(text, str) else text, *a)
        f._orig = orig
        setattr(cls, name, f)

    wrap(QLabel, "setText", _KO)
    wrap(QAbstractButton, "setText", _KO)
    wrap(QGroupBox, "setTitle", _KO)
    wrap(QLineEdit, "setPlaceholderText", _KO + "_ph")
    wrap(QWidget, "setToolTip", _KO + "_tip")
    wrap(QWidget, "setWindowTitle", _KO + "_title")
    # 그려서 쓰는 글 (카메라 위 안내 · 지도 글씨): 마지막 인자가 글이면 그릴 때마다 지금 언어로
    from PySide6.QtGui import QPainter
    draw = QPainter.drawText

    def draw_text(self, *a):
        if a and isinstance(a[-1], str):
            a = (*a[:-1], tr(a[-1]))
        return draw(self, *a)
    QPainter.drawText = draw_text
    # 고르기 칸 항목: 원문을 항목 자료에 적어 두고 지금 언어로 넣는다
    from PySide6.QtCore import Qt
    from PySide6.QtWidgets import QComboBox
    add = QComboBox.addItem

    def add_item(self, *a):
        if a and isinstance(a[0], str):
            out = add(self, tr(a[0]), *a[1:])
            self.setItemData(self.count() - 1, a[0], Qt.UserRole + 77)
            return out
        return add(self, *a)
    QComboBox.addItem = add_item
    QComboBox.addItems = lambda self, items: [add_item(self, t) for t in items] and None


def _orig(cls, name):
    f = getattr(cls, name)
    return getattr(f, "_orig", f)


def apply(root):
    """root 아래 모든 위젯을 지금 언어로. 처음 보는 위젯은 지금 글을 한국어 원문으로 적어 둔다."""
    from PySide6.QtCore import Qt
    from PySide6.QtWidgets import QAbstractButton, QComboBox, QGroupBox, QLabel, QLineEdit, QWidget
    ws = [root, *root.findChildren(QWidget)]
    for w in ws:
        for cls, getter, setter, key in ((QLabel, "text", "setText", _KO), (QAbstractButton, "text", "setText", _KO),
                                         (QGroupBox, "title", "setTitle", _KO),
                                         (QLineEdit, "placeholderText", "setPlaceholderText", _KO + "_ph")):
            if isinstance(w, cls):
                ko = w.property(key)
                if ko is None:
                    ko = getattr(w, getter)()
                    w.setProperty(key, ko)
                _orig(cls, setter)(w, tr(ko))
        tip = w.property(_KO + "_tip")
        if tip is None and w.toolTip():
            tip = w.toolTip()
            w.setProperty(_KO + "_tip", tip)
        if tip:
            _orig(QWidget, "setToolTip")(w, tr(tip))
        if w.isWindow():
            title = w.property(_KO + "_title")
            if title is None:
                title = w.windowTitle()
                w.setProperty(_KO + "_title", title)
            _orig(QWidget, "setWindowTitle")(w, tr(title))
        if isinstance(w, QComboBox):
            for i in range(w.count()):
                ko = w.itemData(i, Qt.UserRole + 77)
                if ko is None:
                    ko = w.itemText(i)
                    w.setItemData(i, ko, Qt.UserRole + 77)
                w.setItemText(i, tr(ko))
        w.update()


def source(widget):
    """위젯 글의 원문 (한국어). 화면 글을 읽어 다시 넣을 때 영어가 원문으로 굳지 않게."""
    ko = widget.property(_KO)
    return ko if isinstance(ko, str) else widget.text()


def set_lang(lang, root=None):
    global LANG
    LANG = "en" if lang == "en" else "ko"
    if root is not None:
        apply(root)
