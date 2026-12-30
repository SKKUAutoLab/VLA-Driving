"""트랙을 따라 움직이는 차 (10-16, 시뮬 전용 · 장면용).   python3 -m simulation_pkg.npc_car <이름> <차선>

학생 차가 아니라 장면에 놓는 '움직이는 물체'다. 차선 중심선(config/track_lanes.json)을 pure pursuit 로 따라간다
(수집 오라클 LaneOracle 과 같은 계산). 학생 차의 정책 입력에는 아무것도 넣지 않는다 — 학생 차는 이 차를
카메라로만 본다.

gz 만 쓴다 (ROS 없음, GUI 와 다른 프로세스 — gz.transport 가 GIL 을 잡아 GUI 를 멈추게 한 10-16 사고 때문).
    /model/<이름>/pose     (PosePublisher)  → 자세
    /model/<이름>/cmd_vel  (VelocityControl) ← 모델 좌표 속도 (프리우스 메시: 정면 = 모델 -y)
    /<이름>/command        (gz.msgs.StringMsg) ← "start [m/s]" · "stop" · "lane" (1↔2) · "lane 1|2" · "quit"
    $COURSE_VLA_LOG_DIR/<이름>.pose.json ← 지도 표시용 자세 (5 Hz, GUI 가 읽는다 — GUI 는 gz.transport 를 안 쓴다)
    $COURSE_VLA_LOG_DIR/<이름>.manual.json → 수동 조종 {"v": m/s, "turn": -1~1, "t": time.time()} (11-06, GUI 방향키).
        한 번 받으면 "start" 전까지 차선을 안 따라간다. 1 초 넘게 안 오면 v = 0 으로 본다 (GUI 가 죽어도 달려 나가지 않게)
"""
import math
import sys
import threading
import time

from common_pkg.commands import SIM_MAX_SPEED
from simulation_pkg.oracle import LaneOracle
from simulation_pkg.sim_tools import load_track_lanes

ENTITY = "npc_car"
DEFAULT_SPEED = 1.5          # m/s (오라클 수집 보통 속도와 같다)
ACCEL = 1.0                  # m/s² (출발 · 정지 모두)
LOOKAHEAD_M = 4.0
MAX_W = 0.8
HZ = 20.0
MANUAL_STALE_S = 1.0
MANUAL_RADIUS_M = 3.0        # 수동 조향: 이 회전 반경까지 (제자리에서는 안 돈다)


class NpcDriver:
    def __init__(self, lane=2):
        lanes = load_track_lanes()
        if lanes is None:
            raise RuntimeError("track_lanes.json 을 찾지 못했습니다")
        self.lanes = {1: LaneOracle(lanes["lane1"]), 2: LaneOracle(lanes["lane2"])}
        self.lane = lane
        self.target = 0.0
        self.v = 0.0
        self.pose = None
        self.running = True
        self.manual = None           # (목표 속도, 조향 -1 | 0 | 1) · None = 차선 따라가기
        self.lock = threading.Lock()

    def on_command(self, text):
        words = text.strip().split()
        if not words:
            return
        with self.lock:
            if words[0] == "start":
                speed = float(words[1]) if len(words) > 1 else DEFAULT_SPEED
                self.target = min(SIM_MAX_SPEED, max(0.0, speed))
                self.manual = None
            elif words[0] == "stop":
                self.target = 0.0
                self.manual = (0.0, 0) if self.manual is not None else None
            elif words[0] == "lane":
                self.lane = int(words[1]) if len(words) > 1 else (1 if self.lane == 2 else 2)
            elif words[0] == "quit":
                self.running = False
        print(f"[npc_car] {text} → 차선 {self.lane}, 목표 속도 {self.target:.1f} m/s", flush=True)

    def on_manual(self, info, now_wall):
        """수동 조종 파일 내용 (없으면 None) → self.manual."""
        with self.lock:
            if info is not None and now_wall - info["t"] <= MANUAL_STALE_S:
                speed = max(-SIM_MAX_SPEED, min(SIM_MAX_SPEED, float(info["v"])))
                self.manual = (speed, max(-1.0, min(1.0, float(info["turn"]))))
                self.target = 0.0
            elif self.manual is not None:
                self.manual = (0.0, 0)

    def step(self, dt):
        """→ (전진 속도, 각속도)."""
        with self.lock:
            target, lane, pose, manual = self.target, self.lane, self.pose, self.manual
        if manual is not None:
            dv = manual[0] - self.v
            self.v += max(-ACCEL * dt, min(ACCEL * dt, dv))
            return self.v, math.copysign(min(MAX_W, abs(self.v) / MANUAL_RADIUS_M), self.v) * manual[1]
        dv = target - self.v
        self.v += max(-ACCEL * dt, min(ACCEL * dt, dv))
        if pose is None or self.v < 0.02:
            return max(self.v, 0.0), 0.0
        x, y, yaw = pose
        heading = yaw - math.pi / 2
        o = self.lanes[lane]
        n = len(o.pts)
        i0 = min(range(n), key=lambda i: (o.pts[i][0] - x) ** 2 + (o.pts[i][1] - y) ** 2)
        step = 1 if o.tan[i0][0] * math.cos(heading) + o.tan[i0][1] * math.sin(heading) >= 0 else -1
        tx, ty = o.pts[o._ahead(i0, step, LOOKAHEAD_M)]
        alpha = math.atan2(ty - y, tx - x) - heading
        alpha = (alpha + math.pi) % (2 * math.pi) - math.pi
        w = max(-MAX_W, min(MAX_W, 2.0 * self.v * math.sin(alpha) / LOOKAHEAD_M))
        return self.v, w


def main():
    from gz.msgs10.pose_pb2 import Pose
    from gz.msgs10.stringmsg_pb2 import StringMsg
    from gz.msgs10.twist_pb2 import Twist
    from gz.transport13 import Node

    import json
    import os
    entity = sys.argv[1] if len(sys.argv) > 1 else ENTITY
    lane = int(sys.argv[2]) if len(sys.argv) > 2 else 2
    cmd_topic = f"/{entity}/command"
    pose_file = os.path.join(os.environ.get("COURSE_VLA_LOG_DIR", "/tmp"), f"{entity}.pose.json")
    manual_file = os.path.join(os.environ.get("COURSE_VLA_LOG_DIR", "/tmp"), f"{entity}.manual.json")
    try:
        os.remove(manual_file)         # 지난번 것을 수동 명령으로 읽지 않게
    except OSError:
        pass
    d = NpcDriver(lane)
    import signal
    signal.signal(signal.SIGTERM, lambda *_: setattr(d, "running", False))   # GUI 가 지울 때: 멈추고 자세 파일을 지운다
    node = Node()

    def on_pose(msg):
        q = msg.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with d.lock:
            d.pose = (msg.position.x, msg.position.y, yaw)
            d.pose_t = time.monotonic()

    node.subscribe(Pose, f"/model/{entity}/pose", on_pose)
    node.subscribe(StringMsg, cmd_topic, lambda m: d.on_command(m.data))
    pub = node.advertise(f"/model/{entity}/cmd_vel", Twist)
    print(f"[npc_car] {entity} 대기 (차선 {lane}) — {cmd_topic}: start [m/s] · stop · lane [1|2] · quit", flush=True)
    last_file = 0.0
    start = last = time.monotonic()
    while d.running:
        time.sleep(1.0 / HZ)
        now = time.monotonic()
        with d.lock:
            age = now - getattr(d, "pose_t", start)
            if age > 1.0:
                d.pose = None              # 자세가 끊기면 조향하지 않는다
        if age > 10.0:                     # 차가 지워졌다 (GUI 종료 정리 등) → 끝낸다
            print("[npc_car] 자세가 10 s 동안 안 옴 — 종료", flush=True)
            break
        try:
            with open(manual_file) as f:
                d.on_manual(json.load(f), time.time())
        except (OSError, ValueError, KeyError):
            d.on_manual(None, time.time())
        v, w = d.step(now - last)
        last = now
        msg = Twist()
        msg.linear.y = -v                  # 정면 = 모델 -y
        msg.angular.z = w
        pub.publish(msg)
        if now - last_file >= 0.2:
            last_file = now
            with d.lock:
                info = {"pose": d.pose, "lane": d.lane, "v": round(d.v, 2), "target": d.target}
            try:
                tmp = pose_file + ".tmp"
                with open(tmp, "w") as f:
                    json.dump(info, f)
                os.replace(tmp, pose_file)
            except OSError:
                pass
    pub.publish(Twist())
    for path in (pose_file, manual_file):
        try:
            os.remove(path)
        except OSError:
            pass


if __name__ == "__main__":
    main()
