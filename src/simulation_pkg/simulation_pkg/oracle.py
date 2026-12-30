"""시뮬 전용 오라클 운전자 (2026-10-15): 수집 GUI 의 [오라클 수집]이 사람 대신 운전한다.

시뮬의 실제 차 위치(/ego_pose)로 2차선 중심선을 pure pursuit 로 따라간다. 모델 입력에는 위치가 들어가지 않는다 —
위치는 '정답 운전'을 만드는 데만 쓴다. 실제 트랙에는 이 정답이 없으므로 강좌 본 수집은 사람이 한다.

목표물 에피소드: 물체가 전방 카메라 오른쪽 끝(방위 STOP_BEARING_DEG)에 오면 선다 — 사람 수집 규칙과 같다.
"""

import math

from common_pkg import commands as C

LOOKAHEAD_M = 3.5
# 10-16 밤 lg1 (사용자: "최대속도로, 너무 느려"): 1.5 → 2.0 m/s (속도 단계 중 가장 빠른 fast), 굽이 1.1 → 1.5.
#   3 m/s 는 굽이에서 차선을 벗어날 위험이 있어 쓰지 않음. 물체 이동 오라클은 자체 속도(최대 1.5)라 무관.
SPEED = C.SPEED_TIERS["fast"]             # 2.0 m/s
CURVE_SPEED = 1.5                          # 급한 굽이에서는 조금 느리게 (사람처럼)
STOP_BEARING_DEG = 27.0                    # 카메라 반쪽 시야 약 31° 안쪽
MAX_W = 0.8                                # drive_logic.MAX_YAW_RATE 와 같은 한계


class LaneOracle:
    def __init__(self, pts):
        self.pts = pts
        n = len(pts)
        self.tan = []
        for i in range(n):
            a, b = pts[i - 1], pts[(i + 1) % n]
            L = math.hypot(b[0] - a[0], b[1] - a[1]) or 1e-6
            self.tan.append(((b[0] - a[0]) / L, (b[1] - a[1]) / L))

    def _ahead(self, i, step, dist):
        n = len(self.pts)
        d = 0.0
        while d < dist:
            j = (i + step) % n
            d += math.hypot(self.pts[j][0] - self.pts[i][0], self.pts[j][1] - self.pts[i][1])
            i = j
        return i

    def command(self, pose):
        """pose = (x, y, gz_yaw) → (목표 속도, 각속도). 프리우스 진행 방향 = yaw - 90°."""
        x, y, yaw = pose
        heading = yaw - math.pi / 2
        n = len(self.pts)
        i0 = min(range(n), key=lambda i: (self.pts[i][0] - x) ** 2 + (self.pts[i][1] - y) ** 2)
        step = 1 if self.tan[i0][0] * math.cos(heading) + self.tan[i0][1] * math.sin(heading) >= 0 else -1
        tx, ty = self.pts[self._ahead(i0, step, LOOKAHEAD_M)]
        alpha = math.atan2(ty - y, tx - x) - heading
        alpha = (alpha + math.pi) % (2 * math.pi) - math.pi
        # 앞쪽 8 m 의 방향 변화로 굽이 판단
        t0, t1 = self.tan[i0], self.tan[self._ahead(i0, step, 8.0)]
        turn = abs(math.atan2(t0[0] * t1[1] - t0[1] * t1[0], t0[0] * t1[0] + t0[1] * t1[1]))
        v = CURVE_SPEED if turn > 0.6 else SPEED
        w = max(-MAX_W, min(MAX_W, 2.0 * max(v, 0.3) * math.sin(alpha) / LOOKAHEAD_M))
        return v, w
