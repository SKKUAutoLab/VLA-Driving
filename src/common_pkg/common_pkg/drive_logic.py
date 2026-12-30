"""수동 조작 로직 (Qt · ROS 와 무관한 순수 계산, 단위 테스트 가능).

속도는 학생이 고른 DriveGoal 의 속도 단을 자동으로 따라간다 — 학생은 조향만 한다.
이렇게 하는 이유: 학생이 W/S 로 속도를 직접 조절하면 같은 "fast" 문장에 1.6~2.3 m/s 가
섞여 라벨이 흐려진다. 가감속 한계는 정책 출력에도 같은 값을 쓴다(limit_rate).
"""

from dataclasses import dataclass

from common_pkg import commands as C

# 조향 (rad/s). 키를 누르고 있으면 STEER_RATE 로 커지고, 떼면 STEER_RETURN 으로 0 으로 돌아온다.
MAX_YAW_RATE = 0.8
STEER_RATE = 1.6       # rad/s^2
STEER_RETURN = 2.4     # rad/s^2


def approach(value, target, up, down, dt):
    """value 를 target 으로, 올릴 때 up, 내릴 때 down (단위/초) 이하로 움직인다."""
    if target > value:
        return min(target, value + up * dt)
    return max(target, value - down * dt)


def limit_rate(prev_v, v, dt):
    """정책 출력에도 같은 가감속 한계를 건다."""
    return approach(prev_v, v, C.ACCEL_LIMIT, C.DECEL_LIMIT, dt)


@dataclass
class ManualDriver:
    goal: C.DriveGoal = C.DriveGoal()
    v: float = 0.0
    w: float = 0.0

    def step(self, left: bool, right: bool, dt: float):
        """키 상태 → (linear_x, angular_z)."""
        self.v = approach(self.v, self.goal.target_speed(), C.ACCEL_LIMIT, C.DECEL_LIMIT, dt)
        if left == right:                       # 둘 다 안 누름(또는 둘 다 누름) → 중앙 복귀
            self.w = approach(self.w, 0.0, STEER_RETURN, STEER_RETURN, dt)
        elif left:
            self.w = approach(self.w, MAX_YAW_RATE, STEER_RATE, STEER_RETURN, dt)
        else:
            self.w = approach(self.w, -MAX_YAW_RATE, STEER_RETURN, STEER_RATE, dt)
        if self.v < 0.05:
            self.w = 0.0                        # 서 있을 때 제자리 회전 금지 (실제 차량은 Ackermann)
        return self.v, self.w

    def emergency_stop(self):
        self.goal = C.DriveGoal(self.goal.lane, self.goal.speed, stopped=True,
                                goto=self.goal.goto, arrived=True)
        self.v = 0.0
        self.w = 0.0
