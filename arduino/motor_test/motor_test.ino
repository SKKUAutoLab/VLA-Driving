// Based on SKKUAutoLab/E2E-Driving, src/control/motor_test/motor_test.ino
// Changes in VLA-Driving: fix the PWM value for negative speeds and limit the speed to +/-255.
//
// 구동 모터 하나를 돌려 핀 번호와 회전 방향을 확인한다.
// 주의: 업로드하면 바로 계속 돈다. 반드시 바퀴를 띄운 상태에서 실행한다.
//       끝 지점에서 멈추는 기능이 없으므로 조향 모터에는 쓰지 않는다.

// 모터 회전 속도 (-255 ~ 255). 양수는 전진, 음수는 후진. 절댓값이 클수록 빠르다.
const int TARGET_SPEED = 50;

// 모터 드라이버 IN1, IN2 에 연결한 아두이노 핀 번호. 반대로 돌면 두 번호의 순서를 바꾼다.
// driving.ino 기본값: 왼쪽 6, 7 / 오른쪽 5, 4
const int TEST_MOTOR_1 = 6;
const int TEST_MOTOR_2 = 7;

void motorControl(int pin1, int pin2, int speed) {
    speed = constrain(speed, -255, 255);
    if (speed < 0) {
        analogWrite(pin1, 0);
        analogWrite(pin2, -speed);
    } else {
        analogWrite(pin2, 0);
        analogWrite(pin1, speed);
    }
}

void setup() {
    pinMode(TEST_MOTOR_1, OUTPUT);
    pinMode(TEST_MOTOR_2, OUTPUT);
    motorControl(TEST_MOTOR_1, TEST_MOTOR_2, TARGET_SPEED);
}

void loop() {
}
