// Based on SKKUAutoLab/ros2_autonomous_vehicle_book, src/control/driving/driving.ino
// Original project maintainer: Hyeong-Keun Hong (SKKU Automation Lab).
// VLA-Driving modifications: Copyright (C) 2026 Jung Sun Hong <tjsghd7867@g.skku.edu>.
// Changes in VLA-Driving
//   1. Stop drive and disable steering after COMMAND_TIMEOUT without a command, including at startup.
//   2. Clamp steering feedback to the calibrated endpoints and stop on sustained sensor faults.
//   3. Report status every 0.2 s: P potentiometer, M current steer, A target, L left, R right, F flags.
//      F flags: 1 timeout, 2 steering stalled, 4 potentiometer out of range, 8 pin lacks PWM.
//
// Verify wiring and potentiometer endpoints for this vehicle before uploading.
//   Book setup: right 4,5; left 6,7; POT A2; endpoints left 460 and right 352 (9600 baud).
//   April setup: right 8,9; left 7,6; POT A0; endpoints left 813 and right 586 (115200 baud).
//   Measure the steering sensor endpoints with the instructor before driving.

// Maximum input length
const unsigned int MAX_INPUT = 15;

// Pin assignments
const int STEERING_1 = 2;
const int STEERING_2 = 3;
const int FORWARD_RIGHT_1 = 5;
const int FORWARD_RIGHT_2 = 4;
const int FORWARD_LEFT_1 = 6;
const int FORWARD_LEFT_2 = 7;
const int POT = A3;
const int POT_SAMPLE_COUNT = 9;

// Steering motor speed
const int STEERING_SPEED = 128;

// Potentiometer endpoints
const int resistance_most_left = 634;
const int resistance_most_right = 475;
const int POT_MIN = min(resistance_most_left, resistance_most_right);
const int POT_MAX = max(resistance_most_left, resistance_most_right);
const int POT_FAULT_MARGIN = (POT_MAX - POT_MIN) / 3;
const int POT_FAULT_UPDATES = 3;

// Maximum steering steps per side
const int MAX_STEERING_STEP = 7;

// Potentiometer counts. Stop close to the target and require a larger
// deviation before restarting so noise and coast do not reverse the motor.
const int STEER_STOP_COUNTS = 5;
const int STEER_RESTART_COUNTS = 9;
int steeringDirection = 0;

// Control state
int angle = 0, resistance = 0, rawResistance = 0, mapped_resistance = 0;
int potFaultUpdates = 0;
int left_speed = 0, right_speed = 0;

// Control timing
unsigned long lastCommandTime = 0; // Time of the last control update
const unsigned int COMMAND_INTERVAL = 50; // Minimum time between control updates (ms)

// Safety settings (VLA-Driving)
const unsigned long COMMAND_TIMEOUT = 500;   // Stop after this long without a command (ms)
const unsigned long STEER_STUCK_MS = 1500;   // Disable steering after this long without progress (ms)
const unsigned long TELEMETRY_MS = 200;
unsigned long lastRxTime = 0, steerProgressTime = 0, lastTelemetryTime = 0;
bool received = false, steerStuck = false, badPins = false;
int bestError = 9999, stuckAngle = 0;

// Function declarations
void steerRight();
void steerLeft();
void maintainSteering();
void setLeftMotorSpeed(int speed);
void setRightMotorSpeed(int speed);
void processIncomingByte(const byte inByte);
void processData(const char *data);
void controlSteering(unsigned long now, bool alive);
void sendTelemetry(bool alive);
int readPotentiometer();
bool potReadingImplausible();
bool potFault();

void setup() {
    Serial.begin(115200);

    // Configure pin modes.
    pinMode(POT, INPUT);
    pinMode(STEERING_1, OUTPUT);
    pinMode(STEERING_2, OUTPUT);
    pinMode(FORWARD_RIGHT_1, OUTPUT);
    pinMode(FORWARD_RIGHT_2, OUTPUT);
    pinMode(FORWARD_LEFT_1, OUTPUT);
    pinMode(FORWARD_LEFT_2, OUTPUT);

    const int pins[] = {STEERING_1, STEERING_2, FORWARD_RIGHT_1, FORWARD_RIGHT_2, FORWARD_LEFT_1, FORWARD_LEFT_2};
    for (int i = 0; i < 6; i++) {
        analogWrite(pins[i], 0);
        if (!digitalPinHasPWM(pins[i])) badPins = true;   // This pin lacks PWM (for example, pins 4, 7 and 8 on an Uno).
    }
}

void loop() {
    // Process serial input.
    while (Serial.available() > 0) {
        processIncomingByte(Serial.read());
    }

    unsigned long currentTime = millis();

    // Run control updates at fixed intervals.
    if (currentTime - lastCommandTime >= COMMAND_INTERVAL) {
        // Read the potentiometer and calculate steering position.
        rawResistance = readPotentiometer();
        resistance = constrain(rawResistance, POT_MIN, POT_MAX);
        if (potReadingImplausible()) {
            if (potFaultUpdates < POT_FAULT_UPDATES) ++potFaultUpdates;
        } else {
            potFaultUpdates = 0;
        }
        mapped_resistance = map(resistance, resistance_most_left, resistance_most_right, -MAX_STEERING_STEP, MAX_STEERING_STEP);

        bool alive = received && (currentTime - lastRxTime <= COMMAND_TIMEOUT);

        // Update steering.
        controlSteering(currentTime, alive);

        // Stop locally when steering feedback is unsafe, even before ROS sees telemetry.
        if (!alive) {
            left_speed = 0;
            right_speed = 0;
        }
        bool driveAllowed = alive && !steerStuck && !potFault();
        setLeftMotorSpeed(driveAllowed ? left_speed : 0);
        setRightMotorSpeed(driveAllowed ? right_speed : 0);

        if (currentTime - lastTelemetryTime >= TELEMETRY_MS) {
            lastTelemetryTime = currentTime;
            sendTelemetry(alive);
        }

        // Record the time of this control update.
        lastCommandTime = currentTime;
    }
}

int readPotentiometer() {
    int samples[POT_SAMPLE_COUNT];
    for (int i = 0; i < POT_SAMPLE_COUNT; ++i) {
        int reading = analogRead(POT);
        int j = i;
        while (j > 0 && samples[j - 1] > reading) {
            samples[j] = samples[j - 1];
            --j;
        }
        samples[j] = reading;
        if (i + 1 < POT_SAMPLE_COUNT) delayMicroseconds(1000);
    }
    return samples[POT_SAMPLE_COUNT / 2];
}

bool potReadingImplausible() {
    return rawResistance < POT_MIN - POT_FAULT_MARGIN || rawResistance > POT_MAX + POT_FAULT_MARGIN;
}

bool potFault() {
    return potFaultUpdates >= POT_FAULT_UPDATES;
}

void controlSteering(unsigned long now, bool alive) {
    int target = map(angle, -MAX_STEERING_STEP, MAX_STEERING_STEP,
                     resistance_most_left, resistance_most_right);
    int delta = resistance - target;
    int error = abs(delta);

    if (steerStuck && angle != stuckAngle) steerStuck = false;      // Retry steering when the target changes.

    // A large excursion is unsuitable for steering even before it qualifies as a drive fault.
    if (!alive || steerStuck || potReadingImplausible()) {
        maintainSteering();
        bestError = 9999;
        steerProgressTime = now;
        return;
    }
    int direction = delta > 0 ? 1 : -1;
    if (resistance_most_left < resistance_most_right) direction = -direction;
    if (error <= STEER_STOP_COUNTS || (steeringDirection == 0 && error < STEER_RESTART_COUNTS)) {
        maintainSteering();
        bestError = 9999;
        steerProgressTime = now;
        return;
    }
    if (steeringDirection != 0 && direction != steeringDirection) {
        // Release the motor for one update before applying reverse power.
        maintainSteering();
        return;
    }
    steeringDirection = direction;
    if (direction > 0) steerRight();
    else steerLeft();

    if (error < bestError) {
        bestError = error;
        steerProgressTime = now;
    } else if (now - steerProgressTime > STEER_STUCK_MS) {
        steerStuck = true;
        stuckAngle = angle;
        maintainSteering();
    }
}

void sendTelemetry(bool alive) {
    int flags = (alive ? 0 : 1) | (steerStuck ? 2 : 0) | (potFault() ? 4 : 0) | (badPins ? 8 : 0);
    Serial.print("P"); Serial.print(rawResistance);
    Serial.print(" M"); Serial.print(mapped_resistance);
    Serial.print(" A"); Serial.print(angle);
    bool driveAllowed = (flags & 7) == 0;
    Serial.print(" L"); Serial.print(driveAllowed ? left_speed : 0);
    Serial.print(" R"); Serial.print(driveAllowed ? right_speed : 0);
    Serial.print(" F"); Serial.println(flags);
}

// Steering control
void steerRight() {
    analogWrite(STEERING_1, STEERING_SPEED);
    analogWrite(STEERING_2, LOW);
}

void steerLeft() {
    analogWrite(STEERING_1, LOW);
    analogWrite(STEERING_2, STEERING_SPEED);
}

void maintainSteering() {
    steeringDirection = 0;
    analogWrite(STEERING_1, LOW);
    analogWrite(STEERING_2, LOW);
}

// Drive motor speed control
void setLeftMotorSpeed(int speed) {
    if (speed > 0) {
        analogWrite(FORWARD_LEFT_1, speed);
        analogWrite(FORWARD_LEFT_2, LOW);
    } else {
        analogWrite(FORWARD_LEFT_1, LOW);
        analogWrite(FORWARD_LEFT_2, (-1) * speed);
    }
}

void setRightMotorSpeed(int speed) {
    if (speed > 0) {
        analogWrite(FORWARD_RIGHT_1, speed);
        analogWrite(FORWARD_RIGHT_2, LOW);
    } else {
        analogWrite(FORWARD_RIGHT_1, LOW);
        analogWrite(FORWARD_RIGHT_2, (-1) * speed);
    }
}

// Serial input handling
void processIncomingByte(const byte inByte) {
    static char input_line[MAX_INPUT];
    static unsigned int input_pos = 0;

    switch (inByte) {
        case '\n':
            input_line[input_pos] = 0; // Null-terminate the input.
            processData(input_line);  // Process the packet.
            input_pos = 0; // Reset the input buffer position.
            break;

        case '\r':
            break; // Ignore carriage returns.

        default:
            if (input_pos < (MAX_INPUT - 1)) {
                input_line[input_pos++] = inByte;
            }
            break;
    }
}

// Packet handling
void processData(const char *data) {
    int sIndex = -1, lIndex = -1, rIndex = -1;

    // Parse the command.
    for (int i = 0; data[i] != '\0'; i++) {
        if (data[i] == 's') sIndex = i;
        else if (data[i] == 'l') lIndex = i;
        else if (data[i] == 'r') rIndex = i;
    }

    if (sIndex != -1 && lIndex != -1 && rIndex != -1) {
        int newAngle = constrain(atoi(data + sIndex + 1), -MAX_STEERING_STEP, MAX_STEERING_STEP);
        int newLeftSpeed = atoi(data + lIndex + 1);
        int newRightSpeed = atoi(data + rIndex + 1);

        if (newAngle != angle) {
            angle = newAngle;
            bestError = 9999;                    // Reset progress tracking when the target changes.
            steerProgressTime = millis();
        }
        left_speed = constrain(newLeftSpeed, -255, 255);
        right_speed = constrain(newRightSpeed, -255, 255);
        lastRxTime = millis();
        received = true;
    }
}
