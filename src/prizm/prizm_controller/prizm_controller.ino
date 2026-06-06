#include <PRIZM.h>
#include <HUSKYLENS.h>
#include <Wire.h>
#include <stdio.h>

HUSKYLENS huskylens;
PRIZM prizm;
EXPANSION exc;

#define SONIC_FRONT  2
#define SONIC_LEFT   A2
#define SONIC_RIGHT  A3
#define SONIC_BACK   A1

#define TCRT_LEFT    3
#define TCRT_RIGHT   4
#define TCRT_CENTER  5

// TODO: Verify actual buzzer wiring and polarity on the robot.
#define BUZZER_PIN   9

const int LIFT_EXC_ADDRESS = 3;
const int MOTOR_NEUTRAL    = 125;
const int LIFT_TIME_MS     = 2700; // Tune on real lift hardware.

const int LIFT_L_UP        = 35;   // Tune on real lift hardware.
const int LIFT_R_UP        = 35;   // Tune on real lift hardware.
const int LIFT_L_DOWN      = 30;   // Tune on real lift hardware.
const int LIFT_R_DOWN      = 25;   // Tune on real lift hardware.

const int TURN_SPEED       = 80;   // Tune on real floor/battery condition.
const float TICKS_PER_DEG  = 1000.0 / 90.0;
const float TURN_LEFT_ADJ  = 0.0;
const float TURN_RIGHT_ADJ = 1.5;

const int DRIVE_POWER_LIMIT = 35;
const unsigned long DRIVE_COMMAND_TTL_MS = 500;
const unsigned long SERIAL_READ_TIMEOUT_MS = 30;
const unsigned long TURN_TIMEOUT_MS = 10000;
const unsigned long QR_TIMEOUT_MS = 4000;

const unsigned long LIFT_POLL_INTERVAL_MS = 25;
const unsigned long BUZZER_TIME_MS = 1000;
const int QR_STOPPED = -2;

bool huskyReady = false;
bool driving = false;
bool driveTtlReported = false;
unsigned long lastDriveCommandMs = 0;

void setup();
void loop();

void handleCommand(String line);
void handleStop();
void handleDrive(String line);
void handleTurn(char direction, int degree);
void handleLiftUp();
void handleLiftDown();
void handleQr();
void handleSensorRequest();
void handleBuzzer();

bool pollStopCommand();
bool isStopCommand(String line);
bool waitWithStopPolling(unsigned long durationMs);

void driveStop();
void liftStop();
void safeStop(const char* reason);
void setDrivePower(int leftPower, int rightPower);
void checkDriveTtl();

int frontDist();
int backDist();
int leftDist();
int rightDist();

int tcrtL();
int tcrtC();
int tcrtR();

int getQrId();
int scanQR(unsigned long timeoutMs);
int clampInt(int value, int minValue, int maxValue);
int sanitizeDistance(int value);

void setup() {
    Serial.begin(9600);
    Serial.setTimeout(SERIAL_READ_TIMEOUT_MS);

    prizm.PrizmBegin();
    Wire.begin();

    pinMode(TCRT_LEFT, INPUT);
    pinMode(TCRT_CENTER, INPUT);
    pinMode(TCRT_RIGHT, INPUT);
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);

    liftStop();
    driveStop();

    huskyReady = huskylens.begin(Wire);
    if (!huskyReady) {
        Serial.println("WARN:HUSKYLENS_FAIL");
    }

    // TODO: Add ultrasonic stabilization only after bringing over its implementation.
    Serial.println("READY:PRIZM");
}

void loop() {
    if (Serial.available() > 0) {
        String line = Serial.readStringUntil('\n');
        line.trim();
        if (line.length() > 0) {
            handleCommand(line);
        }
    }

    checkDriveTtl();
}

void handleCommand(String line) {
    if (isStopCommand(line)) {
        handleStop();
        return;
    }

    if (line.startsWith("CMD:DRIVE,")) {
        handleDrive(line);
        return;
    }

    if (line.startsWith("CMD:TURN,")) {
        int firstComma = line.indexOf(',');
        int secondComma = line.indexOf(',', firstComma + 1);
        if (firstComma < 0 || secondComma < 0 || secondComma + 1 >= line.length()) {
            Serial.println("ERR:BAD_FORMAT");
            return;
        }

        char direction = line.charAt(firstComma + 1);
        int degree = line.substring(secondComma + 1).toInt();
        if ((direction != 'L' && direction != 'R') || degree <= 0 || degree > 360) {
            Serial.println("ERR:BAD_VALUE");
            return;
        }

        handleTurn(direction, degree);
        return;
    }

    if (line == "CMD:LIFT,UP") {
        handleLiftUp();
        return;
    }

    if (line == "CMD:LIFT,DOWN") {
        handleLiftDown();
        return;
    }

    if (line == "CMD:QR") {
        handleQr();
        return;
    }

    if (line == "REQ:SENSOR") {
        handleSensorRequest();
        return;
    }

    if (line == "CMD:BUZZER") {
        handleBuzzer();
        return;
    }

    Serial.print("ERR:UNKNOWN_CMD:");
    Serial.println(line);
}

void handleStop() {
    safeStop(0);
    driveTtlReported = false;
    Serial.println("OK:STOP");
}

void handleDrive(String line) {
    int leftPower = 0;
    int rightPower = 0;
    int parsed = sscanf(line.c_str(), "CMD:DRIVE,L:%d,R:%d", &leftPower, &rightPower);

    if (parsed != 2) {
        Serial.println("ERR:BAD_FORMAT");
        return;
    }

    leftPower = clampInt(leftPower, -100, 100);
    rightPower = clampInt(rightPower, -100, 100);
    setDrivePower(leftPower, rightPower);

    lastDriveCommandMs = millis();
    driving = (leftPower != 0 || rightPower != 0);
    driveTtlReported = false;

    Serial.println("OK:DRIVE");
}

void handleTurn(char direction, int degree) {
    driveStop();
    driving = false;

    float adjustedDegree = degree + (direction == 'L' ? TURN_LEFT_ADJ : TURN_RIGHT_ADJ);
    long ticks = (long)(adjustedDegree * TICKS_PER_DEG + 0.5);
    if (ticks <= 0) {
        Serial.println("ERR:BAD_VALUE");
        return;
    }

    prizm.resetEncoders();
    if (direction == 'L') {
        prizm.setMotorTargets(TURN_SPEED, ticks, TURN_SPEED, ticks);
    } else {
        prizm.setMotorTargets(-TURN_SPEED, -ticks, -TURN_SPEED, -ticks);
    }

    unsigned long startMs = millis();
    bool stopped = false;
    bool timedOut = false;

    while (prizm.readMotorBusy(1) || prizm.readMotorBusy(2)) {
        if (pollStopCommand()) {
            stopped = true;
            break;
        }

        if (millis() - startMs > TURN_TIMEOUT_MS) {
            timedOut = true;
            break;
        }

        delay(5);
    }

    driveStop();

    if (stopped) {
        return;
    }

    if (timedOut) {
        safeStop("TURN_TIMEOUT");
        return;
    }

    if (direction == 'L') {
        Serial.println("OK:TURN_LEFT");
    } else {
        Serial.println("OK:TURN_RIGHT");
    }
}

void handleLiftUp() {
    driving = false;
    driveStop();

    exc.setMotorPower(LIFT_EXC_ADDRESS, 1, MOTOR_NEUTRAL + LIFT_L_UP);
    exc.setMotorPower(LIFT_EXC_ADDRESS, 2, MOTOR_NEUTRAL - LIFT_R_UP);

    bool stopped = waitWithStopPolling(LIFT_TIME_MS);
    liftStop();

    if (stopped) {
        return;
    }

    Serial.println("OK:LIFT_UP");
}

void handleLiftDown() {
    driving = false;
    driveStop();

    exc.setMotorPower(LIFT_EXC_ADDRESS, 1, MOTOR_NEUTRAL - LIFT_L_DOWN);
    exc.setMotorPower(LIFT_EXC_ADDRESS, 2, MOTOR_NEUTRAL + LIFT_R_DOWN);

    bool stopped = waitWithStopPolling(LIFT_TIME_MS - 150);
    if (stopped) {
        liftStop();
        return;
    }

    exc.setMotorPower(LIFT_EXC_ADDRESS, 2, MOTOR_NEUTRAL);
    stopped = waitWithStopPolling(30);
    liftStop();

    if (stopped) {
        return;
    }

    Serial.println("OK:LIFT_DOWN");
}

void handleQr() {
    int id = scanQR(QR_TIMEOUT_MS);
    if (id == QR_STOPPED) {
        return;
    }

    Serial.print("QR:");
    Serial.println(id);
}

void handleSensorRequest() {
    int leftTcrt = tcrtL();
    int centerTcrt = tcrtC();
    int rightTcrt = tcrtR();
    int front = sanitizeDistance(frontDist());
    int back = sanitizeDistance(backDist());
    int left = sanitizeDistance(leftDist());
    int right = sanitizeDistance(rightDist());

    Serial.print("SENSOR,TCRT:");
    Serial.print(leftTcrt);
    Serial.print(centerTcrt);
    Serial.print(rightTcrt);
    Serial.print(",F:");
    Serial.print(front);
    Serial.print(",B:");
    Serial.print(back);
    Serial.print(",L:");
    Serial.print(left);
    Serial.print(",R:");
    Serial.println(right);
}

void handleBuzzer() {
    digitalWrite(BUZZER_PIN, HIGH);
    bool stopped = waitWithStopPolling(BUZZER_TIME_MS);
    digitalWrite(BUZZER_PIN, LOW);

    if (stopped) {
        return;
    }

    Serial.println("OK:BUZZER");
}

bool pollStopCommand() {
    while (Serial.available() > 0) {
        String line = Serial.readStringUntil('\n');
        line.trim();
        if (line.length() == 0) {
            continue;
        }

        if (isStopCommand(line)) {
            handleStop();
            return true;
        }

        Serial.println("ERR:BUSY");
    }

    return false;
}

bool isStopCommand(String line) {
    line.trim();
    return line == "CMD:STOP";
}

bool waitWithStopPolling(unsigned long durationMs) {
    unsigned long startMs = millis();

    while (millis() - startMs < durationMs) {
        if (pollStopCommand()) {
            return true;
        }

        delay(LIFT_POLL_INTERVAL_MS);
    }

    return false;
}

void driveStop() {
    prizm.setMotorPowers(0, 0);
}

void liftStop() {
    exc.setMotorPower(LIFT_EXC_ADDRESS, 1, MOTOR_NEUTRAL);
    exc.setMotorPower(LIFT_EXC_ADDRESS, 2, MOTOR_NEUTRAL);
}

void safeStop(const char* reason) {
    driveStop();
    liftStop();
    driving = false;

    if (reason && reason[0] != '\0') {
        Serial.print("ERR:");
        Serial.println(reason);
    }
}

void setDrivePower(int leftPower, int rightPower) {
    int limitedLeft = clampInt(leftPower, -DRIVE_POWER_LIMIT, DRIVE_POWER_LIMIT);
    int limitedRight = clampInt(rightPower, -DRIVE_POWER_LIMIT, DRIVE_POWER_LIMIT);

    // Logical L=20,R=20 means forward. The right motor is inverted in existing code.
    prizm.setMotorPowers(limitedLeft, -limitedRight);
}

void checkDriveTtl() {
    if (!driving) {
        return;
    }

    if (millis() - lastDriveCommandMs > DRIVE_COMMAND_TTL_MS) {
        if (!driveTtlReported) {
            safeStop("DRIVE_TTL_EXPIRED");
            driveTtlReported = true;
        } else {
            safeStop(0);
        }
    }
}

int frontDist() {
    return prizm.readSonicSensorCM(SONIC_FRONT);
}

int backDist() {
    return prizm.readSonicSensorCM(SONIC_BACK);
}

int leftDist() {
    return prizm.readSonicSensorCM(SONIC_LEFT);
}

int rightDist() {
    return prizm.readSonicSensorCM(SONIC_RIGHT);
}

int tcrtL() {
    return digitalRead(TCRT_LEFT);
}

int tcrtC() {
    return digitalRead(TCRT_CENTER);
}

int tcrtR() {
    return digitalRead(TCRT_RIGHT);
}

int getQrId() {
    if (!huskyReady) {
        return -1;
    }

    if (!huskylens.request()) {
        return -1;
    }

    if (huskylens.available()) {
        HUSKYLENSResult result = huskylens.read();
        if (result.command == COMMAND_RETURN_BLOCK) {
            return result.ID;
        }
    }

    return -1;
}

int scanQR(unsigned long timeoutMs) {
    if (!huskyReady) {
        return -1;
    }

    unsigned long startMs = millis();
    unsigned long lastRequestMs = 0;

    while (millis() - startMs < timeoutMs) {
        if (pollStopCommand()) {
            return QR_STOPPED;
        }

        if (millis() - lastRequestMs >= 100) {
            int id = getQrId();
            if (id != -1) {
                return id;
            }
            lastRequestMs = millis();
        }

        delay(10);
    }

    return -1;
}

int clampInt(int value, int minValue, int maxValue) {
    if (value < minValue) {
        return minValue;
    }
    if (value > maxValue) {
        return maxValue;
    }
    return value;
}

int sanitizeDistance(int value) {
    if (value < 0 || value > 999) {
        return 999;
    }
    return value;
}
