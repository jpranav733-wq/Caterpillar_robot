
/*
 ESP32-S3 Caterpillar controller v2 — Arduino-ESP32 core 3.x

 DRIVE MOTORS:
 PWM GPIO 10,11,12,13
 DIR GPIO 4,5,6,7

 AUXILIARY MOTORS — MOTOR DRIVER 3:
 Conveyor CH1: PWM GPIO14, DIR GPIO8
 Motor 6 CH2:  PWM GPIO15, DIR GPIO9

 ADC GPIO3
 Buzzer GPIO21

 Serial 115200:
 M,s1,s2,s3,s4       Drive motors
 H                   Heartbeat
 S                   Stop drive motors
 E                   Emergency-stop latch
 R                   Clear emergency-stop latch
 C                   Conveyor: 100%, 10 seconds
 Z                   Motor 6: 25%, 2 seconds
*/

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>

// ---------------- CONFIGURATION ----------------

constexpr uint32_t BAUD = 115200;
constexpr uint32_t WATCHDOG_MS = 1500;
constexpr uint32_t CONTROL_MS = 10;
constexpr uint32_t TELEMETRY_MS = 1000;

constexpr uint8_t N = 4;

const uint8_t PWM_PIN[N] = {10, 11, 12, 13};
const uint8_t DIR_PIN[N] = {4, 5, 6, 7};
const bool INVERT[N] = {false, false, false, false};

// Auxiliary motors — Driver 3
constexpr uint8_t CONVEYOR_PWM_PIN = 14;
constexpr uint8_t CONVEYOR_DIR_PIN = 8;

constexpr uint8_t MOTOR6_PWM_PIN = 15;
constexpr uint8_t MOTOR6_DIR_PIN = 9;

constexpr int16_t CONVEYOR_SPEED = 100;
constexpr int16_t MOTOR6_SPEED = 25;

constexpr uint32_t CONVEYOR_DURATION_MS = 10000;
constexpr uint32_t MOTOR6_DURATION_MS = 2000;

// PWM configuration
constexpr uint32_t PWM_HZ = 20000;
constexpr uint8_t PWM_BITS = 10;
constexpr int PWM_MAX = (1 << PWM_BITS) - 1;

constexpr int16_t RAMP_STEP = 3;

// Battery configuration
constexpr uint8_t ADC_PIN = 3;
constexpr uint8_t BUZZER_PIN = 21;

constexpr float DIVIDER_RATIO = 11.0f;
constexpr float ADC_CAL = 1.000f;

constexpr float WARNING_V = 22.2f;
constexpr float WARNING_RECOVER_V = 22.6f;

constexpr float CUTOFF_V = 20.4f;
constexpr float CUTOFF_RECOVER_V = 21.6f;

constexpr uint32_t BATTERY_MS = 250;
constexpr uint8_t ADC_SAMPLES = 16;

constexpr bool BUZZER_ACTIVE_HIGH = true;

constexpr uint32_t WARN_ON = 180;
constexpr uint32_t WARN_OFF = 820;

constexpr uint32_t CUTOFF_ON = 500;
constexpr uint32_t CUTOFF_OFF = 500;

// ---------------- MOTOR STATE ----------------

int16_t target[N] = {0};
int16_t applied[N] = {0};

uint32_t lastCmd = 0;
uint32_t lastControl = 0;
uint32_t lastBattery = 0;
uint32_t lastTelemetry = 0;

// Auxiliary motor state
bool conveyorRunning = false;
bool motor6Running = false;

uint32_t conveyorStartTime = 0;
uint32_t motor6StartTime = 0;

// Battery and safety state
float batteryV = 0;

bool batteryValid = false;
bool warning = false;
bool cutoff = false;
bool estop = false;

// Serial buffer
char rx[96];
size_t rxLen = 0;
bool rxOverflow = false;

// ---------------- FORWARD DECLARATIONS ----------------

void stopConveyor();
void stopMotor6();

// ---------------- BUZZER ----------------

void buzzer(bool on) {
    digitalWrite(
        BUZZER_PIN,
        (on == BUZZER_ACTIVE_HIGH) ? HIGH : LOW
    );
}

// ---------------- DRIVE MOTOR CONTROL ----------------

void motorApply(uint8_t i, int16_t pct) {

    pct = constrain(pct, -100, 100);

    if (INVERT[i]) {
        pct = -pct;
    }

    if (!pct) {
        ledcWrite(PWM_PIN[i], 0);
        digitalWrite(DIR_PIN[i], LOW);
        return;
    }

    digitalWrite(
        DIR_PIN[i],
        pct > 0 ? HIGH : LOW
    );

    ledcWrite(
        PWM_PIN[i],
        (abs(pct) * PWM_MAX) / 100
    );
}

// ---------------- AUXILIARY MOTOR CONTROL ----------------

void auxiliaryMotorApply(
    uint8_t pwmPin,
    uint8_t dirPin,
    int16_t pct
) {

    pct = constrain(pct, -100, 100);

    if (pct == 0) {
        ledcWrite(pwmPin, 0);
        digitalWrite(dirPin, LOW);
        return;
    }

    digitalWrite(
        dirPin,
        pct > 0 ? HIGH : LOW
    );

    ledcWrite(
        pwmPin,
        (abs(pct) * PWM_MAX) / 100
    );
}

void stopConveyor() {

    auxiliaryMotorApply(
        CONVEYOR_PWM_PIN,
        CONVEYOR_DIR_PIN,
        0
    );

    conveyorRunning = false;
}

void stopMotor6() {

    auxiliaryMotorApply(
        MOTOR6_PWM_PIN,
        MOTOR6_DIR_PIN,
        0
    );

    motor6Running = false;
}

void startConveyor() {

    if (conveyorRunning) {
        Serial.println("ACK,C,BUSY");
        return;
    }

    auxiliaryMotorApply(
        CONVEYOR_PWM_PIN,
        CONVEYOR_DIR_PIN,
        CONVEYOR_SPEED
    );

    conveyorStartTime = millis();
    conveyorRunning = true;

    Serial.println("ACK,C,STARTED");
}

void startMotor6() {

    if (motor6Running) {
        Serial.println("ACK,Z,BUSY");
        return;
    }

    auxiliaryMotorApply(
        MOTOR6_PWM_PIN,
        MOTOR6_DIR_PIN,
        MOTOR6_SPEED
    );

    motor6StartTime = millis();
    motor6Running = true;

    Serial.println("ACK,Z,STARTED");
}

void updateAuxiliaryMotors() {

    uint32_t now = millis();

    if (
        conveyorRunning &&
        (uint32_t)(now - conveyorStartTime) >= CONVEYOR_DURATION_MS
    ) {

        stopConveyor();

        Serial.println("ACK,C,STOPPED");
    }

    if (
        motor6Running &&
        (uint32_t)(now - motor6StartTime) >= MOTOR6_DURATION_MS
    ) {

        stopMotor6();

        Serial.println("ACK,Z,STOPPED");
    }
}

// ---------------- EMERGENCY STOP ----------------

void hardStopOutputs() {

    for (uint8_t i = 0; i < N; i++) {

        target[i] = 0;
        applied[i] = 0;

        ledcWrite(PWM_PIN[i], 0);
        digitalWrite(DIR_PIN[i], LOW);
    }

    stopConveyor();
    stopMotor6();
}

// ---------------- SERIAL HELPERS ----------------

bool parseLongStrict(char *s, long &v) {

    if (!s || !*s) {
        return false;
    }

    char *end = nullptr;

    v = strtol(s, &end, 10);

    return end != s && *end == '\0';
}

void err(const char *s) {
    Serial.printf("ERR,%s\n", s);
}

// ---------------- DRIVE COMMAND ----------------

void handleMotor(char *line) {

    char *tok[7] = {nullptr};

    uint8_t count = 0;

    char *save = nullptr;

    for (
        char *p = strtok_r(line, ",", &save);
        p && count < 7;
        p = strtok_r(nullptr, ",", &save)
    ) {
        tok[count++] = p;
    }

    if (count != 5 && count != 6) {
        err("M_FORMAT");
        return;
    }

    if (strcmp(tok[0], "M")) {
        err("M_PREFIX");
        return;
    }

    long seq = -1;
    uint8_t first = 1;

    if (count == 6) {

        if (!parseLongStrict(tok[1], seq)) {
            err("SEQ");
            return;
        }

        first = 2;
    }

    int vals[N];

    for (uint8_t i = 0; i < N; i++) {

        long v;

        if (!parseLongStrict(tok[first + i], v)) {
            err("M_VALUE");
            return;
        }

        vals[i] = constrain(v, -100L, 100L);
    }

    if (estop) {
        err("ESTOP_LATCHED");
        return;
    }

    if (cutoff) {
        err("BATTERY_CUTOFF");
        return;
    }

    for (uint8_t i = 0; i < N; i++) {
        target[i] = vals[i];
    }

    lastCmd = millis();

    if (seq >= 0) {
        Serial.printf("ACK,M,OK,%ld\n", seq);
    } else {
        Serial.println("ACK,M,OK");
    }
}

// ---------------- SERIAL COMMAND HANDLER ----------------

void handleLine(char *line) {

    while (*line == ' ' || *line == '\t') {
        line++;
    }

    if (!*line) {
        return;
    }

    if (line[0] == 'M' && line[1] == ',') {
        handleMotor(line);
        return;
    }

    // Conveyor command
    if (!strcmp(line, "C")) {

        if (estop || cutoff) {
            err(estop ? "ESTOP_LATCHED" : "BATTERY_CUTOFF");
            return;
        }

        startConveyor();
        return;
    }

    // Motor 6 command
    if (!strcmp(line, "Z")) {

        if (estop || cutoff) {
            err(estop ? "ESTOP_LATCHED" : "BATTERY_CUTOFF");
            return;
        }

        startMotor6();
        return;
    }

    // Heartbeat
    if (!strcmp(line, "H")) {

        lastCmd = millis();

        Serial.println("ACK,H,OK");

        return;
    }

    // Stop drive motors
    if (!strcmp(line, "S")) {

        hardStopOutputs();

        lastCmd = millis();

        Serial.println("ACK,S,OK");

        return;
    }

    // Emergency stop
    if (!strcmp(line, "E")) {

        estop = true;

        hardStopOutputs();

        Serial.println("ACK,E,OK");

        return;
    }

    // Reset emergency stop
    if (!strcmp(line, "R")) {

        estop = false;

        lastCmd = millis();

        Serial.println("ACK,R,OK");

        return;
    }

    err("UNKNOWN_COMMAND");
}

// ---------------- SERIAL READER ----------------

void readSerial() {

    while (Serial.available()) {

        char c = (char)Serial.read();

        if (c == '\n') {

            if (!rxOverflow) {

                rx[rxLen] = '\0';

                handleLine(rx);

            } else {

                err("RX_OVERFLOW");
            }

            rxLen = 0;
            rxOverflow = false;

        } else if (c != '\r') {

            if (rxLen < sizeof(rx) - 1) {
                rx[rxLen++] = c;
            } else {
                rxOverflow = true;
            }
        }
    }
}

// ---------------- DRIVE MOTOR RAMP ----------------

void rampMotors() {

    uint32_t now = millis();

    if (now - lastControl < CONTROL_MS) {
        return;
    }

    lastControl = now;

    bool timeout = (now - lastCmd > WATCHDOG_MS);

    bool inhibit = estop || cutoff || timeout;

    for (uint8_t i = 0; i < N; i++) {

        int16_t desired = inhibit ? 0 : target[i];
        int16_t cur = applied[i];

        if (cur < desired) {
            cur = min<int16_t>(
                cur + RAMP_STEP,
                desired
            );
        } else if (cur > desired) {
            cur = max<int16_t>(
                cur - RAMP_STEP,
                desired
            );
        }

        applied[i] = cur;

        motorApply(i, cur);

        if (timeout) {
            target[i] = 0;
        }
    }
}

// ---------------- BATTERY MONITOR ----------------

void sampleBattery() {

    uint32_t now = millis();

    if (now - lastBattery < BATTERY_MS) {
        return;
    }

    lastBattery = now;

    uint32_t sum = 0;

    for (uint8_t i = 0; i < ADC_SAMPLES; i++) {

        sum += (uint32_t)analogReadMilliVolts(ADC_PIN);

        delayMicroseconds(120);
    }

    float adcV =
        (sum / (float)ADC_SAMPLES) / 1000.0f;

    batteryV = adcV * DIVIDER_RATIO * ADC_CAL;

    batteryValid = (
        adcV > 0.05f &&
        batteryV < 35.0f
    );

    if (!batteryValid) {
        warning = false;
        return;
    }

    if (!warning && batteryV <= WARNING_V) {
        warning = true;
    } else if (warning && batteryV >= WARNING_RECOVER_V) {
        warning = false;
    }

    if (!cutoff && batteryV <= CUTOFF_V) {

        cutoff = true;

        hardStopOutputs();

    } else if (cutoff && batteryV >= CUTOFF_RECOVER_V) {

        cutoff = false;
    }
}

// ---------------- BUZZER ----------------

void updateBuzzer() {

    if (!batteryValid || (!warning && !cutoff)) {
        buzzer(false);
        return;
    }

    uint32_t on = cutoff ? CUTOFF_ON : WARN_ON;
    uint32_t off = cutoff ? CUTOFF_OFF : WARN_OFF;

    buzzer((millis() % (on + off)) < on);
}

// ---------------- TELEMETRY ----------------

void telemetry() {

    uint32_t now = millis();

    if (now - lastTelemetry < TELEMETRY_MS) {
        return;
    }

    lastTelemetry = now;

    if (!batteryValid) {

        Serial.println("BATT,INVALID");

    } else {

        Serial.printf(
            "BATT,%.2f,%s\n",
            batteryV,
            cutoff ? "CUTOFF" : (warning ? "LOW" : "OK")
        );
    }
}

// ---------------- SETUP ----------------

void setup() {

    Serial.begin(BAUD);

    // Initialize four drive motors
    for (uint8_t i = 0; i < N; i++) {

        pinMode(DIR_PIN[i], OUTPUT);

        digitalWrite(DIR_PIN[i], LOW);

        bool ok = ledcAttach(
            PWM_PIN[i],
            PWM_HZ,
            PWM_BITS
        );

        if (!ok) {

            Serial.printf(
                "FATAL: Drive PWM initialization failed on GPIO %u\n",
                PWM_PIN[i]
            );

            while (true) {
                delay(1000);
            }
        }

        ledcWrite(PWM_PIN[i], 0);
    }

    // Initialize conveyor
    pinMode(CONVEYOR_DIR_PIN, OUTPUT);
    digitalWrite(CONVEYOR_DIR_PIN, LOW);

    bool conveyorPWMOK = ledcAttach(
        CONVEYOR_PWM_PIN,
        PWM_HZ,
        PWM_BITS
    );

    if (!conveyorPWMOK) {

        Serial.println(
            "FATAL: Conveyor PWM initialization failed"
        );

        while (true) {
            delay(1000);
        }
    }

    ledcWrite(CONVEYOR_PWM_PIN, 0);

    // Initialize Motor 6
    pinMode(MOTOR6_DIR_PIN, OUTPUT);
    digitalWrite(MOTOR6_DIR_PIN, LOW);

    bool motor6PWMOK = ledcAttach(
        MOTOR6_PWM_PIN,
        PWM_HZ,
        PWM_BITS
    );

    if (!motor6PWMOK) {

        Serial.println(
            "FATAL: Motor 6 PWM initialization failed"
        );

        while (true) {
            delay(1000);
        }
    }

    ledcWrite(MOTOR6_PWM_PIN, 0);

    // Initialize buzzer
    pinMode(BUZZER_PIN, OUTPUT);
    buzzer(false);

    // Initialize battery ADC
    pinMode(ADC_PIN, INPUT);

    analogReadResolution(12);

    analogSetPinAttenuation(
        ADC_PIN,
        ADC_11db
    );

    hardStopOutputs();

    uint32_t now = millis();

    lastCmd = now;
    lastControl = now;
    lastBattery = now - BATTERY_MS;

    Serial.println("ESP32_READY");
}

// ---------------- MAIN LOOP ----------------

void loop() {

    readSerial();

    sampleBattery();

    rampMotors();

    updateAuxiliaryMotors();

    updateBuzzer();

    telemetry();
}
