/*
  Caterpillar Robot - ESP32-S3 Motor Controller + 6S LiPo Low-Battery Buzzer
  Arduino-ESP32 core 3.x

  Jetson Nano USB CDC serial: 115200 baud
  Command protocol (newline terminated):
    M,speed1,speed2,speed3,speed4   speed range: -100..100
    S                              stop all motors

  Hardware (current 4-motor configuration):
    Cytron MDD30A x2 (PWM/DIR mode; one motor channel per motor)
    PWM pins: GPIO 10, 11, 12, 13
    DIR pins: GPIO 4, 5, 6, 7
    Battery ADC: GPIO 3
    Buzzer driver control: GPIO 20

  Battery divider:
    Battery + -> 80k ohm -> GPIO3 -> 10k ohm -> Battery -
    ESP32 GND must connect to battery negative.
    Divider ratio = (100k + 10k) / 10k = 11.0
    For a 6S LiPo (25.2 V full), ADC input is approx 2.80 V.

  SAFETY:
    - Do NOT connect a high-current 2-wire buzzer directly to GPIO20.
      Use a suitable transistor/MOSFET driver and a resistor; GPIO20 is its control.
    - Motor driver power must be separate from ESP32 logic power, with common ground.
    - 22.2 V is the configured warning threshold, not a motor cut-off threshold.
*/

#include <Arduino.h>
#include <math.h>

// ---------------- Serial ----------------
static constexpr uint32_t SERIAL_BAUD = 115200;
static constexpr uint32_t COMMAND_TIMEOUT_MS = 300;

// ---------------- Motor configuration ----------------
static constexpr uint8_t MOTOR_COUNT = 4;
static const uint8_t PWM_PINS[MOTOR_COUNT] = {10, 11, 12, 13};
static const uint8_t DIR_PINS[MOTOR_COUNT] = {4, 5, 6, 7};

static constexpr uint32_t PWM_FREQUENCY_HZ = 20000;
static constexpr uint8_t PWM_RESOLUTION_BITS = 10;
static constexpr uint16_t PWM_MAX_DUTY = (1U << PWM_RESOLUTION_BITS) - 1U;

// Set true if the physical motor direction is reversed relative to the desired
// robot forward direction. Adjust per motor after a safe wheels-off-ground test.
static const bool MOTOR_INVERT[MOTOR_COUNT] = {false, false, false, false};

// ---------------- Battery monitor ----------------
static constexpr uint8_t BATTERY_ADC_PIN = 3;
static constexpr float DIVIDER_RATIO = 11.0f;        // 100k top + 10k bottom
static constexpr float LOW_BATTERY_VOLTAGE = 22.2f;
static constexpr float BATTERY_RECOVERY_VOLTAGE = 22.6f; // hysteresis to prevent chatter
static constexpr uint32_t BATTERY_SAMPLE_INTERVAL_MS = 250;
static constexpr uint8_t ADC_SAMPLES = 16;

// Small calibration multiplier. Leave 1.000 initially; calibrate against a
// multimeter reading at the battery terminals if necessary.
static constexpr float BATTERY_CALIBRATION = 1.000f;

// ---------------- Buzzer ----------------
static constexpr uint8_t BUZZER_PIN = 20;
// The code assumes GPIO HIGH activates the transistor/buzzer driver.
static constexpr bool BUZZER_ACTIVE_HIGH = true;
static constexpr uint32_t LOW_BATTERY_BEEP_ON_MS = 180;
static constexpr uint32_t LOW_BATTERY_BEEP_OFF_MS = 820;

// ---------------- Runtime state ----------------
int16_t motorCommand[MOTOR_COUNT] = {0, 0, 0, 0};
uint32_t lastValidCommandMs = 0;
uint32_t lastBatterySampleMs = 0;
uint32_t lastTelemetryMs = 0;
float batteryVoltage = 0.0f;
bool batteryVoltageValid = false;
bool lowBattery = false;
bool buzzerOn = false;

char commandBuffer[96];
size_t commandLength = 0;

// ---------------- Helpers ----------------
void setBuzzer(bool on) {
  buzzerOn = on;
  const uint8_t level = (on == BUZZER_ACTIVE_HIGH) ? HIGH : LOW;
  digitalWrite(BUZZER_PIN, level);
}

void stopAllMotors() {
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    motorCommand[i] = 0;
    ledcWrite(PWM_PINS[i], 0);
  }
}

void setMotor(uint8_t index, int16_t speedPercent) {
  if (index >= MOTOR_COUNT) return;

  speedPercent = constrain(speedPercent, -100, 100);
  if (MOTOR_INVERT[index]) speedPercent = -speedPercent;

  if (speedPercent == 0) {
    motorCommand[index] = 0;
    ledcWrite(PWM_PINS[index], 0);
    return;
  }

  // DIR polarity convention: HIGH for positive, LOW for negative.
  digitalWrite(DIR_PINS[index], (speedPercent > 0) ? HIGH : LOW);

  const uint16_t magnitude = (uint16_t)abs(speedPercent);
  const uint16_t duty = (uint16_t)((magnitude * PWM_MAX_DUTY) / 100U);
  motorCommand[index] = speedPercent;
  ledcWrite(PWM_PINS[index], duty);
}

bool parseMotorCommand(char *line) {
  // Expected exact shape: M,s1,s2,s3,s4
  if (line[0] != 'M' || line[1] != ',') return false;

  int values[MOTOR_COUNT];
  char *cursor = line + 2;

  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    char *end = nullptr;
    long value = strtol(cursor, &end, 10);
    if (end == cursor) return false;

    values[i] = (int)constrain(value, -100L, 100L);

    if (i < MOTOR_COUNT - 1) {
      if (*end != ',') return false;
      cursor = end + 1;
    } else {
      // Reject trailing non-whitespace characters.
      while (*end == ' ' || *end == '\t' || *end == '\r') ++end;
      if (*end != '\0') return false;
    }
  }

  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    setMotor(i, (int16_t)values[i]);
  }

  lastValidCommandMs = millis();
  return true;
}

void handleCommandLine(char *line) {
  // Trim leading whitespace.
  while (*line == ' ' || *line == '\t') ++line;
  if (*line == '\0') return;

  if (strcmp(line, "S") == 0) {
    stopAllMotors();
    lastValidCommandMs = millis();
    return;
  }

  if (parseMotorCommand(line)) {
    return;
  }

  // Unknown or malformed command: leave current outputs unchanged.
  // The watchdog will stop motors if valid commands cease.
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();

    if (c == '\n') {
      commandBuffer[commandLength] = '\0';
      handleCommandLine(commandBuffer);
      commandLength = 0;
    } else if (c != '\r') {
      if (commandLength < sizeof(commandBuffer) - 1) {
        commandBuffer[commandLength++] = c;
      } else {
        // Overflow: discard this line to avoid parsing a truncated command.
        commandLength = 0;
      }
    }
  }
}

void updateBatteryMonitor() {
  const uint32_t now = millis();
  if (now - lastBatterySampleMs < BATTERY_SAMPLE_INTERVAL_MS) return;
  lastBatterySampleMs = now;

  uint32_t totalMilliVolts = 0;
  for (uint8_t i = 0; i < ADC_SAMPLES; ++i) {
    totalMilliVolts += (uint32_t)analogReadMilliVolts(BATTERY_ADC_PIN);
    delayMicroseconds(150);
  }

  const float adcVolts = (totalMilliVolts / (float)ADC_SAMPLES) / 1000.0f;
  batteryVoltage = adcVolts * DIVIDER_RATIO * BATTERY_CALIBRATION;
  batteryVoltageValid = (adcVolts > 0.05f && batteryVoltage < 35.0f);

  if (!batteryVoltageValid) {
    // Invalid reading: do not assert a low-battery state from a disconnected
    // divider. Emit invalid telemetry so the host can detect it.
    lowBattery = false;
    return;
  }

  if (!lowBattery && batteryVoltage <= LOW_BATTERY_VOLTAGE) {
    lowBattery = true;
  } else if (lowBattery && batteryVoltage >= BATTERY_RECOVERY_VOLTAGE) {
    lowBattery = false;
  }
}

void updateBuzzer() {
  if (!lowBattery || !batteryVoltageValid) {
    if (buzzerOn) setBuzzer(false);
    return;
  }

  // Repeating short beep while battery remains below warning threshold.
  const uint32_t cycle = LOW_BATTERY_BEEP_ON_MS + LOW_BATTERY_BEEP_OFF_MS;
  const uint32_t phase = millis() % cycle;
  const bool shouldBeOn = (phase < LOW_BATTERY_BEEP_ON_MS);

  if (shouldBeOn != buzzerOn) setBuzzer(shouldBeOn);
}

void sendBatteryTelemetry() {
  const uint32_t now = millis();
  if (now - lastTelemetryMs < 1000) return;
  lastTelemetryMs = now;

  if (batteryVoltageValid) {
    Serial.printf("BATT,%.2f,%s\n", batteryVoltage, lowBattery ? "LOW" : "OK");
  } else {
    Serial.println("BATT,INVALID");
  }
}

void setup() {
  // USB CDC serial (ensure "USB CDC On Boot" is enabled in Arduino IDE
  // for ESP32-S3 when using the native USB connector).
  Serial.begin(SERIAL_BAUD);

  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    pinMode(DIR_PINS[i], OUTPUT);
    digitalWrite(DIR_PINS[i], LOW);

    // Arduino-ESP32 core 3.x API: attach PWM to pin with frequency/resolution.
    const bool attached = ledcAttach(PWM_PINS[i], PWM_FREQUENCY_HZ,
                                     PWM_RESOLUTION_BITS);
    if (!attached) {
      // Fail-safe: keep this motor output disabled if PWM setup fails.
      pinMode(PWM_PINS[i], OUTPUT);
      digitalWrite(PWM_PINS[i], LOW);
    }
    ledcWrite(PWM_PINS[i], 0);
  }

  pinMode(BUZZER_PIN, OUTPUT);
  setBuzzer(false);

  pinMode(BATTERY_ADC_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(BATTERY_ADC_PIN, ADC_11db);

  stopAllMotors();
  lastValidCommandMs = millis();
  lastBatterySampleMs = millis() - BATTERY_SAMPLE_INTERVAL_MS;

  Serial.println("ESP32_READY");
}

void loop() {
  readSerialCommands();

  const uint32_t now = millis();
  if (now - lastValidCommandMs > COMMAND_TIMEOUT_MS) {
    stopAllMotors();
  }

  updateBatteryMonitor();
  updateBuzzer();
  sendBatteryTelemetry();
}
