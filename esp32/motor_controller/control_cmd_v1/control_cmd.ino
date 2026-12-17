
/*
  ESP32-S3 + 2 x Cytron MDD30A
  Arduino-ESP32 core 3.x
  Serial: 115200 baud

  Command: M,speed1,speed2,speed3,speed4
  Speed range: -100 to +100
  Stop command: S
*/

const int PWM_PINS[4] = {10, 11, 12, 13};
const int DIR_PINS[4] = {4, 5, 6, 7};

const int PWM_FREQ = 20000;
const int PWM_RESOLUTION = 10;
const int PWM_MAX = 1023;

const unsigned long WATCHDOG_MS = 500;

unsigned long lastCommandTime = 0;
String inputLine = "";

void stopAllMotors() {
  for (int i = 0; i < 4; i++) {
    ledcWrite(PWM_PINS[i], 0);
  }
}

void setMotor(int index, int speed) {
  speed = constrain(speed, -100, 100);

  // Adjust direction polarity if a motor runs backwards.
  digitalWrite(DIR_PINS[index], speed >= 0 ? HIGH : LOW);

  int duty = map(abs(speed), 0, 100, 0, PWM_MAX);
  ledcWrite(PWM_PINS[index], duty);
}

void processCommand(String command) {
  command.trim();

  if (command == "S") {
    stopAllMotors();
    lastCommandTime = millis();
    return;
  }

  if (!command.startsWith("M,")) return;

  int values[4];
  int start = 2;

  for (int i = 0; i < 4; i++) {
    int comma = command.indexOf(',', start);
    String value;

    if (i == 3) {
      value = command.substring(start);
    } else {
      if (comma < 0) return;
      value = command.substring(start, comma);
    }

    // Reject empty or malformed values.
    if (value.length() == 0) return;

    for (unsigned int j = 0; j < value.length(); j++) {
      if (j == 0 && (value[j] == '-' || value[j] == '+')) continue;
      if (!isDigit(value[j])) return;
    }

    values[i] = constrain(value.toInt(), -100, 100);
    start = comma + 1;
  }

  for (int i = 0; i < 4; i++) {
    setMotor(i, values[i]);
  }

  lastCommandTime = millis();
}

void setup() {
  Serial.begin(115200);

  for (int i = 0; i < 4; i++) {
    pinMode(DIR_PINS[i], OUTPUT);
    digitalWrite(DIR_PINS[i], LOW);

    if (!ledcAttach(PWM_PINS[i], PWM_FREQ, PWM_RESOLUTION)) {
      stopAllMotors();
      Serial.println("PWM initialization failed!");
      while (true) delay(1000);
    }
  }

  stopAllMotors();
  lastCommandTime = millis();

  Serial.println("ESP32-S3 READY");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n') {
      processCommand(inputLine);
      inputLine = "";
    } else if (c != '\r') {
      if (inputLine.length() < 80) {
        inputLine += c;
      } else {
        inputLine = "";
        stopAllMotors();
      }
    }
  }

  if (millis() - lastCommandTime > WATCHDOG_MS) {
    stopAllMotors();
  }
}
