#include <Servo.h>

// Servo pin mapping:
// base, left-motor actuator, right-motor actuator, gripper
static const uint8_t PIN_BASE = 8;
static const uint8_t PIN_SHOULDER = 9;
static const uint8_t PIN_ELBOW = 10;
static const uint8_t PIN_GRIPPER = 11;

static const int HOME_BASE = 90;
static const int HOME_SHOULDER = 90;
static const int HOME_ELBOW = 90;
static const int HOME_GRIPPER = 90;

Servo servoBase;
Servo servoShoulder;
Servo servoElbow;
Servo servoGripper;

int posBase = HOME_BASE;
int posShoulder = HOME_SHOULDER;
int posElbow = HOME_ELBOW;
int posGripper = HOME_GRIPPER;

static const size_t LINE_BUF_SIZE = 64;
char lineBuf[LINE_BUF_SIZE];
size_t lineLen = 0;

float quinticBlend(float u) {
  return 10.0f * u * u * u - 15.0f * u * u * u * u + 6.0f * u * u * u * u * u;
}

int clampAngle(int angle) {
  if (angle < 0) return 0;
  if (angle > 180) return 180;
  return angle;
}

int clampForPin(uint8_t pin, int angle) {
  angle = clampAngle(angle);
  if (pin == PIN_BASE) return angle;  // 0..180
  if (pin == PIN_SHOULDER) return constrain(angle, 75, 180);
  if (pin == PIN_ELBOW) return constrain(angle, 0, 135);
  if (pin == PIN_GRIPPER) return constrain(angle, 60, 100);  // 60=open, 100=close
  return angle;
}

void writeServoByPin(uint8_t pin, int angle) {
  angle = clampForPin(pin, angle);
  if (pin == PIN_BASE) {
    posBase = angle;
    servoBase.write(angle);
  } else if (pin == PIN_SHOULDER) {
    posShoulder = angle;
    servoShoulder.write(angle);
  } else if (pin == PIN_ELBOW) {
    posElbow = angle;
    servoElbow.write(angle);
  } else if (pin == PIN_GRIPPER) {
    posGripper = angle;
    servoGripper.write(angle);
  }
}

void moveToPoseSmooth(int base, int shoulder, int elbow, int gripper, int durationMs) {
  base = clampForPin(PIN_BASE, base);
  shoulder = clampForPin(PIN_SHOULDER, shoulder);
  elbow = clampForPin(PIN_ELBOW, elbow);
  gripper = clampForPin(PIN_GRIPPER, gripper);
  durationMs = constrain(durationMs, 80, 8000);

  int startBase = posBase;
  int startShoulder = posShoulder;
  int startElbow = posElbow;
  int startGripper = posGripper;

  int steps = max(2, durationMs / 20);
  for (int i = 0; i <= steps; ++i) {
    float u = (float)i / (float)steps;
    float b = quinticBlend(u);

    int curBase = (int)round(startBase + (base - startBase) * b);
    int curShoulder = (int)round(startShoulder + (shoulder - startShoulder) * b);
    int curElbow = (int)round(startElbow + (elbow - startElbow) * b);
    int curGripper = (int)round(startGripper + (gripper - startGripper) * b);

    servoBase.write(curBase);
    servoShoulder.write(curShoulder);
    servoElbow.write(curElbow);
    servoGripper.write(curGripper);

    posBase = curBase;
    posShoulder = curShoulder;
    posElbow = curElbow;
    posGripper = curGripper;

    delay(durationMs / steps);
  }
}

void goHome() {
  moveToPoseSmooth(HOME_BASE, HOME_SHOULDER, HOME_ELBOW, HOME_GRIPPER, 700);
}

void handleCommand(char *line) {
  // Commands:
  // PING
  // HOME
  // S,<pin>,<angle>
  // POSE,<base>,<shoulder>,<elbow>,<gripper>,<duration_ms>

  if (strcmp(line, "PING") == 0) {
    Serial.println("PONG");
    return;
  }

  if (strcmp(line, "HOME") == 0) {
    goHome();
    Serial.println("OK");
    return;
  }

  if (strncmp(line, "S,", 2) == 0) {
    char *token = strtok(line + 2, ",");
    if (!token) {
      Serial.println("ERR");
      return;
    }
    int pin = atoi(token);

    token = strtok(NULL, ",");
    if (!token) {
      Serial.println("ERR");
      return;
    }
    int angle = atoi(token);

    writeServoByPin((uint8_t)pin, angle);
    Serial.println("OK");
    return;
  }

  if (strncmp(line, "POSE,", 5) == 0) {
    char *token = strtok(line + 5, ",");
    if (!token) {
      Serial.println("ERR");
      return;
    }
    int base = atoi(token);

    token = strtok(NULL, ",");
    if (!token) {
      Serial.println("ERR");
      return;
    }
    int shoulder = atoi(token);

    token = strtok(NULL, ",");
    if (!token) {
      Serial.println("ERR");
      return;
    }
    int elbow = atoi(token);

    token = strtok(NULL, ",");
    if (!token) {
      Serial.println("ERR");
      return;
    }
    int gripper = atoi(token);

    token = strtok(NULL, ",");
    if (!token) {
      Serial.println("ERR");
      return;
    }
    int durationMs = atoi(token);

    moveToPoseSmooth(base, shoulder, elbow, gripper, durationMs);
    Serial.println("OK");
    return;
  }

  Serial.println("ERR");
}

void setup() {
  Serial.begin(115200);

  servoBase.attach(PIN_BASE);
  servoShoulder.attach(PIN_SHOULDER);
  servoElbow.attach(PIN_ELBOW);
  servoGripper.attach(PIN_GRIPPER);

  goHome();
  Serial.println("READY");
}

void loop() {
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();

    if (ch == '\n' || ch == '\r') {
      if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        handleCommand(lineBuf);
        lineLen = 0;
      }
    } else if (lineLen < LINE_BUF_SIZE - 1) {
      lineBuf[lineLen++] = ch;
    } else {
      // Overflow guard: reset buffer.
      lineLen = 0;
    }
  }
}
