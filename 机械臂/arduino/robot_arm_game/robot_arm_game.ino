// Robot Arm Programming Game - Arduino UNO Firmware (PCA9685 version)
// Hardware: 3x joints + wrist + gripper on PCA9685, 3x IR bins, 1x ultrasonic pass sensor
// Serial protocol (newline-delimited):
//   PC -> UNO:
//     POSE a1 a2 a3 g speed_ms [wrist] [gripper_angle]
//     ANGLE a1
//     SETWRIST wrist
//     CALIB servomin servomax
//     PULSE channel value
//     STOP
//     PING
//   UNO -> PC:
//     READY
//     BIN <id> <state>
//     PASS +1
//     PASS_CM <cm>   (optional telemetry)
//     CALIB <min> <max>
//     PULSE <ch> <value>
//     POSE_DONE
//     ERR <message>

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// ---------------------- PCA9685 channel mapping (EDIT THESE) ----------------------
// Wiring provided by user:
// gripper=0, forearm(J3)=1, upper-arm(J2)=2, waist(J1)=3, wrist=4
static const uint8_t CH_GRIPPER = 0;
static const uint8_t CH_J3 = 1;
static const uint8_t CH_J2 = 2;
static const uint8_t CH_J1 = 3;
static const uint8_t CH_WRIST = 4;

// ---------------------- Sensor pins ----------------------
static const uint8_t PIN_BIN1_IR = A0;
static const uint8_t PIN_BIN2_IR = A1;
static const uint8_t PIN_BIN3_IR = A2;
static const uint8_t PIN_TRIG_PASS = 10;
static const uint8_t PIN_ECHO_PASS = 11;

// ---------------------- Servo limits / calibration ----------------------
static const int SERVO_MIN_DEG = 0;
static const int SERVO_MAX_DEG = 180;
static const int PULSE_MIN_LIMIT = 50;
static const int PULSE_MAX_LIMIT = 1000;

// Defaults compatible with your web UI.
static int servoPulseMin = 100;
static int servoPulseMax = 510;

static const int GRIPPER_OPEN_DEG = 70;
static const int GRIPPER_CLOSE_DEG = 100;
static int fixedWristDeg = 45;

// ---------------------- Sensor thresholds ----------------------
static const int BIN_NEAR_ADC_MIN = 240;
static const int BIN_DELTA_ON_ADC = 45;
static const int BIN_DELTA_OFF_ADC = 25;
static const uint8_t BIN_CONSEC_ON = 3;
static const uint8_t BIN_CONSEC_OFF = 3;

static const float PASS_MIN_VALID_CM = 2.5f;
static const float PASS_MAX_VALID_CM = 250.0f;
static const float PASS_BASELINE_ALPHA = 0.04f;
static const float PASS_DELTA_ON_CM = 6.0f;
static const float PASS_DELTA_OFF_CM = 3.5f;
static const uint8_t PASS_CONSEC_ON = 3;
static const uint8_t PASS_CONSEC_OFF = 3;

// ---------------------- Timing ----------------------
static const unsigned long US_TIMEOUT_US = 10000UL;
static const unsigned long SENSOR_PERIOD_MS = 80UL;
static const unsigned long PASS_REFRACTORY_MS = 400UL;
static const unsigned long PASS_CM_REPORT_INTERVAL_MS = 500UL;
static const bool ENABLE_PASS_CM_TELEMETRY = false;

// ---------------------- Globals ----------------------
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

int curA1 = 90;
int curA2 = 90;
int curA3 = 90;
int curWrist = 45;
int curGripperDeg = GRIPPER_OPEN_DEG;

volatile bool stopRequested = false;

struct USensor {
  uint8_t trig;
  uint8_t echo;
  float lastCm;
  bool lastState;
  float baselineCm;
  bool baselineInited;
  uint8_t onCount;
  uint8_t offCount;
};

USensor usPass{PIN_TRIG_PASS, PIN_ECHO_PASS, 999.0f, false, 0.0f, false, 0, 0};

bool binState1 = false;
bool binState2 = false;
bool binState3 = false;

int binAdc1 = 0;
int binAdc2 = 0;
int binAdc3 = 0;

float binBase1 = 0.0f;
float binBase2 = 0.0f;
float binBase3 = 0.0f;
bool binBaseInited1 = false;
bool binBaseInited2 = false;
bool binBaseInited3 = false;
uint8_t binOnCount1 = 0;
uint8_t binOnCount2 = 0;
uint8_t binOnCount3 = 0;
uint8_t binOffCount1 = 0;
uint8_t binOffCount2 = 0;
uint8_t binOffCount3 = 0;

unsigned long lastSensorMs = 0;
unsigned long lastPassMs = 0;
unsigned long lastPassCmReportMs = 0;

String rxLine;

// ---------------------- Helpers ----------------------
static int clampDeg(int v) {
  if (v < SERVO_MIN_DEG) return SERVO_MIN_DEG;
  if (v > SERVO_MAX_DEG) return SERVO_MAX_DEG;
  return v;
}

static int clampPulse(int v) {
  if (v < 0) return 0;
  if (v > 4095) return 4095;
  return v;
}

static int angleToPulseCount(int deg) {
  deg = clampDeg(deg);
  long span = (long)servoPulseMax - (long)servoPulseMin;
  long pulse = (long)servoPulseMin + (span * (long)deg) / 180L;
  return clampPulse((int)pulse);
}

static void setChannelByAngle(uint8_t channel, int deg) {
  pwm.setPWM(channel, 0, angleToPulseCount(deg));
}

static void writePoseNow(int a1, int a2, int a3, int wristDeg, int gripperDeg) {
  a1 = clampDeg(a1);
  a2 = clampDeg(a2);
  a3 = clampDeg(a3);
  wristDeg = clampDeg(wristDeg);
  gripperDeg = clampDeg(gripperDeg);

  setChannelByAngle(CH_J1, a1);
  setChannelByAngle(CH_J2, a2);
  setChannelByAngle(CH_J3, a3);
  setChannelByAngle(CH_WRIST, wristDeg);
  setChannelByAngle(CH_GRIPPER, gripperDeg);

  curA1 = a1;
  curA2 = a2;
  curA3 = a3;
  curWrist = wristDeg;
  curGripperDeg = gripperDeg;
}

static float readDistanceCm(uint8_t trigPin, uint8_t echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long dur = pulseIn(echoPin, HIGH, US_TIMEOUT_US);
  if (dur == 0) return 999.0f;
  return (float)dur / 58.2f;
}

static int readAnalogAvg(uint8_t pin, uint8_t samples = 5) {
  long sum = 0;
  for (uint8_t i = 0; i < samples; i++) {
    sum += analogRead(pin);
    delayMicroseconds(250);
  }
  return (int)(sum / samples);
}

static float readDistanceCmAvg(uint8_t trigPin, uint8_t echoPin, uint8_t samples = 3) {
  float sum = 0.0f;
  uint8_t valid = 0;
  for (uint8_t i = 0; i < samples; i++) {
    float cm = readDistanceCm(trigPin, echoPin);
    if (cm < 900.0f) {
      sum += cm;
      valid++;
    }
    delayMicroseconds(300);
  }
  if (valid == 0) return 999.0f;
  return sum / (float)valid;
}

static bool updateBinPresenceRobust(
  int adc,
  bool &state,
  float &base,
  bool &baseInited,
  uint8_t &onCount,
  uint8_t &offCount
) {
  if (!baseInited) {
    base = (float)adc;
    baseInited = true;
  }

  if (!state) {
    base = 0.92f * base + 0.08f * (float)adc;
  }

  int onTh = (int)base + BIN_DELTA_ON_ADC;
  if (onTh < BIN_NEAR_ADC_MIN) onTh = BIN_NEAR_ADC_MIN;

  int offTh = (int)base + BIN_DELTA_OFF_ADC;
  int minOff = BIN_NEAR_ADC_MIN - 20;
  if (offTh < minOff) offTh = minOff;

  if (!state) {
    if (adc >= onTh) {
      if (onCount < 255) onCount++;
      offCount = 0;
      if (onCount >= BIN_CONSEC_ON) {
        state = true;
        onCount = 0;
        offCount = 0;
        return true;
      }
    } else {
      onCount = 0;
    }
  } else {
    if (adc <= offTh) {
      if (offCount < 255) offCount++;
      onCount = 0;
      if (offCount >= BIN_CONSEC_OFF) {
        state = false;
        onCount = 0;
        offCount = 0;
        base = (float)adc;
        return true;
      }
    } else {
      offCount = 0;
    }
  }

  return false;
}

static void pollStopFromSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      rxLine.trim();
      if (rxLine.length() > 0 && rxLine == "STOP") {
        stopRequested = true;
      }
      rxLine = "";
    } else if (c != '\r') {
      if (rxLine.length() < 160) rxLine += c;
    }
  }
}

static void updateSensors() {
  binAdc1 = readAnalogAvg(PIN_BIN1_IR);
  if (updateBinPresenceRobust(binAdc1, binState1, binBase1, binBaseInited1, binOnCount1, binOffCount1)) {
    Serial.print("BIN 1 ");
    Serial.println(binState1 ? 1 : 0);
  }

  binAdc2 = readAnalogAvg(PIN_BIN2_IR);
  if (updateBinPresenceRobust(binAdc2, binState2, binBase2, binBaseInited2, binOnCount2, binOffCount2)) {
    Serial.print("BIN 2 ");
    Serial.println(binState2 ? 1 : 0);
  }

  binAdc3 = readAnalogAvg(PIN_BIN3_IR);
  if (updateBinPresenceRobust(binAdc3, binState3, binBase3, binBaseInited3, binOnCount3, binOffCount3)) {
    Serial.print("BIN 3 ");
    Serial.println(binState3 ? 1 : 0);
  }

  usPass.lastCm = readDistanceCmAvg(usPass.trig, usPass.echo, 3);
  unsigned long now = millis();
  if (ENABLE_PASS_CM_TELEMETRY && (now - lastPassCmReportMs >= PASS_CM_REPORT_INTERVAL_MS)) {
    lastPassCmReportMs = now;
    Serial.print("PASS_CM ");
    Serial.println(usPass.lastCm, 2);
  }

  bool valid = (usPass.lastCm >= PASS_MIN_VALID_CM && usPass.lastCm <= PASS_MAX_VALID_CM);
  if (valid && !usPass.baselineInited) {
    usPass.baselineCm = usPass.lastCm;
    usPass.baselineInited = true;
  }

  if (valid && usPass.baselineInited && !usPass.lastState) {
    usPass.baselineCm = (1.0f - PASS_BASELINE_ALPHA) * usPass.baselineCm + PASS_BASELINE_ALPHA * usPass.lastCm;
  }

  bool shouldBlock = false;
  bool shouldRelease = false;
  if (valid && usPass.baselineInited) {
    float onTh = usPass.baselineCm - PASS_DELTA_ON_CM;
    float offTh = usPass.baselineCm - PASS_DELTA_OFF_CM;
    shouldBlock = (usPass.lastCm <= onTh);
    shouldRelease = (usPass.lastCm >= offTh);
  }

  if (!usPass.lastState) {
    if (shouldBlock) {
      if (usPass.onCount < 255) usPass.onCount++;
      usPass.offCount = 0;
    } else {
      usPass.onCount = 0;
    }
  } else {
    if (!valid || shouldRelease) {
      if (usPass.offCount < 255) usPass.offCount++;
      usPass.onCount = 0;
    } else {
      usPass.offCount = 0;
    }
  }

  if (!usPass.lastState && usPass.onCount >= PASS_CONSEC_ON) {
    usPass.lastState = true;
    usPass.onCount = 0;
    usPass.offCount = 0;
    if (now - lastPassMs >= PASS_REFRACTORY_MS) {
      lastPassMs = now;
      Serial.println("PASS +1");
    }
  }

  if (usPass.lastState && usPass.offCount >= PASS_CONSEC_OFF) {
    usPass.lastState = false;
    usPass.onCount = 0;
    usPass.offCount = 0;
  }
}

static bool parseIntToken(const String &tok, int &out) {
  if (tok.length() == 0) return false;
  char *endptr = nullptr;
  long v = strtol(tok.c_str(), &endptr, 10);
  if (endptr == tok.c_str()) return false;
  out = (int)v;
  return true;
}

static bool isPlainIntegerLine(const String &s) {
  if (s.length() == 0) return false;
  int i = 0;
  if (s.charAt(0) == '+' || s.charAt(0) == '-') {
    if (s.length() == 1) return false;
    i = 1;
  }
  for (; i < s.length(); i++) {
    char c = s.charAt(i);
    if (c < '0' || c > '9') return false;
  }
  return true;
}

static int splitTokens(const String &s, String toks[], int maxTokens) {
  int n = 0;
  int i = 0;
  int len = s.length();
  while (i < len && n < maxTokens) {
    while (i < len && s.charAt(i) == ' ') i++;
    if (i >= len) break;
    int j = i;
    while (j < len && s.charAt(j) != ' ') j++;
    toks[n++] = s.substring(i, j);
    i = j + 1;
  }
  return n;
}

static void executePose(int a1, int a2, int a3, int g, int speedMs, int wristDeg, int gripperAngleDeg) {
  a1 = clampDeg(a1);
  a2 = clampDeg(a2);
  a3 = clampDeg(a3);
  wristDeg = clampDeg(wristDeg);
  g = (g == 0) ? 0 : 1;
  if (speedMs < 0) speedMs = 0;
  if (speedMs > 20000) speedMs = 20000;

  int targetGripperDeg = gripperAngleDeg;
  if (targetGripperDeg < 0) {
    targetGripperDeg = (g == 0) ? GRIPPER_OPEN_DEG : GRIPPER_CLOSE_DEG;
  }
  targetGripperDeg = clampDeg(targetGripperDeg);

  stopRequested = false;

  const int startA1 = curA1;
  const int startA2 = curA2;
  const int startA3 = curA3;
  const int startW = curWrist;
  const int startG = curGripperDeg;

  unsigned long startMs = millis();
  unsigned long endMs = startMs + (unsigned long)speedMs;

  if (speedMs == 0) {
    writePoseNow(a1, a2, a3, wristDeg, targetGripperDeg);
    Serial.println("POSE_DONE");
    return;
  }

  while (true) {
    pollStopFromSerial();
    if (stopRequested) {
      Serial.println("ERR STOPPED");
      return;
    }

    unsigned long now = millis();
    if (now - lastSensorMs >= SENSOR_PERIOD_MS) {
      lastSensorMs = now;
      updateSensors();
    }

    if (now >= endMs) break;

    float t = (float)(now - startMs) / (float)speedMs;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;

    int na1 = startA1 + (int)((a1 - startA1) * t);
    int na2 = startA2 + (int)((a2 - startA2) * t);
    int na3 = startA3 + (int)((a3 - startA3) * t);
    int nw = startW + (int)((wristDeg - startW) * t);
    int ng = (t < 0.8f) ? startG : targetGripperDeg;

    writePoseNow(na1, na2, na3, nw, ng);
    delay(20);
  }

  writePoseNow(a1, a2, a3, wristDeg, targetGripperDeg);
  Serial.println("POSE_DONE");
}

static void handleLine(const String &line) {
  if (line.length() == 0) return;

  if (isPlainIntegerLine(line)) {
    int a = 0;
    if (parseIntToken(line, a)) {
      a = clampDeg(a);
      writePoseNow(a, curA2, curA3, curWrist, curGripperDeg);
    }
    return;
  }

  if (line == "STOP") {
    stopRequested = true;
    return;
  }

  if (line == "PING") {
    Serial.println("READY");
    return;
  }

  if (line.startsWith("ANGLE ")) {
    String tok = line.substring(6);
    tok.trim();
    int a = 0;
    if (!parseIntToken(tok, a)) {
      Serial.println("ERR ANGLE_PARSE");
      return;
    }
    a = clampDeg(a);
    writePoseNow(a, curA2, curA3, curWrist, curGripperDeg);
    return;
  }

  if (line.startsWith("SETWRIST ")) {
    String tok = line.substring(9);
    tok.trim();
    int w = 0;
    if (!parseIntToken(tok, w)) {
      Serial.println("ERR SETWRIST_PARSE");
      return;
    }
    fixedWristDeg = clampDeg(w);
    writePoseNow(curA1, curA2, curA3, fixedWristDeg, curGripperDeg);
    Serial.print("SETWRIST ");
    Serial.println(fixedWristDeg);
    return;
  }

  if (line.startsWith("CALIB ")) {
    String rest = line.substring(6);
    rest.trim();
    String toks[2];
    int n = splitTokens(rest, toks, 2);
    if (n < 2) {
      Serial.println("ERR CALIB_ARGS");
      return;
    }

    int pmin = 0;
    int pmax = 0;
    if (!parseIntToken(toks[0], pmin) || !parseIntToken(toks[1], pmax)) {
      Serial.println("ERR CALIB_PARSE");
      return;
    }

    if (pmin < PULSE_MIN_LIMIT) pmin = PULSE_MIN_LIMIT;
    if (pmin > PULSE_MAX_LIMIT) pmin = PULSE_MAX_LIMIT;
    if (pmax < PULSE_MIN_LIMIT) pmax = PULSE_MIN_LIMIT;
    if (pmax > PULSE_MAX_LIMIT) pmax = PULSE_MAX_LIMIT;
    if (pmax <= pmin) {
      Serial.println("ERR CALIB_RANGE");
      return;
    }

    servoPulseMin = pmin;
    servoPulseMax = pmax;
    writePoseNow(curA1, curA2, curA3, curWrist, curGripperDeg);

    Serial.print("CALIB ");
    Serial.print(servoPulseMin);
    Serial.print(' ');
    Serial.println(servoPulseMax);
    return;
  }

  if (line.startsWith("PULSE ")) {
    String rest = line.substring(6);
    rest.trim();
    String toks[2];
    int n = splitTokens(rest, toks, 2);
    if (n < 2) {
      Serial.println("ERR PULSE_ARGS");
      return;
    }

    int channel = 0;
    int pulse = 0;
    if (!parseIntToken(toks[0], channel) || !parseIntToken(toks[1], pulse)) {
      Serial.println("ERR PULSE_PARSE");
      return;
    }

    if (channel < 0) channel = 0;
    if (channel > 15) channel = 15;
    pulse = clampPulse(pulse);
    pwm.setPWM((uint8_t)channel, 0, pulse);

    Serial.print("PULSE ");
    Serial.print(channel);
    Serial.print(' ');
    Serial.println(pulse);
    return;
  }

  if (line.startsWith("POSE ")) {
    String rest = line.substring(5);
    rest.trim();

    String toks[7];
    int tokCount = splitTokens(rest, toks, 7);
    if (tokCount < 5) {
      Serial.println("ERR POSE_ARGS");
      return;
    }

    int a1 = 0, a2 = 0, a3 = 0, g = 0, speedMs = 0;
    if (!parseIntToken(toks[0], a1) ||
        !parseIntToken(toks[1], a2) ||
        !parseIntToken(toks[2], a3) ||
        !parseIntToken(toks[3], g) ||
        !parseIntToken(toks[4], speedMs)) {
      Serial.println("ERR POSE_PARSE");
      return;
    }

    int wristDeg = fixedWristDeg;
    if (tokCount >= 6) {
      if (!parseIntToken(toks[5], wristDeg)) {
        Serial.println("ERR WRIST_PARSE");
        return;
      }
      wristDeg = clampDeg(wristDeg);
    }

    int gripperAngleDeg = -1;
    if (tokCount >= 7) {
      if (!parseIntToken(toks[6], gripperAngleDeg)) {
        Serial.println("ERR GRIPPER_PARSE");
        return;
      }
      gripperAngleDeg = clampDeg(gripperAngleDeg);
    }

    executePose(a1, a2, a3, g, speedMs, wristDeg, gripperAngleDeg);
    return;
  }

  Serial.println("ERR UNKNOWN");
}

void setup() {
  Serial.begin(9600);

  Wire.begin();
  pwm.begin();
  pwm.setPWMFreq(50);
  delay(10);

  pinMode(PIN_BIN1_IR, INPUT);
  pinMode(PIN_BIN2_IR, INPUT);
  pinMode(PIN_BIN3_IR, INPUT);
  pinMode(usPass.trig, OUTPUT);
  pinMode(usPass.echo, INPUT);
  digitalWrite(usPass.trig, LOW);

  writePoseNow(curA1, curA2, curA3, curWrist, curGripperDeg);
  Serial.println("READY");
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      rxLine.trim();
      handleLine(rxLine);
      rxLine = "";
    } else if (c != '\r') {
      if (rxLine.length() < 160) rxLine += c;
    }
  }

  unsigned long now = millis();
  if (now - lastSensorMs >= SENSOR_PERIOD_MS) {
    lastSensorMs = now;
    updateSensors();
  }
}
