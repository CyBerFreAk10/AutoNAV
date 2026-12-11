#include <Wire.h>

#define ICM_ADDR 0x69

// ================= ICM-20948 =================

#define REG_BANK_SEL        0x7F
#define WHO_AM_I            0x00
#define PWR_MGMT_1          0x06
#define PWR_MGMT_2          0x07
#define INT_ENABLE_1        0x11
#define INT_STATUS_1        0x1A
#define ACCEL_XOUT_H        0x2D

#define GYRO_SMPLRT_DIV     0x00
#define GYRO_CONFIG_1       0x01
#define ACCEL_SMPLRT_DIV_1  0x10
#define ACCEL_SMPLRT_DIV_2  0x11
#define ACCEL_CONFIG        0x14

const float ACC_SCALE = 1.0f / 16384.0f;
const float GYR_SCALE = 1.0f / 65.5f;
const int   CAL_SAMPLES = 2000;

float gxBias = 0, gyBias = 0, gzBias = 0;

unsigned long lastMicros = 0;
float yaw = 0.0f;

bool imuOk    = false;
bool streamOn = true;

// I2C health. Motor noise makes some reads fail; those samples are dropped, never sent as zeros.
const int           I2C_FAILS_BEFORE_RECOVERY = 20;
const unsigned long I2C_RECOVERY_GAP_MS       = 1000;    // at most one bus restart per second
const unsigned long READ_ERROR_REPORT_MS      = 10000;

uint32_t readErrors = 0;       // samples lost to a failed accel/gyro read (10th CSV field)
uint32_t pollErrors = 0;       // failed data-ready polls (retried at once, no sample lost)
int      readFailsInRow = 0;
int      pollFailsInRow = 0;
uint32_t busRestarts = 0;
unsigned long lastBusRestart = 0;


// ================= L298N =================
//
// D32 -> IN1   D33 -> IN2    (motor A = left side)
// D25 -> IN3   D26 -> IN4    (motor B = right side)
//
// ENA/ENB jumpers stay ON at the L298N (enables tied high).
// Speed is set by PWM on the IN pins.

#define IN1 32
#define IN2 33
#define IN3 25
#define IN4 26

int driveSpeed = 200;              // PWM 0-255 used by w/a/s/d and test
int curL = 0, curR = 0;            // last applied signed PWM per side

unsigned long moveStart = 0;       // timed-move bookkeeping
unsigned long moveDur   = 0;       // 0 = run until another command

unsigned long wdTimeout    = 0;    // ms, 0 = watchdog off
unsigned long lastMotorCmd = 0;

bool testMode = false;
int  testStep = -1;
unsigned long testStepStart = 0;


// ---- low level ----

// spd: -255..255. Positive = forward. 0 = brake (enables are tied high).
// analogWrite on both pins: after a pin has been used for PWM,
// digitalWrite does not reliably override it on the ESP32.
void setChannel(uint8_t inA, uint8_t inB, int spd) {
  spd = constrain(spd, -255, 255);
  if (spd > 0)      { analogWrite(inA, spd); analogWrite(inB, 0);    }
  else if (spd < 0) { analogWrite(inA, 0);   analogWrite(inB, -spd); }
  else              { analogWrite(inA, 0);   analogWrite(inB, 0);    }
}

void drive(int left, int right) {
  curL = constrain(left,  -255, 255);
  curR = constrain(right, -255, 255);
  setChannel(IN1, IN2, curL);
  setChannel(IN3, IN4, curR);
}

void motorStop() {
  drive(0, 0);
  moveDur = 0;
}

void startMove(int l, int r, long ms, const char *name) {
  testMode = false;
  drive(l, r);
  moveStart    = millis();
  moveDur      = ms > 0 ? (unsigned long)ms : 0;
  lastMotorCmd = moveStart;

  if (moveDur)
    Serial.printf("# MOTOR %s L=%d R=%d for %lu ms\n", name, curL, curR, moveDur);
  else
    Serial.printf("# MOTOR %s L=%d R=%d\n", name, curL, curR);
}


// ================= MOTOR TEST (same sequence as before) =================

struct TestStep { int l, r; unsigned long ms; const char *name; };

const TestStep TEST_SEQ[] = {
  {  1,  1, 3000, "FORWARD"  },
  {  0,  0, 2000, "STOP"     },
  { -1, -1, 3000, "BACKWARD" },
  {  0,  0, 2000, "STOP"     },
  { -1,  1, 2000, "LEFT"     },
  {  0,  0, 2000, "STOP"     },
  {  1, -1, 2000, "RIGHT"    },
  {  0,  0, 3000, "STOP"     },
};
const int TEST_COUNT = sizeof(TEST_SEQ) / sizeof(TEST_SEQ[0]);

void motorTest() {
  unsigned long now = millis();

  if (testStep < 0 || now - testStepStart >= TEST_SEQ[testStep].ms) {
    testStep = (testStep + 1) % TEST_COUNT;
    const TestStep &s = TEST_SEQ[testStep];
    drive(s.l * driveSpeed, s.r * driveSpeed);
    testStepStart = now;
    Serial.printf("# TEST %s\n", s.name);
  }
}

void updateMotors() {
  if (testMode) {
    motorTest();
    return;
  }

  unsigned long now = millis();

  if (moveDur && now - moveStart >= moveDur) {
    motorStop();
    Serial.println("# MOTOR timed move done -> STOP");
  }

  // Timed moves stop themselves, so the watchdog only guards open-ended ones
  if (wdTimeout && !moveDur && (curL || curR) && now - lastMotorCmd >= wdTimeout) {
    motorStop();
    Serial.println("# MOTOR watchdog -> STOP");
  }
}


// ================= ICM-20948 FUNCTIONS =================

void wr(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(ICM_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

// Reads n bytes starting at reg. False if they did not all arrive; partial data is thrown away.
bool rdBytes(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(ICM_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)ICM_ADDR, n);

  if (Wire.available() < n) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

uint8_t rd(uint8_t reg) {
  uint8_t v;
  return rdBytes(reg, &v, 1) ? v : 0xFF;
}

// Call after every IMU read. Restarts the I2C bus after 20 failures in a row.
void trackRead(bool ok, int &failsInRow, uint32_t &errors) {
  if (ok) {
    failsInRow = 0;
    return;
  }
  errors++;
  if (++failsInRow < I2C_FAILS_BEFORE_RECOVERY) return;
  if (busRestarts && millis() - lastBusRestart < I2C_RECOVERY_GAP_MS) return;

  // Wire.begin() does nothing on a bus that is already running, so end() has to come first.
  Wire.end();
  Wire.begin(21, 22);
  Wire.setClock(100000);
  busRestarts++;
  lastBusRestart = millis();
  Serial.printf("# IMU I2C bus restarted after %d failed reads in a row (restart %lu)\n",
                failsInRow, (unsigned long)busRestarts);
  failsInRow = 0;
}

// Every 10 s, but only if something failed since the last report.
void reportReadErrors() {
  static unsigned long lastReport = 0;
  static uint32_t lastRead = 0, lastPoll = 0;

  if (millis() - lastReport < READ_ERROR_REPORT_MS) return;
  lastReport = millis();
  if (readErrors != lastRead)
    Serial.printf("# IMU read errors: %lu\n", (unsigned long)readErrors);
  if (pollErrors != lastPoll)
    Serial.printf("# IMU data-ready poll errors: %lu\n", (unsigned long)pollErrors);
  lastRead = readErrors;
  lastPoll = pollErrors;
}

void bank(uint8_t b) {
  wr(REG_BANK_SEL, (b & 0x03) << 4);
}

bool initIMU() {
  bank(0);

  uint8_t id = rd(WHO_AM_I);
  if (id != 0xEA) {
    Serial.printf("# WHO_AM_I = 0x%02X, expected 0xEA\n", id);
    return false;
  }

  wr(PWR_MGMT_1, 0x80);
  delay(100);

  bank(0);
  wr(PWR_MGMT_1, 0x01);
  delay(50);

  wr(PWR_MGMT_2, 0x00);

  bank(2);
  wr(GYRO_SMPLRT_DIV, 10);
  wr(GYRO_CONFIG_1, 0x1B);
  wr(ACCEL_SMPLRT_DIV_1, 0);
  wr(ACCEL_SMPLRT_DIV_2, 10);
  wr(ACCEL_CONFIG, 0x19);

  bank(0);
  wr(INT_ENABLE_1, 0x01);

  delay(100);
  return true;
}

void dumpConfig() {
  bank(2);
  Serial.printf(
    "# GYRO_SMPLRT_DIV=%u GYRO_CONFIG_1=0x%02X "
    "ACCEL_SMPLRT_DIV_2=%u ACCEL_CONFIG=0x%02X\n",
    rd(GYRO_SMPLRT_DIV), rd(GYRO_CONFIG_1),
    rd(ACCEL_SMPLRT_DIV_2), rd(ACCEL_CONFIG));
  bank(0);
  Serial.println("# expect: 10, 0x1B, 10, 0x19");
}

// A failed register read means "not ready", never "ready".
bool dataReady() {
  uint8_t status;
  bool ok = rdBytes(INT_STATUS_1, &status, 1);
  trackRead(ok, pollFailsInRow, pollErrors);
  return ok && (status & 0x01);
}

// False if the read failed; a, g and t are then left untouched and must not be used.
bool readAGT(float *a, float *g, float *t) {
  uint8_t b[14];
  bool ok = rdBytes(ACCEL_XOUT_H, b, sizeof(b));
  trackRead(ok, readFailsInRow, readErrors);
  if (!ok) return false;

  int16_t raw[7];
  for (int i = 0; i < 7; i++)
    raw[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);

  for (int i = 0; i < 3; i++) a[i] = raw[i] * ACC_SCALE;
  for (int i = 0; i < 3; i++) g[i] = raw[i + 3] * GYR_SCALE;

  *t = (raw[6] / 333.87f) + 21.0f;
  return true;
}

void calibrateGyro() {
  double sx = 0, sy = 0, sz = 0;
  float a[3] = {0}, g[3] = {0}, t = 0;

  unsigned long deadline = millis() + 40000UL;
  Serial.printf("# calibrating %d samples, keep still\n", CAL_SAMPLES);

  int n = 0;
  while (n < CAL_SAMPLES && millis() < deadline) {
    if (dataReady() && readAGT(a, g, &t)) {
      sx += g[0];
      sy += g[1];
      sz += g[2];
      n++;
    }
  }

  if (n == 0) {
    Serial.println("# no samples - dataReady never fired, check INT_ENABLE_1");
    return;
  }
  if (n < CAL_SAMPLES)
    Serial.printf("# timeout, only %d samples\n", n);

  gxBias = sx / n;
  gyBias = sy / n;
  gzBias = sz / n;

  Serial.printf("# bias dps: %.4f, %.4f, %.4f\n", gxBias, gyBias, gzBias);
}


// ================= SERIAL COMMANDS =================

void printHelp() {
  Serial.println(
    "# ---- commands (terminate with Enter) ----\n"
    "# w|f [ms]    forward        s|b [ms]   backward\n"
    "# a|l [ms]    spin left      d|r [ms]   spin right\n"
    "# x|stop      stop (brake)\n"
    "# m <L> <R>   raw signed PWM per side, -255..255\n"
    "# v [0-255]   set/show speed used by w/a/s/d/test\n"
    "# wd <ms>     stop if no motor cmd within ms (0 = off)\n"
    "# test        start/stop scripted motor test\n"
    "# q           toggle IMU CSV stream\n"
    "# z           zero yaw\n"
    "# cal         stop motors + recalibrate gyro\n"
    "# h|?         this help");
}

void handleCommand(char *line) {
  char *cmd = strtok(line, " \t,");
  if (!cmd) return;
  for (char *p = cmd; *p; ++p) *p = tolower((unsigned char)*p);

  char *a1 = strtok(NULL, " \t,");
  char *a2 = strtok(NULL, " \t,");
  long n1 = a1 ? strtol(a1, NULL, 10) : 0;
  long n2 = a2 ? strtol(a2, NULL, 10) : 0;

  int v = driveSpeed;
  auto is = [cmd](const char *s) { return strcmp(cmd, s) == 0; };

  if      (is("w") || is("f")) startMove( v,  v, n1, "FORWARD");
  else if (is("s") || is("b")) startMove(-v, -v, n1, "BACKWARD");
  else if (is("a") || is("l")) startMove(-v,  v, n1, "LEFT");
  else if (is("d") || is("r")) startMove( v, -v, n1, "RIGHT");

  else if (is("x") || is("stop")) {
    testMode = false;
    motorStop();
    lastMotorCmd = millis();
    Serial.println("# MOTOR STOP");
  }

  else if (is("m")) {
    if (!a1 || !a2) Serial.println("# usage: m <left> <right>  (-255..255)");
    else            startMove((int)n1, (int)n2, 0, "RAW");
  }

  else if (is("v")) {
    if (a1) driveSpeed = constrain((int)n1, 0, 255);
    Serial.printf("# speed = %d (applies to next w/a/s/d)\n", driveSpeed);
  }

  else if (is("wd")) {
    if (a1) wdTimeout = n1 > 0 ? (unsigned long)n1 : 0;
    lastMotorCmd = millis();
    Serial.printf("# watchdog = %lu ms%s\n", wdTimeout, wdTimeout ? "" : " (off)");
  }

  else if (is("test")) {
    testMode = !testMode;
    if (testMode) {
      testStep = -1;
      Serial.println("# TEST start (any motion cmd or x ends it)");
    } else {
      motorStop();
      Serial.println("# TEST stop");
    }
  }

  else if (is("q")) {
    streamOn = !streamOn;
    Serial.printf("# stream %s\n", streamOn ? "ON" : "OFF");
  }

  else if (is("z")) {
    yaw = 0;
    Serial.println("# yaw zeroed");
  }

  else if (is("cal")) {
    if (!imuOk) { Serial.println("# no IMU"); return; }
    testMode = false;
    motorStop();
    calibrateGyro();
    yaw = 0;
    lastMicros = micros();   // avoid a huge dt on the next sample
  }

  else if (is("h") || is("?") || is("help")) printHelp();

  else Serial.printf("# unknown command '%s' - type h for help\n", cmd);
}

char   cmdBuf[64];
size_t cmdLen = 0;

// Non-blocking line reader. Accepts CR, LF or CRLF endings.
void pollSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (cmdLen) {
        cmdBuf[cmdLen] = '\0';
        handleCommand(cmdBuf);
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}


// ================= SETUP =================

void setup() {
  Serial.begin(115200);
  delay(2000);

  motorStop();               // analogWrite sets the IN pins up as PWM outputs

  Wire.begin(21, 22);
  Wire.setClock(100000);     // 100 kHz: more tolerant of motor noise than 400 kHz
  delay(100);

  Serial.println("\n# ESP32 + ICM-20948 + L298N");

  imuOk = initIMU();
  if (imuOk) {
    dumpConfig();
    calibrateGyro();
    Serial.println("# IMU calibration complete");
  } else {
    Serial.println("# IMU init failed - motor commands still available");
  }

  printHelp();
  Serial.println("# t_ms,ax_mg,ay_mg,az_mg,gx_dps,gy_dps,gz_dps,temp_C,yaw_deg,read_errors");

  lastMicros = micros();
}


// ================= LOOP =================

void loop() {
  pollSerial();

  // On a failed read nothing happens here: lastMicros stays, so the next good sample's dt spans
  // the gap and yaw stays right.
  float a[3] = {0}, g[3] = {0}, t = 0;
  if (imuOk && dataReady() && readAGT(a, g, &t)) {
    unsigned long now = micros();
    float dt = (now - lastMicros) * 1e-6f;
    lastMicros = now;

    float gx = g[0] - gxBias;
    float gy = g[1] - gyBias;
    float gz = g[2] - gzBias;

    yaw += gz * dt;   // keeps integrating even with stream off

    if (streamOn) {
      Serial.printf("%lu,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f,%.2f,%.3f,%lu\n",
                    now / 1000,
                    a[0] * 1000.0f, a[1] * 1000.0f, a[2] * 1000.0f,
                    gx, gy, gz, t, yaw, (unsigned long)readErrors);
    }
  }

  if (imuOk) reportReadErrors();

  updateMotors();
}
