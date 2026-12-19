/*
  Sparx ESP32 Serial Drive Controller
  -----------------------------------
  V1 firmware for Raspberry Pi / ROS2 control over USB serial.

  Hardware assumptions inherited from the earlier Wi-Fi RC controller:
    - RC1 signal pin: GPIO18
    - RC2 signal pin: GPIO19
    - 50 Hz RC servo-style pulses
    - 1000 us = full negative
    - 1500 us = neutral
    - 2000 us = full positive

  Default motor-driver mode:
    - RC1 = throttle
    - RC2 = steering

  Serial command protocol, newline terminated:
    PING
    HELP
    ARM <seq> <0|1>
    DRV <seq> <throttle> <steering>
    STOP <seq>
    CFG <seq> <key> <value>
    TEST <seq> <rc1_pos|rc1_neg|rc2_pos|rc2_neg|neutral>
    STATUS

  Values:
    throttle/steering: -1000..1000

  Example:
    PING
    ARM 1 1
    DRV 2 300 0
    DRV 3 0 -250
    STOP 4
    ARM 5 0

  Replies:
    BOOT SPARX_ESP32_SERIAL_DRIVE 1.0
    PONG
    OK <seq>
    ERR <seq> <reason>
    TEL <ms> <armed> <failsafe> <throttle> <steering> <rc1_us> <rc2_us> <age_ms>
    STATUS <ms> <armed> <failsafe> <throttle> <steering> <rc1_us> <rc2_us> <age_ms> <timeout_ms> <maxThrottleUs> <maxSteerUs> <invertThrottle> <invertSteering> <swapChannels>
*/

#include <Arduino.h>
#include <ESP32Servo.h>

#include <ctype.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

// =====================
// Firmware identity
// =====================
static const char* FW_NAME = "SPARX_ESP32_SERIAL_DRIVE";
static const char* FW_VERSION = "1.0";

// =====================
// Pin config
// =====================
static const int RC1_PIN = 18;
static const int RC2_PIN = 19;

// =====================
// RC pulse config
// =====================
static const int PULSE_MIN = 1000;
static const int PULSE_NEUTRAL = 1500;
static const int PULSE_MAX = 2000;

// Conservative by default. 200 means 1300..1700 us at full command.
// Increase to 500 when you are sure the direction/channel setup is correct.
static int maxThrottleUs = 200;
static int maxSteerUs = 200;

// Settings
static bool armed = false;
static bool invertThrottle = false;
static bool invertSteering = false;
static bool swapChannels = false;

// Safety timeout
static unsigned long commandTimeoutMs = 300;
static unsigned long lastCommandMs = 0;
static bool failsafeActive = false;

// Current command values, normalised integer -1000..1000
static long throttleCmd = 0;
static long steeringCmd = 0;

// Last output pulses, for telemetry
static int lastRc1Us = PULSE_NEUTRAL;
static int lastRc2Us = PULSE_NEUTRAL;

// Telemetry
static const unsigned long TELEMETRY_INTERVAL_MS = 250;
static unsigned long lastTelemetryMs = 0;

// Serial line buffer
static const size_t LINE_BUF_LEN = 128;
static char lineBuf[LINE_BUF_LEN];
static size_t lineLen = 0;

// Servo outputs
static Servo rc1;
static Servo rc2;

// =====================
// Utility
// =====================

static long clampLong(long value, long lo, long hi) {
  if (value < lo) return lo;
  if (value > hi) return hi;
  return value;
}

static int clampPulse(int us) {
  if (us < PULSE_MIN) return PULSE_MIN;
  if (us > PULSE_MAX) return PULSE_MAX;
  return us;
}

static char* trimWhitespace(char* s) {
  while (*s && isspace((unsigned char)*s)) {
    s++;
  }

  if (*s == '\0') {
    return s;
  }

  char* end = s + strlen(s) - 1;
  while (end > s && isspace((unsigned char)*end)) {
    *end = '\0';
    end--;
  }

  return s;
}

static bool parseLongStrict(const char* text, long& out) {
  if (text == nullptr || *text == '\0') {
    return false;
  }

  errno = 0;
  char* end = nullptr;
  long value = strtol(text, &end, 10);

  if (errno != 0 || end == text || *end != '\0') {
    return false;
  }

  out = value;
  return true;
}

static bool parseBoolStrict(const char* text, bool& out) {
  if (text == nullptr) {
    return false;
  }

  if (strcmp(text, "1") == 0 || strcasecmp(text, "true") == 0 || strcasecmp(text, "yes") == 0 || strcasecmp(text, "on") == 0) {
    out = true;
    return true;
  }

  if (strcmp(text, "0") == 0 || strcasecmp(text, "false") == 0 || strcasecmp(text, "no") == 0 || strcasecmp(text, "off") == 0) {
    out = false;
    return true;
  }

  return false;
}

static unsigned long commandAgeMs() {
  return millis() - lastCommandMs;
}

static void replyOk(long seq) {
  Serial.printf("OK %ld\n", seq);
}

static void replyErr(long seq, const char* reason) {
  Serial.printf("ERR %ld %s\n", seq, reason);
}

static void writeOutputsNeutral() {
  rc1.writeMicroseconds(PULSE_NEUTRAL);
  rc2.writeMicroseconds(PULSE_NEUTRAL);

  lastRc1Us = PULSE_NEUTRAL;
  lastRc2Us = PULSE_NEUTRAL;
}

static void writeDriveOutputs() {
  if (!armed || failsafeActive) {
    writeOutputsNeutral();
    return;
  }

  long t = throttleCmd;
  long s = steeringCmd;

  if (invertThrottle) t = -t;
  if (invertSteering) s = -s;

  int throttlePulse = clampPulse(PULSE_NEUTRAL + (int)((t * (long)maxThrottleUs) / 1000L));
  int steeringPulse = clampPulse(PULSE_NEUTRAL + (int)((s * (long)maxSteerUs) / 1000L));

  if (!swapChannels) {
    rc1.writeMicroseconds(throttlePulse);
    rc2.writeMicroseconds(steeringPulse);

    lastRc1Us = throttlePulse;
    lastRc2Us = steeringPulse;
  } else {
    rc1.writeMicroseconds(steeringPulse);
    rc2.writeMicroseconds(throttlePulse);

    lastRc1Us = steeringPulse;
    lastRc2Us = throttlePulse;
  }
}

static void forceStopMotion() {
  throttleCmd = 0;
  steeringCmd = 0;
  failsafeActive = false;
  writeOutputsNeutral();
}

static void disarm() {
  armed = false;
  forceStopMotion();
}

static void printTelemetry() {
  Serial.printf(
    "TEL %lu %d %d %ld %ld %d %d %lu\n",
    millis(),
    armed ? 1 : 0,
    failsafeActive ? 1 : 0,
    throttleCmd,
    steeringCmd,
    lastRc1Us,
    lastRc2Us,
    commandAgeMs()
  );
}

static void printStatus() {
  Serial.printf(
    "STATUS %lu %d %d %ld %ld %d %d %lu %lu %d %d %d %d %d\n",
    millis(),
    armed ? 1 : 0,
    failsafeActive ? 1 : 0,
    throttleCmd,
    steeringCmd,
    lastRc1Us,
    lastRc2Us,
    commandAgeMs(),
    commandTimeoutMs,
    maxThrottleUs,
    maxSteerUs,
    invertThrottle ? 1 : 0,
    invertSteering ? 1 : 0,
    swapChannels ? 1 : 0
  );
}

static void printHelp() {
  Serial.println("HELP commands:");
  Serial.println("  PING");
  Serial.println("  HELP");
  Serial.println("  ARM <seq> <0|1>");
  Serial.println("  DRV <seq> <throttle:-1000..1000> <steering:-1000..1000>");
  Serial.println("  STOP <seq>");
  Serial.println("  CFG <seq> max_throttle_us <20..500>");
  Serial.println("  CFG <seq> max_steer_us <20..500>");
  Serial.println("  CFG <seq> timeout_ms <100..5000>");
  Serial.println("  CFG <seq> invert_throttle <0|1>");
  Serial.println("  CFG <seq> invert_steering <0|1>");
  Serial.println("  CFG <seq> swap_channels <0|1>");
  Serial.println("  TEST <seq> <rc1_pos|rc1_neg|rc2_pos|rc2_neg|neutral>");
  Serial.println("  STATUS");
}

static int tokenize(char* line, char* argv[], int maxArgs) {
  int argc = 0;
  char* token = strtok(line, " \t,");

  while (token != nullptr && argc < maxArgs) {
    argv[argc++] = token;
    token = strtok(nullptr, " \t,");
  }

  return argc;
}

static bool getSeq(char* argv[], int argc, long& seq) {
  if (argc < 2) {
    return false;
  }

  return parseLongStrict(argv[1], seq);
}

static void handleArm(char* argv[], int argc) {
  long seq = -1;
  long armValue = 0;

  if (!getSeq(argv, argc, seq) || argc < 3 || !parseLongStrict(argv[2], armValue)) {
    Serial.println("ERR -1 BAD_ARM_ARGS");
    return;
  }

  if (armValue == 0) {
    disarm();
    lastCommandMs = millis();
    replyOk(seq);
    return;
  }

  armed = true;
  failsafeActive = false;
  throttleCmd = 0;
  steeringCmd = 0;
  lastCommandMs = millis();
  writeOutputsNeutral();
  replyOk(seq);
}

static void handleDrive(char* argv[], int argc) {
  long seq = -1;
  long throttle = 0;
  long steering = 0;

  if (!getSeq(argv, argc, seq) || argc < 4 || !parseLongStrict(argv[2], throttle) || !parseLongStrict(argv[3], steering)) {
    Serial.println("ERR -1 BAD_DRV_ARGS");
    return;
  }

  if (!armed) {
    forceStopMotion();
    replyErr(seq, "NOT_ARMED");
    return;
  }

  throttleCmd = clampLong(throttle, -1000, 1000);
  steeringCmd = clampLong(steering, -1000, 1000);

  lastCommandMs = millis();
  failsafeActive = false;
  writeDriveOutputs();

  replyOk(seq);
}

static void handleStop(char* argv[], int argc) {
  long seq = -1;

  if (!getSeq(argv, argc, seq)) {
    Serial.println("ERR -1 BAD_STOP_ARGS");
    return;
  }

  lastCommandMs = millis();
  forceStopMotion();
  replyOk(seq);
}

static void handleConfig(char* argv[], int argc) {
  long seq = -1;

  if (!getSeq(argv, argc, seq) || argc < 4) {
    Serial.println("ERR -1 BAD_CFG_ARGS");
    return;
  }

  const char* key = argv[2];
  const char* value = argv[3];

  long num = 0;
  bool flag = false;

  if (strcasecmp(key, "max_throttle_us") == 0) {
    if (!parseLongStrict(value, num)) {
      replyErr(seq, "BAD_VALUE");
      return;
    }
    maxThrottleUs = (int)clampLong(num, 20, 500);
  } else if (strcasecmp(key, "max_steer_us") == 0) {
    if (!parseLongStrict(value, num)) {
      replyErr(seq, "BAD_VALUE");
      return;
    }
    maxSteerUs = (int)clampLong(num, 20, 500);
  } else if (strcasecmp(key, "timeout_ms") == 0) {
    if (!parseLongStrict(value, num)) {
      replyErr(seq, "BAD_VALUE");
      return;
    }
    commandTimeoutMs = (unsigned long)clampLong(num, 100, 5000);
  } else if (strcasecmp(key, "invert_throttle") == 0) {
    if (!parseBoolStrict(value, flag)) {
      replyErr(seq, "BAD_VALUE");
      return;
    }
    invertThrottle = flag;
  } else if (strcasecmp(key, "invert_steering") == 0) {
    if (!parseBoolStrict(value, flag)) {
      replyErr(seq, "BAD_VALUE");
      return;
    }
    invertSteering = flag;
  } else if (strcasecmp(key, "swap_channels") == 0) {
    if (!parseBoolStrict(value, flag)) {
      replyErr(seq, "BAD_VALUE");
      return;
    }
    swapChannels = flag;
  } else {
    replyErr(seq, "UNKNOWN_KEY");
    return;
  }

  writeDriveOutputs();
  replyOk(seq);
}

static void handleTest(char* argv[], int argc) {
  long seq = -1;

  if (!getSeq(argv, argc, seq) || argc < 3) {
    Serial.println("ERR -1 BAD_TEST_ARGS");
    return;
  }

  if (!armed) {
    replyErr(seq, "NOT_ARMED");
    return;
  }

  const char* testName = argv[2];

  writeOutputsNeutral();
  delay(150);

  if (strcasecmp(testName, "rc1_pos") == 0) {
    rc1.writeMicroseconds(clampPulse(PULSE_NEUTRAL + 120));
    rc2.writeMicroseconds(PULSE_NEUTRAL);
    lastRc1Us = clampPulse(PULSE_NEUTRAL + 120);
    lastRc2Us = PULSE_NEUTRAL;
  } else if (strcasecmp(testName, "rc1_neg") == 0) {
    rc1.writeMicroseconds(clampPulse(PULSE_NEUTRAL - 120));
    rc2.writeMicroseconds(PULSE_NEUTRAL);
    lastRc1Us = clampPulse(PULSE_NEUTRAL - 120);
    lastRc2Us = PULSE_NEUTRAL;
  } else if (strcasecmp(testName, "rc2_pos") == 0) {
    rc1.writeMicroseconds(PULSE_NEUTRAL);
    rc2.writeMicroseconds(clampPulse(PULSE_NEUTRAL + 120));
    lastRc1Us = PULSE_NEUTRAL;
    lastRc2Us = clampPulse(PULSE_NEUTRAL + 120);
  } else if (strcasecmp(testName, "rc2_neg") == 0) {
    rc1.writeMicroseconds(PULSE_NEUTRAL);
    rc2.writeMicroseconds(clampPulse(PULSE_NEUTRAL - 120));
    lastRc1Us = PULSE_NEUTRAL;
    lastRc2Us = clampPulse(PULSE_NEUTRAL - 120);
  } else if (strcasecmp(testName, "neutral") == 0) {
    forceStopMotion();
    replyOk(seq);
    return;
  } else {
    replyErr(seq, "UNKNOWN_TEST");
    return;
  }

  delay(700);

  throttleCmd = 0;
  steeringCmd = 0;
  failsafeActive = false;
  lastCommandMs = millis();
  writeOutputsNeutral();

  replyOk(seq);
}

static void processLine(char* rawLine) {
  char* line = trimWhitespace(rawLine);

  if (*line == '\0') {
    return;
  }

  char* argv[8];
  int argc = tokenize(line, argv, 8);

  if (argc == 0) {
    return;
  }

  const char* cmd = argv[0];

  if (strcasecmp(cmd, "PING") == 0) {
    Serial.println("PONG");
  } else if (strcasecmp(cmd, "HELP") == 0) {
    printHelp();
  } else if (strcasecmp(cmd, "ARM") == 0) {
    handleArm(argv, argc);
  } else if (strcasecmp(cmd, "DRV") == 0) {
    handleDrive(argv, argc);
  } else if (strcasecmp(cmd, "STOP") == 0) {
    handleStop(argv, argc);
  } else if (strcasecmp(cmd, "CFG") == 0) {
    handleConfig(argv, argc);
  } else if (strcasecmp(cmd, "TEST") == 0) {
    handleTest(argv, argc);
  } else if (strcasecmp(cmd, "STATUS") == 0) {
    printStatus();
  } else {
    Serial.println("ERR -1 UNKNOWN_CMD");
  }
}

static void readSerialLines() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\n' || c == '\r') {
      if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        processLine(lineBuf);
        lineLen = 0;
      }
      continue;
    }

    if (lineLen < LINE_BUF_LEN - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;
      Serial.println("ERR -1 LINE_TOO_LONG");
    }
  }
}

static void updateFailsafe() {
  if (!armed) {
    return;
  }

  if (millis() - lastCommandMs > commandTimeoutMs) {
    if (!failsafeActive) {
      throttleCmd = 0;
      steeringCmd = 0;
      failsafeActive = true;
      writeOutputsNeutral();
    }
  }
}

static void updateTelemetry() {
  if (millis() - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryMs = millis();
    printTelemetry();
  }
}

// =====================
// Setup / loop
// =====================

void setup() {
  Serial.begin(115200);
  delay(200);

  Serial.printf("BOOT %s %s\n", FW_NAME, FW_VERSION);

  // ESP32Servo timer allocation. Not strictly always needed, but it makes
  // timer use explicit and avoids some of the library's little surprises.
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);

  rc1.setPeriodHertz(50);
  rc2.setPeriodHertz(50);

  rc1.attach(RC1_PIN, PULSE_MIN, PULSE_MAX);
  rc2.attach(RC2_PIN, PULSE_MIN, PULSE_MAX);

  writeOutputsNeutral();

  lastCommandMs = millis();
  lastTelemetryMs = millis();

  Serial.println("READY");
}

void loop() {
  readSerialLines();
  updateFailsafe();
  updateTelemetry();
}
