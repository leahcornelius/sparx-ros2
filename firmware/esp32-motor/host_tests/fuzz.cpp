// Random and malformed serial input against the real firmware, built with the
// address and undefined-behaviour sanitizers. Usage: fuzz <seed> <steps>
//
// The safety rules are checked after every pass of loop(), using the
// firmware's own variables. The board never resets during a run.
#include "board.h"

#include <algorithm>
#include <random>

static std::mt19937 rng;
static long pick(long low, long high) { return std::uniform_int_distribution<long>(low, high)(rng); }

// Drive value used only inside over-long lines, which must never run.
static const long FORBIDDEN = 777;

static unsigned long driveChanges = 0, armings = 0, timeouts = 0, longLines = 0;
static std::string replyLine;

static void require(bool ok, const char* rule) {
  if (ok) return;
  fprintf(stderr, "Broken rule at %llu us: %s\n", (unsigned long long)board::nowUs, rule);
  exit(1);
}

static void checkReplies() {
  while (!board::sent.empty()) {
    char c = board::sent.front().value;
    board::sent.pop_front();
    if (c != '\n') {
      replyLine += c;
      require(replyLine.size() < 127, "replies fit the guard's 128 byte limit");
      continue;
    }
    if (!replyLine.empty() && replyLine.back() == '\r') replyLine.pop_back();
    static const char* known[] = {"OK ", "ERR ", "TEL ", "STATUS ", "PONG", "HELP ", "  ",
                                  "BOOT ", "INFO ", "READY"};
    require(std::any_of(std::begin(known), std::end(known),
                        [](const char* start) { return replyLine.rfind(start, 0) == 0; }),
            "only documented replies are printed");
    if (replyLine == "ERR -1 LINE_TOO_LONG") longLines++;
    replyLine.clear();
  }
}

static void pass() {
  bool wasArmed = armed;
  long oldSeq = newestSeq, oldThrottle = throttleCmd, oldSteering = steeringCmd;

  loop();

  int rc1Us = board::pulse[RC1_PIN], rc2Us = board::pulse[RC2_PIN];
  require(newestSeq >= oldSeq, "the newest sequence number never goes back");
  require(armed || (rc1Us == 1500 && rc2Us == 1500 && throttleCmd == 0 && steeringCmd == 0),
          "disarmed means neutral");
  require(!armed || commandAgeMs() <= commandTimeoutMs + 10, "a silent link disarms");
  require(!(armed && failsafeActive), "failsafe and armed are never both set");
  if (armed && !wasArmed) {
    armings++;
    require(newestSeq > oldSeq, "arming needs a newer number");
    require(rc1Us == 1500 && rc2Us == 1500, "arming starts at neutral");
  }
  bool changed = throttleCmd != oldThrottle || steeringCmd != oldSteering;
  if (changed && (throttleCmd != 0 || steeringCmd != 0)) {
    driveChanges++;
    require(wasArmed && newestSeq > oldSeq, "movement needs arming and a newer number");
  }
  if (failsafeActive && wasArmed) timeouts++;
  require(throttleCmd != FORBIDDEN && steeringCmd != FORBIDDEN, "no part of a long line runs");
  require(lineLen < LINE_BUF_LEN, "the line buffer never overflows");

  board::advance(board::LOOP_US);
  checkReplies();
}

static long nextSeq = 1;
static std::string seqText() {
  // A damaged digit can make the firmware wait for much higher numbers. That is
  // safe, but catch up now and then, or the rest of the run tests nothing.
  if (newestSeq >= nextSeq && pick(0, 50) == 0) nextSeq = newestSeq + 1;
  switch (pick(0, 19)) {
    case 0: return std::to_string(nextSeq - pick(0, 50));
    case 1: return std::to_string(-pick(1, 1000));
    case 2: return "99999999999999999999";
    case 3: return "4294967297";
    case 4: return std::to_string(nextSeq) + "x";
    default: return std::to_string(nextSeq++);
  }
}
static std::string driveValue() {
  long value = pick(-1200, 1200);
  return std::to_string(value == FORBIDDEN ? 0 : value);
}
static std::string command() {
  switch (pick(0, 13)) {
    case 0: case 1: return "ARM " + seqText() + " 1";
    case 2: return "ARM " + seqText() + " " + std::to_string(pick(-1, 2));
    case 3: return "STOP " + seqText();
    case 4: return "STATUS";
    case 5: return pick(0, 1) ? "PING" : "HELP";
    case 6: {
      static const char* keys[] = {"max_throttle_us", "max_steer_us", "invert_throttle",
                                   "swap_channels", "timeout_ms", "volts", "nothing"};
      return "CFG " + seqText() + " " + keys[pick(0, 6)] + " " +
             std::to_string(pick(0, 1) ? pick(0, 1) : pick(-10, 700));
    }
    case 7: return "TEST " + seqText() + " rc1_pos";
    default: return "DRV " + seqText() + " " + driveValue() + " " + driveValue();
  }
}

static std::string randomBytes(long length) {
  std::string text;
  for (long i = 0; i < length; i++) text += (char)pick(0, 255);
  return text;
}

static std::string input() {
  std::string line = command();
  switch (pick(0, 15)) {
    case 0: return randomBytes(pick(1, 200));
    case 1: {  // over-long, ending in a complete drive command
      std::string filler;
      for (long i = pick(127, 400); i > 0; i--) filler += (char)pick(' ', '~');
      return "\n" + filler + " DRV " + std::to_string(nextSeq + 5) + " 777 777\n";
    }
    case 2:  // damaged bytes
      line[(size_t)pick(0, (long)line.size() - 1)] = (char)pick(0, 255);
      return line.find("777") == std::string::npos ? line + "\n" : "\n";
    case 3: return line.substr(0, (size_t)pick(0, (long)line.size()));  // cut off, no newline
    case 4: return line + "\r\n\r\n";
    case 5: {  // a burst that waits in the buffer
      std::string burst;
      for (long i = pick(2, 40); i > 0; i--) burst += (pick(0, 2) ? "HELP" : command()) + "\n";
      return burst;
    }
    default: return line + "\n";
  }
}

int main(int argc, char** argv) {
  if (argc != 3) return 2;
  rng.seed((unsigned)atol(argv[1]));
  board::startMs = UINT32_MAX - (uint32_t)pick(0, 20000);  // cross the clock wrap
  setup();
  for (long step = atol(argv[2]); step > 0; step--) {
    std::string bytes = input();
    board::hostSend(bytes.data(), bytes.size());
    uint64_t end = board::nowUs + (uint64_t)(pick(0, 19) ? pick(0, 60) : pick(250, 700)) * 1000;
    while (board::nowUs < end) pass();
  }
  printf("armings=%lu drives=%lu timeouts=%lu long_lines=%lu simulated_s=%llu\n", armings,
         driveChanges, timeouts, longLines, (unsigned long long)(board::nowUs / 1000000));
  require(armings > 100 && driveChanges > 100 && timeouts > 10 && longLines > 10,
          "the run reached the interesting states");
  return 0;
}
