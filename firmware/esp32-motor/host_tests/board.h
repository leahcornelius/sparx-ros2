// A simulated ESP32 board running the real src/main.cpp on a virtual clock.
//
// Serial bytes take their real time at 115200 baud in both directions, the
// receive buffer has a limit, and printing blocks once the transmit FIFO is
// full. Firmware variables keep their values for the life of the process or
// library, so load a new copy to simulate a reset.
#pragma once
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>

#include <deque>
#include <string>

#include "Arduino.h"
#include "ESP32Servo.h"
#include "Preferences.h"
#include "esp_system.h"
#include "esp_task_wdt.h"

namespace board {
struct WatchdogReset {};
struct TimedByte {
  uint64_t at;
  char value;
};

const uint64_t BYTE_US = 87;           // 10 bits at 115200 baud
const uint64_t TX_FIFO = 128;
const size_t RX_BUFFER = 256 + 128;    // driver buffer and hardware FIFO
const uint64_t LOOP_US = 20;

uint64_t nowUs = 0;
uint32_t startMs = 0;                  // lets tests start near the 32-bit wrap
int resetReason = 1;

std::deque<TimedByte> wire;            // sent by the host, still arriving
std::deque<char> received;
std::deque<TimedByte> sent;            // printed by the firmware
uint64_t wireFreeAt = 0;
uint64_t sentFreeAt = 0;

int pulse[40] = {};
bool attached[40] = {};
unsigned long movingWrites = 0;

uint64_t watchdogUs = 0;               // 0 means not set up
bool watchdogSubscribed = false;
uint64_t lastFeedUs = 0;
bool hang = false;

uint32_t millivolts[40] = {};          // at each pin
unsigned long analogReads = 0;
int savedVolts = -1;                   // -1 means never saved
bool saveFails = false;

void advance(uint64_t us) {
  nowUs += us;
  while (!wire.empty() && wire.front().at <= nowUs) {
    if (received.size() < RX_BUFFER) received.push_back(wire.front().value);
    wire.pop_front();
  }
  if (watchdogSubscribed && nowUs - lastFeedUs > watchdogUs) throw WatchdogReset();
}

void hostSend(const char* data, size_t length) {
  if (wireFreeAt < nowUs) wireFreeAt = nowUs;
  for (size_t i = 0; i < length; i++) {
    wireFreeAt += BYTE_US;
    wire.push_back({wireFreeAt, data[i]});
  }
}

void print(const char* data, size_t length) {
  for (size_t i = 0; i < length; i++) {
    if (sentFreeAt < nowUs) sentFreeAt = nowUs;
    if (sentFreeAt - nowUs > TX_FIFO * BYTE_US) advance(BYTE_US);
    sentFreeAt += BYTE_US;
    sent.push_back({sentFreeAt, data[i]});
  }
}
}  // namespace board

FakeSerial Serial;
unsigned long millis() { return (uint32_t)(board::startMs + board::nowUs / 1000); }
void delay(uint32_t ms) { board::advance((uint64_t)ms * 1000); }

void FakeSerial::begin(unsigned long baud) {
  if (baud != 115200) abort();
}
int FakeSerial::available() {
  // Long enough for any watchdog, but it ends if there is none.
  for (int ms = 0; board::hang && ms < 10000; ms++) board::advance(1000);
  board::hang = false;
  return (int)board::received.size();
}
int FakeSerial::read() {
  if (board::received.empty()) return -1;
  unsigned char c = (unsigned char)board::received.front();
  board::received.pop_front();
  return c;
}
size_t FakeSerial::printf(const char* format, ...) {
  char text[512];
  va_list args;
  va_start(args, format);
  int length = vsnprintf(text, sizeof(text), format, args);
  va_end(args);
  if (length < 0 || (size_t)length >= sizeof(text)) abort();
  board::print(text, (size_t)length);
  return (size_t)length;
}
size_t FakeSerial::println(const char* text) {
  std::string line = std::string(text) + "\r\n";
  board::print(line.data(), line.size());
  return line.size();
}

void ESP32PWM::allocateTimer(int) {}
void Servo::setPeriodHertz(int hertz) {
  if (hertz != 50) abort();
}
int Servo::attach(int pin, int, int) {
  pin_ = pin;
  board::attached[pin] = true;
  return 1;
}
void Servo::writeMicroseconds(int us) {
  if (pin_ < 0 || us < 1000 || us > 2000) abort();
  board::pulse[pin_] = us;
  if (us != 1500) board::movingWrites++;
}

uint32_t analogReadMilliVolts(uint8_t pin) {
  if (pin != 34 && pin != 35) abort();  // the others are outputs or on ADC2
  board::analogReads++;
  board::advance(60);
  return board::millivolts[pin];
}

bool Preferences::begin(const char* name, bool readOnly) {
  if (std::string(name) != "sparx") abort();
  readOnly_ = readOnly;
  return !readOnly || board::savedVolts >= 0;  // reading fails until something was saved
}
bool Preferences::getBool(const char* key, bool otherwise) {
  if (std::string(key) != "volts") abort();
  return board::savedVolts < 0 ? otherwise : board::savedVolts == 1;
}
size_t Preferences::putBool(const char* key, bool value) {
  if (std::string(key) != "volts" || readOnly_) abort();
  board::advance(30000);
  if (board::saveFails) return 0;
  board::savedVolts = value;
  return 1;
}
void Preferences::end() {}

int esp_reset_reason() { return board::resetReason; }
esp_err_t esp_task_wdt_init(uint32_t seconds, bool panic) {
  if (seconds == 0 || !panic) abort();  // without panic the board is not reset
  board::watchdogUs = (uint64_t)seconds * 1000000;
  return 0;
}
esp_err_t esp_task_wdt_add(void* task) {
  if (task != nullptr || board::watchdogUs == 0) return -1;
  board::watchdogSubscribed = true;
  board::lastFeedUs = board::nowUs;
  return 0;
}
esp_err_t esp_task_wdt_reset() {
  board::lastFeedUs = board::nowUs;
  return 0;
}

// The real firmware. The build sets this, so older versions can be tested too.
#include FIRMWARE_SOURCE
