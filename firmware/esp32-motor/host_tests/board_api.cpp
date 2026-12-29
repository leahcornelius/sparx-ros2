// C interface to the simulated board, for firmware.py.
#include "board.h"

extern "C" {
// Both return 0 if the watchdog reset the board.
int board_boot(uint32_t startMs, int resetReason) {
  board::startMs = startMs;
  board::resetReason = resetReason;
  try {
    setup();
  } catch (const board::WatchdogReset&) {
    return 0;
  }
  return 1;
}
int board_run(uint64_t us) {
  uint64_t end = board::nowUs + us;
  try {
    while (board::nowUs < end) {
      loop();
      board::advance(board::LOOP_US);
    }
  } catch (const board::WatchdogReset&) {
    return 0;
  }
  return 1;
}
void board_send(const char* data, size_t length) { board::hostSend(data, length); }
size_t board_receive(char* out, size_t size) {
  size_t count = 0;
  while (count < size && !board::sent.empty() && board::sent.front().at <= board::nowUs) {
    out[count++] = board::sent.front().value;
    board::sent.pop_front();
  }
  return count;
}
size_t board_waiting() {
  size_t count = 0;
  for (const auto& byte : board::sent) {
    if (byte.at > board::nowUs) break;
    count++;
  }
  return count;
}
uint64_t board_now_us() { return board::nowUs; }
int board_pulse(int pin) { return board::attached[pin] ? board::pulse[pin] : 0; }
unsigned long board_moving_writes() { return board::movingWrites; }
void board_volts(int pin, uint32_t mv) { board::millivolts[pin] = mv; }
unsigned long board_analog_reads() { return board::analogReads; }
int board_saved() { return board::savedVolts; }
void board_save(int value, int fails) {
  board::savedVolts = value;
  board::saveFails = fails;
}
void board_hang() { board::hang = true; }
}
