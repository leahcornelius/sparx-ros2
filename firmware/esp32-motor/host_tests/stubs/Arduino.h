// PC stand-ins for the parts of the Arduino core that main.cpp uses.
#pragma once
#include <stddef.h>
#include <stdint.h>

unsigned long millis();
void delay(uint32_t ms);
uint32_t analogReadMilliVolts(uint8_t pin);

struct FakeSerial {
  void begin(unsigned long baud);
  int available();
  int read();
  size_t printf(const char* format, ...) __attribute__((format(printf, 2, 3)));
  size_t println(const char* text);
};
extern FakeSerial Serial;
