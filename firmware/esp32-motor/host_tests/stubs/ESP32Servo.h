#pragma once

struct ESP32PWM {
  static void allocateTimer(int timer);
};

class Servo {
 public:
  void setPeriodHertz(int hertz);
  int attach(int pin, int minUs, int maxUs);
  void writeMicroseconds(int us);

 private:
  int pin_ = -1;
};
