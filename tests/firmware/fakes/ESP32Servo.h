#pragma once
struct Servo {
  bool ready = false;
  void setPeriodHertz(int) {}
  void attach(int, int, int) { ready = true; }
  bool attached() { return ready; }
  void write(int angle) { assert(angle >= 0 && angle <= 180); }
};
