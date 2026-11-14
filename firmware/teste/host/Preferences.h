#pragma once
#include <limits>
struct Preferences {
  void begin(const char *, bool) {}
  // Corrupt/nonfinite stored calibration must not reach the servo PWM.
  float getFloat(const char *, float) { return std::numeric_limits<float>::quiet_NaN(); }
  void putFloat(const char *, float) {}
};
