// Host-only adapter for exercising the actual sketch; not an ESP32 timing/electrical model.
#pragma once
#include <algorithm>
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <deque>
#include <string>
#define ESP_ARDUINO_VERSION_MAJOR 3
constexpr int OUTPUT = 1, INPUT_PULLUP = 2, LOW = 0, HIGH = 1, SERIAL_8N1 = 0;
inline uint32_t clock_ms = 0;
inline int pins[40] = {}, pwm[40] = {};
inline uint32_t millis() { return clock_ms; }
inline uint32_t micros() { return clock_ms * 1000; }
inline void pinMode(int pin, int mode) { if (mode == INPUT_PULLUP) pins[pin] = HIGH; }
inline void digitalWrite(int pin, int value) { pins[pin] = value; }
inline int digitalRead(int pin) { return pins[pin]; }
inline int pwm_channels[40] = {};
inline bool ledcAttachChannel(int pin, uint32_t, int, int channel) { pwm_channels[pin] = channel; return true; }
inline void ledcWrite(int pin, uint32_t duty) { pwm[pin] = duty; }
template <typename T> T constrain(T value, T lo, T hi) { return std::min(std::max(value, lo), hi); }
struct HostSerial {
  std::deque<uint8_t> input;
  bool advance_on_read = false;
  void begin(int, int = 0, int = 0, int = 0) {}
  void setRxBufferSize(int) {}
  int available() const { return static_cast<int>(input.size()); }
  int read() { if (advance_on_read) ++clock_ms; auto b = input.front(); input.pop_front(); return b; }
  size_t write(const uint8_t *, size_t n) { return n; }
  void println(const char *) {}
  template <typename... Args> void printf(const char *, Args...) {}
  void send(const std::string &s) { input.insert(input.end(), s.begin(), s.end()); }
};
inline HostSerial Serial, Serial2;
