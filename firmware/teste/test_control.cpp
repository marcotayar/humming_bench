// Executes the real sketch with host-only I/O adapters. No claim about ESP32 hardware timing.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>
#ifndef AUTO_START
#define AUTO_START 0
#endif
#include "../bancada/bancada.ino"

static std::vector<uint8_t> frame(float roll, uint8_t sys = 1, uint8_t comp = 1, uint8_t compat = 0) {
  std::vector<uint8_t> f(40, 0);
  f[0] = 0xfd; f[1] = 28; f[3] = compat; f[5] = sys; f[6] = comp; f[7] = 30;
  memcpy(f.data() + 14, &roll, 4);
  uint16_t crc = 0xffff;
  for (size_t i = 1; i < 38; ++i) crc = mavmin::crcAcc(crc, f[i]);
  crc = mavmin::crcAcc(crc, mavmin::CRC_ATTITUDE);
  f[38] = crc & 255; f[39] = crc >> 8;
  return f;
}
static void receive(float roll) {
  auto f = frame(roll);
  Serial2.input.insert(Serial2.input.end(), f.begin(), f.end());
  loop();
}
static void command(const char *text) { Serial.send(text); loop(); }
static void stopped() { assert(duty_now == 0 && duty_target == 0 && pwm[PIN_M_PWM] == 0); }
int main() {
  setup();
  stopped();
  assert(pwm_channels[PIN_M_PWM] / 2 != pwm_channels[PIN_SERVO] / 2);
  assert(pulse_us == 1500 && servo_us_per_deg == 10 && servo_dir == 1 && !comp_on);
  command("c1\n");   // compensacao desligada na partida
  command("m100\n"); stopped(); // startup cannot arm
  clock_ms = 1000;
  Serial2.advance_on_read = true;
  receive(0.1f); // reception advances millis past the loop entry: no unsigned-underflow fault
  Serial2.advance_on_read = false;
  assert(!fault && have_att && attFresh());
  command("m100\n"); assert(duty_target == 100);
  clock_ms += 4; loop(); assert(duty_now > 0);
  command("s\n"); stopped(); // immediate, not a one-second down-ramp
  command("m100\n"); clock_ms += 4; loop();
  command("m0\n"); stopped();
  const float neutral = servo_neutral_us, gain = servo_us_per_deg;
  const char *invalid[] = {"m", "m256", "m-1", "m12x", "m1.5", "nNaN", "ninf", "n", "gNaN", "g1", "c", "c2", "stop", "dextra"};
  for (const char *s : invalid) {
    Serial.send(std::string(s) + "\n"); loop(); stopped();
    assert(servo_neutral_us == neutral && servo_us_per_deg == gain && comp_on && servo_dir == 1);
  }
  command("xxxxxxxxxxxxxxxxm100\n"); stopped(); // never execute an overflow suffix
  Serial.send(std::string("m100\0junk\n", 10)); loop(); stopped();
  command("c0\n"); assert(cmd_deg == 0 && pulse_us == neutral);
  command("c1\n"); assert(cmd_deg != 0);
  command("z\n"); const float zero = zero_deg;
  command("z\n"); assert(zero_deg == zero); // zero is idempotent between frames
  command("m100\n"); clock_ms += 4; loop();
  clock_ms = last_att_ms + ATT_TIMEOUT_MS + 1; loop(); stopped(); assert(fault);
  receive(0); command("m100\n"); stopped(); // fresh data alone does not clear latch
  command("r\n"); command("m100\n"); assert(duty_target == 100);
  for (float bad : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), 4.0f}) {
    const float prior_pulse = pulse_us;
    receive(bad); stopped(); assert(fault && !have_att && pulse_us == prior_pulse);
    command("r\n"); assert(fault);
    receive(0); command("r\n"); assert(!fault);
    command("m100\n");
  }
  motorStopNow();
  clock_ms = UINT32_MAX - 30; receive(0);
  clock_ms = 20; loop(); assert(!fault && attFresh());
  clock_ms = 80; loop(); assert(fault); stopped(); // timeout across millis rollover
  mavmin::Parser parser_test; mavmin::Attitude a;
  for (auto ids : {std::pair<int, int>{2, 1}, {1, 2}})
    for (auto b : frame(0, ids.first, ids.second)) assert(!parser_test.feed(b, a));
  bool accepted = false;
  for (auto b : frame(0.2f, 1, 1, 0x80)) accepted |= parser_test.feed(b, a);
  assert(accepted && a.roll == 0.2f); // unknown compatibility flags are ignorable
  puts("control: startup, watchdog/rollover, invalid attitude/commands, immediate stop, calibration and source filtering OK");
}
