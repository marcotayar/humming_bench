# Apêndices — código-fonte

## firmware/bancada/bancada.ino

````
// Bancada de compensacao de inclinacao de uma asa batente - ESP32 DevKit WROOM-32
// Pixhawk 6C Mini TELEM1 (460800 baud, MAVLink) -> Serial2 (GPIO26 RX, GPIO25 TX). Ligacoes: ../../eletrica/ligacoes.md
//
// Comandos pela USB (115200 baud, uma linha terminada em \n):
//   z        zera a inclinacao com a plataforma nivelada
//   c1 / c0  compensacao ligada / desligada (desligada = berco no neutro)
//   m<0-255> liga o N20 nesse PWM, com rampa (so arma com atitude valida)   s  para o motor
//   r        limpa a falha de perda de atitude (reinicio manual)
//   n<us>    pulso do neutro do servo        g<us/grau>  ganho do servo      d  inverte o sentido
//   w        grava a calibracao na flash      e  marca um evento (pisca o LED) para alinhar com o video
//   ?        mostra o estado
#include <Arduino.h>
#include <Preferences.h>
#include "mavlink_min.h"
#include <math.h>
#include <stdlib.h>

// ---- ponte H: deixar definido somente o driver realmente montado ---------------------------------------------------
#ifndef DRIVER_TB6612
#define DRIVER_TB6612 1          // 1 = TB6612FNG (PWMA/AIN1/AIN2/STBY); 0 = DRV8833 (AIN1 em PWM, AIN2 em nivel baixo)
#endif

constexpr int PIN_RX = 26, PIN_TX = 25;      // Pixhawk TELEM1 (lado esquerdo do ESP32): TX da Pixhawk em GPIO26, RX da Pixhawk em GPIO25
constexpr uint32_t TELEM_BAUD = 460800;       // deve ser igual a SER_TEL1_BAUD no PX4
constexpr int PIN_SERVO = 13;                // lado esquerdo do ESP32
constexpr int PIN_M_PWM = 17;    // TB6612: PWMA (TX2) | DRV8833: AIN1
constexpr int PIN_M_IN1 = 18;    // TB6612: AIN1 (D18) | DRV8833: AIN2 (fica em nivel baixo)
constexpr int PIN_M_IN2 = 5;     // TB6612: AIN2 (D5)  | DRV8833: nao usado
constexpr int PIN_M_STBY = 21;   // TB6612: STBY (D21) | DRV8833: nao usado (nSLEEP do modulo em nivel alto)
constexpr int PIN_DBG_RX = 32, PIN_DBG_CMD = 33, PIN_LED = 2;

constexpr float LIM_DEG = 20.0f;                 // curso util do berco
constexpr uint32_t ATT_TIMEOUT_MS = 100;         // perda de atitude -> desliga o motor
constexpr uint32_t SERVO_HZ = 50, MOTOR_HZ = 20000;
constexpr int SERVO_BITS = 16, MOTOR_BITS = 8;
constexpr int SERVO_CH = 0, MOTOR_CH = 2;        // canais em temporizadores diferentes (nucleos 2.x e 3.x)
constexpr float PULSE_MIN_US = 1300.0f, PULSE_MAX_US = 1700.0f;
#ifndef AUTO_START
#define AUTO_START 1             // 1 = compensacao e N20 ligam sozinhos ao energizar
#endif
constexpr uint8_t AUTO_PWM = 160;
constexpr uint32_t AUTO_START_MS = 5000;
bool auto_run = true;
constexpr float SERVO_BOOT_US = 1500.0f;        // posicao inicial do servo no reset: neutro com o braco reposicionado
constexpr uint32_t RAMP_STEP_MS = 4;             // 1 passo de PWM a cada 4 ms: 0 -> 255 em cerca de 1 s
constexpr float ATT_RATE_HZ = 50.0f;

// ---- PWM: o nucleo 3.x do ESP32 mudou a API do LEDC ----------------------------------------------------------------
#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void pwmBegin(int pin, int ch, uint32_t hz, int bits) { ledcAttachChannel(pin, hz, bits, ch); }
static void pwmWrite(int pin, int, uint32_t duty) { ledcWrite(pin, duty); }
#else
static void pwmBegin(int pin, int ch, uint32_t hz, int bits) { ledcSetup(ch, hz, bits); ledcAttachPin(pin, ch); }
static void pwmWrite(int, int ch, uint32_t duty) { ledcWrite(ch, duty); }
#endif

// ---- estado ------------------------------------------------------------------------------------------------------
Preferences prefs;
mavmin::Parser parser;
float servo_neutral_us = SERVO_BOOT_US, servo_us_per_deg = 10.0f, servo_dir = 1.0f;   // calibrar com a biela solta
float zero_deg = 0, base_deg = 0, cmd_deg = 0, pulse_us = SERVO_BOOT_US;
bool comp_on = false, fault = false, have_att = false;   // compensacao so liga com c1
uint32_t last_att_ms = 0, fault_ms = 0, att_count = 0, att_hz = 0, rate_t0 = 0, last_req_ms = 0, led_off_ms = 0;
uint8_t duty_target = 0, duty_now = 0, mav_seq = 0;
uint32_t ramp_t0 = 0;

static bool attFresh() { return have_att && millis() - last_att_ms <= ATT_TIMEOUT_MS; }

static void servoWriteUs(float us) {
  pulse_us = constrain(us, PULSE_MIN_US, PULSE_MAX_US);
  pwmWrite(PIN_SERVO, SERVO_CH, (uint32_t)(pulse_us * (float)(1UL << SERVO_BITS) * SERVO_HZ / 1e6f));
}

static void motorApply(uint8_t duty) {
  duty_now = duty;
#if DRIVER_TB6612
  digitalWrite(PIN_M_STBY, duty > 0);
#endif
  pwmWrite(PIN_M_PWM, MOTOR_CH, duty);
}

static void motorStopNow() { duty_target = 0; motorApply(0); }

static void motorSet(uint8_t duty) {              // armar exige atitude valida e ausencia de falha
  if (duty == 0) { motorStopNow(); return; }
  if (fault) { Serial.println("# recusado: falha ativa, envie r"); return; }
  if (!attFresh()) { Serial.println("# recusado: sem atitude valida"); return; }
  duty_target = duty;
}

static void requestAttitudeStream() {
  uint8_t f[48];
  const size_t n = mavmin::packSetMessageInterval(f, mav_seq++, 255, 190, 1, 1, mavmin::MSG_ATTITUDE, 1e6f / ATT_RATE_HZ);
  Serial2.write(f, n);
}

static void printStatus() {
  Serial.printf("# estado: atitude=%s %lu Hz base=%.2f cmd=%.2f pulso=%.0f comp=%d pwm=%u/%u falha=%d neutro=%.0f ganho=%.2f sentido=%+.0f crc_ruim=%lu\n",
                attFresh() ? "ok" : "ausente", (unsigned long)att_hz, base_deg, cmd_deg, pulse_us, comp_on, duty_now, duty_target,
                fault, servo_neutral_us, servo_us_per_deg, servo_dir, (unsigned long)parser.badCrc());
}

static void updateServo() {
  cmd_deg = comp_on ? constrain(-base_deg, -LIM_DEG, LIM_DEG) : 0.0f;
  servoWriteUs(servo_neutral_us + servo_dir * cmd_deg * servo_us_per_deg);
}

static bool numberArg(const char *s, float &value) {
  if (!*s) return false;
  char *end;
  value = strtof(s, &end);
  return end != s && *end == '\0' && isfinite(value);
}

static void handleCommand(const char *s) {
  float value = 0;
  const char op = s[0];
  if (op == 'm' || op == 'n' || op == 'g') {
    if (!numberArg(s + 1, value) ||
        (op == 'm' && (value < 0 || value > 255 || value != floorf(value))) ||
        (op == 'n' && (value < PULSE_MIN_US || value > PULSE_MAX_US)) ||
        (op == 'g' && (value < 2 || value > 25))) {
      Serial.println("# comando invalido"); return;
    }
  } else if (op == 'c' ? (strcmp(s, "c0") && strcmp(s, "c1")) : s[1] != '\0') {
    Serial.println("# comando invalido"); return;
  }
  switch (op) {
    case 'z':
      if (!attFresh()) { Serial.println("# recusado: sem atitude valida"); break; }
      zero_deg += base_deg; base_deg = 0; updateServo(); Serial.println("# zero ajustado"); break;
    case 'c': comp_on = s[1] == '1'; updateServo(); Serial.printf("# compensacao %s\n", comp_on ? "ligada" : "desligada"); break;
    case 'm': auto_run = value > 0; motorSet((uint8_t)value); break;
    case 's': auto_run = false; motorStopNow(); break;
    case 'r': if (attFresh()) { fault = false; Serial.println("# falha limpa"); } else Serial.println("# recusado: sem atitude valida"); break;
    case 'n': servo_neutral_us = value; updateServo(); break;
    case 'g': servo_us_per_deg = value; updateServo(); break;
    case 'd': servo_dir = -servo_dir; updateServo(); break;
    case 'w':
      prefs.putFloat("neutro", servo_neutral_us); prefs.putFloat("ganho", servo_us_per_deg); prefs.putFloat("sentido", servo_dir);
      Serial.println("# calibracao gravada"); break;
    case 'e': digitalWrite(PIN_LED, HIGH); led_off_ms = millis() + 200; Serial.printf("# EVENTO t_ms=%lu\n", (unsigned long)millis()); break;
    case '?': printStatus(); break;
    default: Serial.println("# comando desconhecido"); break;
  }
}

void setup() {
  pinMode(PIN_M_STBY, OUTPUT); digitalWrite(PIN_M_STBY, LOW);          // motor parado desde o reset
  pinMode(PIN_M_IN1, OUTPUT); pinMode(PIN_M_IN2, OUTPUT);
#if DRIVER_TB6612
  digitalWrite(PIN_M_IN1, HIGH); digitalWrite(PIN_M_IN2, LOW);        // sentido fixo
#else
  digitalWrite(PIN_M_IN1, LOW); digitalWrite(PIN_M_IN2, LOW);
#endif
  pwmBegin(PIN_M_PWM, MOTOR_CH, MOTOR_HZ, MOTOR_BITS); pwmWrite(PIN_M_PWM, MOTOR_CH, 0);
  pinMode(PIN_DBG_RX, OUTPUT); pinMode(PIN_DBG_CMD, OUTPUT); pinMode(PIN_LED, OUTPUT);

  Serial.begin(115200);
  Serial2.setRxBufferSize(1024);
  Serial2.begin(TELEM_BAUD, SERIAL_8N1, PIN_RX, PIN_TX);
  prefs.begin("bancada", false);
  servo_neutral_us = prefs.getFloat("neutro", servo_neutral_us);
  servo_us_per_deg = prefs.getFloat("ganho", servo_us_per_deg);
  servo_dir = prefs.getFloat("sentido", servo_dir);
  if (!isfinite(servo_neutral_us) || servo_neutral_us < PULSE_MIN_US || servo_neutral_us > PULSE_MAX_US) servo_neutral_us = SERVO_BOOT_US;
  if (!isfinite(servo_us_per_deg) || servo_us_per_deg < 2 || servo_us_per_deg > 25) servo_us_per_deg = 10;
  if (servo_dir != 1 && servo_dir != -1) servo_dir = 1;
  pwmBegin(PIN_SERVO, SERVO_CH, SERVO_HZ, SERVO_BITS);
  servoWriteUs(SERVO_BOOT_US);   // fica aqui ate chegar a primeira atitude valida
  Serial.println("# bancada pronta; ? mostra o estado");
  Serial.println("t_ms,base_graus,cmd_graus,pulso_us,pwm_n20,comp,falha,calc_us");
}

void loop() {
  static char cmd[16]; static size_t cmd_n = 0; static bool cmd_overflow = false;

  // 1. atitude: recepcao valida -> comando do berco -> pulso do servo
  mavmin::Attitude att;
  // Limitar o trabalho por volta para nao adiar indefinidamente a supervisao.
  for (unsigned budget = 512; budget && Serial2.available(); --budget) {
    if (!parser.feed((uint8_t)Serial2.read(), att)) continue;
    if (!isfinite(att.roll) || fabsf(att.roll) > 3.141593f) {
      motorStopNow(); fault = true; have_att = false; fault_ms = millis();
      Serial.println("# FALHA atitude invalida; PWM desligado"); continue;
    }
    const uint32_t t_rx = micros();
    digitalWrite(PIN_DBG_RX, HIGH);
    last_att_ms = millis(); have_att = true; att_count++;
    base_deg = att.roll * 57.29578f - zero_deg;
    updateServo();
    digitalWrite(PIN_DBG_CMD, HIGH);
    const uint32_t calc_us = micros() - t_rx;
    Serial.printf("%lu,%.2f,%.2f,%.1f,%u,%d,%d,%lu\n", (unsigned long)last_att_ms, base_deg, cmd_deg, pulse_us, duty_now, comp_on, fault,
                  (unsigned long)calc_us);
    digitalWrite(PIN_DBG_RX, LOW); digitalWrite(PIN_DBG_CMD, LOW);
  }
  // Capturar DEPOIS da UART: last_att_ms pode ter avancado durante a recepcao.
  const uint32_t now = millis();

  // 2. supervisao: perda de atitude desliga o PWM do motor na hora e trava ate o reinicio manual; o servo mantem o ultimo pulso
  if (!fault && have_att && now - last_att_ms > ATT_TIMEOUT_MS) {
    motorStopNow(); fault = true; fault_ms = now;
    Serial.printf("# FALHA perda de atitude: ultima em t_ms=%lu, PWM desligado em t_ms=%lu\n", (unsigned long)last_att_ms, (unsigned long)fault_ms);
  }

  // 3. rampa do N20
  if (duty_now != duty_target && now - ramp_t0 >= RAMP_STEP_MS) {
    ramp_t0 = now;
    motorApply(duty_now < duty_target ? duty_now + 1 : duty_now - 1);
  }

  // 4. taxa de atitude: mede a cada segundo e pede 50 Hz a Pixhawk enquanto estiver abaixo disso
  if (now - rate_t0 >= 1000) {
    att_hz = att_count; att_count = 0; rate_t0 = now;
    if (att_hz < (uint32_t)(0.8f * ATT_RATE_HZ) && now - last_req_ms >= 1000) { last_req_ms = now; requestAttitudeStream(); }
  }

  // 5. comandos pela USB, sem bloquear
  for (unsigned budget = 64; budget && Serial.available(); --budget) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmd_overflow) Serial.println("# comando longo descartado");
      else if (cmd_n) { cmd[cmd_n] = 0; handleCommand(cmd); }
      cmd_n = 0; cmd_overflow = false;
    } else if (!cmd_overflow) {
      if (c == '\0' || cmd_n == sizeof(cmd) - 1) cmd_overflow = true;
      else cmd[cmd_n++] = c;
    }
  }

  // 6. partida automatica (sem botao): com atitude continua por AUTO_START_MS, zera (so na primeira vez),
  //    liga a compensacao e o N20. Apos perda de atitude, retoma pela mesma regra. O comando s desativa.
#if AUTO_START
  static uint32_t stable_t0 = 0; static bool zeroed = false;
  if (!auto_run || !attFresh()) stable_t0 = now;
  else if ((fault || !duty_target) && now - stable_t0 >= AUTO_START_MS) {
    fault = false;
    if (!zeroed) { zero_deg += base_deg; base_deg = 0; zeroed = true; }
    comp_on = true; updateServo(); motorSet(AUTO_PWM);
    stable_t0 = now;
    Serial.println("# partida automatica: compensacao e motor ligados");
  }
  if (fault) stable_t0 = fault_ms > stable_t0 ? fault_ms : stable_t0;
#endif
  if (led_off_ms && now >= led_off_ms) { digitalWrite(PIN_LED, LOW); led_off_ms = 0; }
}

````

## firmware/bancada/mavlink_min.h

````
// MAVLink 2 minimo para a bancada: recebe ATTITUDE e monta o pedido de taxa de mensagem.
// So MAVLink 2 (ArduPilot: SERIAL1_PROTOCOL = 2, que e o padrao da TELEM1): o cabecalho do v2 permite descartar inicios falsos.
// C++ puro, sem dependencia do Arduino, para poder ser testado no computador (firmware/teste).
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace mavmin {

constexpr uint8_t STX_V2 = 0xFD;
constexpr uint32_t MSG_ATTITUDE = 30, MSG_COMMAND_LONG = 76;
constexpr uint8_t CRC_ATTITUDE = 39, CRC_COMMAND_LONG = 152;
constexpr uint16_t CMD_SET_MESSAGE_INTERVAL = 511;

inline uint16_t crcAcc(uint16_t crc, uint8_t b) {
  uint8_t t = b ^ (uint8_t)(crc & 0xFF);
  t ^= (uint8_t)(t << 4);
  return (uint16_t)((crc >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4));
}

struct Attitude {
  uint32_t time_boot_ms;
  float roll, pitch, yaw;        // rad
};

// Alimentar byte a byte. Devolve true quando fecha uma ATTITUDE com CRC valido; as demais mensagens sao descartadas.
// Depois de um quadro invalido a busca recomeca no byte seguinte ao inicio falso, para nao perder os quadros bons que vem atras.
class Parser {
 public:
  // Bancada ponto a ponto: somente o autopiloto configurado (SYSID_THISMAV=1).
  explicit Parser(uint8_t system = 1, uint8_t component = 1) : system_(system), component_(component) {}
  bool feed(uint8_t b, Attitude &out) {
    buf_[n_++] = b;
    for (;;) {
      size_t skip = 0;
      while (skip < n_ && buf_[skip] != STX_V2) skip++;
      drop(skip);
      if (n_ < 4) return false;
      if (buf_[2] & ~uint8_t(1)) { drop(1); continue; }                    // incompatibilidade desconhecida; compat_flags podem ser ignorados
      const size_t need = 12u + buf_[1] + (buf_[2] ? 13u : 0u);             // +13: assinatura
      if (n_ < need) return false;
      const int r = finish(out);
      if (r < 0) { drop(1); continue; }
      drop(need);
      if (r > 0) return true;
    }
  }
  uint32_t badCrc() const { return bad_crc_; }

 private:
  void drop(size_t k) {
    if (k == 0) return;
    n_ -= k;
    memmove(buf_, buf_ + k, n_);
  }
  // 1 = ATTITUDE valida, 0 = outra mensagem (ignorada), -1 = CRC errado
  int finish(Attitude &out) {
    const size_t hdr = 10, len = buf_[1];
    const uint32_t id = (uint32_t)buf_[7] | ((uint32_t)buf_[8] << 8) | ((uint32_t)buf_[9] << 16);
    if (id != MSG_ATTITUDE || buf_[5] != system_ || buf_[6] != component_) return 0;
    if (len == 0 || len > 28) return -1;                               // ATTITUDE nao tem extensoes
    uint16_t crc = 0xFFFF;
    for (size_t i = 1; i < hdr + len; i++) crc = crcAcc(crc, buf_[i]);
    crc = crcAcc(crc, CRC_ATTITUDE);
    if (crc != (uint16_t)(buf_[hdr + len] | (buf_[hdr + len + 1] << 8))) { bad_crc_++; return -1; }
    uint8_t p[28] = {0};                               // o v2 corta zeros do fim do payload: completar
    memcpy(p, &buf_[hdr], len < sizeof(p) ? len : sizeof(p));
    memcpy(&out.time_boot_ms, p, 4);
    memcpy(&out.roll, p + 4, 4);
    memcpy(&out.pitch, p + 8, 4);
    memcpy(&out.yaw, p + 12, 4);
    return 1;
  }
  uint8_t buf_[300];
  size_t n_ = 0;
  uint32_t bad_crc_ = 0;
  uint8_t system_, component_;
};

// COMMAND_LONG com MAV_CMD_SET_MESSAGE_INTERVAL em MAVLink 2. Devolve o numero de bytes escritos em out (>= 48 bytes livres).
inline size_t packSetMessageInterval(uint8_t *out, uint8_t seq, uint8_t sysid, uint8_t compid, uint8_t target_sys,
                                     uint8_t target_comp, uint32_t msgid, float interval_us) {
  uint8_t p[33] = {0};
  const float p1 = (float)msgid;
  memcpy(p, &p1, 4);
  memcpy(p + 4, &interval_us, 4);
  p[28] = (uint8_t)(CMD_SET_MESSAGE_INTERVAL & 0xFF);
  p[29] = (uint8_t)(CMD_SET_MESSAGE_INTERVAL >> 8);
  p[30] = target_sys;
  p[31] = target_comp;
  size_t len = sizeof(p);
  while (len > 1 && p[len - 1] == 0) len--;            // regra do MAVLink 2: cortar zeros do fim
  out[0] = STX_V2; out[1] = (uint8_t)len; out[2] = 0; out[3] = 0; out[4] = seq; out[5] = sysid; out[6] = compid;
  out[7] = (uint8_t)(MSG_COMMAND_LONG & 0xFF); out[8] = 0; out[9] = 0;
  memcpy(out + 10, p, len);
  uint16_t crc = 0xFFFF;
  for (size_t i = 1; i < 10 + len; i++) crc = crcAcc(crc, out[i]);
  crc = crcAcc(crc, CRC_COMMAND_LONG);
  out[10 + len] = (uint8_t)(crc & 0xFF);
  out[11 + len] = (uint8_t)(crc >> 8);
  return 12 + len;
}

}  // namespace mavmin

````

## firmware/bancada_rt/bancada_rt.ino

````
// Bancada de compensacao de uma asa batente - entrega final SEM0544.
// Mesmas funcionalidades em duas arquiteturas, com a mesma instrumentacao:
//   USE_RTOS 0 = sequencial (superloop)      USE_RTOS 1 = concorrente (tarefas FreeRTOS no nucleo 1)
// O firmware validado em bancada continua em ../bancada/ e nao depende deste.
//
// Comandos (USB, 115200): z c0 c1 m<pwm> s r n<us> g<us/grau> d w ?   (como no firmware original)
//   k   imprime as metricas      K   zera as metricas
//   T1/T0 ensaio: ATTITUDE gerada na propria ESP, em loopback interno da UART (sem a Pixhawk)
//   P     no ensaio, interrompe o gerador por 300 ms (mede a deteccao de perda)
//   L<ms> carga artificial: ocupa a CPU por <ms> a cada 23 ms (0 a 18)      q0/q1 desliga/liga o CSV
#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <stdlib.h>
#include <esp_timer.h>
#include <driver/uart.h>
#include "mavlink_min.h"

#ifndef USE_RTOS
#define USE_RTOS 1
#endif

// ---- hardware (montagem real, TB6612FNG) ----
constexpr int PIN_RX = 26, PIN_TX = 25, PIN_SERVO = 13;
constexpr int PIN_PWMA = 17, PIN_AIN1 = 18, PIN_AIN2 = 5, PIN_STBY = 21;
constexpr int PIN_DBG_RX = 32, PIN_DBG_CMD = 33;      // analisador logico: processando atitude / comando aplicado
constexpr uint32_t TELEM_BAUD = 460800;
constexpr float PULSE_MIN_US = 1300, PULSE_MAX_US = 1700, SERVO_BOOT_US = 1500, LIM_DEG = 20;
constexpr int SERVO_CH = 0, MOTOR_CH = 2, SERVO_BITS = 16;
constexpr uint8_t AUTO_PWM = 160;

// ---- requisitos temporais ----
constexpr uint32_t D_CMD_US = 5000;        // chegada dos bytes -> comando do servo atualizado
constexpr uint32_t ATT_TIMEOUT_MS = 100;   // perda de atitude -> motor desligado
constexpr uint32_t RAMP_MS = 4, SUPERV_MS = 10, AUTO_START_MS = 5000, LOAD_PERIOD_MS = 23;
constexpr float ATT_RATE_HZ = 50;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void pwmBegin(int pin, int ch, uint32_t hz, int bits) { ledcAttachChannel(pin, hz, bits, ch); }
static void pwmWrite(int pin, int, uint32_t d) { ledcWrite(pin, d); }
#else
static void pwmBegin(int pin, int ch, uint32_t hz, int bits) { ledcSetup(ch, hz, bits); ledcAttachPin(pin, ch); }
static void pwmWrite(int, int ch, uint32_t d) { ledcWrite(ch, d); }
#endif

// ---- estado compartilhado (protegido por mtx na versao concorrente) ----
struct State {
  float neutral = 1450, gain = 10, dir = 1, zero = 0, base = 0, cmd = 0, pulse = SERVO_BOOT_US;
  uint8_t duty_target = 0, duty_now = 0;
  bool comp = false, fault = false, have_att = false, auto_run = true, zeroed = false, log_on = true;
  uint32_t last_att_ms = 0, att_count = 0, att_hz = 0, stable_t0 = 0, load_ms = 0;
} st;

struct Stat {                                  // media, extremos e desvio (Welford)
  uint32_t n = 0, mn = UINT32_MAX, mx = 0; double mean = 0, m2 = 0;
  void add(uint32_t v) { n++; if (v < mn) mn = v; if (v > mx) mx = v; const double d = v - mean; mean += d / n; m2 += d * (v - mean); }
  double sd() const { return n > 1 ? sqrt(m2 / (n - 1)) : 0; }
};
struct Metrics { Stat period, latency, exec, ramp, detect, e2e; uint32_t miss = 0, losses = 0; } met;

struct Sample { uint32_t t_ms; float base, cmd, pulse; uint8_t duty; uint32_t lat_us; };

static mavmin::Parser parser;
static Preferences prefs;
static volatile bool rx_pending = false;
static volatile uint32_t rx_t_us = 0;          // instante do primeiro bloco ainda nao consumido
static uint8_t mav_seq = 0;

// ---- ensaio: gerador de ATTITUDE no nucleo 0 (tarefa do esp_timer), igual para as duas versoes ----
constexpr size_t GEN_LEN = 40;                                      // 10 cabecalho + 28 dados + 2 CRC
constexpr uint32_t GEN_TX_US = GEN_LEN * 10UL * 1000000UL / TELEM_BAUD;
static volatile bool test_on = false;
static volatile uint32_t gen_t_us = 0, gen_seq = 0, gen_pause_until = 0;
static esp_timer_handle_t gen_timer;

static void generate(void *) {
  if ((int32_t)(gen_pause_until - millis()) > 0) return;
  uint8_t f[GEN_LEN] = {mavmin::STX_V2, 28, 0, 0, 0, 1, 1, (uint8_t)mavmin::MSG_ATTITUDE, 0, 0};
  const uint32_t seq = gen_seq + 1;
  const float roll = 0.0873f * sinf(seq * 0.0628f);                 // +-5 graus, periodo de 2 s
  f[4] = (uint8_t)seq;
  memcpy(f + 10, &seq, 4);                                          // time_boot_ms carrega o numero de sequencia
  memcpy(f + 14, &roll, 4);
  uint16_t crc = 0xFFFF;
  for (size_t i = 1; i < 38; i++) crc = mavmin::crcAcc(crc, f[i]);
  crc = mavmin::crcAcc(crc, mavmin::CRC_ATTITUDE);
  f[38] = crc & 0xFF; f[39] = crc >> 8;
  gen_seq = seq; gen_t_us = micros();
  Serial2.write(f, GEN_LEN);
}

static void setTest(bool on) {
  if (on == test_on) return;
  if (on) { test_on = true; uart_set_loop_back(UART_NUM_2, true); esp_timer_start_periodic(gen_timer, 20000); }
  else { esp_timer_stop(gen_timer); uart_set_loop_back(UART_NUM_2, false); test_on = false; }
}

#if USE_RTOS
static SemaphoreHandle_t mtx;                  // mutex com heranca de prioridade
static QueueHandle_t log_q;
static TaskHandle_t att_task;
static uint32_t log_drops = 0;
struct Lock { Lock() { xSemaphoreTake(mtx, portMAX_DELAY); } ~Lock() { xSemaphoreGive(mtx); } };
#else
struct Lock { Lock() {} };
#endif

// ---- atuadores (chamar com o estado travado) ----
static void servoWrite(float us) {
  st.pulse = constrain(us, PULSE_MIN_US, PULSE_MAX_US);
  pwmWrite(PIN_SERVO, SERVO_CH, (uint32_t)(st.pulse * 65536.0f * 50.0f / 1e6f));
}
static void updateServo() {
  st.cmd = st.comp ? constrain(-st.base, -LIM_DEG, LIM_DEG) : 0.0f;
  servoWrite(st.neutral + st.dir * st.cmd * st.gain);
}
static void motorApply(uint8_t d) { st.duty_now = d; digitalWrite(PIN_STBY, d > 0); pwmWrite(PIN_PWMA, MOTOR_CH, d); }
static void motorStop() { st.duty_target = 0; motorApply(0); }
static bool attFresh() { return st.have_att && millis() - st.last_att_ms <= ATT_TIMEOUT_MS; }

// ---- funcoes do sistema: identicas nas duas versoes ----
static void onUart() {                         // roda na tarefa de eventos da UART, nas duas versoes
  if (!Serial2.available()) return;            // aviso atrasado de bytes ja lidos: nao marcar instante
  if (!rx_pending) { rx_t_us = micros(); rx_pending = true; }
#if USE_RTOS
  if (att_task) xTaskNotifyGive(att_task);
#endif
}

static void printSample(const Sample &s) {
  Serial.printf("%lu,%.2f,%.2f,%.1f,%u,%lu\n", (unsigned long)s.t_ms, s.base, s.cmd, s.pulse, s.duty, (unsigned long)s.lat_us);
}

static void serviceAttitude() {
  const uint32_t t_arrival = rx_t_us; const bool had = rx_pending; rx_pending = false;
  mavmin::Attitude att;
  for (unsigned budget = 1024; budget && Serial2.available(); --budget) {
    if (!parser.feed((uint8_t)Serial2.read(), att)) continue;
    const uint32_t t0 = micros();
    digitalWrite(PIN_DBG_RX, HIGH);
    Sample s; bool log_now;
    {
      Lock l;
      if (!isfinite(att.roll) || fabsf(att.roll) > 3.141593f) { motorStop(); st.fault = true; st.have_att = false; continue; }
      static uint32_t prev_us = 0;
      if (prev_us && st.have_att && !st.fault) met.period.add(t0 - prev_us);
      prev_us = t0;
      st.last_att_ms = millis(); st.have_att = true; st.att_count++;
      st.base = att.roll * 57.29578f - st.zero;
      updateServo();
      digitalWrite(PIN_DBG_CMD, HIGH);
      const uint32_t t1 = micros(), lat = t1 - (had ? t_arrival : t0);
      met.latency.add(lat); met.exec.add(t1 - t0);
      uint32_t checked = lat;                                       // com a Pixhawk: aviso da UART -> comando
      if (test_on && att.time_boot_ms == gen_seq) {                 // no ensaio: envio -> comando, menos a transmissao
        const uint32_t d = t1 - gen_t_us; checked = d > GEN_TX_US ? d - GEN_TX_US : 0; met.e2e.add(checked);
      } else if (test_on) checked = D_CMD_US + 1;                   // quadro ja superado por um mais novo: prazo perdido
      if (checked > D_CMD_US) met.miss++;
      s = {st.last_att_ms, st.base, st.cmd, st.pulse, st.duty_now, lat}; log_now = st.log_on;
    }
    digitalWrite(PIN_DBG_RX, LOW); digitalWrite(PIN_DBG_CMD, LOW);
    if (!log_now) continue;
#if USE_RTOS
    if (xQueueSend(log_q, &s, 0) != pdTRUE) log_drops++;      // nunca bloqueia o controle
#else
    printSample(s);                                          // pode bloquear o laco: limitacao da versao sequencial
#endif
  }
  // um aviso que chegou durante a leitura acima ja foi consumido: descartar o instante velho
  if (!Serial2.available()) rx_pending = false;
}

static void supervise() {
  Lock l;
  const uint32_t now = millis(), age = now - st.last_att_ms;
  if (!st.fault && st.have_att && age > ATT_TIMEOUT_MS) {
    motorStop(); st.fault = true; met.losses++; met.detect.add(age);
  }
  if (!st.auto_run || !attFresh()) st.stable_t0 = now;
  else if ((st.fault || !st.duty_target) && now - st.stable_t0 >= AUTO_START_MS) {
    st.fault = false;
    if (!st.zeroed) { st.zero += st.base; st.base = 0; st.zeroed = true; }
    st.comp = true; updateServo(); st.duty_target = AUTO_PWM; st.stable_t0 = now;
  }
  if (st.fault && st.duty_target) motorStop();
}

static void rampStep() {
  static uint32_t prev_us = 0; static bool ramping = false;
  Lock l;
  if (st.duty_now == st.duty_target) { ramping = false; return; }
  const uint32_t t = micros();
  if (ramping) met.ramp.add(t - prev_us);
  prev_us = t; ramping = true;
  motorApply(st.duty_now < st.duty_target ? st.duty_now + 1 : st.duty_now - 1);
}

static void streamRequest() {                  // a cada 1 s: mede a taxa e pede ATTITUDE se estiver baixa
  uint32_t hz;
  { Lock l; hz = st.att_hz = st.att_count; st.att_count = 0; }
  if (!test_on && hz < (uint32_t)(0.8f * ATT_RATE_HZ)) {
    uint8_t f[48];
    const size_t n = mavmin::packSetMessageInterval(f, mav_seq++, 255, 190, 1, 1, mavmin::MSG_ATTITUDE, 1e6f / ATT_RATE_HZ);
    Serial2.write(f, n);
  }
}

static void printStat(const char *name, const Stat &s) {
  Serial.printf("# M %s n=%lu media=%.1f min=%lu max=%lu dp=%.1f\n", name, (unsigned long)s.n, s.mean,
                (unsigned long)(s.n ? s.mn : 0), (unsigned long)s.mx, s.sd());
}

static void handleCommand(const char *c) {
  const char op = c[0];
  char *end = nullptr;
  const float v = c[1] ? strtof(c + 1, &end) : 0;
  const bool num = c[1] && end && !*end && isfinite(v);
  if (op == 'k') {
    Metrics m; uint32_t hz, load;
    { Lock l; m = met; hz = st.att_hz; load = st.load_ms; }
    Serial.printf("# M versao=%s carga_ms=%lu atitude_hz=%lu\n", USE_RTOS ? "rtos" : "sequencial", (unsigned long)load, (unsigned long)hz);
    printStat("periodo_us", m.period); printStat("latencia_us", m.latency); printStat("execucao_us", m.exec);
    printStat("ensaio_us", m.e2e);
    printStat("rampa_us", m.ramp); printStat("deteccao_perda_ms", m.detect);
    Serial.printf("# M deadlines_perdidos=%lu perdas_atitude=%lu\n", (unsigned long)m.miss, (unsigned long)m.losses);
#if USE_RTOS
    Serial.printf("# M log_descartado=%lu\n", (unsigned long)log_drops);
#endif
    Serial.println("# M fim");
    return;
  }
  if (op == 'T' && num) {                    // fora do mutex; motor parado ao trocar de fonte de dados
    { Lock l; st.auto_run = false; motorStop(); }
    setTest(v != 0);
    { Lock l; st.have_att = false; st.fault = false; st.comp = v != 0; met = Metrics(); }
    Serial.printf("# ensaio %s\n", test_on ? "ligado" : "desligado"); return;
  }
  if (op == 'P' && !c[1]) { gen_pause_until = millis() + 300; Serial.println("# gerador pausado 300 ms"); return; }
  Lock l;                                     // comandos sao raros; respostas curtas cabem no buffer de TX
  if (op == 'K' && !c[1]) met = Metrics();
  else if (op == 'L' && num && v >= 0 && v <= 18) st.load_ms = (uint32_t)v;
  else if (op == 'q' && num) st.log_on = v != 0;
  else if (op == 'c' && num) { st.comp = v != 0; updateServo(); }
  else if (op == 'm' && num && v >= 0 && v <= 255) {
    st.auto_run = v > 0;
    if (v == 0) motorStop(); else if (!st.fault && attFresh()) st.duty_target = (uint8_t)v;
  }
  else if (op == 's' && !c[1]) { st.auto_run = false; motorStop(); }
  else if (op == 'r' && !c[1] && attFresh()) st.fault = false;
  else if (op == 'z' && !c[1] && attFresh()) { st.zero += st.base; st.base = 0; st.zeroed = true; updateServo(); }
  else if (op == 'n' && num && v >= PULSE_MIN_US && v <= PULSE_MAX_US) { st.neutral = v; updateServo(); }
  else if (op == 'g' && num && v >= 2 && v <= 25) { st.gain = v; updateServo(); }
  else if (op == 'd' && !c[1]) { st.dir = -st.dir; updateServo(); }
  else if (op == 'w' && !c[1] && !st.duty_now) { prefs.putFloat("neutro", st.neutral); prefs.putFloat("ganho", st.gain); prefs.putFloat("sentido", st.dir); }
  else if (op != '?') { Serial.println("# comando invalido ou recusado"); return; }
  Serial.printf("# estado: atitude=%s %lu Hz base=%.2f pulso=%.0f comp=%d pwm=%u/%u falha=%d carga=%lu\n", attFresh() ? "ok" : "ausente",
                (unsigned long)st.att_hz, st.base, st.pulse, st.comp, st.duty_now, st.duty_target, st.fault, (unsigned long)st.load_ms);
}

static void serviceConsole() {
  static char buf[16]; static size_t n = 0; static bool over = false;
  for (unsigned budget = 64; budget && Serial.available(); --budget) {
    const char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') { if (n && !over) { buf[n] = 0; handleCommand(buf); } n = 0; over = false; }
    else if (n < sizeof(buf) - 1) buf[n++] = ch; else over = true;
  }
}

static void burnLoad() {                       // trabalho nao critico simulado
  const uint32_t dur = st.load_ms * 1000UL, t0 = micros();
  while (micros() - t0 < dur) {}
}

#if USE_RTOS
// ---- versao concorrente ----
//  tarefa      ativacao                    T / D              prioridade
//  supervisao  periodica                   10 ms / 10 ms      5
//  atitude     notificacao da UART         ~20 ms / 5 ms      4
//  rampa       periodica                   4 ms / 4 ms        3
//  console     periodica                   10 ms / sem rigor  2
//  log, carga  fila / periodica            sem prazo / 23 ms  1
static void taskSupervisor(void *) { TickType_t w = xTaskGetTickCount(); for (;;) { supervise(); vTaskDelayUntil(&w, pdMS_TO_TICKS(SUPERV_MS)); } }
static void taskAttitude(void *) { for (;;) { ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20)); serviceAttitude(); } }
static void taskRamp(void *) { TickType_t w = xTaskGetTickCount(); for (;;) { rampStep(); vTaskDelayUntil(&w, pdMS_TO_TICKS(RAMP_MS)); } }
static void taskConsole(void *) {
  uint32_t t = 0;
  for (;;) { serviceConsole(); if (millis() - t >= 1000) { t = millis(); streamRequest(); } vTaskDelay(pdMS_TO_TICKS(10)); }
}
static void taskLog(void *) { Sample s; for (;;) if (xQueueReceive(log_q, &s, portMAX_DELAY) == pdTRUE) printSample(s); }
static void taskLoad(void *) { TickType_t w = xTaskGetTickCount(); for (;;) { burnLoad(); vTaskDelayUntil(&w, pdMS_TO_TICKS(LOAD_PERIOD_MS)); } }
#endif

void setup() {
  pinMode(PIN_STBY, OUTPUT); digitalWrite(PIN_STBY, LOW);
  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT); digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, LOW);
  pwmBegin(PIN_PWMA, MOTOR_CH, 20000, 8); pwmWrite(PIN_PWMA, MOTOR_CH, 0);
  pinMode(PIN_DBG_RX, OUTPUT); pinMode(PIN_DBG_CMD, OUTPUT);
  Serial.begin(115200);
  prefs.begin("bancada", false);               // mesma calibracao do firmware original
  st.neutral = prefs.getFloat("neutro", st.neutral); st.gain = prefs.getFloat("ganho", st.gain); st.dir = prefs.getFloat("sentido", st.dir);
  if (!(st.neutral >= PULSE_MIN_US && st.neutral <= PULSE_MAX_US)) st.neutral = 1450;
  if (!(st.gain >= 2 && st.gain <= 25)) st.gain = 10;
  if (st.dir != 1 && st.dir != -1) st.dir = 1;
  pwmBegin(PIN_SERVO, SERVO_CH, 50, SERVO_BITS); servoWrite(SERVO_BOOT_US);
#if USE_RTOS
  mtx = xSemaphoreCreateMutex(); log_q = xQueueCreate(32, sizeof(Sample));
#endif
  Serial2.setRxBufferSize(2048);
  Serial2.begin(TELEM_BAUD, SERIAL_8N1, PIN_RX, PIN_TX);
  Serial2.setRxTimeout(1);
  st.stable_t0 = millis();
#if USE_RTOS
  xTaskCreatePinnedToCore(taskAttitude, "atitude", 4096, nullptr, 4, &att_task, 1);
  xTaskCreatePinnedToCore(taskSupervisor, "superv", 3072, nullptr, 5, nullptr, 1);
  xTaskCreatePinnedToCore(taskRamp, "rampa", 2048, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(taskConsole, "console", 4096, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(taskLog, "log", 4096, nullptr, 1, nullptr, 1);
  xTaskCreatePinnedToCore(taskLoad, "carga", 2048, nullptr, 1, nullptr, 1);
#endif
  Serial2.onReceive(onUart);
  esp_timer_create_args_t args = {};
  args.callback = generate; args.name = "gerador";
  esp_timer_create(&args, &gen_timer);
  Serial.printf("# bancada_rt pronta, versao %s\n", USE_RTOS ? "rtos" : "sequencial");
}

void loop() {
#if USE_RTOS
  vTaskDelay(pdMS_TO_TICKS(1000));
#else
  // ---- versao sequencial: tudo em serie ----
  static uint32_t t_sup = 0, t_ramp = 0, t_req = 0, t_load = 0;
  serviceAttitude();
  if (millis() - t_sup >= SUPERV_MS) { t_sup = millis(); supervise(); }
  if (millis() - t_ramp >= RAMP_MS) { t_ramp = millis(); rampStep(); }
  if (millis() - t_req >= 1000) { t_req = millis(); streamRequest(); }
  serviceConsole();
  if (millis() - t_load >= LOAD_PERIOD_MS) { t_load = millis(); burnLoad(); }
#endif
}

````

## firmware/bancada_rt/mavlink_min.h

````
// MAVLink 2 minimo para a bancada: recebe ATTITUDE e monta o pedido de taxa de mensagem.
// So MAVLink 2 (ArduPilot: SERIAL1_PROTOCOL = 2, que e o padrao da TELEM1): o cabecalho do v2 permite descartar inicios falsos.
// C++ puro, sem dependencia do Arduino, para poder ser testado no computador (firmware/teste).
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace mavmin {

constexpr uint8_t STX_V2 = 0xFD;
constexpr uint32_t MSG_ATTITUDE = 30, MSG_COMMAND_LONG = 76;
constexpr uint8_t CRC_ATTITUDE = 39, CRC_COMMAND_LONG = 152;
constexpr uint16_t CMD_SET_MESSAGE_INTERVAL = 511;

inline uint16_t crcAcc(uint16_t crc, uint8_t b) {
  uint8_t t = b ^ (uint8_t)(crc & 0xFF);
  t ^= (uint8_t)(t << 4);
  return (uint16_t)((crc >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4));
}

struct Attitude {
  uint32_t time_boot_ms;
  float roll, pitch, yaw;        // rad
};

// Alimentar byte a byte. Devolve true quando fecha uma ATTITUDE com CRC valido; as demais mensagens sao descartadas.
// Depois de um quadro invalido a busca recomeca no byte seguinte ao inicio falso, para nao perder os quadros bons que vem atras.
class Parser {
 public:
  // Bancada ponto a ponto: somente o autopiloto configurado (SYSID_THISMAV=1).
  explicit Parser(uint8_t system = 1, uint8_t component = 1) : system_(system), component_(component) {}
  bool feed(uint8_t b, Attitude &out) {
    buf_[n_++] = b;
    for (;;) {
      size_t skip = 0;
      while (skip < n_ && buf_[skip] != STX_V2) skip++;
      drop(skip);
      if (n_ < 4) return false;
      if (buf_[2] & ~uint8_t(1)) { drop(1); continue; }                    // incompatibilidade desconhecida; compat_flags podem ser ignorados
      const size_t need = 12u + buf_[1] + (buf_[2] ? 13u : 0u);             // +13: assinatura
      if (n_ < need) return false;
      const int r = finish(out);
      if (r < 0) { drop(1); continue; }
      drop(need);
      if (r > 0) return true;
    }
  }
  uint32_t badCrc() const { return bad_crc_; }

 private:
  void drop(size_t k) {
    if (k == 0) return;
    n_ -= k;
    memmove(buf_, buf_ + k, n_);
  }
  // 1 = ATTITUDE valida, 0 = outra mensagem (ignorada), -1 = CRC errado
  int finish(Attitude &out) {
    const size_t hdr = 10, len = buf_[1];
    const uint32_t id = (uint32_t)buf_[7] | ((uint32_t)buf_[8] << 8) | ((uint32_t)buf_[9] << 16);
    if (id != MSG_ATTITUDE || buf_[5] != system_ || buf_[6] != component_) return 0;
    if (len == 0 || len > 28) return -1;                               // ATTITUDE nao tem extensoes
    uint16_t crc = 0xFFFF;
    for (size_t i = 1; i < hdr + len; i++) crc = crcAcc(crc, buf_[i]);
    crc = crcAcc(crc, CRC_ATTITUDE);
    if (crc != (uint16_t)(buf_[hdr + len] | (buf_[hdr + len + 1] << 8))) { bad_crc_++; return -1; }
    uint8_t p[28] = {0};                               // o v2 corta zeros do fim do payload: completar
    memcpy(p, &buf_[hdr], len < sizeof(p) ? len : sizeof(p));
    memcpy(&out.time_boot_ms, p, 4);
    memcpy(&out.roll, p + 4, 4);
    memcpy(&out.pitch, p + 8, 4);
    memcpy(&out.yaw, p + 12, 4);
    return 1;
  }
  uint8_t buf_[300];
  size_t n_ = 0;
  uint32_t bad_crc_ = 0;
  uint8_t system_, component_;
};

// COMMAND_LONG com MAV_CMD_SET_MESSAGE_INTERVAL em MAVLink 2. Devolve o numero de bytes escritos em out (>= 48 bytes livres).
inline size_t packSetMessageInterval(uint8_t *out, uint8_t seq, uint8_t sysid, uint8_t compid, uint8_t target_sys,
                                     uint8_t target_comp, uint32_t msgid, float interval_us) {
  uint8_t p[33] = {0};
  const float p1 = (float)msgid;
  memcpy(p, &p1, 4);
  memcpy(p + 4, &interval_us, 4);
  p[28] = (uint8_t)(CMD_SET_MESSAGE_INTERVAL & 0xFF);
  p[29] = (uint8_t)(CMD_SET_MESSAGE_INTERVAL >> 8);
  p[30] = target_sys;
  p[31] = target_comp;
  size_t len = sizeof(p);
  while (len > 1 && p[len - 1] == 0) len--;            // regra do MAVLink 2: cortar zeros do fim
  out[0] = STX_V2; out[1] = (uint8_t)len; out[2] = 0; out[3] = 0; out[4] = seq; out[5] = sysid; out[6] = compid;
  out[7] = (uint8_t)(MSG_COMMAND_LONG & 0xFF); out[8] = 0; out[9] = 0;
  memcpy(out + 10, p, len);
  uint16_t crc = 0xFFFF;
  for (size_t i = 1; i < 10 + len; i++) crc = crcAcc(crc, out[i]);
  crc = crcAcc(crc, CRC_COMMAND_LONG);
  out[10 + len] = (uint8_t)(crc & 0xFF);
  out[11 + len] = (uint8_t)(crc >> 8);
  return 12 + len;
}

}  // namespace mavmin

````

## firmware/bancada_rt/medir.py

````
#!/usr/bin/env python3
"""Mede a versao gravada em varias cargas, em modo de ensaio (loopback). DEIXE A FONTE DESLIGADA. Uso: python3 medir.py [porta] > resultado.txt  (precisa de pyserial).
Abrir a porta reinicia a ESP."""
import sys, time, serial

s = serial.Serial(sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0", 115200, timeout=0.2)

def send(c):
    s.write((c + "\n").encode()); time.sleep(0.3)

time.sleep(2)
try:
    send("T1"); send("q1"); send("r")
    for load in (0, 5, 10, 15):
        send(f"L{load}"); time.sleep(2); send("s"); send("r"); send("K"); send("m160")
        t = time.time()
        while time.time() - t < 60:
            s.read(4096)
        send("P"); time.sleep(1)
        s.reset_input_buffer(); send("k")
        t, out = time.time(), b""
        while b"# M fim" not in out and time.time() - t < 5:
            out += s.read(4096)
        print("\n".join(l for l in out.decode(errors="replace").splitlines() if l.startswith("# M")), flush=True)
finally:
    send("L0"); send("s"); send("T0")

````

## firmware/teste/run_teste.py

````
"""Confere controle real (.ino com adaptadores de I/O) e MAVLink contra pymavlink, sem hardware.
Uso: ../../.venv/bin/python run_teste.py   (precisa de g++ e pymavlink).
Os adaptadores nao validam temporizacao, PWM real, corrente ou movimento fisico."""
import os, random, struct, subprocess, sys, tempfile
from pymavlink.dialects.v20 import common as mav2

HERE = os.path.dirname(os.path.abspath(__file__))
temp_dir = tempfile.TemporaryDirectory(prefix="humming_firmware_")
exe = os.path.join(temp_dir.name, "test_mavlink")
subprocess.run(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-o", exe, os.path.join(HERE, "test_mavlink.cpp")], check=True)

for driver in (0, 1):
    control = exe + f"_control_{driver}"
    subprocess.run(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra",
                    f"-DDRIVER_TB6612={driver}", "-I" + os.path.join(HERE, "host"),
                    "-o", control, os.path.join(HERE, "test_control.cpp")], check=True)
    subprocess.run([control], check=True)

rng = random.Random(1)
f32 = lambda x: struct.unpack("<f", struct.pack("<f", x))[0]
m2 = mav2.MAVLink(None, srcSystem=1, srcComponent=1)
stream, expected = bytearray(), []


def attitude(m, t, r, p, y, rates=(0.01, -0.02, 0.03)):
    return m.attitude_encode(t, r, p, y, *rates).pack(m)


for i in range(400):
    t, r, p, y = 1000 + 20 * i, rng.uniform(-0.4, 0.4), rng.uniform(-0.4, 0.4), rng.uniform(-3, 3)
    kind = i % 8
    if kind == 6:                                   # payload com zeros no fim: o v2 corta
        y = 0.0
        frame = attitude(m2, t, r, p, y, rates=(0.0, 0.0, 0.0))
    elif kind == 7:                                 # tudo zero depois do tempo: sobra payload de 2 a 4 bytes
        r = p = y = 0.0
        frame = attitude(m2, t, r, p, y, rates=(0.0, 0.0, 0.0))
    else:
        frame = attitude(m2, t, r, p, y)
    if i % 10 == 3:                                 # quadro corrompido: deve ser rejeitado
        bad = bytearray(frame); bad[12] ^= 0x40
        stream += bad
    stream += m2.heartbeat_encode(2, 3, 81, 0, 4).pack(m2)                      # outras mensagens no meio
    stream += m2.sys_status_encode(0, 0, 0, 500, 12000, -1, 80, 0, 0, 0, 0, 0, 0).pack(m2)
    stream += bytes(rng.randrange(256) for _ in range(rng.randrange(0, 6)))      # lixo na linha
    stream += frame
    expected.append((t, f32(r), f32(p), f32(y)))

out = subprocess.run([exe, "parse"], input=bytes(stream), capture_output=True, check=True).stdout.decode().split("\n")
rows = [ln.split() for ln in out if ln and not ln.startswith("bad_crc")]
got = [(int(v[0]), f32(float(v[1])), f32(float(v[2])), f32(float(v[3]))) for v in rows]      # %.9g volta ao mesmo float32
bad_crc = int([ln for ln in out if ln.startswith("bad_crc")][0].split()[1])
missing = [e for e in expected if e not in got]
extra = [g for g in got if g not in expected]
print(f"ATTITUDE: {len(expected)} enviadas, {len(got)} aceitas, {len(missing)} perdidas, {len(extra)} indevidas, {bad_crc} rejeitadas por CRC")
# o lixo pode imitar um inicio de quadro e custar o quadro seguinte; nunca pode produzir um dado errado
ok = not extra and len(missing) <= 0.01 * len(expected) and bad_crc >= 40

hexframe = subprocess.run([exe, "pack"], capture_output=True, check=True).stdout.decode().strip()
rx = mav2.MAVLink(None)
msg = rx.parse_char(bytes.fromhex(hexframe))
print(f"pedido de taxa: {msg.get_type()} command={msg.command} param1={msg.param1:g} param2={msg.param2:g} "
      f"alvo={msg.target_system}/{msg.target_component} origem={msg.get_srcSystem()}/{msg.get_srcComponent()} ({len(hexframe)//2} bytes)")
ok &= (msg.get_type() == "COMMAND_LONG" and msg.command == 511 and msg.param1 == 30 and msg.param2 == 20000
       and msg.target_system == 1 and msg.target_component == 1)
print("OK" if ok else "FALHOU")
sys.exit(0 if ok else 1)

````

## firmware/teste/test_control.cpp

````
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

````

## firmware/teste/test_mavlink.cpp

````
// Teste no computador do mavlink_min.h. Uso:
//   test_mavlink parse < bytes   -> uma linha "time_boot_ms roll pitch yaw" por ATTITUDE aceita, e "bad_crc N" no fim
//   test_mavlink pack            -> quadro do pedido de 50 Hz em hexadecimal
#include <cstdio>
#include <cstring>
#include "../bancada/mavlink_min.h"

int main(int argc, char **argv) {
  if (argc > 1 && !strcmp(argv[1], "pack")) {
    uint8_t f[48];
    const size_t n = mavmin::packSetMessageInterval(f, 7, 255, 190, 1, 1, mavmin::MSG_ATTITUDE, 20000.0f);
    for (size_t i = 0; i < n; i++) printf("%02x", f[i]);
    printf("\n");
    return 0;
  }
  mavmin::Parser p;
  mavmin::Attitude a;
  int c;
  while ((c = getchar()) != EOF)
    if (p.feed((uint8_t)c, a)) printf("%u %.9g %.9g %.9g\n", a.time_boot_ms, a.roll, a.pitch, a.yaw);
  printf("bad_crc %u\n", p.badCrc());
  return 0;
}

````

## firmware/teste/host/Arduino.h

````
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

````

## firmware/teste/host/Preferences.h

````
#pragma once
#include <limits>
struct Preferences {
  void begin(const char *, bool) {}
  // Corrupt/nonfinite stored calibration must not reach the servo PWM.
  float getFloat(const char *, float) { return std::numeric_limits<float>::quiet_NaN(); }
  void putFloat(const char *, float) {}
};

````
