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
