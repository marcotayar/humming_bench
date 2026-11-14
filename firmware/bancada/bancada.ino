// Bancada de compensacao de inclinacao de uma asa batente - ESP32 DevKit WROOM-32
// Pixhawk 6C Mini TELEM1 (57600 baud, MAVLink) -> Serial2 (GPIO16 RX, GPIO17 TX). Ligacoes: ../../eletrica/ligacoes.md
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

// ---- ponte H: deixar definido somente o driver realmente montado ---------------------------------------------------
#define DRIVER_TB6612 1          // 1 = TB6612FNG (PWMA/AIN1/AIN2/STBY); 0 = DRV8833 (AIN1 em PWM, AIN2 em nivel baixo)

constexpr int PIN_RX = 16, PIN_TX = 17;
constexpr int PIN_SERVO = 18;
constexpr int PIN_M_PWM = 25;    // TB6612: PWMA   | DRV8833: AIN1
constexpr int PIN_M_IN1 = 26;    // TB6612: AIN1   | DRV8833: AIN2 (fica em nivel baixo)
constexpr int PIN_M_IN2 = 23;    // TB6612: AIN2   | DRV8833: nao usado
constexpr int PIN_M_STBY = 19;   // TB6612: STBY   | DRV8833: nao usado (nSLEEP do modulo em nivel alto)
constexpr int PIN_BTN = 27, PIN_DBG_RX = 32, PIN_DBG_CMD = 33, PIN_LED = 2;

constexpr float LIM_DEG = 20.0f;                 // curso util do berco
constexpr uint32_t ATT_TIMEOUT_MS = 100;         // perda de atitude -> desliga o motor
constexpr uint32_t SERVO_HZ = 50, MOTOR_HZ = 20000;
constexpr int SERVO_BITS = 16, MOTOR_BITS = 8;
constexpr int SERVO_CH = 0, MOTOR_CH = 2;        // canais 0 e 2: temporizadores diferentes no nucleo 2.x
constexpr float PULSE_MIN_US = 900.0f, PULSE_MAX_US = 2100.0f;
constexpr uint32_t RAMP_STEP_MS = 4;             // 1 passo de PWM a cada 4 ms: 0 -> 255 em cerca de 1 s
constexpr float ATT_RATE_HZ = 50.0f;

// ---- PWM: o nucleo 3.x do ESP32 mudou a API do LEDC ----------------------------------------------------------------
#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void pwmBegin(int pin, int, uint32_t hz, int bits) { ledcAttach(pin, hz, bits); }
static void pwmWrite(int pin, int, uint32_t duty) { ledcWrite(pin, duty); }
#else
static void pwmBegin(int pin, int ch, uint32_t hz, int bits) { ledcSetup(ch, hz, bits); ledcAttachPin(pin, ch); }
static void pwmWrite(int, int ch, uint32_t duty) { ledcWrite(ch, duty); }
#endif

// ---- estado ------------------------------------------------------------------------------------------------------
Preferences prefs;
mavmin::Parser parser;
float servo_neutral_us = 1500.0f, servo_us_per_deg = 10.0f, servo_dir = 1.0f;   // calibrar com a biela solta
float zero_deg = 0, base_deg = 0, cmd_deg = 0, pulse_us = 1500.0f;
bool comp_on = true, fault = false, have_att = false;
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
  if (duty == 0) { duty_target = 0; return; }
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

static void handleCommand(const char *s) {
  switch (s[0]) {
    case 'z': zero_deg += base_deg; Serial.println("# zero ajustado"); break;
    case 'c': comp_on = s[1] != '0'; Serial.printf("# compensacao %s\n", comp_on ? "ligada" : "desligada"); break;
    case 'm': motorSet((uint8_t)constrain(atoi(s + 1), 0, 255)); break;
    case 's': duty_target = 0; break;
    case 'r': if (attFresh()) { fault = false; Serial.println("# falha limpa"); } else Serial.println("# recusado: sem atitude valida"); break;
    case 'n': servo_neutral_us = constrain((float)atof(s + 1), 1000.0f, 2000.0f); break;
    case 'g': servo_us_per_deg = constrain((float)atof(s + 1), 2.0f, 25.0f); break;
    case 'd': servo_dir = -servo_dir; break;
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
  pinMode(PIN_BTN, INPUT_PULLUP);
  pinMode(PIN_DBG_RX, OUTPUT); pinMode(PIN_DBG_CMD, OUTPUT); pinMode(PIN_LED, OUTPUT);

  Serial.begin(115200);
  Serial2.setRxBufferSize(1024);
  Serial2.begin(57600, SERIAL_8N1, PIN_RX, PIN_TX);
  prefs.begin("bancada", false);
  servo_neutral_us = prefs.getFloat("neutro", servo_neutral_us);
  servo_us_per_deg = prefs.getFloat("ganho", servo_us_per_deg);
  servo_dir = prefs.getFloat("sentido", servo_dir);
  pwmBegin(PIN_SERVO, SERVO_CH, SERVO_HZ, SERVO_BITS);
  servoWriteUs(servo_neutral_us);
  Serial.println("# bancada pronta; ? mostra o estado");
  Serial.println("t_ms,base_graus,cmd_graus,pulso_us,pwm_n20,comp,falha,calc_us");
}

void loop() {
  static char cmd[16]; static size_t cmd_n = 0;
  static bool btn_prev = false; static uint32_t btn_t = 0;
  const uint32_t now = millis();

  // 1. atitude: recepcao valida -> comando do berco -> pulso do servo
  mavmin::Attitude att;
  while (Serial2.available()) {
    if (!parser.feed((uint8_t)Serial2.read(), att)) continue;
    const uint32_t t_rx = micros();
    digitalWrite(PIN_DBG_RX, HIGH);
    last_att_ms = millis(); have_att = true; att_count++;
    base_deg = att.roll * 57.29578f - zero_deg;
    cmd_deg = comp_on ? constrain(-base_deg, -LIM_DEG, LIM_DEG) : 0.0f;
    servoWriteUs(servo_neutral_us + servo_dir * cmd_deg * servo_us_per_deg);
    digitalWrite(PIN_DBG_CMD, HIGH);
    const uint32_t calc_us = micros() - t_rx;
    Serial.printf("%lu,%.2f,%.2f,%.1f,%u,%d,%d,%lu\n", (unsigned long)last_att_ms, base_deg, cmd_deg, pulse_us, duty_now, comp_on, fault,
                  (unsigned long)calc_us);
    digitalWrite(PIN_DBG_RX, LOW); digitalWrite(PIN_DBG_CMD, LOW);
  }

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
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r') { if (cmd_n) { cmd[cmd_n] = 0; handleCommand(cmd); cmd_n = 0; } }
    else if (cmd_n < sizeof(cmd) - 1) cmd[cmd_n++] = c;
    else cmd_n = 0;
  }

  // 6. botao: liga/desliga o motor no ultimo PWM pedido
  const bool btn = digitalRead(PIN_BTN) == LOW;
  if (btn && !btn_prev && now - btn_t > 50) {
    static uint8_t last_duty = 0;
    btn_t = now;
    if (duty_target) { last_duty = duty_target; duty_target = 0; } else if (last_duty) motorSet(last_duty);
  }
  btn_prev = btn;
  if (led_off_ms && now >= led_off_ms) { digitalWrite(PIN_LED, LOW); led_off_ms = 0; }
}
