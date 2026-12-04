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
