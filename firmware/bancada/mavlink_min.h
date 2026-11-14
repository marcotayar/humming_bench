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
