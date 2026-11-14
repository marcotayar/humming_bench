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
