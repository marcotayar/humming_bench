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
