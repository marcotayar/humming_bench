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
