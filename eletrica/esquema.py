"""Desenha eletrica/esquema_ligacoes.png: montagem final da bancada (TB6612FNG, servo ligado direto ao ESP32).
Uso: python3 esquema.py   (precisa de matplotlib)"""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Circle

INK, RED, BLK, BLU, GRN, ORG, VIO = "#1c2430", "#c0392b", "#111111", "#1565c0", "#0b6b3a", "#d9730d", "#7b3fb8"
NET = {"+5V": RED, "GND": BLK, "3V3": ORG}
fig, ax = plt.subplots(figsize=(17, 10.4))
ax.set_xlim(0, 20.6); ax.set_ylim(0.2, 12.6); ax.axis("off")


def block(x0, y0, x1, y1, title, sub=None, fc="#f4f6f8"):
    ax.add_patch(FancyBboxPatch((x0, y0), x1 - x0, y1 - y0, boxstyle="round,pad=0.02,rounding_size=0.12", fc=fc, ec=INK, lw=1.4))
    ax.text((x0 + x1) / 2, y1 - 0.28, title, ha="center", va="center", fontsize=12, fontweight="bold", color=INK)
    if sub:
        ax.text((x0 + x1) / 2, y1 - 0.62, sub, ha="center", va="center", fontsize=8.5, color="#4a5563")


def pin(x, y, name, side, stub=0.45):
    """Pino na borda do bloco; devolve a ponta do toco, onde o fio comeca."""
    dx = -stub if side == "L" else stub
    ax.plot([x, x + dx], [y, y], color=INK, lw=1.2)
    ax.text(x + (0.1 if side == "L" else -0.1), y, name, ha="left" if side == "L" else "right", va="center", fontsize=9.5, color=INK)
    return (x + dx, y)


def wire(pts, color, lw=1.8, label=None, lpos=0.5, dy=0.16):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=color, lw=lw, solid_capstyle="round", solid_joinstyle="round")
    if label:
        (xa, ya), (xb, yb) = pts[0], pts[1]
        ax.text(xa + (xb - xa) * lpos, ya + dy, label, ha="center", va="bottom", fontsize=8.5, color=color)


def flag(p, net, side="R"):
    """Rotulo de rede: tudo que tem o mesmo rotulo esta ligado junto."""
    c = NET[net]
    ax.text(p[0] + (0.08 if side == "R" else -0.08), p[1], net, ha="left" if side == "R" else "right", va="center", fontsize=9,
            color="white", fontweight="bold", bbox=dict(boxstyle="round,pad=0.22", fc=c, ec=c))


def nc(p, side="R"):
    ax.plot(p[0], p[1], marker="x", color="#7a8591", ms=8, mew=1.8)
    ax.text(p[0] + (0.18 if side == "R" else -0.18), p[1], "sem ligação", ha="left" if side == "R" else "right", va="center", fontsize=8.5, color="#7a8591")


# ---------------------------------------------------------------- blocos
block(0.6, 9.9, 3.8, 11.8, "Fonte de bancada", "5 V, limite de 2 A")
block(0.6, 4.6, 3.8, 9.0, "Pixhawk 6C Mini", "TELEM1, alimentada por USB")
block(7.4, 1.8, 11.4, 11.0, "ESP32 DevKit", "WROOM-32, alimentado pela USB")
block(14.6, 5.9, 17.4, 11.0, "TB6612FNG", "módulo, canal A")
block(14.6, 2.0, 17.4, 4.9, "Servo SG90", "compensação")

flag(pin(3.8, 10.9, "+", "R"), "+5V"); flag(pin(3.8, 10.3, "−", "R"), "GND")

tx = pin(3.8, 7.8, "2  TX", "R"); rx = pin(3.8, 7.0, "3  RX", "R"); pg = pin(3.8, 5.4, "6  GND", "R")
e26 = pin(7.4, 7.8, "GPIO26 (U2 RX)", "L"); e25 = pin(7.4, 7.0, "GPIO25 (U2 TX)", "L"); eg = pin(7.4, 5.4, "GND", "L")
wire([tx, e26], BLU, label="ATTITUDE, 460800 baud")
wire([rx, e25], GRN, label="pedido de taxa", dy=-0.42)
wire([pg, eg], BLK); flag((5.6, 4.9), "GND"); ax.plot([5.85, 5.85], [5.4, 5.05], color=BLK, lw=1.4)

e32 = pin(7.4, 3.8, "GPIO32", "L"); e33 = pin(7.4, 3.1, "GPIO33", "L")
for p0, t in ((e32, "ponto de medida: processando"), (e33, "ponto de medida: comando")):
    wire([p0, (6.4, p0[1])], "#7a8591", lw=1.2); ax.plot(6.4, p0[1], "o", mfc="white", mec="#7a8591", ms=7)
    ax.text(6.2, p0[1], t, ha="right", va="center", fontsize=8.5, color="#4a5563")

e3v = pin(11.4, 10.1, "3V3", "R"); e17 = pin(11.4, 9.4, "GPIO17 (TX2)", "R"); e18 = pin(11.4, 8.7, "GPIO18", "R")
e5 = pin(11.4, 8.0, "GPIO5", "R"); e21 = pin(11.4, 7.3, "GPIO21", "R"); eg2 = pin(11.4, 6.4, "GND", "R")
e13 = pin(11.4, 3.5, "GPIO13", "R")
for a, name, y, color, label in ((e3v, "VCC", 10.1, ORG, "3,3 V lógico"), (e17, "PWMA", 9.4, VIO, "PWM 20 kHz"),
                                 (e18, "AIN1", 8.7, INK, None), (e5, "AIN2", 8.0, INK, None), (e21, "STBY", 7.3, INK, "habilita"),
                                 (eg2, "GND", 6.4, BLK, None)):
    wire([a, pin(14.6, y, name, "L")], color, label=label)
flag(eg2, "GND"); 
flag(pin(17.4, 10.1, "VM", "R"), "+5V")
o1 = pin(17.4, 8.9, "AO1", "R"); o2 = pin(17.4, 7.9, "AO2", "R")
ax.add_patch(Circle((19.6, 8.4), 0.65, fc="#e9edf1", ec=INK, lw=1.4)); ax.text(19.6, 8.4, "N20", ha="center", va="center", fontsize=11, fontweight="bold")
wire([o1, (18.6, 8.9), (19.08, 8.75)], INK); wire([o2, (18.6, 7.9), (19.08, 8.05)], INK)

sig = pin(14.6, 3.5, "sinal (laranja)", "L"); wire([e13, sig], BLU, label="50 Hz, 1300 a 1700 µs (3,3 V)")
flag(pin(17.4, 3.9, "V+ (vermelho)", "R"), "+5V"); flag(pin(17.4, 3.0, "GND (marrom)", "R"), "GND")

ax.text(0.6, 0.8, "Todos os GND ligados juntos (fonte, ESP32, Pixhawk, driver, servo). A fonte de 5 V alimenta somente motor e servo.\n"
        "Rótulos coloridos iguais = mesmo nó. Ligar a ESP32 antes da fonte e desligar a fonte antes da ESP32.",
        fontsize=9.5, color=INK, va="center", bbox=dict(fc="#fff8e1", ec="#c9a227", pad=6))
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "esquema_ligacoes.png")
fig.savefig(out, dpi=150, facecolor="white", bbox_inches="tight"); print(out)
