"""Desenha eletrica/esquema_ligacoes.png: esquema de ligacoes da bancada (opcao TB6612FNG; a tabela da opcao DRV8833 esta em ligacoes.md).
Uso: ../.venv/bin/python esquema.py"""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Circle

INK, RED, BLK, BLU, GRN, ORG, VIO = "#1c2430", "#c0392b", "#111111", "#1565c0", "#0b6b3a", "#d9730d", "#7b3fb8"
NET = {"+4V8": RED, "GND": BLK, "3V3": ORG}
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


def cap(p, text, down=True):
    """Capacitor entre o ponto p e o GND."""
    s = -1 if down else 1
    ax.plot([p[0], p[0]], [p[1], p[1] + s * 0.28], color=INK, lw=1.2)
    for k in (0.28, 0.38):
        ax.plot([p[0] - 0.17, p[0] + 0.17], [p[1] + s * k, p[1] + s * k], color=INK, lw=2)
    ax.plot([p[0], p[0]], [p[1] + s * 0.38, p[1] + s * 0.62], color=INK, lw=1.2)
    flag((p[0] - 0.31, p[1] + s * 0.80), "GND")
    ax.text(p[0] + 0.24, p[1] + s * 0.33, text, ha="left", va="center", fontsize=8.5, color=INK)
    ax.plot(p[0], p[1], "o", color=INK, ms=4)


# ---------------------------------------------------------------- blocos
block(0.6, 10.5, 3.6, 12.2, "Fonte de bancada", "4,8 V, limite de corrente")
block(0.6, 5.1, 3.6, 9.5, "Pixhawk 6C Mini", "TELEM1 (JST-GH 6 vias)")
block(6.6, 1.9, 10.6, 10.9, "ESP32 DevKit", "WROOM-32, alimentado pela USB")
block(13.2, 6.5, 16.2, 11.2, "TB6612FNG", "módulo, canal A")
block(13.2, 1.7, 16.2, 5.9, "74HCT125", "DIP-14 no soquete")
block(18.7, 2.9, 20.4, 5.5, "SG90")

# fonte e chave
p = pin(3.6, 11.3, "+", "R"); q = (5.4, 11.3)
wire([p, (4.2, 11.3)], RED); ax.plot([4.2, 4.85], [11.3, 11.62], color=RED, lw=1.8); ax.plot([4.2, 4.9], [11.3, 11.3], color=RED, lw=0.8, ls=":")
ax.plot([4.2, 4.9], [11.3, 11.3], "o", color=RED, ms=4, ls="none"); wire([(4.9, 11.3), q], RED)
ax.text(4.55, 11.82, "chave ≥ 3 A", ha="center", fontsize=8.5, color=INK); flag(q, "+4V8")
flag(pin(3.6, 10.85, "−", "R"), "GND")

# Pixhawk TELEM1
nc(pin(3.6, 8.6, "1  +5 V", "R"))
tx = pin(3.6, 8.0, "2  TX", "R"); rx = pin(3.6, 7.4, "3  RX", "R")
nc(pin(3.6, 6.8, "4  CTS", "R")); nc(pin(3.6, 6.2, "5  RTS", "R"))
pg = pin(3.6, 5.6, "6  GND", "R")

# ESP32
e16 = pin(6.6, 8.0, "GPIO16 (RX2)", "L"); e17 = pin(6.6, 7.4, "GPIO17 (TX2)", "L")
eg = pin(6.6, 5.6, "GND", "L"); e27 = pin(6.6, 2.8, "GPIO27", "L")
e32 = pin(6.6, 4.6, "GPIO32", "L"); e33 = pin(6.6, 4.0, "GPIO33", "L")
e3v = pin(10.6, 10.0, "3V3", "R"); e25 = pin(10.6, 9.4, "GPIO25", "R"); e26 = pin(10.6, 8.8, "GPIO26", "R")
e23 = pin(10.6, 8.2, "GPIO23", "R"); e19 = pin(10.6, 7.6, "GPIO19", "R"); e18 = pin(10.6, 4.0, "GPIO18", "R")
wire([tx, e16], BLU, label="atitude (3,3 V)"); wire([rx, e17], GRN, label="pedido de taxa", dy=-0.42)
wire([pg, eg], BLK); flag((4.75, 5.25), "GND"); ax.plot([5.0, 5.0], [5.6, 5.4], color=BLK, lw=1.4); ax.plot(5.0, 5.6, "o", color=BLK, ms=4)
ax.text(8.6, 2.15, "USB: energia, comandos e registro CSV", ha="center", fontsize=8.5, color="#4a5563")

# botao
ax.plot([4.0, 4.6], [2.8, 2.8], color=INK, lw=1.2); ax.plot([5.2, 6.15], [2.8, 2.8], color=INK, lw=1.2)
ax.plot([4.6, 5.2], [3.02, 3.02], color=INK, lw=2); ax.plot([4.9, 4.9], [3.02, 3.25], color=INK, lw=1.4)
ax.plot([4.6, 5.2], [2.8, 2.8], "o", color=INK, ms=4, ls="none")
ax.text(4.9, 3.36, "botão NA", ha="center", fontsize=8.5, color=INK); flag((4.0, 2.8), "GND", "L")

# TB6612FNG
t_vcc = pin(13.2, 10.0, "VCC", "L"); t_pwm = pin(13.2, 9.4, "PWMA", "L"); t_a1 = pin(13.2, 8.8, "AIN1", "L")
t_a2 = pin(13.2, 8.2, "AIN2", "L"); t_stb = pin(13.2, 7.6, "STBY", "L"); t_g = pin(13.2, 7.0, "GND", "L")
t_vm = pin(16.2, 10.0, "VM", "R"); t_o1 = pin(16.2, 9.0, "AO1", "R"); t_o2 = pin(16.2, 8.2, "AO2", "R")
wire([e3v, t_vcc], ORG, label="3,3 V lógico"); wire([e25, t_pwm], VIO, label="PWM 20 kHz"); wire([e26, t_a1], INK)
wire([e23, t_a2], INK); wire([e19, t_stb], INK, label="habilita", lpos=0.75)
flag(t_g, "GND", "L")
# resistor de 10 k do STBY para o GND
ax.plot(11.5, 7.6, "o", color=INK, ms=4); ax.plot([11.5, 11.5], [7.6, 7.3], color=INK, lw=1.2)
ax.add_patch(plt.Rectangle((11.38, 6.75), 0.24, 0.55, fc="white", ec=INK, lw=1.2)); ax.plot([11.5, 11.5], [6.75, 6.55], color=INK, lw=1.2)
ax.text(11.25, 7.02, "10 kΩ", ha="right", va="center", fontsize=8.5, color=INK); flag((11.19, 6.33), "GND")
wire([t_vm, (17.6, 10.0)], RED); flag((17.6, 10.0), "+4V8"); cap((17.1, 10.0), "100 µF", down=False)
ax.add_patch(Circle((18.9, 8.6), 0.62, fc="#e9edf1", ec=INK, lw=1.4)); ax.text(18.9, 8.6, "N20", ha="center", va="center", fontsize=11, fontweight="bold")
wire([t_o1, (18.0, 9.0), (18.42, 9.0)], INK); wire([t_o2, (18.0, 8.2), (18.42, 8.2)], INK)

# 74HCT125
h_a = pin(13.2, 4.0, "2  1A", "L"); h_oe = pin(13.2, 3.3, "1  /1OE", "L"); h_un = pin(13.2, 2.6, "5, 9, 12  entradas", "L")
h_v = pin(16.2, 4.9, "VCC  14", "R"); h_y = pin(16.2, 4.0, "1Y  3", "R"); h_oeu = pin(16.2, 3.3, "/OE  4, 10, 13", "R"); h_g = pin(16.2, 2.6, "GND  7", "R")
wire([e18, h_a], BLU, label="pulso do servo, 50 Hz (3,3 V)")
flag(h_oe, "GND", "L"); flag(h_un, "GND", "L"); flag(h_g, "GND"); flag(h_oeu, "+4V8")
flag(h_v, "+4V8")
ax.text(14.7, 1.42, "100 nF entre os pinos 14 e 7, junto ao CI", ha="center", va="center", fontsize=8.5, color=INK)

# SG90
s_sig = pin(18.7, 4.0, "sinal", "L", stub=0.3); s_v = pin(18.7, 4.7, "V+", "L", stub=0.3); s_g = pin(18.7, 3.3, "GND", "L", stub=0.3)
wire([h_y, s_sig], BLU, label="pulso em 4,8 V")
flag(s_v, "+4V8", "L"); flag(s_g, "GND", "L")
ax.text(19.55, 2.45, "470 µF entre V+ e GND,\njunto ao conector do servo", ha="center", va="center", fontsize=8.5, color=INK)

# pontos de medida
for p0, t in ((e32, "ponto de medida: recepção válida"), (e33, "ponto de medida: comando calculado")):
    wire([p0, (5.75, p0[1])], "#7a8591", lw=1.2); ax.plot(5.75, p0[1], "o", mfc="white", mec="#7a8591", ms=7)
    ax.text(5.55, p0[1], t, ha="right", va="center", fontsize=8.5, color="#4a5563")

# regras
rules = ("Regras:  1) todos os GND juntos (fonte, ESP32, Pixhawk, driver, 74HCT125, servo).   "
         "2) o +4V8 da fonte alimenta só motor, servo e 74HCT125: nunca ligar ao 5 V da USB nem ao pino 1 da TELEM1.\n"
         "3) ESP32 e Pixhawk são alimentados pelos próprios cabos USB.   "
         "4) conferir a serigrafia do módulo do driver antes de energizar; os rótulos aqui são os do CI.   "
         "5) rótulos coloridos iguais = mesmo nó.")
ax.text(0.6, 0.75, rules, fontsize=9.5, color=INK, va="center", bbox=dict(fc="#fff8e1", ec="#c9a227", pad=6))
ax.text(10.3, 12.3, "NÃO MONTAR: corte de +4V8 pode realimentar o 74HCT125 via GPIO18",
        ha="center", fontsize=13, fontweight="bold", color=RED)
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "esquema_ligacoes.png")
fig.savefig(out, dpi=120, facecolor="white", bbox_inches="tight"); print(out)
