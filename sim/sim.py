"""Preview da bancada de asa batente: quatro barras + compensação de inclinação.
Cotas e metas vêm de Bancada_de_Asa_Batente.md (seções 2 e 4)."""
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

# ---- 1. Quatro barras (mm) -------------------------------------------------
D, R, L, OUT = 30.0, 3.4, 31.62, 10.0   # entre eixos, manivela, biela, braço da raiz

def four_bar(th):
    """Ângulo do braço de saída (graus) dado o ângulo da manivela (rad). O4 em (D,0)."""
    a = np.stack([R*np.cos(th), R*np.sin(th)], axis=1)  # pino da manivela
    out = []
    for p in a:
        # interseção círculo(p, L) x círculo(O4, OUT); escolhe a solução do ramo da especificação
        d = np.hypot(D-p[0], -p[1])
        ex = np.array([D-p[0], -p[1]])/d
        h2 = L**2 - ((L**2-OUT**2+d**2)/(2*d))**2
        base = p + ex*((L**2-OUT**2+d**2)/(2*d))
        perp = np.array([-ex[1], ex[0]])*np.sqrt(h2)
        q = base + perp                                   # ramo que dá ~67.8–109.8°
        out.append(np.degrees(np.arctan2(q[1], q[0]-D)))
    return np.array(out)

th = np.linspace(0, 2*np.pi, 721)
beat = four_bar(th)
beat = np.where(beat < 0, beat+360, beat)
print(f"Batimento: {beat.min():.1f}° a {beat.max():.1f}°  (curso {beat.max()-beat.min():.1f}°; doc: 67,8–109,8 / 42°)")

# ---- 2. Compensação com atraso -------------------------------------------
FS, T = 50, 60.0                       # ATTITUDE a 50 Hz, 60 s por ensaio
LAT_CALC = 0.005                       # meta de cálculo
SERVO_TAU = 0.06                       # lag de 1ª ordem do SG90 (hipótese)
PULSE_US = 1.0                         # resolução do pulso
def run(freq_hz, amp=20.0, bias_err=0.0, noise=0.15, seed=1):
    rng = np.random.default_rng(seed)
    dt = 0.001; t = np.arange(0, T, dt)
    base = amp*np.sin(2*np.pi*freq_hz*t)                      # inclinação real da base
    # amostragem a 50 Hz com ruído + atraso de cálculo, segura (ZOH)
    k = (np.floor(t*FS)/FS)
    meas = np.interp(k, t, base) + np.repeat(rng.normal(0, noise, int(T*FS)+1), int(1/(FS*dt)))[:t.size]
    cmd = np.clip(-meas, -20, 20) + bias_err
    cmd = np.roll(cmd, int(LAT_CALC/dt))
    cmd = np.round(cmd/ (90/ (1000/PULSE_US)))*(90/(1000/PULSE_US))  # quantização do pulso (~90° por 1000 µs)
    cradle = np.zeros_like(cmd); 
    for i in range(1, t.size):
        cradle[i] = cradle[i-1] + dt/SERVO_TAU*(cmd[i]-cradle[i-1])
    err = base + cradle                                       # erro angular do berço vs horizontal
    return t, base, cradle, err

rows = []
fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
for f, c in [(0.1, "C0"), (0.5, "C1"), (1.0, "C2")]:
    t, b, c_, e = run(f)
    rms, mx = np.sqrt(np.mean(e**2)), np.abs(e).max()
    rows.append((f, rms, mx)); print(f"inclinação {f:>3} Hz  RMS={rms:.2f}°  máx={mx:.2f}°")
    m = t < 6
    ax[1].plot(t[m], e[m], c, label=f"{f} Hz")
    if f == 0.5: ax[0].plot(t[m], b[m], "k", label="base"); ax[0].plot(t[m], c_[m], "C3", label="berço (servo)")
ax[0].set_ylabel("°"); ax[0].legend(); ax[0].set_title("Base ±20° e resposta do servo (0,5 Hz)")
ax[1].set_ylabel("erro do berço (°)"); ax[1].set_xlabel("t (s)"); ax[1].legend(); ax[1].grid(alpha=.3)
fig.tight_layout(); fig.savefig("compensacao.png", dpi=110)

fig2, a = plt.subplots(figsize=(5, 3.2))
a.plot(np.degrees(th), beat); a.set_xlabel("manivela (°)"); a.set_ylabel("braço de saída (°)")
a.set_title("Quatro barras: 42° de batimento"); a.grid(alpha=.3); fig2.tight_layout(); fig2.savefig("quatro_barras.png", dpi=110)
