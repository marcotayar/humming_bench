"""Gera as figuras do relatorio em relatorio/figuras a partir dos dados do repositorio.
Uso (na raiz do repositorio): .venv/bin/python relatorio/figuras.py
Requer google-chrome para os renders do modelo (bancada_3d.html)."""
import json, math, os, re, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
from urllib.parse import urlencode
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
OUT = os.path.join(ROOT, "relatorio", "figuras")
TMP = tempfile.mkdtemp(prefix="relatorio_")
os.makedirs(OUT, exist_ok=True)
sys.path.insert(0, os.path.join(ROOT, "cad"))
import bancada as b  # noqa: E402

from matplotlib import font_manager
for _f in ("lmroman10-regular.otf", "lmroman10-italic.otf"):
    font_manager.fontManager.addfont(os.path.join("/usr/share/texmf/fonts/opentype/public/lm", _f))
plt.rcParams.update({
    "font.family": "Latin Modern Roman", "mathtext.fontset": "cm",
    "font.size": 9, "axes.labelsize": 9, "axes.titlesize": 9, "legend.fontsize": 8,
    "xtick.labelsize": 8, "ytick.labelsize": 8, "axes.linewidth": 0.6, "lines.linewidth": 1.0,
    "xtick.major.width": 0.6, "ytick.major.width": 0.6, "legend.frameon": False,
    "axes.spines.top": False, "axes.spines.right": False, "savefig.dpi": 300,
})
K, G = "black", "0.55"
W1 = 6.3          # largura util da pagina (pol)


def save(fig, name):
    p = os.path.join(OUT, name)
    fig.savefig(p, bbox_inches="tight", pad_inches=0.02)
    plt.close(fig)
    print(p)


def panel(ax, letter):
    ax.text(-0.02, 1.02, f"({letter})", transform=ax.transAxes, ha="right", va="bottom", fontsize=9)


# ---------------------------------------------------------------- dados dos ensaios
def read_results(path):
    runs, cur = [], None
    for line in open(path):
        m = re.match(r"# M versao=(\w+) carga_ms=(\d+)", line)
        if m:
            cur = {"carga": int(m.group(2))}; runs.append(cur); continue
        m = re.match(r"# M (\w+) n=\d+ media=([\d.]+) min=(\d+) max=(\d+) dp=([\d.]+)", line)
        if m and cur is not None:
            cur[m.group(1)] = dict(media=float(m.group(2)), min=int(m.group(3)), max=int(m.group(4)), dp=float(m.group(5)))
        m = re.match(r"# M deadlines_perdidos=(\d+)", line)
        if m and cur is not None:
            cur["perdidos"] = int(m.group(1))
    return runs


RT = os.path.join(ROOT, "firmware", "bancada_rt")
SEQ = read_results(os.path.join(RT, "resultado_sequencial.txt"))
RTOS = read_results(os.path.join(RT, "resultado_rtos.txt"))
N = 3083                      # amostras por ensaio
T_L, D = 23.0, 5.0            # periodo da carga e prazo (ms)
BASE = SEQ[0]["ensaio_us"]["media"] / 1000   # latencia sem carga do superloop (ms)


def model_miss(c):
    """Fracao de quadros que chegam com mais de D - BASE de carga restante (chegada uniforme na fase da carga)."""
    return np.clip(c - (D - BASE), 0, None) / T_L


def model_mean(c):
    return BASE + c ** 2 / (2 * T_L)


# ---------------------------------------------------------------- figura: resultados x modelo
def fig_resultados():
    C = np.array([r["carga"] for r in SEQ], float)
    cc = np.linspace(0, 16, 200)
    fig, axs = plt.subplots(1, 3, figsize=(W1, 2.1))
    ax = axs[0]
    ax.plot(cc, 100 * model_miss(cc), color=G, ls="--", label="modelo")
    ax.plot(C, [100 * r["perdidos"] / N for r in SEQ], "o", color=K, ms=4, label="sequencial")
    ax.plot(C, [100 * r["perdidos"] / N for r in RTOS], "s", mfc="white", mec=K, ms=4, label="FreeRTOS")
    ax.set_xlabel("carga $C$ (ms)"); ax.set_ylabel("prazos perdidos (%)"); ax.legend(loc="upper left")
    panel(ax, "a")
    ax = axs[1]
    ax.plot(cc, model_mean(cc), color=G, ls="--")
    ax.plot(cc, BASE + cc, color=G, ls=":")
    ax.plot(C, [r["ensaio_us"]["media"] / 1000 for r in SEQ], "o", color=K, ms=4)
    ax.plot(C, [r["ensaio_us"]["max"] / 1000 for r in SEQ], "^", color=K, ms=4)
    ax.plot(C, [r["ensaio_us"]["media"] / 1000 for r in RTOS], "s", mfc="white", mec=K, ms=4)
    ax.plot(C, [r["ensaio_us"]["max"] / 1000 for r in RTOS], "v", mfc="white", mec=K, ms=4)
    ax.axhline(D, color=K, lw=0.5); ax.text(16, D - 0.4, "prazo", fontsize=7, ha="right", va="top")
    ax.plot([], [], "o", color=K, ms=4, label="média"); ax.plot([], [], "^", color=K, ms=4, label="máximo")
    ax.legend(loc="upper left")
    ax.set_xlabel("carga $C$ (ms)"); ax.set_ylabel("latência (ms)")
    panel(ax, "b")
    ax = axs[2]
    ax.plot(C, [r["periodo_us"]["dp"] / 1000 for r in SEQ], "o-", color=K, ms=4)
    ax.plot(C, [r["periodo_us"]["dp"] / 1000 for r in RTOS], "s-", color=K, mfc="white", ms=4)
    ax.set_xlabel("carga $C$ (ms)"); ax.set_ylabel("$\\sigma_T$ (ms)")
    panel(ax, "c")
    for a in axs:
        a.set_xticks([0, 5, 10, 15])
    fig.tight_layout(w_pad=1.2)
    save(fig, "resultados.pdf")


# ---------------------------------------------------------------- figura: linha do tempo do bloqueio
def fig_linha_tempo():
    C, tx = 15.0, 40 * 10 / 460.8          # carga (ms) e transmissao do quadro (ms)
    t_end = 70
    frames = np.arange(4, t_end, 20.0)
    loads = np.arange(0, t_end, T_L)
    fig, axs = plt.subplots(2, 1, figsize=(W1, 1.9), sharex=True)
    for ax, seq, name in ((axs[0], True, "Sequencial"), (axs[1], False, "FreeRTOS")):
        for t0 in loads:
            ax.broken_barh([(t0, C)], (0.1, 0.35), facecolors="0.85", edgecolors=G, lw=0.4)
            if t0 + C < t_end:
                ax.text(t0 + C / 2, 0.275, "carga", ha="center", va="center", fontsize=7, color="0.3")
        for f in frames:
            ready = f + tx                      # fim da recepcao do quadro
            done = ready + 0.4                  # caminho de recepcao e calculo, sem bloqueio
            if seq:
                for t0 in loads:
                    if t0 <= ready < t0 + C:   # o laco so volta a ler a UART quando a carga termina
                        done = t0 + C + 0.4
            ax.annotate("", xy=(f, 0.55), xytext=(f, 1.0), arrowprops=dict(arrowstyle="-|>", lw=0.7, color=K, mutation_scale=7))
            ax.plot([f, done], [0.75, 0.75], color=K, lw=0.7)
            ax.plot([done], [0.75], marker="|", ms=9, mew=1.2, color=K)
            ax.plot([f + D, f + D], [0.62, 0.88], color=K, lw=0.5, ls=":")
        ax.set_ylim(0, 1.05); ax.set_yticks([]); ax.spines["left"].set_visible(False)
        ax.text(-1.5, 0.5, name, ha="right", va="center", fontsize=8)
    axs[1].set_xlabel("tempo (ms)")
    axs[0].set_xlim(0, t_end)
    fig.tight_layout(h_pad=0.4)
    save(fig, "linha_tempo.pdf")


# ---------------------------------------------------------------- figura: registro de bancada
def fig_bancada_log():
    path = os.path.join(RT, "ensaio_bancada_20261204_033139.log")
    rows = []
    for line in open(path, errors="replace"):
        s = line.split(" ", 1)[-1].strip()
        if re.match(r"^\d+,[-\d.]+,[-\d.]+,[\d.]+,\d+,\d,\d,\d+$", s):
            rows.append([float(x) for x in s.split(",")])
    A = np.array(rows)
    t = (A[:, 0] - A[0, 0]) / 1000
    fig, axs = plt.subplots(2, 1, figsize=(W1, 2.9), sharex=True, gridspec_kw=dict(height_ratios=[1.4, 1]))
    ax = axs[0]
    ax.plot(t, A[:, 1], color=G, lw=0.6, label="inclinação da base $\\beta$")
    ax.plot(t, A[:, 2], color=K, lw=0.6, label="comando do berço $\\gamma$")
    ax.set_ylabel("ângulo (°)"); ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=2)
    panel(ax, "a")
    ax = axs[1]
    ax.plot(t, A[:, 3], color=K, lw=0.6)
    for y in (1300, 1700):
        ax.axhline(y, color=G, lw=0.5, ls="--")
    ax.set_ylabel("pulso (µs)"); ax.set_xlabel("tempo (s)")
    panel(ax, "b")
    for a in axs:
        a.axvline(5.08, color=G, lw=0.5, ls=":")
    fig.tight_layout(h_pad=0.6)
    save(fig, "registro_bancada.pdf")
    sat = int(np.sum(A[:, 3] <= 1300.05))
    print(f"  registro: {len(A)} amostras, {t[-1]:.1f} s, base {A[:, 1].min():.1f} a {A[:, 1].max():.1f}, saturadas {sat}")


# ---------------------------------------------------------------- figura: cinematica do quatro barras
def fig_quatro_barras():
    psi = np.arange(0, 360.5, 0.5)
    rho, mu = [], []
    for p in psi:
        a, bb, r = b.fourbar(p)
        o4 = np.array([0.0, b.Y_O4])
        u, v = a - bb, o4 - bb                                   # biela e balancim a partir do pino B
        mu.append(math.degrees(math.acos(np.dot(u, v) / np.linalg.norm(u) / np.linalg.norm(v))))
        rho.append(r)
    rho = np.unwrap(np.radians(rho)); rho = np.degrees(rho)
    beat = rho - 0.5 * (rho.max() + rho.min())
    fig, axs = plt.subplots(1, 2, figsize=(W1, 1.9))
    axs[0].plot(psi, beat, color=K)
    axs[0].set_ylabel("$\\phi$ (°)")
    axs[1].plot(psi, mu, color=K)
    axs[1].axhline(40, color=G, lw=0.5, ls="--")
    axs[1].set_ylabel("$\\mu$ (°)"); axs[1].set_ylim(30, 100)
    for a, l in zip(axs, "bc"):
        a.set_xlabel("ângulo da manivela $\\theta$ (°)"); a.set_xticks([0, 90, 180, 270, 360]); panel(a, l)
    fig.tight_layout(w_pad=2)
    save(fig, "quatro_barras.pdf")
    print(f"  phi {beat.min():.1f} a {beat.max():.1f}; mu {min(mu):.1f} a {max(mu):.1f}")


# ---------------------------------------------------------------- renders do modelo
HTML = os.path.join(ROOT, "bancada_3d.html")


def shot(name, w, h, **params):
    path = os.path.join(TMP, name + ".png")
    url = f"file://{HTML}#" + urlencode(dict(ui=0, bg="ffffff", axes=0, **params))
    subprocess.run(["google-chrome", "--headless=new", "--no-sandbox", "--hide-scrollbars", f"--user-data-dir={TMP}/p_{name}",
                    f"--window-size={w},{h}", "--virtual-time-budget=3000", f"--screenshot={path}", url],
                   check=True, capture_output=True, timeout=120)
    return path


def ortho(name, c, span, w, h, **params):
    p = shot(name, w, h, ortho="front", cx=c[0], cy=c[1], cz=c[2], span=span, **params)
    hh = span * h / w
    return p, (c[0] - span / 2, c[0] + span / 2, c[2] - hh / 2, c[2] + hh / 2)


ASA = {"membrana", "varetas", "raiz_asa", "pino_raiz", "rolamentos_raiz", "parafuso_grampo"}
MEC = ASA | {"berco", "biela", "cubo_flangeado", "disco_manivela", "n20", "n20_eixo", "parafusos_disco", "parafusos_tampa",
             "pino_balancim", "pino_manivela", "tampa_motor"}
PARTS = [p["nome"] for p in json.load(open(os.path.join(ROOT, "out", "modelo.json")))["parts"]]
only = lambda keep: ",".join(p for p in PARTS if p not in keep)


def crop_white(img, pad=8):
    m = np.where((img[..., :3] < 0.985).any(axis=2))
    y0, y1, x0, x1 = m[0].min(), m[0].max(), m[1].min(), m[1].max()
    return img[max(0, y0 - pad):y1 + pad, max(0, x0 - pad):x1 + pad]


def fig_renders():
    jobs = dict(
        geral=lambda: shot("geral", 1800, 1250, cam="300,-320,260,5,0,66", fov=26, ghost=1),
        mec=lambda: shot("mec", 1400, 1100, cam="150,230,170,10,5,96", fov=26, psi=60, hide=only(MEC)),
        on=lambda: ortho("on", (-25, 0, 88), 300, 1400, 1000, beta=20, comp=1, ghost=1, hide="placa_ilhada,componentes"),
        off=lambda: ortho("off", (-25, 0, 88), 300, 1400, 1000, beta=20, comp=0, ghost=1, hide="placa_ilhada,componentes"),
    )
    with ThreadPoolExecutor(4) as ex:
        R = dict(zip(jobs, ex.map(lambda f: f(), jobs.values())))

    img = crop_white(plt.imread(R["geral"]))
    plt.imsave(os.path.join(OUT, "bancada_geral.png"), img); print(os.path.join(OUT, "bancada_geral.png"))
    img = crop_white(plt.imread(R["mec"]))
    plt.imsave(os.path.join(OUT, "mecanismo.png"), img); print(os.path.join(OUT, "mecanismo.png"))

    # beija-flor x bancada
    b20 = math.radians(20)
    hz = b.HINGE_Z
    zle20 = hz + b.XC * math.sin(b20) + b.ZC * math.cos(b20) + b.LE_Z
    fig = plt.figure(figsize=(W1, 1.75))
    ax = fig.add_axes([0.0, 0.0, 0.335, 1.0])
    ax.imshow(plt.imread(os.path.join(ROOT, "vistas", "referencias", "beija_flor_pairando.jpg"))); ax.axis("off")
    ax.plot([120, 520], [522, 178], color="white", lw=0.9, ls="--")
    ax.plot([330, 830], [316, 316], color="white", lw=0.9)
    ax.text(0.02, 0.97, "(a)", transform=ax.transAxes, va="top", color="white")
    for x0, k, letter in ((0.345, "on", "b"), (0.67, "off", "c")):
        ax = fig.add_axes([x0, 0.0, 0.33, 1.0])
        p, ext = R[k]
        ax.imshow(plt.imread(p), extent=ext)
        ax.set_xlim(-112, 118); ax.set_ylim(-12, 168); ax.set_aspect("equal"); ax.axis("off")
        ax.plot([0, 118], [hz, hz + 118 * math.tan(b20)], color=K, lw=0.6, ls="--")
        ax.plot([-112, 118], [zle20, zle20], color=K, lw=0.6)
        ax.text(0.02, 0.97, f"({letter})", transform=ax.transAxes, va="top")
    save(fig, "beija_flor_bancada.pdf")


def fig_esquema():
    """Diagrama eletrico sem a caixa de observacoes (o texto do relatorio traz essas informacoes)."""
    img = plt.imread(os.path.join(ROOT, "eletrica", "esquema_ligacoes.png"))
    dark = (img[..., :3] < 0.9).any(axis=2)
    note = np.where((np.abs(img[..., 0] - img[..., 2]) > 0.15).any(axis=1))[0]   # tons amarelos da caixa
    rows = np.where(dark.any(axis=1))[0]
    y_note = note[note > img.shape[0] * 0.8].min() if (note > img.shape[0] * 0.8).any() else img.shape[0]
    plt.imsave(os.path.join(OUT, "esquema_ligacoes.png"), crop_white(img[: y_note - 10]))
    print(os.path.join(OUT, "esquema_ligacoes.png"))


if __name__ == "__main__":
    fig_esquema()
    fig_resultados()
    fig_linha_tempo()
    fig_bancada_log()
    fig_quatro_barras()
    fig_renders()
