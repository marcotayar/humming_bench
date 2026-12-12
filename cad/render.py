"""Gera as pranchas PNG em ../vistas a partir do visualizador (Chrome headless) + cotas em matplotlib.
As vistas ortograficas saem em escala: as cotas sao desenhadas nas coordenadas reais do modelo (mm)."""
import json, math, os, shutil, subprocess, tempfile
from concurrent.futures import ThreadPoolExecutor
from urllib.parse import urlencode
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Arc
from matplotlib.transforms import Bbox
import bancada as b

HERE = os.path.dirname(os.path.abspath(__file__))
HTML = os.path.normpath(os.path.join(HERE, "..", "bancada_3d.html"))
OUT = os.path.normpath(os.path.join(HERE, "..", "vistas"))
REF = os.path.join(OUT, "referencias")          # fotos/figuras de terceiros: fontes e licencas em CREDITOS.md
RENDERS = os.path.join(OUT, "renders")         # renders limpos, sem anotacoes
REP = json.load(open(os.path.join(HERE, "..", "out", "relatorio.json")))
TMP = tempfile.mkdtemp(prefix="bancada_")
os.makedirs(RENDERS, exist_ok=True)
INK = "#1c2430"


def shot(name, w=1600, h=1000, **params):
    path = os.path.join(TMP, name + ".png")
    url = f"file://{HTML}#" + urlencode(dict(ui=0, **params))
    subprocess.run(["google-chrome", "--headless=new", "--no-sandbox", "--hide-scrollbars", f"--user-data-dir={TMP}/p_{name}",
                    f"--window-size={w},{h}", "--virtual-time-budget=3000", f"--screenshot={path}", url],
                   check=True, capture_output=True, timeout=120)
    return path


def ortho(name, view, c, span, w=1600, h=1000, **params):
    """Vista ortografica em escala; retorna (png, extent em mm para imshow)."""
    p = shot(name, w, h, ortho=view, cx=c[0], cy=c[1], cz=c[2], span=span, **params)
    hh = span * h / w
    a, v = {"front": (c[0], c[2]), "top": (c[0], c[1]), "side": (c[1], c[2])}[view]
    return p, (a - span / 2, a + span / 2, v - hh / 2, v + hh / 2)


def show(ax, img_ext, title=None):
    p, ext = img_ext
    ax.imshow(plt.imread(p), extent=ext, interpolation="antialiased")
    ax.set_xlim(ext[0], ext[1]); ax.set_ylim(ext[2], ext[3]); ax.set_aspect("equal"); ax.axis("off")
    if title:
        ax.set_title(title, fontsize=13, color=INK, pad=6, fontweight="bold")


def dim(ax, p, q, text, off=0.0, side=1, color=INK, fs=10.5, ext=True):
    """Cota entre p e q deslocada 'off' mm na perpendicular (side=+1/-1), com linhas de chamada."""
    p, q = np.array(p, float), np.array(q, float)
    d = (q - p) / np.linalg.norm(q - p); n = np.array([-d[1], d[0]]) * side
    a, c = p + n * off, q + n * off
    if ext and off:
        for s, e in ((p, a), (q, c)):
            ax.plot([s[0], e[0] + n[0] * 2], [s[1], e[1] + n[1] * 2], color=color, lw=0.7)
    ax.annotate("", xy=c, xytext=a, arrowprops=dict(arrowstyle="<|-|>", color=color, lw=1.1, shrinkA=0, shrinkB=0, mutation_scale=9))
    m = (a + c) / 2
    rot = math.degrees(math.atan2(d[1], d[0])); rot = rot + 180 if rot > 90 or rot < -90 else rot
    ax.text(m[0], m[1], text, ha="center", va="center", rotation=rot, fontsize=fs, color=color,
            bbox=dict(fc="white", ec="none", pad=1.2, alpha=0.92))


def note(ax, xy, xytext, text, color=INK, fs=10.5, ha="left"):
    ax.annotate(text, xy=xy, xytext=xytext, fontsize=fs, color=color, ha=ha, va="center",
                arrowprops=dict(arrowstyle="-|>", color=color, lw=1.0), bbox=dict(fc="white", ec=color, lw=0.7, pad=2.5, alpha=0.95))


def save(fig, name):
    path = os.path.join(OUT, name)
    fig.savefig(path, dpi=110, facecolor="white"); plt.close(fig); print(path)


# posicoes de referencia (mundo, base nivelada)
HZ, XC, YC = b.HINGE_Z, b.XC, b.YC
ZPIV = HZ + b.ZC                       # eixo do berco
ZLE = ZPIV + b.LE_Z                    # bordo de ataque
ZTE = ZLE - b.WING_CHORD
XTIP = XC - b.WING_SPAN
PL = b.PLATE
kin = REP["cinematica"]
half = kin["curso"] / 2
B20 = math.radians(20)
ZLE20 = HZ + XC * math.sin(B20) + b.ZC * math.cos(B20) + b.LE_Z    # bordo de ataque com a base a +20° e berço compensado
ASA = {"membrana", "varetas", "raiz_asa", "pino_raiz", "rolamentos_raiz", "parafuso_grampo"}
MEC = ASA | {"berco", "biela", "cubo_flangeado", "disco_manivela", "n20", "n20_eixo", "parafusos_disco", "parafusos_tampa",
             "pino_balancim", "pino_manivela", "tampa_motor"}
PARTS = [p["nome"] for p in json.load(open(os.path.join(HERE, "..", "out", "modelo.json")))["parts"]]
only = lambda keep: ",".join(p for p in PARTS if p not in keep)
jobs = dict(
    geral=lambda: shot("geral", 1800, 1150, cam="300,-320,260,5,0,66", fov=26, labels="geral", ghost=1, labsize=16),
    fm20=lambda: ortho("fm20", "front", (-5, 0, 70), 300, 1200, 760, beta=-20, comp=1),
    f0=lambda: ortho("f0", "front", (-5, 0, 70), 300, 1200, 760, beta=0, comp=1),
    fp20=lambda: ortho("fp20", "front", (-5, 0, 70), 300, 1200, 760, beta=20, comp=1),
    fp20off=lambda: ortho("fp20off", "front", (-5, 0, 70), 300, 1200, 760, beta=20, comp=0),
    front=lambda: ortho("front", "front", (-10, 0, 64), 310, 1800, 1000, axes=0),
    top=lambda: ortho("top", "top", (-10, 0, 0), 310, 1800, 1250, ghost=1, axes=0),
    side=lambda: ortho("side", "side", (0, 0, 64), 250, 1450, 1000, axes=0),
    mec=lambda: shot("mec", 1800, 1150, cam="175,-174,175,40,4,88", fov=22, labels="mec", axes=0, labsize=16),
    fourbar=lambda: ortho("fourbar", "top", (XC + 2, YC, 0), 78, 1400, 1000, axes=0, psi=40,
                          hide="membrana,varetas,pixhawk,espuma_pixhawk"),
    expl=lambda: shot("expl", 1800, 1400, cam="300,-319,300,30,4,104", fov=24, labels="expl", axes=0, explode=1, labsize=16,
                      hide="pixhawk,espuma_pixhawk,escala,chapa,suporte_dobradica,dobradica_fixa_1,dobradica_fixa_2,batente_base"),
    hover=lambda: ortho("hover", "front", (-25, 0, 88), 300, 1400, 1000, beta=20, comp=1, ghost=1, axes=0, hide="placa_ilhada,componentes"),
    hoveroff=lambda: ortho("hoveroff", "front", (-25, 0, 88), 300, 1400, 1000, beta=20, comp=0, ghost=1, axes=0,
                           hide="placa_ilhada,componentes"),
    asa=lambda: ortho("asa", "front", (-22, 0, 104), 170, 1600, 1000, axes=0, hide=only(ASA)),
    mecref=lambda: shot("mecref", 1400, 1000, cam="150,230,170,10,5,96", fov=26, axes=0, psi=60, hide=only(MEC)),
    hero=lambda: shot("hero", 1600, 1100, cam="-150,-330,260,-20,0,78", fov=28, ghost=1, axes=0),
)
with ThreadPoolExecutor(6) as ex:
    R = dict(zip(jobs, ex.map(lambda f: f(), jobs.values())))

# ------------------------------------------------------------------ 1. visao geral
fig = plt.figure(figsize=(16.4, 10.9))
ax = fig.add_axes([0, 0, 1, 0.95]); ax.imshow(plt.imread(R["geral"])); ax.axis("off")
fig.text(0.5, 0.965, "1 · Visão geral: a asa fica em pé (membrana vertical) e varre um plano horizontal", ha="center", fontsize=17, fontweight="bold", color=INK)
legend = [("#3d7dca", "Plataforma que o operador inclina (±20°)"), ("#e8862e", "Berço: o servo o mantém nivelado"),
          ("#3aa66a", "Batimento: disco, biela, raiz da asa"), ("#a55bd6", "Biela de compensação"), ("#5b6b7a", "Suporte fixo e escala")]
for i, (c, t) in enumerate(legend):
    fig.patches.append(plt.Rectangle((0.015, 0.20 - i * 0.027), 0.012, 0.017, fc=c, ec=INK, lw=0.5, transform=fig.transFigure))
    fig.text(0.032, 0.208 - i * 0.027, t, fontsize=12, va="center", color=INK)
fig.text(0.015, 0.045, "Verde claro: setor varrido pelo bordo de ataque (42°). Sombras azuis: asa nos dois extremos do batimento.\n"
         "Linhas tracejadas vermelhas: eixo da dobradiça e eixo do berço. Azuis: eixo do N20 e eixo da raiz da asa.", fontsize=11.5, color=INK, va="center")
save(fig, "1_visao_geral.png")

# ------------------------------------------------------------------ 2. compensacao
fig, axs = plt.subplots(2, 2, figsize=(16.4, 10.9))
fig.subplots_adjust(left=0.01, right=0.99, top=0.9, bottom=0.01, wspace=0.03, hspace=0.1)
cases = [("fm20", -20, True), ("f0", 0, True), ("fp20", 20, True), ("fp20off", 20, False)]
for ax, (k, beta, comp) in zip(axs.flat, cases):
    t = f"Base {beta:+d}°, compensação {'ligada' if comp else 'DESLIGADA'}"
    show(ax, R[k], t)
    pose = b.poses(beta=beta, comp=comp)
    o4 = pose["R"] @ np.array([0, 0, b.LE_Z, 1.0]); tip = pose["R"] @ np.array([-b.WING_SPAN, 0, b.LE_Z, 1.0])
    ang = math.degrees(math.atan2(o4[2] - tip[2], o4[0] - tip[0]))
    good = abs(ang) < 0.05
    col = "#0b6b3a" if good else "#c0392b"
    ax.plot([-150, 60], [o4[2], o4[2]], color="#0b6b3a", lw=1.0, ls=(0, (6, 4)))
    ax.text(-152, o4[2] + 5, "horizontal", color="#0b6b3a", fontsize=10)
    ax.text(-152, 12, f"plano de batimento: {abs(ang):.1f}° da horizontal", color=col, fontsize=13, fontweight="bold",
            bbox=dict(fc="white", ec=col, pad=3))
    if beta:
        ax.add_patch(Arc((0, HZ), 150, 150, theta1=min(0, beta), theta2=max(0, beta), color=INK, lw=1.1))
        ax.plot([0, 85], [HZ, HZ], color=INK, lw=0.7, ls=":")
        ax.text(82, HZ + (9 if beta > 0 else -9) + 75 * math.sin(math.radians(beta)) * 0.45, f"{beta:+d}°", fontsize=12, color=INK,
                bbox=dict(fc="white", ec="none", pad=1))
fig.suptitle("2 · Compensação vista de frente (ao longo do eixo da dobradiça): o SG90 gira o berço no sentido contrário ao da base",
             fontsize=16, fontweight="bold", color=INK, y=0.965)
save(fig, "2_compensacao.png")

# ------------------------------------------------------------------ 3. tres vistas com cotas
fig = plt.figure(figsize=(16.4, 20.5))
fig.suptitle("3 · Três vistas em escala, base nivelada (cotas em mm)", fontsize=18, fontweight="bold", color=INK, y=0.985)
ax = fig.add_axes([0.02, 0.665, 0.96, 0.295]); show(ax, R["front"], "Frente (olhando ao longo da dobradiça)")
dim(ax, (PL["x0"], 0), (PL["x1"], 0), "chapa 250", off=-19, side=1)
zc = HZ - 14                                                    # cadeia de cotas sob a plataforma
dim(ax, (0, zc), (XC, zc), f"{XC:.0f}", ext=False); dim(ax, (XC, zc), (XC + b.SERVO_DX, zc), f"biela {b.SERVO_DX:.0f}", ext=False)
for x, z in ((0, HZ), (XC, ZPIV), (XC + b.SERVO_DX, ZPIV)):
    ax.plot([x, x], [zc - 2, z], color=INK, lw=0.6, ls=":")
dim(ax, (b.PLAT_X0, zc - 12), (b.PLAT_X1, zc - 12), "plataforma 100", ext=False)
dim(ax, (-52, 0), (-52, HZ), f"dobradiça a {HZ:.0f}", side=1, ext=False)
ax.plot([-54, 0], [HZ, HZ], color=INK, lw=0.6, ls=":")
dim(ax, (132, 0), (132, ZPIV), f"eixo do berço a {ZPIV:.0f}", side=1, ext=False)
ax.plot([XC, 134], [ZPIV, ZPIV], color=INK, lw=0.6, ls=":")
dim(ax, (XTIP, ZLE), (XC, ZLE), f"asa {b.WING_SPAN:.0f} (eixo da raiz à ponta)", off=9, side=1)
dim(ax, (XTIP - 8, ZTE), (XTIP - 8, ZLE), f"corda {b.WING_CHORD:.0f}", side=1, ext=False)
dim(ax, (-150, 0), (-150, ZLE), f"bordo de ataque a {ZLE:.0f} da chapa", side=1, ext=False)
ax.plot([-152, XTIP], [ZLE, ZLE], color=INK, lw=0.6, ls=":")
folga = lambda txt: next(f["folga_min_mm"] for f in REP["folgas"] if f["verificacao"].startswith(txt))
note(ax, (-12, ZTE - 10), (-140, 62), f"folga mínima asa → plataforma com o berço a ±20°: {folga('Asa x plataforma'):.1f} mm")
note(ax, (-100, b.BRD['z0'] + 15), (-143, 38), f"eletrônica sobre a chapa: {folga('Asa x eletronica'):.0f} mm sob a asa no pior caso")
note(ax, (b.PLAT_X1 - 1, HZ - 3), (20, 10), f"borda livre a −20°: {REP['batentes']['borda_livre_a_menos20_mm']:.1f} mm da chapa; "
     f"batentes a −{REP['batentes']['plataforma_para_baixo']:.0f}° e +{REP['batentes']['plataforma_para_cima']:.0f}°")

ax = fig.add_axes([0.02, 0.265, 0.96, 0.375]); show(ax, R["top"], "Cima (asa nos dois extremos do batimento)")
dim(ax, (PL["x0"], PL["y0"] + 6), (PL["x1"], PL["y0"] + 6), "chapa 250", ext=False)
dim(ax, (PL["x0"] + 6, PL["y0"]), (PL["x0"] + 6, PL["y1"]), "200", ext=False)
dim(ax, (b.PLAT_X1 + 7, -b.PLAT_Y), (b.PLAT_X1 + 7, b.PLAT_Y), "plataforma 150", ext=False)
dim(ax, (b.PLAT_X0, -b.PLAT_Y - 8), (b.PLAT_X1, -b.PLAT_Y - 8), "100", ext=False)
t1, t2 = math.radians(180 - half), math.radians(180 + half)
o4 = np.array([XC, YC + b.Y_O4])
p1, p2 = o4 + b.WING_SPAN * np.array([math.cos(t1), math.sin(t1)]), o4 + b.WING_SPAN * np.array([math.cos(t2), math.sin(t2)])
dim(ax, p2, p1, f"ponta varre {kin['varrido_ponta_mm']:.0f}", off=10, side=1)
ax.add_patch(Arc(o4, 120, 120, theta1=180 - half, theta2=180 + half, color=INK, lw=1.1))
ax.text(o4[0] - 74, o4[1], f"{kin['curso']:.0f}°", fontsize=12, ha="center", va="center", bbox=dict(fc="white", ec="none", pad=1))
dim(ax, (XC + 20, YC + b.Y_O2), (XC + 20, YC + b.Y_O4), "30", side=1, ext=False)
note(ax, (XC, YC + b.Y_O2), (-128, 54), "eixo do N20 (vertical)")
note(ax, (XC, YC + b.Y_O4), (-128, 66), "eixo da raiz da asa (vertical)")
note(ax, (XC, YC - 60), (-128, -60), "eixo do berço (paralelo à dobradiça)")
note(ax, (0, 72), (-128, 90), "eixo da dobradiça")
note(ax, (b.PIX["x0"] + 4, b.PIX["y0"] + 40), (-62, 86),
     f"Pixhawk 6C Mini {b.PIX['lx']:g} × {b.PIX['ly']:g}: seta paralela à dobradiça,\npara a inclinação da base sair como roll")
note(ax, (-93, b.BRD["y0"] + 6), (-128, -74), "placa ilhada 70 × 90: ESP32, ponte H, 74HCT125, bornes")

ax = fig.add_axes([0.14, 0.01, 0.72, 0.235]); show(ax, R["side"], "Lado (olhando da borda livre para a dobradiça)")
dim(ax, (-b.PLAT_Y, -8), (b.PLAT_Y, -8), "plataforma 150", ext=False)
dim(ax, (YC - b.TOWER_Y0, 26), (YC + b.TOWER_Y0, 26), f"entre torres {2 * b.TOWER_Y0:.0f}", ext=False)
dim(ax, (-112, 0), (-112, ZLE + 3), f"altura total {ZLE + 3:.0f}", side=1, ext=False)
dim(ax, (112, 0), (112, ZPIV), f"eixo do berço a {ZPIV:.0f}", side=1, ext=False)
ax.plot([YC + 50, 114], [ZPIV, ZPIV], color=INK, lw=0.6, ls=":")
note(ax, (YC + b.Y_O4 + 1, ZLE - 22), (58, 132), "asa vista de topo: a membrana é um plano vertical")
save(fig, "3_tres_vistas_cotas.png")

# ------------------------------------------------------------------ 4. mecanismo
fig = plt.figure(figsize=(16.4, 18.2))
fig.suptitle("4 · Mecanismo sobre o berço", fontsize=18, fontweight="bold", color=INK, y=0.988)
ax = fig.add_axes([0, 0.41, 1, 0.565]); ax.imshow(plt.imread(R["mec"])); ax.axis("off")
ax = fig.add_axes([0.02, 0.01, 0.53, 0.37]); show(ax, R["fourbar"], "Quatro barras visto de cima (cotas do documento)")
A, B, rho = b.fourbar(40)
o2, o4 = np.array([XC, YC + b.Y_O2]), np.array([XC, YC + b.Y_O4])
A, B = A + np.array([XC, YC]), B + np.array([XC, YC])
for p, qq, c in ((o2, A, "#c0392b"), (A, B, "#1565c0"), (o4, B, "#c0392b"), (o2, o4, INK)):
    ax.plot([p[0], qq[0]], [p[1], qq[1]], color=c, lw=2.2, solid_capstyle="round")
for p in (o2, o4, A, B):
    ax.plot(*p, "o", ms=6, mfc="white", mec=INK)
dim(ax, o2, o4, "30,0", off=20, side=1)
dim(ax, A, B, "biela 31,62", off=9, side=-1, color="#1565c0")
note(ax, (o2 + A) / 2, (XC - 30, YC - 22), "manivela r = 3,4\n(disco alternativo: 2,0)", color="#c0392b")
note(ax, (o4 + B) / 2, (XC + 18, YC + 27), "balancim 10,0", color="#c0392b")
ax.text(XC - 37, YC + 26, f"batimento {kin['batimento_min']:.1f}° a {kin['batimento_max']:.1f}° = {kin['curso']:.1f}°\n"
        f"ângulo de transmissão {kin['transmissao_min']:.0f}° a {kin['transmissao_max']:.0f}°\n"
        f"com o disco de 2,0: curso de {kin['curso_disco_r2']:.1f}°", fontsize=11.5, color=INK, va="top",
        bbox=dict(fc="white", ec=INK, lw=0.7, pad=4))
m = REP["berco_massa"]
txt = ("Pilha vertical no eixo do N20 (mm acima do eixo do berço)\n"
       f"  motor {b.N20_Z0:.0f} a {b.N20_Z1:.0f}  ·  eixo até {b.N20_Z1 + b.N20_SHAFT:.0f}\n"
       f"  cubo {b.HUB_Z0:.1f} a {b.FLANGE_Z1:.1f} (flange em cima)\n"
       f"  disco {b.DISC_Z0:.1f} a {b.DISC_Z1:.1f}  ·  biela {b.ROD_Z0:.1f} a {b.ROD_Z0 + b.ROD_T:.1f}\n\n"
       "Pilha no eixo da raiz\n"
       f"  pino Ø3 × 30 de {b.SHAFT_Z0:.1f} a {b.SHAFT_Z1:.1f}, 2 × MR63ZZ\n"
       f"  balancim {b.ROCK_Z0:.1f} a {b.ROCK_Z1:.1f}  ·  bordo de ataque a {b.LE_Z:.0f}\n\n"
       "Compensação (paralelogramo)\n"
       f"  braço do servo = braço do berço = {b.ARM_R:.0f}\n"
       f"  biela = distância entre eixos = {b.SERVO_DX:.0f}\n\n"
       "Conjunto que o servo gira (estimativa)\n"
       f"  massa {m['massa_g']:.0f} g, centro {m['cm_z']:.0f} mm acima do eixo\n"
       f"  torque estático a 20°: {m['torque_estatico_20graus_kgfcm']:.3f} kgf·cm\n"
       f"  (bloqueio do SG90: {m['sg90_bloqueio_kgfcm']} kgf·cm)\n"
       f"  batentes do berço a ±{REP['batentes']['berco_pos']:.0f}°")
fig.text(0.585, 0.375, txt, fontsize=12.5, color=INK, va="top", family="DejaVu Sans Mono",
         bbox=dict(fc="#f4f6f8", ec="#9aa6b2", pad=10))
save(fig, "4_mecanismo.png")

# ------------------------------------------------------------------ 5. explodida
fig = plt.figure(figsize=(16.4, 13.3))
ax = fig.add_axes([0, 0, 1, 0.955]); ax.imshow(plt.imread(R["expl"])); ax.axis("off")
fig.text(0.5, 0.972, "5 · Vista explodida do berço: ordem de montagem", ha="center", fontsize=17, fontweight="bold", color=INK)
save(fig, "5_explodida.png")

# ------------------------------------------------------------------ 6. comparacao com o beija-flor
GREY, RED, GREEN = "#5b6b7a", "#c0392b", "#1e8449"
FH, STEP = 30.8, 6.75
fig = plt.figure(figsize=(16.4, FH))
fig.text(0.5, 1 - 0.45 / FH, "6 · A bancada e o beija-flor: referência real à esquerda, modelo da bancada à direita",
         ha="center", va="center", fontsize=18, fontweight="bold", color=INK)


def box(top, h, x0=0.02, w=0.96):
    """Eixos posicionados em polegadas a partir do topo da figura."""
    return fig.add_axes([x0, 1 - (top + h) / FH, w, h / FH])


def picture(ax, path, credit=None):
    ax.imshow(plt.imread(path)); ax.axis("off")
    if credit:
        ax.text(0.0, -0.015, credit, transform=ax.transAxes, fontsize=9, color=GREY, va="top")


def row(top, n, title, same, diff):
    fig.text(0.02, 1 - top / FH, f"{n} · {title}", fontsize=15, fontweight="bold", color=INK, va="top")
    fig.text(0.02, 1 - (top + 5.45) / FH, f"Semelhança: {same}\nDiferença: {diff}", fontsize=11.5, color=INK, va="top",
             linespacing=1.45, bbox=dict(fc="#f4f6f8", ec="#9aa6b2", pad=6))


def ortho_ax(ax, img_ext, xlim, ylim):
    p, ext = img_ext
    ax.imshow(plt.imread(p), extent=ext, interpolation="antialiased")
    ax.set_xlim(*xlim); ax.set_ylim(*ylim); ax.set_aspect("equal"); ax.axis("off")


# 6.1 pairar
top = 1.0
row(top, "6.1", "Pairar: o corpo inclina, o plano de batimento continua horizontal",
    "o beija-flor pairando inclina o corpo e bate a asa num plano quase horizontal; na bancada a plataforma inclina +20°\n"
    "e o SG90 devolve o berço ao nível, de modo que o bordo de ataque continua varrendo um plano horizontal.",
    "o pássaro ajusta o plano com o corpo inteiro e a cinemática da asa; a bancada compensa um só eixo (roll da base) com um\n"
    "grau de liberdade, e o curso real de compensação é de −15° a +20°.")
ax = box(top + 0.45, 4.6, 0.02, 0.37); pairar = [ax]
picture(ax, os.path.join(REF, "beija_flor_pairando.jpg"), "Beija-flor pairando. Savannah River Site, domínio público (Wikimedia Commons).")
ax.plot([120, 520], [522, 178], color=RED, lw=2, ls="--")
ax.plot([330, 830], [316, 316], color=GREEN, lw=2.2, ls="--")
ax.text(40, 330, "eixo do corpo\n≈40° na foto", color=RED, fontsize=11, fontweight="bold", va="bottom")
ax.text(830, 304, "plano de batimento\n≈ horizontal", color=GREEN, fontsize=11, fontweight="bold", ha="right", va="bottom")
for x0, k, t, comp in ((0.405, "hover", "Base +20°, compensação ligada", True), (0.705, "hoveroff", "Base +20°, compensação desligada", False)):
    ax = box(top + 0.45, 4.6, x0, 0.285); pairar.append(ax)
    ortho_ax(ax, R[k], (-112, 118), (-12, 168))
    ax.set_title(t, fontsize=12, color=INK, pad=4)
    ax.plot([0, 118], [HZ, HZ + 118 * math.tan(B20)], color=RED, lw=2, ls="--")
    ax.plot([-112, 118], [ZLE20, ZLE20], color=GREEN, lw=2.2, ls="--")
    ax.text(62, HZ + 62 * math.tan(B20) - 26, "plataforma +20°", color=RED, fontsize=11, fontweight="bold", rotation=20, ha="center",
            bbox=dict(fc="white", ec="none", pad=1, alpha=0.85))
    ax.text(-108, ZLE20 + 4, "horizontal" if comp else "horizontal (asa fica 20° fora dela)", color=GREEN, fontsize=11, fontweight="bold")

# 6.2 asa
top += STEP
row(top, "6.2", "Asa: parte rígida no bordo de ataque, superfície flexível atrás, um eixo na raiz",
    "no beija-flor os ossos correm junto ao bordo de ataque e a asa gira quase toda a partir do ombro (braço curto, mão longa);\n"
    f"na bancada a vareta de carbono Ø0,8 é o bordo de ataque, nervuras diagonais seguram a membrana e a raiz gira num só pino Ø3.",
    "a asa do beija-flor torce e muda de forma ativamente a cada batida (penas, punho); a membrana de Mylar só deforma\n"
    f"passivamente, e a asa da bancada ({b.WING_SPAN:.0f} × {b.WING_CHORD:.0f} mm) é maior e muito mais lenta.")
ax = box(top + 0.45, 4.6, 0.02, 0.47)
picture(ax, os.path.join(REF, "asa_trochilidae_esqueleto.png"),
        "Esqueleto da asa de um troquilídeo (beija-flor). Retired electrician, CC0 (Wikimedia Commons).")
ax.annotate("ombro = raiz da asa", xy=(1900, 230), xytext=(1500, 640), fontsize=11, color=RED, fontweight="bold",
            arrowprops=dict(arrowstyle="-|>", color=RED, lw=1.2))
ax = box(top + 0.45, 4.6, 0.51, 0.47)
ortho_ax(ax, R["asa"], (-103, 59), (64, 140))
ZLE0 = HZ + b.ZC + b.LE_Z
note(ax, (-40, ZLE0), (-100, ZLE0 + 8), "vareta de carbono Ø0,8 = bordo de ataque")
note(ax, (-35, ZLE0 - 30), (-100, ZLE0 - 58), "membrana PET/Mylar entre nervuras")
note(ax, (XC, ZLE0 - 25), (8, 72), "raiz: pino Ø3 em 2 × MR63ZZ", color=RED)

# 6.3 acionamento
top += STEP
row(top, "6.3", "Acionamento: micromotor com redução → mecanismo → raiz da asa, numa bancada de ensaio",
    "o mecanismo de Leys et al. (2016), feito para imitar o beija-flor, usa um motor DC com engrenagens (A), uma came de batimento (D)\n"
    "e cabos que giram a roda da asa (C); a asa é de varetas e filme transparente. Aqui: N20 de 100 RPM → manivela 3,4 → biela 31,62 → balancim 10.",
    "came e cabos × quatro barras; eles medem força com célula de carga (F) a 25–40 Hz, a bancada mede a atitude do berço e bate a\n"
    f"≤1,7 Hz (100 RPM), com curso de {kin['curso']:.0f}° ({kin['curso_disco_r2']:.0f}° com o disco de raio 2,0).")
ax = box(top + 0.45, 4.6, 0.02, 0.33)
picture(ax, os.path.join(REF, "leys2016_fig5.jpg"), "Leys, Reynaerts e Vandepitte, Biology Open 5 (2016), fig. 5. CC BY 3.0.")
ax = box(top + 0.45, 4.6, 0.37, 0.61)
ax.imshow(plt.imread(R["mecref"])[120:960, 150:1150]); ax.axis("off")

# 6.4 robo completo
top += STEP
row(top, "6.4", "Robô beija-flor real: Nano Hummingbird (AeroVironment / DARPA, 2011)",
    "asas de membrana com varetas de carbono, batidas por motor elétrico através de um mecanismo, e controle de atitude\n"
    "para manter o batimento útil; na bancada a Pixhawk mede a inclinação e o ESP32 corrige com o SG90.",
    "o Nano Hummingbird voa livre com duas asas e controla a atitude torcendo as asas; a bancada é fixa, tem uma asa\n"
    "e serve para medir a compensação de roll, não para gerar sustentação.")
ax = box(top + 0.45, 4.6, 0.02, 0.33)
picture(ax, os.path.join(REF, "nano_hummingbird.jpg"), "Nano Hummingbird. DARPA, domínio público (Wikimedia Commons).")
ax = box(top + 0.45, 4.6, 0.37, 0.61)
ax.imshow(plt.imread(R["hero"])[40:1080, 120:1530]); ax.axis("off")

# 6.5 numeros
top += STEP
fig.text(0.02, 1 - top / FH, "6.5 · Ordem de grandeza", fontsize=15, fontweight="bold", color=INK, va="top")
ax = box(top + 0.4, 1.55, 0.02, 0.96); ax.axis("off")
cells = [["Frequência de batimento", "≈ 41 Hz", "≤ 1,7 Hz (N20 de 100 RPM)"],
         ["Amplitude do batimento", "≈ 110°", f"{kin['curso']:.0f}° (disco r = 3,4) ou {kin['curso_disco_r2']:.0f}° (r = 2,0)"],
         ["Plano de batimento", "levemente inclinado para a frente", "horizontal, mantido pelo berço com a base inclinada"],
         ["Acionamento", "músculos peitorais", "N20 + quatro barras; SG90 + paralelogramo para a compensação"]]
t = ax.table(cellText=cells, colLabels=["", "Beija-flor-rufo pairando*", "Bancada"], loc="upper center", cellLoc="left",
             colWidths=[0.22, 0.3, 0.48])
t.auto_set_font_size(False); t.set_fontsize(11.5); t.scale(1, 1.75)
for (r_, c_), cell in t.get_celld().items():
    cell.set_edgecolor("#9aa6b2")
    if r_ == 0 or c_ == 0:
        cell.set_text_props(fontweight="bold", color=INK); cell.set_facecolor("#f4f6f8")
fig.text(0.02, 1 - (top + 2.15) / FH,
         "* Tobalske et al. (2007): 41 ± 1 Hz; amplitude de 109 a 126° ao pairar. Valores da bancada: modelo nominal e N20 sem carga.\n"
         "Fontes e licenças das imagens: vistas/referencias/CREDITOS.md.", fontsize=10, color=GREY, va="top")
fig.canvas.draw()                                  # 6.1 sozinho, para o slide da apresentacao
bb = Bbox.union([a.get_tightbbox() for a in pairar]).transformed(fig.dpi_scale_trans.inverted()).padded(0.05)
fig.savefig(os.path.join(OUT, "6_beija_flor_pairar.png"), dpi=150, bbox_inches=bb, facecolor="white")
save(fig, "6_beija_flor.png")

# renders limpos
for k, name in (("hero", "bancada_perspectiva"), ("mecref", "mecanismo_batimento"), ("hover", "compensacao_base_+20"),
                ("asa", "asa_vista_frontal")):
    src = R[k] if isinstance(R[k], str) else R[k][0]
    shutil.copy(src, os.path.join(RENDERS, name + ".png")); print(os.path.join(RENDERS, name + ".png"))
