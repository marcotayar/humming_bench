"""Bancada de asa batente - modelo 3D parametrico (CadQuery).

Fonte das cotas: ../../Bancada_de_Asa_Batente.md. Unidades: mm, graus.

Referenciais (todos com Z para cima quando nivelado):
  W  mundo        chapa de madeira com topo em z=0; eixo da dobradica em x=0, z=HINGE_Z, paralelo a Y
  P  plataforma   origem no eixo da dobradica; gira beta em torno de Y (beta>0 levanta a borda livre)
  C  berco        origem no eixo do berco; gira gamma em torno de Y em relacao a P (compensacao: gamma=-beta)
  K  manivela     origem no eixo do N20 (O2), gira psi em torno de Z
  R  raiz da asa  origem no eixo da raiz (O4), gira rho(psi) em torno de Z
  B  biela        origem no pino da manivela, eixo x apontando para o pino do balancim
  H  braco servo  origem no eixo do SG90, gira gamma em torno de Y
  L  biela de compensacao: origem no pino do braco do servo, so translada
"""
import math
import numpy as np
import cadquery as cq

V = cq.Vector

# ----------------------------------------------------------------------------- parametros
# quatro barras (secao 2 do documento)
D_GROUND = 30.0      # eixo N20 -> eixo da raiz
R_CRANK = 3.4        # raio da manivela principal
R_CRANK_ALT = 2.0    # disco alternativo
L_ROD = 31.62        # biela de batimento
R_ROCKER = 10.0      # eixo da raiz -> pino da biela
WING_SPAN = 140.0    # raiz -> ponta
WING_CHORD = 50.0    # corda maxima
TILT_MAX = 20.0

# base
PLATE = dict(x0=-135.0, x1=115.0, y0=-100.0, y1=100.0, t=15.0)   # chapa 250 x 200 (espessura suposta)
HINGE_Z = 48.0       # altura do eixo da dobradica sobre a chapa
SLAB_T = 4.0         # espessura da plataforma
RIM_H = 6.0          # aba de reforco SOBRE a plataforma (fundo plano: imprime sem suporte)
PLAT_X0, PLAT_X1 = 2.5, 102.5     # 100 mm a partir da dobradica
PLAT_Y = 75.0                     # +-75 -> 150 mm ao longo da dobradica
HINGE_Y = 45.0       # posicao das duas dobradicas (+-)
STOP_BASE = 22.5     # batentes da plataforma (graus, para baixo e para cima)

# berco (posicao do eixo em P)
XC, YC = 45.0, 0.0
HP = 26.0            # altura do eixo do berco sobre o topo da plataforma
ZC = SLAB_T + HP     # z do eixo do berco em P
Y_O2, Y_O4 = -15.0, 15.0          # N20 e raiz sobre o eixo do berco (massa centrada)
FLOOR_Z0, FLOOR_Z1 = -17.0, -13.0
FLOOR_HW = 8.0
CHEEK_Y0, CHEEK_Y1 = 27.0, 34.0   # |y| das faces das laterais do U
TOWER_Y0, TOWER_Y1 = 35.5, 47.0
TOWER_TOP = 5.0
PIN20_Y0, PIN20_Y1 = 25.0, 45.0   # semieixo O3 x 20
STOP_X = 14.6                     # face interna dos batentes do berco (o canto do piso encosta perto de 26 graus)

# N20 (catalogo tipico: caixa 12x10x9 + motor 12x10x15, eixo D O3 x 10) - CONFERIR NA PECA
N20_W, N20_T, N20_LG, N20_LM, N20_SHAFT = 12.0, 10.0, 9.0, 15.0, 10.0
N20_Z0 = FLOOR_Z1                 # fundo do motor apoiado no piso do berco
N20_Z1 = N20_Z0 + N20_LG + N20_LM # face da caixa de reducao
SADDLE_TOP = 5.0

# cubo flangeado para eixo de 3 mm - DIMENSOES SUPOSTAS, mudar apos medir o cubo comprado
HUB_D, HUB_L, FLANGE_D, FLANGE_T, FLANGE_PCD, FLANGE_HOLE = 10.0, 12.0, 22.0, 2.0, 16.0, 3.2
HUB_Z0 = N20_Z1 + 0.5
FLANGE_Z1 = HUB_Z0 + HUB_L
FLANGE_Z0 = FLANGE_Z1 - FLANGE_T

# disco, biela e balancim
DISC_R = 13.0
DISC_Z0 = FLANGE_Z0 + 0.5         # aba de centragem em volta da flange
DISC_Z1 = FLANGE_Z1 + 8.0
ROD_W, ROD_T = 4.4, 3.0
ROD_Z0 = DISC_Z1 + 1.8            # sobre a contraporca M2 do pino
ROCK_Z1 = ROD_Z0 - 0.5
ROCK_Z0 = ROCK_Z1 - 3.0

# raiz da asa
COL_R = 6.0
COL_TOP = 9.0
SHAFT_Z0, SHAFT_Z1 = -8.5, 21.5   # pino O3 x 30
ROOT_Z0 = COL_TOP + 0.5
MAST_R_LOW, MAST_R_UP = 4.5, 3.5
LE_Z = 50.0                        # altura do bordo de ataque sobre o eixo do berco
ROOT_TOP = LE_Z + 3.0
MEMB_S0 = 12.0                     # inicio da membrana (raio a partir do eixo da raiz)
MEMB_T = 0.1                       # espessura desenhada (real ~0,012)
ROD_D = 0.8                        # uma unica vareta de carbono para bordo de ataque e nervuras

# servo SG90 - CONFERIR NA PECA
SERVO_DX = 40.0                    # distancia entre eixos servo-berco = comprimento da biela de compensacao
ARM_R = 10.0                       # raio do braco do servo = raio do braco do berco
SG_L, SG_W, SG_H = 22.5, 12.2, 22.7
SG_AX = 5.9                        # eixo de saida a partir da ponta do corpo
SG_TAB0, SG_TAB1, SG_TABSPAN = 17.0, 19.5, 32.3
SG_HORN_FACE = 30.8                # face externa do braco a partir do fundo
LINK_Y0, LINK_Y1 = -37.3, -34.3    # biela de compensacao (y relativo ao centro do berco)
SERVO_Y0 = -CHEEK_Y1 + SG_HORN_FACE  # fundo do corpo do servo (y relativo)

# Pixhawk 6C Mini (Holybro): 53,3 x 39 x 16,2 no modelo A antigo, 54,3 x 39 x 17,5 no A atual, 58,3 x 39 x 18,15 no B.
# Modelado o A atual (confirmado Model A pelo usuario); conferir caixa e cabos reais. Seta paralela a dobradica.
PIX = dict(lx=39.0, ly=54.3, h=17.5, foam=3.0, x0=PLAT_X1 - 1.5 - 39.0, y1=PLAT_Y - 3.2)
PIX["y0"] = PIX["y1"] - PIX["ly"]

FIT = 0.1            # folga de impressao nominal; valor real sai do cupom de tolerancias


# ----------------------------------------------------------------------------- cinematica
def fourbar(psi_deg):
    """Retorna (A, B, rho) no plano do berco: pino da manivela, pino do balancim, angulo do balancim."""
    psi = math.radians(psi_deg)
    o2 = np.array([0.0, Y_O2]); o4 = np.array([0.0, Y_O4])
    a = o2 + R_CRANK_ACTIVE[0] * np.array([math.cos(psi), math.sin(psi)])
    d = np.linalg.norm(o4 - a); ex = (o4 - a) / d
    k = (L_ROD**2 - R_ROCKER**2 + d**2) / (2 * d)
    h = math.sqrt(L_ROD**2 - k**2)
    b = a + ex * k + np.array([ex[1], -ex[0]]) * h        # ramo com o balancim do lado +X
    if b[0] < 0:
        b = a + ex * k - np.array([ex[1], -ex[0]]) * h
    return a, b, math.degrees(math.atan2(b[1] - o4[1], b[0] - o4[0]))


R_CRANK_ACTIVE = [R_CRANK]
_rho = np.array([fourbar(p)[2] for p in np.arange(0, 360, 0.25)])
RHO_MIN, RHO_MAX = float(_rho.min()), float(_rho.max())
RHO_MID = 0.5 * (RHO_MIN + RHO_MAX)
THETA_W = 180.0 - RHO_MID          # angulo da asa em R: posicao media da asa aponta exatamente para -X


def Rz(a):
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    m = np.eye(4); m[0, 0], m[0, 1], m[1, 0], m[1, 1] = c, -s, s, c; return m


def Ry(a):
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    m = np.eye(4); m[0, 0], m[0, 2], m[2, 0], m[2, 2] = c, s, -s, c; return m


def T(x, y, z):
    m = np.eye(4); m[:3, 3] = (x, y, z); return m


def poses(beta=0.0, comp=True, psi=0.0, gamma=None):
    """Matrizes 4x4 mundo<-referencial para um estado. beta>0 levanta a borda livre da plataforma."""
    if gamma is None:
        gamma = -beta if comp else 0.0
    a, b, rho = fourbar(psi)
    P = T(0, 0, HINGE_Z) @ Ry(-beta)
    C = P @ T(XC, YC, ZC) @ Ry(-gamma)
    H = P @ T(XC + SERVO_DX, YC, ZC) @ Ry(-gamma)
    pin = (Ry(-gamma) @ np.array([0, 0, ARM_R, 1.0]))[:3]
    return {
        "W": np.eye(4), "P": P, "C": C,
        "K": C @ T(0, Y_O2, 0) @ Rz(psi),
        "R": C @ T(0, Y_O4, 0) @ Rz(rho),
        "B": C @ T(a[0], a[1], 0) @ Rz(math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))),
        "H": H,
        "L": P @ T(XC + SERVO_DX + pin[0], YC, ZC + pin[2]),
    }


# ----------------------------------------------------------------------------- primitivas
def W(s):
    return cq.Workplane("XY").newObject([s])


def box(x0, x1, y0, y1, z0, z1):
    return W(cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0)))


def cyl(r, p0, p1):
    p0, p1 = V(*p0), V(*p1); d = p1 - p0
    return W(cq.Solid.makeCylinder(r, d.Length, p0, d))


def cylz(r, z0, z1, x=0.0, y=0.0):
    return cyl(r, (x, y, z0), (x, y, z1))


def cyly(r, y0, y1, x=0.0, z=0.0):
    return cyl(r, (x, y0, z), (x, y1, z))


def prism(pts, vec):
    """Poligono 3D plano extrudado por vec."""
    f = cq.Face.makeFromWires(cq.Wire.makePolygon([V(*p) for p in pts], close=True))
    return W(cq.Solid.extrudeLinear(f, V(*vec)))


def hexz(af, z0, z1, x=0.0, y=0.0):
    return cq.Workplane("XY").polygon(6, af / math.cos(math.pi / 6)).extrude(z1 - z0).translate((x, y, z0))


def ring_y(ro, ri, y0, y1, x=0.0, z=0.0):
    return cyly(ro, y0, y1, x, z).cut(cyly(ri, y0 - 1, y1 + 1, x, z))


def ring_z(ro, ri, z0, z1, x=0.0, y=0.0):
    return cylz(ro, z0, z1, x, y).cut(cylz(ri, z0 - 1, z1 + 1, x, y))


def comp(*wps):
    out = []
    for w in wps:
        out += [v for v in w.vals()]
    return W(cq.Compound.makeCompound(out))


def screw_z(d, z_head, length, x, y, up=False, head_h=None, head_d=None):
    """Parafuso cabeca cilindrica: z_head = plano de assento da cabeca; up=True -> corpo sobe."""
    head_h = head_h or d; head_d = head_d or 1.9 * d; s = 1 if up else -1
    return cylz(d / 2, min(z_head, z_head + s * length), max(z_head, z_head + s * length), x, y).union(
        cylz(head_d / 2, min(z_head, z_head - s * head_h), max(z_head, z_head - s * head_h), x, y))


def screw_y(d, y_head, length, x, z, pos=True):
    """Parafuso ao longo de Y; pos=True -> corpo vai para +Y a partir do assento."""
    s = 1 if pos else -1
    return cyly(d / 2, min(y_head, y_head + s * length), max(y_head, y_head + s * length), x, z).union(
        cyly(0.95 * d, min(y_head, y_head - s * d), max(y_head, y_head - s * d), x, z))


# ----------------------------------------------------------------------------- pecas: mundo
def chapa():
    p = PLATE
    return box(p["x0"], p["x1"], p["y0"], p["y1"], -p["t"], 0)


def suporte_dobradica():
    s = box(-24, -2, -70, 70, 0, HINGE_Z - 1)
    # janela em arco de 45 graus (imprime sem ponte): alivia material e passa os cabos da eletronica
    s = s.cut(prism([(-25, -22, -1), (-25, 22, -1), (-25, 22, 14), (-25, 0, 36), (-25, -22, 14)], (24, 0, 0)))
    for y in (-55, 55):                                                # abas de fixacao a madeira
        s = s.union(box(-38, -24, y - 12, y + 12, 0, 5)).cut(cylz(2.2, -1, 6, -31, y))
    for y in (-HINGE_Y, HINGE_Y):                                      # furos das dobradicas (rosca na peca)
        for dy in (-7, 7):
            s = s.cut(cylz(1.3, HINGE_Z - 9, HINGE_Z, -10, y + dy))
    return s


def dobradica_fixa(y):
    leaf = box(-18, -1.5, y - 12.5, y + 12.5, HINGE_Z - 1, HINGE_Z)
    for dy in (-7, 7):
        leaf = leaf.cut(cylz(1.6, HINGE_Z - 2, HINGE_Z + 1, -10, y + dy))
    return leaf.union(cyly(2.0, y - 12.5, y + 12.5, 0, HINGE_Z))


def escala():
    """Setor graduado fixo na chapa, ao lado da plataforma: entalhes em 0, +-10, +-20 (menores a cada 5)."""
    r0, r1, y0, y1 = 100.5, 112.0, PLAT_Y + 2.0, PLAT_Y + 5.0
    ang = np.radians(np.arange(-27.0, 27.01, 1.0))
    pts = [(r0 * math.cos(a), y0, HINGE_Z + r0 * math.sin(a)) for a in ang] + \
          [(r1 * math.cos(a), y0, HINGE_Z + r1 * math.sin(a)) for a in ang[::-1]]
    s = prism(pts, (0, y1 - y0, 0))
    for a in range(-25, 26, 5):
        depth, wdt = (4.0, 1.4) if a % 10 == 0 else (2.0, 0.9)
        cut = box(r0 - 1, r0 + depth, y0 - 1, y1 + 1, -wdt / 2, wdt / 2).val()
        cut = cut.rotate(V(0, 0, 0), V(0, 1, 0), -a).translate(V(0, 0, HINGE_Z))
        s = s.cut(W(cut))
    # Batente para cima; sobrepor 0,5 mm ao setor evita uniao apenas por aresta em 27 graus.
    a0, a1 = math.radians(STOP_BASE + 1.9), math.radians(27.0)
    rt = r0 + 0.5
    s = s.union(prism([(93 * math.cos(a0), y0, HINGE_Z + 93 * math.sin(a0)), (rt * math.cos(a0), y0, HINGE_Z + rt * math.sin(a0)),
                       (rt * math.cos(a1), y0, HINGE_Z + rt * math.sin(a1)), (93 * math.cos(a1), y0, HINGE_Z + 93 * math.sin(a1))],
                      (0, y1 - y0, 0)))
    s = s.union(box(106, 112, y1, y1 + 6, 0, HINGE_Z + 20))            # coluna de reforco
    s = s.union(box(86, 122, y0, y0 + 22, 0, 4))                       # pe
    s = s.cut(box(60, 140, y0 - 5, y1 + 30, -20, 0))                   # nada abaixo da chapa
    for x in (92, 110):                                                # ambos dentro da chapa (x <= 115)
        s = s.cut(cylz(2.2, -1, 5, x, y0 + 15))
    return s


def batente_base():
    b = math.radians(STOP_BASE)                                        # a borda livre (fundo plano) encosta aqui
    z, x = HINGE_Z - PLAT_X1 * math.sin(b), PLAT_X1 * math.cos(b)
    return box(x - 9, x + 9, -12, 12, 0, z)


# ----------------------------------------------------------------------------- pecas: plataforma (P)
TOWER_FOOT_X = 11.0
SERVO_FOOT = [(20.5, -10.0), (51.0, -10.0)]        # (dx, y relativo) dos M3 do suporte do servo


MARK_P = [(14.0, -62.0), (14.0, 62.0), (92.0, 6.0)]            # marcadores da plataforma (x, y)
CABLE_HOLES = [(XC, YC + Y_O2, 3.5), (24.0, 0.0, 4.0)]          # sob o N20 (fios do motor) e junto a dobradica (servo, TELEM)


def plataforma():
    s = box(PLAT_X0, PLAT_X1, -PLAT_Y, PLAT_Y, 0, SLAB_T)
    zr = SLAB_T + RIM_H
    # aba de reforco em tres lados, por cima; a borda livre para antes da Pixhawk e a aba +Y serve de encosto dela
    s = s.union(box(PLAT_X1 - 2.5, PLAT_X1, -PLAT_Y, PIX["y0"] - 2.0, SLAB_T, zr))
    for ya in (-PLAT_Y, PLAT_Y - 3):
        s = s.union(box(24, PLAT_X1, ya, ya + 3, SLAB_T, zr))
    # alca no canto -Y da borda livre (o canto +Y fica para a Pixhawk)
    s = s.union(box(PLAT_X1 - 10, PLAT_X1, -72, -42, SLAB_T, SLAB_T + 22)
                .cut(box(PLAT_X1 - 11, PLAT_X1 + 1, -66, -48, SLAB_T, SLAB_T + 16)))
    # guias laterais da Pixhawk: alinham a seta com a dobradica
    for xa in (PIX["x0"] - 1.5, PIX["x0"] + PIX["lx"]):
        s = s.union(box(xa, xa + 1.5, PIX["y1"] - 22, PLAT_Y - 3, SLAB_T, zr))
    # ponteiro para a escala
    s = s.union(prism([(90, PLAT_Y, 0), (99.0, PLAT_Y, 1.2), (99.0, PLAT_Y, 2.8), (90, PLAT_Y, 4)], (0, 6.5, 0)))
    # batentes do berco: postes que seguram o canto do piso do berco alem do curso util
    for sx in (-1, 1):
        xa, xb = sorted((XC + sx * STOP_X, XC + sx * (STOP_X + 4.0)))
        s = s.union(box(xa, xb, YC - 5, YC + 3, SLAB_T, ZC - 9.5))
    # furos M3: torres, suporte do servo, dobradicas
    holes = [(XC + sx * TOWER_FOOT_X, YC + sy * 0.5 * (TOWER_Y0 + TOWER_Y1)) for sx in (-1, 1) for sy in (-1, 1)]
    holes += [(XC + dx, YC + y) for dx, y in SERVO_FOOT]
    holes += [(10.0, sy * HINGE_Y + dy) for sy in (-1, 1) for dy in (-7, 7)]
    for x, y in holes:
        s = s.cut(cylz(1.7, -1, SLAB_T + 1, x, y))
    for x, y, r in CABLE_HOLES:
        s = s.cut(cylz(r, -1, SLAB_T + 1, x, y))
    for x, y in MARK_P:                                                 # aneis rebaixados: posicao dos marcadores
        s = s.cut(ring_z(6.0, 5.2, SLAB_T - 0.4, SLAB_T + 1, x, y))
    return s


def dobradica_movel(y):
    leaf = box(1.5, 18, y - 12.5, y + 12.5, -1, 0)
    for dy in (-7, 7):
        leaf = leaf.cut(cylz(1.6, -2, 1, 10, y + dy))
    return leaf


def torre(sign):
    """Torre de mancal; sign=+1 lado +Y, -1 lado -Y. Em P."""
    y0, y1 = sorted((YC + sign * TOWER_Y0, YC + sign * TOWER_Y1))
    yin = YC + sign * TOWER_Y0                                         # face interna
    z0 = SLAB_T
    body = prism([(XC - 7, y0, z0), (XC + 7, y0, z0), (XC + 6, y0, ZC + TOWER_TOP), (XC - 6, y0, ZC + TOWER_TOP)],
                 (0, y1 - y0, 0))
    s = body.union(box(XC - 15.5, XC + 15.5, y0, y1, z0, z0 + 4))
    # alojamento do MR63ZZ na face interna + furo cego para o pino
    s = s.cut(cyl(3.0 + FIT / 2, (XC, yin - sign * 0.01, ZC), (XC, yin + sign * 2.5, ZC)))
    s = s.cut(cyl(1.5 + 0.15, (XC, yin, ZC), (XC, YC + sign * (PIN20_Y1 + 0.2), ZC)))
    ym = 0.5 * (y0 + y1)
    for sx in (-1, 1):                                                  # M3 por baixo + porca capturada
        s = s.cut(cylz(1.7, z0 - 1, z0 + 5, XC + sx * TOWER_FOOT_X, ym))
        s = s.cut(hexz(5.7, z0 + 1.6, z0 + 4.1, XC + sx * TOWER_FOOT_X, ym))
    return s


def rolamento_torre(sign):
    yin = YC + sign * TOWER_Y0
    a, b = sorted((yin, yin + sign * 2.5))
    return ring_y(3.0, 1.5, a, b, XC, ZC)


def suporte_servo():
    """Garfo vertical que recebe as abas do SG90 (eixo do servo paralelo ao do berco). Em P."""
    yb = YC + SERVO_Y0 - SG_TAB0                       # face das abas (lado do fundo)
    x0, x1 = XC + 18.0, XC + 54.5
    s = box(x0, x1, yb, yb + 4, SLAB_T, ZC + 9)
    bx0, bx1 = XC + SERVO_DX + SG_AX - SG_L, XC + SERVO_DX + SG_AX
    s = s.cut(box(bx0 - 0.3, bx1 + 0.3, yb - 1, yb + 5, ZC - SG_W / 2 - 0.2, ZC + 20))   # rasgo aberto em cima
    s = s.union(box(x0, x1, yb, YC - 4, SLAB_T, SLAB_T + 3.5))                           # pe
    for xa, xb in ((x0, x0 + 3), (x1 - 3, x1)):                                          # maos-francesas
        s = s.union(prism([(xa, yb + 4, SLAB_T + 3.5), (xa, YC - 4, SLAB_T + 3.5), (xa, yb + 4, ZC + 6)], (xb - xa, 0, 0)))
    cx = XC + SERVO_DX + SG_AX - SG_L / 2
    for sx in (-1, 1):                                                                    # parafusos das abas
        s = s.cut(cyly(0.8, yb - 1, yb + 5, cx + sx * 14.0, ZC))
    for dx, y in SERVO_FOOT:
        s = s.cut(cylz(1.7, SLAB_T - 1, SLAB_T + 5, XC + dx, YC + y))
        s = s.cut(hexz(5.7, SLAB_T + 1.4, SLAB_T + 4.5, XC + dx, YC + y))
    return s


def servo_sg90():
    """Corpo do SG90 com o eixo de saida ao longo de -Y. Em P."""
    yb = YC + SERVO_Y0                                 # fundo do corpo
    ax = XC + SERVO_DX
    bx0, bx1 = ax + SG_AX - SG_L, ax + SG_AX
    cx = 0.5 * (bx0 + bx1)
    s = box(bx0, bx1, yb - SG_H, yb, ZC - SG_W / 2, ZC + SG_W / 2)
    tab = box(cx - SG_TABSPAN / 2, cx + SG_TABSPAN / 2, yb - SG_TAB1, yb - SG_TAB0, ZC - SG_W / 2, ZC + SG_W / 2)
    for sx in (-1, 1):
        tab = tab.cut(cyly(1.0, yb - SG_TAB1 - 1, yb - SG_TAB0 + 1, cx + sx * 14.0, ZC))
    s = s.union(tab)
    s = s.union(cyly(SG_W / 2 - 0.2, yb - SG_H - 4.0, yb - SG_H, ax, ZC))          # torre das engrenagens
    s = s.union(cyly(2.4, yb - 29.0, yb - SG_H - 4.0, ax, ZC))                      # eixo estriado
    return s


def pixhawk():
    p = PIX; z0 = SLAB_T + p["foam"]; z1 = z0 + p["h"]
    cx, cy = p["x0"] + p["lx"] / 2, p["y0"] + p["ly"] / 2
    body = box(p["x0"], p["x0"] + p["lx"], p["y0"], p["y1"], z0, z1).edges("|Z").chamfer(3.0)
    arrow = prism([(cx - 6, cy - 9, z1), (cx + 6, cy - 9, z1), (cx, cy + 11, z1)], (0, 0, 0.6))   # seta: eixo de roll
    return body.union(arrow)


def espuma_pixhawk():
    p = PIX
    return box(p["x0"] + 5, p["x0"] + p["lx"] - 5, p["y0"] + 6, p["y1"] - 6, SLAB_T, SLAB_T + p["foam"])


# ----------------------------------------------------------------------------- pecas: berco (C)
SAD_X, SAD_Y0, SAD_Y1 = 9.0, Y_O2 - N20_W / 2 - 3.0, Y_O2 + N20_W / 2     # sela do motor; motor com 12 mm ao longo de Y


BAR_X0, BAR_X1, BAR_Z0, BAR_Z1 = -16.0, 22.0, 8.0, 10.0      # regua de mira / marcadores sobre a lateral +Y (fora do setor da asa)
MARK_C = [(-11.0, 30.5, BAR_Z1), (17.0, 30.5, BAR_Z1), (0.0, -30.0, ARM_R + 6.0)]


def berco():
    s = box(-FLOOR_HW, FLOOR_HW, -CHEEK_Y1, CHEEK_Y1, FLOOR_Z0, FLOOR_Z1)
    for sg in (-1, 1):
        a, b = sorted((sg * CHEEK_Y0, sg * CHEEK_Y1))
        s = s.union(box(-FLOOR_HW, FLOOR_HW, a, b, FLOOR_Z0, 0)).union(cyly(FLOOR_HW, a, b, 0, 0))
    # braco do berco (integrado na lateral -Y): furo M2 a ARM_R do eixo
    s = s.union(box(-4, 4, -CHEEK_Y1, -CHEEK_Y0, 0, ARM_R)).union(cyly(4.0, -CHEEK_Y1, -CHEEK_Y0, 0, ARM_R))
    s = s.cut(cyly(1.15, -CHEEK_Y1 - 1, -CHEEK_Y0 + 1, 0, ARM_R))
    # regua horizontal na lateral +Y: aresta de referencia para o video frontal e apoio de dois marcadores
    s = s.union(box(BAR_X0, BAR_X1, CHEEK_Y0, CHEEK_Y1, BAR_Z0, BAR_Z1)).union(box(-FLOOR_HW, FLOOR_HW, CHEEK_Y0, CHEEK_Y1, 0, BAR_Z0))
    for xe, xi in ((BAR_X0, -FLOOR_HW), (BAR_X1, FLOOR_HW)):                          # maos-francesas a 45 graus
        s = s.union(prism([(xi, CHEEK_Y0, BAR_Z0), (xe, CHEEK_Y0, BAR_Z0), (xi, CHEEK_Y0, BAR_Z0 - abs(xe - xi))], (0, CHEEK_Y1 - CHEEK_Y0, 0)))
    # Apoio do marcador com 1 mm de sobreposicao ao braco circular, nao apenas tangencia em z=14.
    s = s.union(box(-6, 6, -CHEEK_Y1, -26.0, ARM_R + 3.0, ARM_R + 6.0))
    # sela do N20 (aberta para +Y, fechada pela tampa)
    s = s.union(box(-SAD_X, SAD_X, SAD_Y0, SAD_Y1, FLOOR_Z1, SADDLE_TOP))
    s = s.cut(box(-N20_T / 2 - FIT / 2, N20_T / 2 + FIT / 2, Y_O2 - N20_W / 2 - FIT / 2, SAD_Y1 + 1, FLOOR_Z1, SADDLE_TOP + 1))
    s = s.cut(box(-3.5, 3.5, Y_O2 - 4.5, Y_O2 + 4.5, FLOOR_Z0 - 1, FLOOR_Z1 + 1))       # passagem dos terminais/fios
    for sx in (-1, 1):                                                                    # M2 da tampa
        s = s.cut(cyly(0.85, SAD_Y1 - 9, SAD_Y1 + 1, sx * 7.0, -4.0))
    # coluna dos rolamentos da raiz
    s = s.union(cylz(COL_R, FLOOR_Z1, COL_TOP, 0, Y_O4))
    s = s.cut(cylz(1.8, FLOOR_Z0 - 1, COL_TOP + 1, 0, Y_O4))
    s = s.cut(cylz(3.0 + FIT / 2, COL_TOP - 2.5, COL_TOP + 1, 0, Y_O4))                  # rolamento superior
    s = s.cut(cylz(3.0 + FIT / 2, FLOOR_Z0 - 1, SHAFT_Z0 + 2.5, 0, Y_O4))                # rolamento inferior (entra por baixo)
    # furos dos semieixos (ajuste prensado: diametro final sai do cupom)
    s = s.cut(cyly(1.5, -CHEEK_Y1 - 1, -CHEEK_Y0 + 1, 0, 0)).cut(cyly(1.5, CHEEK_Y0 - 1, CHEEK_Y1 + 1, 0, 0))
    s = s.cut(cylz(1.7, FLOOR_Z0 - 1, FLOOR_Z1 + 1, 0, 1.0))                             # M3 para lastro de balanceamento
    return s


def tampa_motor():
    s = box(-SAD_X, SAD_X, SAD_Y1, SAD_Y1 + 3.0, FLOOR_Z1, SADDLE_TOP)
    for sx in (-1, 1):
        s = s.cut(cyly(1.15, SAD_Y1 - 1, SAD_Y1 + 4, sx * 7.0, -4.0))
    return s


def parafusos_tampa():
    return comp(*[screw_y(2.0, SAD_Y1 + 3.0, 8.0, sx * 7.0, -4.0, pos=False) for sx in (-1, 1)])


def n20_corpo():
    can = box(-N20_T / 2, N20_T / 2, Y_O2 - N20_W / 2, Y_O2 + N20_W / 2, N20_Z0, N20_Z0 + N20_LM) \
        .intersect(cylz(N20_W / 2, N20_Z0 - 1, N20_Z0 + N20_LM + 1, 0, Y_O2))
    gear = box(-N20_T / 2, N20_T / 2, Y_O2 - N20_W / 2, Y_O2 + N20_W / 2, N20_Z0 + N20_LM, N20_Z1)
    term = box(-0.4, 0.4, Y_O2 - 4, Y_O2 + 4, N20_Z0 - 2.0, N20_Z0)
    return can.union(gear).union(term)


def pino_berco(sign):
    a, b = sorted((sign * PIN20_Y0, sign * PIN20_Y1))
    return cyly(1.5, a, b, 0, 0)


def rolamentos_raiz():
    return comp(ring_z(3.0, 1.5, COL_TOP - 2.5, COL_TOP, 0, Y_O4), ring_z(3.0, 1.5, SHAFT_Z0, SHAFT_Z0 + 2.5, 0, Y_O4))


# ----------------------------------------------------------------------------- pecas: manivela (K)
def n20_eixo():
    return cylz(1.5, N20_Z1, N20_Z1 + N20_SHAFT).cut(box(1.0, 2.0, -2, 2, N20_Z1 + 1.5, N20_Z1 + N20_SHAFT + 1))


def cubo_flangeado():
    s = cylz(HUB_D / 2, HUB_Z0, FLANGE_Z0).union(cylz(FLANGE_D / 2, FLANGE_Z0, FLANGE_Z1))
    s = s.cut(cylz(1.5, HUB_Z0 - 1, FLANGE_Z1 + 1))
    for k in range(4):
        a = math.radians(90 * k)
        s = s.cut(cylz(FLANGE_HOLE / 2, FLANGE_Z0 - 1, FLANGE_Z1 + 1, FLANGE_PCD / 2 * math.cos(a), FLANGE_PCD / 2 * math.sin(a)))
    return s.cut(cyl(1.25, (0, 0, HUB_Z0 + 4), (HUB_D, 0, HUB_Z0 + 4)))                  # prisioneiro sobre a face plana


def disco_manivela(r=R_CRANK):
    s = cylz(DISC_R, DISC_Z0, DISC_Z1)
    s = s.cut(cylz(FLANGE_D / 2 + 0.1, DISC_Z0 - 1, FLANGE_Z1))                           # aba que centra na flange
    s = s.cut(cylz(0.85, FLANGE_Z1 - 0.01, DISC_Z1 + 1, r, 0))                            # pino da manivela (M2 na peca)
    for sy in (-1, 1):                                                                    # M2x12 pelos furos da flange
        s = s.cut(cylz(1.15, DISC_Z0, DISC_Z1 + 1, 0, sy * FLANGE_PCD / 2))
        s = s.cut(cylz(2.15, DISC_Z1 - 2.1, DISC_Z1 + 1, 0, sy * FLANGE_PCD / 2))
    s = s.cut(box(-DISC_R - 1, -DISC_R + 1.5, -0.8, 0.8, DISC_Z1 - 1.0, DISC_Z1 + 1))     # marca para contar voltas
    return s


def parafusos_disco():
    out = [screw_z(2.0, DISC_Z1 - 2.1, 12.0, 0, sy * FLANGE_PCD / 2, head_h=2.0) for sy in (-1, 1)]
    out += [hexz(4.0, FLANGE_Z0 - 1.6, FLANGE_Z0, 0, sy * FLANGE_PCD / 2).cut(cylz(1.0, FLANGE_Z0 - 2, FLANGE_Z0 + 1, 0, sy * FLANGE_PCD / 2))
            for sy in (-1, 1)]
    return comp(*out)


def pino_manivela():
    """M2x12 por cima + contraporca travada sobre o disco; a biela gira entre a contraporca e a cabeca."""
    return comp(screw_z(2.0, ROD_Z0 + ROD_T + 0.2, 12.0, R_CRANK, 0, head_h=2.0), hexz(4.0, DISC_Z1, DISC_Z1 + 1.6, R_CRANK, 0))


# ----------------------------------------------------------------------------- pecas: biela (B) e raiz (R)
def biela():
    s = box(0, L_ROD, -ROD_W / 2, ROD_W / 2, ROD_Z0, ROD_Z0 + ROD_T)
    for x in (0, L_ROD):
        s = s.union(cylz(3.0, ROD_Z0, ROD_Z0 + ROD_T, x, 0)).cut(cylz(1.15, ROD_Z0 - 1, ROD_Z0 + ROD_T + 1, x, 0))
    return s


def pino_raiz():
    return cylz(1.5, SHAFT_Z0, SHAFT_Z1)


def raiz_asa():
    """Raiz da asa: grampo no pino O3, balancim de 10 mm para +X, encaixe do bordo de ataque em THETA_W."""
    s = cylz(MAST_R_LOW, ROOT_Z0, SHAFT_Z1 + 2.5).union(cylz(MAST_R_UP, SHAFT_Z1 + 2.5, ROOT_TOP))
    s = s.cut(cylz(1.5, ROOT_Z0 - 1, SHAFT_Z1))                                           # pino O3 (furo cego)
    # grampo: orelhas para -X, fenda e parafuso M2
    s = s.union(box(-9.5, -2.0, -3.5, 3.5, ROOT_Z0 + 1.5, ROOT_Z0 + 10.5))
    s = s.cut(box(-10, 0, -0.4, 0.4, ROOT_Z0 - 1, SHAFT_Z1 + 0.5))
    # Orelha de entrada livre; a oposta recebe rosca M2 direta no plastico.
    s = s.cut(cyly(1.15, -5, -0.4, -6.5, ROOT_Z0 + 6.0))
    s = s.cut(cyly(0.85, 0.4, 5, -6.5, ROOT_Z0 + 6.0))
    # balancim
    s = s.union(box(0, R_ROCKER, -3, 3, ROCK_Z0, ROCK_Z1)).union(cylz(3.0, ROCK_Z0, ROCK_Z1, R_ROCKER, 0))
    s = s.cut(cylz(1.15, ROCK_Z0 - 1, ROCK_Z1 + 1, R_ROCKER, 0))
    # encaixe das varetas (construido ao longo de +X e girado para THETA_W)
    boss = cyl(2.5, (0, 0, LE_Z), (14.5, 0, LE_Z))
    boss = boss.cut(cyl(ROD_D / 2 + 0.05, (2.0, 0, LE_Z), (15, 0, LE_Z)))                  # bordo de ataque colado com epoxi
    boss = boss.cut(cylz(ROD_D / 2 + 0.05, LE_Z - 4, LE_Z + 4, MEMB_S0, ROD_D + 0.1))     # nervura da raiz, ao lado do bordo de ataque
    s = s.union(W(boss.val().rotate(V(0, 0, 0), V(0, 0, 1), THETA_W)))
    return s


def _wing_local(parts):
    return W(cq.Compound.makeCompound([p.val().rotate(V(0, 0, 0), V(0, 0, 1), THETA_W) for p in parts]))


def _te_curve():
    """Bordo de fuga em (s, z): corda maxima de 50 mm perto de 40% da envergadura, ponta arredondada."""
    from scipy.interpolate import PchipInterpolator
    s = np.array([MEMB_S0, 30, 60, 95, 118, 132, 139, WING_SPAN])
    z = LE_Z - np.array([44, 49, WING_CHORD, 47, 38, 25, 10, 0.0])
    ss = np.linspace(MEMB_S0, WING_SPAN, 48)
    return ss, PchipInterpolator(s, z)(ss)


def _rod_segments():
    """Segmentos de vareta (p0, p1) no referencial local da asa: bordo de ataque + 3 nervuras."""
    ss, zz = _te_curve()
    f = lambda sq: float(np.interp(sq, ss, zz))
    t = ROD_D + 0.1
    return [((2.0, 0, LE_Z), (WING_SPAN, 0, LE_Z)),
            ((MEMB_S0, t, LE_Z + 2.5), (MEMB_S0, t, f(MEMB_S0))),
            ((40, t, LE_Z), (62, t, f(62))),
            ((85, t, LE_Z), (112, t, f(112)))]


def rod_lengths():
    return [float(np.linalg.norm(np.subtract(q, p))) for p, q in _rod_segments()]


def varetas():
    return _wing_local([cyl(ROD_D / 2, p, q) for p, q in _rod_segments()])


def membrana():
    ss, zz = _te_curve()
    t = ROD_D / 2
    pts = [(MEMB_S0, t, LE_Z), (WING_SPAN, t, LE_Z)] + [(float(a), t, float(b)) for a, b in zip(ss[::-1], zz[::-1])][1:]
    return _wing_local([prism(pts, (0, MEMB_T, 0))])


def pino_balancim():
    """M2x12 por baixo + porca autotravante sobre a biela."""
    pin = screw_z(2.0, ROCK_Z0, 12.0, R_ROCKER, 0, up=True, head_h=2.0)
    nut = hexz(4.0, ROD_Z0 + ROD_T + 0.2, ROD_Z0 + ROD_T + 3.0, R_ROCKER, 0).cut(cylz(1.0, ROD_Z0, ROD_Z0 + 8, R_ROCKER, 0))
    return comp(pin, nut)


def parafuso_grampo():
    return screw_y(2.0, -3.5, 8.0, -6.5, ROOT_Z0 + 6.0, pos=True)


# ----------------------------------------------------------------------------- pecas: compensacao (H, L)
def braco_servo():
    """Braco original do SG90 (um lado), em H: origem no eixo do servo, y relativo ao centro do berco."""
    y0, y1 = -CHEEK_Y1, -CHEEK_Y1 + 1.5
    s = cyly(3.5, y0, y0 + 4.0).union(box(-2.6, 2.6, y0, y1, 0, 14.5)).union(cyly(2.6, y0, y1, 0, 14.5))
    for r in (6, 8, 10, 12, 14):
        s = s.cut(cyly(0.6 if r != ARM_R else 1.0, y0 - 1, y1 + 1, 0, r))
    return s


def biela_compensacao():
    """Em L: origem no pino do braco do servo; vai ate o pino do braco do berco em x=-SERVO_DX."""
    s = box(-SERVO_DX, 0, LINK_Y0, LINK_Y1, -2.5, 2.5)
    for x in (0, -SERVO_DX):
        s = s.union(cyly(3.0, LINK_Y0, LINK_Y1, x, 0)).cut(cyly(1.15, LINK_Y0 - 1, LINK_Y1 + 1, x, 0))
    return s


def ferragens_compensacao():
    return comp(screw_y(2.0, LINK_Y0, 12.0, -SERVO_DX, 0, pos=True), screw_y(2.0, LINK_Y0, 8.0, 0, 0, pos=True))


# ----------------------------------------------------------------------------- marcadores e eletronica
def _domes(pts):
    return comp(*[W(cq.Solid.makeSphere(5.0, V(x, y, z), V(0, 0, 1), 0, 90, 360)) for x, y, z in pts])


def marcadores_plataforma():
    return _domes([(x, y, SLAB_T) for x, y in MARK_P])


def marcadores_berco():
    return _domes(MARK_C)


# placa ilhada 70 x 90 sobre a chapa, atras do suporte das dobradicas (fora da parte que inclina)
BRD = dict(x0=-128.0, x1=-58.0, y0=-45.0, y1=45.0, z0=6.0, t=1.6)


def suporte_placa():
    q = BRD
    s = box(q["x0"], q["x1"], q["y0"], q["y1"], 0, 2).cut(box(q["x0"] + 4, q["x1"] - 4, q["y0"] + 4, q["y1"] - 4, -1, 3))
    for x in (q["x0"] + 4, q["x1"] - 4):
        for y in (q["y0"] + 4, q["y1"] - 4):
            s = s.union(cylz(3.5, 0, q["z0"], x, y)).cut(cylz(0.85, 1, q["z0"] + 1, x, y))    # M2 x 8 direto na peca
    for ya, yb in ((q["y1"], q["y1"] + 12), (q["y0"] - 12, q["y0"])):                          # abas para a madeira
        s = s.union(box(-100, -86, ya, yb, 0, 2)).cut(cylz(2.2, -1, 3, -93, 0.5 * (ya + yb)))
    return s


def placa_ilhada():
    q = BRD
    s = box(q["x0"], q["x1"], q["y0"], q["y1"], q["z0"], q["z0"] + q["t"])
    for x in (q["x0"] + 4, q["x1"] - 4):
        for y in (q["y0"] + 4, q["y1"] - 4):
            s = s.cut(cylz(1.15, q["z0"] - 1, q["z0"] + q["t"] + 1, x, y))
    return s


def componentes():
    """Volumes dos componentes sobre a placa (para conferir altura e folga sob a asa)."""
    z = BRD["z0"] + BRD["t"]
    out = []
    for x in (-124.5, -101.5):                                         # ESP32 DevKit em barras femininas, USB voltada para -Y
        out.append(box(x - 1.25, x + 1.25, -38, 10, z, z + 8.5))
    out.append(box(-127, -99, -40, 12, z + 8.5, z + 10.1))
    out.append(box(-121, -105, -14, 11, z + 10.1, z + 13.3))          # modulo WROOM-32
    out.append(box(-117, -109, -43, -37, z + 10.1, z + 13.0))         # conector USB
    out.append(box(-92, -72, -38, -18, z + 8.5, z + 10.1))            # modulo TB6612FNG (ou DRV8833)
    for y in (-37, -19):
        out.append(box(-92, -72, y - 1.25, y + 1.25, z, z + 8.5))
    out.append(box(-92, -72, -8, 2, z, z + 8.0))                      # 74HCT125 no soquete DIP-14
    out.append(cylz(4.0, z, z + 12, -66, -28))                         # 100 uF junto ao driver
    out.append(cylz(5.0, z, z + 13, -66, 22))                          # 470 uF junto ao conector do servo
    out.append(box(-80, -72, 18, 26, z, z + 9))                       # barra de 3 pinos do servo
    for x in (-124, -112, -100):                                       # bornes: fonte, motor, reserva
        out.append(box(x, x + 10, 34, 42, z, z + 10))
    out.append(box(-84, -72, 34, 41, z, z + 9))                       # chave de corte
    out.append(box(-95, -89, 12, 18, z, z + 5))                       # botao
    return comp(*out)


# orientacao de impressao: (eixo, graus) aplicado antes de apoiar a peca na mesa; sem entrada = como modelada
PRINT_ROT = dict(tampa_motor=((1, 0, 0), 90), biela_compensacao=((1, 0, 0), 90), escala=((1, 0, 0), 90),
                 disco_manivela=((1, 0, 0), 180), disco_manivela_r2=((1, 0, 0), 180))


# ----------------------------------------------------------------------------- extra: cupom de tolerancias
def cupom():
    """Primeira impressao: furos de pino O2,8..3,3 e alojamentos de rolamento O5,8..6,3 (passo 0,1)."""
    s = box(0, 62, 0, 26, 0, 5)
    for i in range(6):
        s = s.cut(cylz((2.8 + 0.1 * i) / 2, -1, 6, 6 + 10 * i, 6))
        s = s.cut(cylz((5.8 + 0.1 * i) / 2, 2.5, 6, 6 + 10 * i, 18)).cut(cylz(2.0, -1, 6, 6 + 10 * i, 18))
        s = s.cut(box(4 + 10 * i, 8 + 10 * i, -1, 0.8 + 0.25 * i, -1, 6)) if i else s    # entalhes identificam a coluna
    return s


# ----------------------------------------------------------------------------- lista de pecas
PRINT, BUY, HAVE = "impressa", "comprada", "existente"
COL = dict(madeira="#c9a66b", base="#5b6b7a", plat="#3d7dca", berco="#e8862e", bat="#3aa66a", comp="#a55bd6",
           aco="#b9bec4", latao="#c9a227", servo="#2f5fb3", motor="#8d9399", pix="#3a3f45", carbono="#222222",
           filme="#9fd8ff", preto="#2b2b2b", placa="#2e7d4f", marc="#e6e6e6")


def _anchors():
    """Ponto de cada peca (no seu referencial) para onde a legenda aponta; sem entrada = centro da caixa."""
    c, s = math.cos(math.radians(THETA_W)), math.sin(math.radians(THETA_W))
    return dict(
        chapa=(-95, -85, 0), suporte_dobradica=(-13, -66, 28), dobradica_fixa_1=(-10, -HINGE_Y, HINGE_Z),
        escala=(106 * math.cos(0.26), PLAT_Y + 2, HINGE_Z + 106 * math.sin(0.26)), plataforma=(94, -64, SLAB_T),
        torre_a=(XC + 4, YC - TOWER_Y1, ZC - 12), torre_b=(XC + 7, YC + 41, ZC - 8),
        pixhawk=(PIX["x0"] + PIX["lx"] - 6, PIX["y0"] + 8, SLAB_T + PIX["foam"] + PIX["h"]),
        suporte_servo=(XC + 54.5, YC + SERVO_Y0 - SG_TAB0 + 2, SLAB_T + 12), berco=(COL_R * 0.7, Y_O4 - COL_R * 0.7, 0),
        n20=(N20_T / 2, Y_O2, 7), tampa_motor=(SAD_X, SAD_Y1 + 1.5, -6), rolamentos_raiz=(4, Y_O4 - 4, COL_TOP - 1),
        cubo_flangeado=(HUB_D / 2, 0, HUB_Z0 + 5), disco_manivela=(DISC_R * 0.7, -DISC_R * 0.7, DISC_Z1 - 3),
        pino_manivela=(R_CRANK, 0, ROD_Z0 + ROD_T + 2.2), biela=(L_ROD * 0.55, 0, ROD_Z0 + ROD_T),
        raiz_asa=(MAST_R_UP, 0, 43), pino_balancim=(R_ROCKER, 0, ROD_Z0 + ROD_T + 3),
        varetas=(105 * c, 105 * s, LE_Z), membrana=(75 * c, 75 * s, 28), braco_servo=(0, -CHEEK_Y1, 5),
        biela_compensacao=(-SERVO_DX * 0.45, LINK_Y0, 0),
        componentes=(-113, -2, BRD["z0"] + BRD["t"] + 13.3), marcadores_berco=(MARK_C[1][0], MARK_C[1][1], MARK_C[1][2] + 5),
        marcadores_plataforma=(MARK_P[2][0], MARK_P[2][1], SLAB_T + 5), suporte_placa=(-93, BRD["y0"] - 6, 2),
    )


def catalog():
    """Lista de dicts: nome, rotulo, ref (referencial), tipo, cor, forma, e opcionais massa_g, explode, alpha, ancora."""
    P, anc = [], _anchors()

    def add(nome, rotulo, ref, tipo, cor, wp, **kw):
        forma = wp.val() if len(wp.vals()) == 1 else cq.Compound.makeCompound(wp.vals())
        if nome in anc:
            kw["ancora"] = anc[nome]
        P.append(dict(nome=nome, rotulo=rotulo, ref=ref, tipo=tipo, cor=COL[cor], forma=forma, **kw))

    add("chapa", "Chapa de madeira 250 × 200", "W", HAVE, "madeira", chapa(), massa_g=0)
    add("suporte_dobradica", "Suporte elevado das dobradiças", "W", PRINT, "base", suporte_dobradica())
    for i, y in enumerate((-HINGE_Y, HINGE_Y)):
        add(f"dobradica_fixa_{i+1}", "Dobradiça", "W", BUY, "aco", dobradica_fixa(y), massa_g=4)
        add(f"dobradica_movel_{i+1}", "Dobradiça (folha móvel)", "P", BUY, "aco", dobradica_movel(y), massa_g=3)
    add("escala", "Escala 0° / ±10° / ±20°", "W", PRINT, "base", escala())
    add("batente_base", "Batente da plataforma", "W", PRINT, "base", batente_base())
    add("suporte_placa", "Suporte da placa ilhada", "W", PRINT, "base", suporte_placa())
    add("placa_ilhada", "Placa ilhada 70 × 90", "W", BUY, "placa", placa_ilhada(), massa_g=12)
    add("componentes", "ESP32, ponte H, 74HCT125, capacitores, bornes, chave e botão", "W", BUY, "preto", componentes(), massa_g=30)
    add("plataforma", "Plataforma 150 × 100 (alça, ponteiro, batentes, guias da Pixhawk)", "P", PRINT, "plat", plataforma())
    for sg, tag in ((-1, "a"), (1, "b")):
        add(f"torre_{tag}", "Torre de mancal", "P", PRINT, "plat", torre(sg), explode=(0, sg * 22, 0))
        add(f"rolamento_torre_{tag}", "Rolamento MR63ZZ (eixo do berço)", "P", BUY, "aco", rolamento_torre(sg), massa_g=0.2, explode=(0, sg * 11, 0))
        add(f"pino_berco_{tag}", "Pino Ø3 × 20 (semieixo do berço)", "C", BUY, "aco", pino_berco(sg), explode=(0, sg * 34, 0))
    add("suporte_servo", "Suporte do SG90", "P", PRINT, "plat", suporte_servo())
    add("servo_sg90", "Servo SG90", "P", BUY, "servo", servo_sg90(), massa_g=9, explode=(0, -14, 0))
    add("pixhawk", "Pixhawk 6C Mini (seta paralela à dobradiça)", "P", HAVE, "pix", pixhawk(), massa_g=42)
    add("espuma_pixhawk", "Espuma / fita dupla-face da Pixhawk", "P", BUY, "preto", espuma_pixhawk(), massa_g=1)
    add("marcadores_plataforma", "Marcadores da plataforma (laboratório)", "P", HAVE, "marc", marcadores_plataforma(), massa_g=1.5)
    add("berco", "Berço em U (braço, sela do N20 e régua de mira)", "C", PRINT, "berco", berco())
    add("tampa_motor", "Tampa da abraçadeira do N20", "C", PRINT, "berco", tampa_motor(), explode=(0, 14, 0))
    add("marcadores_berco", "Marcadores do berço (laboratório)", "C", HAVE, "marc", marcadores_berco(), massa_g=1.5)
    add("parafusos_tampa", "2 × M2 × 8 (tampa)", "C", BUY, "aco", parafusos_tampa(), explode=(0, 24, 0))
    add("n20", "Micromotor N20 100 RPM", "C", BUY, "motor", n20_corpo(), massa_g=10, explode=(0, 0, 22))
    add("rolamentos_raiz", "2 × MR63ZZ (eixo da raiz)", "C", BUY, "aco", rolamentos_raiz(), massa_g=0.4, explode=(-14, 0, 0))
    add("n20_eixo", "Eixo D Ø3 do N20", "K", BUY, "aco", n20_eixo(), massa_g=0, explode=(0, 0, 22))
    add("cubo_flangeado", "Cubo flangeado Ø3 (dimensões supostas)", "K", BUY, "latao", cubo_flangeado(), explode=(0, 0, 34))
    add("disco_manivela", "Disco de manivela r = 3,4", "K", PRINT, "bat", disco_manivela(), explode=(0, 0, 46))
    add("parafusos_disco", "2 × M2 × 12 + porcas (disco na flange)", "K", BUY, "aco", parafusos_disco(), explode=(0, 0, 58))
    add("pino_manivela", "Pino da manivela: M2 × 12 + contraporca", "K", BUY, "aco", pino_manivela(), explode=(0, 0, 70))
    add("biela", "Biela de batimento 31,62", "B", PRINT, "bat", biela(), explode=(0, 0, 56))
    add("pino_raiz", "Pino Ø3 × 30 (eixo da raiz)", "R", BUY, "aco", pino_raiz(), explode=(0, 0, 14))
    add("raiz_asa", "Raiz da asa (balancim + encaixe das varetas)", "R", PRINT, "bat", raiz_asa(), explode=(0, 0, 30))
    add("pino_balancim", "Pino do balancim: M2 × 12 + porca autotravante", "R", BUY, "aco", pino_balancim(), explode=(0, 0, 30))
    add("parafuso_grampo", "M2 × 8 do grampo da raiz", "R", BUY, "aco", parafuso_grampo(), explode=(0, 0, 30))
    add("varetas", "Varetas de carbono Ø0,8 (bordo de ataque e nervuras)", "R", BUY, "carbono", varetas(), explode=(0, 0, 30))
    add("membrana", "Membrana PET/Mylar, pendurada na vertical", "R", BUY, "filme", membrana(), massa_g=0.15, explode=(0, 0, 30), alpha=0.55)
    add("braco_servo", "Braço original do SG90", "H", BUY, "servo", braco_servo(), massa_g=0.3, explode=(0, -24, 0))
    add("biela_compensacao", "Biela de compensação 40", "L", PRINT, "comp", biela_compensacao(), explode=(0, -34, 0))
    add("ferragens_compensacao", "2 × M2 (biela de compensação)", "L", BUY, "aco", ferragens_compensacao(), explode=(0, -46, 0))
    return P


EXTRA_PRINTS = dict(disco_manivela_r2=lambda: disco_manivela(R_CRANK_ALT), cupom_tolerancias=cupom)
