"""Gera o modelo: verificacoes (cinematica, folgas, batentes, massa) + STEP + STL + malhas para o visualizador.
Uso: ../../.venv/bin/python build.py"""
import base64, json, math, os, sys, time
import numpy as np
import cadquery as cq
import trimesh
from OCP.gp import gp_Trsf
import bancada as b

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "out")
os.makedirs(os.path.join(OUT, "stl"), exist_ok=True)
t0 = time.time()
parts = b.catalog()
by = {p["nome"]: p for p in parts}
print(f"{len(parts)} pecas modeladas em {time.time()-t0:.1f}s")

# ----------------------------------------------------------------------------- malhas
for p in parts:
    bb = p["forma"].BoundingBox()
    size = max(bb.xlen, bb.ylen, bb.zlen)
    v, f = p["forma"].tessellate(0.03 if size < 60 else 0.08, 0.25)
    p["V"] = np.array([(q.x, q.y, q.z) for q in v], dtype=np.float32)
    p["F"] = np.array(f, dtype=np.uint32)
    p["mesh"] = trimesh.Trimesh(p["V"].astype(float), p["F"], process=False)
    p["bbox"] = [round(x, 2) for x in (bb.xlen, bb.ylen, bb.zlen)]
print(f"malhas: {sum(len(p['F']) for p in parts)} triangulos")

# ----------------------------------------------------------------------------- 1. cinematica
psis = np.arange(0, 360, 0.5)
rho = np.array([b.fourbar(q)[2] for q in psis])
phi = 90.0 - rho                                    # angulo do balancim medido a partir da linha O2->O4 (convencao do documento)
trans = []
for q in psis:
    A, B, _ = b.fourbar(q); o4 = np.array([0, b.Y_O4])
    u, w = A - B, o4 - B
    trans.append(math.degrees(math.acos(np.dot(u, w) / np.linalg.norm(u) / np.linalg.norm(w))))
b.R_CRANK_ACTIVE[0] = b.R_CRANK_ALT
rho_alt = np.array([b.fourbar(q)[2] for q in psis])
b.R_CRANK_ACTIVE[0] = b.R_CRANK
rep = {"cinematica": dict(batimento_min=round(float(phi.min()), 2), batimento_max=round(float(phi.max()), 2),
                          curso=round(float(phi.max() - phi.min()), 2), transmissao_min=round(min(trans), 1),
                          transmissao_max=round(max(trans), 1), curso_disco_r2=round(float(rho_alt.max() - rho_alt.min()), 2),
                          varrido_ponta_mm=round(2 * b.WING_SPAN * math.sin(math.radians((phi.max() - phi.min()) / 2)), 1))}

# ----------------------------------------------------------------------------- 2. folgas (FCL, distancia minima entre malhas)
G = dict(
    ASA=["varetas", "membrana"],
    RAIZ=["raiz_asa", "parafuso_grampo"],
    PINO_BAL=["pino_balancim"],
    PINO_MAN=["pino_manivela"],
    BIELA=["biela"],
    MANIV=["disco_manivela", "cubo_flangeado", "parafusos_disco"],
    BERCO=["berco", "tampa_motor", "parafusos_tampa", "n20", "marcadores_berco"],
    LINK=["biela_compensacao", "ferragens_compensacao"],
    TORRES=["torre_a", "torre_b"],
    PLAT=["plataforma", "torre_a", "torre_b", "suporte_servo", "servo_sg90", "pixhawk", "espuma_pixhawk", "marcadores_plataforma",
          "dobradica_movel_1", "dobradica_movel_2"],
    ELETR=["suporte_placa", "placa_ilhada", "componentes"],
    FIXO=["chapa", "suporte_dobradica", "dobradica_fixa_1", "dobradica_fixa_2", "escala", "batente_base"],
    FIXO_SEM_DOBR=["chapa", "suporte_dobradica", "escala", "batente_base", "suporte_placa", "placa_ilhada", "componentes"],
)
G["MOVEL_BERCO"] = G["BERCO"] + G["MANIV"] + G["BIELA"] + G["RAIZ"] + G["PINO_BAL"] + G["PINO_MAN"]
G["MANIV_BERCO"] = G["MANIV"] + G["BERCO"]
G["TUDO_NA_PLAT"] = [n for n in G["PLAT"] if not n.startswith("dobradica")] + G["MOVEL_BERCO"] + G["ASA"] + G["LINK"] + ["braco_servo"]


def manager(names, pose):
    m = trimesh.collision.CollisionManager()
    for n in names:
        m.add_object(n, by[n]["mesh"], pose[by[n]["ref"]])
    return m


def sweep(ga, gb, states):
    """Menor distancia entre os grupos ga e gb em todos os estados. Retorna (dist, par, estado)."""
    best = (1e9, None, None)
    for st in states:
        pose = b.poses(**st)
        ma, mb = manager(G[ga], pose), manager(G[gb], pose)
        hit, names = ma.in_collision_other(mb, return_names=True)
        if hit:
            return (0.0, sorted(names)[0], st)
        d, pair = ma.min_distance_other(mb, return_names=True)
        if d < best[0]:
            best = (d, pair, st)
    return best


PSI = list(range(0, 360, 15))
S_psi = [dict(psi=q) for q in PSI]
S_gamma = [dict(psi=q, beta=0.0, gamma=g) for q in PSI[::2] for g in (-20, -10, 0, 10, 20)]
S_world = [dict(psi=q, beta=be, comp=c) for q in PSI[::3] for be in (-20, 0, 20) for c in (True, False)]
rep["amostragem_folgas"] = dict(
    manivela_graus=PSI,
    estados_locais=len(S_psi),
    estados_berco=len(S_gamma),
    estados_mundo=len(S_world),
    observacao="Amostragem discreta de malhas; nao prova ausencia de colisao entre estados nem montagem fisica.",
)
rep["montagem_mecanica"] = dict(
    liberada_para_lote=False,
    bloqueios=[
        "Retencao axial positiva dos eixos e dos quatro MR63ZZ nao definida; pinos lisos sem ombros ou travas.",
        "Raiz a 0,5 mm da coluna sem espacador que apoie apenas o anel interno; grampo nao retém o eixo no berco.",
        "Confirmar medidas do cubo, N20, SG90, dobradicas e ajustes reais do cupom antes do lote.",
        "Confirmar fixacao e folga axial das juntas M2 da compensacao; ferragens modeladas sem todas as porcas/arruelas.",
        "Protetor da manivela e fixacao positiva dos marcadores nao modelados.",
        "Validar suportes e orientacoes no fatiador, especialmente balancim e encaixe da raiz.",
    ],
)
checks = [
    ("Asa x berco/motor", "ASA", "BERCO", S_psi),
    ("Asa x manivela/cubo", "ASA", "MANIV", S_psi),
    ("Asa x biela de batimento", "ASA", "BIELA", S_psi),
    ("Asa x plataforma, torres, servo, Pixhawk (berco de -20 a +20)", "ASA", "PLAT", S_gamma),
    ("Asa x biela de compensacao", "ASA", "LINK", S_gamma),
    ("Asa x chapa, suporte e escala (base +-20, compensacao ligada e desligada)", "ASA", "FIXO", S_world),
    ("Asa x eletronica sobre a chapa (base +-20, compensacao ligada e desligada)", "ASA", "ELETR", S_world),
    ("Biela x disco, cubo e parafusos do disco (contraporca de 1,6 + 0,2 de projeto)", "BIELA", "MANIV", S_psi),
    ("Biela x raiz da asa (arruela de 0,5 de projeto)", "BIELA", "RAIZ", S_psi),
    ("Pino do balancim (cabeca/porca) x disco, cubo, berco", "PINO_BAL", "MANIV_BERCO", S_psi),
    ("Pino da manivela (cabeca) x raiz da asa", "PINO_MAN", "RAIZ", S_psi),
    ("Biela x berco/motor", "BIELA", "BERCO", S_psi),
    ("Raiz da asa x berco (0,5 sobre a coluna, de projeto)", "RAIZ", "BERCO", S_psi),
    ("Raiz da asa x manivela/cubo", "RAIZ", "MANIV", S_psi),
    ("Manivela/cubo x berco/motor (0,5 sobre a caixa de reducao, de projeto)", "MANIV", "BERCO", S_psi),
    ("Conjunto do berco x plataforma, torres, servo (berco de -20 a +20; 1,3 nos batentes e 1,5 nas torres, de projeto)", "MOVEL_BERCO", "PLAT", S_gamma),
    ("Biela de compensacao x torres", "LINK", "TORRES", S_gamma),
    ("Tudo que inclina x chapa, suporte, escala (base +-20, comp. ligada e desligada; ponteiro a 1,5 da escala, de projeto)", "TUDO_NA_PLAT", "FIXO_SEM_DOBR", S_world),
]
rep["folgas"] = []
for label, ga, gb, st in checks:
    d, pair, s = sweep(ga, gb, st)
    rep["folgas"].append(dict(verificacao=label, folga_min_mm=round(float(d), 2), entre=list(pair) if pair else None, estado=s))
    print(f"  {d:7.2f} mm  {label}  [{' x '.join(pair) if pair else '-'} @ {s}]")


# ----------------------------------------------------------------------------- 3. batentes
def first_contact(ga, gb, key, sign, other=None, hi=40.0, step=0.5):
    """Primeiro angulo em que ga encosta em gb: varre de 0 para cima e refina por bissecao."""
    def hit(a):
        pose = b.poses(psi=0.0, **{key: sign * a}, **(other or {}))
        return manager(G[ga], pose).in_collision_other(manager(G[gb], pose))
    a = 0.0
    while a < hi and not hit(a):
        a += step
    if a >= hi:
        return None
    lo, up = a - step, a
    for _ in range(10):
        mid = 0.5 * (lo + up)
        lo, up = (lo, mid) if hit(mid) else (mid, up)
    return round(up, 1)


G["_BERCO1"] = ["berco"]; G["_PLAT1"] = ["plataforma"]; G["_STOP"] = ["batente_base"]; G["_ESC"] = ["escala"]
rep["batentes"] = dict(
    berco_pos=first_contact("_BERCO1", "_PLAT1", "gamma", +1, dict(beta=0.0)),
    berco_neg=first_contact("_BERCO1", "_PLAT1", "gamma", -1, dict(beta=0.0)),
    plataforma_para_baixo=first_contact("_PLAT1", "_STOP", "beta", -1, dict(comp=False)),
    plataforma_para_cima=first_contact("_PLAT1", "_ESC", "beta", +1, dict(comp=False)),
    borda_livre_a_menos20_mm=round(b.HINGE_Z - b.PLAT_X1 * math.sin(math.radians(20)), 1),
)

# ----------------------------------------------------------------------------- 4. massa e centro de massa do conjunto que o servo move
RHO = {b.PRINT: 1.24e-3 * 0.6, "aco": 7.85e-3, "latao": 8.5e-3, "carbono": 1.6e-3}   # g/mm3; PLA com ~60% de preenchimento efetivo
INV = {v: k for k, v in b.COL.items()}
pose0 = b.poses()
Cinv = np.linalg.inv(pose0["C"])
tot, mom, rows = 0.0, np.zeros(3), []
for p in parts:
    if "massa_g" in p:
        m = p["massa_g"]
    elif p["tipo"] == b.PRINT:
        m = p["forma"].Volume() * RHO[b.PRINT]
    else:
        m = p["forma"].Volume() * RHO.get(INV[p["cor"]], 7.85e-3)
    p["massa"] = round(float(m), 2)
    if p["ref"] in ("C", "K", "R", "B"):
        c = cq.Shape.centerOfMass(p["forma"])
        cw = pose0[p["ref"]] @ np.array([c.x, c.y, c.z, 1.0])
        cc = (Cinv @ cw)[:3]
        tot += m; mom += m * cc; rows.append((p["nome"], round(float(m), 2), [round(float(x), 1) for x in cc]))
cm = mom / tot
arm = math.hypot(cm[0], cm[2])
tq = tot / 1000.0 * (abs(cm[2]) * math.sin(math.radians(20)) + abs(cm[0]) * math.cos(math.radians(20))) / 10.0   # kgf.cm a 20 graus
rep["berco_massa"] = dict(massa_g=round(float(tot), 1), cm_x=round(float(cm[0]), 2), cm_y=round(float(cm[1]), 2),
                          cm_z=round(float(cm[2]), 2), torque_estatico_20graus_kgfcm=round(float(tq), 4),
                          sg90_bloqueio_kgfcm=1.8, itens=rows)

# ----------------------------------------------------------------------------- 4b. vareta unica: comprimento e rigidez do bordo de ataque
rods = b.rod_lengths()
per_wing = sum(rods)
need = 2 * per_wing + rods[0]                       # duas asas com membrana (uma reserva) + a haste simples do ensaio
E_CARB, L_FREE = 120e3, b.WING_SPAN - 14.5         # MPa (vareta pultrudada, tipico); balanco a partir do encaixe
def tip_sag(d):
    w = (math.pi * d * d / 4 * 1.6e-3 + (0.15 + 0.1) / L_FREE) * 9.81e-3      # N/mm: vareta + membrana e nervuras
    return w * L_FREE**4 / (8 * E_CARB * math.pi * d**4 / 64)
v_tip = 2 * math.pi * 1.0 * math.radians(rep["cinematica"]["curso"] / 2) * b.WING_SPAN / 1000
rep["asa"] = dict(vareta_d=b.ROD_D, comprimentos_mm=[round(x, 1) for x in rods], por_asa_mm=round(per_wing), total_mm=round(need),
                  flecha_ponta_peso_proprio_mm=round(tip_sag(b.ROD_D), 2), flecha_com_d1_mm=round(tip_sag(1.0), 2),
                  velocidade_ponta_1hz_m_s=round(v_tip, 2),
                  forca_aerodinamica_1hz_gf=round(0.5 * 1.2 * v_tip**2 * 2.0 * (b.WING_SPAN * b.WING_CHORD * 0.8e-6) / 3 / 9.81e-3, 3))

# ----------------------------------------------------------------------------- 4c. lista de compras tirada do modelo
A = rep["asa"]
rows_bom = [
    ("Micromotor N20 6 V, 100 RPM, eixo D Ø3", "1", "2", "o segundo é reserva, como no documento"),
    ("Servo SG90 analógico de posição", "1", "1 a 2", "os parafusos das abas e o braço vêm com o servo"),
    ("Cubo flangeado para eixo Ø3", "1", "1", "o modelo supõe flange Ø22 com furos em Ø16: medir o comprado e ajustar FLANGE_* em cad/bancada.py"),
    ("Rolamento MR63ZZ 3 × 6 × 2,5", "4", "6", "2 nas torres e 2 na raiz, inseridos após imprimir; retenção axial ainda não definida, não são print-in-place"),
    ("Pino liso de aço Ø3 × 20", "2", "3", "semieixos do berço; ajuste e retenção axial pendentes, não comprar como solução já validada"),
    ("Pino liso de aço Ø3 × 30", "1", "2", "eixo da raiz sem trava axial no modelo; definir retenção antes da compra final"),
    ("Parafuso M2 × 8", "8", "12", "2 na tampa do N20, 1 no grampo da raiz (rosca direta na orelha oposta), 1 no braço do servo, 4 na placa ilhada"),
    ("Parafuso M2 × 12", "5", "10", "2 no disco, 1 pino da manivela, 1 pino do balancim, 1 no braço do berço"),
    ("Porca M2 comum / autotravante / arruela M2", "4 / 1 / 4", "10 / 4 / 10", "M2 × 16 não é usado"),
    ("Parafuso M3 × 10 + porca M3", "10 + 10", "15 + 15", "4 nas torres, 2 no suporte do servo, 4 nas dobradiças; M3 × 16, 20 e 25 não são usados"),
    ("Dobradiça pequena (folha de ~25 × 16) com parafusos", "2", "2", "os parafusos próprios prendem as folhas no suporte impresso"),
    ("Parafuso de madeira ~3,5 × 16, ou grampos C", "6", "6", "2 no suporte das dobradiças, 2 na escala, 2 no suporte da placa"),
    (f"Vareta de carbono Ø{b.ROD_D:g} mm".replace(".", ","), f"{A['por_asa_mm']} mm por asa",
     f"{math.ceil(A['total_mm'] * 1.3 / 1000)} × 1 m", f"diâmetro único: {A['total_mm']} mm para 2 asas + a haste simples; Ø0,5 e Ø1,0 saem da lista"),
    ("Filme PET/Mylar ~12 µm, A4", "1 asa", "1 folha", "uma folha dá mais de 4 asas de 140 × 50"),
    ("Fita fina + epóxi de duas partes", "-", "1 de cada", "como no documento"),
    ("Fita dupla-face de espuma ~3 mm", "1 pedaço", "1", "fixa a Pixhawk 6C Mini entre as guias da plataforma"),
    ("Placa ilhada de ~70 × 90 mm", "1", "1", "a 'placa ilhada' do documento, neste tamanho; o suporte impresso tem furos a 4 mm dos cantos"),
    ("Chicote JST-GH de 6 vias (TELEM1) e cabo USB-C de dados", "1 + 1", "0 se vieram na caixa", "TELEM1 tem TX/RX em 3,3 V: liga direto no ESP32; não ligar o pino de +5 V"),
]
md = ["# Lista de compras mecânica (gerada por cad/build.py a partir do modelo 3D)", "",
      "Lista nominal, não liberação de montagem: faltam definir retenção axial dos eixos/rolamentos e proteção da manivela. Conferir as pendências mecânicas no README antes da compra final.", "",
      "| Item | Usado no modelo | Comprar | Observação |", "|---|---:|---:|---|"]
md += [f"| {a} | {u} | {c} | {o} |" for a, u, c, o in rows_bom]
md += ["", "Eletrônica (ESP32, ponte H, 74HCT125, fonte, capacitores, comandos e fiação): quantidades da seção 1 do documento; ligações em eletrica/ligacoes.md.", "",
       "## Impressão 3D", "", "Imprimir 2 × raiz_asa (uma leva a haste simples, a outra a asa com membrana) e 2 × biela (uma reserva).", "",
       "| Arquivo (out/stl) | Caixa (mm) | Massa estimada (g) |", "|---|---|---:|"]
open(os.path.join(OUT, "..", "lista_de_compras.md"), "w", encoding="utf-8").write("\n".join(md) + "\n")

# ----------------------------------------------------------------------------- 5. exportacao
def loc(m):
    t = gp_Trsf(); t.SetValues(*[float(x) for x in m[:3, :].flatten()]); return cq.Location(t)


assy = cq.Assembly(name="bancada_asa_batente")
for p in parts:
    assy.add(p["forma"], name=p["nome"], loc=loc(pose0[p["ref"]]), color=cq.Color(*[int(p["cor"][i:i + 2], 16) / 255 for i in (1, 3, 5)], p.get("alpha", 1.0)))
assy.save(os.path.join(OUT, "bancada.step"))

def on_bed(name, shape):
    """Peca na orientacao de impressao, apoiada em z=0 no canto da mesa."""
    rot = b.PRINT_ROT.get(name)
    if rot:
        shape = shape.rotate(cq.Vector(0, 0, 0), cq.Vector(*rot[0]), rot[1])
    bb = shape.BoundingBox()
    return shape.translate(cq.Vector(-bb.xmin, -bb.ymin, -bb.zmin)), [round(x, 1) for x in (bb.xlen, bb.ylen, bb.zlen)]


prints = []
todo = [(p["nome"], p["rotulo"], p["forma"], p["massa"]) for p in parts if p["tipo"] == b.PRINT]
todo += [(n, n, fn().val(), round(fn().val().Volume() * RHO[b.PRINT], 2)) for n, fn in b.EXTRA_PRINTS.items()]
for nome, rotulo, forma, massa in todo:
    shape, caixa = on_bed(nome, forma)
    cq.exporters.export(cq.Workplane("XY").newObject([shape]), os.path.join(OUT, "stl", nome + ".stl"), tolerance=0.02, angularTolerance=0.2)
    prints.append(dict(arquivo=nome + ".stl", peca=rotulo, caixa_mm=caixa, massa_g=massa))
rep["impressao"] = prints
with open(os.path.join(OUT, "..", "lista_de_compras.md"), "a", encoding="utf-8") as fh:
    fh.write("\n".join(f"| {r['arquivo']} | {' x '.join(f'{x:g}' for x in r['caixa_mm'])} | {r['massa_g']:.1f} |" for r in prints))
    fh.write(f"\n\nTotal estimado de PLA: {sum(r['massa_g'] for r in prints):.0f} g (60 % de preenchimento efetivo).\n")

enc = lambda a: base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()
model = dict(
    params={k: getattr(b, k) for k in ("D_GROUND", "R_CRANK", "L_ROD", "R_ROCKER", "HINGE_Z", "XC", "YC", "ZC", "Y_O2", "Y_O4",
                                        "SERVO_DX", "ARM_R", "THETA_W", "LE_Z", "WING_SPAN", "SLAB_T", "HP", "TILT_MAX")},
    parts=[dict(nome=p["nome"], rotulo=p["rotulo"], ref=p["ref"], tipo=p["tipo"], cor=p["cor"], alpha=p.get("alpha", 1.0),
                explode=list(p.get("explode", (0, 0, 0))), ancora=list(p["ancora"]) if "ancora" in p else None,
                V=enc(p["V"]), F=enc(p["F"])) for p in parts],
)
json.dump(model, open(os.path.join(OUT, "modelo.json"), "w"))
json.dump(rep, open(os.path.join(OUT, "relatorio.json"), "w"), indent=1, ensure_ascii=False, default=str)
print(json.dumps({k: v for k, v in rep.items() if k not in ("folgas", "impressao")}, indent=1, ensure_ascii=False, default=str))
for r in prints:
    print(f"  {r['arquivo']:32s} {str(r['caixa_mm']):24s} {r['massa_g']:6.1f} g")
print(f"ok em {time.time()-t0:.1f}s")
