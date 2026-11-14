# Bancada de compensação de inclinação de uma asa batente

Projeto eletromecânico para a disciplina **SEM0544 · Sistemas Embarcados**. O plano de 14 dias e as restrições estão em [`Bancada_de_Asa_Batente.md`](Bancada_de_Asa_Batente.md).

A bancada mede quanto o plano de batimento de uma asa se afasta da horizontal quando a base é inclinada manualmente em até ±20°. A **Pixhawk 6C Mini** mede a inclinação da base, o **ESP32** calcula a compensação e o **SG90** gira o berço no sentido contrário por um paralelogramo. Um **N20** de 100 RPM aciona o quatro barras da asa sobre o próprio berço. A asa fica em pé: o bordo de ataque varre um plano horizontal de 42° e a membrana de Mylar pende na vertical.

## Arquivos principais

| Caminho | O que é |
|---|---|
| [`bancada_3d.html`](bancada_3d.html) | Visualizador 3D interativo (abre offline com duplo clique): controles de inclinação da base, compensação, manivela e vista explodida |
| [`vistas/`](vistas) | Cinco pranchas PNG: visão geral, compensação a ±20°, três vistas em escala com cotas, mecanismo e vista explodida |
| [`lista_de_compras.md`](lista_de_compras.md) | Lista de compras mecânica e tabela de impressão 3D geradas a partir do modelo |
| [`out/bancada.step`](out/bancada.step) | Montagem 3D completa em STEP |
| [`out/stl/`](out/stl) | 16 arquivos STL já orientados para a mesa da impressora (incluindo o disco de raio 2,0 mm e o cupom de tolerâncias) |
| [`out/relatorio.json`](out/relatorio.json) | Relatório das verificações automáticas: cinemática, folgas mínimas, batentes, massa e centro de massa |
| [`eletrica/esquema_ligacoes.png`](eletrica/esquema_ligacoes.png), [`eletrica/ligacoes.md`](eletrica/ligacoes.md) | Esquema e tabelas de ligação (TB6612FNG e alternativa DRV8833), parâmetros da Pixhawk e passagem dos cabos |
| [`firmware/bancada/`](firmware/bancada) | Firmware do ESP32 (`bancada.ino` e `mavlink_min.h`): MAVLink 2 a 50 Hz, compensação, rampa do N20, supervisão de 100 ms, calibração gravada na flash e registro CSV |
| [`firmware/teste/`](firmware/teste) | Teste no computador do parser MAVLink contra o `pymavlink` |
| [`cad/`](cad) | Modelo paramétrico em CadQuery (`bancada.py`), verificações e exportação (`build.py`), gerador do visualizador (`make_viewer.py`) e das pranchas (`render.py`) |
| [`sim/sim.py`](sim/sim.py) | Simulação preliminar do quatro barras e da resposta do servo |

## Resumo das verificações do modelo

- **Quatro barras:** curso de 67,8° a 109,8° (42,0°), ângulo de transmissão de 52° a 91°; com o disco de raio 2,0 mm o curso é de 24,3°.
- **Folgas mínimas em todo o curso (36 ângulos da manivela × inclinações de −20° a +20°):**
  - asa → berço e motor: 5,6 mm; asa → plataforma, torres, servo e Pixhawk: 5,8 mm; asa → chapa, suporte e escala: 10,8 mm; asa → eletrônica sobre a chapa: 41,0 mm;
  - biela de compensação → torres: 1,4 mm; berço → plataforma e torres: 1,3 mm.
- **Batentes mecânicos:** berço em ±25,8°; plataforma em −22,5° (batente sobre a chapa) e +22,2° (dente na escala). A −20° a borda livre fica a 12,9 mm da chapa.
- **Conjunto que o servo gira:** 48,9 g, centro de massa 9,1 mm acima do eixo; torque estático a 20° de 0,016 kgf·cm (bloqueio do SG90: 1,8 kgf·cm).
- **Vareta única de carbono Ø0,8 mm:** 288 mm por asa (715 mm para duas asas e a haste simples); flecha na ponta por peso próprio estimada em 0,35 mm.
- **Impressão 3D:** 16 peças, 193 g de PLA estimados (60 % de preenchimento efetivo). Todas as peças apoiam em `z = 0` sem precisar de suporte nas janelas nem sob a plataforma.

## Antes de imprimir o lote inteiro

1. **Medir o cubo flangeado real, o N20, o SG90 e as dobradiças.** As dimensões dessas peças compradas em `cad/bancada.py` (`HUB_*`, `FLANGE_*`, `N20_*`, `SG_*`) são típicas de catálogo; se o cubo comprado tiver outra flange ou outro círculo de furação, ajustar `FLANGE_D` e `FLANGE_PCD` e rodar `cad/build.py`.
2. **Imprimir primeiro `out/stl/cupom_tolerancias.stl`.** Testar o pino Ø3 e o rolamento MR63ZZ nos furos de 2,8 a 3,3 mm e de 5,8 a 6,3 mm e ajustar `FIT` em `cad/bancada.py` se necessário.
3. **Calibrar o servo com a biela de compensação solta** (`n`, `g`, `d` e `w` pela serial USB) antes de parafusar a biela no berço.

## Como regerar tudo

```bash
# modelo 3D, verificações, STEP, STLs, lista de compras, visualizador e pranchas
.venv/bin/python cad/build.py
.venv/bin/python cad/make_viewer.py
.venv/bin/python cad/render.py

# esquema elétrico
.venv/bin/python eletrica/esquema.py

# teste do parser MAVLink no computador e compilação do firmware para o ESP32
.venv/bin/python firmware/teste/run_teste.py
arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all firmware/bancada
```
