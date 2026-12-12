# Bancada de compensação de inclinação de uma asa batente

Projeto eletromecânico para a disciplina **SEM0544 · Sistemas Embarcados**. O plano de 14 dias e as restrições estão em [`Bancada_de_Asa_Batente.md`](Bancada_de_Asa_Batente.md).

A bancada mede quanto o plano de batimento de uma asa se afasta da horizontal quando a base é inclinada manualmente em até ±20°. A **Pixhawk 6C Mini** mede a inclinação da base, o **ESP32** calcula a compensação e o **SG90** gira o berço no sentido contrário por um paralelogramo. Um **N20** de 100 RPM aciona o quatro barras da asa sobre o próprio berço. A asa fica em pé: o bordo de ataque varre um plano horizontal de 42° e a membrana de Mylar pende na vertical.

**Estado (04/12/2026): montada e funcionando em bancada.** A compensação com o SG90 e o N20 operam juntos, com a Pixhawk. O neutro e o ganho do servo foram calibrados com o OptiTrack; o erro angular do berço em operação ainda não foi medido, a retenção axial continua pendente e o curso de compensação é assimétrico (−15° a +20°).

## Entrega final

- [Relatório técnico](Relatorio_SEM0544.pdf), com o código-fonte nos apêndices (fonte LaTeX em [`relatorio/`](relatorio))
- [Slides em PDF](<Sistemas Embarcados _ Bancada de asa batente — entrega final.pdf>)
- [Diagrama elétrico da montagem](eletrica/esquema_ligacoes.png)

**Montagem usada:** TB6612FNG; Pixhawk em GPIO26 (RX) e GPIO25 (TX) a 460.800 baud; SG90 direto no GPIO13, sem 74HCT125; N20 em GPIO17, 18, 5 e 21; fonte de 5 V / 2 A para motor e servo; GND comum. **Ligar o ESP32 antes da fonte e desligar a fonte antes do ESP32.** A demonstração roda a versão FreeRTOS (`firmware/bancada_rt`, `USE_RTOS 1`), que liga a compensação e o N20 sozinha, após 5 s de atitude estável.

**Sequencial × FreeRTOS** (ensaio em loopback, carga de 15 ms a cada 23 ms, prazo de 5 ms): o superloop perdeu 47,8 % dos prazos e o FreeRTOS, nenhum. Medidas em [`firmware/bancada_rt/`](firmware/bancada_rt).

## A bancada e o beija-flor

Na prancha [`vistas/6_beija_flor.png`](vistas/6_beija_flor.png), cada referência real fica à esquerda e o modelo da bancada, à direita. São quatro comparações: o beija-flor pairando com o corpo inclinado e o plano de batimento horizontal, ao lado da base a +20° com a compensação ligada e desligada; o esqueleto da asa, ao lado da asa de carbono e Mylar; o mecanismo de asa batente de Leys et al. (2016), ao lado do N20 com o quatro barras; e o Nano Hummingbird, ao lado da bancada inteira. Cada comparação diz o que é semelhante e o que é diferente, e uma tabela compara frequência e amplitude do batimento. As fontes e licenças das imagens estão em [`vistas/referencias/CREDITOS.md`](vistas/referencias/CREDITOS.md).

![Comparação com o beija-flor](vistas/6_beija_flor.png)

Renders sem anotações em [`vistas/renders/`](vistas/renders): perspectiva da bancada, mecanismo de batimento, compensação com a base a +20° e vista frontal da asa.

## Arquivos principais

| Caminho | O que é |
|---|---|
| [`bancada_3d.html`](bancada_3d.html) | Visualizador 3D interativo (abre offline com duplo clique): controles de inclinação da base, compensação, manivela e vista explodida |
| [`vistas/`](vistas) | Seis pranchas PNG: visão geral, compensação a ±20°, três vistas em escala com cotas, mecanismo, vista explodida e comparação com o beija-flor; renders sem anotações em `vistas/renders/` |
| [`lista_de_compras.md`](lista_de_compras.md) | Lista de compras mecânica e tabela de impressão 3D geradas a partir do modelo |
| [`out/bancada.step`](out/bancada.step) | Montagem 3D completa em STEP |
| [`out/stl/`](out/stl) | 16 arquivos STL já orientados para a mesa da impressora (incluindo o disco de raio 2,0 mm e o cupom de tolerâncias) |
| [`out/relatorio.json`](out/relatorio.json) | Relatório das verificações automáticas: cinemática, folgas mínimas, batentes, massa e centro de massa |
| [`eletrica/esquema_ligacoes.png`](eletrica/esquema_ligacoes.png), [`eletrica/ligacoes.md`](eletrica/ligacoes.md) | O PNG mostra a montagem final. O `ligacoes.md` descreve o projeto anterior (pinos, 74HCT125, baud) e está desatualizado |
| [`firmware/bancada/`](firmware/bancada) | Primeiro firmware do ESP32, um superloop validado em bancada (`bancada.ino` e `mavlink_min.h`): MAVLink 2 a 50 Hz, compensação, rampa do N20, supervisão de 100 ms, calibração gravada na flash e registro CSV |
| [`firmware/bancada_rt/`](firmware/bancada_rt) | Firmware da demonstração: versões sequencial e FreeRTOS com instrumentação (`USE_RTOS`), script de medição, resultados e log do ensaio em bancada |
| [`firmware/teste/`](firmware/teste) | Regressões do controle com adaptadores de I/O para os dois drivers e teste do parser MAVLink contra `pymavlink`; não substituem ensaio de hardware |
| [`cad/`](cad) | Modelo paramétrico em CadQuery (`bancada.py`), verificações e exportação (`build.py`), gerador do visualizador (`make_viewer.py`) e das pranchas (`render.py`) |
| [`sim/sim.py`](sim/sim.py) | Simulação preliminar do quatro barras e da resposta do servo |

## Resumo das verificações do modelo

Valores do modelo nominal, não de ensaio físico.

- **Quatro barras:** curso de 67,8° a 109,8° (42,0°), ângulo de transmissão de 52° a 91°; com o disco de raio 2,0 mm o curso é de 24,3°.
- **Folgas mínimas amostradas (não uma prova de todo o curso):** `cad/build.py` usa 24 posições da manivela a cada 15° para verificações locais; 12 posições a cada 30° × cinco inclinações do berço (−20°, −10°, 0°, +10°, +20°); e oito posições a cada 45° × três inclinações da plataforma (−20°, 0°, +20°), com compensação ligada/desligada, para o mundo fixo. Valores do relatório regenerado:
  - asa → berço e motor: 5,6 mm; asa → plataforma, torres, servo e Pixhawk: 5,8 mm; asa → chapa, suporte e escala: 10,8 mm; asa → eletrônica sobre a chapa: 41,0 mm;
  - biela de compensação → torres: 1,4 mm; berço → plataforma e torres: 1,3 mm.
- **Batentes mecânicos:** berço em ±25,8°; plataforma em −22,5° (batente sobre a chapa) e +22,2° (dente na escala). A −20° a borda livre fica a 12,9 mm da chapa.
- **Conjunto que o servo gira:** 49,0 g, centro de massa 9,1 mm acima do eixo; torque estático a 20° de 0,0162 kgf·cm (bloqueio do SG90: 1,8 kgf·cm).
- **Vareta única de carbono Ø0,8 mm:** 288 mm por asa (715 mm para duas asas e a haste simples); flecha na ponta por peso próprio estimada em 0,35 mm.
- **Impressão 3D:** os 16 STLs regenerados passaram na verificação de malha fechada, orientação consistente, volume positivo e componente único. Massa estimada: 193 g de PLA (60 % de preenchimento efetivo). Isso não garante impressão sem suporte: conferir no fatiador os balanços do balancim, das orelhas e do encaixe da raiz, furos horizontais e pontes, além de adesão e resistência entre camadas.
- **Firmware:** regressões de controle passaram para TB6612FNG e DRV8833; parser aceitou as 400 atitudes válidas e rejeitou 40 quadros com CRC corrompido, sem perdas nem dados indevidos. Compilação para `esp32:esp32:esp32`, core 2.0.6, concluída. Esses resultados são anteriores à montagem e à calibração em bancada.

## Recomendações para reimprimir ou remontar

1. **Medir o cubo flangeado real, o N20, o SG90 e as dobradiças.** As dimensões em `cad/bancada.py` (`HUB_*`, `FLANGE_*`, `N20_*`, `SG_*`) são nominais. Confirmar flange Ø22, círculo de furos Ø16, espessura, furos, prisioneiro, alcance do eixo D e acesso à ferramenta; ajustar o CAD antes de comprar/imprimir o conjunto definitivo. Confirmar também folha, posição dos furos e altura do eixo das dobradiças.
2. **Conferir a Pixhawk Model A confirmada pelo usuário.** O CAD representa a **Model A atual, 54,3 × 39 × 17,5 mm**; a A antiga mede 53,3 × 39 × 16,2 mm ([Holybro](https://docs.holybro.com/autopilot/pixhawk-6c-mini/technical-specification)). Conferir dimensões reais, guias, espuma, conectores, saída e folga dos cabos; a confirmação de Model A não substitui essa medição.
3. **Imprimir primeiro `out/stl/cupom_tolerancias.stl`.** Testar pinos Ø3 e MR63ZZ nos furos de 2,8 a 3,3 mm e alojamentos de 5,8 a 6,3 mm. `FIT` altera o alojamento Ø6,1 e a sela do motor, mas **não** altera os furos Ø3 dos semieixos/raiz nem os furos Ø3,3/Ø3,6 de passagem nas torres/coluna; ajustar cada cota conforme o ajuste requerido. O cupom tem furos verticais: não certifica os alojamentos horizontais das torres nem retenção após fluência do PLA.
4. **Resolver as pendências de montagem abaixo e validar no fatiador.** O torque informado é estático; não comprova margem dinâmica, fadiga, aquecimento nem capacidade do SG90 com atrito, folga e asa em movimento.
5. **Calibrar o servo com a biela de compensação solta** (`n`, `g`, `d` e `w` pela serial USB) antes de parafusar a biela no berço. A validação física deve começar sem asa e sem acionamento do N20, após fechar as pendências mecânicas e elétricas.

### Rolamentos: ficam dentro da impressão?

Sim: **quatro rolamentos metálicos MR63ZZ, 3 × 6 × 2,5 mm, são inseridos nos alojamentos depois de imprimir**; não são rolamentos impressos nem print-in-place.

- **Torres:** um por torre, inserido pela face interna voltada para o berço, antes de prender as torres na plataforma. Rebaixo Ø6,1 × 2,5 mm; o ombro está no fundo, voltado para fora. O furo cego Ø3,3 dá passagem ao semieixo Ø3 × 20, não o prende. Os semieixos ficam prensados nominalmente nas laterais do berço; as torres são montadas por fora. Apertar os M3 por baixo exige acesso à face inferior da plataforma; inserir as porcas nas cavidades abertas dos pés antes de fechar a montagem.
- **Raiz:** superior entre `z = 6,5` e `9 mm`, inserido por cima; inferior entre `z = −8,5` e `−6 mm`, inserido por baixo. O inferior atravessa uma entrada Ø6,1 desde a face inferior do berço (`z = −17 mm`): fica recuado **8,5 mm**, não rente à face. O ombro superior fica sob o rolamento superior; o inferior fica sobre o inferior. Ambos impedem avanço para dentro da coluna, mas não saída pelo lado de inserção.
- Instalar fazendo força somente no **anel externo** no alojamento, com ferramenta adequada; não transmitir a força pelas esferas. Confirmar o ajuste em amostra real. Não colar anéis móveis nem contar com pressão nominal no PLA como trava axial garantida.

### Pendências mecânicas conhecidas

Levantadas no modelo antes da montagem; não foram reavaliadas uma a uma na peça física.

- **Retenção axial ainda ausente:** não há tampas/ombros/travas positivos para os quatro rolamentos e eixos. O pino Ø3 × 30 é liso; o grampo prende a raiz ao pino, mas não prende esse conjunto ao berço. O topo do pino encosta no furo cego da raiz somente num sentido. A raiz começa 0,5 mm acima da coluna, sem espaçador de apoio exclusivo no anel interno: se descer, pode roçar no plástico, não formar um mancal axial correto. Definir retenção bidirecional e espaçadores após medir anéis, pinos e folgas; só então integrar dimensões, CAD e ferragens na lista. Não escolher colares genéricos que possam tocar o anel externo ou interferir no berço.
- **Juntas M2:** a raiz agora tem entrada Ø2,3 e piloto Ø1,7 na orelha oposta para o M2 × 8 prender por rosca direta no plástico (antes ambas eram furos livres). Validar essa rosca no material impresso. As juntas da compensação ainda não têm todas as porcas/arruelas/travamento representados: o braço do berço tem furo livre Ø2,3, e a fixação no braço comprado do SG90 depende do furo real. Definir travamento com folga de giro, sem esmagar as bielas; a contagem nominal de ferragens não é instrução de montagem validada.
- **Segurança e fixações:** falta o protetor da manivela. Os marcadores são volumes de referência sobre rebaixos/apoios, sem suporte ou fixação positiva definida. O batente inferior da plataforma é um bloco sem furação/fixação modelada; não confiar no ângulo de parada com ele solto.
- **Base e impressão:** a chapa nominal é 250 × 200 × 15 mm. O pé da escala chega a `x = 122 mm`, além da borda da chapa em `x = 115 mm`; os dois furos agora ficam em `x = 92` e `110 mm` sobre a madeira (o segundo antes estava fora, em `118 mm`). Confirmar distância à borda, ferragens reais e fixação. As folgas de malha não verificam acesso de chave, sequência de aperto, tolerâncias FDM, cabos, ajuste de rolamentos ou resistência.
- **Continuidade dos sólidos:** o apoio do terceiro marcador foi rebaixado 1 mm para sobrepor o braço do berço, e o dente de batente da escala agora sobrepõe o setor em 0,5 mm. Antes havia contatos apenas tangenciais/por aresta, incompatíveis com uma malha STL fechada única.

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
arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all firmware/bancada_rt

# relatório: figuras a partir dos dados e do modelo, depois o PDF (pdflatex com babel em português)
.venv/bin/python relatorio/figuras.py
cd relatorio && latexmk -pdf relatorio.tex && cp relatorio.pdf ../Relatorio_SEM0544.pdf
```
