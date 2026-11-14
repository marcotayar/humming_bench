# Lista de compras mecânica (gerada por cad/build.py a partir do modelo 3D)

Lista nominal, não liberação de montagem: faltam definir retenção axial dos eixos/rolamentos e proteção da manivela. Conferir as pendências mecânicas no README antes da compra final.

| Item | Usado no modelo | Comprar | Observação |
|---|---:|---:|---|
| Micromotor N20 6 V, 100 RPM, eixo D Ø3 | 1 | 2 | o segundo é reserva, como no documento |
| Servo SG90 analógico de posição | 1 | 1 a 2 | os parafusos das abas e o braço vêm com o servo |
| Cubo flangeado para eixo Ø3 | 1 | 1 | o modelo supõe flange Ø22 com furos em Ø16: medir o comprado e ajustar FLANGE_* em cad/bancada.py |
| Rolamento MR63ZZ 3 × 6 × 2,5 | 4 | 6 | 2 nas torres e 2 na raiz, inseridos após imprimir; retenção axial ainda não definida, não são print-in-place |
| Pino liso de aço Ø3 × 20 | 2 | 3 | semieixos do berço; ajuste e retenção axial pendentes, não comprar como solução já validada |
| Pino liso de aço Ø3 × 30 | 1 | 2 | eixo da raiz sem trava axial no modelo; definir retenção antes da compra final |
| Parafuso M2 × 8 | 8 | 12 | 2 na tampa do N20, 1 no grampo da raiz (rosca direta na orelha oposta), 1 no braço do servo, 4 na placa ilhada |
| Parafuso M2 × 12 | 5 | 10 | 2 no disco, 1 pino da manivela, 1 pino do balancim, 1 no braço do berço |
| Porca M2 comum / autotravante / arruela M2 | 4 / 1 / 4 | 10 / 4 / 10 | M2 × 16 não é usado |
| Parafuso M3 × 10 + porca M3 | 10 + 10 | 15 + 15 | 4 nas torres, 2 no suporte do servo, 4 nas dobradiças; M3 × 16, 20 e 25 não são usados |
| Dobradiça pequena (folha de ~25 × 16) com parafusos | 2 | 2 | os parafusos próprios prendem as folhas no suporte impresso |
| Parafuso de madeira ~3,5 × 16, ou grampos C | 6 | 6 | 2 no suporte das dobradiças, 2 na escala, 2 no suporte da placa |
| Vareta de carbono Ø0,8 mm | 288 mm por asa | 1 × 1 m | diâmetro único: 715 mm para 2 asas + a haste simples; Ø0,5 e Ø1,0 saem da lista |
| Filme PET/Mylar ~12 µm, A4 | 1 asa | 1 folha | uma folha dá mais de 4 asas de 140 × 50 |
| Fita fina + epóxi de duas partes | - | 1 de cada | como no documento |
| Fita dupla-face de espuma ~3 mm | 1 pedaço | 1 | fixa a Pixhawk 6C Mini entre as guias da plataforma |
| Placa ilhada de ~70 × 90 mm | 1 | 1 | a 'placa ilhada' do documento, neste tamanho; o suporte impresso tem furos a 4 mm dos cantos |
| Chicote JST-GH de 6 vias (TELEM1) e cabo USB-C de dados | 1 + 1 | 0 se vieram na caixa | TELEM1 tem TX/RX em 3,3 V: liga direto no ESP32; não ligar o pino de +5 V |

Eletrônica (ESP32, ponte H, 74HCT125, fonte, capacitores, comandos e fiação): quantidades da seção 1 do documento; ligações em eletrica/ligacoes.md.

## Impressão 3D

Imprimir 2 × raiz_asa (uma leva a haste simples, a outra a asa com membrana) e 2 × biela (uma reserva).

| Arquivo (out/stl) | Caixa (mm) | Massa estimada (g) |
|---|---|---:|
| suporte_dobradica.stl | 36 x 140 x 47 | 92.0 |
| escala.stl | 39.1 x 98.8 x 22 | 6.4 |
| batente_base.stl | 18 x 24 x 8.8 | 2.8 |
| suporte_placa.stl | 70 x 114 x 6 | 2.8 |
| plataforma.stl | 100 x 156.5 x 26 | 51.0 |
| torre_a.stl | 31 x 11.5 x 31 | 3.8 |
| torre_b.stl | 31 x 11.5 x 31 | 3.8 |
| suporte_servo.stl | 36.5 x 16.2 x 35 | 4.5 |
| berco.stl | 38 x 68 x 33 | 11.2 |
| tampa_motor.stl | 18 x 18 x 3 | 0.7 |
| disco_manivela.stl | 26 x 26 x 9.5 | 3.2 |
| biela.stl | 37.6 x 6 x 3 | 0.4 |
| raiz_asa.stl | 27.6 x 9 x 43.5 | 1.9 |
| biela_compensacao.stl | 46 x 6 x 3 | 0.5 |
| disco_manivela_r2.stl | 26 x 26 x 9.5 | 3.2 |
| cupom_tolerancias.stl | 62 x 26 x 5 | 5.3 |

Total estimado de PLA: 193 g (60 % de preenchimento efetivo).
