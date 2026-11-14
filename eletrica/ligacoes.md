# Ligações elétricas

Esquema ilustrativo: `esquema_ligacoes.png` (gerado por `esquema.py`). Firmware: `../firmware/bancada/bancada.ino`. As verificações e ressalvas abaixo prevalecem sobre a imagem; o conjunto ainda requer comissionamento elétrico, não é uma montagem validada.

## Alimentação

| Rede | De | Para |
|---|---|---|
| +4V8 | Fonte de bancada em 4,8 V, depois da chave de corte (≥ 3 A) | VM do driver, V+ do SG90, pino 14 do 74HCT125 |
| GND | Negativo da fonte | GND do ESP32, pino 6 da TELEM1, GND do driver, pino 7 do 74HCT125, GND do SG90 |
| 3V3 | Pino 3V3 do ESP32 | VCC lógico somente do TB6612FNG; não ligar ao VM do DRV8833 |
| USB | Computador | ESP32 (energia, comandos e registro) e Pixhawk (USB-C) |

O +4V8 não se liga ao 5 V da USB nem ao pino 1 (+5 V) da TELEM1.

Os 3 A são uma capacidade inicial da fonte, não a corrente de bloqueio comprovada do conjunto. Medir partida e bloqueio do N20 e pico do servo; escolher limite de corrente, fusível e bitola a partir dessas medições e dos limites térmicos do módulo. Não alimentar o motor nem o SG90 pela TELEM1, USB ou saídas PWM da Pixhawk. A rail `VDD_SERVO` da Pixhawk é distinta da alimentação da CPU; nesta montagem nenhuma delas recebe +4V8.

**Bloqueio para uso seguro:** com USB ligada, cortar +4V8 deixa o 74HCT125 sem VCC enquanto GPIO18 continua gerando pulsos. O HCT tem diodos de clamp na entrada: pode haver alimentação parasita e corrente pelo GPIO. Não assumir que a chave isola completamente a carga. É necessário definir/validar isolamento ou sequenciamento de sinais e alimentação, incluindo reset, corte de emergência e reconexão; isso ainda não foi ensaiado. Também verificar alimentação parasita do servo e dos módulos de ponte H. Para cabeamento sem energia, desligar ambas as USB e a fonte.

## Sinais

| ESP32 | Destino | Função |
|---|---|---|
| GPIO16 (RX2) | TELEM1 pino 2 (TX da Pixhawk) | Atitude em MAVLink 2, 57600 baud, 3,3 V |
| GPIO17 (TX2) | TELEM1 pino 3 (RX da Pixhawk) | Pedido de ATTITUDE a 50 Hz |
| GPIO18 | 74HCT125 pino 2 (1A) | Pulso do servo, 50 Hz, 3,3 V |
| GPIO25 | Driver, entrada de PWM | PWM do N20, 20 kHz |
| GPIO26, GPIO23 | Driver, sentido | Níveis fixos |
| GPIO19 | Driver, habilitação | Baixo no reset; resistor de 10 kΩ para o GND |
| GPIO27 | Botão normalmente aberto para o GND | Liga e desliga o motor (pull-up interno) |
| GPIO32, GPIO33 | Pontos de medida | Recepção válida e comando calculado |
| GPIO2 | LED da placa | Pisca no comando `e`, para alinhar com o vídeo |

TELEM1, pinos 1 (+5 V), 4 (CTS) e 5 (RTS): sem ligação.

Pinagem confirmada na [documentação Holybro da 6C Mini](https://docs.holybro.com/autopilot/pixhawk-6c-mini/pixhawk-6c-mini-ports): TX/RX/CTS/RTS são lógica de 3,3 V, mas pino 1 é **5 V**, não 3,3 V. Conferir a vista e a marca de pino 1 da revisão física A/B; não inferir a numeração olhando só para a posição dos fios.

## 74HCT125 (DIP-14)

| Pino | Ligação |
|---|---|
| 14 (VCC) | +4V8, com 100 nF para o pino 7 |
| 7 (GND) | GND |
| 1 (/1OE) | GND (buffer 1 habilitado) |
| 2 (1A) | GPIO18 |
| 3 (1Y) | Sinal do SG90 |
| 5, 9, 12 (entradas livres) | GND |
| 4, 10, 13 (/OE livres) | +4V8 (buffers 2 a 4 desabilitados) |
| 6, 8, 11 (saídas livres) | Sem ligação |

Usar **74HCT125**, não substituir por 74HC125: HCT aceita nível alto TTL (mínimo 2 V), adequado à saída de 3,3 V; HC em 4,8 V não garante isso. O HCT exige VCC entre 4,5 e 5,5 V; medir também durante picos do servo. Com /1OE aterrado, a entrada 1A não pode flutuar no reset: acrescentar 10 kΩ entre 1A e GND. Isso não resolve a alimentação parasita com VCC cortado. Referência: [Nexperia 74HC/HCT125](https://assets.nexperia.com/documents/data-sheet/74HC_HCT125.pdf).

## Ponte H: montar só uma

| ESP32 | TB6612FNG (`DRIVER_TB6612 1`) | DRV8833 (`DRIVER_TB6612 0`) |
|---|---|---|
| GPIO25 | PWMA | AIN1 (PWM) |
| GPIO26 | AIN1 (alto) | AIN2 (baixo), com 10 kΩ para o GND |
| GPIO23 | AIN2 (baixo) | Sem ligação |
| GPIO19 | STBY, com 10 kΩ para o GND | Sem ligação; nSLEEP do módulo em nível alto |
| 3V3 | VCC | Não usado (o módulo gera a lógica a partir de VM) |
| +4V8 | VM | VM / VCC do módulo |
| Saídas | AO1, AO2 → N20 | AOUT1, AOUT2 → N20 |

No DRV8833, pôr também 10 kΩ de GPIO25 para o GND, para o motor ficar parado durante o reset.
Os nomes acima são os do CI; conferir a serigrafia do módulo antes de energizar.

TB6612FNG: VCC lógico em 3,3 V e VM em 4,8 V estão dentro das faixas nominais (VCC 2,7–5,5 V; VM 2,5–13,5 V). O STBY deve permanecer baixo por resistor **externo** no reset; a firmware só consegue baixá-lo depois de iniciar. Acrescentar 10 kΩ de PWMA ao GND para entrada definida. STBY baixo desabilita as saídas; PWM zero com STBY alto é freio curto, não isolamento. Conferir dissipação e corrente admissível do módulo, não usar a corrente de pico como contínua. [Datasheet Toshiba](https://toshiba.semicon-storage.com/info/docget.jsp?did=10660&prodName=TB6612FNG).

DRV8833: VM nominal 2,7–10,8 V; não há VCC lógico externo no CI. AIN1=AIN2=0 deixa o motor em roda livre; a alternativa não freia como o TB6612 durante a fase baixa do PWM. Manter nSLEEP em nível alto definido (3,3 V é válido) e respeitar até 1 ms de despertar; módulos podem já ter pull-up. Não confundir VINT (bypass interno) com alimentação utilizável. No CI nu, montar os capacitores e configurar AISEN/BISEN conforme o datasheet; conferir os resistores de corrente/aterramento já presentes no módulo. Entradas do canal B não usado devem ficar baixas em ambos os drivers; saídas B ficam abertas. [Datasheet TI DRV8833](https://www.ti.com/lit/ds/symlink/drv8833.pdf).

## Capacitores

| Valor | Onde |
|---|---|
| 470 µF / 16 V | Entre V+ e GND, junto ao conector do SG90 |
| 100 µF / 16 V | Entre VM e GND, junto ao driver |
| 100 nF | Entre os pinos 14 e 7 do 74HCT125 |
| 100 nF cerâmico | VM–GND do TB6612 e VCC–GND do TB6612, junto aos pinos (além do bulk) |
| Conforme datasheet/módulo | DRV8833: desacoplamento VM, VINT e VCP; bulk externo não substitui estes capacitores |

## Configuração da Pixhawk (ArduPilot)

| Parâmetro | Valor | Motivo |
|---|---|---|
| `SERIAL1_PROTOCOL` | 2 | MAVLink 2 na TELEM1 (o firmware só lê MAVLink 2) |
| `SERIAL1_BAUD` | 57 | 57600 baud |
| `BRD_SER1_RTSCTS` | 0 | Sem controle de fluxo: CTS e RTS ficam desligados |
| `SYSID_THISMAV` | 1 | Receptor aceita ATTITUDE somente da origem sistema 1 / componente autopiloto 1; pedido também usa esse destino |
| `SR1_EXTRA1` | 50 | Opcional: ATTITUDE a 50 Hz mesmo sem o pedido do ESP32 |

Confirmar a existência/nome desses parâmetros na versão ArduPilot instalada; a pinagem UART7 do CI não significa `SERIAL7` no ArduPilot. A conexão documentada é TELEM1/`SERIAL1`. O parser lê MAVLink 2, confere CRC e origem, ignora flags de compatibilidade desconhecidas e rejeita flags de incompatibilidade desconhecidas. **Não autentica assinaturas MAVLink** nem detecta repetição de quadros: usar somente a ligação local dedicada, não uma rede não confiável. A taxa/latência de 50 Hz deve ser medida no hardware.

## Cabos

- Placa ilhada sobre a chapa, atrás do suporte das dobradiças. Os cabos passam pelo arco do suporte e sobem junto ao eixo da dobradiça.
- Furo de Ø8 na plataforma, junto à dobradiça: servo e TELEM1. Furo de Ø7 sob o N20: fios do motor, que descem pelo rasgo do piso do berço.
- Deixar folga nos dois eixos de rotação e prender os cabos para não puxarem o berço.

## Comissionamento e regressões

- Sem hélice/asa acoplada, biela do SG90 solta e fonte limitada em corrente: conferir polaridade, terra comum e ausência de curto/backfeed antes de energizar atuadores. O pulso inicial é neutro (1500 µs ou calibração válida), mas isso não prova posição mecânica segura.
- Verificar no osciloscópio GPIO18 a 50 Hz e GPIO25 a 20 kHz, em ambos os núcleos ESP32 suportados; a firmware reserva canais LEDC 0 e 2 para temporizadores separados. Confirmar pulso/curso real do SG90 e inverter `d` somente com mecanismo desacoplado. Limites de 900–2100 µs e ±20° são limites de comando, não limites mecânicos medidos.
- Motor inicia desligado; `m0`, `s` e botão de parada zeram PWM imediatamente, sem rampa descendente. O botão não é corte de emergência certificado. `m1` a `m255` exigem atitude recente e ausência de falha; retorno da UART não rearma sozinho: enviar `r` e depois `m...`. Perda por mais de 100 ms ou roll não finito/fora de ±π trava o motor; servo mantém o último pulso na perda. Comandos inválidos/fora de faixa e linhas longas são descartados integralmente; `c0` leva ao neutro imediatamente. Testar corte real e reconexão.
- A supervisão é cooperativa, não um limite de parada garantido de 100 ms: USB/UART, escrita de flash e reset podem introduzir atrasos; não substitui proteção física. Falta medir latência máxima, queda de alimentação, reset/brownout, correntes, aquecimento, polaridade de compensação e resposta dinâmica sob carga.
- Regressão no computador (sem hardware): `cd firmware/teste && ../../.venv/bin/python run_teste.py`. Compila/exercita a `.ino` com adaptadores de I/O para TB6612 e DRV8833, cobrindo watchdog/rollover, rejeição de NaN/Inf, comandos inválidos/overflow, parada imediata, calibração persistida inválida, origem MAVLink e flags; depois compara o parser com `pymavlink`. Não comprova PWM, fiação, esforço, tempo real ou estabilidade física.
