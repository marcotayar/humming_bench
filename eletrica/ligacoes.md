# Ligações elétricas

Esquema: `esquema_ligacoes.png` (gerado por `esquema.py`). Firmware: `../firmware/bancada/bancada.ino`.

## Alimentação

| Rede | De | Para |
|---|---|---|
| +4V8 | Fonte de bancada em 4,8 V, depois da chave de corte (≥ 3 A) | VM do driver, V+ do SG90, pino 14 do 74HCT125 |
| GND | Negativo da fonte | GND do ESP32, pino 6 da TELEM1, GND do driver, pino 7 do 74HCT125, GND do SG90 |
| 3V3 | Pino 3V3 do ESP32 | VCC lógico do driver |
| USB | Computador | ESP32 (energia, comandos e registro) e Pixhawk (USB-C) |

O +4V8 não se liga ao 5 V da USB nem ao pino 1 (+5 V) da TELEM1.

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

## Capacitores

| Valor | Onde |
|---|---|
| 470 µF / 16 V | Entre V+ e GND, junto ao conector do SG90 |
| 100 µF / 16 V | Entre VM e GND, junto ao driver |
| 100 nF | Entre os pinos 14 e 7 do 74HCT125 |

## Configuração da Pixhawk (ArduPilot)

| Parâmetro | Valor | Motivo |
|---|---|---|
| `SERIAL1_PROTOCOL` | 2 | MAVLink 2 na TELEM1 (o firmware só lê MAVLink 2) |
| `SERIAL1_BAUD` | 57 | 57600 baud |
| `BRD_SER1_RTSCTS` | 0 | Sem controle de fluxo: CTS e RTS ficam desligados |
| `SR1_EXTRA1` | 50 | Opcional: ATTITUDE a 50 Hz mesmo sem o pedido do ESP32 |

## Cabos

- Placa ilhada sobre a chapa, atrás do suporte das dobradiças. Os cabos passam pelo arco do suporte e sobem junto ao eixo da dobradiça.
- Furo de Ø8 na plataforma, junto à dobradiça: servo e TELEM1. Furo de Ø7 sob o N20: fios do motor, que descem pelo rasgo do piso do berço.
- Deixar folga nos dois eixos de rotação e prender os cabos para não puxarem o berço.
