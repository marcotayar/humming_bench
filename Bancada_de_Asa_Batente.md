# Bancada de compensação de inclinação de uma asa batente

**SEM0544 · Sistemas Embarcados | Plano de compra, fabricação e ensaio em 14 dias**

**Objetivo:** medir quanto o plano de batimento da asa se afasta da horizontal quando o operador inclina a base em até ±20°. A Pixhawk mede a atitude da base, o ESP32 calcula a compensação e um SG90 inclina o berço em sentido contrário. Um N20 aciona a asa independentemente do servo. O OptiTrack ou uma filmagem frontal mede o ângulo real do berço.

**Restrições:** fazer um único pedido, priorizar componentes encontrados no Brasil e usar a chapa de madeira já disponível. Todas as peças com geometria própria serão impressas em 3D. Usar eixos e pinos comerciais no comprimento final: não é necessário torno, usinagem ou corte a laser.

**Dois marcos:** até o dia 6, filmar a compensação com o motor desligado. Até o dia 10, congelar a mecânica e reservar os quatro dias finais para dados e entrega.

## 1. Pedido único

As quantidades incluem as reservas indicadas. Descontem-se apenas itens que já estejam disponíveis **durante as duas semanas**. Conferir prazos de entrega antes de escolher os fornecedores.

### Mecânica e fabricação

| Qtd. | Item | O que especificar no pedido |
|---:|---|---|
| 2 | Micromotor N20 com redução | 6 V, **100 RPM na saída**, eixo D de 3 mm confirmado no anúncio. Um instalado, um reserva, ambos iguais. Referência: A2 Robotics, versão 200:1. Preferir suporte e parafusos próprios incluídos. |
| 2 | TowerPro SG90 analógico | Servo **de posição**, 9 g, 4,8 V, com braços e parafuso central. Um instalado e um reserva. Se já houver um funcional, comprar só um. |
| 1 | Cubo flangeado para eixo de 3 mm | Fixação por prisioneiro na face plana do eixo do N20. Escolher flange com desenho dimensional e parafusos incluídos. Verificar especialmente a interferência com o pino excêntrico. |
| 6 | Rolamento MR63ZZ | 3 × 6 × 2,5 mm. Dois no eixo do berço, dois na raiz da asa, dois reservas. |
| 4 + 2 | Pinos lisos de aço Ø3 mm | Quatro de 20 mm e dois de 30 mm. Usar como semieixos ou como eixo curto da raiz, conforme o CAD. Não comprar uma barra longa para serrar. |
| 1 kit | Parafusos M2 | M2 × 8, 12 e 16 mm; cerca de 10 por comprimento, arruelas e porcas, preferencialmente algumas autotravantes. Para bielas e braços. |
| 1 kit | Parafusos M3 | M3 × 10, 16, 20 e 25 mm; cerca de 10 por comprimento, porcas e arruelas. Usar porcas capturadas nas peças impressas. |
| 2 | Dobradiças iguais | Pequenas, metálicas, com parafusos compatíveis. A articulação manual precisa de uma única linha de rotação. |
| 1 lote | Fixação à madeira | Parafusos compatíveis com a espessura da chapa **ou dois grampos tipo C** para montagem sem furos. Pés de borracha se a chapa escorregar. |
| 1 m | Vareta de carbono | **Ø0,8 mm, diâmetro único** para bordo de ataque e nervuras: 288 mm por asa, 715 mm para duas asas e a haste simples. |
| 1 folha | Membrana | PET/Mylar de aproximadamente 12 µm, A4 ou maior. Se o prazo impedir, usar filme fino de embalagem e identificá-lo no relatório. |
| 1 de cada | Fita fina e epóxi de duas partes | Fita para trocar a membrana; epóxi na raiz das varetas. Manter motor, asa e bielas removíveis. |
| Conforme estoque | Filamento e proteção | PLA já conhecido da sua impressora; não há necessidade de comprar PETG se tiver PLA suficiente. Usar retalho transparente ou imprimir anteparo para a manivela. |
| Já disponível | Chapa de madeira | Base fixa. Dimensão de referência: 250 × 200 mm; adaptar a implantação à chapa existente, sem precisar recortá-la. |

### Eletrônica e bancada

| Qtd. | Item | Compra ou reaproveitamento |
|---:|---|---|
| 1 | Pixhawk 6C Mini + cabo USB-C de **dados** + chicote TELEM | Reaproveitar a Pixhawk 6C Mini. TELEM1 é JST-GH de 6 vias com TX/RX em 3,3 V, compatível com o ESP32 sem conversor de nível; conferir a pinagem antes de ligar e deixar o pino de +5 V desconectado. Dispensa MPU-6050. |
| 1 | ESP32 DevKit WROOM-32 + cabo USB de dados | Controlador da disciplina; responsável pelas tarefas de comunicação, PWM, supervisão e registro. |
| 1 | Ponte H | **Preferência se disponível: um TB6612FNG seu**, com um canal para o N20. Se as duas pontes estiverem comprometidas com o braço, usar DRV8833 identificado. Não comprar as duas opções. |
| 2 + 1 | 74HCT125 em DIP-14 + soquete | Um CI instalado e um reserva; um soquete. Pedir a família **HCT**. Usado no sinal do SG90. |
| 1 | Fonte DC regulável | Reservar do laboratório fonte com limite de corrente e capacidade sugerida ≥3 A; ajustar para **4,8 V** nos atuadores. Comprar somente se não houver acesso garantido. |
| 1 lote | Capacitores e resistores | 2 × 470 µF/16 V, 2 × 100 µF/16 V, 5 × 100 nF cerâmicos e 10 × 10 kΩ. Quantidades já incluem reserva. |
| 1 lote | Comandos e conexões | Chave de corte ≥3 A DC, botão momentâneo normalmente aberto, placa ilhada, 3 bornes de duas vias, 2 extensões de servo de 3 vias, barras de pinos e termorretrátil. |
| 1 lote | Fiação | Fio flexível 22–24 AWG para alimentação e 26–28 AWG para sinais. Deixar folga nas partes móveis e prender os cabos para não tracionarem o berço. |
| Laboratório | Instrumentação | Multímetro, computador, câmera de celular, OptiTrack e dois conjuntos de marcadores. Se precisar provar temporização por GPIO e não houver instrumento disponível, pedir analisador lógico USB de 8 canais / 24 MHz. |

**Conferir antes de pagar:** eixo do N20 × furo do cubo; comprimento útil do eixo × profundidade do cubo; flange × ferragens; pino Ø3 × rolamento; chicote TELEM × modelo da Pixhawk; acesso à fonte e instrumentos. Separar também paquímetro, chaves, ferro de solda e ferramenta manual para as varetas. Encoder, tacômetro, segunda IMU, bateria, rádio e ESC brushless não são necessários para esta entrega.

## 2. Arquitetura mecânica e arquivos de CAD

| Conjunto | Peças para desenhar e imprimir | Implantação |
|---|---|---|
| Inclinação manual | Plataforma de cerca de **150 × 100 mm**, suporte elevado das dobradiças, alça, escala e ponteiro | Nervurar a plataforma; se necessário, dividir em duas peças aparafusadas. Marcar 0°, ±10° e ±20°. A 100 mm da dobradiça, a borda desce 34 mm a 20°; reservar cerca de **40 mm livres** abaixo. Conferir também o curso da ponta da asa. |
| Compensação | Duas torres de mancal, berço em U, suporte do SG90, braço do berço, biela de compensação | Corpo do SG90 na plataforma. Eixos das dobradiças e do berço paralelos. Os rolamentos sustentam o conjunto; o servo aplica torque. Reter os pinos axialmente com ressaltos ou tampas aparafusadas. |
| Batimento | Abraçadeira bipartida para o N20 se necessária, dois discos de manivela, duas bielas e duas raízes de asa | N20, disco, biela e raiz ficam juntos no berço. Prever regulagem de posição para balancear, sem alterar a distância entre eixos do mecanismo. Uma raiz recebe haste simples e a outra a asa com membrana. |
| Instrumentação | Suporte da Pixhawk, suportes dos marcadores e anteparo da manivela | Pixhawk na plataforma manual; marcadores rígidos na plataforma e no berço. Manter livre o acesso ao USB e à TELEM. |

### Cotas para o esboço de quatro barras

| Medida entre centros | Valor |
|---|---:|
| Eixo de saída do N20 ao eixo da raiz da asa | 30,0 mm |
| Raio da manivela principal | 3,4 mm |
| Comprimento da biela de batimento | 31,62 mm |
| Eixo da raiz da asa ao pino da biela | 10,0 mm |
| Raio do disco alternativo para ensaios com menor curso | 2,0 mm |
| Asa inicial: comprimento da raiz à ponta × corda máxima | 140 × 50 mm |

Com o disco de 3,4 mm, o modelo ideal admite rotação completa e o braço de saída percorre aproximadamente **67,8° a 109,8°**, ou **42° de extremo a extremo**. É o ângulo de **batimento**. O servo controla outro movimento: a inclinação de todo o berço em **±20°**.

1. Desenhar as quatro barras em 2D e completar uma rotação. Fixar a asa à raiz para que seu plano médio fique na orientação desejada.
2. Modelar flange real, eixo do N20, arruelas, porcas e cabeças dos parafusos. Pôr a flange atrás do disco e a biela à frente. Verificar interferências em 360°, inclusive com o disco de raio menor.
3. Projetar a compensação como paralelogramo: mesmo raio no braço comercial do SG90 e no braço do berço (por exemplo, **10 e 10 mm**, ou **8 e 8 mm** conforme o furo disponível). Comprimento da biela igual à distância entre centros dos dois eixos (ex.: 40 mm se os centros estiverem a 40 mm). No neutro, braços paralelos entre si e aproximadamente perpendiculares à biela. Usar o braço original do servo, sem imprimir o estriado.
4. Colocar batentes além do curso útil e manter o comando longe deles. Garantir que a ponta da asa não toque a base com batimento e inclinação combinados.
5. **Primeira impressão:** cupom com furos e alojamentos variando de 0,1 em 0,1 mm em torno das dimensões dos pinos e rolamentos. Selecionar o ajuste usando as ferragens reais. Imprimir então as torres, suportes e bielas. Usar porcas capturadas; evitar precisar de insertos, brocas ou alargadores.
6. Posicionar o centro de massa do berço próximo ao eixo. Exemplo: para 80 g e braço gravitacional de 20 mm, o torque estático é 0,16 kgf·cm; a 5 mm cai para 0,04 kgf·cm. Isso não inclui aceleração, atrito ou reação da asa. O valor de 1,8 kgf·cm informado para o SG90 é de **bloqueio**, não torque contínuo.

## 3. Ligações elétricas

Pinagem proposta para **ESP32 DevKit WROOM-32**. Selecionar apenas uma ponte H; confirmar os rótulos no módulo adquirido.

| Ligação | Implementação |
|---|---|
| Energia | Alimentar ESP32 e Pixhawk por seus cabos USB conforme os respectivos modelos. Fonte externa a 4,8 V → chave física → ramais do motor/driver, SG90 e buffer. GND comum. Não unir o positivo externo ao USB nem ao positivo da TELEM. |
| Pixhawk → ESP32 | TELEM TX → GPIO16/RX; TELEM RX ← GPIO17/TX; GND comum. Não deduzir a ordem dos pinos pela cor dos fios. |
| Opção A: TB6612FNG | VM no ramal dos atuadores, VCC lógico em 3,3 V. Exemplo de GPIO: 25 → PWMA, 26 → AIN1, 23 → AIN2, 19 → STBY. AO1/AO2 → N20. Manter STBY baixo em reset; conferir os resistores já existentes no módulo. |
| Opção B: DRV8833 | Alimentação do motor a 4,8 V. GPIO25 → AIN1 (PWM), GPIO26 → AIN2 (baixo no sentido escolhido); AOUT1/AOUT2 → N20. Manter entradas baixas no reset; usar pull-downs de 10 kΩ. Conferir nSLEEP. Se o chip for AT8833, consultar a ficha específica. |
| Servo | GPIO18 → entrada 1A do 74HCT125; saída 1Y → sinal do SG90. /OE1 em GND, VCC em 4,8 V, GND comum; fixar entradas não usadas em nível definido. Energia do servo diretamente da fonte. |
| Desacoplamento | 470 µF junto ao servo, 100 µF junto ao driver e 100 nF junto a VCC/GND do buffer. Respeitar polaridade dos eletrolíticos e desacoplamento exigido pelo módulo escolhido. |
| Botão e temporização | GPIO27 com pull-up → botão para GND. GPIO32 marca recepção de atitude válida, GPIO33 marca comando calculado; observar GPIO18 para medir o pulso real. |

A ficha do N20 selecionado não fecha a corrente de bloqueio nem o torque sob carga. Não usar a capacidade da fonte como limite permitido pela ponte. No DRV8833 da TI, a especificação por ponte depende do encapsulamento: 0,5 A RMS ou 1,5 A RMS nas condições de ficha; 2 A é pico. Identificar o componente antes do teste. Medir corrente com o motor sozinho, depois com haste e depois com a asa.

## 4. Firmware e calibração

- **Aquisição:** em ArduPilot, solicitar MAVLink ATTITUDE a 50 Hz, validar mensagens e registrar o tempo local de recepção. Medir o período real. Converter roll de radianos para graus se o eixo de roll coincidir com o eixo físico. Zerar com a plataforma nivelada.
- **Compensação:** comando do berço = limitar o negativo da inclinação relativa ao zero no intervalo de −20° a +20°. Aplicar calibração do neutro e do sentido. A Pixhawk na plataforma não mede o erro final do berço: medir esse erro com referência externa.
- **Servo:** sinal de 50 Hz. Energizar primeiro com a biela solta e determinar o neutro. Depois calibrar os pulsos correspondentes aos ±20° reais do berço; não comandar o limite mecânico do servo.
- **N20:** PWM inicial de 20 kHz, com rampa. Uma volta da manivela gera um ciclo: 30 RPM = 0,5 Hz; 60 RPM = 1 Hz. O catálogo indica até 100 RPM a 6 V; o projeto usa 4,8 V e asa instalada. Identificar os comandos que dão velocidades estáveis e registrar os valores medidos.
- **Supervisão:** iniciar parado. Ao perder atitude válida por 100 ms, desligar o motor, registrar a falha e exigir reinício manual. Manter o último comando do servo durante a parada para evitar salto. Verificar também a chave física.
- **Temporização:** a 50 Hz, o período nominal da mensagem é 20 ms. Meta de cálculo: até 5 ms **da recepção válida à atualização do comando**. Medir separadamente até o próximo pulso do servo; referência inicial do projeto: até 25 ms desde a recepção. Atraso mecânico e atraso interno da Pixhawk são grandezas diferentes.
- **Registro:** timestamp, ângulo da base, comando do berço, largura do pulso do servo, PWM do N20 e falhas. Na referência externa, registrar orientação da plataforma e do berço. Usar evento comum para alinhar as séries.

## 5. Ensaio e entrega

1. **Pixhawk sem atuadores:** verificar sinal e zero em 0°, ±10° e ±20°.
2. **Servo sem batimento:** inclinar a base em +10°. O berço deve girar cerca de −10° em relação à base e ficar próximo da horizontal no laboratório. Repetir nos dois sentidos.
3. **Batimento isolado:** N20 sem biela → biela com haste → asa com filme. Medir a corrente em cada configuração. Filmar a marca na manivela: cronometre 10 voltas e calcule **RPM = 600 / tempo em segundos**. Medir a amplitude real por vídeo.
4. **Comparação principal:** compensação desligada (berço no neutro) e ligada × motor parado e duas rotações estáveis × três repetições = **18 registros**. Alvos: 0, 30 e 60 RPM; se não atingir 60, usar e reportar a velocidade real. Repetir a sequência de inclinação por condição; como referência de protocolo, registrar 60 s por execução.
5. **Medida de desempenho:** erro angular do berço em relação à orientação inicial. Informar RMS e máximo absoluto por condição, com as inclinações reais da base para mostrar se as entradas foram comparáveis. Medir o **berço**, não a ponta da asa que bate.
6. **Falha e latência:** interromper dados da Pixhawk; registrar quando o PWM do motor é desabilitado. A manivela pode continuar por inércia. Apresentar tempos medidos, não só prioridades de tarefas.
7. **Entregáveis:** CAD e STLs finais; esquema com o driver realmente usado; firmware; lista final de materiais; dados e gráfico do erro; vídeo da base e do berço; relatório com rotação, corrente, amplitude, latências e limitações observadas.

## 6. Cronograma de 14 dias

| Prazo | Trabalho | Marco verificável |
|---|---|---|
| Dias 1–2 | Fazer o pedido, reservar instrumentos; esboçar quatro barras; ligar Pixhawk e ESP32. | Ângulo da base chegando ao computador. |
| Dias 3–4 | Cupom de tolerâncias, plataforma, torres, suporte do servo. Programar neutro, limites e perda de atitude. | Servo responde no sentido correto. |
| Dias 5–6 | Instalar berço sem batimento, ajustar paralelogramo e testar ±10° e ±20°. | **Vídeo da compensação funcional.** |
| Dias 7–8 | Conferir motor e cubo reais, finalizar discos e bielas, ensaiar com haste. | Batimento sem travamento; corrente e RPM registradas. |
| Dias 9–10 | Instalar asa, integrar movimentos, medir amplitude e identificar duas rotações estáveis. | **Congelar a mecânica.** |
| Dias 11–12 | Ensaios comparativos, OptiTrack ou vídeo, temporização e falha. | Dados, filmes e gráficos preliminares. |
| Dias 13–14 | Repetir ensaio inválido, finalizar gráfico, relatório e apresentação. | Bancada demonstrável e resultados documentados. |

**Se o prazo apertar:** preservar a medição de compensação com motor desligado e em pelo menos uma rotação estável. Priorizar ângulos medidos e registros repetíveis. Essa bancada valida a compensação de inclinação em baixa frequência; não demonstra sustentação, estabilidade em voo ou desempenho do drone final.

## Referências técnicas usadas no dimensionamento

- TU Delft, estudo do **DelFly Nimble**, tabela de parâmetros: 33 cm de envergadura, asas de 14 cm e 17 Hz em voo pairado. Base para a escala geométrica; as frequências de bancada são escolhas de ensaio.
- Conn, A. T.; Burgess, S. C.; Ling, C. S. (2007). *The parallel crank-rocker flapping mechanism: an insect-inspired design for micro air vehicles*. DOI: 10.1142/S0219843607001199. Protótipo mediu 5,6 Hz frente a 15 Hz previstos; fundamenta medir rotação com a asa instalada.
- Jones, M. B.; Valiyff, A.; Harvey, J. (2012). *Flexibility of an ornithopter wing tested in a wind tunnel*. ICAS. Referência para registrar a cinemática por vídeo.
- Fichas dos componentes: A2 Robotics, N20 6 V / 100 RPM; TowerPro, SG90 Analog; Texas Instruments, DRV8833. Para a alternativa com TB6612FNG, conferir a ficha do CI e o esquema do módulo disponível.
- Documentação ArduPilot, *Requesting Data From the Autopilot*; especificação MAVLink, mensagem ATTITUDE. Referências para telemetria e unidades.
