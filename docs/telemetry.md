# Telemetria dos encoders

`pendulum_bench` mostra ângulos, ajusta a aquisição e registra ensaios em CSV.
Use o terminal do Devcontainer para compilar, gravar e abrir a bancada:

```sh
pio run -e esp32dev
pio run -e esp32dev -t upload
python3 -m pendulum_bench
python3 -m pendulum_bench --csv ensaio.csv
```

A bancada usa 921600 baud e protocolo binário bitproto. Firmware e bancada
precisam ser atualizados juntos; o monitor textual do PlatformIO não mostra os quadros. O motor começa desabilitado; o acionamento fica na seção **Motor e operação** e em **Equilíbrio LQR** da aba **2. Configuração e calibração**.
O Kconfig contém apenas hardware (`pio run -t menuconfig`); os ajustes de
software entram pela bancada. Feche outros monitores antes de acessar a serial.
O CSV deve ser novo: a bancada recusa sobrescrever um ensaio existente.

## Conexão e interface

A busca USB é passiva e verifica até 4,5 s por porta. Reconhece o firmware por
telemetria ou anúncio de ajustes com CRC válido, mesmo com sensores inválidos ou transmissão de ângulos desativada.
Uma placa é conectada automaticamente; com várias, selecione uma na janela.
Sem placa, a busca se repete após 4 s. A GUI abre enquanto a busca continua.
Se a conexão cair, **Reconectar** aparece na barra superior e retoma a sessão;
sem porta disponível, a busca continua. A mensagem da queda mostra a causa, sem
o nome da exceção.

```sh
python3 -m pendulum_bench --list-ports
python3 -m pendulum_bench --port /dev/ttyUSB0
python3 -m pendulum_bench --window 20
python3 -m pendulum_bench --no-plot --csv ensaio.csv
python3 -m pendulum_bench --port /dev/ttyUSB0 --raw-log serial-reset.bin
```

`--list-ports` procura uma vez. `--port` escolhe uma porta e pula a descoberta.
`--window` define os segundos visíveis. `--no-plot` funciona sem display; se
houver várias placas, a escolha é feita no terminal. Abrir a serial pode causar
reset pelo circuito DTR/RTS. `--raw-log` preserva todos os bytes recebidos,
incluindo boot, panic e backtrace, antes de validar o protocolo. O arquivo
deve ser novo. Sem essa opção, textos fora do protocolo não são exibidos.

A conexão, o modo de leitura ativo e o estado de persistência dos ajustes
aparecem no cabeçalho, acima das três abas, em poucas linhas; o conjunto
confirmado completo fica no topo da aba 2. Cada linha da barra usa o espaço
restante para a dica do mesmo assunto. **Aplicar** vale nesta sessão e
**Salvar na placa** aplica e grava na NVS.
Na lateral direita do cabeçalho ficam **Parar motor**, **Armar motor** e
**Ativar controle**, disponíveis também durante calibração ou cálculo offline.
Os dois botões rápidos repetem as ações e os motivos das seções
**Motor e operação** e **Equilíbrio LQR**; a linha ao lado explica a condição
que falta (ex.: alinhamento pendente ou motor energizado). Eles aparecem em
todas as abas, inclusive na 1. Bancada. O motor só pode ser armado com as
condições confirmadas; ativar o controle e enviar um comando manual continuam
sendo ações separadas.

| Aba | Controles |
| --- | --- |
| **1. Bancada** | Gêmeo digital, ângulos, estado e idade das amostras, controles e gráficos dos encoders. Cabe inteira em 1920x1080, 1366x768, 1366x700 e 1280x800; em 900x650 só a vertical rola. |
| **2. Configuração e calibração** | Seções de sensores e calibração (aquisição, filtros, encoders e calibração), motor e operação, e equilíbrio LQR. |
| **3. Diagnóstico** | Etapas de leitura, registradores, erros dos sensores, idade das amostras, descartes da apresentação e contadores. |

A aba **1. Bancada** adapta o layout à largura: com ≥1500 px o gêmeo e os dois
gráficos ficam lado a lado; entre 1100 e 1499 px o gêmeo fica à esquerda e os
gráficos empilhados à direita; abaixo de 1100 px o gêmeo fica acima e os
gráficos empilhados. A altura das colunas e dos gráficos é calculada a partir da
área da aba: em 1920x1080, 1366x768, 1366x700 e 1280x800 a aba cabe inteira, sem
rolagem; em 900x650 só há rolagem vertical (nunca horizontal). **Parar motor**, **Armar motor** e
**Ativar controle** ficam na lateral direita do cabeçalho, sempre visíveis, e o
wrap dos textos do gêmeo é recalculado a cada mudança de tamanho.

**Pausar gráfico** congela as curvas; aquisição, histórico e CSV continuam.
Acima de cada gráfico, os toggles **Antes do filtro**, **Após o filtro** e **I2C**
controlam a visibilidade das curvas daquele encoder; a legenda fica acima da
área do desenho, sem cobrir as curvas. Ocultar uma curva não interrompe
aquisição, histórico ou CSV. Ao reativá-la, o gráfico recupera o trecho guardado;
durante a pausa, mantém os pontos congelados até retomar.
O gráfico da haste mostra o ângulo em radianos centrado em zero, sem saltos
na passagem por 0/2π; um eixo secundário à direita repete a escala em graus,
convertida do eixo em radiano (rad × 180/π). O gráfico do motor mostra a
velocidade angular da roda em rad/s, derivada dos ângulos do encoder. Por
padrão os dois gráficos usam auto-fit no eixo Y: o checkbox **Y automático**
começa marcado e o eixo acompanha só as curvas habilitadas do trecho visível,
sem margem. As opções de Y automático são independentes em **Escala e zoom**;
zoom ou arraste desativa o auto-fit apenas do gráfico usado e congela os
limites atuais. **Aplicar aos dois** aplica os limites numéricos aos dois eixos
Y (rad na haste, rad/s no motor) e desliga o ajuste automático; o item
**Auto-Fit** do menu de contexto do gráfico reflete a mesma opção. **Seguir
tempo** acompanha os dados novos. Roda do mouse e arraste exploram as curvas e
desativam o acompanhamento. **Restaurar** volta ao auto-fit dos dois gráficos,
ao acompanhamento do tempo e ao padrão −π..π dos campos de escala manual;
**Limpar** apaga o histórico visual. O histórico guarda até 60000 quadros e a
janela aceita até 300 s. Desenho lento pode perder pontos visuais; o CSV
conserva os quadros recebidos e aceitos.

O gráfico usa o timestamp de cada encoder, ignora amostras repetidas e interrompe
a curva em falhas, trocas de modo ou passagem por ±π (para não ligar +π a −π).
A velocidade da roda usa a diferença angular
mínima entre amostras, então a passagem por 0/2π não gera salto. Reset e mudança
confirmada dos ajustes começam outro histórico visual; o CSV mantém os trechos. A
idade das amostras é medida no ESP32 antes de transmitir, sem incluir o atraso da
serial/computador.

### Gêmeo digital

Na aba **1. Bancada**, escolha **Ao vivo**, **Reprodução** ou **Simulação**.
O desenho separa haste, pivô, roda, referência de equilíbrio, batentes físicos e
limite angular do LQR. A vista 2D espelha o eixo horizontal para coincidir com a
montagem física: θ positivo desenha a haste, a referência de equilíbrio, os
batentes e o limite LQR para a esquerda; a altura acima do pivô é preservada. Os
valores numéricos continuam na convenção do firmware. A qualidade da amostra
(válida, antiga, inválida, lacuna, reinício) aparece em `qualidade:`. O torque
estimado é `sensor_direction × Kt × Iq`, no mesmo sentido do torque comandado: o
sentido da montagem é inferido do par corrente alvo/torque do quadro de controle.
O torque entregue pela simulação aparece em `τ_entregue:`. Sem modelo
identificado, a vista mostra o ângulo medido.

O texto de status usa uma linha por grandeza no formato `PARÂMETRO: VALOR`, com
números de largura e precisão fixas (sinal + largura) e `—` para indisponível; é
reescrito no máximo a cada 0,25 s e o desenho continua acompanhando a telemetria
a ~30 Hz. Sem mudança de conteúdo o texto não é reescrito e a altura do texto é
fixa (uma linha por grandeza), sem reflow.

A roda mostra sempre um ponteiro na posição relativa do encoder (zero do
encoder) e uma seta de rotação derivada de ω_roda relativa, na convenção
espelhada: com `direction +1`, ω>0 desenha anti-horário e ω<0 horário (invertido
para `direction −1`). O status escreve a rotação da vista espelhada em
`rotação:`, a partir de ω_roda rel. Sem modelo identificado, usa-se
`direction +1` apenas para desenhar a posição relativa e o status mostra
`sentido: +1 (assumido)` e `marcador: relativo (+1 assumido)`.

- **Ao vivo:** acompanha a aquisição. Perda de conexão e dados antigos são
  indicados no desenho. O aviso mostra o instante da amostra e a idade desde a
  aquisição, para não confundir "amostra de X s" com idade. A animação não
  interpola valores usados nas métricas.
- **Reprodução:** informe um CSV, JSON ou JSON.GZ e use **Abrir registro**.
  Em JSON com vários ensaios, selecione o trial; `−1` escolhe o primeiro com dados.
  É possível pausar, avançar uma amostra, mudar velocidade e posição no registro.
  CSV não contém ajustes nem torque comandado. JSON informa os campos ausentes;
  seus valores padrão não são tratados como parâmetros medidos. JSON com recuo
  do relógio é rejeitado, pois suas séries separadas não preservam uma ordem
  comum entre partidas. Selecione um trial sem reinício.
- **Simulação:** em **Modelo e limites da simulação**, carregue um modelo JSON
  identificado. Os limites elétricos vêm da sessão confirmada ou de um registro
  que contenha todos os parâmetros necessários. Informe ângulo, torque assumido
  e duração; **Calcular simulação** não envia comandos. O limite LQR é comparado
  no ângulo de aquisição (θ + equilíbrio), como a proteção do firmware, e aparece
  como parada distinta de batente; o torque entregue pelo envelope é mostrado na
  legenda; a integração é Euler com dt = período/10. Batentes opcionais são
  hipóteses do operador, com rótulo próprio. **Cancelar cálculo / abertura**
  descarta a entrega pendente sem afetar a comunicação.

**Comparar com modelo** exige um registro com torque comandado e sem reinícios.
Informe o **Horizonte da comparação (s; malha aberta)** — padrão 0,5 s, faixa
0,1–10 s. A comparação reaplica o torque comandado gravado em malha aberta, sem
realimentação e sem aplicar o limite LQR: como a planta invertida é instável, o
erro cresce exponencialmente e o horizonte precisa ser curto. **Trajetórias e erro
angular** mostra a medição, a simulação, o erro, o RMSE, o erro máximo e o viés,
junto com a cobertura (amostras comparadas, inválidas, antigas, fora da simulação,
lacunas, reinícios e segmentos) e a origem da trajetória comparada: "medido
(telemetria)" ou "estimado (quadros de controle)" quando o registro não tem
telemetria. A curva de erro é interrompida entre segmentos. As métricas usam os
timestamps dos quadros do registro (aquisição na telemetria; controle quando só há
quadros de controle) e retenção do último valor simulado, sem interpolação. Dados
inválidos, antigos ou fora da simulação não comprovam concordância e são excluídos
ou separados por trechos.

O modelo inclui gravidade, inércias, acoplamento haste/roda, atrito viscoso da
roda e envelope de tensão/corrente. Não identifica atrito do pivô ou de Coulomb,
não integra transitórios elétricos L/R nem representa elasticidade de impactos.
Kt e força contraeletromotriz continuam aproximações. `direction` converte os
eixos dos encoders; o amortecimento dissipa energia nos dois sentidos. Modelos
legados com sinal de amortecimento que injeta energia são rejeitados e exigem
novo cálculo. Nenhuma animação ou simulação comprova levantamento ou
estabilização reais. As equações compartilhadas estão em
[`model.py`](../pendulum_bench/model.py).

O JSON do modelo aceita `direction`, `pendulum_inertia_kg_m2`,
`wheel_inertia_kg_m2`, `wheel_damping_nm_s` (ou `damping_nm_s`),
`gravity_torque_nm` (ou `A`/`B`) e `equilibrium_offset_deg`; o zero
geométrico vem de `geometric_zero_saved_mdeg`, `geometric_zero_mdeg` ou
`pendulum_zero_mdeg`. As chaves valem no topo ou dentro de `identification`.
Sem equilíbrio informado, assume-se 0 como hipótese (limitada a ±12°). Com o zero
do modelo conhecido, a comparação recusa registro com zero diferente.

### Aplicar e salvar ajustes

Ao conectar, a bancada lê o conjunto ativo da placa. Editar campos não muda o firmware.

- **Aplicar alterações:** envia o conjunto completo e espera confirmação. Uma
  falha na preparação mantém os ajustes anteriores. Sensor inválido não impede
  confirmar ajustes aplicados. O prazo é de pelo menos 3 s, considerando I2C.
- **Salvar na placa:** grava na NVS o conjunto do formulário. Se houver campos
  ainda não aplicados, a bancada envia o `SET`, espera a confirmação e só então
  grava. A placa sempre persiste o conjunto aplicado.
- **Recarregar da placa:** substitui os campos pelo conjunto ativo e avisa quando
  descarta alterações que não tinham sido aplicadas.

Ao concluir **Identificar polos e alinhar**, a bancada copia polos/Kt ao
formulário e grava o alinhamento automaticamente: envia `SET` do conjunto ativo
já confirmado (sem aplicar os campos editados) e, após a confirmação, `SAVE`. A
mensagem confirma a gravação; se falhar, use **Salvar na placa** com o motor
parado. R/L, KV e teste sem encoder não são salvos automaticamente. `SAVE`
continua sendo a ação que persiste `motor_align_v1`; os demais ajustes também
exigem **Salvar na placa**.

A seção **Parâmetros identificados** mostra quais valores medidos ainda não
estão nos ajustes aplicados. Aplicar e salvar ficam indisponíveis com o motor
armado, porque aplicar desarma e invalida o alinhamento.
Sem registro salvo válido, o firmware usa os valores iniciais. Erros de NVS
são informados sem apagar a flash. Desativar **Enviar leituras pela serial**
interrompe apenas os quadros de ângulo; aquisição, comandos e identificação continuam ativos.

### Filtros

O filtro atua na leitura analógica. Escolha IIR Butterworth de ordem 1–10 ou
FIR Hamming de ordem 2–64 (`ordem + 1` coeficientes). Tipo e ordem são comuns;
**Corte do motor (Hz)** e **Corte da haste (Hz)** são independentes.
Os cortes representam meia potência (−3,0103 dB) e devem ficar abaixo de metade
da frequência de aquisição de cada sensor. FIR com ordem insuficiente é rejeitado.

O IIR segue o método do livro de referência (Ibrahim & Ibrahim, *Practical Audio
DSP Projects with the ESP32*, cap. 11 §11.4.1): transformação bilinear com
prewarping, realizada em cascata de seções de segunda ordem; ordem ímpar
acrescenta uma seção de primeira ordem (cap. 13 §13.3). Cada seção tem ganho
unitário em corrente contínua. Ordens altas estreitam a transição perto do corte
e aumentam o atraso de fase; `tests/test_low_pass_filter.cpp` confere a resposta
medida contra a curva de Butterworth analítica (ordens 1–10) e contra o
Exemplo 11.2 do livro.

Se o intervalo entre leituras ultrapassar 1,5 vez o período configurado, o
firmware reinicia o histórico. A primeira saída coincide com a entrada. Quando
isso ocorre continuamente, as curvas ficam sobrepostas mesmo com o filtro
configurado. Confira **Períodos perdidos** em Diagnóstico: reduza **Conversões
ADC por amostra** ou aumente os intervalos de aquisição. A telemetria pode
omitir amostras intermediárias; seu intervalo não mede sozinho a cadência do ADC.

Na bancada de 03/11/2026, 16 conversões e períodos de 2/5 ms excederam a
capacidade da aquisição analógica. Com uma conversão e os mesmos períodos,
as perdas cessaram e as curvas passaram a apresentar valores distintos. Esse
ajuste foi aplicado somente na sessão, sem alterar os ganhos LQR nem gravar na NVS. O
[registro da medição](measurements/analog_filter_2026-11-03.json) contém os ajustes
e a comparação antes/depois.

A GUI informa o atraso FIR: `ordem * intervalo / 2` por encoder. IIR tem atraso
dependente da frequência. Para comparar filtros, mantenha cortes e intervalos
iguais e registre cada configuração em um ensaio. O CSV guarda medições, sem
os ajustes; anote a configuração de cada ensaio. A
[arquitetura](architecture/README.md#aquisição-e-estimador) explica os cortes
iniciais de 20 Hz no motor e 10 Hz na haste.

## Encoders e calibração

| Sensor | OUT | SDA | SCL | Barramento |
| --- | --- | --- | --- | --- |
| Motor | GPIO13 | GPIO23 | GPIO5 | I2C1 |
| Haste | GPIO15 | GPIO19 | GPIO18 | I2C0 |

Alimente os AS5600 com 3,3 V e GND comum. Cada sensor usa `0x36` em barramento
separado. No modo analógico, OUT e I2C precisam estar ligados: antes de aceitar
amostras, o firmware verifica `CONF_H/L`, configura OUT, força modo contínuo
`PM=00` e desliga o watchdog `WD=0`. A primeira amostra após escrever é descartada
para estabilização. Nos dois modos, a conferência de `CONF_H/L` é cacheada por
100 ms: um reset do sensor é detectado nesse prazo e aplicar ajustes força nova
conferência. No analógico, o cache evita uma transação I2C por amostra e libera o
período de aquisição. No modo I2C, confere PM/WD e preserva OUT.
Esse modo não depende da faixa analógica do DAC.

O [datasheet do AS5600](https://look.ams-osram.com/m/7059eac7531a86fd/original/AS5600-DS000365.pdf)
define intervalos de 5, 20 e 100 ms nos modos de economia. O watchdog pode
selecionar LPM3 após um minuto sem movimento. Esses modos não servem como
base para a comutação e o LQR a poucos milissegundos. Ler I2C mais rápido não
garante um ângulo novo: a captura de 03/11 mostrou degraus de cerca de 100 ms
no motor, mesmo com quadros a cada 5 ms. A escrita permanece restrita a CONF;
não altera posições programadas, filtros internos nem OTP.

No modo analógico, os dois encoders usam **OUT REDUCED (10–90% VCC)**.
REDUCED/FULL define a faixa elétrica de OUT; ANALOG/I2C define a fonte do ângulo.
Em FULL (0–100% VCC) a saída chega a ~3,3 V; com a atenuação de 12 dB o ADC do
ESP32 satura perto de 3,1 V (raw 4095), a amostra vira `ADC_SATURATED` e é
descartada. REDUCED mantém uma volta completa em 330..2970 mV, abaixo do fundo
de escala. OTP e faixa angular permanecem intactas. O sensor representa uma
volta completa; posicione os 180° de movimento da haste longe dos extremos da saída.

Os extremos iniciais são **330/2970 mV nos dois encoders**.
Os campos **ADC a 0°/360°** definem a conversão de tensão em uma volta completa.
Zero e sentido valem em ADC e I2C; alterar esse zero compartilhado não elimina
a diferença entre os dois caminhos.

### Calibração automática por I2C

Em **2. Configuração e calibração → Sensores e calibração**, clique em **Calibrar e salvar** no encoder desejado.
Use modo analógico com telemetria ativa e aplique campos editados antes de iniciar.
Gire manualmente e devagar: uma volta completa no motor ou 180° na haste. A bancada
coleta posições, calcula os limites, envia `SET` e, após sua confirmação, envia
`SAVE`. **Salvo na NVS** aparece somente após a confirmação do commit. A coleta
pode ser cancelada antes da aplicação; termina sem enviar ajustes se faltar
cobertura após 90 s. Mantenha o motor desabilitado durante a coleta manual.

Os dois encoders usam OUT **REDUCED (10–90% VCC)**; as colunas da calibração
mostram **Motor · REDUCED (10–90% VCC)** e **Haste · REDUCED (10–90% VCC)**.
A mudança de faixa da haste exige recalibrar a haste (ajuste ADC↔I2C) e invalida
a referência de equilíbrio adaptativo da haste; recalibrar a haste não afeta o
alinhamento do motor. Ajustes salvos por firmware anterior são ignorados no
boot: ao atualizar, reaplique os ajustes, recalibre os encoders e refaça o
alinhamento do motor. A faixa aceita continua ampla (−500..4000 mV, mínimo < máximo).

No encoder do motor, **Calibrar com o motor e salvar** dispensa o giro manual. A placa gira
o rotor em malha aberta por 1,25 volta a cerca de 0,5 rad/s e a bancada usa a
mesma coleta e o mesmo ajuste. A velocidade elétrica é corrigida pela leitura do
encoder, então o giro não exige alinhamento prévio. Mantenha a haste presa e a
roda livre, com leitura analógica e telemetria ativas. A ponte desliga sozinha
na etapa 16; sem cobertura em 45 s, ou se a proteção de corrente, o prazo do
controle ou a amostra interromperem o ensaio, nada é aplicado. `SPIN` é a
etapa 15 e a conclusão 16 no resultado do motor. Aplicar a calibração invalida
o alinhamento elétrico: refaça **Identificar polos e alinhar** antes do LQR ou
de ensaios que dependam do alinhamento.

O ajuste usa tensão ADC anterior ao filtro e ANGLE por I2C. Desfaz o zero e
sentido da referência e estima o instante correspondente ao ADC pelos timestamps.
Descarta leituras inválidas, repetidas, perto da passagem de volta ou com movimento
acima de 1 rad/s. Reúne médias em setores de 10°, com pelo menos cinco amostras
por setor: exige 24 setores distribuídos pela volta no motor e 16 na haste,
além de um percurso real de 180° na haste. Isso evita que uma posição
parada domine a regressão.
O ajuste inicial exige amplitude efetiva de 1000..4500 mV e resíduo menor
que 2% dessa amplitude. A faixa REDUCED da haste, 2640 mV, continua dentro
dessa amplitude. Depois estima a tensão em 33 posições de uma volta
e interpola entre elas. A tabela exige tensões crescentes, correções de até
120 mV e resíduo final RMS de até 0,005 rad, com pico de até 0,015 rad. Um OUT constante ou sem relação consistente com I2C
encerra a calibração sem aplicar ou salvar ajustes.

```text
V_ADC[i] = V_min + (V_max - V_min) * i/32 + correção_mv[i]
ANGLE = interpolação inversa entre as tensões da tabela
```

Os limites são extrapolados para 0° e 360°; o movimento de 180° da haste não
vira uma volta inteira. São coeficientes da conversão ADC em mV, que podem
incluir um mínimo negativo ou máximo acima de 3300 mV. A faixa permitida é
−500..4000 mV para o mínimo e 1..4000 mV para o máximo, com mínimo menor que máximo.
As tensões físicas dependem da alimentação de 3,3 V; no modo analógico o firmware mantém OUT em REDUCED (10–90% VCC) nos dois encoders.

Ao concluir, compare as curvas em outras posições. O resíduo mostrado mede o
desvio das médias coletadas após a correção por 32 faixas. Essa correção
compensa ganho, offset e a curvatura medida do ADC antes do filtro e do controle.
Na haste, a reta continua fora da região percorrida. Ruído e deriva ainda podem
deixar erro residual; confira outras posições após calibrar.
Avisos magnéticos continuam visíveis e são indicados no resultado da coleta.
ANGLE e OUT derivam da mesma medida do AS5600; a referência I2C evita a conversão
adicional do ADC do ESP32. No modo analógico, essa referência de comparação é
atualizada a cada quatro amostras e reaproveitada nas demais com o timestamp
original, porque a curva I2C do sensor anda em degraus; a curva verde fica em
patamares e não atrasa a aquisição.
[Registradores ANGLE/OUT do AS5600](https://www.mouser.com/pdfdocs/AMS_AS5600_Datasheet_EN.PDF).

O ADC pode saturar antes de 3,3 V; uma conversão em 4095 é inválida e não pode
ser recuperada por calibração. Por isso o firmware usa OUT REDUCED nos dois
encoders no modo analógico: a saída fica em 330..2970 mV, longe do fundo de
escala (~3,1 V com atenuação de 12 dB). Confira também o efeito dos pull-ups
de 4,7 kΩ da MKS em GPIO13/15. O datasheet especifica carga mínima de 100 kΩ
para FULL e 10 kΩ para REDUCED. A validade analógica indica aquisição sem erro
ou saturação; um OUT desconectado pode produzir tensão aparentemente válida.

### Diagnóstico dos sensores

Use a etapa de aquisição junto com o erro:

| Etapa / resultado | Interpretação |
| --- | --- |
| `CONFIG_READ`, `CONFIG_WRITE`, `STATUS_READ`, `ANGLE_READ` | Falha na transação I2C; confira alimentação, GND, SDA/SCL e pull-ups. `0x103` sozinho não identifica a causa. |
| `CONFIG_VERIFY` / `0x108` | O modo OUT relido difere do solicitado. |
| `MAGNET` / `0x108` | STATUS respondeu, mas o ímã está ausente, fraco ou forte demais. |
| `ADC` | Falha ou saturação da leitura analógica. |
| `SETTLING` | Amostra descartada após alterar OUT. |

O ângulo I2C exige MD=1 (`STATUS & 0x20`). Com MD=1, ML/MH geram aviso de
campo fraco/forte, sem descartar ANGLE. `STATUS=0x33` permite ler com aviso de
ímã fraco; `0x67` permite ler sem aviso. MD=0 continua inválido (`0x108`).
Falhas I2C, saturação ADC e falhas de configuração continuam erros.
Confira magnetização diametral, distância e alinhamento. O ADC pode produzir
ângulo enquanto I2C rejeita o campo. STATUS é consultado para a referência
verde, sem invalidar o resultado analógico.
`CONF_L=0x00` corresponde a FULL; `0x10`, a REDUCED. No modo analógico, a etapa
esperada de OUT é REDUCED (`CONF_L=0x10`) para motor e haste; no modo I2C o OUT
é preservado. A GUI mostra OUT <observado> (esperado REDUCED).

Se a etapa chega a `MAGNET`, o barramento comunica; inverter SDA/SCL não corrige
o campo magnético. Registradores não lidos aparecem como `-1`. Trocar ajustes,
reset, desconexão ou ausência de diagnóstico por 3 s limpa o texto antigo.

## Problemas de inicialização

### Upload fica em Connecting

Feche a bancada e o monitor serial. Em placas com somente RESET/RST, conecte
IO0 a GND durante a gravação e pressione RESET se necessário. Ao terminar,
retire o jumper e pressione RESET para executar o firmware. GPIO0 é reservado
para boot/gravação; Kconfig, CMake e driver rejeitam seu uso pela aplicação.
A net `I_0` da MKS é GPIO15. Consulte a
[seleção de boot da Espressif](https://docs.espressif.com/projects/esptool/en/latest/esp32/advanced-topics/boot-mode-selection.html).

### GUI não abre ou falha com MIT-SHM

O Devcontainer usa X11/OpenGL 3 e Mesa, compartilhando `/tmp/.X11-unix` com o host.
Wayland precisa de XWayland e `DISPLAY`.
Erro `BadValue / MIT-SHM / X_ShmPutImage` pode indicar IPC incompatível: aplique
os mounts e `--ipc=host` com **Dev Containers: Rebuild Container**.
Atualizar pacotes ou reiniciar o terminal não aplica esses recursos.

As dependências Python são instaladas pelo Dockerfile. Mudanças em `pyproject.toml`
exigem **Dev Containers: Rebuild Container**. Fora do ambiente do VS Code, use
`$HOME/.platformio/penv/bin/python`.
`--no-plot` permite registrar dados sem display.

Ctrl+C cancela a sessão, inclusive durante descoberta ou chamada nativa da GUI.
O processo principal supervisiona a janela em um processo filho e encerra o
processo gráfico; antes de fechar a serial, a bancada tenta enviar `DISABLE`. Sem
a confirmação, o desarme efetivo depende do watchdog de heartbeat do firmware.
A verificação inicial de X11 tem limite de 3 s. O CSV descarrega cada quadro de
ângulos validado e inclui os ângulos brutos, filtrados e as referências I2C.

## Protocolo serial

O esquema está em [`proto/telemetry.bitproto`](../proto/telemetry.bitproto).
O compilador bitproto 1.3.2 é instalado pelo Dockerfile através de `.[dev]`.
Os bindings C gerados ficam em `src/telemetry/generated/`; o CMake os regenera ao configurar o build. Para gerar manualmente:

```sh
python3 scripts/generate_protocol.py
```

O C é gerado com `-O --endian=little`, sem biblioteca de runtime. O Python
usa `struct` e conversão de inteiros little-endian para os ângulos de 24 bits.
Todos os campos continuam alinhados em bytes. Os testes executam os codecs
C e Python nos dois sentidos para verificar tamanho, ordem, escala e sinais.

O transporte é `0x00 | COBS(PB, versão, tipo, payload bitproto, CRC16) | 0x00`.
A versão é 10. Firmware e bancada precisam ser atualizados juntos; quadros de
versões anteriores são rejeitados. O CRC16-CCITT usa polinômio `0x1021`, valor inicial `0xffff`,
sem reflexão, e cobre o cabeçalho e o payload; seus bytes são little-endian.
COBS divide sequências de 254 bytes não nulos em blocos. Os buffers são de
384 bytes e aceitam os ajustes completos do registro atual (260 bytes). O delimitador
zero recupera o próximo quadro após ruído ou dados truncados.
Buffers têm tamanho limitado; frames inválidos nunca executam comandos.

| Tipo | Mensagem bitproto | Payload | Total na serial |
| --- | --- | --- | --- |
| 1 | `EncoderTelemetry` | 99 B | 108 B |
| 2 | `EncoderStatus` | 19 B | 28 B |
| 3 | `SettingsSnapshot` | 261 B | até 271 B |
| 4 | `BenchCommand` (ações sem ajustes) | 5 B | 14 B |
| 4 | `BenchSettingsCommand` (`SET`) | 260 B | até 270 B |
| 4 | `BenchMotorCommand` (`MOTOR`) | 38 B | 47 B |
| 5 | `ControlTelemetry` | 49 B | 58 B |
| 6 | `WireMotorIdentification` | 38 B | 47 B |
| 7 | `WireMotorDiagnostic` | 47 B | 56 B |
| 8 | `WireMotorDriveDiagnostic` | 45 B | 54 B |
| 9 | `WireSystemDiagnostic` | 31 B | 40 B |
| 10 | `WireCurrentSenseDiagnostic` | 17 B | 26 B |
| 11 | `WireInductanceDiagnostic` | 30 B | 39 B |
| 12 | `MotionTelemetry` | 53 B | 62 B |
| 13 | `BalanceTelemetry` | 30 B | 39 B |
| 14 | `BurstTelemetry` (rajada) | 18 B | 27 B |

A 921600 baud, um quadro de ângulos leva cerca de 1,17 ms em 8N1.
Com envio a cada 5 ms, ocupa 23,4% da capacidade do enlace; ajustes e
os dois diagnósticos por segundo acrescentam 302 B/s. Estado do controle e
identificação a 20 Hz acrescentam 2100 B/s; o diagnóstico do driver acrescenta
1120 B/s a 20 Hz, e EN/PWM/ângulos acrescentam 1080 B/s a 20 Hz. O diagnóstico
do ESP32 acrescenta 40 B/s, a 1 Hz. ADC/offsets de corrente acrescentam 520 B/s
a 20 Hz; o contexto da indutância acrescenta 780 B/s, também a 20 Hz. O heartbeat usa o sentido PC → ESP32:
14 bytes a cada 50 ms, ou 280 B/s (antes, 4900 B/s). A redução dos quadros de
ângulos economiza outros 2000 B/s a 200 Hz. Isso não mede a latência
USB, do sistema operacional ou do desenho da GUI. `MotionTelemetry` acrescenta
1240 B/s a 20 Hz. A rajada de `BurstTelemetry`, quando solicitada, envia um
quadro por tick do FOC (2 kHz no padrão): cerca de 54 kB/s, 59% do enlace,
durante 2 s. Desative o envio de ângulos antes; o `capture --burst` do
benchmark faz isso e restaura o valor ao terminar.

### Reset e memória do ESP32

`WireSystemDiagnostic` informa o tempo desde o boot, o motivo do último
reset do ESP-IDF, os códigos brutos de reset das duas CPUs, heap livre/mínimo
e menor folga de stack das tasks de controle, aquisição e serial, em bytes.
Também publica a duração do corpo da task de controle e a do MotorDriver::update
(FOC) em microssegundos, com o maior valor desde o relatório anterior. Comparar
esse máximo com o período do tick mostra a margem para aumentar a taxa; no
relatório seguinte o máximo recomeça em zero. Ao aplicar ajustes, a janela do
máximo é reiniciada e as duas primeiras medições são ignoradas: a primeira
leitura do ADC contínuo pode esperar até 2 ms pelo primeiro frame, o que não é
trabalho do tick e não deve aparecer como máximo.
A aba **3. Diagnóstico** mostra esses valores e os descartes da apresentação. O motivo permanece disponível
após reconectar e não é apagado por Parar motor.

### Pulsos da indutância

`WireInductanceDiagnostic` é a mensagem de tipo 11.
Informa eixo, estado (`InductanceStatus`), tentativas/96, lotes aceitos/4, espera
programada, tempo entre a confirmação do PWM e a conclusão do frame do ADC contínuo
da fase usada (o carimbo do frame; erro de até um período de amostragem, 50 us),
corrente de base, variação de corrente e `R·ΔI/V`, em milionésimos.
Valores de corrente são assinados em µA e os tempos estão em µs. O contexto
permanece na falha. Entre lotes, mostra o último pulso; no fechamento de cada
lote, mostra suas médias. A seção **Motor e operação** da aba **2. Configuração e calibração** mostra o motivo concreto: resposta
fraca, corrente estabilizada, aquisição fora do prazo, PWM sem confirmação,
ruído excessivo ou resultado fora da faixa. Não cria leituras adicionais fora
do próprio ensaio. A corrente acima do limite continua sendo falha imediata.

### ADC e offsets da corrente

`WireCurrentSenseDiagnostic` é a mensagem de tipo 10.
Informa as tensões calibradas lidas no ADC1 e os offsets medidos com EN baixo.
`-1 mV` indica valor ainda indisponível. A validade
informa se a leitura de ambos os canais foi concluída. Não cria outra aquisição:
usa o contexto já registrado por `MotorDriver`, inclusive na falha. A aba
A seção **Motor e operação** da aba **2. Configuração e calibração** mostra esse diagnóstico a 20 Hz. Na falha de alinhamento, as
correntes do tipo 7 são médias da janela; as tensões do tipo 10 pertencem à
última tentativa de leitura, e não representam as médias dessa janela.

No enum do ESP-IDF, 1 indica energização, 4 panic, 5 watchdog de interrupção,
6 watchdog de task e 9 brownout. Os códigos da ROM são outro enum e aparecem
separadamente. O firmware não aumenta nem desativa watchdogs. Um reset durante
ensaio deve ser investigado pelo motivo e pelo backtrace do arquivo bruto.
O diagnóstico usa o tipo 9.

### Configuração

`GET` lê o conjunto ativo. `SET` recebe o conjunto completo. `SAVE` persiste o
conjunto ativo, sem parâmetros extras. `BenchCommand` contém somente o
identificador de 32 bits e a ação de um byte. `SET` usa
`BenchSettingsCommand`, com esse prefixo seguido dos ajustes completos.
`MOTOR=13` usa `BenchMotorCommand`, com o prefixo e as referências manuais.
O parser exige o tamanho exato de cada ação: rejeita `SET` sem ajustes e ações
simples com bytes extras. As ações são `GET=0`,
`SET=1`, `SAVE=2`, `STATUS=3` (somente resposta), `ENABLE=4`, `DISABLE=5`,
`CALIBRATE=6`, `HEARTBEAT=7`, `MEASURE_RL=8`, `MEASURE_KV=9`, `TEST_DRIVE=10`,
`ARM=11`, `SPIN=12` e `BURST=14`. `BURST` inicia 2 s de rajada de alta taxa
sem alterar acionamento ou ajustes; a resposta confirma apenas o início. `ARM` liga a ponte com alvo de corrente zero, sem ativar
o controle, e exige alinhamento válido; a confirmação não indica movimento. `SPIN`
gira o rotor em malha aberta para a calibração do encoder do motor (etapa 15,
conclusão 16) e desliga ao completar 1,25 volta. `DISABLE` desarma e interrompe
ensaios.
`CALIBRATE`, `MEASURE_RL` e `MEASURE_KV` confirmam o início do ensaio; o
resultado chega em `WireMotorIdentification`. `TEST_DRIVE` inicia o teste manual
de 3 s sem encoder (etapa 13, conclusão 14); ele não produz parâmetros nem
alinhamento. A confirmação serial indica apenas que o teste começou. `HEARTBEAT`
não recebe resposta.
`AcquisitionSettings` contém o modo em um byte e os demais campos como
um vetor de 48 inteiros assinados de 32 bits, seguido por duas tabelas de 31
correções ADC em mV, uma por encoder. Cada correção usa um inteiro assinado de
8 bits. Os extremos têm correção zero; a tabela inicial inteira é zero.
Os valores 43–44 são `motor_rate_cutoff_hz` e `pendulum_rate_cutoff_hz` (1–1000 Hz).
Os quatro seguintes configuram o equilíbrio adaptativo: habilitação, tempo em ms,
deslocamento máximo em mdeg e velocidade máxima em mdeg/s.
O boot lê esses valores do registro `settings_v11` e não grava flash.

### Rajada de alta taxa

`BURST=14` liga uma janela de 2 s em que cada tick do FOC envia um
`BurstTelemetry`: sequência, instante truncado em 32 bits, corrente de
quadratura em mA (16 bits), velocidade bruta do encoder do motor em mrad/s e
torque comandado em µN·m (ambos em 32 bits, porque os tetos da bancada não
cabem em 16). A sequência indica lacunas (quadros descartados por fila cheia ou
perda serial). A rajada tem prioridade sobre os diagnósticos
periódicos e não muda o acionamento; ao terminar, o envio normal continua.
Serve para espectros de 10 Hz a 1 kHz do acionamento (ruído/ripple), não para
a operação normal. Use `python3 -m scripts.benchmark_control capture --burst`,
que desativa a telemetria de ângulos durante a janela e grava `burst.csv`.

Os 48 valores mantêm esta ordem (os 21 primeiros campos são descritos abaixo; os demais estão no
[manual do controle](motor_control.md#ajustes)):

| Campo | Unidade / valores | Faixa | Valor inicial |
| --- | --- | --- | --- |
| `read_mode` | modo | `ANALOG`, `I2C` | `ANALOG` |
| `motor_period_us` | us | 1000–1000000 | 5000 |
| `pendulum_period_us` | us | 1000–1000000 | 10000 |
| `i2c_hz` | Hz | 10000–400000 | 400000 |
| `i2c_timeout_ms` | ms por transação | 10–1000 | 20 |
| `oversampling` | conversões ADC | 1–64 | 8 |
| `motor_filter_cutoff_hz` | Hz | 1–1000 | 20 |
| `adc_vref_mv` | mV, reserva sem eFuse | 1000–1200 | 1100 |
| `motor_min_mv` | mV, extremo efetivo ADC | −500–4000 | 330 |
| `motor_max_mv` | mV, extremo efetivo ADC | 1–4000 | 2970 |
| `motor_zero_mdeg` | milésimos de grau | 0–359999 | 0 |
| `motor_reverse` | sentido invertido | 0, 1 | 0 |
| `pendulum_min_mv` | mV, extremo efetivo ADC | −500–4000 | 330 |
| `pendulum_max_mv` | mV, extremo efetivo ADC | 1–4000 | 2970 |
| `pendulum_zero_mdeg` | milésimos de grau | 0–359999 | 0 |
| `pendulum_reverse` | sentido invertido | 0, 1 | 0 |
| `telemetry_enabled` | transmitir ângulos | 0, 1 | 1 |
| `telemetry_period_ms` | ms | 2–10000 | 5 |
| `filter_type` | tipo | 0 = IIR Butterworth; 1 = FIR Hamming | 0 |
| `filter_order` | ordem | IIR: 1–10; FIR: 2–64, quando realizável | 1 |
| `motor_supply_mv` | mV, tensão informada da fonte MKS | 12000–24000 | 12000 |
| `pendulum_filter_cutoff_hz` | Hz | 1–1000 | 10 |

`motor_supply_mv` informa a fonte conectada à MKS (12–24 V), sem medi-la ou
regulá-la. Essa faixa não confirma a tensão admissível do motor. `MotorDriver` usa o valor para converter tensão em PWM. A calibração dos sensores em 3,3 V
e os cortes não são recalculados ao mudar esse campo.

Os extremos de cada sensor também precisam satisfazer `min_mv < max_mv`.
No modo analógico, cada corte deve ser menor que `500000 / period_us` Hz usando
o período do respectivo sensor. Um corte de motor a 80 Hz, por exemplo, é válido
com motor a 200 Hz e haste a 100 Hz quando a haste usa seu próprio corte de 10 Hz.
FIR precisa atingir meia potência em cada corte com a ordem comum escolhida.
O zero e o sentido valem nos dois modos; extremos, sobreamostragem e filtro
atuam no caminho analógico. Nesse caminho, o driver confere REDUCED em `CONF_L`
nos dois encoders antes de ler, mas repete a conferência no máximo a cada 100 ms,
e não escreve a OTP do AS5600. Atrasos em relação ao período solicitado aparecem
nos contadores de períodos perdidos.

`SettingsSnapshot` inclui o identificador, a ação e o status (`OK=0`,
`BUSY=1`, `INVALID=2`, `ERROR=3`), seguidos pelo conjunto ativo.
`OK` confirma leitura, aplicação ou salvamento, conforme a ação. `INVALID`
rejeita valores fora das faixas; `ERROR` informa falha na preparação dos recursos
ou na gravação NVS. `BUSY` rejeita outro pedido enquanto um `SET` está em andamento.
`DISABLE` é aceito mesmo durante outro pedido. `SAVE` desabilita antes de
gravar na flash. A ação `STATUS=3` anuncia o conjunto ativo a cada segundo, mesmo sem ângulos.
Anúncios e confirmações não entram no CSV de medições.

O parser verifica versão, tipo, tamanho e CRC antes de decodificar.
O firmware valida os ajustes completos antes de aplicá-los.
O protocolo ASCII anterior foi substituído; atualizar apenas a bancada não basta.

### Persistência

`SAVE` responde `OK` após `nvs_commit()`; falhas de abertura, escrita ou commit
retornam `ERROR`. A NVS existente não é apagada. O registro atual é
`pendulum/settings_v11` (260 bytes), validado no boot. Os limites de tensão são
assinados para guardar extremos efetivos negativos. Sem registro válido, valem
os ajustes iniciais.

Registros de versões anteriores são ignorados: não há migração entre layouts.
Ao atualizar de um firmware antigo, reaplique os ajustes, recalibre os encoders
e refaça a identificação de polos e o alinhamento do motor; revalide a
referência de equilíbrio adaptativo `balance_adc_v1`. O registro
`motor_align_v1` não é apagado, mas só é restaurado no boot quando a assinatura
do encoder do motor coincide com os ajustes ativos.

O gerenciador segue o papel de armazenamento do
[NVSManager de referência](https://github.com/OxeBots/embedded-drivers/tree/main/NVSManager).

### Ângulos e diagnósticos

`EncoderTelemetry` inclui sequência de transmissão, sequência de aquisição,
instante do quadro, modo, duas leituras e contadores de períodos perdidos.
Cada leitura inclui timestamp de 64 bits em us, ângulo após o filtro,
ângulo antes do filtro, erro `esp_err_t` de 32 bits e tensão em mV.
Inclui também a referência I2C: timestamp, ângulo e erro próprios,
mais STATUS magnético (`-1` se não lido). A GUI deriva os avisos de ML/MH
desses bits, sem transformar uma leitura recebida em erro de comunicação.
Os seis ângulos usam inteiros sem sinal de 24 bits em microrradianos
(`1 unidade = 1e-6 rad`), convertidos para radianos pelo PC. Uma volta cabe
nessa faixa, mantendo a resolução anterior, menor que um passo do AS5600.
A validade de cada caminho é derivada de `error == 0`, sem transmitir quatro
flags redundantes. Os timestamps, erros e contadores mantêm suas faixas.
O CSV e a interface continuam recebendo os mesmos campos e unidades.

A curva **Antes do filtro** vem depois da calibração ADC, sobreamostragem,
zero e sentido, antes do IIR/FIR. A curva **Após o filtro** usa a mesma leitura
com o passa-baixas aplicado. Azul mostra o resultado; laranja, a entrada.
A curva verde **I2C** mostra ANGLE sem filtro do firmware, com o mesmo zero
e sentido. STATUS e ANGLE são lidos juntos em uma transação de cinco bytes
(0x0B..0x0F), após o ADC. São leituras próximas, mas não simultâneas; cada
caminho tem seu timestamp. No modo analógico, a referência é atualizada a cada
quatro amostras: nas demais, `pendulum_i2c_*` e `motor_i2c_*` repetem a última
leitura real com o timestamp original, então a curva verde anda em patamares.
No modo I2C as três curvas coincidem e não há leitura extra.
As curvas não representam ADC individual nem RAW_ANGLE. As três entram no CSV;
os campos `pendulum_i2c_*` e `motor_i2c_*` conservam o resultado da referência.
O aviso aparece junto do valor I2C, enquanto a curva continua verde. Campo fora
da faixa pode reduzir a qualidade da leitura; o aviso não corrige distância ou alinhamento.

Uma falha na referência I2C interrompe só a curva verde; não invalida o ADC nem
reinicia seu filtro. Ela é tentada de novo na próxima amostra da cadência. A
consulta usa o timeout I2C configurado e pode atrasar a aquisição se o barramento
travar; os contadores registram os períodos perdidos.

A configuração de aquisição é independente do envio. Para comparar ruído
amostra a amostra com os períodos iniciais de 5/10 ms, use envio a cada 5 ms.
Um intervalo maior omite amostras intermediárias. Ajustes já salvos na NVS,
inclusive um intervalo antigo de 40 ms, são preservados: mude **Intervalo de envio**
em **2. Configuração e calibração → Sensores e calibração → Ajustes avançados** e aplique; salve se quiser mantê-lo no boot.

Um salto da sequência de transmissão indica prazo perdido, substituição na
fila do ESP32 ou perda/corrupção serial. Cada quadro tem CRC. Duplicações da
haste durante a aquisição do motor são removidas do gráfico pelo timestamp.
Falhas geram lacunas nas curvas do caminho afetado; não desenhamos o zero de uma leitura inválida.

A cada segundo são enviados dois `EncoderStatus`, mesmo sem ângulos. Eles
contêm sensor, timestamp, modo, etapa, erro, CONF_L e STATUS. Etapas são
`INIT`, `OK`, `CONFIG_READ`, `CONFIG_WRITE`, `CONFIG_VERIFY`, `SETTLING`, `ADC`,
`STATUS_READ`, `MAGNET`, `ANGLE_READ`, `ADC_RANGE` e `ADC_SATURATED`, na ordem numérica do esquema.
Registradores não lidos valem `-1`. Como a conferência de CONF é cacheada por
100 ms, as amostras entre conferências trazem CONF_L=-1 e o Diagnóstico mostra
"OUT não confirmado"; a última conferência vale até a próxima. São cópias da
aquisição: o envio não faz novas transações I2C e não grava esses registros no CSV.

A comunicação roda na task de prioridade 2; a aquisição permanece na de
prioridade 10. A aquisição não formata nem transmite bytes. Há uma cópia em
envio e uma fila de um quadro, sem acumular telemetria antiga. O controle
roda no outro núcleo e recebe os comandos de reconfiguração antes da aquisição.
SET e SAVE desabilitam a ponte antes de reconfigurar sensores ou gravar na NVS.

## Validação

No Devcontainer em execução, na raiz do repositório:

```sh
xvfb-run -a python3 -m unittest discover -s tests -v
ruff check pendulum_bench tests scripts
python3 scripts/render_architecture.py --check
xvfb-run -a -s "-screen 0 1920x1080x24" python3 -m scripts.verify_bench_workflows --output-dir docs/measurements/<pasta>
python3 -m scripts.benchmark_bench --frames 20000 --curve-points 20000 --iterations 3 --json docs/measurements/<pasta>/benchmark_after.json
xvfb-run -a python3 -m scripts.benchmark_bench_gui --duration 5 --rate 200 --iterations 3 --json docs/measurements/<pasta>/gui_reception.json --capture-dir docs/measurements/<pasta>
```

A suíte tests/ cobre protocolo, descoberta serial, sessão e reconexão, stream,
GUI em Xvfb, gêmeo (modelo, recording, twin e painel), plot_data, settings_view,
benchmark, filtros, calibração, reserva de GPIO0, modelo físico, LQR,
identificação/calibração automática, persistência de NVS e os codecs C e Python.
verify_bench_workflows percorre conectar, verificar condições, operar, analisar e
os três modos do gêmeo com placa sintética, gravando capturas e workflows.json na
pasta indicada; nenhum roteiro abre serial física. A captura exige tela Xvfb de
pelo menos 1920x1080: a aba 1 é verificada sem rolagem em 1920x1080, 1366x768,
1366x700 e 1280x800, e a captura em 900x650 é feita redimensionando a janela.

Firmware e código nativo continuam validados à parte:

```sh
pio run -e esp32dev
pio check -e esp32dev
python3 tests/test_gpio_reservation.py -v
```

Serviços do firmware usam respostas simuladas do SDK. Campo magnético, calibração
ADC, latência e períodos efetivos exigem ensaio com a placa e os sensores.

Referências: [datasheet AS5600](https://files.seeedstudio.com/wiki/Grove-12-bit-Magnetic-Rotary-Position-Sensor-AS5600/res/Magnetic%20Rotary%20Position%20Sensor%20AS5600%20Datasheet.pdf),
[ADC do ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/peripherals/adc_oneshot.html),
[pyserial](https://pyserial.readthedocs.io/en/latest/pyserial_api.html) e
[Dear PyGui](https://dearpygui.readthedocs.io/en/latest/documentation/plots.html).

O [manual do motor e LQR](motor_control.md) descreve os ensaios e a ativação do controle.
O CSV atual contém os quadros de ângulos; estado do controle e identificação
são apresentados na interface, sem colunas extras no CSV.

`WireMotorDiagnostic` usa o tipo 7. Inclui causa `MotorFault`, etapa, erro nativo, idade/intervalo da
amostra e duração do ciclo em us, limite de amostra em us, validade da corrente
e correntes A/B/C e limite em µA. A causa e as medidas são congeladas ao falhar;
quadros normais Id/Iq podem conter medidas anteriores. O diagnóstico tem envio
próprio a 20 Hz, mesmo sem telemetria de ângulos.
Sem falha, contém as correntes de fase atuais após a medição dos offsets,
mesmo com o motor parado. As correntes vêm do ADC1 em modo contínuo (DMA, 20 kHz
total); o quadro de diagnóstico publica a última amostra drenada no tick do FOC,
não um instante próprio de conversão. Novas causas distinguem as etapas do
encoder e a resposta de corrente incompatível durante o alinhamento, sem alterar
o formato.
`EncoderStatus` acrescenta as etapas `ADC_RANGE` e `ADC_SATURATED` ao final
da tabela, mantendo os índices anteriores.

### EN, PWM e ângulos do acionamento

O tipo 8 complementa o diagnóstico do driver. Seu
payload little-endian é `uint64 time_us`, dois `uint8` para EN solicitado/lido,
três `uint16` para duties A/B/C (0–2047), dois `int32` para Vd/Vq em mV,
`uint64 previous_sample_time_us`, três `int32` para ângulo anterior/atual em
µrad e velocidade em µrad/s, e `uint8 sample_valid`. As flags aceitam 0/1.
O instante coincide com o tipo 7. Uma falha conserva os registros antes da
desabilitação; o PWM lido é o registro LEDC, não uma medição no motor.
