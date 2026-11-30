# Arquitetura do firmware

Aquisição, filtros, telemetria, estimador, LQR e FOC estão implementados.
O motor começa desarmado.

[PlantUML](diagrams/firmware.puml) · [SVG](rendered/firmware.svg) ·
[Visão resumida](rendered/presentation.svg)

![Classes e tasks](rendered/firmware.svg)

## Responsabilidades

| Classe                           | Arquivo ou pasta                    | Responsabilidade                                                                        |
| -------------------------------- | ----------------------------------- | --------------------------------------------------------------------------------------- |
| `AS5600_driver`                  | `src/encoders/`                     | Adquirir ADC/I2C, configurar o sensor e tratar calibração e continuidade angular.       |
| `LowPassFilter`                  | `src/filters/`                      | Preparar e aplicar filtros IIR/FIR.                                                     |
| `Controller`                     | `src/control/`                      | Estimar o estado, calcular o LQR e ajustar a referência de equilíbrio.                  |
| `MotorDriver`                    | `src/motor/`                        | Executar FOC, comandos manuais, alinhamento e identificação.                            |
| `SerialCommandParser`            | `src/telemetry/serial_commands.h`   | Validar e reunir comandos completos.                                                    |
| `NVSManager`                     | `src/storage/`                      | Ler e gravar registros na NVS.                                                          |
| `BenchWindow`                    | `pendulum_bench/gui.py`             | Exibir controles, estado, diagnósticos e gráficos.                                      |
| `BenchSession`                   | `pendulum_bench/session.py`         | Manter a conexão, pedidos e estado confirmado, sem acessar widgets.                     |
| `BenchState`                     | `pendulum_bench/session.py`         | Entregar um instantâneo imutável da sessão e suas amostras.                             |
| `EncoderCalibration`             | `pendulum_bench/calibration.py`     | Ajustar a curva ADC com pares ADC/I2C válidos.                                          |
| `LqrCalibration`                 | `pendulum_bench/lqr_calibration.py` | Identificar a dinâmica e validar ganhos pela thread serial.                             |
| `PlantModel` / `ActuatorModel`   | `pendulum_bench/model.py`           | Reunir a dinâmica mecânica e o envelope elétrico usados no LQR e no gêmeo.              |
| `TwinLive` / `TwinReplay`        | `pendulum_bench/twin.py`            | Converter telemetria e registros em quadros do gêmeo com origem e qualidade explícitas. |
| `Recording` / `load_recording()` | `pendulum_bench/recording.py`       | Ler CSV/JSON/JSON.GZ e reconstruir eventos por `time_us`, sem abrir serial.             |
| `TwinView`                       | `pendulum_bench/twin_view.py`       | Desenhar haste, roda, referência e limites, sem gerar comandos.                         |
| `TwinPanel`                      | `pendulum_bench/twin_panel.py`      | Coordenar modos, reprodução e tarefas offline do gêmeo.                                 |

`src/main.cpp` inicializa os recursos e contém as tasks. Os ajustes de software
ficam em `src/config/bench_settings.h`; o Kconfig contém somente hardware.

## Tasks e dados compartilhados

| Task               | Núcleo / prioridade | Trabalho                                                                                                                 |
| ------------------ | ------------------- | ------------------------------------------------------------------------------------------------------------------------ |
| `acquisition_task` | 0 / 10              | Ler os encoders, aplicar filtros e confirmar ajustes.                                                                    |
| `control_task`     | 1 / 10              | Executar FOC a cada 500 us (`CONTROL_TICK_US` no build), malhas manuais com novas amostras e LQR no período configurado. |
| `bench_link_task`  | 0 / 2               | Atender UART, transmitir dados e gravar ajustes e calibrações.                                                           |

O núcleo 1 separa o FOC das esperas de I2C e ADC2. O PWM usa LEDC a 25 kHz;
as correntes de fase usam ADC1 em modo contínuo (DMA, 20 kHz total, 10 kHz por
canal) e o tick só lê o último frame pronto. O controle não acessa I2C ou ADC2.

Um timer de disparo único notifica a aquisição no próximo prazo de encoder ou
telemetria, descontando o trabalho já executado. Cada encoder mantém sua grade
absoluta; em atraso, conta os períodos perdidos e lê uma vez. Os períodos iniciais
são 5 ms no motor e 10 ms na haste. O controle recebe notificações a cada tick do
FOC (500 us no padrão; 100 us na variante de 10 kHz); a taxa do LQR é configurada
separadamente, inicialmente em 5 ms.

No modo analógico, a referência I2C de comparação é pulada no passe em que a
conferência de CONF roda, as referências dos dois encoders ficam alternadas e as
conferências usam fases diferentes (motor na grade de 100 ms, haste 50 ms depois).
Sem essa margem, duas transações de 330–390 us caem no mesmo passe e encostam na
guarda de 1,5 período do estimador quando a aquisição sobe para 2 ms (500 Hz). Em
aquisições abaixo de 2 ms a referência de comparação e a conferência de CONF saem
do passe: a conferência roda em `service_config()` e a referência em
`service_reference()`, ambas depois das duas leituras. `service_reference()` lê
a referência a 10 Hz, em fases de 25/75 ms da grade de 100 ms, e só quando a
folga até o próximo prazo comporta a transação; as amostras seguintes repetem o
resultado em cache, então a curva verde continua disponível em 1 kHz sem
deslocar o timestamp. O estimador ignora a primeira amostra publicada antes de
uma troca de ajustes. A configuração de taxas máximas
validada na bancada é aquisição de 1 ms com oversampling 2, telemetria de 10 ms
e LQR de 250 us (4 kHz). O conjunto de 5 ms continua sendo o registro da NVS até
um `SAVE` autorizado.

| Fila                  | Capacidade | Conteúdo                                                                |
| --------------------- | ---------: | ----------------------------------------------------------------------- |
| `latest_samples`      |          1 | Últimas amostras dos dois encoders; publicação por `xQueueOverwrite()`. |
| `telemetry_frames`    |          1 | Último quadro de ângulos disponível para transmissão.                   |
| `control_frames`      |          1 | Estado, correntes, identificação e diagnóstico do controle.             |
| `settings_commands`   |          1 | Ajustes enviados à aquisição.                                           |
| `acquisition_replies` |          1 | Confirmação da aquisição para o controle.                               |
| `control_commands`    |          4 | Ações enviadas pela bancada.                                            |
| `settings_replies`    |          4 | Confirmações e pedidos de persistência enviados à serial.               |

A aquisição publica após cada leitura, sem esperar o outro encoder.
Timestamps individuais identificam amostras novas. O estimador aceita repetições
sem derivar novamente; dados antigos, inválidos ou fora do prazo desarmam o motor.
As filas de quatro itens permitem atender uma parada durante um pedido pendente.

Somente `bench_link_task` acessa a UART0 a 921600 baud. Envios parciais continuam
quando há espaço no FIFO, por notificação do timer de aquisição. A serial alterna
ângulos e diagnósticos para evitar privação dos quadros de aquisição.


## Aquisição e estimador

```text
ANALOG: OUT → ADC → calibração → filtro angular → estimador
        STATUS/ANGLE por I2C → referência independente no gráfico
I2C:    STATUS/ANGLE → estimador e gráfico
```

Os dois modos usam o mesmo `Controller`. A referência I2C não substitui o ADC
no modo analógico. O driver força PM=NOM e watchdog desligado nos dois sensores.
No analógico, confirma OUT em REDUCED (10–90% VCC) nos dois encoders, o que
mantém a saída em 330..2970 mV e evita a saturação do ADC perto de 3,1 V; no
I2C, preserva OUT e confere a configuração a cada 100 ms. Uma escrita descarta a
primeira amostra para aguardar estabilização. Ímã ausente invalida o I2C; campo
fraco ou forte gera aviso.

Cada amostra ADC exige a quantidade configurada de conversões válidas e permite
até duas tentativas extras para rejeitar picos. Falhas persistentes invalidam
a amostra. O driver desfaz 0/2π antes de filtrar e retorna o ângulo em `[0, 2π)`.
Timestamp não crescente ou lacuna maior que 1,5 período reinicia o histórico.

`LowPassFilter` oferece IIR Butterworth de ordens 1–10, em cascata de seções de
segunda ordem (uma de primeira quando a ordem é ímpar), e FIR Hamming de ordens
2–64. Tipo e ordem são comuns; cortes e períodos são próprios dos encoders.
Os coeficientes são preparados ao aplicar ajustes, sem alocação durante a leitura.
O projeto usa double; o processamento por amostra usa float, porque o ESP32 só tem
FPU de precisão simples.
Os cortes iniciais são 20 Hz no motor e 10 Hz na haste. A escolha depende do
ruído, do atraso e do período de aquisição.

O estado do LQR contém ângulo da haste, velocidade da haste e velocidade da roda
relativa à haste. Diferenças circulares e timestamps próprios produzem as
velocidades. Passa-baixas de primeira ordem usam os cortes de velocidade e o
intervalo real. Esses cortes são independentes dos filtros angulares.

A correção de recuperação do I2C é aplicada pelo CMake ao fonte usado no build.
Reinicia e mascara interrupções antes de reconectar os pinos e evita que um erro
persistente na ISR impeça a task de concluir a recuperação. O SDK instalado
não é alterado. Os testes reproduzem a falha e exercitam a versão corrigida.

## Acionamento e calibração

O LQR calcula `torque_nm = −Kx`, limitado pelo teto aplicado e por `Kt * Imax`.
`MotorDriver` converte torque em corrente q e controla corrente d em zero.
Os PIs usam saturação vetorial e suspendem a integração na saturação. A tensão q
inclui a queda resistiva `R * Iq_alvo`. O alvo de corrente é interpolado
linearmente ao longo de `control_period_us` no tick do FOC; o PI e o feedforward
usam o valor suavizado, e o alvo final continua na telemetria. A conversão de corrente usa 500 mV/A e
as polaridades medidas na V3.2 Plus da bancada.

A comutação usa o ângulo bruto da fonte ativa, extrapolado entre leituras.
Polos, R/L e KV usam a mesma fonte; o filtro angular não entra na identificação.
O alinhamento mede posições médias em patamares após a ida e a volta do rotor.
Antes de liberar EN, o driver confirma os duties neutros. As correntes são
medidas mesmo parado; a proteção de corrente antecede a validação do encoder.

`ARM` energiza a ponte com alvo zero. `ENABLE` ativa o controle (malha LQR). Torque, velocidade
e posição manuais são exclusivos do LQR e avançam com novas amostras aceitas.
Posição multivoltas gera velocidade limitada; o PI de velocidade gera torque.

`LqrCalibration` executa na thread serial existente. Identifica a roda no apoio
e a haste em uma soltura com pulsos. Calcula ganhos discretos; no analógico,
avalia nove combinações de pesos com ruído, filtros e limites do motor.
O cálculo avança entre mensagens, com a ponte desligada. Dois posicionamentos
manuais continuam necessários: a partida automática do batente não está implementada.

**Calibrar e salvar LQR** autoriza validar por 25 s e gravar após confirmar
EN/PWM desligados. Antes da gravação, falha ou cancelamento desarmam e restauram
os ajustes anteriores. Uma gravação sem confirmação conserva o conjunto validado
e informa a incerteza. A operação normal do LQR não tem limite de duração.

**Calibrar centro na vertical** fica na GUI, com o motor desligado: o operador
segura a haste perto da vertical, solta e a rotina identifica o equilíbrio
gravitacional pela queda livre (`identify_equilibrium`, integral dupla de
G·sin(θ − θe)), recalcula o zero e o envia por `SET`. Não mede inércias, atrito
nem ganhos; complementa o centro geométrico dos batentes quando o LQR mantém a
haste torta e a roda gira sem parar.

## Ajustes e persistência

`SET` desarma, prepara os dois encoders e confirma os ajustes após publicar novas
amostras e atualizar o controle. Há um `SET` pendente por vez. `SAVE` também
desarma e confirma sucesso somente após gravar a NVS. No boot, só o registro
atual é lido; sem registro válido, valem os valores iniciais. Registros de
versões anteriores são ignorados, sem migração entre layouts.

`settings_v11` guarda aquisição, ganhos, limites e compensação. `motor_align_v1`
guarda polos, sentido e zero elétrico. Assinaturas dos pinos e da referência do
encoder rejeitam alinhamentos incompatíveis. O boot restaura a referência com
EN baixo e mede novamente os offsets antes de permitir armar. O alinhamento é
gravado automaticamente ao concluir a identificação (SET do conjunto ativo +
SAVE); os demais ajustes exigem SAVE explícito.

O equilíbrio adaptativo integra a velocidade absoluta da roda e ajusta uma
referência separada do zero geométrico. Saturação, movimento rápido ou afastamento
do centro suspendem o ajuste; taxa e deslocamento são limitados. A validação usa
janelas de pelo menos 60 s ou três tempos de compensação, verificando média e
RMS da roda e deriva da referência.

A referência validada tem versão e assinatura da calibração angular. ADC e I2C
possuem registros separados. Ao parar, o controle solicita salvar apenas essa
referência; a serial grava com a ponte desligada e devolve o resultado por atomics.
Novos acionamentos aguardam a conclusão. Os demais ajustes da sessão permanecem
temporários.

## Proteções e interface

Amostras inválidas, antigas, fora de sincronia, atrasos de controle, limites de
movimento e perda de heartbeat desarmam o motor. A primeira causa da parada é
conservada durante a queda. Não há rearme automático; `DISABLE` interrompe também
os ensaios. Habilitação e comandos manuais não são persistidos.

`BenchSession` é a única dona da conexão, do CSV, do heartbeat e dos pedidos.
Sua thread recebe dados e atende a parada e o cancelamento sem esperar pelo
desenho. `poll()` reduz os eventos em ordem e entrega `BenchState`; a janela
mantém apenas o formulário, os históricos e os estados de apresentação.
`active_settings` vem da confirmação serial; `saved_settings` só é conhecido
após confirmar uma gravação. Um `GET` não comprova persistência.

Cada `SampleRecord` conserva o timestamp de aquisição, a geração dos ajustes
e o controle e equilíbrio que já haviam chegado naquele ponto. O gêmeo usa
esse contexto por amostra, sem antecipar o último controle de um lote.
Alterar os ajustes cria outra geração; salvar o mesmo conjunto não a altera.
A fila de amostras é limitada e conta descartes da apresentação. O CSV recebe
os quadros antes dessa fila e não perde dados por lentidão do desenho.

`run_gui()` supervisiona o processo gráfico para permitir Ctrl+C durante
bloqueios de X11/OpenGL. Pausa e zoom afetam a apresentação. O fechamento normal
pede `DISABLE` pela thread antes de fechar a conexão; sem resposta, a bancada
não declara que a ponte desligou. A proteção de perda de heartbeat continua
pertencendo ao firmware.

A política de descoberta é única: `discovery.scan_decision()` classifica a
varredura (conectar à única placa, escolher entre várias ou repetir);
`__main__.discover_port` (terminal) e `BenchSession._resolve_port` (GUI)
mantêm apenas o laço e a interação. O evento de parada chega a `scan_ports()`
e `probe_port()`.

`settings_view.py` concentra unidades e conversão do formulário; `plot_data.py`
monta as curvas escolhidas pela apresentação, centra o ângulo da haste em zero e
deriva a velocidade da roda. Esses módulos não acessam serial.
`telemetry.py` define amostras e decodifica a telemetria; `__init__.py` apenas
reexporta os tipos e a sessão pública, sem imports tardios.

`EncoderCalibration` calcula a curva ADC em 32 faixas com pares ADC/I2C válidos.
O refinamento local atualiza somente os nós observados perto do centro.
`calibrate_stops()` calcula o centro do percurso manual, trata 0/2π e exige
permanência nos extremos. O resultado vai ao formulário; aplicar e salvar são
explícitos.

## Modelo e gêmeo digital

`PlantModel` reúne inércias, torque gravitacional, amortecimento da roda e sentido
do conjunto. Deriva as matrizes do LQR e a dinâmica não linear da simulação.
O estado usa ângulo e velocidade da haste e velocidade da roda relativa à haste;
a velocidade absoluta inclui o movimento da haste com o sentido identificado.
`ActuatorModel` limita o torque pela corrente, tensão disponível, resistência e
força contraeletromotriz. O torque estimado é `sensor_direction * Kt * Iq`: o
sentido da montagem é inferido do par `target_current_ma`/`torque_unm` do
controle (o firmware calcula `target_current = sensor_direction * torque / Kt`
em `MotorDriver::set_torque`). Sem essa correção o sinal de `Kt * Iq` fica
invertido em relação ao torque comandado. A corrente q é medida; o torque
mecânico entregue continua não medido.

O sentido converte os eixos dos encoders. O termo de amortecimento da velocidade
relativa é sempre dissipativo; não troca de sinal com `direction`. A leitura
rejeita modelos legados cujas matrizes injetem energia pelo amortecimento.
Registros JSON com recuo do relógio também são rejeitados antes de ordenar:
suas séries não permitem determinar a ordem comum entre partidas.

`TwinLive` usa a aquisição; `TwinReplay` usa os timestamps dos registros,
independentemente da velocidade de reprodução. `simulate()` não possui acesso à
sessão ou à serial; a integração é Euler explícito com dt = período/10. O limite
LQR da simulação é comparado no ângulo de aquisição (θ + deslocamento de
equilíbrio), como a proteção angular do firmware; o torque entregue pelo envelope
aparece na legenda. `compare_trajectories()` compara nos tempos medidos com
retenção do último valor simulado, sem interpolar métricas. Falhas, dados antigos,
lacunas e reinícios são identificados e separam segmentos. A comparação reaplica
o torque comandado em malha aberta: como a planta invertida é instável, o erro
cresce exponencialmente e o horizonte é parametrizável (padrão 0,5 s; 0,1–10 s).
A interface informa a cobertura da comparação (amostras comparadas, inválidas,
antigas, fora da simulação, lacunas, reinícios e segmentos), a origem da
trajetória comparada (medida na telemetria ou estimada quando o registro só tem
quadros de controle) e que a proteção angular do LQR não é aplicada; a curva de
erro é interrompida entre segmentos.

`TwinView` espelha o eixo horizontal (x = pivô − raio·sin) para coincidir com a
montagem física e expõe os pontos desenhados (`wheel_point`,
`reference_endpoint`, `stop_endpoints`, `limit_endpoints`, `marker_endpoint`) e
`rotation_screen_sign` (atributos usados pelos testes); ela não gera comandos. O
ponteiro da roda é a posição relativa do encoder e a seta vem de ω_roda relativa;
sem modelo, `direction +1` é apenas hipótese de desenho.

`TwinView` expõe `status_interval_s` (0,25 s), `status_updates` e
`reset_text()`; `update(..., now_s=...)` desenha sempre e só reescreve
`status_tag` quando o intervalo passou e o texto mudou. O `TwinPanel` passa
`now_s` e chama `reset_text()` ao limpar o desenho; as caixas de texto têm
altura fixa.

Atrito do pivô e de Coulomb não estão identificados. O envelope elétrico é
estático: não integra corrente nem transitórios L/R. Não há modelo elástico de
impacto; batentes conhecidos encerram a trajetória com parada inelástica.
Batentes físicos, referência de equilíbrio e proteção angular do LQR são dados
distintos. O JSON do modelo aceita `direction`, inércias, `wheel_damping_nm_s`,
`gravity_torque_nm` (ou A/B), `equilibrium_offset_deg` e o zero geométrico em
`geometric_zero_saved_mdeg`, `geometric_zero_mdeg` ou `pendulum_zero_mdeg`
(o produtor LQR grava `geometric_zero_mdeg`). Sem `equilibrium_offset_deg`,
assume-se 0 como hipótese declarada, limitada a ±12°. Quando o zero do modelo é
conhecido, a comparação recusa registro com zero diferente. Animação e comparação
de trajetórias não validam levantamento nem estabilização do conjunto real.

O [pinout](../../components/mks_dual_foc_v32/README.md) define os AS5600 em
barramentos separados, ambos em `0x36`. ADC2 exige Wi-Fi desativado.
**GPIO0 é reservado para boot e gravação.**
