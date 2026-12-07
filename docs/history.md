# Histórico e manual — controle por volante de inércia

Este repositório é o projeto do experimento de pêndulo invertido com volante de
inércia da disciplina ENGG54 (Laboratório Integrado III-A) da UFBA. O conjunto
usa ESP32, placa MKS DUAL FOC V3.2, motor gimbal 2805 de 140 KV e dois encoders
magnéticos AS5600. O firmware executa FOC em corrente na saída M0 da MKS, lê os
encoders por ADC ou I2C, estima o estado e fecha a malha com LQR. Uma bancada em
Python (`pendulum_bench`) opera a placa pela serial, ajusta parâmetros,
calibra, conduz ensaios, registra medições e desenha um gêmeo digital do
pêndulo. O acionamento começa desabilitado. Com alinhamento e ganhos gravados,
o firmware pode capturar o equilíbrio após um levantamento manual, sem bancada.

Este arquivo consolida os dois manuais que existiam antes: o do motor e do LQR e
o da telemetria, da bancada e do protocolo serial. Ele é, ao mesmo tempo, o
**histórico do desenvolvimento** (o que foi pedido, o que mudou, o que falhou e
que evidência sustenta cada resultado) e o **manual de referência** do estado
atual. A ordem de leitura é: estado atual, linha do tempo, problemas e soluções,
manual consolidado, índice de ensaios e, por último, a regra de manutenção.

Datas sem ano estão no formato dd/mm/aaaa. Horas citadas são locais
(UTC−3). Hashes de commit, valores medidos e links têm a fonte indicada no
próprio texto; estimativas e hipóteses estão marcadas como tal.

## 1. Estado atual (07/12/2026)

### 1.1 Firmware

**Atualização de 04/12/2026.** A placa está com o firmware novo no perfil de
100 us (CONTROL_TICK_US=100), app de 336.336 B e sha256
d75ce5c26a92d8b9461a64a76b6edd37419cfb6abe283acde3dc15dc5dae17b8, com a guarda
de intervalo de amostra em 2x. A NVS foi migrada das chaves antigas
(settings_v11, motor_align_v1, balance_adc_v1) para as chaves atuais; o SAVE de
04/12 gravou ajustes e alinhamento e, após EN/RESET, calibrated = 1 e os 65
campos voltaram. O motor está desarmado e sem falha. O app de 500 us está salvo
em .cache/hw-test/profiles/500us/firmware.bin (sha256 7914406b...) e o de 100 us
anterior em .cache/hw-test/profiles/100us/firmware.bin. O ensaio de 60 s com a
guarda 2x não iniciou porque a haste permaneceu em 87,7°; a validação física está
em §2.54 e as pendências em §3.37–3.38. A captura bruta da rajada e a cadência
média foram corrigidas depois (§2.55); a sessão em tempo real não foi alterada.
A GUI passou a mostrar a velocidade filtrada do controlador na curva Após do
motor e a leitura bruta ficou opt-in; ver §2.56.

**Correção do LQR em I2C (04/12/2026, §2.59).** O app foi recompilado com o
LQR tolerante a até duas leituras inválidas consecutivas por encoder e gravado
no perfil de 100 us: 337.088 B, sha256
`57d86ceb9537b0bb70a982e0e3a3002923cfb8043c81458aa0eeae201e59aa53`,
`movi a12,100` conferido e hashes de gravação verificados. Depois de um RESET
manual, a placa responde em I2C com `fault=0`, `calibrated=1`,
`state_ready=1` e EN baixo; a NVS e o alinhamento foram preservados. O ensaio
de 60 s com o LQR ativo ficou pendente: a haste permaneceu em 86,5° e o ENABLE
exige ±15°.

**Alinhamento I2C incorporado à calibração (04/12/2026, §2.61).** A calibração
da volta completa voltou a coletar: durante a coleta a aquisição renova a
referência I2C antes de cada amostra (antes ela vinha com até ~90 ms e todas
eram rejeitadas pelo limite de 5 ms). O cálculo da curva agora incorpora também
o alinhamento rígido médio contra o I2C. As rotinas foram renomeadas sem
"salvar": **Calibrar encoder do motor**, **Calibrar encoder da haste** e
**Refinar perto do centro**; o botão separado de desvio ADC↔I2C foi removido.
Nenhuma rotina grava sozinha: a NVS é gravada exclusivamente por **Gravar
ajustes na placa**, inclusive para os ganhos do LQR e para o alinhamento do
motor. Ver §2.60–§2.61.

**Encoder agnóstico ao canal (05/12/2026, §2.66).** O `AS5600_driver` deixou
de escolher entre motor e haste: `bench_settings` resolve cada canal em um
`EncoderSettings` com o `EncoderSchedule` do canal e o driver o aplica sem
`is_motor`. A validação por canal foi para o novo módulo
`src/config/encoder_settings`. O build de 500 us passou com RAM 27.152 B e
flash 331.899 B (antes 27.472 B e 331.951 B); nenhum flash, SAVE ou ensaio
físico foi feito neste incremento.

**Revisão de AGENTS.md e conformidade (05/12/2026, §2.67).** `AGENTS.md` foi
atualizado com a estrutura `include/`+`src/`, os scripts de validação, o perfil
de 10 kHz (`CONTROL_TICK_US=100`), o procedimento manual de BOOT+EN e a
convenção de constantes. No projeto, foram corrigidos: o vazamento de conexões
X11 em `bench_theme.py`/`bench_icon.py` (causa real dos `SIGABRT` em §3.49), a
sobrescrita incondicional de `balance_max_offset_mdeg` em `settings_view.py`
(§3.50), o último warning MEDIUM de `clang-tidy` em `LqrController.cpp`,
formatação `.clang-format`, Doxygen em `src/main.cpp`, `if` aninhados e imports
locais em C++/Python, comentários de `proto/telemetry.bitproto`, diagramas/SVGs
e links/tabela em `README.md` e `docs/history.md`. Resultado no Devcontainer:
`pio run` SUCCESS (RAM 27.152 B, flash 331.955 B), `pio check` com 0 defeitos,
`ruff` limpo, `verify_bench_workflows` aprovado nas 5 resoluções e **550/550
testes OK**. Sem flash, SAVE ou ensaio físico.

**Ordem máxima do IIR em 3 (06/12/2026, §2.68).** O firmware deixou de aceitar
IIR de até 10ª ordem: `LowPassFilter::maximum_iir_order` agora é 3, alinhado ao
limite que a interface já aplicava. A validação da bancada (`pendulum_bench`) e
os presets acompanharam; uma placa antiga com ordem maior continua visível no
formulário, mas o `SET` é recusado. O array de seções passou a
`(maximum_iir_order + 1) / 2` para a 3ª ordem ocupar duas seções sem escrita
fora dos limites. Build: RAM 26.816 B e flash 331.615 B.

**`fast_sincos` no driver e na calibração do motor (06/12/2026, §2.69).**
`MotorDriver::set_voltage`, `MotorCalibration::select_inductance_channel` e a
rampa cosseno de `MotorCalibration::run_alignment` passaram a usar
`fast_sincos::evaluate`, eliminando chamadas a `sinf`/`cosf` do `libm` e a
`std::cos(double)` no tick de 10 kHz. O projeto de filtros em
`src/filters/low_pass_filter.cpp` permanece em `double` com `libm` (roda só na
configuração e a tabela de 256 segmentos quebraria a bissecção FIR de `1e-8`).
Build: RAM 26.816 B e flash 329.987 B (−1.628 B); 550/550 testes OK e
`pio check` com 0 defeitos. Sem flash, SAVE ou ensaio físico.

**Structs internos de classes no header (06/12/2026, §2.70).** `AGENTS.md`
passou a exigir que structs internos de classes sejam definidos no corpo da
própria classe, no header correspondente, sem definição fora da classe no
`.cpp`. `MotorDriver::CurrentReadings` foi movido de `src/motor/MotorDriver.cpp`
para `src/motor/MotorDriver.h` (era a única ocorrência fora de conformidade na
base). Build inalterado (RAM 26.816 B, flash 329.987 B), `pio check` com 0
defeitos e 51/51 testes do firmware OK. Sem flash, SAVE ou ensaio físico.

**Comentários no presente e auditoria da base (06/12/2026, §2.71).** `AGENTS.md`
passou a proibir comentários e docstrings sobre funcionamento anterior, bugs já
corrigidos, datas de ensaios, códigos de etapas/revisões ou planos futuros; todo
esse registro pertence a `docs/history.md`. A auditoria completa da base de
código e a revisão independente com `gpt-6.2-sol` limparam comentários
históricos, rótulos de etapas (`P3`, `P7`, `R1`, `etapa B`) e divergências com
a implementação atual em 29 arquivos de `src/`, `pendulum_bench/`, `scripts/` e
`tests/`. Build inalterado (RAM 26.816 B, flash 329.987 B), `pio check` com 0
defeitos, `ruff`/`clang-format` limpos e **550/550 testes OK**. Sem flash, SAVE
ou ensaio físico.

**Configuração do `clangd` para Xtensa/ESP-IDF (06/12/2026, §2.72).** Corrigidos
os falsos erros de lint `no member named 'load' in 'std::atomic<unsigned int>'`
(e `store`/`fetch_add`/`exchange`/`std::isfinite`) no `clangd` 14 do container:
`scripts/regenerate_compiledb.sh` agora grava caminhos absolutos e `-isystem` da
toolchain Xtensa no `compile_commands.json` (preservando os headers de sistema
também em `.h`), `.devcontainer/devcontainer.json` e `.devcontainer/Dockerfile`
incluem `toolchain-xtensa-esp-elf/bin` no `PATH`, `.clangd` define
`__XTENSA__`/`__xtensa__`/`__XTENSA_EL__`, remove a supressão de
`pp_file_not_found`/`bad_member_call` e separa a análise nativa de `tests/`, e
`.vscode/settings.json` remove `--compile-commands-dir` para respeitar
`CompilationDatabase: None` em `tests/`. Todos os 38 arquivos de `src/` e
`include/` passaram com 0 erros/avisos no `clangd --clang-tidy`; build,
`pio check` e testes de regressão (`tests/test_clangd_config.py`) aprovados.
Sem flash, SAVE ou ensaio físico.

**Firmware anterior (30/11).** Antes da atualização, a placa respondia com
protocolo v10 e rodava o firmware de
30/11, construído a partir da branch `fix-i2c-reference-plot` com
`-D CONTROL_TICK_US=100`: FOC a 10 kHz, timer de aquisição de disparo único,
conferência de CONF fora do passe e **referência I2C de comparação fora do
passe em 1 kHz** (10 Hz). O binário tem 309.120 bytes e sha256
`9da72cbbba8422201d6016d45c84078e386dd093f63a6b61ba4f69a4657a90f4`; o upload
foi verificado pelo esptool em 30/11 e exigiu BOOT+EN manual. O conjunto ativo em
RAM, gravado na NVS em 17/11 e conferido depois de um EN/RESET, continua o de
taxas máximas (aquisição de 1 ms, LQR de 250 us, telemetria de 10 ms, ver 1.2).

- FOC em corrente na saída M0/P1: PWM nos GPIO32/33/25, `EN` no GPIO22 e
  correntes A/B nos GPIO39/36, conforme Kconfig. M1 permanece desabilitado e
  GPIO0 continua reservado para boot/gravação.
- Tick do FOC de **100 us (10 kHz)** no núcleo 1, com grade de tempo
  determinística e contagem de ticks perdidos por tempo absoluto. O período do
  LQR é ajuste de runtime (`control_period_us`). A aquisição é despertada por
  um timer de disparo único no próximo prazo; a notificação periódica de 1 ms
  somava até 1 ms de espera e derrubava a guarda de 1,5 período em taxas altas.
- Margem de I2C na aquisição analógica acima de 2 ms: no passe em que a
  conferência de CONF roda a referência I2C de comparação é pulada, as
  referências dos dois encoders são alternadas e as conferências ficam em fases
  de 100/150 ms. Medido a 2 ms: sem essas margens, 4 intervalos em 60 s (captura
  isolada) e 88 em 45 s (comparação I2C×analógico) passavam de 3 ms; com elas,
  0 em 150 s.
- Aquisição em 1 ms (1 kHz): a conferência de CONF é executada em
  `service_config()`, depois das duas leituras, para o custo de ~330 us não
  deslocar o timestamp da amostra, e a referência I2C em `service_reference()`
  (ver abaixo). O estimador ignora a primeira amostra publicada antes da troca
  de ajustes. Com o firmware de 17/11 (sem a referência em 1 kHz): 0 falhas, 0
  períodos perdidos e 0 intervalos fora da guarda em 90 s por taxa (1 ms com
  oversampling 1 e 2; 1,2 e 1,5 ms também validados). O LQR a 250 us (4 kHz)
  rodou junto, sem falha de temporização.
- **Firmware de 30/11 gravado.** Em 1 kHz a referência I2C deixa de sumir:
  `service_reference()` a lê fora do passe, a 10 Hz (fases 25/75 ms da grade de
  100 ms), só quando a folga até o próximo prazo comporta a transação (~500 us a
  400 kHz), e o resultado fica em cache para as amostras seguintes. A GUI mostra
  a curva verde de novo e, ao marcar uma curva, reconstrói o trecho guardado e
  amplia o Y manual para incluir a leitura. A validação em 30/11 viu I2C válido
  em **600/600** amostras da GUI, com passos de 100,0 ms nos timestamps e
  `missed_periods` estável em 2; ver 2.13, 3.22 e 5.
- Funções quentes em IRAM (`IRAM_ATTR` em `control_task`,
  `MotorController::update`, `update_foc`, `update_foc_currents` e
  `update_motion`, `MotorDriver::read_currents` e `set_voltage_rotation`,
  `check_sample`, `disable`, `set_torque` e no núcleo do `LqrController`); API do LEDC em IRAM
  (`CONFIG_LEDC_CTRL_FUNC_IN_IRAM`); `sqrtf` do caminho comum trocado por
  comparação de quadrados; arredondamento dos offsets fora do tick.
- **Watchdog de tarefa (TWDT).** `app_main` reconfigura o TWDT do ESP-IDF com
  5 s, tasks ociosas dos dois núcleos e `trigger_panic`; as tasks de aquisição,
  controle e serial se inscrevem e alimentam o watchdog. O tick do FOC alimenta no
  máximo uma vez por segundo. Um travamento reinicia a placa e a ponte é desarmada
  no boot. Ver 2.49.
- Build de bancada em `-O2` a 240 MHz. O tick do FOC é definido no build por
  `CONTROL_TICK_US`; o período do LQR e os períodos de aquisição são ajustes de
  runtime.
- Tabela de seno e cosseno de 256 segmentos no laço do FOC (erro máximo 7,6e-5)
  no lugar do `libm` com redução de argumento.
- ADC1 contínuo com DMA a 20 kHz (10 kHz por canal) para as correntes; o tick
  só drena o último frame pronto. Diagnóstico publica a duração do trabalho do
  controle e do FOC em microssegundos, com o máximo desde o relatório anterior.
- Fila de telemetria de um quadro, sem acumular dados antigos; `BURST` grava
  2 s a 2 kHz para espectros de 10 Hz a 1 kHz.

Medições do caminho quente em 09/11, com a ponte armada (fonte: sessão de 09/11
e commits de `aab532e` a `e78f8c9`):

| Tick do FOC | Intervalo medido | Controle (méd/máx) | FOC (méd/máx) | Ticks perdidos |
| ---: | ---: | ---: | ---: | --- |
| 250 us (4 kHz) | 242 us | 48 / 85 us | 32 / 67 us | ~0 |
| 125 us (8 kHz) | 130 us | 45 / 86 us | 30 / 68 us | 0,016% (giro de 12 s) |
| 100 us (10 kHz) | 100 us | 44–45 / 135–136 us | 30 / 120–122 us | ~0,07% (giro de 12 s) |

Medições de 17/11 com a aquisição em 1 ms (1 kHz) e LQR em 250 us (4 kHz),
telemetria em 10 ms e motor desarmado: `control_work` 27 us (máx. 53) e
`foc_work` 14 us (máx. 35), sem período perdido de aquisição e sem falha
(`SAMPLE_TIMING`) em 60 s por taxa; com 2 ms de aquisição o conjunto anterior
já havia ficado limpo em 150 s
([highrate_2026-11-17.json](measurements/highrate_2026-11-17.json)).

Medição de 04/12 no perfil de 100 us (10 kHz), aquisição de 1 ms, LQR de 250 us
e telemetria de 10 ms: control_work 21–22 us (máx. 124), foc_work 8–9 us
(máx. 32–37) e 24 períodos perdidos em 20 s ociosos; ver §2.54 e §3.38.

**Código atual.** A árvore de trabalho inclui o plano de melhoria de 03/12
(§2.53: rajada a 2 kHz por prazo absoluto, codecs C/Python gerados pelo mesmo
esquema, decisão única de ARM/ENABLE/DISABLE e enlace serial compilado no teste
nativo). Esse código foi gravado em 04/12/2026 no perfil de 100 us; a placa está com a
NVS migrada e o alinhamento gravado. A validação física e as pendências estão
em §2.54 e §3.33–3.38.

**Captura autônoma do equilíbrio (§2.74 e §2.81).** O firmware captura a haste
levantada manualmente quando ela permanece na janela de equilíbrio. O boot
recupera o alinhamento e os ganhos da NVS. O heartbeat é usado para supervisionar
os acionamentos da bancada. Uma sessão de observação pode ser aberta ou fechada
durante a captura. No ensaio de retirada do USB, o ESP32 reiniciou e a haste
caiu. A captura sem interrupção na montagem depende do diagnóstico em §3.58.
**Parar motor** inibe a captura até reiniciar a placa.

**Organização das tasks (06/12/2026, §2.75).** `src/main.cpp` contém o boot e
os três laços FreeRTOS. `EncoderAcquisition`, `ControlLoop` e `BenchLink`
executam os ciclos de aquisição, controle e serial, respectivamente.

**Guarda de saturação por tensão e estabilização (06/12/2026, §2.77).**
`LqrController` passou a considerar o envelope direcional de tensão/fem
(`V_lim / R · Kt` e `Ke = Kt / 1,5`) na pausa e na validação do equilíbrio
adaptativo, evitando windup sob saturação de tensão do FOC. O perfil de 100 µs
(`CONTROL_TICK_US=100`, 331.872 B, sha256
`85b280d88ac27458eb7664015e3ad9cfdfc2415249ae91ab460c6a03f0621e23`) foi gravado
na placa; após RESET manual, os ajustes estáveis (`filter_order=1`,
`balance_adaptation_time_ms=5000`, `balance_max_rate_mdeg_s=500`, ganhos a 80%:
`-789974 / -92886 / -1069`) foram aplicados em RAM por `SET` (sem `SAVE` ainda).
Placa desarmada (`EN=0`, duties 0), `fault=0`, `calibrated=1`, `state_ready=1`,
300/300 amostras válidas, `control_work` 26 µs (máx. 87) e `foc_work` 13 µs
(máx. 37). Ver §2.77 e §3.55.

### 1.2 Configuração recomendada e persistência

O conjunto **recomendado em 09/11** foi aplicado em RAM naquela sessão e se perdeu
no reset: ele **não está aplicado hoje**. Para usá-lo é preciso reaplicar
(`SET`) e, com autorização explícita do usuário, gravar (`SAVE`).

- **Filtro:** IIR Butterworth de ordem 1 com corte de 10 Hz na haste; ordem 1 em
  20 Hz e `rate cutoff` de 10/20 Hz para as velocidades.
- **Aquisição:** 5 ms por encoder (200 Hz), oversampling 4, modo analógico.
- **FOC:** tick de 100 us (10 kHz), PWM a 25 kHz, sem amostragem síncrona ao
  centro da PWM.
- **LQR:** período de 1 ms (1 kHz) sobre o tick de 10 kHz, ganhos recalculados
  para esse período (`-1408139`, `-161631`, `-2222` em micro).
- **Build:** `-O2` a 240 MHz, `IRAM_ATTR` no laço de controle, LEDC em IRAM.

Com esse conjunto o ruído branco filtrado da haste caiu de ~1,03 mrad (IIR 3 a
30 Hz, 12,9 dB) para ~0,60 mrad (17,2 dB), redução de 42 a 50% em relação ao
ajuste que estava gravado.

**Conjunto aplicado em 14/11 e atualizado em 15/11.** A NVS de 14/11 guardou o
conjunto antigo: `control_period_us` 5000 (LQR a 5 ms), aquisição de 2 ms por
encoder, `filter_order` 3 e ganhos `-960298`/`-113227`/`-1292`
(`.cache/bench_control/sessao_20261114_033422/results.json`). Em 15/11 o conjunto
analógico validado em 03/11 foi aplicado com `SET` **sem `SAVE`**: aquisição
5/5 ms, IIR ordem 1 com cortes 40/30 Hz, cortes de velocidade 20/15 Hz, LQR a
5 ms e os mesmos ganhos. Em 60 s com a haste parada: 0 períodos perdidos, 0
amostras inválidas e a falha `SAMPLE_TIMING` (código 4) não voltou
(`.cache/lead/validated_set.json`). O conjunto recomendado de 09/11 (LQR 1 kHz,
IIR 1 a 10/20 Hz) continua apenas documentado.

**Conjunto de taxas máximas aplicado em 17/11 (RAM, sem `SAVE`).** Com o
firmware final de 17/11 (sha256 `d4f8e1f932ac…`) e a placa desarmada:
aquisição de **1 ms por encoder (1 kHz)**, oversampling 2, telemetria de
**10 ms** (a pedido do usuário, a telemetria pode ser mais lenta) e LQR de
**250 us (4 kHz)**. Para suavizar a operação do controlador, em 17/11 o filtro
ativo em RAM ficou em IIR 1 com haste **5 Hz**, motor 20 Hz e cortes de
velocidade **5/2 Hz**; o oversampling ficou em **2** porque o 4 provocou falha 4
de temporização (o passe de leitura a 1 ms não tem margem suficiente). A NVS
continua com os cortes anteriores (40/30 com 20/15 Hz) e oversampling 2, que
eram a origem da maior parte do torque trêmulo. Os ganhos de 4 kHz são
`-987467`/`-116108`/`-1336` em micro, certificados pela Riccati discreta com os
pesos validados do modelo de 03/11 (os mesmos que reproduzem os ganhos de 5 ms
em uso); a tabela completa (5 ms a 4 kHz) está nos presets da bancada. Em 90 s
por taxa desarmado (1 ms com oversampling 1 e 2, telemetria 2 ms e 10 ms): 0
falhas, 0 períodos perdidos e nenhum intervalo fora da guarda; o LQR a 4 kHz
rodou junto. O conjunto recomendado de 09/11 usava outros pesos de Q/R e ganhos
cerca de 43% maiores; não transplantar. Em 17/11 o usuário autorizou **`SAVE`
deste conjunto**: a placa respondeu `OK` e a NVS passou a guardar ajustes,
alinhamento do motor e referência de equilíbrio
([highrate_2026-11-17.json](measurements/highrate_2026-11-17.json)). O conjunto
recomendado de 09/11 continua só documentado.

**Comissionamento da malha fechada em 17/11.** Depois de o controlador oscilar ao
ser ligado, a configuração ativa em RAM foi ajustada para o ensaio de
equilíbrio: filtro IIR 1 com haste 10 Hz e motor 20 Hz, cortes de velocidade
20/15 Hz, **ganhos do LQR a 60%** (`-592480`/`-69665`/`-802`) e limites
conservadores de segurança (10°, 20 rad/s, 30 mN·m). A aquisição continua em
1 ms, o LQR em 250 us e a telemetria em 10 ms. Em ensaio hands-off de 20 s a
haste ficou equilibrada (ângulo médio -1,18°, σ 0,23°), sem falha e sem
saturação de torque, com torque σ 7,7 mN·m. A pedido do usuário o conjunto
estável foi gravado na NVS com `SAVE` (`saved_settings` devolvido igual ao
ativo). O firmware com o **estimador de velocidade por regressão em janela** foi
gravado em 17/11 a pedido do usuário e validado em malha fechada: no ensaio
hands-off ele ficou 31,9 s equilibrado com torque σ 6,7 mN·m e ângulo
-1,07° ± 0,20°; o ensaio terminou quando a **proteção de velocidade da roda**
do limite conservador de 20 rad/s desarmou a placa (falha 7 / WHEEL_LIMIT, não
oscilação). Com os limites originais (15°, 100 rad/s, 75 mN·m) a malha rodou
**mais de 176 s sem falhas**. A pedido do usuário os limites foram ampliados
para perto do máximo validado do firmware — **45°, 500 rad/s e 1000 mN·m**
(torque efetivo 183,8 mN·m com corrente de 2 A) — e gravados na NVS com
`SAVE`. Também foi testada corrente de **3 A** (teto ~276 mN·m): 60 s estáveis,
sem falhas e sem chegar ao teto (torque máx 26 mN·m); o usuário optou por
**manter 3 A** e a NVS foi regravada com 3 A. O `SAVE` revelou que uma lacuna
de amostras com o controle desligado latcheia falha 4; a correção foi
implementada, testada e **gravada** no firmware (sha256 `4ee5b069…`), e um
`SAVE` posterior já terminou com `fault = 0`. A simulação da sintonia passou a
modelar o estimador por regressão; ensaios de 80% e 100% dos ganhos ficaram
estáveis, mas o usuário manteve 60% e pediu a **calibração automática
completa**. Ela concluiu em 17/11 (~96 s, alinhamento inicial repetido por uma
falha 7 transitória): ganhos sintonizados **-1060974**/**-131565**/**-1659**,
referência de equilíbrio -7297 µrad e tudo gravado na NVS. A rotina também
gravou os ajustes de aquisição do ensaio (2,827/5 ms, os4, telemetria 5 ms,
filtros 30/40 Hz) e limites de ensaio (torque 110 mN·m, ângulo 15°), mantendo
corrente 3 A e roda 500 rad/s. Porém os ganhos calibrados ficaram **duros e
ruidosos** no uso e o encoder analógico passou a perder leituras nesse conjunto
(ver 3.21); o usuário preferiu **suavidade**. Em 17/11 voltamos ao conjunto
rápido validado — aquisição **1/1 ms**, os2, telemetria 10 ms, filtros 10/20 Hz,
velocidades 20/15 Hz e **ganhos a 60%** (-592480/-69665/-802) — com corrente
3 A, limites 45°/500 rad/s/1000 mN·m, timeout I2C 10 ms e tolerância de skew
30 ms. Ensaio final: **60 s ativo, 0 falhas, 0 saturações**, torque σ
9,9 mN·m; o conjunto foi gravado na NVS (`saved_settings` igual ao ativo e
`fault = 0` após o SAVE). O firmware **f3e295ae…** (308032 bytes) foi gravado
em seguida: ele deixou de latchear falha por amostras transitórias com o
controle desligado (settle de ADC/CONF, lacuna de NVS, SET/SAVE), que era o que
bloqueava o ENABLE até um RESET; na validação, `SET` + `SAVE` seguidos
terminaram com `fault = 0` e 77/77 amostras válidas. A correção de robustez do
I2C foi implementada e gravada no firmware **2389c2ce…**: falha de CONF não
invalida a amostra analógica (reagenda a checagem e reinicia o filtro) e, após
3 falhas seguidas, o barramento é resetado. Validada no conjunto de 5 ms com
**393/393 amostras válidas e 0 falhas**. A calibração automática segue com os
bloqueios corrigidos e os ganhos dela não foram mantidos.

No firmware **11861e85…** (308048 bytes) foi adicionada a opção **FilterType
NONE** (sem filtro analógico), no firmware, na validação, na GUI (“Sem filtro”)
e na simulação da bancada. Comparação com a placa desarmada e em malha fechada:
com IIR 10/20 e velocidades 20/15 o torque σ foi 9,9 mN·m; **sem filtro** o
torque σ subiu para 26,7 mN·m (máx 107 mN·m) e a velocidade da haste desarmada
de σ≈0,07 para 0,33 rad/s — o filtro reduz muito o ruído que vira torque. Para
suavizar mais, o conjunto final ficou IIR 10/20 com cortes de velocidade
**10/5 Hz**: ensaio de 60 s com 0 falhas, torque σ **7,35 mN·m** e ângulo
σ 6,4 mrad; foi gravado na NVS (`saved_settings` igual ao ativo). O filtro NONE
fica disponível na GUI para comparação.

Em 14/11 o **zero do centro dos batentes** passou de 28,489° para **357,000°**
(centro do curso medido), aplicado com `SET` (pedido 2) e gravado com `SAVE`
(pedido 3), ambos com status `OK`; a pose no apoio ficou em 84,55° (ADC) e
85,09° (I2C) ([pendulum_center_2026-11-14.json](measurements/pendulum_center_2026-11-14.json)).
A persistência do zero depois de um reboot foi **verificada em 15/11**: o `GET`
devolveu 357000 mdeg depois de uma reenergização.

### 1.3 Bancada e gêmeo digital

- `pendulum_bench` em três abas: **Bancada** (gêmeo, ângulos, estado dos
  encoders e gráficos), **Configuração e calibração** (sensores e calibração,
  motor e operação, equilíbrio LQR) e **Diagnóstico**. A configuração tem busca de
  ajustes (campo, botão "Buscar" e Ctrl+F) que abre a seção e destaca o campo.
- Na Bancada ao vivo, o gêmeo e os dois gráficos ficam visíveis de 900x650 a
  1920x1080 com as seções recolhidas. O gráfico do ângulo da haste recebe a
  maior área. Os eixos Y usam `auto_fit` com `range_fit` para ajustar somente
  ao trecho visível em X; apenas arraste e roda do mouse desativam o Y
  automático (sem prender os limites durante o gesto), e marcar **Seguir tempo**,
  alterar **Janela (s)** ou dar duplo clique no gráfico religa o Y automático
  suspenso sem sobrescrever escalas manuais explícitas (§2.73, §3.52).
- Gêmeo digital em três modos (**Ao vivo**, **Reprodução** e **Simulação**),
  com vista espelhada, ponteiro e seta de rotação da roda, status em cinco linhas
  fixas (θ, ω_h, ω_roda relativa, τ_cmd e Iq) e, desde 14/11,
  desenho de **qualquer ângulo medido** com aviso quando |θ| > 100° (fora do
  curso dos batentes). Desde 30/11 o resumo do modelo fica no cabeçalho
  recolhível e a linha de aviso só aparece quando há algo a relatar; o status fica
  abaixo do desenho e o resumo dos encoders numa faixa acima das colunas, então
  ao vivo a coluna do gêmeo tem 320 px e os gráficos ocupam o resto. Os batentes
  medidos pelo **Centro pelos batentes** aparecem como `Batentes (medidos)`
  enquanto o zero aplicado for o da medição; sem medição, a vista usa a hipótese
  digitada ou escreve `Batentes: não identificados`.
- Protocolo binário bitproto a 921600 baud, sem byte de versão; firmware e
  bancada precisam ser atualizados juntos.
- O `status` da ponte do agente expõe `motor_diagnostic` (falha, erro,
  intervalos de amostra e de controle do driver), `current_sense` (offsets de
  corrente) e `last_reply` (última resposta da placa) desde 17/11; útil para
  diagnosticar falhas de acionamento e recusas de comando.
- A ponte do agente só é confiável com a janela da GUI visível: com a janela
  coberta ou minimizada o laço da interface congela e a ponte expira. As
  tentativas de correção de 17/11 (`wait_for_input=False`, `vsync=False`) foram
  revertidas porque o congelamento voltou; manter a janela à vista (ou usar serial
  direta) durante trabalho automatizado.
- Estado final em 14/11: placa desarmada, EN baixo, os três duties em 0 e modo
  **ANALOG**; o zero novo foi gravado, mas a persistência após reboot não foi
  conferida.

### 1.4 Pendências reais

1. **NVS gravada (17/11), com uma falha isolada em observação.** O conjunto de
   taxas máximas (aquisição 1 ms, LQR 4 kHz, telemetria 10 ms, ver 1.2) foi
   gravado com `SAVE` a pedido do usuário: resposta `OK` e `saved_settings`
   igual ao ativo. O filtro mais suave aplicado depois (haste 5 Hz, velocidades
   5/2 Hz) ficou **só em RAM**; a NVS mantém os cortes antigos (40/30 com
   20/15 Hz). Durante o intervalo entre verificações apareceu **uma falha 4
   isolada** (sem reprodução em 180 s de monitoramento logo depois; contadores de
   período perdido não subiram). Causa não isolada; suspeitas: transação I2C
   lenta ocasional ou cache miss na aquisição. Se aparecer em malha fechada,
   reduzir a aquisição para 2 ms (LQR pode continuar em 4 kHz) e investigar.
   O conjunto recomendado de 09/11 (IIR 1 a 10/20 Hz, LQR 1 kHz, aquisição 5 ms)
   continua apenas documentado e usa pesos de Q/R antigos; os ganhos de 5 ms a
   4 kHz estão nos presets da bancada.
2. **Malha fechada: primeiro equilíbrio estável, comissionamento em andamento.**
   Em 17/11 o controlador equilibrou a haste **sem as mãos por 20 s** com os
   filtros suavizados (haste 10/20 Hz, velocidades 20/15) e ganhos a 60%, sem
   falha nem saturação de torque (ângulo -1,18° ± 0,23°, torque σ 7,7 mN·m). Com
   os ganhos completos e filtros muito pesados (haste 5 Hz, velocidade 2 Hz) a
   malha fugiu e a proteção cortou acima de 100 rad/s; a causa é a combinação de
   atraso de fase dos filtros com o ruído do estimador de velocidade em 1 ms.
   O conjunto estável foi gravado na NVS com `SAVE` (17/11) e o **estimador de
   velocidade por regressão em janela** foi gravado no firmware e validado em
   31,9 s hands-off (torque σ 6,7 mN·m; desarmado, velocidade da haste
   σ 0,072 rad/s). O ensaio terminou pela proteção de velocidade da roda do
   limite conservador de 20 rad/s (falha 7 / WHEEL_LIMIT), não por oscilação.
   Com os limites originais a malha rodou mais de 176 s sem falhas; a pedido do
   usuário os limites foram ampliados para **45°, 500 rad/s e 1000 mN·m**
   (efetivo 183,8 mN·m com 2 A) e gravados na NVS. A corrente de 3 A foi
   testada por 60 s sem falhas e sem chegar ao teto; o usuário optou por
   **manter 3 A** e a NVS foi regravada com 3 A, os limites novos e os ganhos a
   60%. A correção da falha 4 pós-`SAVE` foi gravada no firmware e um `SAVE`
   posterior terminou com `fault = 0`. A simulação da sintonia foi atualizada
   para o estimador por regressão; ensaios de 80% e 100% ficaram estáveis, mas o
   usuário manteve 60% e pediu a calibração automática. Dois bloqueios dela
   foram corrigidos (`calibration_motor_period_us` e a vivacidade da fase de
   sintonia) e a rotina **concluiu** em 17/11: ganhos sintonizados
   -1060974/-131565/-1659, referência de equilíbrio -7297 µrad, validada por
   25 s e gravada na NVS; o alinhamento inicial precisou de uma repetição
   automática por uma falha 7 transitória. A calibração gravou os ajustes do
   ensaio (2,827/5 ms, os4, telemetria 5 ms, filtros 30/40 Hz) e limites mais
   baixos (torque 110 mN·m, ângulo 15°), mantendo corrente 3 A e roda 500 rad/s.
   O usuário preferiu suavidade e recusou os ganhos da calibração: o conjunto
   rápido com ganhos a 60% voltou a ser aplicado e gravado na NVS (ensaio de
   60 s, 0 falhas, torque σ 9,9 mN·m). O firmware **f3e295ae…** foi gravado e
   parou de latchear falha por amostras transitórias com o controle desligado
   (SET/SAVE validados com `fault = 0` e 77/77 amostras válidas). A perda de
   leituras por falha de I2C na conferência de CONF (3.21) ainda precisa da
   correção robusta (não invalidar a amostra + reset do barramento).
   A opção **Sem filtro** (FilterType NONE) foi adicionada no firmware 11861e85 e
   na GUI; o impacto medido foi grande (torque σ 26,7 mN·m sem filtro contra
   9,9 mN·m com IIR 10/20). O conjunto final suavizado usa IIR 10/20 com
   velocidades 10/5 Hz (torque σ 7,35 mN·m) e está gravado na NVS.
   A robustez do I2C da conferência de CONF foi implementada e gravada no
   firmware **2389c2ce…** (falha não invalida a amostra, reagenda e reseta o
   barramento após 3 falhas); validada a 5 ms com 393/393 amostras válidas e
   0 falhas. Pendência: conferir a persistência do `SAVE` após EN/RESET.
   Depois de cada upload a placa exige RESET manual para sair do modo boot.
3. **Verificações pendentes do zero de 14/11:** a persistência do zero 357000
   após reboot foi confirmada em 15/11. Faltam: refazer o refinamento ADC perto
   do centro em torno da vertical nova; revalidar a referência de equilíbrio
   adaptativo (o zero entrou na assinatura do sensor e invalida a referência
   salva); validar a guarda de apoio em bancada real (os testes atuais são
   sintéticos); conferir a firmeza e a posição dos batentes, porque o curso medido
   caiu de 177,888° em 03/11 para 170,33° em 14/11. Medir o equilíbrio pela
   vertical (2.8) antes de atribuir o desvio ao zero.
4. **Alterações pendentes:** nenhuma. O firmware, a bancada, a documentação e
   a configuração do ambiente foram commitados em 07/12/2026 (ver §2.82).
5. A calibração automática do LQR ainda exige dois posicionamentos manuais: a
   partida automática a partir do batente não está implementada (limite físico
   de torque, ver [Problemas](#3-problemas-enfrentados-e-soluções)).
6. **Validação em malha fechada com as taxas novas.** A aquisição de 1 ms e o
   LQR de 250 us foram validados só desarmados (timing e falhas). Falta: medir o
   ruído de velocidade com oversampling 2 e passo de 1 ms (a quantização do
   AS5600 vira ~1,53 rad/s por passo), recalibrar o LQR mantendo o período ativo
   (a rotina agora preserva `control_period_us`) e ensaiar a haste no
   equilíbrio. O LQR a 4 kHz é o máximo permitido pelo ajuste (mínimo de
   250 us); ir ao tick de 100 us exigiria mudar limites, solver e a certificação
   de sintonia.

### 1.5 Atualização de 15/11/2026

- **Zero persistiu no reboot.** Depois de reenergizar a placa, o `GET` devolveu
  `pendulum_zero_mdeg = 357000`; a gravação de 14/11 está confirmada na NVS.
- **Aquisição corrigida para o ensaio de estabilização.** O conjunto analógico
  validado em 03/11 (5/5 ms, IIR 1 a 40/30 Hz, cortes 20/15) foi aplicado com
  `SET`; a falha `SAMPLE_TIMING` que derrubava o controle não reapareceu em 60 s
  (0 períodos perdidos). A persistência desse conjunto ainda depende de `SAVE`
  autorizado.
- **Controle ainda não estabiliza.** Com o conjunto validado, o teste manual de
  malha fechada (haste segurada, `ARM` + `ENABLE`) saturou o torque
  (+0,075 N·m), levou a roda a ~83 rad/s e terminou em falha de driver após
  8,9 s, sem trazer a haste para 0°. A correção seguinte é a calibração
  automática do LQR (identifica a planta, recalcula ganhos/zero e valida por
  25 s), que exige a haste apoiada num batente (80–100°) e dois posicionamentos
  manuais. A tentativa de 15/11 ficou bloqueada pela guarda porque a haste estava
  a ~70° (fora do batente) e foi encerrada por prazo.
- **Acesso do agente à GUI.** `python3 -m pendulum_bench` passou a abrir uma
  ponte local em `127.0.0.1:47600` (`--agent-port`, `--no-agent` desliga) e o
  cliente `python3 -m pendulum_bench.agent` lê estado/telemetria e envia os
  mesmos comandos da interface. A ponte só escuta em loopback IPv4; endereços de
  LAN, `0.0.0.0` e públicos são recusados pelo código e por teste com o IP da
  rede. Ver 2.8 e a referência em 4.
- **Calibração do centro pela vertical.** A aba **Equilíbrio LQR** ganhou o
  botão **Calibrar centro na vertical**: o operador segura a haste o mais vertical
  possível e mantém parada; a rotina confere a dispersão do ângulo filtrado,
  assume essa pose como vertical e ajusta o zero, aplicado por `SET`; `Salvar
  na placa` persiste. É o caminho para quando o centro geométrico dos batentes
  não coincide com a vertical real. Ver 2.8 e 4.
- **Calibração do encoder com o formulário editado.** As calibrações do ADC
  passaram a usar o conjunto aplicado na placa e a aplicar só os campos delas:
  edições pendentes (polos, R/L/KV/Kt, zero da haste) não bloqueiam o giro nem
  são aplicadas por ele, e continuam no formulário. Ver 2.9 e 3.12.
- **Estado final de 15/11:** placa desarmada, EN baixo, duties em 0, modo ANALOG,
  zero 357000, aquisição 5/5 ms e ganhos restaurados `-960298`/`-113227`/`-1292`
  depois de a rotina abortada tê-los zerado; nada commitado. O conjunto 5/5 ms foi
  reaplicado por `SET` no fim do dia (RAM), com falha 0 e taxa efetiva de 190 Hz.

### 1.6 Atualização de 17/11/2026

- **Firmware das taxas máximas gravado.** Build da árvore de trabalho com
  `-D CONTROL_TICK_US=100` (sha256 `d4f8e1f932ac…`), verificado no ELF (tick de
  100 us, `esp_timer_start_once` e `AS5600_driver::service_config`), gravado em
  0x10000 e validado no boot com protocolo v10.
- **Aquisição em 1 kHz.** Abaixo de 2 ms a referência I2C de diagnóstico deixa de
  ser lida e a conferência de CONF passa a rodar em `service_config()`, depois
  das duas leituras, para não deslocar o timestamp das amostras; o estimador
  ignora a primeira amostra publicada antes da troca de ajustes. Sem isso a
  2 ms faltava margem e 1,2/1,5 ms falhavam; com isso, 1 ms passou sem falhas.
  > Nota de 30/11: isso valia para o firmware de 17/11. O firmware gravado em
  > 30/11 lê a referência em 1 kHz fora do passe (ver 2.13).
- **LQR a 4 kHz.** O solver da bancada precisava de mais iterações do que as 20
  mil originais para certificar 2 kHz (~27 mil) e 4 kHz (~42 mil) com os pesos
  validados; os presets agora trazem as duas taxas e o período mínimo do ajuste
  (250 us) é o teto. A simulação de sintonia passou a usar passo igual ao
  período de controle.
- **Taxas medidas na placa desarmada.** 1 ms (1 kHz) com oversampling 1 e 2,
  1,2 ms e 1,5 ms de aquisição, LQR 2 e 4 kHz, telemetria de 2 ms e de 10 ms:
  0 falhas, 0 períodos perdidos e 0 intervalos fora da guarda (90 s por taxa de
  aquisição; 60 s por taxa na validação final). `control_work` 27 us (máx. 53)
  e `foc_work` 14 us (máx. 35). O firmware anterior da primeira rodada latcheava
  a falha 4 em segundos a 1,2/1,5 ms.
- **Telemetria mais lenta por escolha do usuário.** O conjunto final usa envio a
  cada 10 ms (100 Hz); a aquisição e o LQR não dependem do envio.
- **Filtro suavizado a pedido do usuário.** A 1 ms o passo do AS5600 vale 1,53
  rad/s; com os cortes largos (haste 30 Hz, velocidade 15 Hz) a velocidade
  estimada da haste tinha σ ≈ 0,13–0,14 rad/s e dominava o torque trêmulo. Em
  duas rodadas de `SET` em RAM (a NVS continua com os cortes antigos): primeiro
  IIR 1 a 10 Hz na haste, 20 Hz no motor e velocidades 10/5 Hz reduziu a
  velocidade da haste para σ 0,033 rad/s e o ângulo para ~1,34 mrad; depois o
  usuário pediu mais suavidade e o conjunto final ficou com haste **5 Hz**,
  motor 20 Hz e velocidades **5/2 Hz**, com oversampling 2. Medido desarmado por
  60 s: velocidade da haste σ **0,0085 rad/s** (−83% em relação aos 10/5 Hz e
  −94% em relação ao original), velocidade da roda 0,041 rad/s e ângulo filtrado
  0,86 mrad, com 0 falhas. O oversampling 4 foi testado e **rejeitado**: a 1 ms o
  passe maior provoca falha 4 de temporização (apareceu em ~1,4 s de ensaio).
- **Ganhos e calibração.** Presets `lqr-rates`/`candidatos` corrigidos para os
  pesos validados (5 ms a 4 kHz) e a calibração automática agora preserva o
  `control_period_us` ativo.
- **NVS gravada a pedido do usuário.** `SAVE` confirmado com `OK`; a NVS passou
  a guardar ajustes (aquisição 1/1 ms, LQR 250 us, telemetria 10 ms) e
  alinhamento do motor. **Persistência verificada após EN/RESET:** o `GET`
  devolveu o conjunto novo e `calibrated = 1` (alinhamento restaurado), já
  desarmado e com falha 0. A referência de equilíbrio estava inválida no
  momento do `SAVE` (não havia referência validada para restaurar); por isso
  `validated_reference_urad` lê 0 depois do reset. Um monitoramento de 180 s antes
  do reset ficou com 0 falhas e 0 períodos perdidos; antes do `SAVE` apareceu uma
  falha 4 isolada — causa identificada em 17/11: a gravação na NVS cria uma
  lacuna de amostras e latcheia SAMPLE_TIMING mesmo com o controle desligado
  (ver 3.19). A correção foi generalizada em **f3e295ae**: com o controle
  desligado, qualquer amostra transitória só reinicia a estimação, sem latchear
  falha; `SET` + `SAVE` de validação terminaram com `fault = 0`.
- **Estado final de 17/11:** placa desarmada, EN baixo, duties 0, modo ANALOG,
  calibrada; o usuário preferiu **suavidade** e recusou os ganhos duros da
  calibração. A NVS guarda o conjunto rápido validado — aquisição **1/1 ms**,
  os2, telemetria 10 ms, filtros **10/20 Hz**, velocidades **10/5 Hz**, **ganhos
  a 60%** (-592480/-69665/-802), limites 45°/500 rad/s/1000 mN·m, corrente 3 A,
  timeout I2C 10 ms e skew 30 ms — ensaio de 60 s com 0 falhas e torque σ
  **7,35 mN·m** (ângulo σ 6,4 mrad). Firmware **2389c2ce…** com o estimador por
  regressão, as correções de falha 4/transientes, a opção **FilterType NONE**
  (sem filtro analógico) e a **robustez do I2C da conferência** (falha não
  invalida a amostra, reagenda e reseta o barramento após 3 falhas) gravado
  (upload OK; BOOT+RESET e RESET manuais; validação a 5 ms com 393/393 amostras
  válidas e 0 falhas).
  **532 testes OK**, Ruff OK e `pio check` PASSED (3 MEDIUM antigos em
  `src/motor`). Nada commitado.
- **Parada espontânea e limites ampliados (17/11).** As paradas "do nada"
  vinham do conjunto conservador que ficou na NVS no comissionamento (10°,
  20 rad/s, 30 mN·m): depois de um reboot a placa recarregava esses limites e
  qualquer distúrbio acionava a proteção. Com os limites originais a malha rodou
  **mais de 176 s sem falhas**; a pedido do usuário foram gravados limites
  próximos do máximo validado (**45°, 500 rad/s, 1000 mN·m**; torque efetivo
  183,8 mN·m com 2 A). Corrente de **3 A** testada por 60 s sem falhas e sem
  chegar ao teto (torque máx 26 mN·m); o usuário optou por **manter 3 A** e a NVS
  foi regravada. O `SAVE` revelou a causa da falha 4 isolada: lacuna de amostras
  pela gravação na NVS latcheia SAMPLE_TIMING com o controle desligado; correção
  implementada com teste e **gravada** no firmware
  `.cache/lead/firmware_timing_fix/firmware.bin` (sha256 `4ee5b069…`). Depois
  dela um `SAVE` terminou com `fault = 0`. A sintonia foi atualizada para o
  estimador por regressão; 80% e 100% dos ganhos ficaram estáveis em ensaios de
  60 s, mas o usuário manteve 60% e pediu a calibração automática completa (dois
  bloqueios corrigidos). Em 17/11 ela **concluiu** (~96 s, com uma repetição
  automática do alinhamento inicial por falha 7): ganhos -1060974/-131565/-1659,
  referência -7297 µrad, validação de 25 s e gravação na NVS; a rotina também
  persistiu os ajustes do ensaio (2,827/5 ms, os4, telemetria 5 ms, filtros
  30/40 Hz) e limites de ensaio (torque 110 mN·m, ângulo 15°). Fica pendente
  decidir a volta à aquisição de 1 ms e aos filtros 10/20 Hz com novo ensaio.

- **Primeiro equilíbrio estável (17/11).** Com ganhos a 60% e filtros
  10/20 Hz, a haste ficou **20 s equilibrada sem as mãos**, sem falha nem
  saturação de torque: ângulo -1,18° ± 0,23°, torque σ 7,7 mN·m, roda entre
  -4,2 e +6,0 rad/s. A configuração anterior (ganhos completos com filtros
  haste 5 Hz/velocidade 2 Hz) era instável e fugiu até a proteção cortar acima
  de 100 rad/s; causa: atraso de fase dos filtros somado ao ruído do estimador
  de velocidade em 1 ms. O conjunto estável foi gravado na NVS; o estimador por
  regressão em janela foi gravado no firmware e validado em malha fechada por
  31,9 s hands-off (torque σ 6,7 mN·m, ângulo -1,07° ± 0,20°; desarmado,
  velocidade da haste σ 0,072 rad/s). O ensaio terminou pela proteção de
  velocidade da roda do limite conservador de 20 rad/s, não por oscilação; os
  limites originais voltaram em RAM. Ver 1.2, 2.12 e 3.17.

## 2. Linha do tempo do desenvolvimento

A linha do tempo segue os pedidos e as mudanças registradas no git, na memória
do projeto e nas medições. Cada fase informa a motivação, o que mudou, os
problemas encontrados e as evidências. Hashes são do `git log` deste
repositório (57 commits até `e78f8c9`).

### 2.1 Setembro/2026 — origem, modelo 3D, pinouts e telemetria base

**Motivação.** Criar o repositório do projeto completo (modelo 3D, firmware e
documentação) a partir da organização do `ssl_firmware` da OxeBots, sem as
features de IA e sem testes, com texto em português do Brasil.

**O que mudou.**
- 12/09: `da8c47b` *Initial commit* — licença e esqueleto.
- 13–14/09: estrutura PlatformIO + ESP-IDF, devcontainer, Kconfig, lint e
  documentação traduzidos; `teleplot` removido; placa ajustada para ESP32 D1
  Mini; termo "roda de reação" trocado por **volante de inércia**.
- 19/09: `5466d74` *Adiciona arquivos iniciais do projeto* (modelo 3D, PDFs,
  fotos dos encoders e da MKS, artigo de referência); README reescrito para o
  projeto inteiro (3D + peças + firmware + docs); motor descrito como gimbal
  2805 genérico; encoders como dois AS5600.
- 19–22/09: trabalho no modelo FreeCAD e nas peças de impressão — `9eb9d41`
  (20/09), `e617cf6` (20/09), `0faf154` *Update readme* (21/09) e `4b0db5e`
  (22/09 00:25), incluindo geometrias de construção e o conector do encoder do
  motor.
- 30/09: `6d7cbab` *Adiciona os pinouts do MKS DUALFOC como um componente* —
  nasce `components/mks_dual_foc_v32/`, com Kconfig, CMake e o esquema
  Deng FOC 3.0.
- 01/10: `748e2c9` *Refatoração das configs e docs*.
- 05/10: `7f804b4` *Configurações de ambiente e arquitetura* e `032baa6`
  *Bench para acompanhar o firmware em tempo real* — primeira bancada de
  telemetria, ainda ASCII.

**Problemas encontrados.**
- Em 20/09 o "Discard All Changes" do VS Code apagou 31 arquivos do projeto
  (inclusive os `.FCStd`). O VS Code havia salvo um commit de UNDO órfão
  (`e429f3ff`), usado para restaurar tudo; o `git fsck` encontrou o commit e os
  blobs. Evidência: relato da sessão de 20/09 e estado do repositório.
- O `Sketch061` do modelo 3D estava inválido ("Solving the sketch failed"). O
  diagnóstico foi feito com o FreeCAD em cópia e ferramentas headless; o
  conserto em si avançou nas sessões seguintes de modelagem.
- Ferramentas de diagnóstico do FreeCAD (flatpak) falharam por bloqueio de
  `XDG_RUNTIME_DIR` e por restrição de `userns`/`bwrap`. Foram usados
  `unshare`/chroot e o próprio binário com `LD_LIBRARY_PATH`; nenhuma
  instalação foi feita no host.

**Evidências.** Commits acima; foto e pinagem da D1 Mini conferidas na imagem da
placa; README e Kconfig resultantes; assets em `docs/` (`as5600_encoder.jpg`,
`as5600_dist_to_mag.jpg`, `MKS_DUAL_FOC_V3.2.jpg`, `belascuen2018.pdf`).

### 2.2 19/10 a 26/10/2026 — base do firmware, driver dos motores e "motor não se move"

**Motivação.** Montar a base do firmware (encoders, telemetria, filtros e tasks)
e fazer o motor girar. O primeiro pedido foi literal: "investigue motor sem
movimento — o motor não se move de jeito nenhum com nenhum dos comandos".

**O que mudou.**
- 19/10 (madrugada): `cee8949` *Configs do ambiente*, `bae20bf`
  *Adiciona telemetria*, `598a6c3` *Programa auxiliar para debug*,
  `d1a27d6` *Adiciona a base do projeto: encoders, telemetria, filtros e
  tasks*, `676d71a` *Arquitetura*.
- 19/10 (dia): correção da ordem de recuperação do I2C e do mascaramento de
  erros na ISR; botão **Armar motor** (`ARM=11`) separado do LQR; barra
  **Aplicar / Salvar / Recarregar** no topo da janela; abas **Motor** e **LQR**
  separadas; correção do fluxo de KV; calibração do encoder do motor pelo
  próprio giro (`SPIN=12`, botão **Calibrar com o motor e salvar**).
- 26/10: `784f740` *Implementação do driver dos motores* e remoção completa do
  mecanismo de inversão de corrente A/B (`M0_CURRENT_A_INVERTED`), que só serve
  à variante Deng FOC 3.0. Foi removido do Kconfig, do driver, do HAL falso, do
  protocolo, da GUI, dos testes e dos docs.

**Problemas encontrados e soluções.** Ver
[3.1 Motor não se move](#31-motor-não-se-move-19102026),
[3.2 Upload fica em Connecting](#32-upload-fica-em-connecting--boot-en-manual) e
[3.10 Calibração ADC/I2C e offsets](#310-calibração-adci2c-offsets-e-alinhamento-de-corrente).
O KV "sempre em 0" era fluxo de interface: o campo mostra o conjunto aplicado e
a medição só entrava pelo botão **Copiar resultados**; a placa tinha KV
135,868 rpm/Vq e Kt 0,105426 N·m/A na identificação. Correções: copiar o
resultado automaticamente ao concluir, **Salvar na placa** aplicar o formulário
antes de gravar, **Recarregar** avisar sobre alterações descartadas e
**Parâmetros identificados** mostrar o que falta aplicar. Validação: 133 testes,
Ruff e `git diff --check`; `SET` 9201, `SAVE` 9202 e `GET` 9203 na placa
devolveram KV 135868 e Kt 105426 (evidência em
`.cache/motor-diagnosis/diagnostico.md`).

**Evidências.** Resultado da bancada em 19/10, com cabos de encoder afastados das
fases e a correção de interrupção I2C:

| Interface ativa | Pares de polos | Quadros | Inválidos | Períodos perdidos | Pico de fase |
| --- | ---: | ---: | ---: | ---: | ---: |
| Analógica | 7 | 127 | 0 | 0 | 0,317 A |
| I2C | 7 | 127 | 0 | 0 | 0,291 A |

Com trava mecânica, R/L em I2C concluiu três vezes sem movimento registrado:
11,335/1,753/1,134; 11,232/1,843/1,098; 11,266/1,620/1,253 (R em Ω, Ld/Lq em
mH). A média 11,278 Ω / 1,739 mH / 1,162 mH foi aplicada e salva com `SET`,
`SAVE` e `GET` confirmados. As diferenças relativas entre os dois primeiros
ensaios e as médias foram 0,91%, 5,01% e 3,23%; o terceiro ensaio adaptou a
espera do pulso q de 100 para 50 us e concluiu dentro dos limites. Os ensaios
anteriores, com imobilização manual, não serviam para verificar repetibilidade:
a proteção detectou movimento na repetição e interrompeu. KV em I2C concluiu com
142,222 rpm/Vq e Kt 0,100715 N·m/A (102 quadros, nenhum inválido). R/L e KV
analógicos ficaram sem validação física registrada. Naquele ensaio o modo ficou
**I2C, alinhado**, com o motor desarmado; os ajustes de ensaio ficaram somente
na RAM, sem `SAVE`.

### 2.3 02/11 a 04/11/2026 — LQR, equilíbrio adaptativo, calibração e persistência

**Motivação.** Fazer o pêndulo estabilizar com LQR na bancada real, corrigir a
aquisição I2C/ADC em operação contínua, identificar o modelo e persistir o que
fosse validado. Os ensaios de 02–03/11 mostraram que a aquisição e o alinhamento
precisavam de correções antes de qualquer sintonia fina.

**O que mudou** (commits de 04/11, 10:38–10:46):
- `b9023b8` *Corrige a recuperação I2C e a aquisição contínua dos AS5600*.
- `c44e2d5` *Preserva o alinhamento elétrico do motor após reiniciar*.
- `d139e39` *Adiciona calibração automática do LQR e refinamento dos encoders*.
- `9572755` *Compensa a rotação sustentada da roda com equilíbrio adaptativo*.
- `b285aa1` *Versiona os testes de firmware e da bancada*.

Arquivos principais: `src/encoders/AS5600_driver.*`, `src/motor/MotorDriver.*`,
`src/control/Controller.*`, `src/filters/`, `src/storage/`,
`pendulum_bench/lqr.py`, `pendulum_bench/lqr_calibration.py`,
`pendulum_bench/calibration.py` e `docs/motor_control.md`.

**Problemas encontrados e soluções.** Ver
[3.3 Recuperação I2C e aquisição contínua](#33-recuperação-i2c-e-aquisição-contínua-dos-as5600),
[3.4 Parada intermitente](#34-parada-intermitente-na-operação-contínua-03112026) e
[3.10 Calibração ADC/I2C](#310-calibração-adci2c-offsets-e-alinhamento-de-corrente).
Resumo: o modo de economia do AS5600 e a falta de configuração contínua
produziam degraus de ~100 ms no ângulo da roda; a ISR do I2C reiniciava a placa
por watchdog de interrupção; e o ADC estourava a faixa calibrada exatamente na
passagem por 0/360°.

**Evidências.**

*Ensaio LQR de 02/11.* Percurso manual de 176,50°; centro de 175,720° salvo na
NVS a pedido do usuário. Duas quedas livres e pulsos de ±0,020 N·m produziram o
modelo inicial ([lqr_model_2026-11-02.json](measurements/lqr_model_2026-11-02.json)). Ensaio em I2C,
motor/haste a 2/5 ms, controle a 5 ms, cortes de velocidade 40/20 Hz, torque
0,075 N·m, corrente 2 A, tensão de fase 6,928 V; alinhamento a 3 V com sete
pares. Ganhos `K = [−1,315209; −0,156065; −0,004191]`. O primeiro ensaio
recuperou a soltura em −5,35° e manteve o controle por 25 s: últimos 10 s com
média −0,728° e desvio 0,142°, 4.993 quadros sem leitura inválida, período
perdido ou falha; roda atingiu 45,60 rad/s e pico de fase 0,628 A. A repetição
estabilizou por ~10 s e depois apresentou movimentos crescentes, saturou a
tensão e desligou pelo limite angular em 11,3 s; o usuário confirmou que aplicou
perturbações. A partida do batente não foi obtida: pulsos de ±0,025/0,050/0,075
N·m giraram a roda, mas a haste ficou perto de −88,27° do centro geométrico; no
maior pulso houve saturação de tensão e a variação da haste ficou em um passo do
AS5600 (0,088°). O modelo estima ~0,28 N·m de torque gravitacional nessa
posição. Em 03/11 o conjunto que estabilizou por 25 s foi salvo na NVS
(ganhos, zero de 179,812°, aquisição, períodos, filtros e limites); após
EN/RESET, a leitura dos 45 campos coincidiu com o gravado
([lqr_nvs_2026-11-03.json](measurements/lqr_nvs_2026-11-03.json)).

*Alinhamento persistente e centro dos batentes (03/11).* O ensaio analógico
confirmou sete pares com a nova varredura e medições nos patamares; `ARM`
habilitou a ponte com o controle desativado; reaplicar os mesmos ajustes
conservou o alinhamento e `SAVE` foi confirmado. Depois de EN/RESET a placa
recuperou os ajustes, informou alinhamento válido e `ARM` funcionou sem
`CALIBRATE`/`SET`; comandos de +1 e −1 rad/s deram médias I2C de +0,977 e
−1,157 rad/s nas janelas finais de 0,6 s ([motor_alignment_2026-11-03.json](measurements/motor_alignment_2026-11-03.json)).
Uma nova medição pelos batentes achou curso de 177,888° e ponto médio de
**32,321°** do encoder da haste, que substituiu 179,812° nos ajustes ativos e na
NVS ([pendulum_center_2026-11-03.json](measurements/pendulum_center_2026-11-03.json)). A coleta usou I2C para
atravessar a passagem de 360° para 0° mesmo com o ADC inválido. Depois de
corrigir o modo de economia do AS5600, o ângulo da roda passou a renovar em
mediana de 5 ms durante o giro, em vez de saltos a cada 100 ms. A validação
final usou I2C com períodos 2/5 ms e `K = [−1,355708; −0,156108; −0,002126]`:
soltura em +2,40°, 25 s estabilizado, últimos 10 s com média +0,416° e desvio
0,075°, 4.991 quadros sem amostras inválidas, períodos perdidos ou falhas; roda
a 7,22 rad/s, torque 0,0662 N·m e corrente de fase 0,638 A, sem saturação de
tensão. Ganhos, zero, aquisição e alinhamento foram salvos na NVS e relidos
([lqr_after_motor_alignment_2026-11-03.json](measurements/lqr_after_motor_alignment_2026-11-03.json) e
[lqr_model_2026-11-03.json](measurements/lqr_model_2026-11-03.json)).

Um ensaio físico com **ANALOG**, motor/haste a 5/10 ms, quatro conversões ADC e
IIR de terceira ordem a 40/20 Hz estabilizou 25 s com os mesmos ganhos: média
+0,724° e desvio 0,289° nos últimos 10 s. A detecção anterior de repouso
reiniciava com o ruído do ADC: em oito segundos com a haste parada, 44% das
velocidades calculadas passaram de 0,08 rad/s e a maior espera contínua foi de
0,24 s. A nova janela de posições reconheceu repouso em 2,25 s ao reproduzir os
mesmos dados e permitiu a soltura no ensaio aprovado
([analog_release_detection_2026-11-03.json](measurements/analog_release_detection_2026-11-03.json)). A captura exige
dois segundos de repouso antes de aceitar a soltura.

*Refinamento analógico (03/11).* A coleta de 36 setores de 1° perto do centro
atualizou três nós da tabela ADC: o erro RMS dos setores contra o I2C caiu de
0,249° para 0,137°, com o zero geométrico em 32,321°. Com quatro conversões e
motor/haste a 5/5 ms a aquisição não perdeu períodos; o filtro angular passou a
IIR de primeira ordem a 40/30 Hz e a velocidade recebeu cortes independentes de
20/15 Hz. Nove combinações de pesos foram avaliadas e o candidato escolhido usou
`K = [−0,960298; −0,113227; −0,001292]` com controle a 5 ms. O ensaio físico
estabilizou 25 s sem perturbações:

| Medida (últimos 10 s) | Analógico anterior | Analógico refinado |
| --- | ---: | ---: |
| Ângulo médio ADC | +0,724° | +0,306° |
| Desvio ADC | 0,289° | 0,238° |
| Ângulo médio I2C de comparação | +0,601° | +0,327° |
| Desvio I2C de comparação | 0,241° | 0,183° |
| Pico de velocidade da roda | 28,91 rad/s | 8,53 rad/s |
| Amostras de tensão em saturação | 25/500 | 1/499 |

Não houve amostras inválidas nem períodos perdidos; a corrente de fase chegou a
0,548 A. Curva ADC, filtros, ganhos e alinhamento foram salvos na NVS v9 e
relidos ([analog_refinement_2026-11-03.json](measurements/analog_refinement_2026-11-03.json)). Há um ensaio
aprovado por configuração; isso não demonstra repetibilidade estatística nem
recuperação de perturbações arbitrárias.

*Parada intermitente e correção (03/11).* A captura reproduziu uma parada após
17,55 s com a haste perto de 0°: o ADC do motor mediu 3063 mV na passagem por
0/360° e a calibração aceitava até 3046,78 mV com a tolerância; a amostra
seguinte, 5,31 ms depois, mediu 2976 mV. O firmware passou a repetir no máximo
duas conversões fora da faixa por amostra, sem ampliar a faixa nem usar ângulo
antigo. Depois de gravar e reiniciar, a operação contínua foi observada por
**149,24 s**, com 29.680 quadros de ângulo, 41,14 voltas da roda, nenhuma
amostra inválida, falha ou período perdido; nos últimos 10 s o ADC mediu
+0,059° ± 0,182° ([lqr_continuous_verified_2026-11-03.json](measurements/lqr_continuous_verified_2026-11-03.json);
primeira amostra rejeitada em [lqr_continuous_2026-11-03.json.gz](measurements/lqr_continuous_2026-11-03.json.gz)).

*Equilíbrio adaptativo (04/11).* A fonte analógica foi validada a 5/5 ms, com
compensação de 5 s, taxa de 0,1°/s e deslocamento máximo de 2°; ganhos, filtros,
limites elétricos e o zero de 32321 mdeg foram preservados. No ensaio de
548,9 s houve 10.953 estados de controle habilitado, sem falhas do controlador
ou do driver; a primeira inversão de rotação ocorreu 4,01 s após habilitar; o
operador confirmou perturbações e movimento da base. Entre 80 e 115 s os picos
foram 36,02 rad/s pelo ADC e 35,51 rad/s pelo I2C de diagnóstico, que não
participou da realimentação. Nos últimos 60 s sem intervenção a roda teve média
−0,026 rad/s e RMS 1,492 rad/s; a haste ficou em +0,077° ± 0,235°. O giro
unilateral foi removido e permaneceu ondulação. A validação foi corrigida para
pausar em picos isolados de torque; o ensaio seguinte validou referência média
de +0,120° em 180,8 s e, em 267,8 s de operação, os últimos 60 s tiveram roda
+0,080 rad/s e RMS 1,590 rad/s. Ao encerrar, a placa salvou automaticamente
somente a referência, com EN e PWM desligados; após EN/RESET a telemetria
confirmou a mesma referência, todos os ajustes, o zero e o alinhamento, com o
motor desarmado. Build, análise estática e 229 testes passaram
([balance_adaptation_2026-11-04.json.gz](measurements/balance_adaptation_2026-11-04.json.gz)).

*Viabilidade da partida automática (04/11).* A consulta serial confirmou torque
limitado a 0,075 N·m, corrente 2 A, tensão de fase 6,928 V e roda a 100 rad/s.
Em 596 quadros de ângulo e 60 estados de controle o motor permaneceu desarmado,
com EN e PWM em zero. O modelo identificado estima `G = J * A[1][0] = 0,343`
N·m na equação `J * theta_ddot = G * sin(theta) + b_w * omega_w - tau_motor`;
na posição observada (+67,55°) a gravidade exige cerca de 0,317 N·m. Pré-acelerar
a roda e inverter o torque continua limitado: mesmo somando o maior atrito a
favor da subida, o teto configurado dá limite superior de 0,109 N·m, e a
aproximação elétrica de frenagem a 100 rad/s fornece até 0,171 N·m no motor,
abaixo da gravidade naquela posição. Aumentar apenas o limite angular ou o alvo
de corrente não resolve a saturação de tensão; o Cubli da ETH usa um freio
mecânico dedicado, que este firmware não tem. Registros:
[automatic_lift_feasibility_2026-11-04.json](measurements/automatic_lift_feasibility_2026-11-04.json) e
[current_stop_lift_2026-11-04.json](measurements/current_stop_lift_2026-11-04.json). Nada foi alterado no firmware
nem na NVS.

### 2.4 06/11 a 08/11/2026 — refatoração da bancada, UI/UX e gêmeo digital

**Motivação.** Em 04/11, logo depois dos commits do LQR, o usuário pediu uma
refatoração da arquitetura do projeto e da UI/UX do `pendulum_bench`, incluindo
um gêmeo digital 2D do pêndulo. Nas rodadas seguintes os pedidos foram
específicos: simplificar as abas de configuração em uma só; espelhar o gêmeo
para coincidir com a montagem física; corrigir o texto justificado e a
legibilidade; melhorar telas menores; mover os botões de acionamento para a
lateral do cabeçalho; remover o botão **Ajuda**; consolidar os testes. O usuário
também exigiu testar com o hardware, não só com placa sintética.

**O que mudou.**
- Novos módulos: `session.py` (`BenchSession`, `BenchState`), `telemetry.py`,
  `model.py`, `twin.py`, `twin_view.py`, `twin_panel.py`, `recording.py`,
  `plot_data.py`, `settings_view.py` e `angle_math.py`. `gui.py` foi
  reorganizado e a janela passou a ter **três abas**.
- Gêmeo digital com modos **Ao vivo**, **Reprodução** (CSV/JSON/JSON.GZ) e
  **Simulação**; comparação medida × simulada em malha aberta; vista espelhada
  (θ positivo à esquerda), ponteiro e seta de rotação da roda.
- Cabeçalho com **Parar motor** único e global, barra
  **Aplicar / Salvar / Recarregar** no topo e botões rápidos **Armar motor** e
  **Ativar controle** na lateral direita, visíveis em todas as abas.
- Layout responsivo por largura (≥1500 px, 1100–1499 px, <1100 px) com altura
  calculada a partir da área da aba; textos de status em containers de altura
  fixa, sem piscada; status do gêmeo em uma linha por grandeza, reescrito a 4 Hz
  enquanto o desenho acompanha a telemetria a 30 Hz.
- Firmware de 08/11: OUT **REDUCED (10–90% VCC)** também na haste, com migração
  de ajustes (ajustes de firmware anterior são ignorados no boot) e aviso de
  recalibração.
- Testes consolidados em `tests/`: 43 arquivos (31 `.py` + 12 `.cpp`),
  394 testes; `scripts/test/` foi eliminado e `scripts/` ficou só com
  ferramentas.
- Reajuste dos ganhos do controle manual de posição em 08/11 (ver
  [3.6](#36-oscilação-e-sintonia-do-controle-manual-e-do-lqr-0809112026)).

**Problemas encontrados e soluções.**
- O usuário reclamou que "o texto continua correndo muito rápido e não consigo
  ler por causa da justificação" e que em tela menor a interface ficava ruim.
  Correção: status em `PARÂMETRO: VALOR` com largura e precisão fixas, sem
  reflow, altura fixa e sem botão de Ajuda; layout compacto com cabeçalho de
  ~258 px para **104 px** em 1366x768; a aba 1 passou a caber inteira em
  1366x768, 1366x700 e 1280x800.
- A refatoração foi interrompida em 06/11 com o Devcontainer parado e retomada
  em 08/11 preservando o estado em disco.
- A revisão independente apontou três casos fora do padrão que viraram testes:
  aviso de sensor longo sem rolagem horizontal, **Escala e zoom** aberta sem
  rolagem e dial da aba 2 sem rolagem interna.
- Duplicação de testes entre `tests/` e `scripts/test/` foi auditada por
  domínio; redundâncias removidas e arquivos movidos com `git mv` em escopos
  disjuntos.

**Evidências.**

*Refatoração e gêmeo (06–08/11).* 221 testes em `tests/` + 158 em
`scripts/test/` (379) passando; Ruff sem avisos; PlantUML válido e SVGs em
sincronia; `workflows.json` com `passed: true`. Melhor de três execuções do
mesmo roteiro sintético:

| Medida | Antes | Depois |
| --- | ---: | ---: |
| Recepção de 20 mil quadros, sem CSV | 8.146 quadros/s | 17.821 quadros/s |
| Recepção de 20 mil quadros, com CSV | 4.599 quadros/s | 9.274 quadros/s |
| 6 curvas individuais, 20 mil pontos | 57,9 ms | 45,5 ms |
| 6 curvas combinadas, 20 mil pontos | 78,4 ms | 46,7 ms |
| 2 curvas visíveis, 20 mil pontos | 45,8 ms | 15,8 ms |

A montagem antiga das 6 curvas na GUI levava 83,9–93,0 ms. A recepção pela GUI
entregou 1000 de 1000 quadros nas seis execuções, com 103 heartbeats (intervalo
máximo 53–58 ms) e sem faltas nem descartes. A comparação medida × simulada em
malha aberta (horizonte 0,5 s, 9 amostras) deu RMSE 0,16 rad e erro máximo
0,35 rad; **o valor não demonstra aderência do modelo ao conjunto real**. Tudo
sintético, com placa simulada e Xvfb: nenhuma porta serial ou firmware foi
usado. Evidência: [measurements/bench_refactor_2026-11-06/](measurements/bench_refactor_2026-11-06/README.md).

*Firmware REDUCED, três abas e gêmeo espelhado (08/11).* `pio run` SUCCESS
(RAM 6,1%, flash 29,1%); `pio check` PASSED (clangtidy e cppcheck sem
defeitos); 230 testes em `tests/` e 166 em `scripts/test/`; Ruff sem avisos;
`workflows.json` com `passed: true`. Layout validado em 1920x1080, 1366x768,
1280x800 e 900x650, sempre com `scroll_x == 0`; **Parar motor** visível e ativo
nas três abas e nos quatro tamanhos; 71 `mvText` conferidos em 1280x800 e 61 em
900x650, nenhum overflow; containers de status com alturas fixas
(`twin_status_box` 200 px, `twin_model_box` 96 px etc.) e barra superior em
posição fixa. Evidência: [measurements/bench_ui_twin_2026-11-08/](measurements/bench_ui_twin_2026-11-08/README.md).

*Bancada compacta (08/11).* 234 testes em `tests/` + 166 em `scripts/test/`
(400), Ruff limpo, `passed: true`. Rolagem da aba 1 em (x, y): 0,0 em 1920x1080,
1366x768, 1366x700 e 1280x800; 0,281 em 900x650. Em 1366x768 o cabeçalho caiu de
258 px para 104 px e cada gráfico ficou com 212 px. Evidência:
[measurements/bench_layout_2026-11-08/](measurements/bench_layout_2026-11-08/README.md).

*Controle manual de posição (08/11).* O ajuste de ganhos foi validado na bancada
com haste presa e roda livre (números em
[3.6](#36-oscilação-e-sintonia-do-controle-manual-e-do-lqr-0809112026) e em
[manual_position_2026-11-08.json](measurements/manual_position_2026-11-08.json)). O ensaio mostrou sobressinal
de 0,017 rad no degrau de 0,950 rad, retenção de 60 s com erro entre −0,021 e
+0,018 rad e modos de velocidade acompanhando a referência. Ganhos manuais são
temporários e não entram no `SAVE`.

### 2.5 09/11/2026 — caminho quente: double para float, ADC contínuo, IRAM e 10 kHz

**Motivação.** Na virada de 08 para 09/11 o usuário pediu filtro IIR até a
10ª ordem baseado no livro de referência, ângulo em graus na legenda do gráfico,
benchmark de jitter e ruído e taxas de controle maiores; depois pediu para tentar
4 kHz e para investigar com contexto limpo como manter estabilidade nessa taxa.
O objetivo era subir a taxa do FOC e reduzir o jitter filtrado sem trocar o
hardware.

**O que mudou** (commits de `a859178` a `e78f8c9`, 02:18–14:46):
- Bancada de 06–08/11 commitada (`a859178`); controle manual de posição
  sintonizado (`17e014f`); IIR até a 10ª ordem (`0f42d6c`); auto-fit nos
  gráficos e ângulo em graus na legenda (`fe5598f`).
- Benchmark de bancada com jitter e ruído (`eb9905f`); taxas de controle e
  telemetria ampliadas (`f41637d`); preset de taxas do LQR no benchmark
  (`4c82527`).
- Build `-O2` a 240 MHz (`d309fec`); custo por amostra da aquisição analógica
  reduzido (`adba4f4`); alvo de corrente suavizado entre atualizações do
  controle (`5b45a6b`); duração do controle e do FOC publicada no diagnóstico
  (`b2d206f`).
- ADC1 contínuo com DMA para as correntes (`4ee169e`); filtros e ângulos em
  float no caminho de aquisição (`a96d111`); `double` de soft-float removido do
  caminho quente do `Controller` (`753c0ee`); documentação (`ead2677`).
- Rajada de 2 kHz (`9c7a037`); correção da espera do ADC contínuo na placa
  (`18c47cd`); precisão do ângulo desembrulhado e remoção do `double` do
  `read_analog` (`9b36dee`); documentação da rajada e do carimbo
  (`6703fa7`).
- Otimização do zero do encoder (`cde84a7`); riscos do ADC contínuo fechados
  (`de605e8`); runner da sessão de bancada com relatório (`7583f85`);
  preparação para taxa maior documentada (`31911b4`); gravação com BOOT/EN
  manual documentada (`bbba8a5`); benchmark de hotspots versionado
  (`09c5c79`); comparação da taxa do LQR no runner (`bd93e56`); contagem de
  descartes da captura corrigida (`d7644cb`).
- Reaproveitamento de cosseno/seno do Park no inverso de Park (`f46cc14`); tabela
  de seno e cosseno no laço do FOC (`1d19c35`); primeiras medições na placa
  (`a91fca0`); 2,5 kHz e candidatos de filtro documentados (`aab532e`); funções
  quentes em IRAM (`e6a85bb`); flash fora do tick e agendamento absoluto do LQR
  (`5e5e559`); contagem de ticks perdidos por tempo absoluto (`7c67239`);
  descoberta do cache e FOC a 10 kHz documentados (`44c3eb2`); configuração
  final registrada (`e78f8c9`).

**Problemas encontrados e soluções.** Ver
[3.5 Custo do caminho quente](#35-custo-do-caminho-quente-e-subida-até-10-khz) e
[3.9 Placa silenciosa](#39-placa-silenciosa-após-tentativa-de-modo-boot-09112026).
Resumo: os picos de 150–250 us com a ponte armada não eram cálculo do FOC, e sim
*cache miss* de instrução; mover o caminho quente para IRAM tornou o tick
determinístico. Uma auditoria independente achou três defeitos que os testes
antigos não pegavam: deriva do acumulador desembrulhado em float, saturação dos
campos de 16 bits da rajada e a espera do ADC contínuo que não bloqueava na
placa. A suíte completa passou de 430 testes e `pio run`/`pio check` passaram.

**Evidências.**

*Recomendação após a otimização (antes das medições na placa):* IIR de ordem 1
a 10 Hz com `rate cutoff` de 10 Hz, LQR a 1 kHz (500 Hz como conservador),
aquisição em 2 ms como próximo passo e rampa de no mínimo 2 ms se a taxa subir.

*Primeiras medições na placa (firmware com protocolo v10 e diagnóstico de
duração):*
- **Filtro:** em repouso e 200 Hz de aquisição, o conjunto da NVS (IIR 3 a
  30 Hz) filtrava o ruído branco da haste de 4,57 mrad para 1,032 mrad
  (12,9 dB); com IIR de ordem 1 a 10 Hz o resultado caiu para 0,627 mrad
  (17,2 dB) e, somando aquisição em 2 ms, para 0,571 mrad (18,4 dB) — 39% menos
  jitter filtrado que o ajuste em uso.
- **Trabalho do tick com a ponte armada:** antes do reuso de cosseno/seno do Park
  e da tabela de seno, 311–327 us de controle e 216–229 us de FOC; depois,
  176–185 us e 129–160 us. A tabela de 256 segmentos (erro máximo 7,6e-5)
  substituiu o `libm` com redução de argumento cara.
- **Tick de 400 us (2,5 kHz):** `control_work` 230 us e `foc_work` 164 us com a
  ponte armada, intervalo medido de 404 us e nenhum período perdido; telemetria e
  encoders estáveis em 200 Hz. Com a roda a 20 rad/s o trabalho caiu para
  ~180/158 us e a corrente de quadratura em 150–650 Hz caiu ~25% em relação ao
  tick de 500 us (0,27 → 0,20 mA).
- **Tick de 250 us (4 kHz):** roda, mas o diagrama de tempos mostra picos
  esporádicos de ~400 us que fazem o controle pular cerca de 3,6% dos períodos.
  Por isso a recomendação de operação ficou em 2,5 kHz até os picos serem
  eliminados.
- **Ruído da roda pela rajada de 2 kHz**, em 5/10/20/40 rad/s: a corrente de
  quadratura nas bandas de 150–650 Hz ficou em 0,25–0,32 mA (sem réplicas fortes
  do controle a 200 Hz, coerente com a rampa de corrente) e o ripple de
  velocidade ficou em 1,7–2,1 rad/s RMS, sem crescer com a rotação — perfil de
  origem mecânica/magnética, não de modulação do controle.
- **Candidatos de filtro na placa:** o IIR de ordem 1 a 10 Hz deu 0,60 mrad de
  ruído filtrado contra 0,98–1,06 mrad do ajuste então gravado (IIR 3 a 30 Hz),
  com melhor caso de 0,50 mrad ao somar aquisição em 2 ms.

*Caminho quente em IRAM (4 a 10 kHz).* Antes do IRAM, o tick de 4 kHz ficava em
153–156 us de média e 287–383 us de máximo, pulando ~3,6% dos ticks. Com o
caminho quente em IRAM:

| Tick do FOC | Intervalo medido | Controle armado (méd/máx) | FOC armado (méd/máx) | Perdas reais |
| ---: | ---: | ---: | ---: | --- |
| 250 us (4 kHz) | 242 us | 48 / 85 us | 32 / 67 us | ~0 |
| 125 us (8 kHz) | 130 us | 45 / 86 us | 30 / 68 us | 0,016% (giro de 12 s sem falhas) |
| 100 us (10 kHz) | 100 us | 44–45 / 135–136 us | 30 / 120–122 us | ~0,07% (giro de 12 s sem falhas) |

Com isso o FOC passou de 2 kHz para 10 kHz (5x), com o pior caso medido abaixo do
período e o LQR agendado em 1 kHz. A validação de malha fechada em 10 kHz
depende de soltar a haste.

*Configuração final:* IIR de ordem 1 a 10 Hz na haste (ordem 1 em 20 Hz e
`rate cutoff` 10/20 Hz para velocidade); aquisição de 5 ms por encoder (200 Hz),
oversampling 4, modo analógico; FOC com tick de 100 us (10 kHz), PWM a 25 kHz e
sem amostragem síncrona ao centro da PWM; LQR de 1 ms (1 kHz) com ganhos
recalculados (−1408139, −161631, −2222 em micro); build `-O2` a 240 MHz,
`IRAM_ATTR` no laço e LEDC em IRAM. Com esse conjunto o jitter filtrado da haste
caiu 42–50% em relação ao ajuste gravado, e o `SAVE` continua sendo ação
explícita da bancada. Capturas e relatórios brutos em `.cache/bench_control/` e
`.cache/lead/`.

*Fim do dia.* Durante a tentativa de gravar a variante `tick_250` (~13:15) a
placa ficou silenciosa e não voltou **naquela sessão**; foi recuperada depois com
reenergização/EN (ver
[3.9](#39-placa-silenciosa-após-tentativa-de-modo-boot-09112026)). O firmware de
10 kHz já estava gravado e as conclusões acima foram medidas antes disso. A
suíte fechou com 455 testes, `pio check` PASSED e árvore limpa no commit
`e78f8c9`.

### 2.6 14/11/2026 — zero dos batentes, guarda da calibração e gêmeo em qualquer ângulo

**Motivação.** Em 14/11, 00:07, o usuário perguntou por que o pêndulo aparecia
numa posição estranha mesmo depois de calibrar os batentes e pediu: "faça as
conferências e conserte, garanta que isso não aconteça mais". As capturas que
motivaram o relato mostravam o gêmeo desenhando a haste fora do curso e o estado
fora do apoio.

**Diagnóstico.** A calibração dos batentes não posiciona nem segura o pêndulo:
ela só recalcula **um zero** (o centro geométrico do curso). O que aparecia nas
capturas era o ângulo medido, desenhado espelhado pelo gêmeo, depois de a haste
ter saído do apoio: a calibração automática do LQR excitou a roda com a haste
perto da vertical, fora do apoio, e o torque de reação derrubou a haste até
~+144°. Além disso, o zero em uso (28,489°) estava cerca de **31,5°** fora do
centro real do curso. O gêmeo assumia o curso de ±90° dos batentes e
recortava o desenho quando o ângulo saía dali.

**O que mudou.**
- **Zero do centro medido de novo:** captura de 150 s do percurso entre os
  batentes (**25.336 amostras**, modo analógico, referência I2C válida em todas).
  Com o zero antigo os dois apoios liam 54,040° e 243,708° (I2C), não ±90°.
  Curso de 170,39° (ADC) e 170,33° (I2C); centro de −31,489° em relação ao zero
  antigo, o que implica **356.999°** (ADC) e 357,012° (I2C). O valor
  **357.000 mdeg** foi aplicado com `SET` (pedido 2, status `OK`) e gravado com
  `SAVE` (pedido 3, status `OK`); a pose no apoio ficou em 84,55° (ADC) e
  85,09° (I2C).
- **Guarda de apoio na calibração automática** (`pendulum_bench/lqr_calibration.py`):
  a rotina só avança para o alinhamento e para a medição da roda com o ângulo
  da haste entre **80° e 100°** do zero (batente) e velocidade abaixo de
  **0,15 rad/s**; para entrar na fase da roda, a roda também precisa estar
  abaixo de 1 rad/s e a haste em repouso pela mesma janela de dispersão usada na
  detecção da soltura. Enquanto faltar apoio, a interface repete a orientação a
  cada 0,5 s, mostra o θ atual e, se o θ no apoio não fica perto de ±90°, pede
  para refazer o centro dos batentes e aplicar. Nenhum pulso de torque da roda é
  enviado antes dessas condições; a espera das fases de offsets não tem prazo
  fixo. Se depois do alinhamento a roda não parar ou a haste não estiver
  apoiada em 15 s, o ensaio termina antes da excitação informando que a medição
  da roda não foi iniciada por falta de apoio.
- **Gêmeo digital desenhando qualquer ângulo** (`pendulum_bench/twin_view.py`):
  a geometria deixou de assumir o curso de ±90°; o desenho é dimensionado para
  qualquer ângulo medido, mantendo haste, roda, referência, batentes e limite
  dentro da área e acima dos rótulos inferiores. Quando |θ| > 100° (fora do
  curso dos batentes, com folga de 10°), o aviso mostra "fora do curso dos
  batentes" e pede para conferir o apoio e o zero da haste; o desenho continua
  fiel ao ângulo medido.
- **Mensagem de fim da calibração na barra de comandos** (`gui.py`): o fim da
  rotina (sucesso, falha ou cancelamento) também aparece em `command_status`,
  porque o operador costuma estar na aba 1 durante a calibração.
- **Testes novos:** `tests/test_twin.py` cobre haste caída além do curso
  (θ = +144°, roda abaixo do pivô, sem sair do desenho) e a contenção do
  `_layout` em 210x175, 280x220, 360x300 e 380x320; `tests/test_lqr_calibration.py`
  cobre a faixa 80–100° (aceita 80/90/100/−80/−90/−100/270°, rejeita
  79/101/−79/−101/0/35/−46), o bloqueio da medição da roda sem apoio, a
  orientação ao operador e a partida com apoio e roda parada; `tests/test_gui.py`
  cobre a mensagem de fim na barra.
- **Documentação:** os dois manuais ganharam as seções correspondentes
  (ordem zero → aplicar → salvar → calibrar; qualquer ângulo e aviso do gêmeo);
  o `docs/architecture/README.md` mudou só formatação de tabelas e os SVGs só
  tiveram metadados regravados, sem mudança semântica;
  `docs/telemetry.md` e `docs/motor_control.md` foram ajustados no lugar.

**Problemas encontrados e soluções.** O gêmeo recortava o desenho e o aviso não
explicava a causa; a correção foi conter a geometria e avisar. A calibração
automática derrubou a haste ao excitar a roda fora do apoio em 14/11; a correção
foi a guarda acima, com mensagens e testes. O zero errado não era detectável
pelo gêmeo; a correção foi medir o centro de novo, aplicar e gravar.

**Evidências.** [pendulum_center_2026-11-14.json](measurements/pendulum_center_2026-11-14.json)
(captura de 150 s, leituras dos apoios antes/depois, curso/centro, `SET`/`SAVE`
e pose final, com as limitações registradas), `.cache/lead/zero_fix.json`,
`.cache/lead/batente_path.json`, `.cache/lead/apply_zero.py`, diffs das edições
e testes citados. As edições são sintaticamente válidas (verificação estática).
A validação final do trabalho de 14/11, executada na sessão do Lead, registrou
**462 testes OK**, Ruff OK, `pio run` SUCCESS (RAM 5,4%, flash 29,2%),
`pio check` PASSED e PlantUML válido. Esta consolidação documental em si **não
reexecutou build nem testes**. A persistência do zero depois de um reboot não foi
verificada. **Nada foi commitado.**

### 2.7 14/11/2026 — consolidação dos manuais neste histórico

**Motivação.** Em 14/11, 00:50, o usuário pediu para fundir `docs/motor_control.md`
e `docs/telemetry.md` em um único arquivo com o histórico do desenvolvimento do
projeto, incluindo os problemas enfrentados, vasculhando a memória do projeto.
O resultado é este `docs/history.md`; os manuais antigos foram removidos após a
revisão independente (integração do Lead).

**O que mudou.**
- Criado `docs/history.md` com seis seções fixas: estado atual, linha do tempo,
  problemas e soluções, manual consolidado, ensaios e evidências e como manter.
- Conteúdo reorganizado por assunto, sem concatenação: procedimentos que estavam
  duplicados nos dois manuais (aquisição, filtros, ajustes, persistência,
  diagnósticos, protocolo) aparecem uma vez só.
- `AGENTS.md` recebeu, por outro agente do mesmo trabalho, a regra de manutenção
  deste histórico. Os manuais antigos foram removidos e os links externos
atualizados na integração final, depois da revalidação.

**Fontes usadas.** Árvore de trabalho dos dois manuais (incluindo o diff não
commitado de 14/11), `git log --reverse` (57 commits), `git status`/`git diff`,
READMEs de `docs/measurements/` e das pastas `bench_refactor_2026-11-06`,
`bench_ui_twin_2026-11-08` e `bench_layout_2026-11-08`, os handoffs da memória
do projeto em `ai-memory/wiki/lab-3_reaction-wheel-ctrl-a5dfbe4c`, as
sessões de 14/11 (`c00c18f3`, `0b6b2083`, `6ceb83e7`, `6b1c085e`) e as
sessões de 19/10, 26/10, 04/11, 06/11, 08/11 e 09/11 localizadas por tema, o
handoff pendente de 14/11
(`handoffs/2026-11-14T0456-claimed-by-6b1c085e.md`), o registro
[pendulum_center_2026-11-14.json](measurements/pendulum_center_2026-11-14.json),
`.cache/bench_control/sessao_20261114_033422/results.json`,
`.cache/motor-diagnosis/diagnostico.md` e os artefatos de 14/11 em
`.cache/lead/` (não copiados para o repositório).

**Problemas encontrados.**
- Os dois manuais se sobrepunham em ajustes, protocolo, filtros e persistência;
  a fusão exigiu decidir a fonte de cada trecho pelo código e pela memória, não
  pela ordem dos arquivos.
- As alterações de 14/11 estavam (e continuam) não commitadas; o histórico foi
  escrito a partir da árvore de trabalho, não do HEAD.
- As pastas `docs/measurements/` e `docs/MKS-DUALFOC/` são ignoradas pelo git
  (linhas `measurements/` e `MKS-DUALFOC/` do `.gitignore`), mas existem no
  disco; os links relativos deste arquivo valem nessa árvore local.
- Os links para os manuais antigos em `README.md`,
  `docs/architecture/README.md`, `docs/measurements/README.md` e nos READMEs das
  pastas de medição foram atualizados na remoção (integração final).
- **Revisão independente (D1–D6).** A primeira versão herdou dois estados
  desatualizados do handoff de 09/11: tratava a placa como silenciosa e a
  configuração final como aplicada em RAM. A revisão apontou ainda uma contagem
  de amostras inventada na captura de 14/11 ("25.336 no ADC e 18.138 no I2C"),
  links ausentes para o registro de 14/11 e imprecisões de datas e de evidências.
  Correções aplicadas em 1.1, 1.2, 1.3, 1.4, 2.1, 2.2, 2.5, 2.6, 2.7, 3.1, 3.8,
  3.9 e 5.

**Evidências.** Este arquivo; `git status` mostrando o novo arquivo e apenas as
alterações pré-existentes; revisão independente com veredito CORRIGIR para
D1–D6 e nits, aplicada nesta entrada; a revalidação independente deu ACEITAR.
A integração final atualizou os links externos e removeu os manuais antigos.
Nenhum teste de software foi executado para esta mudança de documentação e nada
foi commitado.

### 2.8 15/11/2026 — acesso do agente à GUI e correção da aquisição

**Motivação.** O usuário pediu que a mesma GUI pudesse receber as entradas dele e
as do agente em paralelo (leitura de dados e comandos) e, em paralelo, que o
Lead resolvesse o controle que não estabilizava o pêndulo. No fim do dia pediu um
botão que, com a haste levada manualmente à vertical, calibrisse o centro que
minimiza oscilações e instabilidades.

**O que mudou.**
- **Restrição de rede da ponte (pedido do usuário).** O bind é validado no
  código (`validate_bind_host`): só loopback IPv4 (127.0.0.1/8, `localhost`);
  `0.0.0.0`, endereços de LAN e públicos são recusados, e o servidor confere o
  endereço efetivo depois do bind. `ping`/`status` informam o host loopback e a
  GUI anuncia "(somente esta máquina)". A API não é acessível pela rede local
  nem pela web.
- **Ponte local do agente.** Novos `pendulum_bench/agent_bridge.py` (servidor TCP
  em 127.0.0.1, fila de pedidos executada na thread da GUI, cliente `call()`) e
  `pendulum_bench/agent.py` (CLI). `gui.py` ganhou os métodos `ping`, `status`,
  `samples`, `settings`, `apply`, `save`, `arm`, `stop`, `enable`, `disable`,
  `lqr.start/cancel` e `center.start/finish/cancel`, todos com os mesmos guards
  dos botões; `__main__.py` ganhou `--agent-port` (padrão 47600) e `--no-agent`.
  A GUI continua a única dona da serial e anuncia `Agente local: 127.0.0.1:47600`
  no terminal. Testes novos em `tests/test_agent_bridge.py` e a integração
  migrada para `tests/test_gui.py` (mesmo contexto Dear PyGui).
- **Botão de centro pela vertical.** `pendulum_bench/gui.py` ganhou o painel
  **Centro pela vertical** e o botão **Calibrar centro na vertical**: com a haste
  segurada o mais vertical possível e o motor desligado, a rotina espera o
  repouso, confere a dispersão do ângulo filtrado (≤0,4° por 0,4 s) e usa a pose
  medida como vertical, recalculando o zero (`zero + direction·pose`, módulo
  360000), que vai para o formulário e é enviado por `SET`; **Salvar na placa**
  continua explícito. Exige taxa efetiva de telemetria de 60 Hz ou mais, medida
  no histórico (o conjunto 5/5 ms dá ~190 Hz), e a tela mostra θ e oscilação em
  tempo real. A espera total é de 120 s; reinício, alteração de ajustes, perda de
  conexão ou acionamento descartam a medição.
- **Feedback de alternância nas rotinas longas.** Os botões que iniciam rotinas
  demoradas (**Calibrar e salvar LQR**, **Calibrar centro na vertical**,
  **Iniciar medição dos batentes**, calibrações do ADC e ensaios do motor) recebem
  um tema destacado enquanto a rotina roda e voltam ao normal ao terminar
  (`routine_active_theme` e `update_routine_buttons` em `gui.py`): destaque
  âmbar, botão habilitado enquanto a rotina roda e limpeza em reinício,
  desconexão, cancelamento ou fim do ensaio. O painel do centro pela vertical
  ganhou barra de progresso (repouso e aplicação do zero).
- **Aquisição do controle.** Aplicado por `SET` o conjunto analógico validado em
  03/11: aquisição 5/5 ms, IIR ordem 1 com cortes 40/30 Hz, cortes de velocidade
  20/15 Hz, LQR 5 ms e ganhos `-960298`/`-113227`/`-1292`. Em 60 s parado: 0
  períodos perdidos, 0 amostras inválidas e falha `SAMPLE_TIMING` ausente.
- **Teste de malha fechada e restauração.** O teste manual com a haste segurada
  saturou o torque, levou a roda a ~83 rad/s e terminou em falha do driver em
  8,9 s; a calibração automática foi iniciada, mas a guarda de apoio barrou
  porque a haste estava a ~70° e o ensaio foi encerrado por prazo. A rotina havia
  zerado os ganhos LQR na fase de configuração; os ganhos foram restaurados por
  `SET`.

**Problemas encontrados e soluções.**
- Concorrência: pedidos são enfileirados e executados na thread principal da GUI;
  o cliente tem timeout e pedido vencido nunca é executado (um comando de motor
  não pode disparar atrasado); porta ocupada desabilita a ponte sem fechar a GUI.
- A suíte ficou com dois módulos que criam contexto Dear PyGui pesado; a segunda
  janela derrubava o processo com segfault (limitação do DPG 2.3 já registrada em
  `tests/test_twin.py`). Solução: as 13 verificações da ponte foram fundidas no
  `GuiTests` de `tests/test_gui.py`, que usa o contexto já existente, e o módulo
  `tests/test_agent_gui.py` foi removido.
- A rotina abortada por fechamento de sessão pode deixar ajustes intermediários
  (ganhos zero): restaurar por `SET` e evitar fechar a GUI/sessão durante a
  calibração; o caminho normal é cancelar antes.
- A ponte nasceu só em loopback; para garantir o pedido de não expor a API à
  rede/web, a política passou a ser validada no código e coberta por testes que
  recusam hosts de LAN e conferem, na GUI real, que o socket escuta só em
  127.0.0.1 e que a conexão pelo IP da rede falha.
- O centro geométrico dos batentes não é o equilíbrio gravitacional. Um zero
  deslocado faz o LQR manter a haste torta e compensar com torque contínuo; a
  roda gira até o limite e o controle perde autoridade. A vertical do operador
  não depende da simetria dos batentes: a calibração do centro pela vertical usa
  a pose em que a haste é mantida vertical como novo zero, sem acionar o motor.
- **Botão silencioso com o driver em falha.** O guard das rotinas que só leem a
  placa exigia um diagnóstico do acionamento com menos de 1 s. Com falha do
  driver latente o firmware para de atualizar esse diagnóstico e o guard recusava
  a rotina para sempre, com mensagem genérica — o botão parecia não fazer nada.
  Correção: um guard comum (`read_only_routine_block_reason`) usa o estado do
  controle, a telemetria recente, o diagnóstico recente do acionamento e o motor
  desarmado, com mensagens específicas; o diagnóstico do acionamento conta como
  válido também quando o driver está em falha (a ponte fica desligada pelo
  firmware), e o diagnóstico recente é exigido onde a rotina aciona o motor. A calibração
  automática do LQR, que aciona, agora pede explicitamente **Parar motor** quando
  há falha do driver.
- **A calibração do centro não saía do repouso e depois rejeitava a queda.** A
  primeira versão media o equilíbrio pela **queda livre**. Na bancada ela falhou
  de dois modos: (1) com o conjunto da NVS (aquisição 2 ms, IIR ordem 3) a janela
  de repouso não juntava as amostras mínimas e o critério usava a faixa do ângulo
  bruto, mais ruidosa que o limite; (2) mesmo com o conjunto 5/5 ms, a queda
  capturada não correspondia à gravidade — 67° em 0,82 s, chegando ao batente a
  ~1,3 rad/s (uma queda livre chegaria a ~8,6 rad/s), com a roda girando só 6,6°
  em relação à haste; nenhum modelo de gravidade ajustou a trajetória (melhor
  resíduo 8,7°). A causa física provável é a mão acompanhando a haste ou atrito no
  mancal/cabo, não o ajuste. Em vez de insistir num ensaio dinâmico frágil, a
  rotina foi simplificada para o pedido original: a **pose vertical em que o
  operador mantém a haste vira o zero**, com verificação de repouso e dispersão.
  Mantidas as correções: taxa efetiva medida (recusa abaixo de 60 Hz com mensagem
  acionável), desvio-padrão do ângulo filtrado (≤0,4°), θ/oscilação ao vivo, barra
  de progresso e espera de 120 s. Na bancada, reaplicado por `SET` o conjunto
  5/5 ms (IIR1 40/30): taxa efetiva 190 Hz e falha 0.

**Evidências.** Suíte completa `tests/`: **515 testes OK** depois da
calibração do centro pela vertical, do visual de alternância e da correção do
guard (`test_lqr.py` com pose parada virando zero, encoder invertido, pose
grande, lotes de atualização, timeout com a haste oscilando, guarda de taxa,
mensagens e fluxo com `SET`; `test_gui.py` com o toggle do botão e a guarda com
driver em falha); `ruff check pendulum_bench tests` OK. O `pio run` SUCCESS (RAM 5,4%, flash 29,2%), o `pio check` PASSED e a
sintaxe PlantUML válida são da primeira parte de 15/11; a calibração do centro é
só Python e não mudou o firmware. Ponte verificada de ponta a
ponta com a GUI e a placa reais: `ping`, `status` (conectado em
`/dev/ttyUSB0`, zero 357000, host `127.0.0.1`) e `samples` via
`python3 -m pendulum_bench.agent --port 47610 ...`. Na GUI real de 15/11,
`ss -ltn` mostrou o socket só em `127.0.0.1:47611`, o `ping` pela loopback
funcionou e a conexão pelo IP do container (`172.17.0.2`) foi recusada
(código 1); o teste unitário repete a checagem pelo IP não-loopback. Evidências de
bancada em `.cache/lead/validated_set.json`, `closed_loop_test.json`,
`lqr_calibration_run.log` e `restore_gains.json` (não copiados para o
repositório). **Nada foi commitado.**

### 2.9 15/11/2026 — calibração do encoder sem exigir o formulário aplicado

**Motivação.** O usuário relatou que **Calibrar com o motor e salvar** não
funcionava. Abaixo do botão aparecia "Aplique os campos editados antes de
calibrar" e o motor não girava, mesmo com a placa conectada, em leitura
analógica e com telemetria ativa. O alinhamento do motor copia polos, R, L, KV e
Kt para o formulário, e a medição do centro pelos batentes altera só o zero da
haste no formulário; qualquer diferença entre formulário e conjunto aplicado
bloqueava a calibração, inclusive diferenças de campos que não participam da
coleta da curva ADC.

**O que mudou.**
- **Coleta com o conjunto aplicado.** Em `pendulum_bench/gui.py`,
  `start_motor_spin_calibration` (giro do motor) e `start_calibration` (giro
  manual da haste e refinamento perto do centro) montam o `EncoderCalibration`
  com `active_settings` — o conjunto que o firmware está executando — e não com
  os campos editados. A checagem de modo analógico e telemetria também passou a
  ser feita nesse conjunto: se o formulário pedir ANALOG mas a placa estiver em
  I2C, a recusa pede para aplicar.
- **Aplicação só dos campos da calibração.** `update_calibration` monta o `SET`
  a partir do conjunto da coleta (não do formulário) e `show_calibration_form`
  devolve ao formulário apenas mínimo, máximo e a indicação da curva; as demais
  edições continuam pendentes e não são apagadas. A flag
  `calibration_applying` impede que a resposta do `SET` reescreva o formulário
  inteiro, o que descartaria essas edições.
- **Comparação centralizada.** `form_has_pending_edits` reúne a comparação
  formulário × conjunto ativo usada em `update_settings_state`, em
  `get_settings` e no aviso final da calibração ("Campos editados continuam
  pendentes; use Aplicar alterações.").
- **Testes.** `tests/test_gui.py` ganhou o giro com formulário editado (o `SET`
  não leva os campos pendentes e eles sobrevivem ao fim da rotina), a recusa pelo
  modo da placa (formulário em ANALOG, placa em I2C) e a coleta manual com
  edições pendentes.

**Problemas encontrados e soluções.**
- Relaxar só a guarda não bastava: a calibração montava o `SET` do conjunto
  ativo e `write_settings_form` reescrevia o formulário inteiro; as edições
  pendentes apareciam na tela e desapareciam sem aviso. Por isso a atualização
  passou a ser parcial e o `SET` da calibração leva só o que ela calcula.
- Edições pendentes de zero e sentido deixam de ser risco de medida errada: a
  coleta usa o zero e o sentido ativos, os mesmos que o firmware aplica no giro.
- A calibração automática do LQR e o centro pela vertical continuam exigindo o
  formulário aplicado (o `SET` deles reescreve o conjunto inteiro); a diferença
  ficou documentada no manual.
- A suíte precisa do `xvfb-run` do manual (seção 4). Rodada direto no display do
  operador, ela abre janelas e os testes de layout responsivo falham porque o
  Xwayland limita a janela ao tamanho da tela (1366x699 no devcontainer); o Xvfb
  aceita janelas maiores e os tamanhos pedidos valem.

**Evidências.** No devcontainer, com o comando do manual (seção 4):
`xvfb-run -a -s "-screen 0 1920x1080x24" python3 -m unittest discover -s tests`
— **518 testes OK**, incluindo os três novos (o módulo `test_gui` tem 125
testes). `ruff check pendulum_bench tests`: OK. A GUI foi fechada e reaberta com
o código novo e a ponte do agente respondeu em `127.0.0.1:47600` (placa
conectada em `/dev/ttyUSB0`, ANALOG, telemetria ativa, motor desligado). A
validação na bancada fica pendente: o giro move o motor 1,25 volta e a
calibração grava na NVS, o que exige autorização e a haste presa por quem
opera.

### 2.10 16/11/2026 — calibração do LQR: prazos em tempo de host

**Motivação.** O usuário relatou que não conseguia concluir a **calibração
automática do LQR**; a tela mostrava "Calibração não concluída. A aquisição
deixou de atualizar durante a calibração". Reproduzindo pela ponte do agente
(`lqr.start`), a rotina atravessou configuração, alinhamento (com a repetição
automática de polos), medição da roda e chegou ao passo manual em uma das
tentativas; em outra parou na identificação da roda.

**O que mudou.** Em `pendulum_bench/lqr_calibration.py`:
- Os prazos de vivacidade em tempo de host eram menores que o atraso de um
  quadro da interface. A rotina executa na thread da serial e a thread da GUI
  segura o GIL ao desenhar; medindo pela ponte, uma resposta da GUI levou até
  0,19 s. Os limites eram 0,15 s (amostras), 0,06 s (confirmação de `MOTOR`),
  0,20 s (controle ativo na validação) e 0,15 s (confirmação do `ENABLE`).
  Passaram a `HOST_LIVENESS_LIMIT_S` (1,0 s) e `MOTOR_REPLY_TIMEOUT_S`
  (0,4 s).
- A lacuna real de aquisição passou a ser conferida pelos **timestamps do
  firmware**: intervalo entre dois quadros da placa acima de
  `BOARD_GAP_LIMIT_US` (0,5 s) encerra a rotina com a mesma mensagem. Atraso do
  host não conta; lacuna da placa, sim.
- `tests/test_lqr_calibration.py` ganhou quadro lento do host sem aborto,
  confirmação de `MOTOR` atrasada tolerada e lacuna de timestamp da placa
  abortando a rotina.

**Problemas encontrados e soluções.**
- A aquisição da placa estava normal: 600 quadros em 3 s com lacuna máxima de
  6,2 ms, amostras válidas e idades abaixo de 1,5 ms. Quem parou foi o
  processamento no host, e o watchdog interpretou como perda de aquisição.
- Duas tentativas de reprodução deixaram a rotina rodando no passo manual: a
  ponte confirma o pedido antes de a rotina publicar a primeira fase e o laço de
  observação saiu cedo. A rotina foi cancelada pela API e os ajustes originais
  voltaram (motor 1 ms/haste 2 ms, IIR 5, ganhos `-960298`/`-113227`/`-1292`).
- A identificação da roda falhou em 1 de 3 execuções com "Inércia ou atrito da
  roda inconsistentes"; nas outras passou (uma chegou ao passo manual). Fica em
  aberto: o próximo passo é gravar a captura da fase `wheel` para comparar
  torque aplicado e resposta.
- O alinhamento foi rejeitado uma vez (POLE_PAIRS) nas três execuções; a
  repetição automática existente resolveu. Também fica registrado.

**Evidências.** Suíte completa no devcontainer sob `xvfb-run`:
**521 testes OK**. Reprodução pela ponte com as fases registradas (`stop`,
`offsets_wheel`, `align_wheel`, `retry_alignment_wait`, `wheel_rest`,
`wheel`, `wait_identification`). Nada commitado.

### 2.11 16/11/2026 — apoio da haste na medição da roda

**Motivação.** O usuário relatou que a calibração do LQR passou a falhar sempre
na medição da roda com "A haste saiu do apoio durante a medição da roda; inicie
com ela no batente", mesmo com a haste apoiada (≈88,5° no apoio). Na mesma
sessão a rotina também parou na sintonia ("Nenhum ganho estabilizou o modelo…").

**O que mudou.**
- Em `pendulum_bench/lqr_calibration.py`, a conferência de apoio durante a
  excitação da roda comparava o ângulo com o do início da fase dentro de **1°**.
  A reação dos pulsos e a folga do batente mexem alguns décimos de grau, então
  a medição era abortada por movimento pequeno. Passou a valer o mesmo critério
  de apoio do resto da rotina (`stop_rest_angle_ok`, 80–100° com o zero
  conhecido) e a velocidade da haste (≤0,15 rad/s), em `_wheel_support_ok`. A
  mensagem mostra o ângulo e a velocidade medidos.
- Os avisos do alinhamento e da medição da roda passaram a dizer "deixe a haste
  apoiada no batente, sem segurar".
- Em `pendulum_bench/lqr.py`, quando nenhum candidato estabiliza o modelo, a
  mensagem inclui o modelo identificado (inércia da roda e da haste, torque de
  gravidade e resíduo), para separar falha de identificação de falha de sintonia.
- `tests/test_lqr_calibration.py` ganhou variação pequena no apoio sem aborto e
  saída da faixa do batente abortando com a mensagem.

**Problemas encontrados e soluções.**
- O erro não era falta de apoio: a haste ficava dentro da faixa do batente
  (~88,5°); o critério de 1° em torno do ângulo inicial era mais rígido que o
  próprio apoio aceito pela rotina.
- Depois da correção dos prazos (2.10), a rotina chegou à sintonia e falhou
  porque nenhum dos nove candidatos estabilizou o modelo identificado. O modelo
  agora sai na mensagem; a identificação da roda continua intermitente (2.10).

**Evidências.** Suíte completa no devcontainer sob `xvfb-run`:
**523 testes OK** (os dois novos de apoio da roda incluídos). `ruff check
pendulum_bench tests`: OK. Nada commitado.

### 2.12 17/11/2026 — diagnóstico da perda de estabilização e taxas altas

**Motivação.** O usuário relatou que o pêndulo deixou de estabilizar.

**O que mudou.** Pelo terminal do Devcontainer, o usuário aplicou `SET`
(pedido 3) do conjunto de períodos e filtros antes validado: aquisição de
5/5 ms, filtro ordem 1 com cortes motor/haste de 40/30 Hz, cortes de velocidade
20/15 Hz e LQR a 5 ms. Zero, calibrações do motor, ganhos e demais campos
foram preservados. Este registro foi acrescentado a `docs/history.md`.
Não houve `SAVE`, flash ou acionamento do motor nesta etapa.

**Problemas encontrados e soluções.** A leitura anterior mostrava aquisição
1/2 ms, filtro ordem 5 a 10 Hz, LQR a 2 ms com ganhos do conjunto de 5 ms e
falha 4 (`SAMPLE_TIMING`). Esses ajustes diferem do conjunto validado; ainda
não está demonstrado que explicam toda a perda de estabilidade. O zero atual
é 270055 mdeg e as calibrações do motor também diferem dos registros antigos;
não foram revertidos sem medição. O acesso do agente ao Docker foi negado por
permissão e a ponte local não respondeu daqui; as leituras foram fornecidas
pelo usuário a partir do Devcontainer.

**Evidências.** `status` colado pelo usuário após o pedido 3 confirmou todos
os sete campos aplicados em `active_settings`, sem pedido pendente, falha 0,
`state_ready = 1`, controle desativado, modo manual 0, EN baixo e duties
zerados. A captura isolada não prova ausência contínua de falhas nem
estabilidade em malha fechada. Persistência não verificada; conferência da
vertical física e ensaio de estabilização pendentes. Nenhum teste ou build
foi executado nesta etapa; nada commitado.

**Leitura seguinte fornecida pelo usuário (13:44).** O LQR estava ativo
(`enabled = 1`), com EN alto e PWM aplicado, falha 0 e estimador pronto.
O estado do controle mostrava ângulo −0,010886 rad (−0,624°), velocidade da
roda 4,028406 rad/s e torque comandado de 0,008365 N·m. A amostra de ângulo
mais recente mostrava ADC −0,781° e I2C −0,758° (instante diferente do estado
do controle). Os contadores acumulados de períodos perdidos continuavam em
1/3, iguais à leitura anterior. Não foi informado se a haste estava livre
ou segurada; essa leitura não valida estabilidade nem o zero pela vertical.
Foi orientado desativar antes de medir o zero. Estado final desarmado ainda
não confirmado; nenhum comando de acionamento foi enviado pelo agente.

**Recuperação de equilíbrio informada pelo usuário.** O operador confirmou
que a haste estava equilibrando sozinha. Uma segunda leitura mostrou LQR
ativo, falha 0, ângulo −0,013825 rad (−0,792°), roda a 0,290319 rad/s e
torque −0,001352 N·m. Os timestamps dos estados do controle avançaram de
1986427187 para 2121379187 us (134,952 s); os contadores de aquisição
permaneceram em 1/3 e os de controle em 0. A média e o RMS publicados da
roda caíram de 1,768/2,077 para 0,372/0,726 rad/s. Há evidência de recuperação
após restaurar períodos e filtros, sem alterar zero ou ganhos. Como os sete
campos mudaram juntos e não há captura contínua, não se isolou a contribuição
de cada ajuste nem se mediram extremos de toda a janela. Os quadros ausentes
na recepção passaram de 192 para 325; essa perda de telemetria é distinta dos
contadores de aquisição e controle. Persistência dos ajustes e encerramento
desarmado seguem pendentes; último estado recebido está energizado.

**Pedido de aquisição mais rápida e menor vibração.** O usuário pediu taxas
compatíveis com o FOC de 10 kHz anteriormente gravado. A inspeção de
`src/main.cpp` confirmou aquisição separada, despertada por timer de 1 ms;
`Controller::estimate_speed` usa timestamps dos encoders e aceita amostras
repetidas sem derivar novamente. `MotorDriver.cpp` já interpola o alvo de
corrente ao longo de `control_period_us`. Portanto, FOC a 10 kHz não implica
aquisição angular a 10 kHz, e a taxa de 200 Hz sozinha não prova a causa da
vibração. A taxa do FOC atualmente gravado não foi medida nesta sessão.
Foi proposto, ainda sem aplicação confirmada, um ensaio de aquisição e LQR
a 2 ms (500 Hz), oversampling 2, mantendo filtros ordem 1, cortes 40/30 Hz e
velocidades 20/15 Hz. O custo estimado antigo de aquisição com oversampling 2
é de 0,42 ms por encoder; não substitui medição de intervalos nesta montagem.
Ganhos e calibrações atuais são preservados como ponto de partida experimental;
a estabilidade a 2 ms não está certificada pelo ensaio anterior de 5 ms. Os
ganhos antigos calculados para outros períodos usam outro conjunto de modelo
e pesos e não foram transplantados. Aumento de taxa não garante menor ruído
de velocidade nem menor vibração. `SET` deve ser feito desarmado, sem `SAVE`,
e a aquisição deve ser conferida antes de qualquer ensaio energizado.

**Resultado do primeiro ensaio a 500 Hz.** O usuário confirmou o desligamento
pelos pedidos 7/9 e aplicou o pedido 8. A leitura seguinte confirmou aquisição
e LQR de 2000 us, oversampling 2, EN baixo, duties zerados e modo manual 0,
mas apresentou falha 4 com `state_ready = 1`. A configuração de 500 Hz não
passou na verificação desarmada. Os contadores de aquisição continuaram em
1/3; o contador de controle estava em 1 já antes da mudança. `saved_settings`
mostrou o conjunto de 5 ms/oversampling 4 reconhecido pela GUI como salvo;
não foi fornecida confirmação de reboot. A inspeção de `advance_deadline`
mostra contagem de prazos inteiros perdidos; já o estimador rejeita intervalos
acima de 1,5 período (3 ms neste ensaio), tempo não positivo ou derivada
inválida. Logo, contadores inalterados não excluem jitter suficiente para
disparar a falha. O timer de aquisição de 1 ms, leituras sequenciais e
operações I2C periódicas são fontes possíveis de variação, ainda sem
isolamento por captura dos timestamps de cada leitura. A falha pode reter um
evento transitório do SET; uma única leitura não demonstra recorrência.
Foi orientado retornar ao conjunto de 5 ms/oversampling 4, sem SAVE, antes
de continuar o diagnóstico. Retorno ainda não confirmado; não foi alterada
a tolerância de temporização nem aplicado firmware.

**Retorno confirmado e captura preparada.** A leitura após o pedido 10
confirmou o conjunto de 5 ms/oversampling 4, falha 0, controle desativado,
modo manual 0, EN baixo e duties zerados. Para investigar o evento de 2 ms,
foi preparado o script temporário `.cache/acquisition_probe.py`: recusa
bancada energizada, aplica aquisição/LQR e telemetria a 2 ms com oversampling
2, coleta por 30 s e tenta restaurar os cinco campos originais e confirmar
desarme ao sair, inclusive em erro ou interrupção. Não envia ARM, ENABLE ou
SAVE. O resultado fica no cache, com timestamps brutos, estados do controle,
intervalos observados e perdas de telemetria; estas limitam a interpretação
das lacunas como falhas de aquisição. A telemetria de 500 Hz também acrescenta
carga e o ensaio não a separa da aquisição. O script foi inspecionado, mas
a execução e a validação no Devcontainer ainda estão pendentes por falta de
acesso do agente ao Docker. Nenhuma nova mudança de configuração foi executada
pelo agente.

**Captura executada pelo usuário e falha da restauração.** O script coletou
13998 quadros em cerca de 30 s, mediana de 2000/1997 us motor/haste,
903 números de sequência ausentes e falha 4. A restauração foi recusada
porque o script enviou SET enquanto o STOP ainda aguardava confirmação.
O `before` do arquivo já contém 2/2/2 ms, oversampling 2 e telemetria 2 ms;
restaurar esse instantâneo não devolveria o conjunto validado de 5 ms.
O script temporário passou a exigir partida no conjunto de 5 ms e esperar
ausência de pedido pendente e avanço do timestamp de controle após STOP
antes de restaurar. Essas alterações ainda não foram executadas no
Devcontainer; a falha de restauração não foi declarada resolvida por teste.
O usuário foi orientado a restaurar explicitamente os cinco campos validados.

**Análise do JSON bruto.** A captura local foi lida com `jq`. Entre pares
com incremento de `sample_sequence` igual a 2 (duas atualizações publicadas),
o maior intervalo da haste foi 3023 us, acima da guarda de 3000 us; o maior
do motor foi 2646 us. Houve um par dessa classe acima de 3 ms. O evento é
compatível com a falha de temporização, sem provar sua causa exclusiva.
Muitos intervalos maiores vieram com quatro ou mais atualizações, mostrando
leituras omitidas pela telemetria, não lacunas iguais na aquisição. Após o
SET o estado mostrou falha 0 em 3321902688 us e falha 4 em 3322003187 us;
a falha reapareceu aproximadamente 100,5 ms depois daquele estado. Ainda
não há medição que isole agendamento, ADC e referência I2C. Último estado
observado desarmado; restauração dos ajustes aguarda confirmação.

**Pedido 15 e correção preparada no firmware (validação pendente).** O usuário
confirmou o retorno de aquisição/LQR a 5 ms, oversampling 4 e telemetria 5 ms;
falha 0, modo manual 0, EN baixo e duties zerados. Em `src/main.cpp`, a task
de aquisição passou a rearmar um timer de disparo único para o próximo prazo
de encoder ou telemetria, descontando o trabalho já executado. A notificação
periódica de 1 ms acrescentava quantização à espera, incompatível com garantir
a margem de apenas 1 ms da guarda a 500 Hz. As funções de prazo e espera
ficam em `src/encoders/acquisition_schedule.h`; a grade absoluta e a contagem
de períodos perdidos foram preservadas. A guarda de 1,5 período, os ganhos,
as calibrações e o tick do FOC não foram alterados. A mudança remove uma fonte
identificada de atraso, mas não comprova eliminação da falha: custo de I2C,
latência do timer e da task ainda exigem medição.

`tests/test_firmware_services.cpp` recebeu testes de seleção do próximo prazo,
telemetria desativada, prazo vencido, 100 ciclos a 500 Hz com trabalho variável
e contagem de sobrecarga real. O texto e a fonte PlantUML da arquitetura foram
atualizados; o SVG precisa ser regenerado no Devcontainer. Nenhum teste ou
build desta alteração foi executado: o Docker continua inacessível por
permissão. A mudança está preparada no working tree, sem flash, SAVE ou commit;
conserto e operação a 500 Hz permanecem pendentes de validação. Atenção ao
build: o padrão do fonte é FOC de 500 us; a variante de 10 kHz exige
`CONTROL_TICK_US=100`, como nos scripts de bancada anteriores.

**Validação parcial executada pelo usuário no Devcontainer.** O trecho
fornecido mostrou `pio check`: clang-tidy PASSED (10,785 s), cppcheck PASSED
(4,456 s), sem achados HIGH e com três MEDIUM em `src/motor`. A regeneração
dos SVGs terminou com a pasta de saída indicada pelo script. O trecho não
incluiu o resultado do teste nativo nem do build a 10 kHz; ambos aguardam
confirmação explícita. Nenhum upload ou ensaio na placa foi informado após
a alteração. A correção continua pendente de validação física.

**Margem de I2C e validação das taxas altas (17/11).** A correção do timer foi
gravada e medida na placa. Sozinha ela não bastava: o firmware ainda latcheava a
falha 4 em segundos a 2 ms, com 4 intervalos acima de 3 ms em 60 s numa captura
isolada e 88 em 45 s na comparação I2C×analógico, causados pela conferência de
CONF e pela referência I2C caindo no mesmo passe. O modo I2C a 2 ms já era estável (0 violações em 45 s), o que
isolou o custo variável do caminho analógico. A correção no `AS5600_driver`: no
passe com conferência de CONF a referência I2C é pulada; as referências dos dois
encoders são alternadas (contador defasado) e as conferências usam grade
absoluta com fases de 100/150 ms. A cadência da referência continua a cada
quatro amostras. Testes nativos cobrem o passe com CONF sem referência e a fase
entre encoders. Depois da gravação: 0 falhas, 0 períodos perdidos e 0 intervalos
acima de 3 ms em 120 s com LQR a 500 Hz e 30 s com LQR a 1 kHz, motor desarmado
([highrate_2026-11-17.json](measurements/highrate_2026-11-17.json)). Ficou
aplicado o conjunto de aquisição de 2 ms com oversampling 2, telemetria de 2 ms
e LQR de 1 kHz (ganhos `-983095`/`-115644`/`-1329`) por `SET`, sem `SAVE`; a
NVS segue com o conjunto de 5 ms.

**Ganhos dos presets e calibração.** A auditoria da bancada mostrou que os
presets `lqr-rates`/`candidatos` vinham de pesos de Q/R antigos e estavam cerca
de 43% acima dos ganhos coerentes com o modelo validado. Foram corrigidos para
os valores de 5/2/1 ms, com teste que recalcula os ganhos do JSON do modelo e
compara com os presets. A calibração automática deixou de forçar 5 ms e agora
preserva o `control_period_us` ativo; sem isso, calibrar em 500 Hz/1 kHz
devolveria a placa a 5 ms e gravaria ganhos do período errado. A GUI deixou de
pedir o conjunto de 5/5 ms nos avisos de taxa baixa. Fechamento: 526 testes OK,
Ruff OK e `pio check` PASSED (restam os 3 MEDIUM antigos de `src/motor`). O
build de 10 kHz exige `-D CONTROL_TICK_US=100`; o padrão do fonte continua
500 us.

**Conferência de CONF fora do passe e aquisição a 1 kHz (17/11).** Um segundo
build ainda latcheava a falha 4 em 1 e 1,5 ms: abaixo de 2 ms o custo variável
de I2C (referência + conferência) e a amostra publicada antes da troca de
ajustes não cabiam na guarda de 1,5 período. A correção: abaixo de 2 ms a
referência I2C de diagnóstico deixa de ser lida; a conferência de CONF sai do
passe de leitura e roda em `service_config()` depois das duas leituras, com a
primeira amostra após uma escrita descartada para o DAC estabilizar; e o
estimador só é atualizado com amostras publicadas depois da troca de ajustes
(`controller_not_before_us`). A rampa de corrente passou a usar o maior entre
`control_period_us` e `motor_period_us`, para não encurtar a suavização quando
o LQR fica mais rápido que a aquisição. Validação na placa, desarmada: 1 ms
(1 kHz) com oversampling 1 e 2, 1,2 ms e 1,5 ms, LQR de 2 e 4 kHz e telemetria
de 2 ms e de 10 ms — 0 falhas, 0 períodos perdidos e 0 intervalos fora da guarda
em 90 s por taxa de aquisição (60 s por taxa na fase final). `control_work` 27
us (máx. 53) e `foc_work` 14 us (máx. 35)
([highrate_2026-11-17.json](measurements/highrate_2026-11-17.json)). Ficou ativo
o conjunto de aquisição 1 ms/oversampling 2, LQR de 250 us (ganhos
`-987467`/`-116108`/`-1336`) e telemetria de 10 ms por `SET`, sem `SAVE`.

**Solver e simulação da bancada para o LQR rápido.** O limite de iterações da
Riccati (20 mil) era o motivo de 2 kHz e 4 kHz "não convergirem" com os pesos
validados: a 2 kHz são ~27 mil iterações e a 4 kHz ~42 mil, e os ganhos passam
na checagem de estabilidade discreta. O limite subiu para 60 mil, os presets
`lqr-rates` e `timing` ganharam 2 kHz e 4 kHz e o preset `acquisition` ganhou
1 ms/1 ms. A simulação de sintonia passou a usar passo igual ao período de
controle (antes fixo em 1 ms), o que importa só acima de 1 kHz. Teste de
regressão recalcula os ganhos dos presets a partir do JSON do modelo
(5 ms a 4 kHz).

**Suavização do controle a 1 kHz (17/11).** O usuário relatou leituras
oscilando muito e pediu a operação mais suave possível. Diagnóstico pela ponte
do agente, com o controle ligado: torque σ ≈ 22,9 mN·m e velocidade da haste
σ ≈ 0,18 rad/s; o ganho de velocidade da haste (0,116 N·m·s/rad) transformava
isso em ~21 mN·m RMS de torque. A origem é a quantização do AS5600 com período
de 1 ms (um passo = 1,53 rad/s) somada a cortes largos herdados do conjunto de
5 ms. A/B desarmado, quatro janelas de 6 s: com IIR 1 a 10 Hz na haste, 20 Hz no
motor e cortes de velocidade 10/5 Hz, a velocidade da haste caiu de
0,128–0,138 para 0,0328 rad/s (−75%), a da roda de 0,185 para 0,067 rad/s
(−64%) e o ângulo filtrado de 1,9–2,0 para 1,34–1,35 mrad (−30%). O conjunto
foi aplicado por `SET` em RAM, sem `SAVE` (pedido explícito do usuário); a placa
ficou desarmada. A NVS continua com os cortes antigos (40/30, 20/15).

*Segunda rodada, com o usuário pedindo ainda mais suavidade.* O oversampling 4
reduziria o ruído do ADC, mas a 1 ms o passe maior estoura a guarda: a falha 4
apareceu em ~1,4 s de ensaio e em uma janela de 30 s. O caminho foi manter
oversampling 2 e baixar os filtros: IIR 1 com haste 5 Hz, motor 20 Hz e
velocidades 5/2 Hz. Validação desarmada de 60 s: 0 falhas, ângulo σ 0,86 mrad,
velocidade da haste σ 0,0085 rad/s e da roda 0,041 rad/s. Com o ganho de
velocidade da haste (0,116 N·m·s/rad), a contribuição para o torque cai para
~1 mN·m RMS, contra ~4 mN·m do conjunto anterior e ~21 mN·m do original. O
conjunto ficou ativo em RAM, sem `SAVE`; a NVS mantém os cortes anteriores.

**GUI congela a ponte quando a janela fica coberta (17/11, em aberto).**
Durante os ajustes a ponte do agente passou a expirar; a janela da bancada estava
no segundo monitor, coberta por outra janela. Causa: o laço da GUI para no
render/swap quando a janela não está visível, e a ponte (que roda na thread da
GUI) congela junto; o processo continua vivo com a CPU parada. Foram testadas
duas correções em `pendulum_bench/gui.py` — `wait_for_input=False` e
`vsync=False` — que funcionaram em janelas minimizadas/cobertas em alguns
momentos, mas o congelamento voltou depois; as duas alterações foram
**revertidas**. Situação atual: a ponte é confiável apenas com a janela da GUI
visível; para trabalho automatizado, use serial direta com a GUI fechada. O
processo da bancada foi reiniciado e a janela restaurada.

**`SAVE` de todos os parâmetros e falha isolada (17/11).** A pedido do usuário,
o conjunto ativo foi gravado na NVS com `SAVE` sem trocar ajustes: a placa
respondeu `OK` (a rotina grava alinhamento do motor, referência de equilíbrio e
ajustes) e o `saved_settings` devolvido ficou igual ao ativo — aquisição 1/1 ms,
LQR 250 us, telemetria 10 ms. Depois de um EN/RESET, o `GET` devolveu o mesmo
conjunto e o motor apareceu calibrado (`calibrated = 1`), com a placa desarmada e
sem falha; a referência de equilíbrio estava inválida no `SAVE`, então não
havia referência validada a restaurar. Entre a última validação e o `SAVE` apareceu **uma
falha 4 isolada**, sem reprodução em 180 s de monitoramento desarmado logo
depois e sem período perdido de aquisição. A causa não foi isolada; ficam como
suspeitas uma transação I2C lenta ocasional ou um cache miss na aquisição. Se a
falha aparecer em malha fechada, a recomendação é reduzir a aquisição para 2 ms
(o LQR pode continuar em 4 kHz) e investigar com captura contínua.

**Oscilação ao ligar o controlador e primeiro equilíbrio (17/11).** Ao ativar o
LQR com o conjunto de filtros mais pesado (haste 5 Hz, velocidade 2 Hz) o
sistema oscilou forte e fugiu; a proteção cortou com a roda acima de 100 rad/s
(falha 7 de driver, limite de velocidade da roda). Diagnóstico: o torque
oscilava dominado pelo termo de velocidade da haste — a 1 ms um passo do AS5600
vale 1,53 rad/s, o estimador por diferença de uma amostra é ruidoso e o ganho
de velocidade (0,116 N·m·s/rad) transforma esse ruído em torque. Filtros muito
lentos reduzem o ruído, mas acrescentam atraso de fase (2 Hz ≈ 80 ms) e
destabilizam a malha. Testes supervisionados com limites conservadores
(10°/20 rad/s/30 mN·m): com filtros 20/30 Hz e velocidades 15/20 o controle já
ficou estável; com filtros 10/20 e ganhos completos ainda havia chatter
(~3–5 Hz, torque σ 13 mN·m, saturando às vezes). Com **ganhos a 60%**
(-592480/-69665/-802) e filtros 10/20 Hz a haste ficou 20 s sem as mãos:
ângulo -1,18° ± 0,23°, torque σ 7,7 mN·m, sem saturação e sem falha. O caminho
para voltar aos ganhos completos com suavidade é trocar o estimador de
velocidade por regressão em janela (firmware), que reduz o ruído sem aumentar o
atraso. A configuração estável foi gravada na NVS com `SAVE` a pedido do
usuário e os limites conservadores continuam ativos.

**`SAVE` do conjunto estável (17/11).** A pedido do usuário, o conjunto
validado no ensaio hands-off foi persistido com `SAVE` sem trocar ajustes: a
placa respondeu e o `saved_settings` devolvido ficou igual ao ativo em todos os
campos conferidos (aquisição 1/1 ms, oversampling 2, LQR 250 us, telemetria
10 ms, filtros 10/20 Hz, velocidades 20/15 Hz, ganhos a 60% e limites
10°/20 rad/s/30 mN·m). A conferência da persistência depois de EN/RESET ficou
pendente porque o devcontainer foi encerrado em seguida.

**Estimador de velocidade por regressão em janela (17/11, gravado e
validado).** Para
atacar a causa da oscilação em vez de só reduzir ganhos, o `Controller` passou a
estimar a velocidade por **regressão linear** sobre uma janela curta de
amostras: anel de até 16 pontos por encoder, ângulo contínuo (desembrulhado com
`angle_difference`), janela alvo de ~6 ms (limitada a 3–12 ms) e o mesmo
passa-baixas de primeira ordem dos cortes configurados. A diferença de uma
amostra a 1 ms vale 1,53 rad/s por passo do AS5600; a regressão espalha esse
degrau e reduz o ruído sem aumentar o atraso como um filtro lento. O campo
`speed_scale` deixou de existir. Testes: rampa de 1 rad/s com quantização de
12 bits converge dentro de 0,2 rad/s; um único degrau de quantização saindo do
repouso gera menos de 0,1 rad/s (antes passava de 0,3 rad/s); o teste de limite
de roda e os pulsos do teste de adaptação foram ajustados porque a regressão
suaviza a derivada. Suíte completa: **526 testes OK**; `pio check` PASSED (os
3 MEDIUM de `src/motor` já existiam). Build em cópia limpa com
`-D CONTROL_TICK_US=100`: `.cache/lead/firmware_reg/firmware.bin`, 308032
bytes, sha256 `3c938757e77e…`. Com autorização do usuário o firmware foi
gravado (upload OK, 308032 bytes, hash verificado). A placa **não saiu sozinha
do modo boot** depois do upload: foi preciso um RESET manual do usuário para a
sessão voltar. No ensaio hands-off de 60 s com o firmware novo: 31,9 s
equilibrado, sem saturação de torque, ângulo -1,07° ± 0,20° e torque σ 6,7
mN·m; o ensaio terminou aos 31,98 s com falha 7 de driver cuja causa foi a
**proteção de velocidade da roda** do limite conservador de 20 rad/s
(`motor_fault` 6 = WHEEL_LIMIT, `driver_error` 263 = ESP_ERR_TIMEOUT), não por
oscilação da malha. Um ensaio anterior de 25 s com controle ativo não teve
falhas. Desarmado, a velocidade da haste ficou com σ 0,072 rad/s nos cortes
atuais (10/20 Hz e velocidade 20 Hz). Os limites originais (15°, 100 rad/s,
75 mN·m) foram restaurados em RAM; a NVS ainda guarda os conservadores. O
`status` da ponte passou a expor `motor_diagnostic` para acompanhar falhas do
driver.

**Parada espontânea, limites ampliados e falha 4 do `SAVE` (17/11).** Depois
do firmware novo o usuário relatou que o controle ficou mais suave, mas parava
"do nada" e tolerava menos distúrbios. Causa: a NVS guardava o conjunto
conservador do comissionamento (10°, 20 rad/s, 30 mN·m) e, após o reboot
seguinte ao flash, a placa recarregava esses limites; qualquer transitório
acionava a proteção. Com os limites originais (15°, 100 rad/s, 75 mN·m) a malha
rodou **mais de 176 s sem falhas**, confirmando a causa. A pedido do usuário os
limites foram ampliados para perto do máximo validado — **45°, 500 rad/s,
1000 mN·m** (torque efetivo 183,8 mN·m com 2 A) — e gravados na NVS; a corrente
de 3 A foi testada por 60 s sem falhas e sem chegar ao teto (torque máx
26 mN·m), voltando para 2 A em RAM. O `SAVE` mostrou a origem da falha 4
isolada já vista em 17/11: a gravação na NVS cria uma lacuna de amostras e
`Controller::update` latcheia SAMPLE_TIMING mesmo com o controle desligado. A
correção (não latchear SAMPLE_TIMING quando `!state.enabled`, apenas reiniciar
a estimação) foi implementada, coberta por teste no `test_controller.cpp` e
compilada em `.cache/lead/firmware_timing_fix/firmware.bin` (308032 bytes,
sha256 `4ee5b069…`); a suíte completa passou com 526 testes e o tick de 100 us
foi conferido no disassembly. Com autorização do usuário o firmware foi
gravado; a placa estava em modo boot e exigiu BOOT+RESET manual para entrar no
download e RESET depois para rodar. Em seguida a corrente foi para **3 A** e
gravada com os limites novos; o `SAVE` terminou com `fault = 0`, confirmando a
correção no hardware.

**Sintonia do LQR e calibração automática (17/11).** Para melhorar a calibração,
a simulação usada pela sintonia (`_simulate_feedback` em `pendulum_bench/lqr.py`)
passou a modelar o **estimador por regressão** do firmware (ângulo contínuo,
janela de ~6 ms e o passa-baixas dos cortes), em vez da derivada de uma amostra.
Com isso a sintonia off-line aceitou ganhos próximos do projeto: melhor
candidato `-959534`/`-111675`/`-1293`, contra `-987467`/`-116108`/`-1336` do
projeto. Ensaios supervisionados com o firmware novo: **80%** ficou 60 s
estável (torque σ 9,7 mN·m, ângulo -0,73° ± 0,23°) e **100%** também ficou
60 s estável (torque σ 11,9 mN·m, máx 71 mN·m, sem saturação); o usuário optou
por manter 60% e rodar a **calibração automática completa**. Dois bloqueios
apareceram e foram corrigidos: com `wheel_limit` grande a calibração usava
período de motor de 5 ms e o `enable` recusava (a roda giraria ≥ π/2 rad entre
amostras) — agora `calibration_motor_period_us` reduz o período (2827 µs para
500 rad/s); e a fase de sintonia bloqueia a thread da serial por ~9 s, o que
disparava "aquisição deixou de atualizar" — a fase agora tolera quadros
atrasados/truncados e zera a referência de lacuna ao aplicar os ganhos.
Testes da calibração: **45 OK**; suíte completa: **530 testes OK**. A terceira
tentativa concluiu em 17/11 (~96 s, com uma repetição automática do alinhamento
inicial por falha 7): ganhos sintonizados **-1060974**/**-131565**/**-1659**,
referência -7297 µrad, validado por 25 s e gravado na NVS. A rotina também
persistiu os ajustes do ensaio (2,827/5 ms, os4, telemetria 5 ms, filtros
30/40 Hz) e limites de ensaio (torque 110 mN·m, ângulo 15°), mantendo corrente
3 A e roda 500 rad/s; a volta à aquisição de 1 ms e aos filtros 10/20 Hz fica
como decisão/ensaio pendente.

**Ganhos calibrados x suavidade e perda de leituras do encoder (17/11).** No uso
prático os ganhos da calibração (-1060974/-131565/-1659) ficaram **duros e
ruidosos** (torque σ 32 mN·m e roda chegando a ±20 rad/s no ensaio rápido), e o
usuário declarou preferir suavidade a tolerância a distúrbios. Voltamos ao
conjunto rápido com **ganhos a 60%**, que já tinha sido o mais suave: 60 s
ativo, 0 falhas e torque σ 9,9 mN·m; o conjunto foi gravado na NVS
(`saved_settings` igual ao ativo, `fault = 0` após o SAVE). No conjunto de 5 ms
que a calibração gravou, o encoder da haste passou a acusar leitura inválida
com erro 0x103 (depois 0x108, ADC saturando): a conferência de CONF por I2C roda
**dentro da leitura analógica** nesse regime; quando uma transação não conclui
(0x103), a amostra inteira é invalidada e a checagem é repetida a cada amostra,
sem recuo nem reset do barramento — só o RESET recuperou. Em 1 ms a conferência
é adiada e a falha não invalida a leitura; com timeout I2C de 10 ms e skew de
30 ms o conjunto rápido ficou estável. A correção robusta de firmware (não
invalidar por falha de CONF e resetar o barramento após falhas seguidas) ainda
não foi implementada/gravada (ver 3.21).

**Correção de falhas transitórias gravada (17/11).** O firmware **f3e295ae…**
(308032 bytes, tick de 100 us conferido) foi gravado com autorização do usuário:
com o controle desligado, qualquer falha de amostra (settle de ADC/CONF, lacuna
de NVS, leitura inválida ao aplicar ajustes) apenas reinicia a estimação em vez
de latchear falha; as proteções com o controle ligado continuam iguais. A placa
precisou de BOOT+RESET para o download e RESET para rodar. Validação: `SET` +
`SAVE` seguidos terminaram com `fault = 0` (antes latcheava falha 1/4) e 77/77
amostras válidas; placa desarmada. A robustez do I2C da conferência de CONF
(falha não invalidar a amostra, reagendamento e `i2c_master_bus_reset` após 3
falhas seguidas) foi implementada e gravada no firmware **2389c2ce…**;
validada a 5 ms com 393/393 amostras válidas e 0 falhas (3.21).

**Opção sem filtro analógico e mais suavidade (17/11).** O usuário pediu para
adicionar a opção **sem filtro analógico** e verificar o impacto no equilíbrio.
Foi adicionado `FilterType::NONE` no firmware (bypass real em `LowPassFilter`),
na validação, na GUI (“Sem filtro”), na simulação da bancada e com testes no
filtro, no driver, na GUI e no formulário; firmware **11861e85…** (308048 bytes)
gravado com BOOT+RESET/RESET. Comparação: com IIR 10/20 e velocidades 20/15 o
torque σ era 9,9 mN·m e a velocidade da haste desarmada σ≈0,07 rad/s; **sem
filtro** o torque σ subiu para **26,7 mN·m** (máx 107 mN·m) e a velocidade
desarmada para σ≈0,33 rad/s — a leitura crua ainda equilibrou por 30 s, mas
muito mais áspera. Para suavizar mais, o conjunto final passou a IIR 10/20 com
cortes de velocidade **10/5 Hz**: 60 s ativo, 0 falhas, torque σ **7,35 mN·m**,
ângulo σ 6,4 mrad; gravado na NVS. Suíte completa: **532 testes OK**.

### 2.13 30/11/2026 — referência I2C em 1 kHz e curvas no gráfico

**Motivação.** O usuário relatou que, em parte das vezes, o I2C parava de ser
lido e acompanhado na interface mesmo com a caixa **I2C** marcada, e pediu que as
caixas de gráficos se ajustassem para incluir todas as leituras. A consulta à GUI
em execução mostrou `read_mode=ANALOG`, aquisição **1/1 ms**, telemetria de
10 ms e `pendulum_i2c_time_us = motor_i2c_time_us = 0` em todas as amostras: a
referência de comparação estava desligada pelo corte de 2 ms introduzido em
17/11 para caber a guarda de 1,5 período. O sintoma não era intermitente por
falha de I2C; dependia da taxa de aquisição.

**O que mudou.**
- Firmware (`src/encoders/AS5600_driver.*`, `src/main.cpp`):
  `service_reference()` lê a referência fora do passe abaixo de 2 ms, a 10 Hz
  (fases de 25/75 ms na grade de 100 ms, alternadas com a conferência de CONF),
  só quando a folga até o próximo prazo comporta o orçamento estimado
  (~500 us a 400 kHz). O resultado fica em cache e `read_angle()` o publica com
  o timestamp original da transação; acima de 2 ms o caminho continua lendo no
  passe a cada quatro amostras. A task de aquisição chama
  `service_reference()` depois de `service_config()` e recalcula a folga entre
  os dois encoders.
- GUI (`pendulum_bench/gui.py`): a reconstrução das curvas saiu do laço de
  atualização para `refresh_curves()`; marcar uma curva reconstrói
  imediatamente o trecho guardado, inclusive durante a pausa (limitado ao
  instante da pausa) e, com **Y automático** desligado, ajusta o eixo uma vez
  para incluir a leitura sem religar o auto-fit. Antes, a curva só reaparecia na
  próxima amostra e podia ficar fora do eixo manual.
- `docs/architecture/README.md` e o manual deste arquivo foram atualizados para
  a nova cadência.

**Problemas encontrados e soluções.**
- O primeiro teste do cache supunha que uma falha de conferência de CONF
  apagaria a última referência. O correto é a referência ser independente do
  ADC: a asserção foi corrigida em `test_encoder_outputs`.
- A worktree não recebe `docs/measurements/` (ignorado pelo git). Os testes de
  replay ficaram verdes com um link relativo para a cópia do checkout principal,
  sem duplicar os 45 MB.
- O ajuste manual do eixo é aplicado só no quadro seguinte; o teste precisou
  desenhar antes de conferir os limites, como já acontece em `apply_y_range`.

**Evidências.** Testes e build no devcontainer (seção 5):
`tests/test_firmware_services.cpp` cobre folga insuficiente, leitura única,
cache com timestamp, falha da referência sem invalidar o ADC e modo I2C sem
transação extra; `tests/test_gui.py` cobre a curva habilitada com Y manual e
durante a pausa; `pio run -e esp32dev` com `CONTROL_TICK_US=100` e
`pio check -e esp32dev` passaram (3 MEDIUM antigos de `src/motor`).
**Gravado e validado na placa em 30/11.** O primeiro upload parou em 83% ("The
chip stopped responding") e exigiu BOOT+EN manual; a segunda tentativa gravou os
309.120 bytes com hash verificado. Depois do EN, a telemetria ao vivo mostrou
410/410 quadros com I2C válido e timestamps de referência espaçados 100,0 ms; a
GUI da branch abriu conectada, 600/600 amostras com I2C válido, idade máxima
0,262 ms e `missed_periods` de aquisição estável em 2. **Nada foi salvo na
NVS.** Ver 3.22 e 5.

**Entrega.** Commit `9169a50` na branch `fix-i2c-reference-plot`, mesclado em
`main` por fast-forward em 30/11. A GUI de revisão rodou a partir da worktree e
foi fechada; a worktree em `.agents/worktrees/fix-i2c-reference-plot` permanece
com o mesmo código de `main` até ser removida.

### 2.14 30/11/2026 — bancada enxuta, busca de ajustes e mais área de gráfico

**Motivação.** Na revisão da aba 1 o usuário apontou texto desnecessário — citou
"sentido: +1 (assumido)", "marcador: relativo (+1 assumido)" e o aviso "Sem
modelo identificado: ângulo medido; sentido absoluto desconhecido" —, pediu para
manter só filtros IIR de até terceira ordem e os FIR equivalentes, adicionar um
botão de busca de configurações e aumentar a área útil dos gráficos, que são a
informação mais importante da tela. Pediu também que o trabalho fosse feito em
uma worktree: `gui-compact-search`, criada a partir de `600e110`.

**O que mudou.**
- `pendulum_bench/twin_view.py`: o bloco de status do gêmeo caiu de 13 para 5
  linhas (θ, ω_h, ω_roda rel, τ_cmd e Iq); `ω_roda abs` foi removida a pedido
  do usuário, depois da mesclagem. Sentido, qualidade, referência, torque
  entregue e procedência do marcador saíram do texto; o ponteiro e a seta de
  rotação continuam no desenho.
- `pendulum_bench/twin_panel.py`: o resumo do modelo saiu da faixa fixa e foi
  para dentro do cabeçalho recolhível "Modelo e limites da simulação"; o título
  virou "Gêmeo digital" na mesma linha dos modos; a linha de aviso fica
  reservada e só recebe texto quando há problema (telemetria antiga, conexão
  encerrada, erro ou processamento). O desenho acompanha a altura da coluna
  (280x440 em 1366x768).
- `pendulum_bench/gui.py`, aba 1: resumo dos encoders sem idade e sem leitura
  I2C no caminho normal (a idade só aparece quando passa do limite; o I2C só no
  modo I2C ou com erro/aviso). Controles do gráfico em uma faixa (pausa, seguir
  tempo, janela e limpar; "Restaurar" foi para "Escala e zoom") e seletores de
  curva em uma faixa com nome curto e a cor da série; a legenda dentro de cada
  gráfico foi removida. A moldura fixa dos gráficos caiu de 164 para 92 px e a
  coluna do gêmeo passou a 660 px em 1366x768, sobrando 626 px para os gráficos.
- `pendulum_bench/settings.py` e `gui.py`: na interface a ordem do IIR fica
  limitada a 1–3 e, com FIR, o campo de ordem vira leitura:
  `minimum_fir_order()` calcula a menor ordem Hamming que atinge os dois cortes
  e a dica informa coeficientes e atraso nominal. Firmware e protocolo continuam
  aceitando IIR 1–10 e FIR 2–64; uma placa com ordem antiga continua aparecendo
  com o valor confirmado, sem o formulário mentir.
- `gui.py`, aba 2: busca de ajustes com campo, botão "Buscar" e Ctrl+F. Casa
  rótulo, nome interno e opções de combo ("fir", "i2c"), abre as seções, destaca
  o campo com tema próprio, rola até ele e, repetida com o mesmo termo, avança
  para a próxima ocorrência. A linha "Na placa: ..." foi fundida com
  `active_mode` no cabeçalho, e o título "Motor em tempo real" e a legenda de
  cores do dial foram para o tooltip — espaço que a busca ocupa sem rolar a aba
  em 1366x700.
- `scripts/verify_bench_workflows.py`: passou a medir altura dos gráficos e
  número de linhas do status, e a exercitar a busca e os limites do filtro.

**Problemas encontrados e soluções.**
- A worktree não recebe `docs/measurements/` nem `src/telemetry/generated/`
  (ignorados pelo git). Os testes de replay e os que compilam firmware ficaram
  verdes com links simbólicos relativos e duas linhas em `.git/info/exclude`
  (arquivo local, não versionado), sem duplicar os 45 MB.
- `item_state(...)["rect_min"]` de um ajuste em `config_content` vem
  descontada a rolagem, mas o `scroll_max` do Dear PyGui ficava abaixo do
  conteúdo real; um espaçador no fim do formulário garante que o último ajuste
  suba até o topo.
- O aviso do gêmeo vazio zerava a altura da linha e deslocava o desenho; a linha
  reserva um espaço para manter a posição.
- A primeira rolagem da busca usava a posição do container, que o Dear PyGui não
  expõe para `mvChildWindow`; a conta passou a usar a diferença entre a posição
  do campo e o topo da área visível.
- Com a faixa da busca, a aba 2 passou a rolar em 1366x700. O encaixe voltou
  reduzindo o que a aba carrega acima e abaixo do formulário do motor
  (`config_height - 110`, sem título do dial e sem a legenda de cores).
- Temas criados com tag fixa estouravam "alias já existe" na segunda janela dos
  testes; a criação passou a ser guardada por `does_alias_exist`.

**Evidências.** `python3 -m unittest discover -s tests` no devcontainer
(Xvfb 1920x1080): **531 testes OK**. `python3 -m scripts.verify_bench_workflows
--output-dir .cache/gui-verify` em 1920x1080, 1366x768, 1366x700, 1280x800 e
900x650: `passed: true`, sem rolagem horizontal e sem texto vazando. Altura de
cada gráfico: 214→246 px (1366x768), 180→212 (1366x700), 230→262 (1280x800),
620 (limite) em 1920x1080 e 130 (mínimo) em 900x650; a rolagem da aba em
900x650 caiu de 285 para 213 px. Capturas em `.cache/gui-verify/`. **Nada foi
gravado na placa.** Mesclado em `main` a pedido do usuário: `3ae0185` na branch
`gui-compact-search` e `46683f2` (merge) em `main`, onde a suíte completa
fechou com **533 testes OK** e a mesma verificação de GUI passou
(`.cache/gui-verify-main/`).

### 2.15 30/11/2026 — centro pelos batentes com o curso medido, sem supor 180°

**Motivação.** Na revisão do gêmeo o usuário apontou que o curso pode ser menor
que 180° e que o **Centro pelos batentes** assumia 180° entre os batentes. Antes,
a vista escrevia `Batentes: não identificados` e a única entrada era a hipótese
digitada; o usuário pediu para identificar os batentes de fato.

**O que mudou.**
- `pendulum_bench/lqr.py`: `calibrate_stops()` não exige mais curso de 170–190°.
  Exige dois extremos distintos (≥5°), permanência de 1 s em cada um e devolve,
  além do zero e do curso, `stop_lower_mdeg` e `stop_upper_mdeg` no referencial
  do zero novo (±curso/2).
- `pendulum_bench/gui.py`: o texto da seção não fala mais em 180°; ao concluir, o
  status mostra o curso e os dois ângulos, e os batentes medidos são guardados no
  gêmeo com o zero e o sentido da medição.
- `pendulum_bench/twin_panel.py`: o gêmeo usa os batentes medidos quando o zero e
  o sentido aplicados são os mesmos da medição (`Batentes (medidos)`); sem eles,
  mantém a hipótese digitada. Simulação e comparação usam a mesma prioridade.
- `tests/test_lqr.py` e `tests/test_twin.py`: curso de 165° aceito e centrado,
  curso de 40° medido, captura parada rejeitada, prioridade e invalidação dos
  batentes medidos.

**Problemas encontrados e soluções.**
- A checagem de 170–190° era o único guarda contra percurso incompleto. Sem ela,
  a captura de um curso curto de verdade (ex.: 165°) era recusada; o guarda passou
  a ser a existência de dois extremos distintos com permanência. O operador
  continua responsável por tocar os dois batentes; o status repete isso.
- O zero medido só vale depois de **Aplicar**; os batentes guardados ficam
  inativos enquanto o zero/sentido ativo for outro, para não desenhar batente no
  referencial errado.
- A faixa de apoio da calibração automática do LQR continua em 80–100° (curso de
  160–200° em torno do zero). Com o curso atual de 170,33° (±85,17°) ela funciona;
  um curso menor que 160° exigirá rever essa faixa na mesma frente.

**Evidências.** `python -m unittest discover -s tests` no devcontainer (Xvfb
1920x1080): **538 testes OK**, incluindo os novos de curso curto e de prioridade
dos batentes medidos. Nada foi gravado na placa; nenhum comando serial foi enviado.

### 2.16 30/11/2026 — gêmeo estreito, status abaixo e gráficos na faixa livre

**Motivação.** Na aba da bancada o usuário marcou a faixa à direita do gêmeo e pediu
que os gráficos ocupassem aquela área. Depois pediu para levar o texto do status
para baixo do pêndulo, de modo que a coluna do gêmeo ficasse só com o desenho e os
gráficos ganhassem a largura restante.

**O que mudou.**
- `pendulum_bench/gui.py`: o resumo dos encoders saiu da coluna do gêmeo e virou
  uma faixa acima das duas colunas; `resize_layout()` desconta essa faixa e mede a
  largura útil de `monitor_content`. Ao vivo a coluna do gêmeo tem 320 px
  (`TWIN_COLUMN_WIDTH`); em Reprodução e Simulação passa a 510 px
  (`TWIN_COLUMN_WIDTH_OFFLINE`) para as faixas de campos caberem. A coluna dos
  gráficos começa 8 px depois do gêmeo e vai até a borda útil; cada gráfico fica
  30 px mais estreito que a coluna para o rótulo do último tick do eixo X não
  encostar na borda. O cache de layout inclui o modo do gêmeo, então trocar de
  modo recalcula a largura. No modo estreito (abaixo de 1100 px) a largura também
  vem do conteúdo da aba.
- `pendulum_bench/twin_panel.py`: o status fica abaixo do desenho, em uma caixa de
  largura cheia; o desenho de 280 px vale a partir de 300 px de coluna; o título
  "Gêmeo digital" some abaixo de 420 px para os três modos caberem. As faixas de
  Reprodução foram separadas em cinco linhas (registro; trial + abrir; reproduzir
  e avançar; velocidade e posição; horizonte + comparar) e o texto da simulação
  ganhou wrap próprio. O desenho reserva 212 px para cabeçalho, status e modelo.
- `tests/test_gui.py`: `test_plot_column_uses_the_free_band_next_to_the_twin`
  (coluna encostada na borda útil, folga do tick mantida, largura mínima do gráfico
  em 1366x700, 1280x800 e 1920x1080),
  `test_twin_offline_controls_fit_without_horizontal_scroll` e
  `test_twin_status_text_does_not_shift_layout`.

**Problemas encontrados e soluções.**
- Mover o status para baixo não bastava para estreitar a coluna: o resumo dos
  sensores (até 457 px com avisos longos) e as faixas de Reprodução (até 488 px)
  fixavam a largura. O resumo foi para a faixa superior; as faixas de offline
  ficam com 510 px e só aparecem nesses modos.
- O cabeçalho do gêmeo (título + três modos) mede 405 px e estourava a coluna de
  320 px; o título some abaixo de 420 px e restam os modos.
- Trocar de modo não recalculava a coluna porque o cache de `resize_layout` não
  incluía o modo; a largura ficava 320 px em Reprodução e os campos rolavam 182 px.
  O modo entrou na chave do cache.
- A faixa dos sensores acrescentou 2 px de rolagem vertical; a margem da altura das
  colunas passou de 12 para 14 px.
- A largura útil vem de `get_item_rect_size("monitor_content")`, que é zero antes do
  primeiro quadro; nesse caso a conta usa a largura da janela menos 18 px.

**Evidências.** Testes de GUI no devcontainer (Xvfb 1920x1080): **130 testes OK**,
incluindo `test_plot_column_uses_the_free_band_next_to_the_twin`,
`test_twin_offline_controls_fit_without_horizontal_scroll` e
`test_bancada_fits_1366x768_and_1280x800_without_scrolling` em 1366x700,
1366x768, 1280x800 e 1920x1080. `python -m scripts.verify_bench_workflows` com
telemetria sintética: `passed: true`; altura dos gráficos 221 px (1366x768),
187 (1366x700), 237 (1280x800) e 620 (1920x1080), sem rolagem horizontal nem
vertical; em 900x650 só a rolagem vertical documentada (82 px na coluna do gêmeo,
265 px na aba). Suíte completa: **538 testes OK**. Nada foi gravado na placa e
nenhum comando serial foi enviado.

### 2.17 30/11/2026 — controles dos gráficos na faixa de cima e gráficos maiores

**Motivação.** Na revisão da aba 1 o usuário apontou a sobra de espaços vazios: o
resumo dos encoders ocupava uma faixa inteira com 230 px de conteúdo, e a coluna dos
gráficos gastava duas faixas próprias (controles e seletores de curva) mais
"Escala e zoom" antes de desenhar. O pedido foi mover os botões existentes para uma
disposição melhor e aumentar a área útil dos gráficos, sem desfazer os ajustes da
sessão anterior.

**O que mudou.**
- `pendulum_bench/gui.py`, aba 1: **Pausar gráfico**, **Seguir tempo**, **Janela
  (s)**, **Limpar**, os seletores de curva e **Escala e zoom** saíram da coluna dos
  gráficos e foram para a faixa acima das colunas, na linha abaixo do resumo dos
  encoders. O aviso da bancada (`monitor_notice`) também subiu para essa faixa, ao
  lado do resumo. A coluna dos gráficos ficou só com os dois desenhos e passou a usar
  toda a altura da aba.
- `resize_layout()`: a altura das colunas vem da faixa medida (`monitor_strip`); os
  controles ficam em uma linha quando a aba tem ~1200 px ou mais e empilham em três
  linhas abaixo disso; o wrap do aviso acompanha a largura medida do resumo.
- `pendulum_bench/twin_panel.py`: a altura do desenho desconta a altura medida do
  aviso do gêmeo. Antes ela assumia uma linha; com "Telemetria antiga: ..." em duas
  linhas a coluna do gêmeo ganhava 3 px de rolagem vertical em 1366x700 e 1280x800.
- Altura de cada gráfico, antes → depois: 194 → 236 px (1366x714, a janela do
  operador), 221 → 263 (1366x768), 187 → 229 (1366x700), 237 → 279 (1280x800),
  620 → 620 (1920x1080, no limite) e 130 → 130 (900x650, no mínimo). A rolagem da aba
  em 900x650 caiu de 278 para 221 px.

**Problemas encontrados e soluções.**
- A primeira versão punha o resumo dos encoders e os controles lado a lado; com avisos
  longos de sensor (ímã e I2C) a linha passava de 1500 px e a aba ganhava 316 px de
  rolagem horizontal, pego por `test_long_sensor_warnings_wrap_inside_the_twin_column`.
  O resumo voltou a ocupar a largura da faixa, com os controles na linha de baixo.
- A tabela usada para alinhar as colunas da faixa não expõe `rect_size` no Dear PyGui
  2.3.1, e `get_item_rect_size` falhava com `KeyError` antes do primeiro quadro. A
  medida passou a ser feita no grupo externo com `get_item_state(...).get("rect_size")`
  e entrou na chave do cache do layout.
- A margem inferior da aba caiu de 14 para 4 px (o espaçamento entre a faixa e as
  colunas): com 10 px ainda sobrava 3 px de rolagem na coluna do gêmeo em 1280x800,
  antes da correção do aviso.

**Evidências.** Testes de GUI no devcontainer (Xvfb 1920x1080): **130 testes OK**.
`python -m scripts.verify_bench_workflows` nos cinco tamanhos com telemetria
sintética: `passed: true`, sem rolagem horizontal e sem texto vazando; alturas
acima; em 900x650 só a rolagem vertical documentada (221 px na aba, 82 px na coluna
do gêmeo). Captura da aba em `.cache/lead/bench_final.png`. Suíte completa:
**546 testes OK** (ver a linha "Suíte de 30/11" na seção 5). Nada foi gravado na placa
e nenhum comando serial foi enviado.

### 2.18 30/11/2026 — alinhamento estático do ADC da haste com o I2C

**Motivação.** Com a haste parada, o gráfico mostrou a leitura analógica cerca de
1,4° acima da referência I2C (ADC ~1,535 rad contra 1,511 rad), além do atraso que
aparece em movimento. O desvio é maior que o resíduo que a varredura de 180°
admite (0,29° RMS), então a tabela em uso não correspondia ao sensor naquela pose.
O usuário pediu a rotina que reduz esse desvio e, se ela não existisse, que fosse
criada na aba de configuração e calibração.

**O que mudou.**
- `pendulum_bench/calibration.py`: classe `AngleAlignment`. Coleta com a haste
  parada usando o ângulo anterior ao filtro (`raw_angle_rad`) e a referência I2C,
  mede o desvio médio circular e desloca `pendulum_min_mv` e `pendulum_max_mv`
  pela mesma tensão: `deslocamento_mv = direção × desvio × amplitude / 2π`. É um
  ajuste rígido — amplitude, as 31 correções e o zero continuam iguais. Recusa
  pose que se move (deriva acima de 0,25° entre quartos da janela) ou que oscila
  demais (dispersão acima de 1,5°), desvio acima de 3° e coleta com menos de 100
  amostras em 2 s.
- `pendulum_bench/gui.py`: botão **Alinhar ao I2C e salvar**
  (`pendulum_align_i2c`) na coluna da haste, abaixo do refinamento local. O status
  mostra o desvio médio durante a coleta e o resultado informa o desvio e os
  extremos antes e depois. A rotina usa o mesmo caminho `SET` → `SAVE` das outras
  calibrações, entra em `ROUTINE_BUTTONS` e tem mensagem própria de tempo esgotado.
- `tests/serial_fixtures.py`: `static_samples`, pose parada com desvio, ruído e
  deriva.
- `tests/test_calibration.py`: `AlignmentTests`, com o desvio rígido conferido pela
  interpolação do firmware sobre a tabela nova, zero e sentido preservados e as
  recusas (movimento, ruído, desvio grande, amostras insuficientes).
- `tests/test_gui.py`: fluxo do botão até o `SAVE`, pose em movimento e as recusas
  por leitura I2C e motor energizado.

**Problemas encontrados e soluções.**
- Deslocar os extremos resolve o desvio rígido sem refazer a curva: 1,4° em
  2640 mV de amplitude custam 10 mV. Desvio que só aparece perto da vertical é erro
  local e continua sendo caso do **Refinar perto do centro e salvar**; acima de 3°
  o botão recusa e manda refazer a curva.
- Comparar a leitura filtrada com o I2C misturaria o atraso do filtro na média; a
  coleta usa o ângulo anterior ao filtro.
- Mínimo e máximo entram na assinatura do equilíbrio adaptativo
  (`Controller::balance_sensor_signature`), então a referência adaptativa antiga
  deixa de ser aceita, como em qualquer recalibração do ADC; é o mesmo efeito da
  varredura.
- O zero não precisa acompanhar: o centro pelos batentes usa a referência I2C
  (`finish_center_calibration` passa `pendulum_i2c_angle_rad` para
  `calibrate_stops`), então alinhar o ADC o leva ao referencial que o zero já usava.

**Evidências.** Suíte completa no devcontainer (Xvfb 1920x1080): **547 testes OK**
em 186 s, incluindo os nove novos (sete de calibração e dois de GUI).
`python -m scripts.verify_bench_workflows --output-dir /tmp/wf`: `passed: true`,
sem rolagem horizontal e sem texto vazando em 1920x1080, 1366x768, 1366x700,
1280x800 e 900x650. Nada foi enviado à placa nem gravado na NVS: a aplicação na
bancada continua pendente até o botão ser usado.

### 2.19 01/12/2026 — interface e refatoração da bancada com a skill Unslop

**Motivação.** O usuário pediu a instalação e aplicação da
[Unslop, de Damir Sokolovsky](https://github.com/heydamir/unslop), ao projeto.
A inspeção no Xvfb mostrou que o gêmeo ocupava toda a largura em 900x650 e
empurrava os gráficos para baixo. Em 1920x1080, os gráficos tinham a mesma área
e deixavam uma faixa vazia abaixo. O usuário também pediu código mais legível
com preservação do comportamento e do desempenho.

**O que mudou.** `pendulum_bench/bench_theme.py` concentra paleta, fontes e
estilos da interface. `gui.py` separa a montagem do cabeçalho do layout da
Bancada. O gráfico da haste recebe mais área, a curva filtrada ganha destaque
e o gêmeo permanece ao lado dos gráficos em 900x650 no modo Ao vivo.
`twin_panel.py` ajusta a área do desenho aos avisos. `twin_view.py` apresenta
as cinco grandezas alinhadas em fonte monoespaçada e mantém o ponteiro da roda
como indicação da posição relativa. Os rótulos e os testes acompanham o layout.

`BenchWindow.update()` passou a mostrar a sequência de um quadro. Métodos
dedicados apresentam conexão, reinício, confirmações, eventos e amostras.
O processamento de estados percorre os campos em ordem e aplica só os novos.
O quadro da ponte continua precedendo o de movimento do mesmo lote. O filtro
por geração de ajustes e a cadência de atualização dos gráficos foram mantidos.

Cinco testes de layout ao vivo foram reunidos em uma matriz de cinco resoluções.
Também foram consolidados os cenários de pausa e recepção, reinício e limpeza
de estado, diagnósticos, confirmação `GET` e `STATUS` e sinais de torque.
Os casos de timestamps agora acompanham as classes de telemetria ao vivo,
reprodução e comparação. Os testes estão em `tests/test_gui.py`,
`tests/test_plot_data.py`, `tests/test_session.py` e `tests/test_twin.py`.

**Problemas encontrados e soluções.** A primeira medida da reserva vertical
deixava até 10 px de rolagem dentro do gêmeo. A reserva foi ajustada para
192 px mais a altura de `twin_notice` e o layout passou a reagir à mudança
de altura do aviso. A suíte detectou mudança na cor do alerta de ímã fraco.
O alerta voltou ao âmbar anterior, e a série I2C manteve o verde. Ver 3.25 e 3.26.

**Evidências.** A suíte anterior à consolidação passou com 547 testes. A suíte
consolidada passou com 534 testes em 305 s. O Ruff passou e
`verify_bench_workflows` passou nas cinco resoluções com placa sintética.
Em quatro rodadas de 1.000 quadros a 200 Hz no Devcontainer com Xvfb,
a versão original e a final receberam todos os quadros, sem descartes. A
mediana do tempo de atualização e desenho por quadro foi de 54,63 para 55,98 ms.
A mediana do p95 de quadro foi de 69,45 para 68,87 ms. O p95 de idade da amostra
na tela ficou em 72,97 e 73,05 ms. As medições estão em
`.cache/unslop-benchmark/results-idle.json` e as capturas, em `.cache/unslop-after/`.

### 2.20 01/12/2026 — refatoração do firmware com a skill Unslop

**Motivação.** O usuário estendeu a revisão da bancada ao código em `src`, com
foco em leitura e preservação do comportamento e do desempenho.

**O que mudou.** Em `src/main.cpp`, a aquisição compartilha a publicação da
amostra após a leitura. Os dois prazos e as duas leituras do relógio continuam
explícitos. Na task da bancada, a leitura em bloco da UART fica separada do
tratamento dos comandos. Estados nomeiam os relatórios periódicos e de controle.
Os dois caminhos de gravação da referência de equilíbrio publicam o resultado
com a mesma ordem de acesso atômico. Em `src/motor/MotorDriver.*`, as fases da
identificação têm nomes e conservam os valores numéricos da telemetria.

**Problemas encontrados e soluções.** A primeira extração da rotina de
aquisição aumentava a função compilada em 48 bytes. A versão final compartilha
só a leitura e a publicação da amostra, deixando as checagens de prazo no laço.
O código Xtensa da task de aquisição caiu de 1.879 para 1.875 bytes, com a mesma
reserva de pilha. A comparação de objetos confirmou os mesmos bytes e relocações
nas seções IRAM do driver do motor.

**Evidências.** `pio run -e esp32dev`, `pio check -e esp32dev` e a suíte de 534
testes passaram no Devcontainer. O clang-tidy manteve os três avisos anteriores
em `src/motor`.
O total de RAM foi de 17.856 bytes nas duas versões e a flash aumentou 104 bytes
(308.579 para 308.683). A simulação da UART produziu saídas idênticas antes e
depois, byte a byte, com heartbeat, GET, pedido pendente, parada e transmissão
parcial. A comparação usou o ESP-IDF configurado e não mediu tempos na placa.

**Revisão de estilo em 01/12/2026.** O usuário pediu firmware sem lambdas e sem
cadeias longas de decisões, além de adaptar o `AGENTS.md` e documentar as
funções C++ com Doxygen. Foram removidas nove lambdas da aquisição, da UART,
da drenagem do ADC, da validação de ajustes e da assinatura de equilíbrio.
O despacho da tarefa de controle e a sequência de relatórios da UART passaram
a usar `switch`. Cada caso mantém a ordem dos comandos, das proteções e dos
quadros. Os testes seriais passaram a compartilhar a extração da tarefa real.
Os headers ficaram com comentários curtos, e as funções dos sete `.cpp`
receberam blocos Doxygen seguindo o exemplo do usuário.

O build, `pio check`, Ruff e os 37 testes focados passaram no Devcontainer.
O novo deslocamento do buffer do ADC eliminou um aviso do clang-tidy. Restaram
dois avisos de conversão em `lround` que já existiam. A comparação simulada da
UART foi idêntica byte a byte, inclusive com limite de 32 bytes por escrita.
A drenagem continua em IRAM e o caminho normal continua sem espera. Comparada
à revisão anterior, a RAM segue em 17.856 bytes e a flash passou de 308.683
para 308.715 bytes. A temporização na placa segue sem medição.

A primeira execução da suíte completa (210,954 s) encontrou uma falha de
ordenação no teste da fila da ponte da bancada: `[0, 2]` em vez de `[0, 1]`.
O teste passou isolado. A repetição da suíte passou com **534 testes em
211,391 s** (`.cache/firmware-style/after/tests-repeat.log`). Ver 3.27.

A revisão de encerramento removeu um bloco Doxygen duplicado em
`src/control/Controller.cpp`, requebrou seis linhas acima de 100 colunas e
explicitou no `AGENTS.md` que os headers não levam blocos Doxygen.
O build refeito manteve a RAM em 17.856 bytes e a flash em 308.715 bytes; o
`pio check` refeito passou com os mesmos dois avisos de `lround`; os testes
focados de UART, persistência e serviços do firmware passaram
(`.cache/firmware-style/after/build-closing.log`, `check-closing.log` e
`tests-focused-closing.log`).

**Organização das classes em 01/12/2026.** O usuário pediu para agrupar métodos
e membros por afinidade, remover o que não é usado ou é redundante e comentar o
que permanece. `MotorDriver.h` passou a separar ciclo de vida, operação,
ensaios, consulta e diagnóstico; o getter de torque saiu do header para o
`.cpp`. Removi `get_mode()` (redundante com `get_motion_command().mode`) e o
flag `RateWindow::initialized`, que só era escrito. `Controller`,
`AS5600_driver`, `LowPassFilter`, `NVSManager` e `SerialCommandParser`
receberam a mesma separação por grupos e comentários curtos, sem blocos Doxygen
nos headers. Com o getter no `.cpp`, os sete arquivos somam 123 funções
documentadas. O comportamento, o protocolo e a persistência não mudaram.

**Evidências.** `pio run -e esp32dev` e `pio check -e esp32dev` passaram; a
suíte completa passou com **534 testes em 179,320 s**
(`.cache/firmware-style/after/tests-classes.log`). A RAM caiu de 17.856 para
17.840 bytes e a flash passou de 308.715 para 308.747 bytes; os dois avisos de
`lround` em `src/motor` são os mesmos. Nada foi enviado à placa.

**Remoção dos campos `version` em 01/12/2026.** O usuário considerou
desnecessários os campos `version` de `BalanceCalibration` e `MotorAlignment`,
porque não há retrocompatibilidade a manter. Os dois registros passaram a usar
`valid` (`uint32_t`, 1 quando o registro foi validado), com o mesmo tamanho e
layout; as verificações, gravações e testes acompanharam o novo nome. O
`VERSION` do protocolo serial também foi removido na mesma frente (ver 2.22).
O comportamento de validade foi preservado e os `static_assert`
continuam em 12 e 24 bytes. A compatibilidade com blobs antigos não é objetivo.

**Evidências.** `pio run -e esp32dev` e `pio check -e esp32dev` passaram; a
suíte completa passou com **534 testes em 176,462 s**
(`.cache/firmware-style/after/tests-valid.log`). A RAM ficou em 17.840 bytes e
a flash em 308.711 bytes; os dois avisos de `lround` são os mesmos. Nada foi
enviado à placa.

### 2.21 01/12/2026 — fundo explícito nos SVGs da arquitetura

**Motivação.** O usuário relatou que o texto dos diagramas de arquitetura não
aparece no tema escuro. O PlantUML 1.2020.02 pinta fundo só no PNG: o SVG saía
transparente, com os textos em `fill="#000000"`, e herdava o fundo escuro do
visualizador.

**O que mudou.** `scripts/render_architecture.py` passou a inserir
`<rect id="svg_background" width=… height=… fill="#FFFFFF"/>` logo depois da
abertura do `<svg>`, com as dimensões do `viewBox`. O retângulo é o primeiro
elemento pintado, cobre a tela inteira e fica atrás do diagrama. A regravação do
arquivo também normaliza o CRLF que o PlantUML deixa nos comentários com o fonte.
`tests/test_render_architecture.py` cobre a ordem do fundo, as dimensões, as
cores, a idempotência e a normalização. Os dois SVGs de
`docs/architecture/rendered/` foram gerados de novo, e
`docs/architecture/README.md` registra que o fundo vem do script.

**Problemas encontrados e soluções.** Testei antes `skinparam backgroundColor`
com cor não branca: nesta versão do PlantUML a cor só aparece no comentário com o
fonte, sem retângulo de fundo. Uma regra de tema escuro no CSS do SVG também
não serve, porque os textos dentro das caixas claras precisam continuar escuros;
o fundo opaco preserva o esquema do PlantUML e vale em qualquer visualizador.

**Evidências.** `python3 scripts/render_architecture.py --check` e a geração
passaram no Devcontainer, e os SVGs resultantes passam por `ET.parse`.
`ruff check` passou e os quatro testes novos passaram. A comparação rasterizada
com fundo `#0f172a` (em `.cache/architecture-dark/before-dark.png` e
`after-dark.png`) mostrou setas e rótulos externos desaparecendo antes da
correção e o diagrama inteiro legível depois dela.

### 2.22 01/12/2026 — protocolo sem versão, classes do motor e calibração no firmware

**Motivação.** O usuário aprovou a separação de responsabilidades do motor,
removeu o versionamento do protocolo serial e pediu que a calibração do encoder
saísse da bancada: o firmware deve coletar, calcular e aplicar; a GUI só inicia,
acompanha e autoriza a gravação. Também pediu para eliminar a simulação e o
`PlantModel`, que nunca usou.

**O que mudou.**
- **Protocolo sem versão.** Saíram `PROTOCOL_VERSION` do Bitproto e o byte de
  versão do quadro. O transporte ficou `PB + tipo + mensagem + CRC16`;
  `frame_message`/`unframe_message` e o decodificador Python foram ajustados,
  assim como os offsets do parser de comandos. Não há `v11` nem teste de versão
  antiga; firmware e bancada precisam ser atualizados juntos.
- **Controlador do pêndulo.** `Controller` foi renomeado para `LqrController`,
  com arquivos, CMake, testes, PlantUML e documentação acompanhando. O FOC não
  ficou dentro dele.
- **Motor dividido.** `MotorDriver` ficou só com hardware (GPIO, LEDC, ADC
  contínuo, calibração ADC, offsets, correntes, tensão/PWM, EN e diagnóstico de
  ponte). `FocController` faz Clarke/Park, PI d/q, feedforward, rampa e limite
  de tensão; `MotionController` faz os modos manuais; `MotorCalibration` faz
  alinhamento, R/L, KV, spin e teste; `MotorAxis` coordena os quatro e mantém a
  API pública usada por `main.cpp` e pelos testes.
- **Calibração do encoder no firmware.** `EncoderCurveCalibration`,
  `EncoderOffsetCalibration` e `EncoderCalibrationService` coletam as
  `AngleSample` na aquisição, calculam fora do caminho crítico, aplicam os
  campos de calibração e só gravam se o comando trouxer `save=true`. O motor é
  girado pelo `MotorAxis` dentro do próprio serviço. `MSG_CALIBRATION` publica
  estado, progresso, cobertura, amostras e erro; a GUI não acumula nem calcula.
- **Simulação removida.** `PlantModel`, `TwinSimulation`, `simulate()`,
  comparação de trajetórias e o modo Simulação da GUI saíram. `TwinLive` e
  `TwinReplay` continuam, com sentido derivado dos ajustes; as matrizes A/B do
  LQR são calculadas em `lqr.py`; `ActuatorModel` permanece para o torque do
  gêmeo ao vivo.

**Problemas encontrados e soluções.** A primeira integração do serviço de
calibração não entrou no `CMakeLists` e o link ficou sem os símbolos; incluí o
`.cpp` e o harness de UART ganhou as filas de comando/status. O clang-tidy
apontou um parâmetro com nome diferente entre declaração e definição, corrigido.
O array fixo de 360 setores para o refinamento central elevou a RAM em ~11,6 KB;
é estático, sem alocação no caminho de aquisição. Nada foi gravado na placa.

**Evidências.** `pio run -e esp32dev` SUCCESS, `pio check -e esp32dev`
PASSED sem avisos, `python3 -m compileall` e Ruff OK, suíte completa com
**488 testes OK em 141,176 s** (`.cache/encoder-calibration/unittest-discovery.log`).
RAM: 29.456 bytes; flash: 337.087 bytes. `render_architecture.py --check`
passou, os SVGs foram regerados e `verify_bench_workflows` passou nas cinco
resoluções com placa sintética. Nada foi enviado à placa; a validação física dos
prazos do motor e da calibração na bancada continua pendente.

### 2.23 02/12/2026 — leitura do estimador de velocidade do LQR

**Motivação.** O usuário apontou `LqrController::estimate_speed()` como grande e
difícil de ler. A função misturava aceitação de amostra, manutenção da janela
circular, poda por tempo, regressão linear e filtro passa-baixas no mesmo bloco.

**O que mudou.** `estimate_speed()` ficou só com a orquestração: amostra
repetida, primeira amostra, validação do intervalo, chamada da janela, regressão
e filtro. Foram extraídas quatro funções privadas em `LqrController`:
`start_rate_window()`, `append_rate_sample()`, `trim_rate_window()` e
`fit_rate_window()`, todas com `IRAM_ATTR`, Doxygen em português e a mesma
ordem de operações e aritmética. Não houve mudança de protocolo, NVS, ajustes ou
comportamento do controle.

**Problemas encontrados e soluções.** Nenhum problema funcional. A primeira
tentativa de rodar a suíte completa foi interrompida pelo limite de 120 s da
ferramenta, não por falha de teste; a execução foi repetida em segundo plano e
concluída. O `clang-format` do container foi aplicado aos dois arquivos.

**Evidências.** `pio run -e esp32dev` SUCCESS; RAM 29.456 bytes e flash 337.083
bytes. `pio check -e esp32dev` PASSED em clangtidy e cppcheck, sem defeitos. O
teste nativo `test_controller` passou e a suíte completa terminou com **488
testes OK em 171,171 s** (`.cache/lqr-estimate-speed/unittest.log`). Nada foi
gravado na placa; a validação física continua pendente.

### 2.24 02/12/2026 — eliminação de ifs aninhados com bloco único

**Motivação.** O usuário apontou um `if` externo cujo bloco continha apenas outro
`if` em `EncoderCurveCalibration::calculate()` e pediu que o padrão não existisse
no código. A sugestão inicial era acrescentar `motor` à condição externa.

**O que mudou.** O padrão foi varrido no firmware e cinco ocorrências foram
achatadas: a do cálculo da curva, a contagem de direção em
`EncoderCurveCalibration::add()`, o ramo `deferred_config` do AS5600, o início
e cancelamento da calibração e o encaminhamento das respostas em `main.cpp`.
O `AGENTS.md` ganhou a regra: não aninhar `if` cujo bloco externo contém apenas
outro `if`; combinar com `&&`, usar `else if` ou cláusula de guarda.

**Problemas encontrados e soluções.** No trecho da curva, acrescentar `motor` à
condição externa não é equivalente: o `else` interpola e `upper` pode ser 0 ou
`count`; com a condição interna falsa, o fluxo cairia no `else` e acessaria
`points[upper - 1]` fora do intervalo. A correção foi inverter as condições:
interpolar quando `upper > 0 && upper < count` e extrapolar no
`else if (motor)`. Nos demais casos, a inversão para `else if` ou a cláusula de
guarda preservou a ordem dos efeitos.

**Evidências.** `pio run -e esp32dev` SUCCESS; RAM 29.456 bytes e flash 337.083
bytes. `pio check -e esp32dev` PASSED em clangtidy e cppcheck. Os testes
`test_encoder_calibration` e `test_firmware_services` passaram, e a suíte
completa terminou com **488 testes OK em 359,001 s**
(`.cache/flatten-nested-if/unittest.log`). A varredura final encontrou zero
ocorrências do padrão. Nada foi gravado na placa.

### 2.25 02/12/2026 — validação explícita de enums e índices

**Motivação.** A auditoria anterior apontou comparações de faixa sobre enums,
um índice de `ReadMode` e um ramo implícito de `MotionController` que tratava
qualquer modo desconhecido como velocidade. O usuário pediu para aplicar as
correções.

**O que mudou.**
- `is_active_motor_mode()` em `motor_command.h` lista TORQUE, VELOCITY e
  POSITION; `valid_motor_command()` usa o predicado em vez de
  `mode >= TORQUE && mode <= POSITION`.
- `is_wire_action()` em `serial_commands.h` lista as ações públicas aceitas
  pela UART; o parser rejeita STATUS, SAVE_BALANCE e valores fora da lista.
- `is_alignment_stage()` e `is_rl_measurement_stage()` em
  `MotorCalibration.h` substituem as faixas de `CalibrationStage`.
- `balance_calibration_slot()` em `balance_calibration.h` converte
  `ReadMode` no índice 0/1; `main.cpp` deixou de usar
  `static_cast<unsigned>`.
- `MotionController::update()` usa `switch` explícito: TORQUE, VELOCITY,
  POSITION e DISABLED; modo desconhecido retorna antes de atualizar o estado.
- Testes em `test_motor_driver.cpp` e `test_serial_commands.cpp` cobrem os
  predicados, `valid_motor_command`, o parser e a rejeição de modo inválido.

**Problemas encontrados e soluções.** O teste de modo desconhecido mostrou que
o `torque_nm` era escrito antes da rejeição; a checagem
`is_active_motor_mode()` passou para o início de `update()`, antes de atualizar
posição e velocidade. O clang-tidy apontou `bugprone-branch-clone` nos
`switch` com vários `case` vazios; os predicados de modo e ação viraram
disjunções explícitas de `==`. O `readability-redundant-declaration` também
marcou o `static_assert` de layout no header; ele foi movido para dentro de
`balance_calibration_slot()`, onde continua verificando tamanho e índices em
tempo de compilação.

**Evidências.** `pio run -e esp32dev` SUCCESS; RAM 29.456 bytes e flash 337.163
bytes. `pio check -e esp32dev` PASSED em clangtidy e cppcheck, sem avisos. Os
testes afetados passaram (31 testes em 96,394 s) e a suíte completa terminou
com **488 testes OK em 342,415 s** (`.cache/enum-explicit/unittest.log`). Nada
foi gravado na placa.

### 2.26 02/12/2026 — tabela única de limites dos ajustes

**Motivação.** As listas `minimum` e `maximum` de `valid_settings()` eram
paralelas, sem nomes de campo; a mesma ordem aparecia no firmware, no painel e
no protocolo. O usuário pediu uma tabela única e um teste de coerência.

**O que mudou.** `SettingLimit` e `limits[48]` em `bench_settings.h`
substituem os dois arrays; cada linha é `{mínimo, máximo}` com o nome do campo.
O laço de `valid_settings()` consulta `limits[index].minimum/.maximum`. O teste
`tests/test_setting_limits.py` lê a tabela C++ e compara nomes, ordem e valores
com `WIRE_SETTINGS_FIELDS`/`SETTING_LIMITS` do painel. Protocolo, NVS e
comportamento de validação não mudaram.

**Problemas encontrados e soluções.** Nenhum funcional. A tabela ficou no mesmo
arquivo e com a mesma ordem de `settings_values()`; o teste falha se um campo,
limite ou comentário sair de sincronia.

**Evidências.** `pio run -e esp32dev` SUCCESS; RAM 29.456 bytes e flash 335.951
bytes. `pio check -e esp32dev` PASSED em clangtidy e cppcheck, sem defeitos.
O teste novo passou e a suíte completa terminou com **489 testes OK em
317,148 s** (`.cache/setting-limit-table/unittest.log`). Nada foi gravado na
placa.

### 2.27 02/12/2026 — comentários de função em um único bloco Doxygen

**Motivação.** O usuário apontou um `//` imediatamente antes do bloco Doxygen
em `butterworth_damping()`. Eram duas documentações para a mesma função: o
`//` explicava a fórmula e o bloco documentava a API.

**O que mudou.** A fórmula foi para `@details` do bloco Doxygen; o `//`
redundante saiu. A mesma varredura encontrou `wire_milli()` e `wire_wide()` em
`main.cpp`; no primeiro o `//` só repetia o `@brief`, no segundo a justificativa
dos 32 bits foi para `@details`. Nenhuma função, assinatura ou comportamento
mudou.

**Problemas encontrados e soluções.** Nenhum funcional. A varredura final não
encontrou mais nenhum `//` imediatamente seguido de `/**` no firmware.

**Evidências.** `pio run -e esp32dev` SUCCESS; RAM 29.456 bytes e flash 335.951
bytes. `pio check -e esp32dev` PASSED em clangtidy e cppcheck, sem defeitos.
A suíte completa terminou com **489 testes OK em 314,073 s**
(`.cache/comment-format/unittest.log`). Nada foi gravado na placa.

### 2.28 02/12/2026 — remoção de comentários sobre versões anteriores

**Motivação.** O usuário apontou comentários que explicavam o que o código
antigo fazia (`disable()` anterior, API pública do antigo `MotorDriver`) e pediu
para removê-los de toda a base.

**O que mudou.** Os comentários foram reescritos no presente ou removidos em
`FocController`, `MotorAxis`, `LqrController`, `fast_sincos`, `angle_math`,
`pendulum_bench/session.py`, `pendulum_bench/lqr.py`,
`pendulum_bench/recording.py` e nos testes de GUI, sessão, gravação e ângulo.
A varredura por `antes era`, `como antes`, `não há mais`, `API pública do
antigo`, `foi substituída`, `teste antigo`, `registro antigo`, `chave antiga` e
`CSV antigo` não encontrou mais ocorrências no código. Permanecem apenas usos de
“antigo/antiga” para amostra velha, imagem de saída anterior ou estado anterior,
que não descrevem versões do código.

**Problemas encontrados e soluções.** Nenhum funcional. As substituições
preservaram a explicação útil em tempo presente; nenhuma assinatura ou
comportamento mudou.

**Evidências.** `pio run -e esp32dev` SUCCESS; RAM 29.456 bytes e flash 335.951
bytes. `pio check -e esp32dev` PASSED em clangtidy e cppcheck, sem defeitos.
Ruff e `clang-format --dry-run --Werror` passaram. A suíte completa terminou
com **489 testes OK em 316,266 s** (`.cache/comment-history/unittest.log`).
Nada foi gravado na placa.

### 2.29 02/12/2026 — leitura do ensaio de indutância

**Motivação.** `MotorCalibration::update_inductance()` tinha ~160 linhas e
misturava seleção de fase, leitura de baseline, pulso de PWM, espera do
hardware, validação de tempo, acumulação e fechamento do eixo.

**O que mudou.** A função ficou só com a orquestração e a acumulação do pulso.
Foram extraídas seis funções privadas: `select_inductance_channel()`,
`read_inductance_baseline()`, `wait_voltage_loaded()`,
`measure_inductance_pulse()`, `process_inductance_batch()` e
`finish_inductance_axis()`. A ordem dos acessos ao driver, os delays, os
códigos de erro, os faults e a aritmética de média/validação foram preservados.

**Problemas encontrados e soluções.** O cppcheck apontou dois avisos de estilo:
o escopo de `pulse` em `finish_inductance_axis()` e o parâmetro `driver` de
`wait_voltage_loaded()` que podia ser `const`. Ambos foram corrigidos.

**Evidências.** `pio run -e esp32dev` SUCCESS; RAM 29.456 bytes e flash 336.139
bytes. `pio check -e esp32dev` PASSED em clangtidy e cppcheck, sem defeitos.
Os testes do motor passaram e a suíte completa terminou com **489 testes OK em
335,048 s** (`.cache/inductance-refactor/unittest.log`). Nada foi gravado na
placa.

### 2.30 02/12/2026 — remoção de includes não usados

**Motivação.** O IDE apontou `serial_commands.h` incluído sem uso direto em
`serial_protocol.h`; o usuário pediu para remover todos os includes não usados.

**O que mudou.** `serial_protocol.h` deixou de incluir `serial_commands.h` e
passou a incluir diretamente `config/bench_settings.h`,
`encoders/encoder_calibration.h` e `serial_framing.h`. `MotorDriver.h` trocou
`config/motor_command.h` por `config/bench_settings.h`. `main.cpp` e
`tests/test_serial_commands.cpp` passaram a incluir `serial_commands.h`
diretamente, porque usam `SettingsAction`/`SettingsCommand`. Os headers gerados
por `test_bench_link.py` e `test_balance_persistence.py` receberam o mesmo
include. O `<initializer_list>` do teste de ângulo foi mantido: o compilador
confirma que os `for` com lista entre chaves o exigem.

**Problemas encontrados e soluções.** A primeira suíte falhou porque os
harnesses Python dependiam do include transitivo de `serial_commands.h` para
`SettingsAction`; os headers gerados foram corrigidos. `main.cpp` também usa
`ESP_ERR_NVS_NOT_FOUND`, então `<nvs.h>` permaneceu.

**Evidências.** `pio run -e esp32dev` SUCCESS; RAM 29.456 bytes e flash 336.139
bytes. `pio check -e esp32dev` PASSED em clangtidy e cppcheck, sem defeitos.
A suíte completa terminou com **489 testes OK em 306,711 s**
(`.cache/include-cleanup/unittest2.log`). Nada foi gravado na placa.

### 2.31 02/12/2026 — chaves NVS sem sufixo de versão

**Motivação.** O usuário pediu para remover o versionamento dos nomes das
variáveis/chaves (`settings_v11`, `motor_align_v1`, `balance_adc_v1`,
`balance_i2c_v1`).

**O que mudou.** As chaves passaram a ser `settings`, `motor_align`,
`balance_adc` e `balance_i2c`; `committed_v11` virou `committed`. Testes,
harness, comentário do Bitproto, documento de arquitetura e seções atuais do
manual foram atualizados.

**Atenção.** Registros já gravados com os nomes antigos não são lidos; a placa
volta aos ajustes iniciais e perde alinhamento/referência até novo `SET`/
`SAVE` e nova calibração. Não há migração automática. A responsabilidade de
compatibilidade passa a ser do conteúdo do blob, não do nome; o
`static_assert` de tamanho e `valid_settings()` continuam.

**Evidências.** `pio run -e esp32dev` SUCCESS; RAM 29.456 bytes e flash 336.123
bytes. `pio check -e esp32dev` PASSED em clangtidy e cppcheck, sem defeitos.
Os testes de NVS/link passaram (4 testes em 54,937 s) e a suíte completa
terminou com **489 testes OK em 303,108 s**
(`.cache/key-versioning/unittest.log`). Nada foi gravado na placa.

### 2.32 02/12/2026 — tasks do main divididas em etapas

**Motivação.** O usuário apontou as três tasks de `src/main.cpp` como
gigantescas e pediu uma refatoração KISS, sem mudar o comportamento.

**O que mudou.**
- **Aquisição** (178 → 21 linhas): `AcquisitionState` guarda ajustes, amostras,
  prazos e contadores; `receive_settings_command()`, `receive_calibration_command()`,
  `receive_calibration_result()`, `read_due_encoders()`, `service_encoders()`,
  `update_calibration()`, `publish_pending_reply()`, `publish_telemetry()` e
  `wait_for_next_acquisition()` executam cada etapa.
- **Controle** (447 → 63 linhas): `ControlTaskState` reúne o controlador, o eixo,
  a referência de equilíbrio e os diagnósticos. Os auxiliares cobrem gravação da
  referência, parada, resposta da aquisição, comandos, heartbeat, FOC, rajada,
  telemetria e contagem de períodos perdidos.
- **Serial** (280 → 25 linhas): `BenchLinkState` e os auxiliares `transmit_pending()`,
  `handle_settings_reply()`, `handle_serial_command()`, `publish_calibration_frame()`,
  `publish_burst_frame()`, `publish_periodic_status()` e `publish_control_report()`.

A ordem das filas, timers, delays, heartbeat e gravações foi preservada. O bloco
de decisão da referência de equilíbrio ficou no local para manter o teste de
persistência; o teste passou a usar um `BalanceState` mínimo.

**Problemas encontrados e soluções.** O clang-tidy apontou
`bugprone-branch-clone` no encaminhamento de comandos, resolvido com uma
atribuição única de status. O cppcheck pediu escopo menor e referências
`const` nos aliases do bloco de equilíbrio; os aliases mutáveis foram trocados
por campos de `state` e os demais viraram referências constantes.

**Evidências.** `pio run -e esp32dev` SUCCESS; RAM 29.456 bytes e flash 333.959
bytes. `pio check -e esp32dev` PASSED em clangtidy e cppcheck, sem defeitos.
A suíte completa terminou com **489 testes OK em 212,780 s**
(`.cache/tasks-refactor/unittest.log`). Nada foi gravado na placa.

### 2.33 02/12/2026 — levantamento de candidatos com a skill refactor-embedded

**Motivação.** O comando `/refactor-embedded` chegou sem alvo. Sem incremento
escolhido, a skill determina levantamento e parada, sem editar código.

**O que mudou.** Nenhum arquivo de firmware, bancada, protocolo ou ajuste foi
alterado. O levantamento consolidou mapa de responsabilidades, baseline e lista
ranqueada de candidatos. Evidência em `.cache/refactor-survey/baseline.md` e
`.cache/refactor-survey/hotspots/`.

**Problemas encontrados e soluções.** Nenhum problema funcional. O invólucro da
baseline tentou criar o diretório de log com o caminho do container no host e o
`tee` não gravou o arquivo; todos os comandos de verificação terminaram com
código 0 e a evidência foi consolidada no arquivo acima.

**Evidências.** `pio run -e esp32dev` SUCCESS (RAM 29.456 bytes, flash 333.959
bytes); `pio check -e esp32dev` PASSED sem defeitos; Ruff,
`render_architecture.py --check` e `test_firmware_services` OK; suíte completa
com **489 testes OK em 139,929 s**; `count_hotspots.py` apontou
`MotorCalibration::update` como maior custo estático (1.263 instruções, 3.465
bytes). Árvore com 99 entradas locais prévias, preservadas. Nada foi gravado na
placa; validação de tempo na placa continua pendente.

**Revisão de 03/12/2026.** A análise do sistema priorizou desacoplar a taxa da
rajada do tick do FOC (§3.32), compilar o módulo serial real nos testes (§3.30),
derivar o formato Python do mesmo Bitproto usado pelo C e retirar da janela as
regras de operação compartilhadas com a ponte do agente. São propostas. A
inspeção cobriu o fluxo das três tasks, o parser, a sessão e os testes de
interoperabilidade. No Devcontainer, um quadro sintético de rajada ocupou 26 B
para 18 B de dados. Os módulos `test_bench_link`, `test_balance_persistence`
e `test_serial_protocol` passaram com 27 testes em 32,401 s. Sem ensaio físico.

**Plano de execução de 03/12/2026.** A pedido do usuário, as quatro propostas
foram organizadas em um plano para os agentes (consolidado em §2.53).
A rajada e o enlace serial compartilham `src/main.cpp`, por isso a extração do
enlace sucede a alteração da captura. Os codecs e a bancada podem avançar em
paralelo. A conferência documental no Devcontainer verificou as seis etapas,
os destinos dos quatro links, 13 caminhos de referência e cinco resoluções da GUI.

### 2.34 02/12/2026 — parser de comandos dividido por ação

**Motivação.** Frente de refatoração em sequência pedida pelo usuário.
`SerialCommandParser::feed()` tinha 89 linhas e misturava acumulação COBS,
validação de tamanho/ação e três decodificações Bitproto.

**O que mudou.** `feed()` ficou com acumulação, validação e despacho por
`switch`. Três auxiliares privados (`decode_motor_command`,
`decode_calibration_command`, `decode_settings_command`) e
`expected_command_size()` concentram cada decodificação e o tamanho exigido.
Destinos de `Decode*` continuam zerados; `payload + 3` e a rejeição por
`is_wire_action()` foram preservados. Nenhum campo de protocolo, chave NVS,
período, prioridade, fila ou GPIO mudou.

**Problemas encontrados e soluções.** A revisão de padrões apontou um
comentário `//` órfão no fim de `decode_settings_command`, depois da remoção
do `return true`; o comentário voltou para o caso `SET` em `feed()`. Nenhum
problema funcional. A flash subiu 4 bytes (333.959 para 333.963) pela nova
forma de despacho; RAM segue 29.456 bytes.

**Evidências.** `pio run -e esp32dev` SUCCESS (RAM 29.456, flash 333.963);
`pio check -e esp32dev` PASSED sem defeitos; `clang-format --dry-run --Werror`
OK; 27 testes focados OK (`test_serial_protocol`, `test_bench_link`,
`test_balance_persistence`, `test_firmware_services`); suíte completa **489
testes OK em 152,533 s**; `render_architecture.py --check` OK. Revisões em
dois eixos (padrões e especificação) conformes. Diff e logs em
`.cache/refactor-survey/inc1/`. Nada gravado na placa.

### 2.35 02/12/2026 — cálculo da curva ADC dividido em etapas

**Motivação.** Segundo incremento da frente em sequência.
`EncoderCurveCalibration::calculate_full()` tinha 98 linhas com regressão,
resíduo, extrapolação de bordas, tabela de 31 correções, validação e escrita
dos ajustes no mesmo bloco.

**O que mudou.** Foram extraídas três funções no namespace anônimo:
`fit_curve_line()` (médias, reta, resíduo e extremos),
`build_curve_corrections()` (interpolação/extrapolação dos 31 nós) e
`apply_curve_to_settings()` (mínimo, máximo e correções do encoder).
`calculate_full()` ficou com a orquestração, as guardas de erro e
`valid_settings()`. Aritmética `double`, ordem das operações, códigos
`ESP_ERR_INVALID_RESPONSE`/`ESP_ERR_INVALID_ARG`, `std::lround` e
`correction_byte` foram preservados. Nenhum campo de protocolo ou layout
persistido mudou.

**Problemas encontrados e soluções.** O `clang-format` exigiu 53 espaços na
continuação da interpolação (o rascunho tinha 54). Ao mover as atribuições de
`std::lround` para o auxiliar, o clang-tidy passou a apontar duas conversões
implícitas `long` para `double` (`bugprone-narrowing-conversions`); casts
`static_cast<double>` explícitos eliminaram os avisos sem alterar o valor.
A revisão final apontou `const auto &` no lugar de `const Point &` no trecho
movido; o tipo deduzido é o mesmo e a troca ficou dentro do hunk.

**Evidências.** `pio run -e esp32dev` SUCCESS (RAM 29.456 bytes, flash 333.951
bytes); `pio check -e esp32dev` PASSED sem defeitos; `clang-format --dry-run
--Werror` OK; 10 testes focados OK; suíte completa **489 testes OK em
158,098 s**; `render_architecture.py --check` OK. Revisões em dois eixos e
revisão final após as correções, todas conformes. Diff e logs em
`.cache/refactor-survey/inc2/`. Nada gravado na placa.

### 2.36 02/12/2026 — persistência separada da resposta de ajustes

**Motivação.** Terceiro incremento da frente em sequência.
`handle_settings_reply()` tinha 61 linhas com três políticas de gravação NVS,
a resposta de calibração do encoder e a codificação da confirmação no mesmo
bloco.

**O que mudou.** Foram extraídas três funções estáticas em `src/main.cpp`,
dentro da fatia usada pelos harnesses `test_bench_link.py` e
`test_balance_persistence.py`: `persist_balance_reference()`,
`publish_calibration_reply()` e `persist_session_settings()`.
`handle_settings_reply()` ficou com o despacho, a atualização do estado e a
codificação. A ordem dos commits (`alignment_key`, `balance_key`,
`settings_key`), as chaves, os atomics de geração, `calibration_results` e
os quadros `encode_settings` foram preservados. Nenhum campo de protocolo ou
layout de blob mudou.

**Problemas encontrados e soluções.** A primeira tentativa de substituição
programática encontrou um `}` coluna zero adiante no arquivo e apagou 309
linhas do fim de `main.cpp`; o arquivo foi restaurado do snapshot e a troca
refeita com o bloco literal exato. O `clang-format` exigiu o ternário do
`publish_calibration_reply` em duas linhas; a revisão de padrões apontou uma
linha em branco removida entre dois ramos, restaurada. A flash subiu 72 bytes
(333.951 para 334.023) porque as três funções estáticas não foram todas
inlining; RAM segue 29.456 bytes e o comportamento não mudou.

**Evidências.** `pio run -e esp32dev` SUCCESS (RAM 29.456, flash 334.023);
`pio check -e esp32dev` PASSED sem defeitos; `clang-format --dry-run --Werror`
OK; 27 testes focados OK (`test_bench_link`, `test_balance_persistence`,
`test_firmware_services`, `test_serial_protocol`); suíte completa **489 testes
OK em 154,118 s**; `render_architecture.py --check` OK. Revisões em dois eixos
conformes. Diff e logs em `.cache/refactor-survey/inc3/`. Nada gravado na
placa.

### 2.37 02/12/2026 — ensaios do MotorCalibration divididos por estágio

**Motivação.** Quarto incremento da frente em sequência.
`MotorCalibration::update()` tinha 269 linhas e era o maior custo estático do
firmware (1.263 instruções, 3.465 bytes, custo 1.848 em
`count_hotspots.py`). Misturava rampa de tensão, cinco ensaios e o despacho
no mesmo bloco.

**O que mudou.** Foram extraídos seis métodos privados:
`ramp_calibration_voltage()`, `run_drive_test()`, `run_spin_encoder()`,
`run_alignment()`, `run_rl_measurement()` e `run_kv_measurement()`.
`update()` ficou com o prelúdio, a rampa, duas cláusulas de guarda para
DRIVE_TEST/SPIN_ENCODER e o despacho para alinhamento, R/L, KV e `ESP_OK`.
A ordem dos efeitos, os literais de tempo, os `MotorFault`, os códigos de
erro, `driver.set_voltage()` e a publicação de `MotorAlignment` foram
preservados. Nenhum campo de protocolo, chave NVS, período ou fila mudou.

**Problemas encontrados e soluções.** O `clang-tidy` apontou
`bugprone-branch-clone` no `switch` novo (três ramos com `return` de
chamada); o despacho voltou a duas cláusulas de guarda, como no original, e o
aviso desapareceu. O `clang-format` exigiu cinco ajustes de quebra nos blocos
movidos, porque a indentação caiu de 18 para 14 espaços; `clang-format -i`
corrigiu só o trecho novo. O comando de testes focados incluiu por engano
`test_lqr_closed_loop`, que é teste C++ e não módulo Python; o conjunto foi
corrigido. A flash subiu 132 bytes (334.023 para 334.155) pelos seis novos
métodos; RAM segue 29.456 bytes. O proxy de tamanho passou de 1.263 para
1.306 instruções somando `update()` e os seis auxiliares (+43, +3,4%),
esperado pelo custo de chamada e retorno; nenhuma instrução de cálculo foi
acrescentada.

**Evidências.** `pio run -e esp32dev` SUCCESS (RAM 29.456, flash 334.155);
`pio check -e esp32dev` PASSED sem defeitos; `clang-format --dry-run
--Werror` OK; 9 testes focados OK; suíte completa **489 testes OK em
141,436 s**; `count_hotspots.py` em `.cache/refactor-survey/inc4/hotspots/`.
Revisões em dois eixos e revisão final após as correções, conformes. Como
`src/motor/MotorCalibration.{cpp,h}` não são rastreados pelo Git, o
`before` do diff foi reconstruído a partir do corpo original de `update()`
transcrito em `.cache/refactor-survey/inc4/before/update_original.txt`; o
patch tem um único hunk. Nada gravado na placa.

### 2.38 02/12/2026 — recuperação de CONF unificada no AS5600

**Motivação.** Quinto incremento da frente em sequência. O bloco de recuperação
após falha de I2C na conferência de CONF estava duplicado em
`AS5600_driver::read_angle()` e `service_config()`, com
`config_error_streak`, `filter_initialized` e `next_config_check_us`
escritos pelos dois caminhos.

**O que mudou.** Foram extraídos `note_config_failure()` (reagenda o prazo,
reinicia o filtro, zera a sequência e reseta o barramento após três falhas) e
`note_config_success()` (limpa a sequência). Os cinco pontos de chamada
passaram a usar os auxiliares; as atribuições de `sample.stage`,
`config_register` e `config_error` em `read_angle()` permanecem depois da
chamada. O `config_error_streak = 0` de `commit_settings()` foi mantido: é
reset integral de ajustes, não de conferência. Antes da extração foi
acrescentado `test_service_config_resets_bus_after_three_i2c_failures()` em
`tests/test_firmware_services.cpp`, que passou na árvore sem alteração e
cobre o caminho de `service_config()` (rede B). Nenhuma transação I2C, prazo,
campo de protocolo ou chave NVS mudou.

**Problemas encontrados e soluções.** O comando de testes focados listou
`test_sensor_adc_retry` e `test_sensor_continuous_mode`, que são testes C++
sem módulo Python, e falhou com `ModuleNotFoundError`; o conjunto foi
corrigido. A flash caiu 144 bytes (334.155 para 334.011) ao compartilhar o
bloco; RAM segue 29.456 bytes. O proxy `count_hotspots.py` mostrou
`as5600_read_angle` caindo de 308 para 249 instruções porque o corpo virou
função separada; `as5600_read_analog` variou de 223 para 225 instruções sem
nenhuma alteração de fonte no diff — variação de codegen, investigada e sem
mudança de lógica.

**Evidências.** `pio run -e esp32dev` SUCCESS (RAM 29.456, flash 334.011);
`pio check -e esp32dev` PASSED sem defeitos; `clang-format --dry-run
--Werror` OK; 27 testes focados OK; suíte completa **489 testes OK em
157,187 s**; `render_architecture.py --check` OK; `count_hotspots.py` em
`.cache/refactor-survey/inc5/hotspots/`. Revisões em dois eixos conformes.
Diffs e logs em `.cache/refactor-survey/inc5/`. Nada gravado na placa.

### 2.39 02/12/2026 — equilíbrio adaptativo dividido em etapas IRAM

**Motivação.** Sexto e último incremento da frente em sequência.
`LqrController::update_balance()` tinha 119 linhas em `IRAM_ATTR` e misturava
filtros de média/RMS, condição de recuperação, passo integral, fase, janela de
validação e publicação da referência persistida no mesmo bloco.

**O que mudou.** Foram extraídos três métodos privados com `IRAM_ATTR`:
`update_balance_filters()`, `apply_balance_step()` e
`validate_balance_window()`. `update_balance()` ficou com as guardas, o
`dt_s`, o predicado de recuperação e o despacho. A aritmética `float`/`double`,
a ordem de avaliação, os literais, `last_balance_us`, as cinco acumulações da
janela, a fórmula de deriva e a escrita de `BalanceCalibration` foram
preservados. Os `return` antecipados dentro de `validate_balance_window()`
são equivalentes aos originais porque a chamada é a última instrução de
`update_balance()`. Nenhum campo de protocolo, chave NVS, período, prioridade
ou fila mudou.

**Problemas encontrados e soluções.** Nenhum problema funcional. O proxy
`count_hotspots.py` passou de 526 instruções / 1.436 bytes para 563 / 1.546
somando `update_balance()` e os três auxiliares (+37 instruções, +110 bytes),
custo esperado de três chamadas e retornos; nenhuma instrução de cálculo foi
acrescentada. A flash subiu 116 bytes (334.011 para 334.127); RAM segue 29.456
bytes. As revisões em dois eixos confirmaram equivalência token a token dos
trechos movidos e `IRAM_ATTR` em todas as declarações novas.

**Evidências.** `pio run -e esp32dev` SUCCESS (RAM 29.456, flash 334.127);
`pio check -e esp32dev` PASSED sem defeitos; `clang-format --dry-run --Werror`
OK; 11 testes focados OK (`test_balance_adaptation`, `test_controller`,
`test_lqr_continuous`, `test_balance_persistence`,
`test_firmware_services`, `test_motor_driver`); suíte completa **489 testes OK
em 159,930 s**; `count_hotspots.py` em
`.cache/refactor-survey/inc6/hotspots/`. Diffs e logs em
`.cache/refactor-survey/inc6/`. Nada gravado na placa; temporização em IRAM sob
carga real continua sem medição.

### 2.40 02/12/2026 — validação de amostra do MotorAxis em etapas IRAM

**Motivação.** Primeiro candidato restante do levantamento de 2.33:
`MotorAxis::update()` tinha 142 linhas em `IRAM_ATTR` e misturava medição de
correntes, validação da amostra, integração de velocidade e acionamento.

**O que mudou.** O bloco de validação/integração da amostra saiu para três
métodos privados com `IRAM_ATTR` na declaração:
`validate_sample()` (rejeição e contagem de leituras perdidas),
`integrate_sample()` (intervalo, salto de velocidade e integração) e
`handle_sample_gap()` (lacuna longa). Os retornos antecipados do bloco viraram
`(stop, erro)` devolvidos ao chamador, que retorna em seguida; a ordem dos
efeitos, `previous_update_us`, `skipped_samples`, `record_speed`,
`add_travel` e `drive_diagnostic` foi preservada. Nenhum campo de protocolo,
chave NVS, período, fila ou GPIO mudou.

**Problemas encontrados e soluções.** Uma edição intermediária programática
indentou o bloco de `update()` dentro do auxiliar anterior e quebrou o arquivo;
o `MotorAxis.cpp` foi reconstruído a partir do snapshot `.cache/refactor-next/a/before/`
com a transformação refeita de forma determinística. O `clang-format` exigiu
quebras na assinatura dos auxiliares. Na revisão, os auxiliares foram movidos
para antes de `update()` (ordem dos demais helpers privados), o `IRAM_ATTR`
saiu das definições (fica só no header, como no resto do arquivo), o
`@param[out] stop` passou a dizer "valor devolvido" (o ciclo pode encerrar com
`ESP_OK`) e os locais `stop`/`sample_error` ficaram no escopo de cada ramo.
O proxy de tamanho subiu de 602 para 653 instruções (1.664 para 1.758 bytes)
somando os quatro símbolos; é o custo de chamada/retorno, sem instrução de
cálculo nova.

**Evidências.** `pio run -e esp32dev` SUCCESS (RAM 29.456, flash 334.227 no
incremento isolado); `pio check -e esp32dev` PASSED sem defeitos;
`clang-format --dry-run --Werror` OK; 12 testes focados OK; suíte completa
**489 testes OK em 177,028 s** (estado com 2.41);
`count_hotspots.py` em `.cache/refactor-next/a/hotspots/`. Revisões em dois
eixos e re-revisão final conformes. Nada gravado na placa.

### 2.41 02/12/2026 — coleta de correntes do MotorDriver em etapas IRAM

**Motivação.** Segundo candidato restante do levantamento de 2.33:
`MotorDriver::read_currents()` tinha 106 linhas e misturava três políticas de
espera do ADC contínuo com o carimbo das conversões e a conversão em corrente.

**O que mudou.** `collect_current_frames()` reúne o dreno normal, a espera de
até 2 ms pelo primeiro frame e a espera de 150 us do pulso de identificação,
devolvendo só erros que não sejam o lote esgotado.
`stamp_conversion_times()` estima o instante das duas conversões, atualiza a
amostra retida e devolve `ESP_ERR_TIMEOUT` quando ela passa de três períodos.
`read_currents()` ficou com o reset do diagnóstico, as duas chamadas e o laço
final de conversão. Constantes (20 kHz, 2 ms, 150 us, 3 períodos), ordem dos
efeitos e diagnóstico foram preservados.

**Problemas encontrados e soluções.** O cppcheck apontou
`constParameterPointer` em `sample_times_us`; o auxiliar só testa a presença
do vetor, então o parâmetro virou `const int64_t *` e a escrita continua em
`read_currents`, no laço final intocado. Na revisão, `readings` e
`conversion_us` passaram a `@param[in,out]`, o inicializador morto de
`fresh_sample` saiu e o `IRAM_ATTR` ficou só no header. As duas chamadas não
foram inlined e o proxy subiu de 342 para 365 instruções (893 para 923 bytes),
somando os três símbolos.

**Evidências.** `pio run -e esp32dev` SUCCESS (RAM 29.456, flash 334.259 no
incremento isolado); `pio check -e esp32dev` PASSED sem defeitos (o aviso
`constParameterPointer` foi eliminado); `clang-format --dry-run --Werror`
OK; 12 testes focados OK; suíte completa **489 testes OK em 177,028 s** (estado
com 2.40); `count_hotspots.py` em `.cache/refactor-next/b/hotspots/`.
Revisões em dois eixos e re-revisão final conformes. Nada gravado na placa.

### 2.42 02/12/2026 — tabela de etapas do encoder com código explícito

**Motivação.** Terceiro candidato restante do levantamento de 2.33: a tabela
`stages[]` e o laço de `strcmp` viviam dentro de `encode_diagnostic()`, e a
ordem do array definia implicitamente o código publicado em `EncoderStatus.stage`.
A mesma lista aparece no comentário do esquema Bitproto, no decodificador
Python e nos drivers.

**O que mudou.** `encoder_stage_code()` (estático, no próprio `.cpp`) concentra
a tabela `{nome, código}` com os 12 códigos explícitos 0..11 e devolve 0 para
nome desconhecido, como antes. `encode_diagnostic()` ficou com a montagem de
`EncoderStatus`. Nenhum campo do fio, código do esquema ou layout mudou; o
header não foi tocado.

**Problemas encontrados e soluções.** A cobertura só exercitava `CONFIG_READ`
(código 2); foi acrescentado um teste de coerência: o modo `emit-stages` de
`tests/test_serial_commands.cpp` publica uma amostra por nome e um nome fora da
tabela, e `test_encoder_stage_codes_follow_the_bitproto_order` em
`tests/test_serial_protocol.py` confere a ordem decodificada e o `INIT`
(código 0) do nome desconhecido. O teste falhou na primeira tentativa porque o
decodificador exige `OK` com erro zero e erro não zero nas demais etapas; o
modo de emissão passou a respeitar esse contrato. O `clang-format` reflow da
tabela do teste foi aplicado. O comando focado incluiu de novo um teste C++ como
módulo Python (`test_serial_commands`), terceira ocorrência do problema 3.29.
A flash subiu 44 bytes (334.255 para 334.299); RAM segue 29.456 bytes.

**Evidências.** `pio run -e esp32dev` SUCCESS (RAM 29.456, flash 334.299);
`pio check -e esp32dev` PASSED sem defeitos; `clang-format --dry-run
--Werror` OK em `serial_protocol.cpp` e no teste; Ruff OK; 34 testes focados
OK; suíte completa **490 testes OK em 150,209 s** no estado final (489 + o
teste de coerência; a execução imediatamente anterior ao reflow do teste
terminou em 163,047 s);
`render_architecture.py --check` OK. Revisões em dois eixos conformes. Diff em
`.cache/refactor-next/c/`. Nada gravado na placa.

### 2.43 02/12/2026 — controle do motor reunido em MotorController

**Motivação.** O usuário apontou que `MotorAxis` não descrevia o papel da
classe e que o controle do motor estava espalhado em três classes
(`MotorAxis`, `FocController`, `MotionController`) com `MotorDriver`
acumulando política. Modelo acordado: um controlador para o motor (dono do FOC,
dos modos manuais e das proteções), `MotorDriver` só hardware e
`MotorCalibration` para os ensaios de bancada; `LqrController` segue dono da
lei do pêndulo. O usuário pediu também a classe em `src/control/`.

**O que mudou.**
- **Passo 1:** `MotionController` fundido no controlador —
  `apply_motion_settings()`, `reset_motion()`, `is_motion_active()`,
  `set_motion_command()` e `update_motion()` (IRAM), com o estado dos modos
  manuais prefixado `motion_`. Arquivos `MotionController.{h,cpp}` removidos.
- **Passo 2:** `FocController` fundido — `apply_foc_settings()`,
  `reset_foc()`, `set_foc_direction()`, `set_foc_torque()`,
  `update_foc_currents()` e `update_foc()` (IRAM), `get_foc_torque_nm()` e
  `is_foc_voltage_saturated()`, com o estado prefixado `foc_`.
  Arquivos `FocController.{h,cpp}` removidos.
- **Passo 3:** `src/motor/MotorAxis.{cpp,h}` movidos e renomeados para
  `src/control/MotorController.{cpp,h}`; includes, `CMakeLists.txt`,
  harnesses de teste, `count_hotspots.py`, diagrama e README de arquitetura
  acompanharam. O parâmetro `motor_driver` de `start_motor_test()` em
  `src/main.cpp` virou `motor`.
- **Passo 3b:** `currents_within_limit()` em `src/control/control_sample.h`
  concentra a proteção de corrente; `MotorDriver::record_currents()` virou
  `void` e só registra as fases medidas. Os três pontos de checagem
  (controlador e dois da calibração) usam o predicado.
- **Passo 4:** diagrama `firmware.puml` e SVG regenerado, tabela de
  arquitetura, §1 e §4 deste histórico.
- **Revisão do diagrama:** o usuário apontou que `MotorCalibration` aparecia só
  como tipo do atributo de `MotorController` e que `EncoderCurveCalibration` e
  `EncoderOffsetCalibration` ficavam soltas, sem relação com outra classe. O
  `firmware.puml` passou a declarar `MotorCalibration` com os membros e métodos
  usados pelo controlador, ligou-a por composição ao `MotorController` e por
  dependência à `MotorDriver`, e compôs as duas coletas de encoder no
  `EncoderCalibrationService`; as duas foram posteriormente fundidas na 2.44.
  Também acertei assinaturas defasadas de `AS5600_driver`, `LowPassFilter`,
  `LqrController` e `TwinView`, completei as
  tabelas de arquitetura e da §4 e fiz `tests/test_render_architecture.py`
  exigir toda classe de `src/` declarada e nenhuma classe solta. Por pedido do
  usuário, as classes e tasks do firmware foram reunidas no pacote
  `firmware (ESP)`, separado do pacote `pendulum_bench (PC)`.

Estrutura final: `src/control/` com `LqrController` e `MotorController`;
`src/motor/` com `MotorDriver`, `MotorCalibration`, `motor_alignment.h` e
`fast_sincos.h`.

**Problemas encontrados e soluções.** O rename de `motor_driver` para
`motor` em `main.cpp` quebrou o harness de persistência, que recorta um bloco
de `main.cpp` e declarava `FakeMotor motor_driver`; o fake foi renomeado junto
(ver 3.30). O `clang-format` realinhou as assinaturas depois que o nome da
classe cresceu e exigiu reflow dos dois testes nativos. O clang-tidy apontou
`static` redundante em `sqrt_three` dentro do namespace anônimo, removido.
Nenhum campo de protocolo, chave NVS, período, fila ou GPIO mudou.

**Evidências.** Passo 1: `pio run` SUCCESS, flash 334.319, `pio check` sem
defeitos e **490 testes OK em 144,790 s**. Passo 2: flash 334.215 e **490 testes
OK em 131,833 s**. Passo 3: flash 334.215, `pio check` limpo e **490 testes OK
em 143,065 s**, Ruff OK. Passo 3b: flash 334.319 e **490 testes OK em
131,662 s**. Estado final: RAM 29.456, flash 334.319, `pio run` SUCCESS,
`pio check` PASSED sem defeitos, `clang-format --dry-run --Werror` OK, Ruff
OK, `render_architecture.py --check` OK e **490 testes OK em 129,770 s**
(`.cache/motor-merge/final/verify2.log`). Proxy do caminho quente: soma de
`update`+`update_motion`+`update_foc`+`update_foc_currents` passou de 829
para 864 instruções (+35, +4,2%) e a flash de 334.299 para 334.319 (+20 bytes);
`count_hotspots.py` em `.cache/motor-merge/final/hotspots/`. Nada gravado na
placa; temporização em hardware segue sem medição.

Revisão do diagrama: `render_architecture.py --check` e a geração dos SVGs
passaram; `python3 -m unittest discover -s tests -p 'test_render_architecture.py'`
terminou com 6 testes OK. Os dois testes novos falhavam no diagrama anterior
(`EncoderCurveCalibration` e `EncoderOffsetCalibration` soltas e
`MotorCalibration` ausente do diagrama). A suíte completa passou com **492 testes
OK em 170,460 s** (`.cache/architecture-review/unittest.log`), Ruff OK, e a
inspeção visual do PNG ficou em `.cache/architecture-review/firmware.png`. O
pacote `firmware (ESP)` foi regerado e conferido no mesmo PNG.

### 2.44 02/12/2026 — calibração do encoder em uma única classe

**Motivação.** O usuário pediu para renomear `EncoderCalibrationService` para
`EncoderCalibration` e incorporar nela `EncoderCurveCalibration` e
`EncoderOffsetCalibration`. As duas coletas só existiam para servir a máquina
de estados e apareciam como classes próprias no diagrama; a divisão em três
classes (2.22) deixou de compensar o custo de leitura.

**O que mudou.**
- **Passo 1 — rename-only:** `EncoderCalibrationService` virou
  `EncoderCalibration` em `src/encoders/encoder_calibration.{h,cpp}`,
  `src/main.cpp` e no teste nativo, sem tocar em protocolo, NVS, filas ou tempos.
- **Passo 2 — fusão sem mudança de lógica:** a classe única guarda o estado
  das duas coletas (`curve_*` e `offset_*`) e expõe `begin_curve`, `add_curve`,
  `ready_curve`,
  `progress_curve`, `coverage_curve_deg`, `samples_curve` e `calculate_curve`,
  além de `begin_offset`, `add_offset`, `ready_offset`, `progress_offset`,
  `samples_offset` e `calculate_offset`. As etapas privadas ganharam prefixo
  `curve_`/`offset_`; a máquina de estados (`start`/`update`/`cancel`/
  `confirm_applied`) e os tipos de protocolo (`EncoderCalibrationRequest`,
  `...Status`, `...Signal`, `...Result`) permaneceram.
- O teste nativo passou a exercitar a classe única com as mesmas asserções
  numéricas; diagrama, tabela da arquitetura, §4 deste histórico e SVG
  acompanharam.

**Problemas encontrados e soluções.** `active_settings`, `sample_count`,
`ready`, `progress` e `calculate` existiam nas duas coletas e colidiriam na
fusão; membros e etapas internas ganharam prefixo de modo. O teste nativo é
compilado com `-Werror`, então qualquer assinatura esquecida apareceu no
primeiro `unittest`. A revisão de padrões pediu prefixo também nas constantes
da curva e um comentário para o seam público: `max_bins`/`full_bins` viraram
`curve_max_bins`/`curve_full_bins` e os métodos por modo ficaram documentados
como seam de teste. A contagem estática por função ficou dentro de ±5
instruções e a flash caiu 20 bytes; as diferenças vêm de inlining e de
deslocamentos de campo, não de lógica.

**Evidências.** `pio run -e esp32dev` SUCCESS com RAM 29.456 e flash 333.547
(antes 333.567; medido antes do refactor concorrente do parser, 2.45);
`pio check -e esp32dev` PASSED sem defeitos; teste focado OK; suíte completa
**492 testes OK em 161,103 s**
(`.cache/encoder-calibration-merge/final/unittest.log`); Ruff OK;
`render_architecture.py --check` OK e SVG regerado; instruções por função em
`.cache/encoder-calibration-merge/` (`baseline/` antes, `step2/` depois). Um
fingerprint numérico compilou o mesmo driver de 9 cenários (curva, centro,
desvio, falhas, timeout, cancelamento, início inválido e confirmação) contra as
duas versões e comparou status e ajustes propostos: **32 linhas idênticas**
(`.cache/encoder-calibration-merge/fingerprint/fingerprint.diff` vazio;
comandos em `.../fingerprint/README.md`). Depois dos acertos de revisão, o
build final da árvore combinada passou (RAM 29.456, flash 333.107, já com o
parser da 2.45), `pio check` PASSED, teste focado OK e suíte completa
**492 testes OK em 148,525 s** (`.../final2/unittest.log`). Nada gravado na
placa.

### 2.45 02/12/2026 — parser de comandos separado em serial_commands.cpp

**Motivação.** O levantamento de arquitetura apontou que `SerialCommandParser` era
a única classe com estado e política de protocolo implementada inteiramente no
header: `feed()` e os quatro auxiliares de decodificação viviam no corpo da classe
em `serial_commands.h`, que expunha buffer, ordem de validação e decodificação a
qualquer incluente. O `AGENTS.md` pede apenas declarações e funções inline
necessárias no header, com Doxygen nas implementações em `.cpp`.

**O que mudou.** A implementação de `feed()`, `expected_command_size()`,
`decode_motor_command()`, `decode_calibration_command()` e
`decode_settings_command()` passou para `src/telemetry/serial_commands.cpp`, com
blocos Doxygen. O header ficou com `SettingsAction`, `is_wire_action()`,
`SettingsCommand`, a declaração da classe e os membros `buffer`/`length`/
`discarding` (180 para 72 linhas). O novo `.cpp` entrou no
`idf_component_register` e nas listas `g++` de `test_serial_protocol.py`,
`test_bench_link.py` e `test_balance_persistence.py`. Os includes do header
passaram a ser `<cstddef>`/`<cstdint>`; `tests/test_serial_commands.cpp` ganhou
`<algorithm>` próprio, que antes vinha transitivamente do header. A tabela de
arquitetura e a §4 deste histórico passaram a apontar `SerialCommandParser` para
`src/telemetry/`. Nenhum campo de protocolo, tamanho de quadro, CRC, chave NVS,
período, prioridade ou GPIO mudou; o layout de `SerialCommandParser` e
`BenchLinkState` continua o mesmo e `feed()` chamado uma vez por byte na task
serial, fora de IRAM.

**Problemas encontrados e soluções.** A primeira versão manteve `<algorithm>` e
`<array>` no header por hábito, mas os corpos tinham saído; a remoção expôs que
`tests/test_serial_commands.cpp` usava `std::copy` contando com o include
transitivo, corrigido com `<algorithm>` direto no teste. A revisão de padrões
pediu incluir `<iterator>` para `std::begin`/`std::end` e trocar
`@param[out]` por `@param[in,out]` nos três `decode_*`, porque `feed()` já
preenche `action`/`request_id` antes de chamá-los; ambos aplicados. A revisão de
equivalência comparou os cinco corpos por tokens (239, 37, 72, 85 e 155, iguais) e
confirmou API, layout e ordem de validação preservados. O `compile_commands.json`
estava defasado e foi regenerado com `./scripts/regenerate_compiledb.sh`. Nenhum
problema funcional.

**Evidências.** `pio run -e esp32dev` SUCCESS com RAM 29.456 e flash 333.567 no
estado isolado do incremento (antes 334.319; −752 B); a árvore consolidada com a
frente 2.44 ficou em 333.547. `pio check -e esp32dev` PASSED sem defeitos;
`clang-format --dry-run --Werror` OK; Ruff OK; `git diff --check` OK; 28 testes
focados OK; suíte completa **492 testes OK em 180,809 s** na árvore consolidada;
`render_architecture.py --check` OK. `nm` mostra `feed` em `0x400da664`
(682 B, flash), fora de IRAM. A frente concorrente 2.44 foi preservada e nada foi
gravado na placa.

### 2.46 02/12/2026 — mapeamento e validação dos ajustes em bench_settings.cpp

**Motivação.** O levantamento de arquitetura mostrou `src/config/bench_settings.h`
como o header mais incluído do firmware (8 das 10 TUs) e com cerca de 200 linhas de
lógica: o mapeamento dos 48 campos do protocolo, a tabela de limites e a validação.
A implementação ficava exposta a quase todo o firmware e o cabeçalho misturava
contrato de dados com política de validação.

**O que mudou.** `settings_values()`, `settings_from_values()`, o par
`SettingLimit`/`limits[48]` e `valid_settings()` passaram para
`src/config/bench_settings.cpp`; o header caiu de 292 para 80 linhas e manteve só
`ReadMode`, `BenchSettings`, o `static_assert` de
`sizeof(BenchSettings) == 65 * sizeof(uint32_t)` e as três declarações sem
`inline`. `<cstddef>` saiu do header; `<array>`, `<cstdint>` e
`"filters/low_pass_filter.h"` ficaram. A tabela foi para um namespace anônimo no
`.cpp`, preservando o literal `std::array<SettingLimit, 48> limits = {{` e uma
linha `{mín, máx},  // campo` por ajuste, formato lido por
`tests/test_setting_limits.py`. O `.cpp` entrou no `idf_component_register` e
nas listas `g++` dos 11 harnesses nativos; o teste da tabela passou a ler o
`.cpp`; a tabela de arquitetura e a §4 deste histórico passaram a citar o par
`.h/.cpp`. Nenhum campo, limite, ordem do protocolo, chave NVS, período ou
prioridade mudou; `BenchSettings` e o layout persistido continuam iguais.

**Problemas encontrados e soluções.** O teste `test_setting_limits.py` lia o
header antigo por caminho e comparava a tabela por regex; foi apontado para o
`.cpp` e o formato literal da tabela foi preservado, então as 48 entradas
continuam na mesma ordem e com os mesmos valores. O header perdeu a definição de
`valid_settings`; todos os consumidores (drivers, controlador, calibração,
calibração do encoder e testes) já linkam o novo `.cpp` pelas listas atualizadas.
A revisão de equivalência confirmou, com tokens normalizados, os corpos de
`settings_values` (335), `settings_from_values` (391), `valid_settings` (395) e o
bloco `SettingLimit`+`limits` (320; 48 entradas iguais); o fingerprint do agente
comparou 2.481 linhas de saída antes/depois com sha256 idêntico, incluindo o dump
do struct de 260 bytes. O comentário do esquema em
`proto/telemetry.bitproto` ainda apontava a ordem para o header antigo; passou a
apontar para `src/config/bench_settings.cpp` e o codec C local foi regenerado, sem
mudança de fio. O build final manteve a flash em 333.107 B. Nenhum problema
funcional.

**Evidências.** `pio run -e esp32dev` SUCCESS com RAM 29.456 e flash 333.107
(antes 333.547; −440 B). `pio check -e esp32dev` PASSED sem defeitos;
`clang-format --dry-run --Werror` OK; Ruff OK; `git diff --check` OK; 26 testes
focados OK; suíte completa **492 testes OK em 162,943 s**;
`render_architecture.py --check` OK. `nm` mostra `valid_settings` em 376 B,
`settings_values` em 310 B, `settings_from_values` em 329 B e `limits` em
384 B (uma cópia). A frente concorrente 2.44 foi preservada e nada foi gravado na
placa.

### 2.47 03/12/2026 — ControlState no header de dados e dependência invertida

**Motivação.** `src/control/control_sample.h` reúne os contratos de dados usados por
`MotorDriver`, `MotorCalibration`, `MotorController` e pela telemetria. Ele
incluía `LqrController.h` apenas para obter `ControlState`; assim, dados
dependiam da lei de controle e `LqrController.h` era incluído transitivamente por
6 das 10 TUs do firmware, mesmo nas que nunca usam LQR. A direção estava invertida:
o contrato de dados puxava o cabeçalho de cima.

**O que mudou.** `ControlFault` e `ControlState` foram movidos de
`LqrController.h` para `control_sample.h`, logo antes de `ControlFrame`.
`control_sample.h` deixou de incluir `LqrController.h` e passou a incluir
`<cstdint>` e `<esp_err.h>`; `LqrController.h` passou a incluir
`control_sample.h` e manteve `balance_calibration.h` e
`encoders/angle_sample.h`. A inversão expôs dependências transitivas escondidas:
`MotorController.h` e `MotorCalibration.h` passaram a incluir
`encoders/angle_sample.h` diretamente; o HARNESS de `tests/test_bench_link.py`,
o header de `tests/test_balance_persistence.py` e `tests/test_motor_driver.cpp`
passaram a incluir `control/balance_calibration.h`. `sizeof(ControlState)`,
offsets, `sizeof(ControlFrame)` e os valores de `ControlFault` não mudaram.
Nenhum protocolo, chave NVS, período, prioridade ou GPIO mudou.

**Problemas encontrados e soluções.** O primeiro `pio run` falhou em
`MotorController.cpp` e `MotorCalibration.cpp` porque `AngleSample` vinha de
`control_sample.h` -> `LqrController.h` -> `angle_sample.h`. A suíte completa
mostrou 4 falhas no harness de `tests/test_motor_driver.cpp`, que usava
`balance_calibration_slot` pelo mesmo caminho transitivo. Todos os includes
diretos foram acrescentados; `pio run` e a suíte voltaram a passar. O
`clang-format` exigiu `<esp_err.h>` antes dos headers padrão em
`control_sample.h`. O fingerprint de layout foi capturado antes e depois
(`.cache/refactor-control-state/`) e não teve diferença.

**Evidências.** `pio run -e esp32dev` SUCCESS com RAM 29.456 e flash 333.107
(iguais ao baseline). `pio check -e esp32dev` PASSED; `clang-format --dry-run
--Werror` OK; Ruff OK; `git diff --check` OK; 32 testes focados OK; suíte
completa **492 testes OK em 165,935 s**; `render_architecture.py --check` OK.
Fingerprint: `sizeof(ControlState)=40`, `sizeof(ControlFrame)=296`, offset
`state=8` e `fault=18`, `ControlFault` 0..9 idênticos. Fan-out no grafo de
includes: `control/LqrController.h` caiu de 6 para 2 TUs; `control/control_sample.h`
passou de 5 para 6 (o próprio `LqrController.cpp` agora o inclui). Nada gravado na
placa.

### 2.48 03/12/2026 — locais `driver` dos testes nativos renomeados para `motor`

**Motivação.** Nos testes nativos a variável do controlador se chamava `driver`,
nome herdado da época em que `MotorAxis` e `MotorDriver` dividiam o arquivo. O
tipo é `MotorController`; o nome mentia sobre o que era e confundia a leitura.

**O que mudou.** Em `tests/test_motor_driver.cpp` e
`tests/test_motor_alignment.cpp`, os identificadores locais `driver` viraram
`motor`: declarações, parâmetros de `offsets()` e `test_motion()` e todas as
chamadas. Os dois comentários que falam do driver de hardware
(`:1049` e `:1471`) foram preservados. Nenhum teste, asserção, constante ou
ordem de chamada mudou.

**Problemas encontrados e soluções.** A primeira varredura por palavra inteira
também atingiu os dois comentários; eles foram restaurados. A execução falhou na
primeira verificação por um include transitivo que outra sessão tinha acabado de
remover de `control_sample.h` (ver 2.47); a própria sessão concorrente
acrescentou `#include "control/balance_calibration.h"` ao teste e a árvore
voltou ao verde. O rename não era a causa: o arquivo anterior à renomeação falhava
igual.

**Evidências.** `clang-format --dry-run --Werror` OK nos dois arquivos;
`test_motor_driver` OK; suíte completa **492 testes OK em 147,170 s** com a
renomeação e antes do watchdog (2.49). Nada gravado na placa.

### 2.49 03/12/2026 — watchdog de tarefa provisionado

**Motivação.** As proteções existentes (heartbeat da bancada, períodos do FOC,
prazos de aquisição) não cobrem uma task travada: a placa ficaria com o PWM
ativo e sem ninguém para desarmar. O TWDT do ESP-IDF já vinha ligado pelo
Kconfig, mas monitorava apenas as tasks ociosas.

**O que mudou.**
- `configure_task_watchdog()` em `src/main.cpp` reconfigura o TWDT com
  5 s, monitor das tasks ociosas dos dois núcleos e `trigger_panic`; se o TWDT
  não estiver inicializado, cai em `esp_task_wdt_init()`. É chamado no início de
  `app_main`, antes dos GPIOs.
- `acquisition_task`, `control_task` e `bench_link_task` se inscrevem com
  `esp_task_wdt_add(nullptr)` e alimentam o watchdog por volta do laço. O tick
  do FOC alimenta no máximo uma vez por segundo, fora do caminho quente.
- Um travamento reinicia a placa; `app_main` começa desarmando a ponte
  (`EN` em nível baixo), então o motor não continua acionado.
- Novo `tests/test_task_watchdog.py` exige inscrição e alimentação nas três
  tasks e a política de panic; o `HARNESS` de `tests/test_bench_link.py` ganhou
  stubs com contador e `assert(wdt_resets >= 10)`.

**Problemas encontrados e soluções.** A primeira versão do auxiliar ficou entre
`bench_link_task` e `app_main`, dentro da fatia de `main.cpp` que o harness
Python compila; o harness passou a compilar o auxiliar sem a definição de
`esp_task_wdt_config_t` e falhou. O auxiliar foi movido para antes de
`read_serial_command`, fora da fatia, e o harness voltou a compilar. A flash
subiu 1.548 bytes (333.107 → 334.655) ao ligar o código do TWDT; a RAM ficou em
29.456 bytes.

**Evidências.** `pio run -e esp32dev` SUCCESS; `pio check -e esp32dev` PASSED
sem defeitos; Ruff OK; `clang-format --dry-run --Werror` OK; 12 testes focados
OK; suíte completa **494 testes OK em 147,090 s** (492 anteriores + os 2 do teste
de coerência do watchdog); símbolos `esp_task_wdt_add/reset/reconfigure/init`
ligados no ELF. Nada gravado na placa; o reset real por watchdog não foi ensaiado.

### 2.50 03/12/2026 — helpers de tempo e assinatura sem duplicatas

**Motivação.** Uma varredura por corpos de função idênticos encontrou duas
duplicatas reais: `bounded_time_us`, igual em `MotorController.cpp` e
`MotorCalibration.cpp`, e `signature_value`, igual em `MotorCalibration.cpp` e
`MotorDriver.cpp`. As cópias viviam em namespaces anônimos diferentes e podiam
divergir sem ninguém notar.

**O que mudou.** `bounded_time_us` passou para `control_sample.h` como função
`inline`, junto de `currents_within_limit()`; `signature_value` passou para
`motor_alignment.h`, ao lado do registro que as assinaturas validam. As duas
cópias anônimas foram removidas, `<limits>` saiu de `MotorController.cpp` e
`MotorCalibration.cpp`, e `MotorDriver.cpp` passou a incluir
`motor_alignment.h`. Nenhuma lógica, literal, ordem de avaliação ou assinatura
persistida mudou.

**Problemas encontrados e soluções.** A varredura inicial também listou funções
homônimas de classes diferentes (`apply_settings`, `init`, `update`,
`prepare_settings` etc.), que não são duplicatas. `add_balance_signature_value`
em `LqrController.cpp` usa outro algoritmo (mistura um valor de 32 bits de uma vez,
não quatro bytes como FNV-1a) e foi preservado para não invalidar as assinaturas de
equilíbrio já gravadas na NVS.

**Evidências.** `pio run -e esp32dev` SUCCESS com RAM 29.456 e flash 334.655
(iguais ao baseline). `pio check -e esp32dev` PASSED; `clang-format --dry-run
--Werror`, Ruff e `git diff --check` OK; 35 testes focados OK; suíte completa
**494 testes OK em 159,690 s**; a auditoria de corpos duplicados voltou a zero.
Nada gravado na placa.

### 2.51 03/12/2026 — headers sem implementação reunidos em include/

**Motivação.** O usuário pediu para tirar de `src/` os headers que não têm
arquivo de implementação. Eles estavam espalhados por `config/`, `control/`,
`encoders/`, `motor/` e `telemetry/`, misturados com os headers dos módulos
que têm `.cpp`. A separação deixa explícito o que é contrato/dado e o que é
interface de módulo com implementação.

**O que mudou.**
- Foram movidos nove headers sem `.cpp` para `include/<domínio>/`:
  `config/motor_command.h`, `control/balance_calibration.h`,
  `control/control_sample.h`, `encoders/acquisition_schedule.h`,
  `encoders/angle_math.h`, `encoders/angle_sample.h`,
  `motor/fast_sincos.h`, `motor/motor_alignment.h` e
  `telemetry/serial_framing.h`.
- `src/CMakeLists.txt` ganhou
  `${CMAKE_CURRENT_SOURCE_DIR}/../include` em `INCLUDE_DIRS`; os 13
  harnesses nativos Python que compilam os headers movidos ganharam
  `-I <raiz>/include`. O header gerado
  `telemetry_bp.h` e os headers com `.cpp` permaneceram no lugar.
- Includes que dependiam do diretório do próprio header foram corrigidos
  (`AS5600_driver`, `serial_commands`, `serial_protocol`, `LqrController`,
  `MotorDriver` e dentro dos headers movidos). `tests/test_render_architecture.py`
  passou a varrer `src/` e `include/`, e a documentação de arquitetura registra
  o novo par de pastas. Nenhum `.cpp` foi movido, nenhuma lógica mudou e nenhum
  caminho de fio, NVS, período ou GPIO foi tocado.

**Problemas encontrados e soluções.** A primeira compilação não foi possível
antes de corrigir includes que usavam o nome curto (`"angle_sample.h"`,
`"serial_framing.h"` etc.) ou caminhos relativos à pasta antiga; todos passaram
a usar o caminho completo resolvido por `include/` ou `src/`. O `motor_command.h`
passou a incluir `config/bench_settings.h` e o `serial_framing.h` a incluir
`telemetry/generated/telemetry_bp.h`. O Ruff apontou uma linha longa no harness
de `test_firmware_services`, quebrada em duas. O `compile_commands.json` foi
regenerado.

**Evidências.** `pio run -e esp32dev` SUCCESS com RAM 29.456 e flash 334.655
(iguais ao baseline, sem deslocamento de código); `pio check -e esp32dev`
PASSED; `clang-format --dry-run --Werror`, Ruff, `git diff --check` e
`render_architecture.py --check` OK; 29 testes focados OK; suíte completa
**494 testes OK em 174,410 s**. Nada gravado na placa.

### 2.52 03/12/2026 — clangd trata os headers de include/ como C++

**Motivação.** Depois de mover os headers sem `.cpp` para `include/`, o IDE
passou a mostrar `Use of undeclared identifier 'std'` nesses arquivos. O clangd
não encontrava um `.cpp` irmão e associava o `.h` a um comando C do
`compile_commands.json` (`-x c-header -std=gnu17`); o `.clangd` global
acrescentava `-std=gnu++17`, o que conflitava com a linguagem C e derrubava a
resolução de `std::`.

**O que mudou.** O `.clangd` ganhou uma seção para `include/.*` que força
`-x c++-header` e remove `-x`, `c-header` e `-std=gnu17`; outra seção para
`src/telemetry/generated/.*` remove o `-std=gnu++17` global, porque o header
gerado é associado ao `.c` irmão. Nenhum arquivo C++ foi alterado; o build, o
`pio check` e os testes continuam valendo.

**Problemas encontrados e soluções.** O `clangd --check` em `src/main.cpp`
ainda mostra `no_member` em `std::atomic`; o mesmo acontece sem o `.clangd`,
então é limitação do clangd 14 com a toolchain Xtensa (o target é rejeitado e o
`machine/endian.h` do sysroot não é encontrado), não regressão do move. O
`pio check` (clang-tidy) continua limpo; não foi adicionado `Suppress` para não
mascarar erros reais de membro.

**Evidências.** `clangd --check` nos nove headers de `include/` não reporta
diagnósticos reais (os `tweak: DefineOutline` são testes internos do modo
`--check`); o header gerado ficou em 0 erros. `git diff --check` OK;
`pio run`, `pio check` e a suíte de 494 testes não foram afetados. Nada gravado
na placa.

### 2.53 03/12/2026 — plano de melhoria: rajada, codecs, decisões e enlace

**Motivação.** A revisão de 03/12 (§2.33) priorizou quatro melhorias e o usuário
pediu para executá-las com um time de agentes. Naquele momento: a rajada por tick
do FOC excedia a UART no perfil de 10 kHz (§3.32); os codecs C e Python eram
mantidos em dois lugares, com o Python escrito à mão em `struct`; as decisões de
`ARM`/`ENABLE`/`DISABLE` estavam duplicadas entre os botões e a ponte do agente;
e o teste do enlace serial recortava `main.cpp` por índice de texto (§3.30). O
plano de execução (removido após conclusão) dividiu o trabalho em A–E; A e D
editam `src/main.cpp` e foram executados em sequência, B e C em paralelo.

**O que mudou.**

- **A — rajada.** `src/main.cpp` passou a agendar a captura em prazo absoluto de
  500 us (`burst_period_us`, `burst_next_us`) com
  `advance_acquisition_deadline()`, independente de `CONTROL_TICK_US`;
  `start_burst()` zera a grade, a sequência e os períodos perdidos. Em atraso,
  `publish_burst()` publica no máximo uma amostra real por passagem, avança para
  o próximo prazo e soma os períodos vencidos à sequência, então a lacuna
  aparece na sequência e no timestamp. Fila de 16, descarte contado, janela de
  2 s e quadro de 26 B foram preservados. Na bancada, `analyze_burst()` separa a
  captura em trechos contínuos pela sequência e pelo timestamp (desfazendo a
  volta de 32 bits), usa o maior trecho com pelo menos 0,25 s na FFT e informa
  qual trecho foi usado; contagem e duração da captura completa permanecem
  quando nenhum trecho serve. O relatório mostra os trechos e avisa sobre
  cadência divergente. `band_rms` passou a dividir pelo tamanho real da FFT
  (com zero-padding, dividir pela contagem subestimava a banda em até ~2,7 dB).
  Novo `tests/test_burst_schedule.py` compila `start_burst()`/`publish_burst()`
  recortados de `main.cpp` com relógio controlado.
- **B — codecs.** `scripts/generate_protocol.py` gera C (`-O --endian=little`) em
  `src/telemetry/generated/` e Python em `pendulum_bench/telemetry_bp.py` a partir
  do mesmo `proto/telemetry.bitproto`, de forma determinística.
  `pendulum_bench/protocol.py` mantém a API de tupla plana com `MessageCodec`
  sobre `EncoderTelemetry`; `parse_burst()` e o `SyntheticBoard` usam
  `BurstTelemetry`/`EncoderTelemetry` gerados. `bitprotolib==1.0.1` entrou nas
  dependências de `pyproject.toml`; a imagem do Devcontainer precisa ser
  reconstruída. As demais mensagens continuam com o `struct` atual.
- **C — decisões.** `pendulum_bench/session.py` ganhou `control_block_reason()`,
  `alignment_block_reason()`, `lqr_guard_reason()` e `ControlRequest`; a GUI
  (`BenchWindow.request_control()`) e a ponte (`_agent_control`) usam a mesma
  decisão e o mesmo envio, devolvendo `request_id` ou o motivo da recusa.
  `send_request()` legado devolve `int | None`. O `DISABLE` continua substituindo
  o pedido pendente e cancelando a calibração do LQR; a GUI cancela antes as
  medições locais de centro e batentes. O estado confirmado só é apresentado
  quando chega o ACK do mesmo pedido.
- **D — enlace.** A passagem serial saiu de `src/main.cpp` para
  `src/telemetry/bench_link.{h,cpp}` (`BenchLink::process_pending()`, `BenchLinkStore` e
  `BenchLinkConfig`); `app_main` preenche a configuração uma vez e mantém a
  criação das três tasks com os mesmos parâmetros. `bench_link_task` é só
  watchdog e laço fino. `tests/test_bench_link.py` compila e liga o módulo real
  com UART, filas, relógio e NVS simulados, em vez de recortar texto;
  `test_balance_persistence` usa o mesmo harness e `test_task_watchdog` passou a
  exigir stack, prioridade e núcleo das tasks.
- **Documentação.** `docs/architecture/README.md` e `diagrams/firmware.puml`
  registram `BenchLink`/`BenchLinkStore`, a fila `burst_frames` e a decisão
  compartilhada; o SVG foi regerado.

**Problemas encontrados e soluções.**

- A normalização de banda da rajada estava errada para trechos menores que a
  potência de dois seguinte: a potência era dividida pela contagem em vez do
  tamanho da FFT e o zero-padding inflava a banda em até 2,7 dB; deltas entre
  capturas com durações diferentes ficariam distorcidos. Corrigido e coberto por
  teste de pico conhecido.
- O bitproto 1.3.2 não aceita `-O` para Python e o módulo gerado importa
  `bitprotolib`. O script passou a gerar C e Python separadamente (o Python em
  diretório temporário, para não deixar módulo parcial no pacote) e o runtime
  entrou no `pyproject.toml`; sem reconstruir a imagem, outro ambiente falha no
  import do codec.
- O `send_request()` da GUI mudou de `bool` para `int | None`; todos os
  chamadores do repositório usam o valor como booleano e foram conferidos, mas
  scripts externos que comparem com `is True` precisam de ajuste.
- A primeira execução da suíte completa após D falhou em
  `test_render_architecture`: `bench_link.h` declara `BenchLink` e
  `BenchLinkStore` e o diagrama ainda não as declarava. As classes foram
  adicionadas ao PlantUML, o SVG regerado e a suíte repetida.
- A extração manteve as filas e os atômicos globais em `main.cpp` e o objeto de
  estado da passagem na pilha da task, como antes; a configuração de dependências
  ficou estática (`.bss`). A ordem de passos do laço, as chaves NVS, a ordem dos
  commits e o formato de fio não mudaram.

**Evidências.**

- Build padrão `pio run -e esp32dev` SUCCESS: RAM 29.808 B e flash 335.811 B
  (antes 29.456 e 334.655; +352 B de RAM e +1.156 B de flash), `firmware.bin`
  de 336.208 B. `pio check -e esp32dev` PASSED (clang-tidy e cppcheck, nenhum
  defeito); `ruff check pendulum_bench tests scripts` limpo;
  `clang-format --dry-run --Werror` nos C++ alterados OK;
  `render_architecture.py --check` OK; `regenerate_compiledb.sh` regenerado.
- Perfil de 10 kHz: `PLATFORMIO_BUILD_FLAGS="-D CONTROL_TICK_US=100" pio run -e
  esp32dev` SUCCESS, RAM 29.808 B, flash 335.943 B e `firmware.bin` de 336.352 B;
  o ELF traz `movi a12, 100` imediatamente antes de `esp_timer_start_periodic`.
  Os dois binários e o trecho do ELF ficaram em `.cache/plano-melhoria/integracao/`;
  o build padrão de 500 us foi confirmado ao final.
- Suíte completa: **529 testes OK em 159,080 s** (494 anteriores + 5 de A, 4 de B,
  20 de C e 6 de D). GUI percorrida em 1920x1080, 1366x768, 1366x700, 1280x800 e
  900x650 com `verify_bench_workflows` (`"passed": true`, 32 verificações, placa
  sintética, nenhuma porta física aberta).
- Rajada: harness nativo com os dois ticks gerou 4.000 amostras em 2 s
  (104.000 B = 52.000 B/s, 26 B por quadro); atraso reancorou o prazo em 3.000 us
  e levou a sequência a 6; fila cheia de 16 descartou 24 e deixou a lacuna
  17–40; nova rajada zerou sequência e grade. Sessão sintética: 3.990 quadros,
  2.000 Hz, um trecho contínuo, 0 lacunas e espectro no trecho 1. Evidências em
  `.cache/plano-melhoria/rajada/`.
- Codecs: geração repetida com hashes idênticos (C `787eed80…` e Python
  `ba9d3e61…`); 8 vetores × 3 implementações (referência `struct`, C gerado e
  Python gerado) com bytes iguais em `EncoderTelemetry` (99 B) e
  `BurstTelemetry` (18 B); importação do módulo fora do repositório OK.
  Evidências em `.cache/plano-melhoria/codecs/`.
- Decisões: 41 testes de sessão sem Dear PyGui, 119 de GUI em Xvfb, 29 da ponte e
  5 de alinhamento; matriz de decisão em
  `.cache/plano-melhoria/bench/decision_matrix.txt`. O caso da haste no batente
  prova `ARM` liberado e `ENABLE` recusado pelo limite angular.
- Enlace: `test_bench_link` 5 OK compilando o módulo real,
  `test_balance_persistence` 2 OK e `test_task_watchdog` 4 OK. A independência de
  posição foi provada movendo `configure_task_watchdog` de lugar, repetindo os
  testes e restaurando `main.cpp` com sha256 idêntico.
- Nada foi gravado na placa, nenhum `SAVE` e nenhum ensaio com motor. A
  validação física dos dois perfis e da rajada real está pendente (§5).

### 2.54 04/12/2026 — validação física do firmware novo, recuperação da NVS e perfil de 100 us

**Motivação.** O usuário pediu para testar o firmware do plano de 03/12 na placa
e preservar a calibração. O teste começou por engano na sessão
session-31446853-dbe4-44c0-ac7b-07923b78eb05, aberta em outro workspace. Essa
sessão localizou o projeto Oxebots/ssl_firmware, leu o dump completo da flash às
14:31 e gravou o aplicativo do outro projeto em 0x10000. O dump continha o
firmware do pêndulo (reaction_wheel_ctrl, 23a1767-dirty, aplicativo em 0x10000),
a NVS do namespace pendulum e a tabela de partições; a placa foi recuperada a
partir dele. Antes de qualquer gravação, o dump foi copiado para
.cache/hw-test/2026-12-04-pre-flash/ com hashes.

**O que mudou.**

- **Recuperação.** O dump de 2 MiB (sha256 f98765dd23bcbedd2fc947f6dfec924635be392a46d977666826de4ff4f12d84)
  foi restaurado em 0x0; o app do ssl_firmware foi substituído pelo app novo do
  pêndulo. A tabela de partições do dump é idêntica à do build
  (7f00b6c042a89b15b0cac534f82ed988caf29278ff5700b0c511eb1b5bb7c820).
- **NVS.** A remoção do sufixo de versão em 02/12 (§2.31) fez o firmware novo
  procurar settings, motor_align e balance_adc, mas a placa tinha settings_v11,
  motor_align_v1 e balance_adc_v1; o boot subiu com os valores iniciais e
  torque_constant_unm_a = 0. O registro mais novo de cada chave foi selecionado
  por sequência de página e índice de entrada (settings_v11 de 260 B em 0x3900;
  motor_align_v1 de 24 B em 0x33c0; balance_adc_v1 de 12 B em 0x3a60), as chaves
  foram renomeadas e o CRC de cada entrada recalculado. A NVS migrada (sha256
  ef7a540601e9122e6586118a598c47397d7f0aab5bbe7e39c874cb15d476bf5e) foi gravada
  em 0x9000; o GET confirmou 1 ms/1 ms, LQR de 250 us, telemetria de 10 ms,
  ganhos -592480/-69665/-802, Kt 91888, 7 pares de polos, curvas ADC de 31 pontos
  e balance_adaptation. A calibração completa ficou em
  .cache/hw-test/migrated/calibration_backup.json e CALIBRACAO.md.
- **Alinhamento e SAVE.** O registro motor_align_v1 mais novo estava zerado e é
  rejeitado por MotorCalibration::restore_alignment (pole_pairs < 1); a placa
  subiu desalinhada. O primeiro alinhamento falhou na etapa de retorno (falha 10,
  erro 264) porque a roda não estava livre; o segundo concluiu em 5 s com
  pole_pairs 7, erro 0 e calibrated = 1. O SAVE gravou alinhamento e ajustes; após
  EN/RESET, calibrated = 1 e os 65 campos voltaram iguais aos migrados (só
  read_mode muda de representação entre o JSON e o protocolo).
- **Perfis e rajada.** A rajada bruta a 2 kHz foi capturada com leitura em bloco
  e análise offline. No perfil de 500 us: 4.000 quadros em 1,9996 s, 0 lacunas,
  intervalo médio 500,018 us; os timestamps alternam entre ~429 e ~571 us
  (a grade de 500 us sobre um tick de 500 us). No perfil de 100 us: 4.000 quadros
  em 1,9995 s, 0 lacunas, intervalos de 468 a 534 us, taxa 2.000,0 Hz e espectro
  em um único trecho. A sessão Python da bancada, lendo e decodificando em tempo
  real, perdeu 4,2–5,5% dos quadros nos mesmos ensaios e não formou trecho
  contínuo de 0,25 s.
- **Guarda de amostra.** No perfil de 100 us com aquisição de 1 ms, o LQR de 60 s
  caiu em 2,56 s com falha 4 (SAMPLE_TIMING). A causa provável é a referência I2C
  a 10 Hz, que pode atrasar uma amostra para ~1,5 ms; LqrController::estimate_speed
  rejeitava intervalo acima de 1,5x o período. O limite passou a 2x, o teste
  test_controller foi atualizado (10,000 ms aceito; 10,001 ms recusado) e o
  perfil de 100 us foi recompilado (app sha256
  d75ce5c26a92d8b9461a64a76b6edd37419cfb6abe283acde3dc15dc5dae17b8, 336.336 B,
  RAM 29.808 B, flash 335.939 B, movi a12,100 conferido no ELF).
- **Estado final.** A placa está com o app de 100 us guarda 2x, a NVS migrada e
  o alinhamento gravado; calibrated = 1, motor desarmado e sem falha. O app de
  500 us está salvo em .cache/hw-test/profiles/500us/firmware.bin (sha256
  7914406bd811855c2589ac071fc8bd79d7cb8c50676c5222be8b195072ea2e15) e o app de
  100 us anterior em .cache/hw-test/profiles/100us/firmware.bin. O ensaio de 60 s
  com a guarda 2x não iniciou porque a haste permaneceu em 87,7°; ficou pendente.

**Problemas encontrados e soluções.**

- A sessão fora do workspace gravou o firmware de outro projeto na placa; a
  recuperação usou o dump completo e o procedimento está em 3.33.
- As chaves NVS antigas não são lidas pelo firmware novo; a migração está em
  3.34. O plano afirmava que as chaves não mudaram, o que não era verdade.
- A sessão da bancada perde quadros da rajada a 2 kHz; o diagnóstico está em
  3.35 e a captura bruta é a evidência de aceitação.
- A cadência da rajada de 500 us pela mediana gera falso aviso; ver 3.36.
- A guarda de 1,5x derrubou o LQR no perfil de 100 us; a correção e o teste estão
  em 3.37.
- O controle a 10 kHz perdeu 24 períodos em 20 s ociosos (trabalho máximo
  124 us); ver 3.38.

**Evidências.**

- Backup e migração: .cache/hw-test/2026-12-04-pre-flash/ (dump, NVS, app antigo,
  MANIFEST.md); .cache/hw-test/migrated/ (NVS migrada, calibration_backup.json,
  CALIBRACAO.md); GET pós-migração em .cache/hw-test/pos-nvs/ e pós-SAVE em
  .cache/hw-test/pos-save/.
- Rajada: .cache/hw-test/raw-capture-idle/ (4.000 quadros e analysis.json do
  perfil de 100 us); .cache/hw-test/burst-500us-idle/ e burst-500us-bigread/
  (capturas da sessão, com lacunas); .cache/hw-test/raw-capture-500us-note.md
  (a captura bruta de 500 us foi sobrescrita pela de 100 us) e
  .cache/hw-test/burst-500us-idle/jitter_summary.json.
- LQR: .cache/hw-test/lqr-100us-60s/lqr-oldguard.json (falha 4 em 2,56 s);
  .cache/hw-test/lqr-100us-60s/lqr.json (tentativa com a guarda 2x sem início);
  .cache/hw-test/idle-diag-100us/idle.json (24 períodos perdidos em 20 s).
- Build e testes: pio run com CONTROL_TICK_US=100 após a mudança; pio check
  -e esp32dev PASSED (1 MEDIUM em src/control); suíte completa 529 testes OK;
  testes focados test_controller e test_lqr_continuous 4 OK.


### 2.55 04/12/2026 — captura bruta da rajada e cadência média

**Motivação.** O ensaio físico de §2.54 mostrou dois problemas na bancada: a
sessão em tempo real recebia 3.769–3.829 dos 4.000 quadros da rajada de 2 kHz
(§3.35) e a cadência do perfil de 500 us era calculada pela mediana, que vira
1.770 Hz num sinal bimodal de 429/571 us (§3.36). O firmware estava correto; a
captura e a métrica não.

**O que mudou.**

- **Captura exclusiva.** O passo burst de scripts/bench_control_session.py
  passou a fechar a sessão em tempo real, abrir a porta exclusiva, enviar o
  comando BURST e ler bytes crus com timeout de 1 ms e blocos de 64 KiB;
  a decodificação (FrameDecoder + parse_burst) ocorre depois, como no ensaio de
  aceitação. A sessão é reaberta em seguida, os ajustes são restaurados e o
  motor é desarmado. O caminho sintético continua usando a sessão em memória.
- **Telemetria ligada na captura bruta.** A captura com telemetria ligada
  recebeu 4.000 quadros sem lacuna; desligá-la antes da rajada fez a fila perder
  216 quadros (teste de 04/12). O passo burst de hardware mantém os ajustes
  originais (telemetria como configurada) e não envia o SET com
  telemetry_enabled=0; o caminho sintético continua desligando.
- **Timeout de leitura.** O timeout de 10 ms devolvia o controle ao Python só
  a cada bloco grande; a rajada enchia o buffer do sistema. Com 1 ms, a captura
  bruta recebeu 4.000 quadros em 1,9995 s e 0 lacunas, a 2.000,0 Hz.
- **Cadência média.** _burst_rate passou a usar a média dos intervalos, não a
  mediana; o teste novo com timestamps alternando 429/571 us verifica 2.000 Hz
  e a ausência do aviso de cadência. As lacunas continuam contadas pela
  sequência.
- **Porta da sessão.** BenchSession ganhou a propriedade port e _run registra a
  porta efetivamente aberta, inclusive na descoberta automática; o passo burst
  usa essa porta quando --port não é informado.

**Problemas encontrados e soluções.**

- Desligar a telemetria antes da captura bruta piorou a fila: 216 lacunas contra
  0 com telemetria ligada. Mantive a telemetria ligada no caminho de hardware e
  documentei a diferença.
- O timeout de 10 ms produzia 15 lacunas (telemetria on) e 221 (off); 1 ms
  eliminou as lacunas no ensaio de 04/12.
- O teste com o caminho completo de _capture_burst, sem girar o motor, recebeu
  4.000 quadros, 0 lacunas, um trecho e nenhum aviso; a sessão voltou conectada e
  o DISABLE foi enviado. O giro em si continua sendo o comando MOTOR da sessão,
  mas a captura não depende dele.

**Evidências.**

- .cache/hw-test/test_raw_burst_hw.py: 4.000 quadros, 0 lacunas, 2.000,0 Hz.
- .cache/hw-test/test_raw_burst_hw_on.py: sessão fechada/reaberta com telemetria
  ligada, 4.000 quadros, 0 lacunas.
- .cache/hw-test/test_capture_burst_path.py e capture-burst-path.log: caminho
  completo de _capture_burst sem giro, 4.000 quadros, 0 lacunas, um trecho,
  actions BURST, sessão conectada.
- .cache/hw-test/test_raw_burst_hw_off2.py: telemetria desligada, 3.780 quadros
  e 216 lacunas (contraexemplo preservado).
- Testes: test_bench_control_session 20 OK (inclui o caso bimodal 429/571 e a
  captura crua de 4.000 quadros); test_session 61 OK em conjunto; ruff limpo;
  suíte completa 531 testes OK.

### 2.56 04/12/2026 — curvas da GUI: bruto x filtrado e velocidade do controle

**Motivação.** O usuário relatou oscilação na estabilização e enviou duas capturas
da GUI em 1920x1080. As imagens mostram a faixa Haste/Motor com as curvas Antes
e Após, a leitura analógica, IIR ordem 3, cortes de 20/10 Hz, 14 V e aquisição
1/1 ms. A curva Antes é a leitura bruta do encoder; a Após da haste é o ângulo
filtrado que o controle usa. No motor, porém, a curva Após era a derivada da
posição filtrada, não a velocidade estimada e filtrada publicada pelo
ControlStatus; a derivada preserva o degrau de quantização do AS5600 e os picos
de ±30 rad/s que aparecem no gráfico. A velocidade que o LQR realmente usa é a
do estimador, filtrada no cutoff de rate (5/10 Hz), mostrada no painel
(`ω roda rel` ≈ −3,5 rad/s). A curva bruta também estava ligada por padrão.

**O que mudou.**

- **Dados.** `plot_data.control_speed_data()` monta a série a partir de
  `ControlStatus.wheel_speed_urad_s`; `curves_data()` aceita
  `control_history` e usa essa série na fonte `filtered` do motor. As fontes
  bruta e I2C continuam derivando a velocidade dos ângulos, e a chamada sem
  histórico de controle mantém o caminho antigo.
- **GUI.** `BenchWindow` ganhou um deque `control_history` a 20 Hz, alimentado
  pelo evento `control`; `refresh_curves()` passa só os pontos da janela
  visível. O histórico é limpo na troca de ajustes, no reset da placa, no botão
  Limpar histórico, na volta de tempo e na conexão encerrada.
- **Padrão de exibição.** A curva bruta passou a ficar desligada por padrão;
  a Após e a I2C continuam ligadas. Um tooltip explica que Antes é a leitura
  bruta e que o controle usa Após.
- **Testes.** `test_plot_data` cobre a série do ControlStatus e o fallback;
  os testes da GUI que conferem a curva bruta agora a habilitam explicitamente,
  e o teste de eixos verifica o padrão bruto desligado.

**Problemas encontrados e soluções.**

- A confusão vinha de duas curvas com nomes curtos (Antes/Após) e da velocidade
  derivada da posição, que não é a velocidade do controle. A correção separa
  explicitamente a leitura bruta (diagnóstico) da série filtrada que fecha a
  malha.
- O ControlStatus chega a 20 Hz, enquanto a telemetria chega a 100 Hz; a curva
  Após do motor fica com 20 Hz. A série filtrada do ângulo continua a 100 Hz.
  A chamada sem ControlStatus mantém a derivada, necessária para os testes e
  para o trecho anterior ao primeiro quadro de controle.
- As configurações ativas continuam sendo as recuperadas (IIR ordem 3, rate
  5/10 Hz), diferentes da configuração recomendada no manual (ordem 1,
  10/20 Hz). Se a curva Após do ângulo ainda oscilar fisicamente, o próximo
  passo é aplicar essa combinação, o que exige SET e realinhamento; o ensaio de
  60 s com a guarda 2x também continua pendente.

**Evidências.**

- `test_gui`: 119 testes OK; `test_plot_data`: 11 OK; suíte completa 532
  testes OK.
- `scripts/verify_bench_workflows` sintético: `passed: true` nas cinco
  resoluções (1920x1080, 1366x768, 1366x700, 1280x800, 900x650), sem rolagem
  horizontal, sem estouro de texto e com os gráficos preservados; capturas em
  .cache/hw-test/gui-oscillation/.
- As duas capturas do usuário mostram o painel `ω roda rel` ≈ −3,5 rad/s e
  a curva bruta com os picos de quantização; a curva Após do motor passa a usar
  esse valor filtrado.

### 2.57 04/12/2026 — adaptação de equilíbrio configurável até 1 s / 3°/s

**Motivação.** O usuário queria convergência em até 1 s mantendo o equilíbrio
de 2,19° e, depois do ensaio, pediu para deixar a janela e o rate da adaptação
como parâmetros configuráveis. O valor ativo fica em 1 s e 3°/s por enquanto;
outros valores serão testados pela GUI.

**O que mudou.**

- **Limites.** `balance_adaptation_time_ms` passou de 5000..120000 para
  1000..120000 e `balance_max_rate_mdeg_s` de 1..200 para 1..3000, no
  firmware (`src/config/bench_settings.cpp`) e na bancada
  (`pendulum_bench/settings.py`). Os passos da GUI já permitem 0,1 s e
  0,001°/s.
- **App.** O perfil de 100 us foi recompilado e gravado (app sha256
  a721c9d37043c87c69beb0be31409d7a72dafef8f8041aa8ad5eeea999b72581, 336.336 B,
  `movi a12,100`). O filtro IIR ordem 3/rate 5-10 Hz e os ganhos não mudaram.
- **Ativo.** O `SET` pela ponte deixou `balance_adaptation_time_ms=1000` e
  `balance_max_rate_mdeg_s=3000`; `calibrated=1`, controle desarmado. A NVS
  ainda tem 5 s/200; um reset volta a esse valor, e um SAVE só deve ser feito
  quando o usuário quiser persistir.

**Problemas encontrados e soluções.**

- O ensaio de 1 s/3°/s moveu a referência de 1,80° para -0,77° em ~6 s e depois
  para 2,16°; a roda chegou a -2,1 rad/s. O equilíbrio de 2,19° não foi
  preservado durante o transitório. A adaptação é o modo lento, mas acelerá-la
  para 3°/s a torna agressiva; 5 s/0,2°/s era estável.
- O usuário decidiu manter 1 s/3°/s como valor configurável e testar outros
  pontos quando pertinente. Não houve `SAVE`; o estado ativo é volátil.
- A referência ficou em -0,845° após o ensaio; o controle foi desarmado.

**Evidências.**

- Testes de ajustes: `test_setting_limits`, `test_settings_view` e
  `test_balance_adaptation` — 17 OK.
- Ensaio: .cache/hw-test/live/push-adapt1s.json; status ativo 1000/3000; app
  .cache/hw-test/profiles/100us-adapt1s/firmware.bin.
- Placa desarmada, `calibrated=1`, sem falha; a GUI está aberta com o valor
  ativo.

### 2.58 04/12/2026 — peso externo: saturação do deslocamento da adaptação

**Motivação.** O usuário adicionou um peso externo para verificar a convergência
do equilíbrio adaptativo. O motor ficou em giro contínuo (~26 rad/s) e a
referência não convergiu para o novo ponto.

**Diagnóstico.** O ajuste ativo `balance_max_offset_mdeg` era **2000** (2°) e o
status mostrou `balance.phase = 4` (limite do ajuste), referência em −2,0°,
roda em 26,19 rad/s e ângulo em −3,95°. O peso externo pede cerca de 4° de
deslocamento; a referência saturou em 2° e parou. O filtro (IIR ordem 3,
5/10 Hz) e os ganhos não são a causa.

**Correção.** O ativo foi elevado para **5000 mdeg (5°)**, que é o limite atual do
código, com 1 s/3°/s; o controle foi desarmado (calibrated=1) e o ensaio com o
peso ficou pendente. Se 5° não bastar, o limite do código precisa subir para
15000 mdeg (15°) e o perfil de 100 us ser recompilado.

**Evidências.** Status com phase 4; referência −2,0°; roda 26,19 rad/s; ativo
5000/1000/3000; app a721c9d3…; placa desarmada; ajustes do filtro e ganhos
inalterados.

### 2.59 04/12/2026 — LQR para na primeira leitura inválida em I2C

**Motivação.** Com a aquisição em I2C e o LQR ativo, o controle estabilizava por
alguns segundos e parava com “Controle interrompido: amostra inválida” (falha
1). O `control_status` confirmou `fault=1`; as leituras seguintes voltavam
válidas e o restante da bancada continuava funcionando.

**Diagnóstico.** `LqrController::update` latcheava `INVALID_SAMPLE` na primeira
amostra inválida, enquanto o `MotorController` já descartava até duas leituras
perdidas por encoder (`max_skipped_samples = 3`). A amostra que derrubava o LQR
durava menos que o período de telemetria (10 ms): a captura de 614 quadros a
100 Hz em torno da falha não continha nenhuma amostra inválida. No ensaio de
captura, a falha ocorreu em menos de 50 ms após o ENABLE, com a ponte energizada
(corrente q ≈ −0,5 A). A origem física é compatível com uma transação I2C
perdida quando o PWM começa a chavear; a leitura seguinte já volta válida. O
código não distinguia essa transitória de uma falha persistente.

**Correção.** O LQR passou a tolerar até duas leituras perdidas consecutivas por
encoder, como o `MotorController`: conta apenas amostras com carimbo novo,
reinicia a estimação de velocidade e mantém o último torque; a terceira amostra
inválida consecutiva encerra com a falha. A ordem de `check_samples` passou a
conferir a idade antes da validade, para que uma leitura inválida que deixou de
ser publicada encerre como `STALE_SAMPLE`, não como transitória. Uma troca de
`read_mode` com o controle ligado continua sendo falha imediata.
`reset_estimation()` reúne a limpeza que estava repetida.

**Problemas encontrados e soluções.** Os testes existentes afirmavam o latch
imediato; foram atualizados para o novo contrato (uma leitura perdida mantém o
controle; a terceira consecutiva encerra; amostra inválida e velha encerra como
`STALE_SAMPLE`; troca de modo encerra na hora). A suíte completa (532 testes)
ficou com 21 falhas e 1 erro de um ajuste pendente em
`settings_view.form_to_settings` (`balance_max_offset_mdeg` virou o próprio
`pendulum_limit_mdeg`), que conflita com testes antigos; não é regressão desta
correção. A gravação do app novo exigiu
modo de download manual (BOOT+RESET) e RESET no fim, porque o reset automático
por RTS não reiniciou a placa. O ensaio físico de 60 s não foi concluído: a
haste ficou em 86,5° e o ENABLE exige ±15°, então nenhuma amostra nova foi
coletada com o LQR ativo. A validação física fica pendente.

**Evidências.**

- `src/control/LqrController.{h,cpp}`, `tests/test_controller.cpp` e
  `tests/test_lqr_continuous.cpp`.
- `.cache/hw-test/i2c-fault-capture/capture.json`: 614 quadros, 0 inválidos;
  `fault=1` em 4.355.240.899 us, `enabled=0`, `state_ready=0`, corrente q
  −509 mA.
- Build 100 us: `.pio/build/esp32dev/firmware.bin`, sha256
  `57d86ceb9537b0bb70a982e0e3a3002923cfb8043c81458aa0eeae201e59aa53`,
  337.088 B, RAM 29.808 B, flash 336.691 B, `movi a12,100` conferido.
- Gravação manual: bootloader, partições e app com hashes verificados pelo
  esptool; após RESET, a placa responde em I2C com `fault=0`, `calibrated=1`,
  `state_ready=1` e EN baixo.
- Testes focados: `test_controller` e `test_lqr_continuous` 4 OK;
  `test_balance_adaptation` 3 OK; `pio check -e esp32dev` PASSED (1 MEDIUM em
  `src/control`, pré-existente).

### 2.60 04/12/2026 — confirmação da gravação automática do desvio ADC↔I2C

**Motivação.** O usuário relatou que o alinhamento entre a leitura I2C e a
analógica da haste não parecia persistente e suspeitou que a calibração não
estava sendo gravada na NVS. Na figura do ângulo, a curva I2C (verde) aparecia
deslocada da leitura analógica filtrada (azul). A calibração existente é o botão
**Alinhar ao I2C e salvar**, que desloca mínimo e máximo do ADC pela diferença
média medida com a haste parada.

**Diagnóstico.** O ensaio na placa mostrou que o firmware grava: a calibração
com a haste parada aplicou os extremos de 0,354/2,989 V para 0,358/2,993 V e,
depois de um EN/RESET, a placa voltou com 0,358/2,993 V lidos da NVS, sem
nenhum **Salvar na placa**. A origem da dúvida era a interface. O firmware grava
a calibração automaticamente (o comando leva `save=1`) e só publica o estado
`APPLIED` depois do commit; mas a sessão tratava `APPLIED` apenas como
aplicação, não marcava o conjunto ativo como salvo e o aviso continuava em
"Confirmado na placa; persistência ainda não confirmada nesta sessão". O caminho
de gravação automática também não tinha teste de regressão na sessão nem na GUI.

**O que mudou.** `pendulum_bench/session.py`: a sessão registra o pedido de
calibração com gravação e, ao receber `APPLIED`, marca o conjunto ativo como
salvo — é o contrato do firmware, que só publica esse estado após
`confirm_applied()` com o resultado do commit na NVS. O registro é descartado
em pedido rejeitado, timeout, cancelamento, reinício da placa e desconexão, para
um `APPLIED` posterior não confirmar uma gravação que não ocorreu.
`pendulum_bench/control.py`: o resumo do modo desvio ADC↔I2C deixa de mostrar
cobertura angular (o valor é sempre 0 nesse modo) e passa a descrever a coleta e
a aplicação. `pendulum_bench/gui.py`: no estado aplicado desse modo, a mensagem
acrescenta "Ajustes gravados na placa", pois o botão da haste sempre pede a
gravação. Regressões novas em `tests/test_session.py` (aplicado com gravação
confirma a persistência; sem gravação, com falha ou com pedido rejeitado não
confirma) e em `tests/test_gui.py` (o aviso passa a dizer "salvo na placa nesta
sessão" ao fim do alinhamento).

**Problemas encontrados e soluções.** O firmware publica o STATUS com o
conjunto calculado antes do quadro de calibração, então a sessão pode marcar o
conjunto ativo como salvo ao receber `APPLIED` sem um `GET` extra. O
`form_to_settings` da bancada deriva `balance_max_offset_mdeg` de
`pendulum_limit_mdeg` (refatoração pendente, §2.59); o teste novo da GUI usa a
mesma convenção para não acusar edição local. O desvio estático é um
deslocamento rígido: zera a diferença na pose calibrada, mas o resíduo local da
curva do ADC pode reaparecer em outras poses. No ensaio, calibrar perto da
vertical deixou +0,4° no batente; calibrar no batente deixou o desvio médio em
−0,001° ali. Para o alinhamento ao longo do curso, a rotina indicada continua
sendo **Calibrar e salvar** (varredura) e **Refinar perto do centro**.

**Evidências.**

- Ensaio na placa (04/12, 21h40–22h45): calibração do desvio com a haste parada
  no batente sem `SAVE` manual mudou os extremos para 0,358/2,993 V
  (`state=APPLIED`, 468 amostras, `error=0`); após EN/RESET,
  `active_settings` voltou em 0,358/2,993 V com `saved_settings` ainda nulo na
  sessão, `calibrated=1`, `fault=0` e motor desabilitado.
- Desvio medido com a haste parada a 86,5° depois da calibração: 600 amostras
  com média −0,001° e desvio-padrão 0,42°; antes da calibração no batente o
  desvio médio era +0,41°.
- `tests/test_session.py`: 45 testes OK. Teste novo de
  `tests/test_gui.py` OK. `ruff check pendulum_bench tests scripts` OK.
- Suíte completa no devcontainer (Xvfb 1920x1080): 537 testes em 315 s, com as
  mesmas 21 falhas conhecidas do ajuste pendente de
  `settings_view.form_to_settings` (`balance_max_offset_mdeg`) descritas em
  §2.59; nenhuma falha nova.
- A correção é só da bancada (Python); nenhum firmware foi recompilado ou
  gravado. A GUI em execução precisa ser reiniciada para carregar o aviso novo.

**Nota (04/12/2026, §2.61).** A gravação automática da calibração foi removida
a pedido do usuário: a calibração agora só aplica na RAM e a NVS é gravada
exclusivamente pelo botão único, renomeado para **Gravar ajustes na placa**.

### 2.61 04/12/2026 — calibração da curva volta a coletar e incorpora o alinhamento I2C

**Motivação.** O usuário relatou que **Calibrar e salvar** não funcionava: o
painel ficava em "Coletando volta completa do encoder da haste: 0% · 0° · 0
amostras" e a rotina terminava em erro. Pediu também para incorporar o
alinhamento I2C à rotina de calibração, renomear as rotinas sem a palavra
"salvar" e deixar a gravação na NVS exclusivamente com o botão global, também
renomeado.

**Diagnóstico.** A placa respondeu `mode=0`, `state=4` (ERROR), `error=263`
(`ESP_ERR_TIMEOUT`) e **0 amostras**. Na aquisição analógica de 1 ms a
referência I2C de comparação é lida fora do passe a 10 Hz; a amostra carrega
referência com até ~90 ms de atraso (medido 89,7 ms), mas
`EncoderCalibration::add_curve()` rejeita amostras com
`|time_us − i2c_time_us| > 5 ms`. Todas as amostras eram descartadas e a
coleta expirava em 90 s. As rotinas também gravavam sozinhas: calibração do
encoder (`save=1`), calibração do LQR (`SAVE` ao fim da validação) e
alinhamento do motor (SET+SAVE automáticos ao concluir a etapa 5).

**O que mudou.** Firmware: a aquisição força uma leitura fresca da referência
I2C do encoder em calibração antes de cada amostra
(`AS5600_driver::service_reference(..., force=true)`), com o motor desarmado;
o custo extra (~0,4 ms por passe) existe só durante a coleta. O comando de
calibração perdeu o campo `save` (bitproto regenerado; quadro de 9 para 8
bytes) e o modo separado de desvio ADC↔I2C foi removido. O cálculo da volta
completa passou a incorporar o alinhamento rígido contra o I2C: além da reta e
das 31 correções, o resíduo médio angular do conjunto desloca mínimo e máximo
pela mesma tensão — o mesmo princípio do antigo ajuste estático, agora medido
ao longo de toda a varredura. Bancada: botões **Calibrar encoder do motor**,
**Calibrar encoder da haste** e **Refinar perto do centro**; o botão separado
de alinhamento foi removido; o botão global virou **Gravar ajustes na placa** e
é a única gravação na NVS. A calibração do LQR aplica os ganhos validados por
SET e termina sem SAVE; o alinhamento do motor não dispara mais SET+SAVE ao
concluir a etapa 5. As mensagens lembram de usar **Gravar ajustes na placa**.

**Problemas encontrados e soluções.** A referência precisa ser renovada *antes*
da amostra; renovar depois não serve porque a leitura já usou o cache. O
`form_to_settings` continua derivando `balance_max_offset_mdeg` de
`pendulum_limit_mdeg` (refatoração pendente, §2.59), então a suíte mantém as
falhas antigas desse ajuste, sem relação com esta mudança. A varredura de 180°
continua sendo o caso da volta completa; o refinamento central segue local e
não altera extremos.

**Evidências.**

- Bitproto regenerado pelo mesmo script: `EncoderCalibrationCommand` de 9 para
  8 bytes (`BYTES_LENGTH_ENCODER_CALIBRATION_COMMAND 8`), codecs C e Python
  atualizados; modo de calibração aceita 0 (volta completa) e 1 (refino central).
- Build `esp32dev` com `-D CONTROL_TICK_US=100`: SUCCESS, RAM 27.472 B, flash
  331.975 B, `firmware.bin` 332.384 B, sha256
  `7f1c0d222a02dc9448738b81a80e984a15cc6aca642bffbe7657148fd641b07f`
  (o binário embute data/hora do build no app descriptor; cada recompilação
  muda o hash); desmontagem confirma `movi a12,100` antes de
  `esp_timer_start_periodic`. Cópia pronta para gravar em
  `.cache/hw-test/profiles/calib-i2c-100us/` (bootloader, partições e app) e
  script `.cache/hw-test/flash_calib_i2c.sh`.
- `pio check -e esp32dev`: PASSED (só o MEDIUM pré-existente em
  `LqrController.cpp:172`).
- Testes: `test_encoder_calibration`, `test_serial_commands`,
  `test_serial_protocol`, `test_bench_link` (cenário novo: calibração não
  escreve na NVS), `test_session`, `test_lqr_calibration` (sem SAVE
  automático) e `test_firmware_services` (leitura forçada da referência) OK.
  Suíte completa: 532 testes em 215 s, com as mesmas 21 falhas conhecidas do
  ajuste pendente de `settings_view.form_to_settings`
  (`balance_max_offset_mdeg`, §2.59); nenhuma falha nova.
- `python -m scripts.verify_bench_workflows` nos cinco tamanhos: `passed:
  true`, sem rolagem horizontal nem texto vazando com os rótulos novos.
- Estado após a gravação (confirmado em 04/12, 00h37): o firmware de §2.61 foi
  gravado na placa e os rótulos novos apareceram; a calibração da haste coletou
  **16.128 amostras em 164°**, provando na bancada a correção da referência I2C.
  A coleta ainda não fechava por causa do percurso exigido de 180°, impossível
  com o anteparo; tratado em §2.62.

### 2.62 04/12/2026 — calibração da haste conclui sem os 180° e ganha botão de conclusão

**Motivação.** Com o firmware de §2.61 na placa, a coleta da haste passou a
andar, mas ficava presa em **99% · 164° · 16.128 amostras** e terminava em erro
após 90 s. O usuário lembrou que o anteparo mecânico impede percorrer 180° e
pediu um botão para concluir a calibração manualmente.

**Diagnóstico.** `curve_ready_full()` exigia percurso real de
`π − 2π/4096` (≈179,9°) para a haste. Os batentes limitam o curso a cerca de
172°, então a coleta nunca ficava pronta mesmo com 16 posições e cobertura
acima de 162° (0,45 da volta): permanecia coletando até o timeout. A cobertura
mínima do ajuste já garante que a haste percorreu a mesma fração angular; o
critério de 180° era impossível na bancada.

**O que mudou.** Firmware: para a haste o percurso exigido passou a ser a mesma
fração coberta pelo ajuste (0,45 → 162°), alcançável até o anteparo. O campo do
comando de calibração foi renomeado de `start` para `action` (mesmo byte no
fio), com 0 = cancelar, 1 = iniciar e 2 = **concluir agora**: a aquisição fecha a
coleta no próximo passe se a cobertura mínima já foi atingida; caso contrário
recusa com `ESP_ERR_INVALID_RESPONSE`. Bancada: cada coluna de encoder ganhou o
botão **Concluir calibração**, habilitado enquanto aquela coleta está em
andamento; se a cobertura ainda for insuficiente, o status informa que a
varredura precisa continuar. Os textos que pediam 180° passaram a citar o curso
até o anteparo e o botão de conclusão.

**Problemas encontrados e soluções.** A conclusão manual usa a mesma cobertura
mínima do cálculo automático, para não extrapolar a curva com uma varredura
curta. Como o critério automático também ficou alcançável, a rotina em geral
fecha sozinha perto do batente; o botão mantém o controle explícito quando o
operador quiser encerrar antes. O codec do bitproto foi regenerado com o campo
renomeado e os testes de protocolo passaram a cobrir as três ações.

**Evidências.**

- `tests/test_encoder_calibration`: casos novos de conclusão com curso
  alcançável (170°/179° de varredura, sem 180°) e de recusa por cobertura
  insuficiente; `test_serial_commands`/`test_serial_protocol` cobrem ação 2 e
  rejeitam 3; `test_gui` cobre o botão habilitado, o envio da ação 2 e o
  desligamento ao concluir.
- Build `esp32dev` com `-D CONTROL_TICK_US=100`: SUCCESS, flash 332.091 B,
  `firmware.bin` 332.496 B, sha256
  `6ac5264b1b12f6e59e022af28779b0de59c296bba73d758d5f2c48c379092349`,
  `movi a12,100` conferido. Cópia em
  `.cache/hw-test/profiles/calib-i2c-100us/` e script
  `.cache/hw-test/flash_calib_i2c.sh`.
- Suíte completa: 533 testes em 151 s, com as mesmas 21 falhas conhecidas do
  ajuste pendente de `settings_view.form_to_settings`
  (`balance_max_offset_mdeg`, §2.59); nenhuma falha nova.
- Ensaio na placa (gravar este firmware, varrer até o anteparo, ver a coleta
  fechar ou usar **Concluir calibração** e conferir que nada foi para a NVS)
  ficou pendente do modo de download manual no fim da sessão.

### 2.63 05/12/2026 — conclusão da calibração com margem de cobertura na interface

**Motivação.** Depois de gravar o firmware de §2.62, o usuário iniciou a
calibração da haste, varreu o curso e clicou em **Concluir calibração** quando a
interface mostrava **162°**. A placa respondeu "cobertura insuficiente para
concluir ou curva rejeitada" (`state=4`, `error=0x108`) e a coleta foi
encerrada.

**Diagnóstico.** O status da placa confirmou `coverage_deg=162` no clique, mas o
critério do firmware é `fração ≥ 0,45` da volta (162,0°) e a interface arredonda
a cobertura para inteiro. O valor exibido em 162° podia corresponder a uma fração
interna logo abaixo de 0,45; a conclusão então falhava e abortava a coleta, sem
dar ao operador a chance de continuar varrendo.

**O que mudou (só bancada; nenhum firmware regravado).** O botão **Concluir
calibração** passou a enviar a ação 2 somente com cobertura de **163°** (margem
de 1° sobre o limiar de 0,45, suficiente contra o arredondamento). Abaixo disso
ele não envia nada: a mensagem informa quantos graus faltam e que a coleta
conclui sozinha ao atingir o mínimo, sem encerrar a coleta. O botão só é
oferecido para a volta completa (o refino central fecha pela cobertura local) e
o texto da coleta mostra o mínimo exigido. O status de falha 0x108 continua
explicando que a cobertura foi insuficiente ou a curva foi rejeitada.

**Problemas encontrados e soluções.** O limiar interno é uma fração, mas a
interface publica graus inteiros; comparar o número arredondado com um limiar
também arredondado fazia o clique falhar por uma fração de grau. A margem de 1°
resolve sem afrouxar o critério de qualidade do ajuste. A conclusão manual
continua usando a mesma cobertura mínima do cálculo automático.

**Evidências.**

- Placa: `calibration.state=4`, `progress=99`, `coverage_deg=162`,
  `samples=8866`, `error=0x108` no clique; extremos persistidos seguem
  0,358/2,993 V.
- Testes novos em `tests/test_gui.py`: clique adiantado não envia comando,
  informa "Faltam N° ... continue varrendo" e mantém a coleta ativa; conclusão
  com 163+° envia a ação 2; o botão fica desabilitado no refino central.
- `scripts.verify_bench_workflows` nos cinco tamanhos: `passed: true`, sem
  rolagem horizontal nem texto vazando com o botão novo.
- `tests.test_gui`: 122 testes, com as mesmas 16 falhas conhecidas do ajuste
  pendente de `balance_max_offset_mdeg`; nenhuma falha nova. Suíte completa:
  535 testes em 258 s, com as mesmas 21 falhas conhecidas desse ajuste; nenhuma
  falha nova.
- A GUI foi reiniciada com a correção (Python apenas; nenhum firmware regravado)
  e reconectou à placa: modo ANALOG, extremos persistidos 0,358/2,993 V,
  `calibrated=1`, ponte desligada. A falha 5 exibida é resíduo do controle da
  tentativa anterior e sai com **Parar motor**.

**Nota (05/12/2026, §2.64).** Os limiares foram revistos com a captura real: a
cobertura exigida da haste passou a 0,44 (158,4°), a interface só envia a
conclusão com 160° exibidos e a guarda de velocidade da varredura subiu para
2,5 rad/s com a referência I2C fresca.

### 2.64 05/12/2026 — calibração da haste conclui com a varredura real da bancada

**Motivação.** Mesmo com o firmware de §2.62, a conclusão manual continuava
sendo recusada com `0x108` e a coleta automática não fechava, embora a
interface mostrasse cobertura acima de 163°. Era preciso descobrir qual critério
interno rejeitava o conjunto.

**Diagnóstico.** Capturei a telemetria real da varredura pela ponte da GUI e
depois em modo dedicado com telemetria de 2 ms (`.cache/hw-test/calib-finish/`).
Com a referência I2C fresca (idade 0,46–0,77 ms, como esperado após §2.61), a
varredura manual do operador tinha mediana de 0,56 rad/s, p99 de 1,66 e pico de
2,06 rad/s. Três problemas apareceram:
- a guarda de velocidade de 1 rad/s descartava ~23% das amostras da varredura;
- o percurso era somado **depois** dessa guarda, então o descarte encolhia o
  curso medido para ~88° com a haste percorrendo 173,8°;
- a cobertura máxima alcançável (janela de fração 0,03..0,97 + médias dos
  setores) ficava em ~0,4496 (161,9°), logo abaixo do limiar de 0,45 (162,0°),
  por isso a conclusão era recusada por 0,13°.
Um replay nativo com os dados capturados reproduziu exatamente a recusa; com as
mudanças abaixo ele passou a fechar em `calculate_curve = 0x0`.

**O que mudou.** No firmware: o percurso passou a somar toda amostra com
intervalo válido, inclusive as descartadas pela guarda de velocidade (a haste
andou naquele trecho); o limite de velocidade subiu de 1,0 para 2,5 rad/s,
justificado pela referência I2C fresca durante a calibração, que mantém a
compensação de instante válida; e a cobertura exigida para a haste caiu para
**0,44 da volta (158,4°)**, com o mesmo valor no requisito de percurso e no
progresso. Na bancada, o botão **Concluir calibração** só envia a ação 2 com
cobertura exibida de **160°** ou mais (margem de ~1,6° sobre o limiar interno).

**Problemas encontrados e soluções.** A primeira captura falhou porque havia
duas instâncias da GUI: uma antiga dona da ponte do agente (sem serial) e a nova
dona da serial (sem ponte). Limpei as instâncias e reabri uma única GUI gravando
CSV. A telemetria pela ponte chega a ~150 Hz (a serial não sustenta 500 Hz de
quadros), então gerei uma série densa de 1,5 ms por interpolação para exercitar a
classe real `EncoderCalibration` no host. Os scripts e a captura ficaram em
`.cache/hw-test/calib-finish/`.

**Evidências.** Ensaio na placa com o firmware final (sha256
`407dad8d8589f09317845ef16804512d880e23d14748357af5a4b2e5cd730d3e`,
perfil 100 us):
- a calibração da haste fechou **sozinha**, sem clique: `state=3` (APPLIED),
  `coverage_deg=158`, 4.992 amostras, `error=0`;
- os extremos passaram de 358/2.993 V para 404/2.994 V **na RAM**, com
  `saved_settings` ainda nulo; só depois de **Gravar ajustes na placa** o
  conjunto salvo passou a 404/2.994 V;
- houve duas varreduras de validação (407/2.995 V e 404/2.994 V), ambas
  concluídas automaticamente em 158°;
- replay nativo: `calculate_curve = 0x0`, percurso 172–174°, cobertura 158–162°;
- após EN/RESET, a placa voltou com os extremos **404/2.994 V** lidos da NVS
  (`saved_settings` nulo na sessão nova), `calibrated=1`, `fault=0`,
  confirmando que só o botão de gravar persistiu.
- `tests/test_encoder_calibration` cobre varredura a 2,0 rad/s aceita e a
  3,0 rad/s recusada. `pio check -e esp32dev`: PASSED (só o MEDIUM
  pré-existente). `ruff`: OK. Suíte completa: 535 testes, com as mesmas 21
  falhas conhecidas do ajuste pendente `balance_max_offset_mdeg`; o teste de
  Ctrl+C do X11 falhou na rodada cheia por concorrência e passou isolado.
- Nenhuma amostra foi gravada fora do botão: a calibração mudou só a RAM
  (404/2.994 V ativos, salvos nulos) e a NVS só mudou após **Gravar ajustes na
  placa**.

### 2.65 05/12/2026 — tema claro/escuro automático, ícone do pêndulo e nome "bench"

**Motivação.** O GUI tinha apenas tema escuro. O pedido foi um tema claro, uma
paleta clara/escura e troca automática conforme o tema do sistema; além disso, um
ícone de pêndulo e o nome de aplicação **bench** na janela/dock.

**Mudança.**
- `pendulum_bench/bench_theme.py` foi reescrito com as paletas `DARK` e
  `LIGHT` usando os mesmos tokens semânticos. Os tokens são listas mutáveis, então
  os nomes já importados por `gui.py`, `twin_view.py` e `twin_panel.py`
  acompanham a troca sem recarregar módulos. O tema global é recriado e os temas
  locais (rotina, curvas, busca, parada) são reconstruídos.
- Slots que o ImGui herdaria do estilo escuro padrão passaram a ser explícitos no
  tema: `ChildBg`, `MenuBarBg`, `TitleBg*`, `TabDimmed*`,
  `TabUnfocused*`, `TableRowBg/Alt`, `TextSelectedBg`,
  `DragDropTarget`, `SeparatorHovered/Active`, `ResizeGrip*`,
  `TreeLines`, `InputTextCursor` e `ModalWindowDimBg`.
- Detecção do sistema em `detect_system_theme()`: variável
  `PENDULUM_BENCH_THEME` (teste), arquivo-ponte `.cache/system_theme.json`
  (válido por 20 s), `gsettings` quando existe, `settings.ini` do GTK,
  `Net/ThemeName` do XSETTINGS lido por ctypes e, sem fonte, escuro.
- Troca ao vivo: `BenchWindow.poll_system_theme()` verifica a fonte a cada
  1,5 s; `apply_theme()` recria temas, remapeia as cores explícitas dos itens e
  marca os gráficos para redesenho.
- O container não enxerga o dconf/portal do host (sem `gsettings`, sem
  `DBUS_SESSION_BUS_ADDRESS`, XSETTINGS só tem `Net/ThemeName`). A ponte
  `scripts/system_theme_bridge.py` roda no host e espelha
  `color-scheme`/`gtk-theme` a cada segundo no workspace compartilhado; o GUI
  lê o arquivo. Sem a ponte, os fallbacks locais continuam valendo.
- Ícone: `pendulum_bench/bench_icon.py` desenha o pêndulo (RGBA com
  supersampling), grava `_NET_WM_ICON` (64 e 128) e `WM_CLASS=bench/Bench` na
  janela via ctypes/X11. `scripts/generate_bench_icon.py` materializa
  `assets/bench_icon_64.png` e `assets/bench_icon_128.png`.
- Janela: `APP_TITLE = "bench — bancada do pêndulo"`, rótulo interno
  `bench`; o nome antigo `pendulum_bench` sai do título.
- Testes: `tests/test_bench_theme.py` (paletas e contraste, detecção,
  ponte, XSETTINGS, ícone/PNG), teste de troca ao vivo e de
  `poll_system_theme` em `test_gui.py`; a expectativa de cor do estado I2C
  agora usa a paleta ativa em vez de literal.

**Problemas encontrados e soluções.**
- O container não tem acesso à sessão do host: sem `gsettings`/`dconf`, e o
  XSETTINGS do mutter não publica `color-scheme`. A ponte por arquivo resolveu
  sem alterar a imagem do container; a detecção local fica como rede de segurança.
- A primeira versão do tema claro deixou painéis escuros e rótulos invisíveis
  porque `ChildBg`, abas e linhas de tabela herdavam o estilo escuro do ImGui;
  os slots acima tornaram o claro completo.
- Na troca ao vivo alguns textos ficaram quase transparentes: o
  `configure_item` espera alfa em 0..255, mas a configuração devolve 0..1; a
  conversão passou a usar bytes e o teste confere `alpha == 1.0`.
- `pkill -f` com o caminho da ponte casou com a própria linha de comando e
  derrubou o shell duas vezes durante as capturas; a captura passou a usar um
  padrão ancorado e a evitar `pkill`.

**Evidências.**
- Capturas em `.cache/theme/final_light.png` e
  `.cache/theme/final_dark.png` (1180×880) com os dois temas completos;
  `final_light_return.png` mostra o retorno automático ao religar a ponte.
- A janela real responde `xprop`: `WM_CLASS(STRING) = "bench", "Bench"`,
  `_NET_WM_ICON(CARDINAL) Icon (64 x 64)` e título
  `bench — bancada do pêndulo`.
- Ponte ativa no host (pid anotado no `.cache/theme/`), atualizando
  `.cache/system_theme.json`; estado atual detectado: claro
  (`color-scheme=default`, tema `Yaru`).
- `ruff check pendulum_bench tests scripts`: All checks passed.
  `tests.test_bench_theme`: 10 testes OK; `tests.test_gui_startup`: 4 OK.
- `tests.test_gui`: 124 testes, 15 falhas + 1 erro — exatamente o conjunto
  conhecido do ajuste pendente `balance_max_offset_mdeg`, sem falhas novas de
  tema, ícone ou título.
- Suíte completa: **547 testes, 21 falhas + 3 erros**. As 21 falhas são as
  conhecidas do ajuste pendente; os 3 erros são de ambiente e passam isolados
  (§3.49): duas medições de texto do gêmeo em subprocesso DPG abortaram com
  SIGABRT e um teste de Ctrl+C da GUI perdeu a linha "Interface aberta" por
  timing. Nenhuma falha toca paletas, detecção, ícone ou nome.

### 2.66 05/12/2026 — encoder sem papel motor/haste

**Motivação.** O usuário apontou que decisões por `is_motor` não pertencem ao
encoder, em especial a fase `const int64_t phase_us = is_motor ? 25000 : 75000;`:
o driver deve ser agnóstico ao motor e à haste. A mesma crítica valia para as
demais decisões por papel (período, corte, faixa, zero, sentido, tabela ADC,
contador da referência e fases das conferências de CONF).

**Mudança.**
- Novo módulo `src/config/encoder_settings.{h,cpp}` (header de módulo ao
  lado do `.cpp`, conforme a convenção do repositório) com `ReadMode`
  (movido de `bench_settings.h`), `EncoderSettings` (modo, I2C,
  oversampling, Vref, filtro, período, corte, faixa, zero, sentido e curvas
  ADC), o `EncoderSchedule` do canal (fases fixas e alternância da
  referência) e `valid_encoder_settings()`. O `AS5600_driver` inclui só
  esse contrato: `init()`, `prepare_settings()` e `commit_settings()`
  recebem o canal já resolvido, e o campo `is_motor` saiu do `.h` e do
  `.cpp`.
- `src/config/bench_settings.{h,cpp}` ganhou `motor_encoder_settings()` e
  `pendulum_encoder_settings()`, que projetam `BenchSettings` no canal e
  concentram as fases fixas (referência 25/75 ms fora do passe, CONF 0/50 ms na
  grade de 100 ms e referência alternada na haste). A validação por canal foi
  extraída para o novo módulo, usada pelos drivers e por `valid_settings()`;
  as faixas do protocolo continuam nesta última. Os harnesses nativos e a lista
  de fontes do firmware passaram a compilar o novo `.cpp`.
- `src/main.cpp` resolve os dois canais ao aplicar ajustes e no boot. O
  diagrama de arquitetura e o manual (§4) refletem a nova divisão.
- Nenhuma mudança de protocolo, layout de NVS, GPIO, período ou prioridade.

**Problemas encontrados e soluções.**
- O `clang-tidy` acusou `bugprone-implicit-widening-of-multiplication-result`
  no novo `valid_encoder_settings()` porque a multiplicação por 32 ocorria em
  `int` antes da conversão para `int64_t`; o cálculo passou a converter antes,
  como no código antigo.
- A validação por canal deixou de repetir as faixas do protocolo: o driver
  documenta a pré-condição de receber o canal validado e `valid_settings()`
  segue como única borda de validação da serial e da NVS. O harness de
  equivalência confirma que todo conjunto aceito por `valid_settings()` produz
  canais aceitos por `valid_encoder_settings()`.
- A primeira versão deixou `valid_encoder_settings()` inline no header. O
  build mostrou 332.747 B de flash: a validação era duplicada em cada unidade
  que a usava. O validador voltou para um `.cpp` próprio, o firmware caiu para
  331.899 B e o contrato ficou só com dados e declarações.

**Evidências.**
- Harness `.cache/refactor/equivalence.cpp` (compilado com `g++ -O2 -Werror`
  no Devcontainer): projeção campo a campo, `valid_settings()` novo x cópia
  literal do antigo em todos os limites do protocolo, combinações de filtro/
  período/modo, curvas ADC e 20.000 conjuntos aleatórios — equivalência OK.
- `pio run -e esp32dev`: SUCCESS; RAM 27.152 B (8,3%) e flash 331.899 B
  (31,7%), contra 27.472 B e 331.951 B antes (dois `EncoderSettings` de 104 B
  no lugar de dois `BenchSettings` de 260 B).
- `pio check -e esp32dev`: clang-tidy e cppcheck PASSED, sem achado novo
  (resta o MEDIUM antigo de `src/control/LqrController.cpp`).
- `tests.test_firmware_services`: OK, inclusive
  `test_encoder_settings_projection`, que fixa campo a campo os pares
  motor/haste e as fases/alternância do `EncoderSchedule`. Os harnesses
  nativos focados (encoder, motor, calibração, controlador e LQR) somaram 46
  testes OK, cobrindo referência fora do passe, CONF, filtros e cortes
  independentes, faixas e curvas do ADC.
- `ruff check pendulum_bench tests scripts`: All checks passed.
- Suíte completa: **547 testes, 21 falhas + 3 erros**, exatamente o conjunto
  conhecido do ajuste pendente `balance_max_offset_mdeg` e dos dois erros de
  ambiente de DPG/Ctrl+C (§2.59, §3.49); nenhuma falha nova e nenhum teste
  nativo de C++ falhou.
- Logs, harness de equivalência e o diff exato do incremento (obtido das
  pré-imagens capturadas antes das edições) ficaram em `.cache/refactor/`.
- Sem flash, SAVE ou ensaio físico: os prazos e a cadência na placa continuam
  os mesmos e não foram reverificados neste incremento.

### 2.67 05/12/2026 — revisão de AGENTS.md e conformidade do projeto

**Motivação.** Auditoria solicitada pelo usuário sobre `AGENTS.md` e a
conformidade do repositório com todas as regras de build, análise estática,
testes, código C++/Python, protocolo, diagramas e documentação, seguida da
aplicação do plano de correções.

**O que mudou.**
- **Vazamento X11 (`pendulum_bench/bench_theme.py`, `pendulum_bench/bench_icon.py`,
  `tests/test_bench_theme.py`):** `_read_xsettings_theme_name()` e
  `install_window_properties()` passaram a fechar `display` via `XCloseDisplay`
  em `finally`, e `_window_name()` passou a liberar o ponteiro de `XFetchName`
  via `XFree` (usando `c_void_p` + `ctypes.string_at`). Adicionados testes de
  regressão cobrindo `XCloseDisplay`.
- **`balance_max_offset_mdeg` (`pendulum_bench/settings_view.py`,
  `tests/test_settings_view.py`, `tests/test_gui.py`):** `form_to_settings()`
  passou a derivar `balance_max_offset_mdeg = pendulum_limit_mdeg` apenas
  quando `balance_max_offset_mdeg` é omitido do formulário e `pendulum_limit_mdeg`
  mudou em relação a `base`, eliminando o falso aviso de formulário editado na
  GUI e preservando round-trips explícitos e formulários parciais. Adicionada
  regressão em `test_settings_view.py` e atualizados dois asserts antigos em
  `test_gui.py` (`"salvos"` → `"gravados"`).
- **Conformidade C++ (`src/control/LqrController.cpp`,
  `src/encoders/AS5600_driver.cpp`, `src/main.cpp`,
  `src/telemetry/bench_link.cpp`, `src/encoders/encoder_calibration.cpp`,
  `src/control/MotorController.cpp`, `src/motor/MotorCalibration.cpp`,
  `.clang-tidy`):** conversão explícita para `int64_t` antes da multiplicação
  de `period_us` (zerando o warning MEDIUM de `clang-tidy`); blocos Doxygen
  movidos das structs internas para `acquisition_task`, `control_task` e
  adicionado Doxygen em `app_main`; eliminado `if` aninhado simples em
  `bench_link.cpp`; `correction_byte` alterado de `long` para `int64_t`;
  `ConstantCase` em `.clang-tidy` alinhado para `lower_case`; `clang-format`
  aplicado em todos os arquivos divergentes.
- **Conformidade Python (`pendulum_bench/{agent_bridge,bench_icon,gui,lqr_calibration,protocol,twin}.py`,
  `scripts/{bench_control_session,benchmark_control}.py`,
  `tests/{test_gui,test_lqr_calibration}.py`):** movidos imports locais para o
  topo e eliminadas todas as ocorrências de `if` aninhado cujo bloco externo
  continha apenas outro `if`.
- **`AGENTS.md`, protocolo, diagramas e docs (`AGENTS.md`,
  `proto/telemetry.bitproto`, `docs/architecture/diagrams/{firmware,presentation}.puml`,
  `docs/architecture/rendered/{firmware,presentation}.svg`, `README.md`,
  `docs/history.md`):** `AGENTS.md` atualizado com `include/`+`src/`, scripts
  de validação (`validate_kconfig.py`, `pin_conflict_scan.py`,
  `verify_bench_workflows.py`, `render_architecture.py --format svg`), perfil
  `CONTROL_TICK_US=100`, BOOT+EN manual e convenção de `constexpr`; atualizados
  comentários defasados em `telemetry.bitproto` (codecs gerados idênticos);
  corrigida descrição de `BenchLinkStore` e modo Simulação nos diagramas e
  SVGs regenerados; corrigidos links quebrados em `README.md` e `docs/history.md`
  e a tabela desalinhada em §5.

**Problemas encontrados e soluções.**
- Os erros antes classificados como intermitência de Xvfb (§3.49) tinham causa
  determinística: `Maximum number of clients reached` provocado por
  `XOpenDisplay` sem `XCloseDisplay` em `bench_theme.py` e `bench_icon.py`.
- Ao corrigir `balance_max_offset_mdeg`, duas falhas latentes apareceram em
  `tests/test_gui.py` (linhas 1752 e 1772), que esperavam `"salvos"` em vez da
  mensagem atual `"Ajustes gravados na placa."`; os dois asserts foram
  alinhados ao texto vigente.

**Evidências.**
- `pio run -e esp32dev`: SUCCESS; RAM 27.152 B (8,3%), flash 331.955 B (31,7%).
- `pio check -e esp32dev`: `clangtidy` PASSED (0 defeitos) e `cppcheck` PASSED
  (0 defeitos).
- `clang-format --dry-run --Werror` em todos os `.cpp`/`.h` de `src/` e
  `include/` (exceto `src/telemetry/generated/`): 0 divergências.
- `ruff check pendulum_bench tests scripts`: All checks passed.
- `python3 scripts/validate_kconfig.py` e `python3 scripts/pin_conflict_scan.py`:
  OK (`conflicts: none`).
- `python3 scripts/generate_protocol.py` e
  `python3 scripts/render_architecture.py --check` / `--format svg`: OK.
- `xvfb-run -a -s "-screen 0 1920x1080x24" python3 -m unittest discover -s tests`:
  **Ran 550 tests in 190.712s — OK** (0 falhas, 0 erros).
- `xvfb-run -a -s "-screen 0 1920x1080x24" python3 -m scripts.verify_bench_workflows --output-dir .cache/conformidade-verify`:
  `passed: true` nas cinco resoluções (1920×1080, 1366×768, 1366×700, 1280×800
  e 900×650), sem rolagem horizontal nem estouro de texto.
- Sem flash, SAVE ou ensaio físico; validação em hardware real com o build
  atualizada permanece pendente de gravação autorizada.

### 2.68 06/12/2026 — ordem máxima do IIR ajustada para 3 no firmware e validação

**Motivação.** A interface já limitava o IIR à 3ª ordem, mas o firmware aceitava
até a 10ª e a validação Python também. Isso permitia `SET` com ordens que a GUI
não oferecia e mantinha presets de bancada com ordens 6 e 10. A ordem 3 atende
o uso atual e reduz o custo e a sensibilidade numérica das seções em float.

**O que mudou.**
- `src/filters/low_pass_filter.h`: `maximum_iir_order` de 10 para 3, comentário
  atualizado e `sections_` com `(maximum_iir_order + 1) / 2` elementos. Com a
  divisão antiga (`3 / 2 == 1`), a 3ª ordem escreveria em `sections_[1]` fora do
  array.
- `pendulum_bench/settings.py`: a validação de `filter_order` para IIR passou a
  recusar acima de 3, com a mensagem "IIR: escolha uma ordem entre 1 e 3";
  `SETTING_LIMITS["filter_order"]` continua `(1, 64)` porque o campo é comum a
  FIR (2–64) e NONE (1–64).
- `scripts/benchmark_control.py`: o preset `filters` ficou com IIR 1 (padrão),
  IIR 2, IIR 3, FIR 16 e FIR 64, sem ordens inválidas.
- Testes: `tests/test_low_pass_filter.cpp` cobre 1..3, exercita a 3ª ordem
  explicitamente e rejeita 0, 4 e 11; `tests/test_gui.py` valida 1..3 e recusa
  4, e mantém a exibição de uma ordem 10 legada sem permitir reenviá-la;
  `tests/test_firmware_services.cpp` já usava `maximum_iir_order` e passou sem
  alteração; `tests/test_benchmark_control.py` usa ordem 3 nos overrides e na
  comparação.
- `docs/history.md`: §1.1, §4 (filtros e tabela de ajustes) e esta entrada.

**Problemas encontrados e soluções.**
- O array de seções era dimensionado por `maximum_iir_order / 2`: com 3, a
  divisão inteira daria 1 seção e o projeto da 3ª ordem escreveria fora dos
  limites. A correção `(maximum_iir_order + 1) / 2` reserva duas seções e o
  teste da 3ª ordem passa a exercitar esse caminho.
- `filter_order` não pôde ser reduzido em `SETTING_LIMITS`: o mesmo campo
  configura FIR (2–64) e NONE (1–64); a restrição de 3 vale só para IIR.
- `tests/test_low_pass_filter.cpp` tem divergências antigas de `clang-format`
  fora do trecho alterado e não é alvo do gate de `src/`/`include/`; o bloco
  novo segue o estilo do arquivo. A formatação foi conferida nos fontes
  modificados de `src/`.

**Evidências.** Devcontainer `3b873f7ee83d`, workspace
`/workspaces/lab-3_reaction-wheel-ctrl`:
- `pio run -e esp32dev`: SUCCESS; RAM 26.816 B (8,2%) e flash 331.615 B
  (31,6%).
- `pio check -e esp32dev`: `clangtidy` e `cppcheck` PASSED, 0 defeitos.
- `clang-format --dry-run --Werror src/filters/low_pass_filter.h
  src/filters/low_pass_filter.cpp`: sem divergências.
- `ruff check pendulum_bench tests scripts`: All checks passed.
- `xvfb-run -a -s "-screen 0 1920x1080x24" python3 -m unittest discover -s
  tests`: **Ran 550 tests in 198.881s — OK** (0 falhas, 0 erros).
- Sem flash, SAVE ou ensaio físico; a validação na placa continua pendente de
  gravação autorizada.

### 2.69 06/12/2026 — `fast_sincos` aplicado ao driver e à calibração do motor

**Motivação.** Avaliar se `include/motor/fast_sincos.h` (tabela de 256 segmentos
com interpolação linear, erro máximo $\le 7{,}6 \times 10^{-5}$) podia
substituir todas as chamadas trigonométricas do firmware considerando as
incertezas físicas da bancada, e aplicá-lo onde faz sentido.

**O que mudou.**
- `src/motor/MotorDriver.cpp`: `MotorDriver::set_voltage` (`IRAM_ATTR`) passou a
  usar `fast_sincos::evaluate(electrical_angle_rad, sine, cosine)` no lugar de
  `std::cos`/`std::sin`, alinhando o acionamento de calibração/malha aberta à
  rotação já usada no FOC em `MotorController::update_foc_currents`.
- `src/motor/MotorCalibration.cpp`:
  - `select_inductance_channel` passou a calcular `sine` e `cosine` com
    `fast_sincos::evaluate(electrical, sine, cosine)`, casando exatamente a
    projeção de fase com o vetor aplicado por `set_voltage`.
  - `run_alignment` passou a gerar a rampa cosseno entre `0` e `4π` rad
    elétricos com `fast_sincos::evaluate` em `float` e `fast_sincos::two_pi`,
    removendo duas chamadas a `std::cos(double)` (soft-float no ESP32) no tick
    de 10 kHz.
- `src/filters/low_pass_filter.cpp`: mantido intencionalmente com `libm` em
  `double` (ver problemas encontrados).
- `docs/history.md`: §1.1 e esta entrada.

**Problemas encontrados e soluções.**
- **Inviabilidade de `fast_sincos` no projeto de filtros (`low_pass_filter.cpp`):**
  embora um erro de $\sim 5 \times 10^{-5}$ no corte fosse irrelevante
  fisicamente frente ao AS5600 e à mecânica, a substituição quebra o algoritmo de
  projeto de filtros. Em sondagem no Devcontainer sobre 251 combinações FIR
  realizáveis (ordens 2..64, cortes 1..490 Hz a 1 kHz), **181 de 251 (72%)**
  falharam na verificação `|fir_gain(...) - M_SQRT1_2| <= 1e-8` de `design_fir`
  (resíduo até `5,88e-7` por degraus de quantização em `float`). Além disso,
  `sinc` com `fast_sincos` tem descontinuidade de `1,0e-4` na origem
  (`sinc_fast(1e-4) = 0,9998996`), o erro real no corte FIR chega a `4,95e-5` e
  o IIR de 3ª ordem desloca `2ζ` em `-6,72e-5` (`|H(fc)|` em até `5,83e-5`).
  Como a trigonometria de `low_pass_filter.cpp` só roda na configuração (nunca
  em `LowPassFilter::process`) e `design_iir` continua usando `std::tan`, o
  arquivo foi mantido em `double` com `libm`.

**Evidências.** Devcontainer `3b873f7ee83d`, workspace
`/workspaces/lab-3_reaction-wheel-ctrl`:
- `clang-format --dry-run --Werror src/motor/MotorDriver.cpp
  src/motor/MotorCalibration.cpp`: sem divergências.
- `pio run -e esp32dev`: SUCCESS; RAM 26.816 B (8,2%) e flash 329.987 B
  (31,5%, redução de 1.628 B).
- `pio check -e esp32dev`: `clangtidy` e `cppcheck` PASSED, 0 defeitos.
- `xvfb-run -a -s "-screen 0 1920x1080x24" python3 -m unittest discover -s
  tests`: **Ran 550 tests in 221.780s — OK** (0 falhas, 0 erros).
- Sem flash, SAVE ou ensaio físico; a validação na placa com o firmware
  atualizado permanece pendente de gravação autorizada.

### 2.70 06/12/2026 — structs internos de classes definidos no header

**Motivação.** Garantir que structs internos de classes sejam sempre definidos
dentro do corpo da própria classe no header correspondente, sem declarações
antecipadas na classe com definição no `.cpp` (como ocorria com
`MotorDriver::CurrentReadings`), e registrar essa regra em `AGENTS.md`.

**O que mudou.**
- `AGENTS.md`: adicionada na seção `## Código` a regra exigindo definir structs
  internos de classes dentro do corpo da classe no header correspondente, sem
  declarar apenas o tipo na classe para defini-lo no `.cpp`.
- `src/motor/MotorDriver.h` e `src/motor/MotorDriver.cpp`: definição de
  `MotorDriver::CurrentReadings` movida do `.cpp` para o corpo privado de
  `MotorDriver` no header, substituindo o bloco Doxygen de `has_both_phases()`
  por comentário `//` curto conforme a regra de headers do `AGENTS.md`, e
  incluindo `<cstdint>` diretamente no header (apontado na revisão).
- Auditoria em toda a base C/C++ (`src/`, `include/`, `tests/`): os demais
  structs internos de classes (`LqrController::RateWindow`,
  `EncoderCalibration::Point`, `EncoderCalibration::Bin`,
  `LowPassFilter::Section`) já estavam definidos nos respectivos headers.
- Revisão independente com `gpt-6.2-sol`: aprovou a redação do `AGENTS.md`, a
  movimentação de `MotorDriver::CurrentReadings` (confirmando no objeto ESP32
  que `has_both_phases()` é inlinado e `collect_current_frames()`/`read_currents()`
  seguem em IRAM) e a auditoria da base; apontou duas ressalvas de baixa
  severidade — inclusão explícita de `<cstdint>` em `MotorDriver.h` (aplicada)
  e `pwm_period_us` antigo sem uso no escopo de arquivo de `MotorDriver.cpp`
  (mantido fora do escopo desta frente).
- `docs/history.md`: §1.1 e esta entrada.

**Problemas encontrados e soluções.**
- Nenhum defeito funcional ou de build encontrado. Em `MotorDriver.h`, o bloco
  Doxygen que acompanhava `has_both_phases()` no `.cpp` foi convertido em
  comentário `//` curto para manter conformidade com a regra de headers em
  `AGENTS.md`.

**Evidências.** Devcontainer `3b873f7ee83d`, workspace
`/workspaces/lab-3_reaction-wheel-ctrl`:
- `clang-format --dry-run --Werror src/motor/MotorDriver.h
  src/motor/MotorDriver.cpp`: sem divergências.
- `pio run -e esp32dev`: SUCCESS; RAM 26.816 B (8,2%) e flash 329.987 B
  (31,5%).
- `pio check -e esp32dev`: `clangtidy` e `cppcheck` PASSED, 0 defeitos.
- `PYTHONPATH=tests:. python3 -m unittest test_motor_driver test_motor_alignment
  test_firmware_services test_controller test_encoder_calibration
  test_bench_link test_burst_schedule test_serial_protocol test_task_watchdog
  test_gpio_reservation`: **Ran 51 tests in 80.722s — OK**; após incluir
  `<cstdint>` em `MotorDriver.h`, revalidação com `clang-format`, `pio run`,
  `pio check` e `test_motor_driver`/`test_motor_alignment`/`test_firmware_services`
  (**Ran 7 tests in 26.366s — OK**).
- Sem flash, SAVE ou ensaio físico.

### 2.71 06/12/2026 — regra de comentários no presente e auditoria da base

**Motivação.** Proibir comentários e docstrings que narrem funcionamento
anterior do código, bugs já corrigidos, comparações com implementações antigas,
datas de ensaios, códigos de etapas/revisões ou planos futuros — restringindo
comentários ao funcionamento atual e às decisões técnicas no presente —,
registrar a regra em `AGENTS.md` e revisar toda a base com verificação
independente por `gpt-6.2-sol`.

**O que mudou.**
- `AGENTS.md`: adicionada na seção `## Código` a regra exigindo que comentários
  e docstrings descrevam apenas o funcionamento atual da base e suas decisões
  técnicas no presente, deixando o histórico para `docs/history.md`.
- `src/` (`main.cpp`, `config/bench_settings.cpp`, `control/LqrController.cpp`,
  `encoders/AS5600_driver.cpp`, `encoders/encoder_calibration.cpp`,
  `motor/MotorCalibration.cpp`, `motor/MotorDriver.cpp`): removidas referências
  a tamanhos/implementações anteriores (pilha de 4 KiB, ADC oneshot, planos
  futuros, assinatura antiga, critérios antigos) e alinhadas descrições técnicas
  à implementação atual (`pendulum_curve_fraction` de 0,44 / 158,4°, timer de
  disparo único da aquisição, distinção entre a guarda de 1,5 período do filtro
  angular e a de 2× do estimador do LQR, cadência I2C em períodos ≥ 2 ms vs.
  < 2 ms, validação de `restore_balance` e escopo da `encoder_signature`).
- `pendulum_bench/` (`agent_bridge.py`, `bench_theme.py`, `gui.py`,
  `lqr_calibration.py`, `plot_data.py`, `protocol.py`, `twin_view.py`) e
  `scripts/` (`bench_control_session.py`, `benchmark_control.py`): reescritos
  comentários e docstrings no presente, removidos rótulos de etapas (`P3`,
  `P7`), datas de ensaios (`04/12`) e referência a `.cache/`, atualizados nomes
  de classes (`LqrController::check_limits`, `MotorController`) e alinhadas as
  docstrings de `benchmark_control.py`, `bench_control_session.py` e
  `plot_data.py` ao comportamento real.
- `tests/` (`test_bench_link.py`, `test_burst_schedule.py`,
  `test_encoder_calibration.cpp`, `test_firmware_services.cpp`, `test_gui.py`,
  `test_low_pass_filter.cpp`, `test_lqr_calibration.py`,
  `test_motor_alignment.cpp`, `test_motor_driver.cpp`, `test_recording.py`,
  `test_serial_protocol.py`, `test_twin.py`, `test_twin_panel.py`): removidas
  referências a código/bugs antigos (`is_motor`, `oneshot`, `R1`, `etapa B`,
  `IntegerStruct`, `maximum_iir_order / 2`, medições de ensaios) e corrigidas
  descrições de contratos testados (incluindo o comentário de `SAVE` em
  `test_motor_alignment.cpp` e a drenagem simulada em `test_burst_schedule.py`).
- Revisão independente com `gpt-6.2-sol`: aprovou a regra em `AGENTS.md` e
  inspecionou 151 arquivos de código/configuração, apontando 5 achados de
  severidade média (restauração em `benchmark_control.py`, `SAVE`/assinatura em
  `test_motor_alignment.cpp` e `MotorCalibration.cpp`, checagem de versão em
  `bench_control_session.py`, generalização da cadência I2C de ~4 amostras e
  mistura das guardas de 1,5×/2× e referência fixa de 1 ms) e 5 de severidade
  baixa (resultados de ensaios em comentários, justificativas de layout/segfault
  em docstrings, caminho de contingência de `plot_data.py`, `@return` de
  `restore_balance`/drenagem simulada em `test_burst_schedule.py` e rótulos
  `P3`/`P7` em textos de relatório). Todos os 10 achados foram corrigidos.
- `docs/history.md`: §1.1 e esta entrada.

**Problemas encontrados e soluções.**
- O exemplo citado inicialmente (`Antes os dois recebiam now_us...`) já não
  estava em `src/motor/MotorDriver.cpp` (restava apenas em snapshots de
  `.cache/`), mas a auditoria integral revelou comentários históricos
  remanescentes e divergências pontuais com o código atual (como `0,45 -> 162°`
  no comentário de `encoder_calibration.cpp` frente à constante `0.44`, e os
  pontos listados pela revisão de `gpt-6.2-sol`). Todos foram corrigidos sem
  alterar o comportamento do firmware ou da bancada.

**Evidências.** Devcontainer `3b873f7ee83d`, workspace
`/workspaces/lab-3_reaction-wheel-ctrl`:
- `clang-format --dry-run --Werror` nos 7 `.cpp` editados em `src/`: sem
  divergências.
- `ruff check pendulum_bench tests scripts`: `All checks passed!`.
- `python3 scripts/validate_kconfig.py`: passou.
- `python3 scripts/pin_conflict_scan.py`: `conflicts: none`.
- `python3 scripts/render_architecture.py --check`: `Sintaxe PlantUML válida.`.
- `pio run -e esp32dev`: SUCCESS; RAM 26.816 B (8,2%) e flash 329.987 B
  (31,5%).
- `pio check -e esp32dev`: `clangtidy` e `cppcheck` PASSED, 0 defeitos.
- `xvfb-run -a -s "-screen 0 1920x1080x24" python3 -m unittest discover -s tests`:
  **Ran 550 tests in 232.910s — OK**.
- Sem flash, SAVE ou ensaio físico.

### 2.72 06/12/2026 — configuração do clangd para Xtensa/ESP-IDF e resolução de erros falsos em `std::atomic`

**Motivação.** Eliminar os erros falsos de lint no `clangd` — em especial
`no member named 'load' in 'std::atomic<unsigned int>'` (além de `store`,
`fetch_add`, `exchange` e `std::isfinite`) em `src/main.cpp` e
`src/telemetry/bench_link.cpp` — e revisar a configuração do `clangd` para o
firmware e os testes nativos.

**O que mudou.**
- `scripts/regenerate_compiledb.sh`: após `pio run -t compiledb`, resolve o
  compilador (`xtensa-esp32-elf-g++`/`xtensa-esp32-elf-gcc`) para o caminho
  absoluto da toolchain instalada e consulta `-E -Wp,-v` para gravar os
  diretórios `-isystem` da toolchain Xtensa/newlib/libstdc++ diretamente em cada
  entrada de `compile_commands.json` (antes do arquivo fonte). Isso evita
  dependência do `PATH` herdado pelo servidor do VS Code e contorna a perda dos
  `-isystem` do `SystemIncludeExtractor` ao transferir comandos para arquivos
  `.h` no `clangd` 14.
- `.devcontainer/devcontainer.json` e `.devcontainer/Dockerfile`: adicionado
  `/home/<usuario>/.platformio/packages/toolchain-xtensa-esp-elf/bin` ao `PATH`
  do ambiente para futuras sessões e rebuilds.
- `.clangd`: adicionados `-D__XTENSA__`, `-D__xtensa__` e `-D__XTENSA_EL__` no
  bloco do firmware (como o `clangd` 14 ignora o target `xtensa-esp-elf`, sem
  essas macros `esp_cpu.h` e `spinlock.h` seguiam o ramo RISC-V e estouravam o
  limite de 19 erros antes de `<atomic>`, abortando a instanciação de
  `std::__atomic_base`); mantidos `-Wall`/`-Wextra` ativos; removidas flags
  duplicadas em `Remove` e removida a supressão de `pp_file_not_found` e
  `bad_member_call`; aplicado `-std=gnu++17` apenas em unidades C++ do firmware
  (sem conflitar com `.c` e `src/telemetry/generated/`); adicionados blocos com
  `CompilationDatabase: None` para `tests/[^/]+\.cpp$` e `tests/fakes/.*\.h$`.
- `.vscode/settings.json`: removido `--compile-commands-dir=${workspaceFolder}`
  dos argumentos do `clangd` (o `clangd` já descobre `compile_commands.json` na
  raiz automaticamente e, sem essa flag, passa a respeitar
  `CompilationDatabase: None` em `tests/`).
- `tests/test_clangd_config.py`: teste de regressão que valida `.clangd`,
  `compile_commands.json` (caminho absoluto e `-isystem`) e a execução de
  `clangd --check` em `src/main.cpp` e `src/telemetry/bench_link.h` sem a
  toolchain no `PATH`.
- `docs/history.md`: §1.1, esta entrada e §3.51.

**Problemas encontrados e soluções.**
- Além do `xtensa-esp32-elf-g++` ausente no `PATH` do `clangd` do VS Code e da
  ausência de `__XTENSA__`, a remoção de `Suppress: [pp_file_not_found]` expôs
  que o `clangd` 14 descarta os `-isystem` extraídos via `--query-driver` ao
  analisar cabeçalhos (`.h`), acusando `'machine/endian.h' file not found` em
  `src/motor/MotorDriver.h` e `include/motor/fast_sincos.h`. Injetar os
  `-isystem` obtidos da toolchain no `compile_commands.json` via
  `scripts/regenerate_compiledb.sh` resolveu todos os 38 arquivos do firmware
  sem caminhos hardcoded nem supressões de diagnóstico (ver §3.51).

**Evidências.** Devcontainer `3b873f7ee83d`, workspace
`/workspaces/lab-3_reaction-wheel-ctrl`:
- `./scripts/regenerate_compiledb.sh`: `SUCCESS`, compiladores resolvidos para
  `/home/erick/.platformio/packages/toolchain-xtensa-esp-elf/bin/xtensa-esp32-elf-{g++,gcc}`
  com `-isystem` da toolchain 14.2.0.
- `clangd --clang-tidy --completion-style=detailed --header-insertion=never --all-scopes-completion --query-driver="**/.platformio/packages/toolchain-xtensa-esp-elf/bin/*" --check=<arquivo>`
  sem a toolchain no `PATH` nos 38 arquivos de `src/` e `include/` (`.cpp`,
  `.c`, `.h`) e nos testes/fakes nativos (`test_fast_sincos.cpp`,
  `test_low_pass_filter.cpp`, `tests/fakes/*.h`): **0 erros e 0 avisos**.
- `pio run -e esp32dev`: SUCCESS; RAM 26.816 B (8,2%) e flash 329.987 B
  (31,5%).
- `pio check -e esp32dev`: `clangtidy` e `cppcheck` PASSED, 0 defeitos.
- `ruff check pendulum_bench tests scripts`: `All checks passed!`.
- `python3 scripts/validate_kconfig.py`, `python3 scripts/pin_conflict_scan.py`
  (`conflicts: none`) e `python3 scripts/render_architecture.py --check`
  (`Sintaxe PlantUML válida.`): todos aprovados.
- `PYTHONPATH=tests:. python3 -m unittest test_clangd_config` (2/2 OK) e
  `test_firmware_services test_bench_link` (7/7 OK).
- Sem flash, SAVE ou ensaio físico.

### 2.73 06/12/2026 — ajuste automático do eixo Y e interação com o mouse nos gráficos

**Motivação.** Durante operação ao vivo com **Seguir tempo** marcado e janela
de 3 s, o gráfico de **Ângulo da haste** permaneceu preso entre −0,036 e
+0,011 rad enquanto as curvas caíam abaixo da borda inferior (−2,35° ≈
−0,041 rad), e **Velocidade do motor** também cortou picos acima e abaixo da
moldura.

**O que mudou.**
- `pendulum_bench/gui.py`:
  - Substituído `add_mouse_down_handler(callback=self.manual_view)` por
    `add_mouse_drag_handler` (botões esquerdo e direito, `threshold=4`),
    mantendo `add_mouse_wheel_handler` e adicionando
    `add_mouse_double_click_handler` (`refit_hovered_plot`) para religar o Y
    automático do gráfico sob o cursor. Cliques simples, foco da janela e menu
    de contexto deixaram de desligar `auto_y` e `follow`.
  - `freeze_axis` sem limites explícitos agora apenas desliga `auto_fit` e
    chama `set_axis_limits_auto`, sem reescrever `set_axis_limits` por 2 quadros
    nem interferir no pan/zoom do ImPlot; `manual_view` só atua quando `auto_y`
    ou `follow` ainda está ativo.
  - Adicionado `auto_y_suspended` para rastrear gráficos cujo Y automático foi
    suspenso por `manual_view` ou `zoom`: marcar **Seguir tempo**
    (`change_follow`) ou alterar **Janela (s)** (`change_window`) restaura o Y
    automático suspenso (`restore_suspended_auto_y`), preservando escalas
    manuais explícitas definidas em **Escala e zoom** (`change_y_scale`,
    `apply_y_range`).
  - `toggle_curve` passou a obter o nome do gráfico de `curve_tag`
    (`user_data`) antes do fallback em `sender`, corrigindo a falha em que o
    ID numérico enviado pelo Dear PyGui fazia pular `fit_axis_to_curves` e
    `enable_axis_auto_fit`.
  - Eixos `pendulum_y` e `motor_y` passaram a usar `range_fit=True`, ignorando
    pontos fora da janela X (como referências I2C em cache anteriores a
    `start_s`); séries `raw_curve` passaram a iniciar com `show=False`,
    alinhadas ao estado inicial da caixa **Antes**.
- `tests/test_gui.py`: adicionadas regressões cobrindo ausência de
  `mvMouseDownHandler`, liberação imediata do eixo Y em `manual_view`,
  restauração do Y automático em `change_follow`, `change_window` e
  `refit_hovered_plot`, preservação de faixa manual explícita (`apply_y_range`),
  `range_fit` contra referência I2C fora da janela e `toggle_curve` com
  `sender` numérico.
- `docs/history.md`: §1.3, esta entrada e §3.52.

**Problemas encontrados e soluções.**
- Na primeira rodada isolada de `test_gui`,
  `test_agent_center_calibration_methods_share_the_gui_guards` acusou
  `Aguarde leituras recentes da telemetria.` por atraso de agendamento enquanto
  outra instância da GUI ocupava a CPU do container; na reexecução focada e na
  suíte completa passou sem falhas. Ver §3.52.

**Evidências.** Devcontainer `3b873f7ee83d`, workspace
`/workspaces/lab-3_reaction-wheel-ctrl`:
- `ruff check pendulum_bench tests scripts`: `All checks passed!`.
- `xvfb-run -a -s "-screen 0 1920x1080x24" python3 -m scripts.verify_bench_workflows --output-dir .cache/bench-verify`:
  `passed: true` nas 5 resoluções (`1920x1080`, `1366x768`, `1366x700`,
  `1280x800`, `900x650`), rolagem 0 e zero estouro de texto.
- `xvfb-run -a -s "-screen 0 1920x1080x24" python3 -m unittest discover -s tests`:
  **Ran 554 tests in 290.390s — OK**.
- Sem flash, SAVE ou ensaio físico. É necessário reiniciar a instância aberta
  de `python3 -m pendulum_bench` para carregar o código corrigido.

### 2.74 06/12/2026 — captura do equilíbrio sem bancada

**Motivação.** Estabilizar o pêndulo pelo LQR depois de levantar a haste
manualmente, com a placa alimentada e a serial desconectada.

**O que mudou.** A task de controle usa o alinhamento compatível, o ganho
angular e a constante de torque recuperados no boot. A captura exige uma
posição inicial a pelo menos 10° da referência, seguida de 100 ms dentro
de até 3° e a até 0,5 rad/s. A janela angular também respeita metade do
limite da haste configurado. O FOC usa as mesmas proteções do comando
`ENABLE`. O manual e o diagrama de firmware registram o novo fluxo.

**Problemas encontrados e soluções.** O acionamento exigia `ENABLE` e o
watchdog serial tratava a ausência do primeiro heartbeat como um link válido
durante o timeout inicial. A task passou a distinguir a captura autônoma do
acionamento comandado e a exigir um heartbeat efetivamente recebido para
reconhecer o link. A etapa de captura exige amostras novas dos dois encoders.
Parada explícita ou falha após o acionamento interrompe a operação e inibe nova
captura até o próximo boot. Ver §3.53.

Na primeira execução da suíte, três testes que incluem
`test_motor_driver.cpp` também tentaram compilar o cenário de captura e
falharam por falta do cabeçalho gerado. O teste principal chegou a usar uma
versão do cabeçalho gerada antes do ajuste no executor. A compilação do cenário
passou a ser habilitada apenas no executor que gera o cabeçalho. O teste da GUI
`test_agent_lqr_start_requires_guards_and_enqueues_start` acusou falta
de diagnóstico durante os builds em paralelo. Os sete testes afetados ou
relacionados passaram em conjunto na reexecução focada.

**Evidências.** O teste nativo percorre a inicialização com e sem alinhamento,
boot com a haste já no centro, janela de captura interrompida, passagem pelo
zero, LQR com torque aplicado ao FOC, parada por limite angular, `DISABLE` e
timeout da operação comandada. O teste usa os controladores reais com PWM,
ADC e ângulos simulados. Ao omitir a chamada de captura apenas no harness, a
regressão reproduziu a ponte ainda desligada na posição de equilíbrio.
Builds de 500 us e 100 us aprovados no Devcontainer, com 26.816 B de RAM
e 330.603 B e 330.731 B de flash, respectivamente. `pio check` passou com
zero defeitos. Ruff, validação do Kconfig, conflitos de pinos e sintaxe
PlantUML também passaram. A reexecução de `python3 -m unittest discover -s tests`
sob Xvfb passou com **554/554 testes** em 220,593 s. O PlatformIO reportou
divergência entre a definição da placa (4 MB) e o `sdkconfig` (2 MB).
A estabilização da montagem aguarda ensaio na placa.

**Revisão da arquitetura (06/12/2026).** O diagrama de firmware detalha as
duas entradas para a habilitação do LQR na task de controle e o papel do
heartbeat e do desarme. A visão geral mostra a leitura da NVS no boot e a
gravação pela task serial. Os dois SVGs foram regenerados no Devcontainer e
conferidos visualmente. Os seis testes de `test_render_architecture` passaram.

### 2.75 06/12/2026 — extração da lógica de aquisição e controle de main.cpp

**Motivação.** Concentrar a inicialização e os laços das tasks em
`src/main.cpp` e permitir que os testes compilem os módulos usados no ESP32.

**O que mudou.** `EncoderAcquisition` executa a leitura dos encoders, a
aplicação de ajustes, a calibração e a publicação de amostras. `ControlLoop`
coordena o LQR, o motor, as proteções, os comandos e a confirmação de gravação
da referência de equilíbrio. `BurstCapture` mantém a grade de 500 µs e os
contadores da rajada. A inicialização dos periféricos, filas e watchdog fica
em `firmware_boot` e a leitura dos registros no boot fica em
`FirmwareStorage`, que também atende os pedidos de gravação de `BenchLink`.
O diagrama de firmware registra as responsabilidades e dependências.
`BenchLink::process_pending()` atende uma pendência do enlace por chamada.
`src/main.cpp` passou de 1.543 para 106 linhas.

**Problemas encontrados e soluções.** A simulação do controle recortava
auxiliares de `main.cpp` e inspecionava diretamente os controladores. Agora
compila `ControlLoop` e verifica as saídas publicadas, além do nível de EN
simulado. A primeira execução usou um contador de leituras habilitado
somente na injeção de ruído. O teste passou a verificar o offset medido
no diagnóstico do motor. Os testes do BURST e da leitura da NVS também
compilam seus módulos diretamente. A inspeção do ELF detectou chamadas
do tick que passaram para a flash. As definições desses auxiliares usam
`IRAM_ATTR` e o ELF confirma a localização. Ver §3.30 e §3.54.

**Evidências.** O ELF de 500 µs (`.cache/main-split/symbols-500us.txt`) mantém
`control_task`, `ControlLoop::step`, `wait_next_tick`, os auxiliares do tick e
`BurstCapture::publish` em `.iram0.text`. Builds de 500 µs e 100 µs aprovados,
com RAM de 26.824 B nos dois e flash de 331.055 B e 331.199 B, respectivamente
(antes: 26.816 B e 330.603 B). `pio check` passou com zero defeitos e
`clang-format --dry-run --Werror` passou nos arquivos alterados. A validação
PlantUML e os testes de coerência do diagrama passaram. A suíte completa sob
Xvfb passou com **554/554 testes** em 214,990 s. O tempo do tick em IRAM
e a estabilidade da montagem ainda dependem de ensaio na placa.

### 2.76 06/12/2026 — limite do equilíbrio adaptativo segue o limite de segurança da haste

**Motivação.** Com um peso constante, o pêndulo passou a equilibrar perto de 8°;
a referência adaptativa parou em 3,750° e a integração pausava acima de 5°. O
usuário pediu que o limite do batente fosse usado no lugar do limite fixo.

**Diagnóstico.** `LqrController::apply_settings` limitava a referência a
`min(balance_max_offset_mdeg, pendulum_limit_mdeg * 0,25)` — 3,75° com o limite
de 15° — e pausava a adaptação acima de `min(5°, limite/2)`. O
`balance_max_offset_mdeg` ativo (5000 mdeg) não era o teto efetivo porque o
limite de 25% dominava. Os batentes físicos medidos ficam em ±~85°, além do
limite de segurança do LQR (15°); o controle encerra em 15°, então esse é o
limite efetivo e o batente físico não pode ser ponto de equilíbrio.

**O que mudou.** `src/control/LqrController.{h,cpp}`: a referência máxima e a
janela de recuperação usam `pendulum_limit_mdeg`, o mesmo limite que desarma o
LQR; `restore_balance` valida a referência persistida contra ele. O campo
`balance_max_offset_mdeg` permanece em `BenchSettings` para preservar o layout da
NVS e do protocolo, mas não limita mais a adaptação (comentário em
`src/config/bench_settings.h`; manual na seção "Equilíbrio adaptativo em tempo
real"). `tests/test_balance_adaptation.cpp` ganhou a regressão
`check_high_offset_adaptation` (referência de 8° nas duas fontes) e o teste de
saturação passou a usar o limite de segurança de 1°.

**Problemas encontrados e soluções.** A primeira regressão simulava a haste em
8° com a referência em 0°; o transitório do LQR ultrapassava o limite de 15° e
encerrava o controle. O cenário real parte da referência já convergida; o teste
restaura uma referência validada de 8° antes de habilitar, que o código antigo
recusava (limite de 2°/3,75°) e que o novo aceita. Também não foi necessário
alterar o protocolo nem a NVS: o campo reservado evita perder a calibração
gravada na placa.

**Evidências.** `tests/test_balance_adaptation.py`: 3 testes OK (compilação do
controlador com `-Wall -Wextra -Werror` e execução do cenário de 8°);
`tests/test_settings_view.py` e `tests/test_lqr.py`: 44 testes OK;
`pio run -e esp32dev`: SUCCESS (RAM 26.824 B, flash 331.055 B);
`pio check -e esp32dev`: clangtidy e cppcheck PASSED, 0 defeitos; suíte completa
no Devcontainer sob Xvfb: **554 testes OK** em 206 s. A validação na placa com o
peso de 8° fica pendente.

### 2.77 06/12/2026 — diagnóstico da instabilidade, guarda de saturação por tensão e ajustes estáveis

**Motivação.** Sem peso externo (~0°), o pêndulo não conseguia estabilizar nem
convergir para o ponto de equilíbrio ao habilitar o LQR pela bancada.

**Diagnóstico.** A leitura passiva da telemetria em `/dev/ttyUSB0` mostrou a
placa desarmada por `fault=5` (`PENDULUM_LIMIT`), `current_q_ma = -555 mA`
(praticamente no teto de tensão `6,928 V / 11,577 Ω = 598 mA` → `55 mN·m`),
`validated_reference = +3,374°`, `reference = +4,198°`, `wheel_mean = -11,05 rad/s`
e `phase = 5`, com ajustes ativos em `IIR ordem 3` a 10 Hz, adaptação em
`1000 ms` / `3000 mdeg/s` e ganhos LQR a 60% (`-592480 / -69665 / -802`). A
análise de Nyquist da malha completa e as simulações com o `LqrController` e
`LowPassFilter` reais isolaram quatro causas combinadas:

1. `balance_adaptation_time_ms = 1000` acopla com o polo lento de descarga da
   roda (`−1,32 rad/s` a 60%), derrubando `min|1+L|` para `0,21` em `0,2 Hz`
   (`M_s = 4,7`, margem de fase `24°`) e provocando caça contínua (`rms_θ` de
   `1,3°–2,6°`). Em `5000 ms` / `500 mdeg/s`, `min|1+L|` sobe para `0,53`.
2. `filter_order = 3` a `10 Hz` dobra o atraso de grupo em relação à ordem 1
   (`32–45 ms` vs `16 ms`), derrubando a margem de fase em ~2 Hz para `23°`.
3. A 60% dos ganhos, a rigidez líquida `|K_θ|/J_p − mgl/J_p` cai para `45,8 s⁻²`;
   qualquer desvio acima de ~2,5° entre o equilíbrio real (`0°`) e o
   `+3,374°` gravado na NVS satura os `55 mN·m` da fonte e desarma em `< 1 s`.
4. Em `src/control/LqrController.cpp`, a guarda `|requested_nm| < 0,9 · limit_nm`
   e o teto de validação usavam só o limite de corrente (`0,276 N·m`), ignorando
   o envelope de tensão/fem (`0,055 N·m`) e deixando a adaptação integrar durante
   saturação de tensão.

**O que mudou.**
- `src/control/LqrController.{h,cpp}`: pré-cálculo em `apply_settings` do torque
  por tensão e da inclinação de fem (`Ke = Kt / 1,5`) quando `motor_resistance_mohm`
  e `motor_voltage_limit_mv` são positivos; `available_balance_torque_nm()`
  alimenta a guarda de saturação em `update_balance` (em `.iram0.text`) e
  `balance_torque_limit_nm` limita o critério de regime em `validate_balance_window`.
- `tests/test_balance_adaptation.cpp`: regressão
  `check_voltage_saturation_pauses_adaptation()` verificando pausa (`phase = 5`,
  referência intacta) sob saturação de tensão/fem a 60 rad/s e adaptação normal a
  10 rad/s.
- Placa: firmware gravado no perfil de 100 µs e ajustes estáveis aplicados em RAM
  por `SET` (`filter_order=1`, `balance_adaptation_time_ms=5000`,
  `balance_max_rate_mdeg_s=500`, ganhos a 80%: `-789974 / -92886 / -1069`), sem
  `SAVE` até a validação física em malha fechada. Ver §3.55.

**Evidências.**
- Build 500 µs: `pio run -e esp32dev` OK (`RAM 26.824 B`, `Flash 331.339 B`);
  `pio check -e esp32dev` PASSED (`clangtidy` e `cppcheck` com 0 defeitos).
- Build 100 µs gravado: `PLATFORMIO_BUILD_FLAGS="-D CONTROL_TICK_US=100" pio run
  -e esp32dev -t upload` OK (`RAM 26.824 B`, `Flash 331.467 B`, binário
  `331.872 B`, sha256
  `85b280d88ac27458eb7664015e3ad9cfdfc2415249ae91ab460c6a03f0621e23`, `movi a12,
  100` e `LqrController::update_balance` em `.iram0.text` conferidos no ELF;
  hash verificado pelo `esptool`).
- Testes e checagens no Devcontainer: `clang-format`, `ruff`, `validate_kconfig`,
  `pin_conflict_scan`, `render_architecture --check`, `test_balance_adaptation` +
  `test_firmware_services` + `test_lqr_continuous` + `test_motor_driver` (8 OK),
  `test_lqr` + `test_lqr_calibration` + `test_settings_view` +
  `test_setting_limits` (84 OK) e `test_controller` + `test_balance_persistence`
  + `test_low_pass_filter` + `test_bench_link` (16 OK).
- Conferência na placa após EN/RESET e `SET`: `set_status=OK`, `after_matches=true`,
  `fault=0`, `calibrated=1`, `state_ready=1`, `enable_level=0`, duties `0/0/0`,
  300/300 amostras válidas em 3 s, `control_work` 26 µs (máx. 87), `foc_work`
  13 µs (máx. 37). Resta validar a estabilização física na bancada e gravar na
  NVS com `SAVE` após confirmar.

### 2.78 06/12/2026 — retirada rápida da carga com o LQR ativo

A haste caiu ao retirar o peso depois de equilibrar aproximadamente a −5,5°.
O gráfico mostra a haste saindo do regime, a roda acelerando e a proteção
angular desligando o LQR. Uma consulta à placa somente com `GET` confirmou
`fault=5` (`PENDULUM_LIMIT`), `EN=0`, PWM zero e aquisição analógica de
1/1 ms. O perfil ativo usava IIR de ordem 3 a 10 Hz na haste, ganhos
`−592480 / −69665 / −802` e adaptação de 1 s limitada a 3°/s. A captura em
`.cache/load-release/board.json` descreve o estado após a parada.

No modelo mecânico identificado, com leituras quantizadas e usando o
`LqrController` e o filtro reais, um degrau de ±5,5° para 0° com o perfil
ativo disparou a proteção em 325–331 ms. A referência havia andado cerca de
0,17° ao desarmar. O LQR precisava reagir ao desvio de velocidade antes que
o motor perdesse autoridade. O IIR de terceira ordem atrasa a posição da
qual a velocidade é derivada. Com 6,928 V, 11,577 Ω e
`Kt=0,091888 N·m/A`, a estimativa de torque disponível cai de 55 mN·m
no repouso para 33 mN·m ao acelerar no sentido de uma roda a 45 rad/s.
O limite calculado a partir de 3 A era 276 mN·m. O registro de 2.77
descrevia a guarda de tensão, mas ela faltava nesta árvore.

O firmware usa a margem direcional de tensão e força contraeletromotriz
para o anti-windup do equilíbrio adaptativo. Em saturação, permite
ajustar a referência quando isso alivia o pedido e limita o passo ao
torque zero. A coleta para validação pausa nesse trecho. Os ganhos e
filtros foram sintonizados em conjunto no modelo para a haste reagir
enquanto a adaptação descarrega a roda. O perfil de ensaio usa:

| Ajuste | Valor |
| --- | ---: |
| Fonte e períodos de aquisição da bancada | analógica, 1/1 ms |
| IIR de ângulo, motor / haste | ordem 1, 20 / 12 Hz |
| Cortes de velocidade, motor / haste | 20 / 12 Hz |
| Período LQR | 250 µs |
| Ganhos em micro, ângulo / velocidade da haste / roda | −987467 / −325102 / −6000 |
| Adaptação habilitada, tempo e taxa máxima | sim, 1 s, 3°/s |

Nos dois casos de regressão com ruído analógico sintético de 0,65° RMS,
os picos foram de 7,33° e 7,10°. Nove segundos após a retirada, os erros
de ângulo eram de 0,26° e 0,39°. A referência ativa ficou a 0,10° e 0,01°
do equilíbrio modelado. A referência persistível só pode ser substituída
com a janela normal de validação. Outras realizações de ruído nesse nível
e cenários com impulso de retirada e variação da planta ainda dispararam
a proteção em simulação. A faixa de perturbações recuperáveis depende da
margem elétrica e da qualidade da medição.

**Evidências.** `tests/test_balance_adaptation.cpp` cobre saturação
direcional com os dois sinais da roda e remoção do peso nos dois lados.
A regressão da guarda falha na revisão anterior. No Devcontainer,
`pio run -e esp32dev`, `pio check -e esp32dev`, Ruff, Kconfig, pinos e
arquitetura passaram. A suíte sob Xvfb passou com 554 testes. No código
final, os 8 testes focados de adaptação, controle, serviços e LQR contínuo
passaram e o ELF manteve a guarda na IRAM. O build reportou a divergência
de configuração entre os 4 MB esperados pela placa da PlatformIO e os
2 MB em `sdkconfig.esp32dev`.
`.cache/load-release/` contém a captura passiva, o perfil proposto e os
logs. A placa ficou desarmada após a consulta. A gravação, a aplicação
do perfil e a retirada de carga na bancada ainda dependem de autorização
e ensaio físico.

### 2.79 06/12/2026 — amortecimento após inserir uma carga constante

O gráfico de inserção de carga apresentou picos espaçados em cerca de 3 s
com amplitude decrescente. A consulta `status` pela ponte da bancada confirmou
IIR de ordem 3, corte da haste de 10 Hz, ganhos a 60%
(`−592480 / −69665 / −802`) e adaptação de 1 s com limite de 3°/s.
O controle estava ativo e sem falha no instante da leitura. A consulta
preservou o estado da placa.

No modelo, o torque da roda é interno ao conjunto. Desprezando o atrito
no pivô e o impulso da inserção, a variação do momento angular total é
a integral do torque gravitacional. Se haste e roda começam e terminam
em repouso, essa integral é zero. Na faixa angular do LQR, o torque muda
de sinal ao cruzar o novo equilíbrio. Por isso, a meta prática é reduzir
o sobressinal e as oscilações subsequentes, mantendo margem de torque
e prazo aceitável de descarga da roda.

A simulação nativa usou `LqrController` e `LowPassFilter`, com
quantização dos encoders e saturação aproximada por tensão. A primeira
varredura indicou que reduzir a adaptação isoladamente, com os ganhos
ativos de 60%, ainda pode resultar em parada pelo limite angular. Na
comparação seguinte, manteve-se aquisição analógica de 1/1 ms, LQR de
250 µs, IIR de ordem 1 com 20/10 Hz, cortes de velocidade de 5/10 Hz
e ganhos `−789974 / −92886 / −1069`. Para um deslocamento de equilíbrio
de 0° a −3,1° em 600 ms e ruído sintético de 0,15° RMS:

| Tempo / taxa máxima | Sobressinal após cruzar −3,1° | Pico da roda | Acomodação |
| --- | ---: | ---: | ---: |
| 1 s / 3°/s | 3,13° | 33,2 rad/s | 10,30 s |
| 5 s / 0,5°/s | 1,04° | 44,7 rad/s | 10,05 s |
| 4 s / 0,75°/s | 1,35° | 42,6 rad/s | 7,55 s |
| 8 s / 0,4°/s | 0,82° | 46,9 rad/s | 16,52 s |

Acomodação é a entrada permanente nas faixas de ±0,5° em torno do novo
equilíbrio e ±2 rad/s de velocidade relativa da roda, nos 29 s
simulados após a inserção.
Foram 36 casos por sintonia, com quatro sementes, ruído de 0,15° a
0,65° RMS e tempos de inserção de 0 a 1,2 s. Os maiores sobressinais
foram 3,81°, 1,27°, 1,64° e 1,03°, respectivamente. O perfil de
5 s / 0,5°/s é o candidato inicial para suavidade. O de 4 s / 0,75°/s
privilegia o tempo de acomodação.

**Evidências.** `.cache/load-insertion/board.json`, `results.csv` e
`refined.csv` no mesmo diretório. O ensaio modela a mudança do centro
de massa mantendo a inércia nominal, sem impulso da mão. A nova
sintonia aguarda validação física com a mesma carga, observando o
ângulo, a referência, a rotação da roda e a saturação do motor.

### 2.80 07/12/2026 — vistas do modelo 3D no README

**Motivação.** O README indicava onde estavam o modelo e a referência de
impressão, mas não mostrava o conjunto montado nem a separação das peças.

**O que mudou.** `docs/modelo_3D.png` e `docs/modelo_3D_explodido.png`
passaram a acompanhar o repositório. A seção "Modelos 3D" do README exibe a
montagem e a vista explodida e um parágrafo curto com base, coluna, motor e
volante. O caminho do modelo foi generalizado de `3d/modelo_3D.FCStd` para
`3d`, que reúne as versões do CAD.

**Evidências.** Commit `faca062` com as duas imagens e o README. Os caminhos
relativos usados no README existem na árvore; as imagens têm 1920 × 1043 px.
Nenhum código ou teste foi alterado.

### 2.81 07/12/2026 — captura autônoma com ou sem USB

**Motivação.** Manter a estabilização iniciada pelo levantamento manual ao
desconectar o computador, com a placa alimentada pela fonte externa.

**O que mudou.** A captura local independe do heartbeat, inclusive durante a
janela de captura. A sessão de observação fecha a serial sem enviar `DISABLE`.
Uma parada explícita pendente e o cancelamento da calibração de LQR continuam
tratados no fechamento. O firmware desarma os acionamentos comandados pela
bancada quando o heartbeat expira. As proteções do LQR e do FOC também se aplicam
à captura local.

**Problemas encontrados.** O heartbeat enviado pela bancada só para observar
a telemetria impedia a captura autônoma. Fechar a sessão também desarmava a
ponte por `DISABLE`. As duas regressões reproduziram esses comportamentos
antes da correção (§3.57).

**Evidências.** O teste de controle com PWM, ADC e encoders simulados verifica
captura com heartbeat recente, torque e ponte ativos depois do timeout,
desarme por limite angular e timeout do `ENABLE` serial. O teste da bancada
verifica o fechamento após `GET` sem enviar `DISABLE`. `pio run -e esp32dev`
aprovado no Devcontainer, `pio check` sem defeitos e **554/554 testes** sob
Xvfb. O build sinalizou a divergência já registrada entre a flash da definição
da placa (4 MB) e a do `sdkconfig` (2 MB).

**Ensaio físico.** O esptool gravou e verificou os hashes do perfil de 100 µs
(`firmware.bin` com 348.416 B e SHA-256
`4fc981fff3dc30bf845b55319355139688443d32a2f51da617f65d5bd1da45c0`). Após EN,
a placa reportou alinhamento válido. O levantamento manual ativou o LQR com o
monitor enviando heartbeat, sem comando `ENABLE`. Antes da retirada, o último
quadro mostrava LQR ativo, `EN=1` da ponte, falha zero e haste a 0,24°. A
serial retornou 11,01 s depois. O timestamp do controle passou de 40,644 s a
8,882 s, com LQR desligado e reset `ESP_RST_WDT` (`cpu_0_reset_reason=0x10`).
O usuário observou a queda. Houve ainda um segundo reset (`ESP_RST_SDIO`,
`cpu_0_reset_reason=0x06`) já com o USB reconectado.

Na repetição com a ponte desarmada, o relógio da placa continuou durante os
6,01 s de interrupção da serial e o usuário observou que o LED de alimentação
apagou ou piscou. `DISABLE` teve confirmação `OK` e a ponte terminou em `EN=0`.
Nenhum `SET` ou `SAVE` foi enviado. Registros locais em
`.cache/usb-autonomous/board.ndjson` e `.cache/usb-autonomous/disarmed.ndjson`.
O ensaio de continuidade da estabilização segue reprovado (§3.58).

### 2.82 07/12/2026 — commits do trabalho pendente

**Motivação.** O firmware, a bancada, a documentação e a configuração do
ambiente permaneciam na árvore de trabalho sem commit. Separar as frentes
deixa o histórico legível e permite revisar ou reverter cada assunto sem
misturar documentação e código.

**O que mudou.** As alterações pendentes foram commitadas em seis frentes:
`c6ea3c5` reestrutura o firmware e o protocolo da bancada; `871a42f` adiciona
o tema e o ícone; `b41d091` refatora a bancada e o gêmeo digital; `2dd5588`
atualiza o histórico e os diagramas; `433f33c` atualiza as instruções e o
README; e `466ec55` atualiza o ambiente e as ferramentas. As imagens do modelo
3D já estavam em `faca062`.

**Evidências.** `git status --porcelain` ficou vazio depois do último commit.
O código e os testes são os mesmos validados nas seções 2.78 a 2.81. No
Devcontainer passaram `pio run -e esp32dev`, `pio check -e esp32dev`, Ruff,
`validate_kconfig.py`, `pin_conflict_scan.py`,
`render_architecture.py --check` e os 554 testes sob Xvfb.

### 2.83 07/12/2026 — exceção para `3d/modelo_3D.mitcad` no `.gitignore`

**Motivação.** Permitir versionar `3d/modelo_3D.mitcad` mantendo ignorados os
demais arquivos e subdiretórios não rastreados em `3d/`.

**O que mudou.** Em `.gitignore`, a regra `3d/` foi substituída por `3d/*`
seguida da negação `!3d/modelo_3D.mitcad`, necessária para que o Git percorra
o diretório `3d/` e aplique a exceção.

**Problemas encontrados.** Nenhum.

**Evidências.** `git check-ignore 3d/modelo_3D.mitcad` retornou código 1 (não
ignorado), `git check-ignore -v 3d/modelo_3D.mitcad` apontou a regra de negação
`.gitignore:27:!3d/modelo_3D.mitcad`, `git status -s` passou a listar
`?? 3d/modelo_3D.mitcad` e os demais itens não rastreados em `3d/` permaneceram
ignorados em `git status -s --ignored 3d/`. Nenhum código ou teste foi alterado.

## 3. Problemas enfrentados e soluções

Cada problema traz sintoma, causa, correção, como evitar regressão e a
evidência. As datas são as do relato ou da medição.

### 3.1 Motor não se move (19/10/2026)

- **Sintoma.** Nenhum comando movia o motor. Os ensaios de identificação não
  concluíam e, em alguns testes, a placa reiniciava.
- **Causa.** Dois problemas somados. (1) Acoplamento das fases nos cabos do
  encoder: os cabos de encoder e de fase corriam juntos por até ~50 cm, e ligar
  o PWM corrompia leituras (CONF no modo ADC; transação ou salto de ângulo no
  I2C). (2) A recuperação do periférico I2C do ESP-IDF 5.5.3 reconectava os
  pinos antes de reiniciar o periférico e mascarar interrupções; a ISR síncrona
  também não mascarava os bits de NACK, timeout e arbitragem que dispararam. O
  resultado era `Interrupt wdt timeout on CPU0` (motivo de reset 5) e a task
  não conseguia concluir STOP nem recuperar o periférico.
- **Correção.** Separar as rotas de sinal e de potência; aplicar a mesma ordem da
  correção da Espressif (reiniciar, desativar/limpar interrupções, restaurar
  timing/filtro e só então liberar o barramento) e mascarar os bits de erro na
  ISR síncrona, reabilitando as interrupções na transação seguinte. A falha
  continua sendo devolvida à aquisição e as proteções do motor permanecem.
- **Como evitar regressão.** Testes simulam a reconexão com periférico travado:
  o código original reproduz a sequência que dispara interrupções e o corrigido
  preserva a configuração e permite continuar. Acompanhar **Períodos perdidos** e
  a linha **Driver**; manter cabos separados; não aumentar o limite de corrente
  para contornar falha de comunicação.
- **Evidência.** Diagnóstico de 19/10 em `.cache/motor-diagnosis/diagnostico.md`.
  Com as fases de P1 desconectadas, o teste de PWM passou nas duas interfaces:
  ADC 77 quadros / 0 motor inválido / 0 I2C inválida / 0 períodos perdidos e I2C
  76/0/0/0, contra 72/3/4/22 com as fases conectadas. Com cabos afastados e a
  correção do I2C, a identificação concluiu 7 pares em ADC e I2C (127 quadros,
  nenhum inválido, nenhum período perdido). O teste sem encoder completou 3 s
  com movimento registrado e sem reset. A identificação física continuou parando
  por falhas do encoder ao ligar PWM, em ADC e em I2C; reduzir o barramento a
  100 kHz não eliminou as falhas.
- **Cuidado pendente.** A escala dos shunts (10 mΩ e ganho 50) é a do exemplo 7
  da MKS; a documentação local de variantes cita 1 mΩ. A diferença é de fator
  dez e precisa ser confirmada pela marcação física da placa. A correlação entre
  PWM e corrente medida nesta V3.2 Plus prevalece sobre a referência: os dois
  canais crescem com a corrente positiva, `I = (leitura_mv − offset_mv) / 500`,
  `Ic = −Ia − Ib`.

### 3.2 Upload fica em Connecting / BOOT-EN manual

- **Sintoma.** `pio run -t upload` para em `Connecting` e a placa continua
  rodando o firmware antigo. Em 08/11 duas tentativas falharam e nada foi
  gravado.
- **Causa.** Nesta bancada o auto-reset (DTR/RTS) não está ligado ao adaptador
  serial. A placa só entra no bootloader com o gesto manual.
- **Correção.** Segurar **BOOT**, apertar e soltar **EN** (ou reconectar o USB
  com BOOT pressionado) e soltar BOOT; depois do upload apertar **EN** para sair
  do bootloader. Em placas com somente RESET/RST, ligar IO0 a GND durante a
  gravação, pressionar RESET se necessário e retirar o jumper ao terminar. Em
  09/11 o watcher detectou o modo de gravação e gravou; o `pio upload` falhou no
  reset inicial e caiu para `write_flash` direto.
- **Como evitar regressão.** Procedimento documentado no README; GPIO0 é
  reservado para boot/gravação e Kconfig, CMake e driver rejeitam seu uso pela
  aplicação (há teste dedicado). A net `I_0` da MKS é GPIO15; a
  [seleção de boot da Espressif](https://docs.espressif.com/projects/esptool/en/latest/esp32/advanced-topics/boot-mode-selection.html)
  descreve o modo de gravação. Fechar bancada e monitor serial antes de gravar.
- **Evidência.** Commit `bbba8a5` (*Documenta a gravação com BOOT/EN manual*),
  README, sessões de 08/11 e de 09/11.

### 3.3 Recuperação I2C e aquisição contínua dos AS5600

- **Sintoma.** Ângulo da roda em degraus de ~100 ms, mesmo com quadros a cada
  5 ms; amostras inválidas intermitentes; reset por watchdog de interrupção.
- **Causa.** O AS5600 permanecia nos modos de economia (`PM`/`WD`), o `OUT`
  não era confirmado e, no modo analógico, uma transação I2C por amostra pesava
  na aquisição. O datasheet define intervalos de 5, 20 e 100 ms nesses modos, e
  o watchdog pode selecionar LPM3 após um minuto sem movimento — incompatível
  com a comutação e o LQR a poucos milissegundos.
- **Correção.** Antes de aceitar amostras, o firmware verifica `CONF_H/L`,
  configura OUT, força modo contínuo `PM=00` e desliga o watchdog `WD=0`; a
  primeira amostra após escrever é descartada para estabilização. A conferência
  de `CONF_H/L` é cacheada por 100 ms (aplicar ajustes força nova conferência);
  no modo I2C confere `PM`/`WD` e preserva OUT. A aquisição publica cada
  encoder ao concluir a própria leitura, sem esperar o outro.
- **Como evitar regressão.** Diagnóstico por etapa (`CONFIG_READ`,
  `CONFIG_WRITE`, `CONFIG_VERIFY`, `STATUS_READ`, `ANGLE_READ`,
  `SETTLING`, `ADC`, `MAGNET`) e teste que simula periférico travado. Medir a
  renovação do ângulo em giro, não só a cadência dos quadros.
- **Evidência.** Em 03/11 o ângulo da roda passou a renovar em mediana de 5 ms
  durante o giro, em vez de saltos a cada 100 ms
  ([encoder_continuous_mode_2026-11-03.json](measurements/encoder_continuous_mode_2026-11-03.json)); validação I2C com
  4.991 quadros sem amostras inválidas.

### 3.4 Parada intermitente na operação contínua (03/11/2026)

- **Sintoma.** O LQR desligava sozinho após ~17,55 s, com a haste perto de 0°,
  sem timeout nem período perdido.
- **Causa.** A primeira amostra rejeitada foi do ADC do motor: 3063 mV na
  passagem por 0/360°, acima do máximo aceito de 3046,78 mV com a tolerância; a
  amostra seguinte, 5,31 ms depois, mediu 2976 mV. Era ruído na passagem de
  volta, não falha do encoder.
- **Correção.** O firmware repete no máximo duas conversões ADC fora da faixa ou
  saturadas por amostra, mantendo a exigência da quantidade configurada de
  conversões novas e válidas. Não amplia a faixa, não usa ângulo antigo e não
  troca para I2C. A interface substituiu o aviso antigo de habilitação pelo
  motivo da parada, inclusive quando a falha ocorre antes do primeiro quadro
  habilitado; o firmware publica a parada sem esperar o próximo período de 50 ms
  da telemetria de controle.
- **Como evitar regressão.** Um erro persistente continua invalidando a amostra
  e desligando o motor. A linha **Driver** mostra causa, etapa, idade, intervalo,
  limite temporal, duração do ciclo FOC e, quando houve leitura, as três
  correntes, o pico e o limite no instante da falha. Conferir **Períodos
  perdidos** e a faixa calibrada antes de suspeitar do controle.
- **Evidência.** [lqr_continuous_2026-11-03.json.gz](measurements/lqr_continuous_2026-11-03.json.gz) conserva a
  primeira amostra rejeitada e o trecho bruto. Depois da correção, a operação
  contínua foi observada por **149,24 s**, com 29.680 quadros de ângulo, 41,14
  voltas da roda, nenhuma amostra inválida, falha ou período perdido, e ADC de
  +0,059° ± 0,182° nos últimos 10 s
  ([lqr_continuous_verified_2026-11-03.json](measurements/lqr_continuous_verified_2026-11-03.json)).

### 3.5 Custo do caminho quente e subida até 10 kHz

- **Sintoma.** Picos de 150–250 us (até 287–399 us) no tick com a ponte armada;
  o tick de 4 kHz pulava ~3,6% dos períodos e o de 10 kHz só passou a ser
  estável depois da mudança para IRAM.
- **Causa.** O laço rodava do flash (40 MHz, DIO) e o `bench_link_task` do outro
  núcleo disputava o cache, gerando *cache miss* de instrução; havia soft-float
  `double` no caminho quente, espera ocupada de ~300 us pelo ADC, degraus de
  torque na cadência do controle (réplicas de 200/400/600 Hz), `sqrtf`,
  arredondamento de offsets e API do LEDC dentro do tick, e o agendamento
  relativo do LQR deslocava fase quando um tick atrasava.
- **Correção.** Funções quentes em IRAM; LEDC em IRAM; `sqrtf` trocado por
  comparação de quadrados (raiz só quando satura); offsets arredondados uma vez
  por calibração; ADC1 contínuo com DMA a 20 kHz (10 kHz por canal) para as
  correntes; filtros e ângulos em float (o acumulador desembrulhado continua
  `double` porque cresce sem limite com a roda girando); núcleo do LQR em float
  com constantes derivadas em `apply_settings`; alvo de corrente interpolado no
  tick (first-order hold) ao longo de `control_period_us`; build `-O2` a
  240 MHz; grade absoluta (`next_control_us += período`); contagem de ticks
  perdidos por tempo absoluto; tabela de seno e cosseno de 256 segmentos; reuso
  de cosseno e seno do Park no inverso de Park.
- **Como evitar regressão.** O diagnóstico publica a duração do controle e do
  FOC (média e máximo desde o relatório anterior); `scripts/count_hotspots.py`
  ranqueia o custo estático do `firmware.elf` (instruções + chamadas de
  soft-float); `BURST` mede o ripple; o benchmark compara presets de taxa; o
  giro de 12 s estressa a fila e a contagem de ticks.
- **Evidência.** Tabela em [2.5](#25-09112026--caminho-quente-double-para-float-adc-contínuo-iram-e-10-khz):
  4 kHz com 48/85 us de controle e ~0 perdas; 8 kHz com 45/86 us e 0,016% de
  perdas; 10 kHz com 44–45/135–136 us e ~0,07% de perdas. Antes do IRAM, o tick
  de 4 kHz ficava em 153–156 us de média e 287–383 us de máximo. Suíte de 430
  testes, `pio run` e `pio check` passaram; depois, 455 testes.

### 3.6 Oscilação e sintonia do controle manual e do LQR (08–09/11/2026)

- **Sintoma.** O usuário relatou: "o controle do motor não está bom, ele está
  oscilando e nunca chega e mantém na posição alvo". A roda fazia um passeio
  lento em torno do alvo.
- **Causa.** Atrito estático de rompimento de ~0,0045 N·m (dinâmico de
  ~0,0025 N·m) e ruído de velocidade de ~0,35 rad/s depois do passa-baixas de
  20 Hz. Com os ganhos antigos (`Kp_v` 0,005; `Ki_v` 0,01; `Kp_pos` 2) o erro
  necessário para o termo proporcional vencer o atrito era 0,45 rad; só o
  integrador movia a roda, em ciclos lentos de 10–20 s, com excursões de até
  0,16–0,2 rad, e o degrau de 0,950 rad chegava a 0,176 rad de sobressinal.
- **Correção.** Ganhos manuais novos: 0,02 N·m/(rad/s), 0,002 N·m/rad e
  8 s⁻¹, como valores iniciais do firmware e do formulário. Reduzir o integral e
  aumentar os proporcionais diminuiu o passeio e o sobressinal sem saturar a
  tensão.
- **Como evitar regressão.** Ensaios de posição com retenção longa e degraus;
  lembrar que ganhos, referências e limites manuais são temporários e não entram
  no `SAVE`; um integral grande com o rotor parado volta a produzir
  aderência/deslizamento.
- **Evidência.** [manual_position_2026-11-08.json](measurements/manual_position_2026-11-08.json); ensaio de
  08/11 com sobressinal de 0,017 rad, retenção de 60 s com erro entre −0,021 e
  +0,018 rad (pico a pico 0,039 rad, uma excursão acima de 0,02 rad), degraus
  com sobressinal de 0,017–0,025 rad e velocidades de 0,959 e 2,957 rad/s para
  referências de 1 e 3 rad/s. Restam escorregamentos ocasionais de até ~0,02 rad
  quando um pico de ruído vence o atrito estático; não é um servo de precisão.
- **Sobre o LQR.** A "oscilação" da repetição de 02/11 foi perturbação aplicada
  pelo operador: o ensaio estabilizou ~10 s, apresentou movimentos crescentes,
  saturou a tensão e desligou pelo limite angular em 11,3 s. O ensaio de 03/11 e
  a compensação adaptativa de 04/11 removeram o giro unilateral da roda;
  permaneceu ondulação. No ensaio de 04/11 foram 10.953 estados de controle
  habilitado sem falha do controlador ou do driver.

### 3.7 GUI: texto justificado, telas menores e MIT-SHM

- **Sintoma.** Texto correndo rápido demais e ilegível por causa da
  justificação; interface ruim em tela menor, com rolagem e espaço vazio; GUI
  não abre com `BadValue / MIT-SHM / X_ShmPutImage`.
- **Causa.** O status era reescrito com reflow e altura variável; o cabeçalho
  tinha ~258 px e as colunas eram fixas; o IPC do X11 no container era
  incompatível com o MIT-SHM. O container usa X11/OpenGL 3 e Mesa, compartilhando
  `/tmp/.X11-unix` com o host; Wayland precisa de XWayland e `DISPLAY`.
- **Correção.** Status em uma linha por grandeza (`PARÂMETRO: VALOR`), com
  largura e precisão fixas, `—` para indisponível, altura fixa e texto reescrito
  no máximo a cada 0,25 s (desenho a ~30 Hz); containers com altura fixa; layout
  responsivo com breakpoints e altura calculada; botão **Ajuda** removido;
  nenhuma rolagem horizontal; para o MIT-SHM, aplicar os mounts e `--ipc=host`
  com **Dev Containers: Rebuild Container** (atualizar pacotes ou reiniciar o
  terminal não aplica).
- **Como evitar regressão.** `verify_bench_workflows` mede rolagem, overflow de
  `mvText` e alturas fixas em 1920x1080, 1366x768, 1366x700, 1280x800 e
  900x650; `tests/test_gui.py` cobre aviso de sensor longo, **Escala e zoom** e
  dial da aba 2; capturas em `docs/measurements/bench_layout_2026-11-08/`.
- **Evidência.** Cabeçalho de ~258 px para 104 px em 1366x768; rolagem (0,0) em
  quatro tamanhos; 43 a 71 `mvText` conferidos por tamanho sem overflow; 400
  testes; recepção de 1000/1000 quadros com o gêmeo ligado e desligado.

### 3.8 Gêmeo digital desenhando pose estranha (14/11/2026)

- **Sintoma.** O pêndulo aparecia numa posição estranha depois da calibração dos
  batentes; a haste era desenhada fora do curso. O usuário pediu para conferir,
  corrigir e garantir que não acontecesse de novo.
- **Causa.** Quatro fatores. (1) A calibração dos batentes não posiciona a haste:
  ela só recalcula um zero. (2) O zero em uso (28,489°) estava ~31,5° fora do
  centro real do curso. (3) A calibração automática do LQR excitou a roda com a
  haste fora do apoio e o torque de reação derrubou a haste até ~+144°.
  (4) A geometria do gêmeo assumia o curso de ±90° e recortava o desenho.
- **Correção.** Medir o centro de novo, aplicar com `SET` e gravar com `SAVE`
  (zero 357,000°, pose no apoio em 84,55°/85,09°); `_layout` contido para
  qualquer ângulo; aviso "fora do curso dos batentes" quando |θ| > 100°; guarda
  de apoio (80–100°, haste < 0,15 rad/s, roda < 1 rad/s e haste em repouso antes
  da excitação) com orientação ao operador a cada 0,5 s e mensagem de falta de
  apoio no fim do ensaio; mensagem de fim da calibração na barra de comandos.
- **Como evitar regressão.** Testes de layout em 210x175 a 380x320 e de ângulo
  de 144°; testes da faixa 80–100° e do bloqueio da medição da roda sem apoio;
  não voltar a assumir o curso de ±90° no desenho nem remover a guarda sem teste
  que a cubra.
- **Evidência.** [pendulum_center_2026-11-14.json](measurements/pendulum_center_2026-11-14.json)
  (apoios antes/depois, curso 170,33°, centro −31,489°, zero 357000, `SET` pedido
  2 e `SAVE` pedido 3 com status `OK`, pose 84,55°/85,09°, limitações),
  `.cache/lead/zero_fix.json`, diffs de `twin_view.py` e `lqr_calibration.py` e
  os testes citados. **Resolvido em 14/11/2026**; a persistência do zero após
  reboot não foi verificada. Trabalho não commitado.

### 3.9 Placa silenciosa após tentativa de modo boot (09/11/2026)

- **Resolvido em 14/11/2026.** A placa voltou com reenergização/EN: a sessão de
  verificação leu protocolo v10, telemetria OK a 200 Hz e motivo de reset
  "energização" (`reset_reason` 1), sem erros
  (`.cache/bench_control/sessao_20261114_033422/results.json`). Em seguida o zero
  novo foi aplicado e gravado com `SET` e `SAVE` confirmados (ver 2.6 e
  [pendulum_center_2026-11-14.json](measurements/pendulum_center_2026-11-14.json)).
- **Sintoma.** Depois da tentativa de gravar a variante `tick_250`, o esptool
  passou a responder `No serial data received` em 4+ tentativas e em polling de
  200 s; a telemetria ficou em zero. Toggles de DTR/RTS via pyserial e
  `usbreset` no CH340 não tiveram efeito.
- **Causa.** A placa ficou em reset (botão preso ou sequência BOOT/EN
  incompleta); a serial completamente silenciosa indica reset e não aplicação
  rodando. Não é falha do firmware: o firmware de 10 kHz já estava gravado.
- **Correção.** Soltar os botões e apertar **EN/RESET** (ou replugar o USB sem
  BOOT). O watcher de gravação espera o modo boot em vez de insistir; o binário
  final ficou em `.cache/lead/final/` para regravar quando necessário. A placa
  voltou em 14/11 com reenergização.
- **Como evitar regressão.** Documentar o gesto manual e não deixar BOOT
  pressionado depois do upload; em caso de silêncio, conferir alimentação, cabo
  e botões antes de repetir a gravação.
- **Evidência.** Handoff de 09/11 (Round 32) e mensagens da sessão
  `20261109-033205-421e1100`.

### 3.10 Calibração ADC/I2C, offsets e alinhamento de corrente

- **Sintoma.** Amostras ADC inválidas ou saturadas; erro genérico `0x103`;
  `CURRENT_ALIGNMENT` na identificação; correntes aparentes fora do esperado.
- **Causa.** Em OUT FULL o ADC satura perto de 3,1 V (raw 4095) e a amostra vira
  `ADC_SATURATED`; os offsets de corrente precisam de 128 amostras (~64 ms) com
  a ponte desabilitada; a escala dos shunts precisa ser confirmada pela marcação
  física (10 mΩ e ganho 50 no firmware; a documentação local de variantes cita
  1 mΩ); a polaridade pode variar entre placas (o esquema Deng FOC 3.0 mostra U7
  invertido em relação a U6); e o alinhamento só pode concluir se as correntes
  responderem (Ia positiva, pelo menos 10 mA, e Ib negativa perto de −Ia/2).
- **Correção.** OUT **REDUCED (10–90% VCC)** nos dois encoders (330..2970 mV,
  longe do fundo de escala); calibração de 32 faixas com resíduo máximo e
  refinamento local de 1° perto do centro; offsets antes de armar e de cada
  habilitação; diagnóstico de tensões/offsets separado do instantâneo de
  correntes; alinhamento interrompido se a resposta de corrente não vier;
  repetição de até duas conversões por amostra; conferir
  `M0_OUT1_CS_GPIO=39` e `M0_OUT2_CS_GPIO=36`.
- **Como evitar regressão.** `WireCurrentSenseDiagnostic` (tipo 10) informa
  tensões calibradas e offsets; `CURRENT_ALIGNMENT` preserva as médias da janela
  usadas na decisão; há testes de calibração, de GPIO0 e do caminho analógico;
  uma placa nova exige nova validação.
- **Evidência.** Calibração de 03/11 com RMS de 0,249° para 0,137° e três nós
  atualizados; offsets de 128 amostras (~64 ms); alinhamento de 19/10 com 2 V e
  sete pares nas duas interfaces
  ([motor_alignment_2026-11-03.json](measurements/motor_alignment_2026-11-03.json)).

### 3.11 Controle não estabilizando a haste (15/11/2026)

- **Sintoma.** Com a haste perto da vertical o controle interrompia com
  "intervalo inválido entre amostras" (falha 4) ou, no teste manual, saturava o
  torque sem trazer a haste para 0°; a roda chegou a ~83 rad/s e o driver falhou
  em 8,9 s.
- **Causa.** (1) A aquisição em 2 ms por encoder, com 4 conversões e IIR de ordem
  3, produzia intervalos maiores que 1,5× o período nominal; o controlador
  rejeita o intervalo e desabilita — a falha se enquadrava mesmo com o motor
  desarmado. (2) A planta/zero mudaram desde a identificação de 03/11 (curso dos
  batentes de 177,888° para 170,33° e zero novo), então os ganhos antigos não
  garantem a estabilização; o teste manual mostrou torque saturado e roda
  acelerando.
- **Correção.** Aplicar o conjunto analógico validado em 03/11 (5/5 ms, IIR 1 a
  40/30 Hz, cortes 20/15 Hz, LQR 5 ms) — a falha de amostragem desapareceu em 60 s
  (0 períodos perdidos). A estabilização depende da **calibração automática do
  LQR** para a planta atual, que identifica gravidade/direção/equilíbrio,
  recalcula ganhos e zero e valida por 25 s; ela exige a haste apoiada num
  batente (80–100°) e dois posicionamentos manuais.
- **Como evitar regressão.** Sempre iniciar o LQR com a haste apoiada e o zero do
  centro aplicado; não rodar a rotina com a haste fora do batente (a guarda
  recusa); não fechar a GUI/sessão durante a rotina; após mudanças mecânicas,
  refazer centro dos batentes, refinamento ADC e calibração automática do LQR.
- **Evidência.** `.cache/lead/validated_set.json` (SET e janela de 60 s),
  `.cache/lead/closed_loop_test.json` (torque saturado, roda 83 rad/s, falha 7),
  `.cache/lead/lqr_calibration_run.log` (guarda de apoio e encerramento por
  prazo) e `.cache/lead/restore_gains.json`. Estado final de 15/11: desarmada,
  EN baixo, duties 0, zero 357000, aquisição 5/5 ms e ganhos restaurados.
- **Continuação de 15/11 (diagnóstico e centro pela vertical).** A auditoria
  commit a commit do caminho θ → torque → reação não encontrou inversão de sinal
  ou de unidade no firmware: a equação do LQR, o comando de corrente, o Park e o
  inverso de Park e o ajuste de zero são os mesmos de 26/10, e `pendulum_reverse`
  e `motor_reverse` continuam 0. Os ensaios manuais de 15/11 foram feitos com a
  haste segurada à mão: com a mão no lugar a roda satura sem dizer nada sobre a
  malha livre, e o conjunto analógico aplicado tampouco incluiu o zero e a curva
  ADC de 14/11. A correção parcial é a calibração do centro pela vertical (2.8 e
  4): usar a pose vertical do operador como zero, com o motor desligado, evita o
  torque contínuo que gira a roda até o limite. A validação física desse botão e o ensaio de malha
  fechada continuam pendentes; a GUI aberta em 15/11 é anterior à mudança e
  precisa ser reaberta para carregar o botão.

### 3.12 Calibração do encoder recusada com o formulário editado (15/11/2026)

- **Sintoma.** **Calibrar com o motor e salvar** (aba 2, Sensores e calibração)
  não girava o motor: só aparecia "Aplique os campos editados antes de calibrar"
  logo abaixo do botão, com a placa conectada, em ANALOG e com telemetria ativa.
- **Causa.** A rotina comparava o formulário inteiro com o conjunto aplicado e
  recusava qualquer diferença. O alinhamento do motor copia polos, R, L, KV e Kt
  para o formulário e a medição do centro pelos batentes altera só o zero da
  haste; nenhum desses campos participa da coleta da curva ADC, mas todos
  bloqueavam o botão. Liberar a guarda sem mais mudanças descartaria essas
  edições: o `SET` da calibração partia do conjunto ativo e
  `write_settings_form` reescrevia o formulário inteiro.
- **Correção.** A coleta usa o conjunto que a placa executa (`active_settings`)
  e a calibração aplica apenas os campos dela; as edições pendentes continuam no
  formulário e o aviso final lembra de aplicar. Detalhes em 2.9.
- **Como evitar regressão.** `tests/test_gui.py`:
  `test_spin_calibration_runs_with_pending_form_edits_and_keeps_them`,
  `test_calibration_uses_the_applied_read_mode_instead_of_the_edited_form` e
  `test_manual_calibration_collects_with_pending_form_edits` falham se a
  comparação do formulário voltar a bloquear, se o `SET` levar campos pendentes
  ou se o formulário for reescrito e perder as edições.
- **Evidência.** Suíte completa no devcontainer sob `xvfb-run`: 518 testes OK
  (ver 2.9); validação na bancada pendente (o giro move o motor e a gravação
  exige autorização).

### 3.13 Calibração do LQR abortando por "aquisição parada" (16/11/2026)

- **Sintoma.** "Calibração não concluída. A aquisição deixou de atualizar
  durante a calibração"; em outras tentativas a rotina parava na identificação
  da roda ("Inércia ou atrito da roda inconsistentes").
- **Causa.** Os prazos de vivacidade da rotina usavam tempo de host e eram
  menores que o atraso de um quadro da interface (até 0,19 s medido), porque a
  rotina executa na thread da serial e a thread da GUI segura o GIL ao desenhar.
  A aquisição da placa estava normal (lacuna máxima de 6,2 ms).
- **Correção.** Limites de 1,0 s para amostras/controle e 0,4 s para a
  confirmação de `MOTOR`; a lacuna real passou a ser conferida pelos timestamps
  da placa (acima de 0,5 s encerra). Ver 2.10.
- **Como evitar regressão.** `tests/test_lqr_calibration.py`:
  `test_slow_host_frame_does_not_abort_the_routine`,
  `test_late_motor_confirmation_tolerates_a_slow_host_frame` e
  `test_board_timestamp_gap_aborts_the_routine`.
- **Evidência.** Suíte completa no devcontainer e reprodução pela ponte do
  agente, com as fases registradas. A identificação da roda segue intermitente
  e está registrada em 2.10.

### 3.14 Calibração do LQR abortando na medição da roda (16/11/2026)

- **Sintoma.** "A haste saiu do apoio durante a medição da roda; inicie com ela
  no batente", com a haste apoiada (~88,5°) e o motor desligado.
- **Causa.** A conferência comparava o ângulo com o do início da fase dentro de
  1°. A reação dos pulsos de torque e a folga do batente movem alguns décimos de
  grau, então a medição era abortada por movimento pequeno, embora a haste
  continuasse dentro da faixa de apoio (80–100°).
- **Correção.** Critério de apoio igual ao do resto da rotina (faixa de 80–100°
  com o zero conhecido) mais velocidade ≤0,15 rad/s; a mensagem mostra ângulo e
  velocidade. Ver 2.11.
- **Como evitar regressão.** `tests/test_lqr_calibration.py`:
  `test_small_pendulum_settling_does_not_abort_the_wheel_measurement` e
  `test_wheel_measurement_aborts_when_pendulum_leaves_the_support`.
- **Evidência.** Testes do módulo e suíte completa no devcontainer.

### 3.15 Falha de temporização ao aumentar aquisição para 500 Hz (17/11/2026)

- **Sintoma.** Falha 4 com motor desarmado, aquisição/LQR em 2 ms e oversampling
  2; contadores de aquisição não aumentaram durante a captura.
- **Evidência.** Intervalo observado de 3023 us na haste entre duas atualizações
  publicadas, acima da guarda de 3000 us; os intervalos maiores recebidos pela
  GUI também incluem amostras omitidas pela telemetria. Ver seção 2.12.
- **Causa parcial identificada.** Espera da task limitada à grade periódica
  de 1 ms, além de leituras sequenciais com custo variável. A contribuição de
  cada fonte de jitter ainda não foi isolada na placa.
- **Correção preparada.** Timer de disparo único pelo próximo prazo absoluto,
  sem ampliar a tolerância do estimador ou descartar a contagem de perdas.
- **Correção complementar (17/11).** O timer de disparo único removeu só a
  quantização de 1 ms; a 2 ms ainda sobravam a conferência de CONF e a
  referência I2C no mesmo passe. Agora a referência é pulada no passe da
  conferência e as referências/conferências dos dois encoders são defasadas.
- **Segunda correção (17/11).** A 1 ms ainda faltava margem: a conferência de
  CONF saiu do passe de leitura para `service_config()`, a referência I2C de
  diagnóstico deixou de ser lida abaixo de 2 ms e o estimador ignora a primeira
  amostra publicada antes da troca de ajustes.
- **Validação (17/11).** Testes nativos, build a 10 kHz, `pio check` e captura
  desarmada: 0 falhas, 0 períodos perdidos e 0 intervalos fora da guarda em
  90 s por taxa de aquisição (1 ms com oversampling 1 e 2, 1,2 e 1,5 ms), com
  LQR de 2 e 4 kHz e telemetria de 2 ms e de 10 ms. Ensaio de malha fechada e
  avaliação da vibração continuam pendentes. Ver 2.12 e
  [highrate_2026-11-17.json](measurements/highrate_2026-11-17.json).

### 3.16 GUI congelava a ponte do agente com a janela coberta (17/11/2026)

- **Sintoma.** Com a bancada aberta, os pedidos da ponte do agente começavam a
  expirar ("tempo esgotado aguardando a GUI processar o pedido"), sem erro no
  link serial. O processo da GUI continuava vivo, com o tempo de CPU parado.
- **Causa.** O laço da interface para no render esperando eventos de entrada
  quando a janela fica coberta ou minimizada; como os pedidos da ponte são
  executados na thread da GUI, ela congela junto. A janela estava no segundo
  monitor, atrás do navegador.
- **Tentativas de correção.** `wait_for_input=False` e `vsync=False` no laço
  da interface fizeram a ponte responder com a janela minimizada e com uma
  janela de teste cobrindo o monitor em alguns momentos, mas o congelamento
  voltou depois; as duas alterações foram revertidas para não deixar mudança
  não validada. O problema continua em aberto.
- **Como evitar regressão.** Não é possível hoje; mantenha a janela da bancada
  visível enquanto usar a ponte, ou feche a GUI e use serial direta.
- **Evidência.** Sessão de 17/11: congelamentos reproduzidos com a janela atrás
  de outra, `ping` respondendo após trazê-la para frente e expirando ao cobrir
  de novo; tentativas com as duas flags também voltaram a congelar.

### 3.17 Oscilação violenta ao ativar o controlador (17/11/2026)

- **Sintoma.** Ao ativar o LQR a haste oscilou com força, a roda disparou e a
  placa interrompeu o ensaio (falha 7 de driver); em um ensaio posterior a roda
  passou de 100 rad/s e o torque saturava em ±30 mN·m.
- **Causa.** Combinação de dois fatores no caminho de realimentação da
  velocidade da haste: (1) com aquisição de 1 ms, um passo do AS5600 vale
  1,53 rad/s, então a derivada por diferença de uma amostra é muito ruidosa; (2)
  os filtros pesados usados para suavizar (haste 5 Hz, velocidade 2 Hz)
  acrescentam cerca de 80 ms de atraso de fase. O ganho de velocidade da haste
  (0,116 N·m·s/rad) transforma ruído em torque e o atraso fecha um laço
  oscilatório (~3–5 Hz) que satura o torque e acelera a roda até a proteção.
- **Correção aplicada.** Para comissionar o equilíbrio: filtros IIR 1 com haste
  10 Hz e motor 20 Hz, velocidades 20/15 Hz, **ganhos do LQR a 60%**
  (`-592480`/`-69665`/`-802`) e limites conservadores (10°, 20 rad/s,
  30 mN·m). A haste ficou 20 s equilibrada sem as mãos, sem falha e sem
  saturação (ângulo -1,18° ± 0,23°, torque σ 7,7 mN·m).
- **Correção gravada e validada.** O estimador de velocidade do `Controller`
  passou a usar regressão linear em janela de ~6 ms (3–12 ms, anel de até 16
  amostras), mantendo o passa-baixas dos cortes configurados. A regressão reduz
  o ruído de quantização de 1 rad/s por passo sem o atraso de um filtro lento.
  Testes: rampa de 1 rad/s com quantização de 12 bits dentro de 0,2 rad/s e
  degrau único de quantização abaixo de 0,1 rad/s; suíte completa com 526
  testes OK e `pio check` PASSED. Com autorização do usuário o firmware
  `.cache/lead/firmware_reg/firmware.bin` (308032 bytes, sha256
  `3c938757e77e…`) foi gravado; a placa exigiu RESET manual para sair do modo
  boot. Ensaio hands-off: 31,9 s equilibrado (ângulo -1,07° ± 0,20°, torque
  σ 6,7 mN·m) até a **proteção de velocidade da roda** do limite conservador de
  20 rad/s desarmar (falha 7 / WHEEL_LIMIT, `driver_error` timeout), não por
  oscilação; limites originais restaurados em RAM. Desarmado, velocidade da
  haste σ 0,072 rad/s. Um ensaio anterior de 25 s com controle ativo não teve
  falhas.
- **Como evitar regressão.** Não combinar corte de velocidade muito baixo
  (abaixo de ~10 Hz) com o ganho completo em aquisição de 1 ms. Com o estimador
  por regressão, o teste nativo cobre a rampa e o degrau de quantização para
  garantir que o ruído não volte a virar pico de velocidade.
- **Evidência.** `.cache/lead/oscillation_diag.json` (falha 7, limites,
  diagnóstico), `.cache/lead/stability_trial_t2.json` (chatter com ganhos
  completos) e `.cache/lead/stability_trial_gain06.json` (20 s de equilíbrio
  com ganhos a 60%). Bancada desarmada e falha 0 ao final.

### 3.18 Placa fica em modo boot depois do upload (17/11/2026)

- **Sintoma.** Depois de um upload bem-sucedido (`SUCCESS`, 308032 bytes, hash
  verificado), o ESP32 ficou mudo: o `esptool` respondia "No serial data
  received" e a serial não entregava nenhum byte, mesmo com pulsos de reset
  pelas linhas DTR/RTS. O adaptador CH340 continuava enumerado no USB e o
  `/dev/ttyUSB0` existia.
- **Causa.** A placa permaneceu em modo download/boot; o reset automático do
  `esptool` não a devolveu ao modo normal. Não é falha do firmware gravado.
- **Correção/contorno.** Apertar **RESET/EN** uma vez na placa depois do upload.
  A serial volta a enviar a telemetria binária e a GUI reconecta.
- **Como evitar regressão.** Depois de cada upload, conferir a serial antes de
  concluir que o firmware falhou; manter o botão de RESET acessível na bancada.
- **Evidência.** Log do upload com hash verificado; `esptool` sem resposta e
  serial com 0 bytes antes do RESET; depois do RESET do usuário, ~112 KB de
  telemetria em 6 s e ensaio hands-off de 60 s com o firmware novo.

### 3.19 `SAVE` latcheia falha 4 com o controle desligado (17/11/2026)

- **Sintoma.** Depois de um `SAVE` (e também na gravação automática da
  referência de equilíbrio) aparecia uma falha 4 (`SAMPLE_TIMING`) isolada, sem
  relação com a malha; era a "falha 4 isolada" que já tinha aparecido em 17/11.
- **Causa.** A gravação na NVS bloqueia a aquisição por alguns milissegundos;
  com aquisição de 1 ms o intervalo entre amostras passa de 1,5 × período e
  `Controller::update` latcheia SAMPLE_TIMING mesmo com o controle **desligado**
  (`!state.enabled`). Como a falha fica latcheada, o próximo `ENABLE` é
  recusado até um `SET`/DISABLE limpar.
- **Correção.** Em `Controller::update`, quando a falha é SAMPLE_TIMING e o
  controle está desligado, apenas reiniciar a estimação (`previous_*` e janelas
  zerados, `ready = false`) e não latchear falha. Com o controle ligado o
  comportamento de proteção continua igual.
- **Teste de regressão.** Em `tests/test_controller.cpp`: controle desligado
  recebe uma lacuna de 10 ms (2× o período de 5 ms) e a falha permanece NONE;
  `ready` cai e volta com as amostras seguintes; o `ENABLE` funciona. O caso
  com controle ligado continua latcheando SAMPLE_TIMING (teste existente).
- **Evidência.** Captura `.cache/lead/live_capture.jsonl` com falha 4 no
  instante do `SAVE`; 33 testes de controlador/LQR OK; build
  `.cache/lead/firmware_timing_fix/firmware.bin` (sha256 `4ee5b069…`) com
  `movi a12, 100` confirmado no disassembly. **Gravado na placa** com
  autorização do usuário (a placa precisou de BOOT+RESET manual para entrar no
  modo download e de RESET para voltar a rodar). Validação em hardware: um
  `SAVE` completo depois disso terminou com `fault = 0`, sem a falha 4 que
  aparecia antes. A correção foi generalizada no firmware **f3e295ae…**: com o
  controle desligado, qualquer amostra transitória só reinicia a estimação, sem
  latchear falha; `SET` + `SAVE` de validação terminaram com `fault = 0` e 77/77
  amostras válidas. Suíte completa: **530 testes OK**.

### 3.20 Calibração automática barrada por limite de roda e pela sintonia (17/11/2026)

- **Sintoma.** Com os limites ampliados (wheel_limit 500 rad/s), a calibração
  automática do LQR abortava na fase 0/2 com "A placa rejeitou MOTOR: ERROR
  Motor desarmado"; depois de reduzir o período, abortava na fase de sintonia
  com "A aquisição deixou de atualizar durante a calibração".
- **Causa 1.** `MotorDriver::enable` recusa armar quando
  `wheel_limit · motor_period >= π/2` (giro ambíguo entre amostras). A
  calibração usava 5 ms de período no analógico; com 500 rad/s isso dá 2,5 rad.
- **Causa 2.** A sintonia roda em blocos de ~9 s na thread da serial; nesse
  intervalo nenhuma amostra é processada. A checagem de vivacidade (1 s) e a
  checagem de lacuna pelos timestamps da placa (500 ms) abortavam a rotina.
- **Correção 1.** `calibration_motor_period_us(settings)` reduz o período do
  motor mantendo `wheel_limit · período < 0,9·π/2`: 2827 µs para 500 rad/s,
  1413 µs para 1000 rad/s; com o limite original de 100 rad/s continua 5000 µs.
- **Correção 2.** A fase `tune` fica isenta da checagem de vivacidade; amostras
  recebidas nela só atualizam o último quadro (podem vir truncadas) e, ao
  aplicar os ganhos, a referência de lacuna é zerada antes do `SET`.
- **Testes.** `test_lqr_calibration`: período para 20/100/500/1000 rad/s e I2C,
  fase de sintonia sem abortar com 3 s de bloqueio e com quadro defasado, e as
  demais fases ainda exigindo amostra fresca. **45 testes OK**; suíte completa
  **530 testes OK**.
- **Evidência.** Capturas das tentativas (fases até `tune` e erro), sintonia
  off-line em `.cache/lead/tune_timing.py` (9 candidatos em 9 s) e os ensaios
  de 80%/100% (`.cache/lead/trial_gains80.json`, `trial_gains100.json`).

### 3.21 Encoder analógico perde leituras por falha de I2C na conferência (17/11/2026)

- **Sintoma.** Com o conjunto de aquisição gravado pela calibração (2,827/5 ms,
  os4), o encoder da haste passava a maior parte do tempo "leitura inválida",
  alternando erro **0x103** (ESP_ERR_INVALID_STATE: transação I2C não concluída)
  e **0x108** (ADC saturando), e o controle não ativava mais; só um RESET
  recuperava.
- **Causa.** Acima de 2 ms o firmware faz a conferência de CONF **dentro do
  passe analógico** (em 1 ms ela é adiada). Uma transação I2C que não conclui
  retorna erro, a amostra inteira é marcada inválida e, como
  `next_config_check_us` não avança no erro, a checagem é repetida **a cada
  amostra**; o barramento travado também impede reescrever o OUT para REDUCED,
  então o ADC satura (0x108). Não é falha do encoder: no modo I2C/1 ms a leitura
  continua válida e o RESET restaura.
- **Correção gravada (firmware 2389c2ce…).** (1) falha de I2C na conferência
  de CONF é diagnóstico: não invalida a leitura analógica, o filtro é
  reiniciado e a checagem é reagendada para 100 ms depois (em vez de repetir a
  cada amostra); (2) após **3 falhas seguidas** o firmware chama
  `i2c_master_bus_reset` e zera a contagem; (3) a mesma lógica vale para a
  conferência adiada de 1 ms (`service_config`). Erro de configuração
  confirmado (`ESP_ERR_INVALID_RESPONSE`) continua invalidando a amostra,
  porque indica que o sensor não aceitou o ajuste. A parte de latch falso já
  tinha sido resolvida no firmware f3e295ae (ver 3.19).
- **Testes.** `tests/test_firmware_services.cpp` cobre leitura analógica válida
  com falha de CONF, reagendamento, reset do barramento após 3 falhas e o
  caminho de settle; o stub de `i2c_master_bus_reset` foi adicionado aos
  harnesses. Suíte completa: **532 testes OK**.
- **Validação em hardware.** Com o conjunto de 5 ms que antes ficava inválido,
  20 s desarmado deram **393/393 amostras válidas, 0 falhas**; de volta ao
  conjunto suave, 72/72 válidas e `fault = 0`. Firmware 2389c2ce gravado após
  BOOT+RESET, com RESET para rodar.
- **Evidência.** Capturas de status com 308/317 amostras inválidas e erro 259
  antes da correção; depois dela, 393/393 a 5 ms e 72/72 no conjunto rápido;
  ensaio rápido de 60 s com 0 falhas e SAVE validado. Ver também 3.19 e 3.20.

### 3.22 Curva I2C some em aquisição de 1 kHz (30/11/2026)

- **Sintoma.** Com a caixa **I2C** marcada, o resumo mostrava
  "I2C: aguardando", a curva verde desaparecia e os campos
  `pendulum_i2c_*`/`motor_i2c_*` chegavam com tempo 0 e erro 0x103, sempre que a
  aquisição estava abaixo de 2 ms. Em taxas mais lentas o I2C voltava.
- **Causa.** O corte de 17/11 desligava a referência de comparação abaixo de
  2 ms para não pagar ~390 us no passe e encostar na guarda de 1,5 período. O
  firmware então repetia `last_sample` vazio (tempo 0, erro 0x103) e a GUI não
  tinha como distinguir "desligada pela taxa" de "ainda não chegou". Na GUI, ao
  marcar uma curva com Y manual, o eixo não era refeito e a leitura podia ficar
  fora dos limites até a próxima atualização.
- **Correção (branch `fix-i2c-reference-plot`, gravada em 30/11).** A referência sai
  do passe e é lida por `service_reference()` a 10 Hz, com orçamento de folga
  antes do próximo prazo; o resultado fica em cache e as amostras seguintes o
  repetem com o timestamp original. Ao marcar uma curva, a GUI reconstrói o
  trecho guardado na hora e ajusta o Y manual uma vez para incluir a leitura.
- **Como evitar regressão.** `test_fast_acquisition_reads_the_reference_outside_the_pass`
  (folga insuficiente não lê; com folga, lê uma vez; a amostra seguinte usa o
  cache; falha da referência não invalida o ADC; modo I2C não lê de novo) e os
  dois testes de `test_gui.py` para Y manual e pausa.
- **Evidência.** Consulta à GUI em execução em 30/11 (1/1 ms, 400 kHz,
  telemetria 10 ms, `*_i2c_time_us=0` em 40 amostras seguidas) reproduzindo o
  sintoma; build e `pio check` no devcontainer; suíte completa na seção 5.
- **Validação na placa.** Firmware gravado em 30/11 após BOOT+EN manual (a
  primeira tentativa parou em 83% no meio do app). Depois do EN: 410/410 quadros
  com referência I2C válida, timestamps de referência a cada 100,0 ms, e a GUI da
  branch com 600/600 amostras válidas, idade máxima 0,262 ms, `missed_periods`
  de aquisição estável em 2 e `fault = 0`. A curva verde aparece nos dois
  gráficos a 10 Hz. Nenhum `SAVE` foi feito.

### 3.23 Centro pelos batentes exigia curso de 180° (30/11/2026)

- **Sintoma.** Uma captura de curso real menor que 170° era recusada com
  "percorra os dois batentes de 180°"; o gêmeo continuava em
  `Batentes: não identificados` mesmo depois de o centro ser medido, porque a
  bancada descartava os extremos.
- **Causa.** `calibrate_stops()` validava o curso contra 180° ±10° e devolvia só
  o zero e o curso; os ângulos dos batentes não saíam da função. O gêmeo não
  tinha de onde obtê-los e usava a hipótese digitada.
- **Correção.** O curso passou a ser medido, sem a janela de 170–190°: exige dois
  extremos distintos com 1 s de permanência e devolve os batentes no referencial
  do zero novo. A GUI guarda o resultado com o zero/sentido da medição e o gêmeo
  o usa como `Batentes (medidos)`; se o zero aplicado mudar, volta à hipótese.
- **Como evitar regressão.**
  `test_short_course_is_accepted_and_measured_stops_follow_the_course` (165° →
  zero 72,5° e batentes ±82,5°),
  `test_short_stroke_is_measured_without_assuming_180_degrees` (40°),
  `test_missing_endpoint_dwell_or_stationary_capture_is_rejected` e
  `test_measured_stops_only_match_the_zero_and_direction_they_were_measured_with`.
- **Evidência.** Suíte completa no devcontainer (Xvfb 1920x1080): **538 testes
  OK** (ver 2.15). Nenhum comando serial foi enviado e nada foi gravado na placa.

### 3.24 Faixas da Reprodução passavam da coluna do gêmeo (30/11/2026)

- **Sintoma.** Ao abrir **Reprodução** na aba 1, a coluna do gêmeo ganhava rolagem
  horizontal de 45 px: o campo "Trial JSON" e o botão "Abrir registro" ficavam
  parcialmente fora da área visível.
- **Causa.** As duas primeiras faixas somavam 691 e 680 px (campo do registro com
  rótulo longo e, na mesma linha, trial e botão; velocidade e posição na mesma
  linha dos botões de reprodução) numa coluna de 660 px; a terceira cabia (488 px).
  Nada media a largura do conteúdo das faixas.
- **Correção.** As faixas foram separadas em cinco linhas de no máximo 488 px e o
  texto da simulação ganhou wrap; ver 2.16.
- **Como evitar regressão.**
  `test_twin_offline_controls_fit_without_horizontal_scroll` alterna o gêmeo para
  Reprodução e Simulação em 1366x700 e exige `x_scroll` zero na coluna e na caixa de
  status; na versão anterior ele falha com 45 px.
- **Evidência.** Sondagem headless no devcontainer com o gêmeo em Reprodução e em
  Simulação: `x_scroll` 45 → 0; larguras das faixas 691/680/488 →
  423/260/278/394/488. Nenhum comando serial foi enviado.

### 3.25 Aviso do gêmeo em duas linhas criava rolagem de 3 px na coluna (30/11/2026)

- **Sintoma.** Em 1366x700 e 1280x800 a coluna do gêmeo ganhava rolagem vertical de
  3 px quando o aviso aparecia com mais de uma linha (por exemplo "Telemetria antiga:
  última amostra há 33.56 s."). A verificação de fluxos reprovava com
  `Coluna do gêmeo rola em 1366x700: (0.0, 3.0)`.
- **Causa.** `TwinPanel.resize()` calculava a altura do desenho com uma reserva fixa
  de 212 px, que assumia um aviso de uma linha. Com o aviso em duas linhas o conteúdo
  crescia 16 px e passava dos 10 px de folga.
- **Correção.** A reserva passou a 196 px mais a altura medida de `twin_notice`: o
  desenho encolhe o que o aviso ocupar e a coluna não rola.
- **Como evitar regressão.** `scripts/verify_bench_workflows.py` roda com telemetria
  sintética, deixa o aviso aparecer e exige `scroll == (0, 0)` nas colunas do gêmeo e
  dos gráficos em 1920x1080, 1366x768, 1366x700 e 1280x800.
- **Evidência.** `python -m scripts.verify_bench_workflows`: `passed: true` depois da
  correção; antes, falhava em 1366x700 e 1280x800 com 3 px. Suíte de GUI: 130 testes OK.

### 3.26 Gráficos abaixo da área visível em 900x650 (01/12/2026)

- **Sintoma.** A Bancada ao vivo tinha 221 px de rolagem vertical e uma segunda
  rolagem na coluna do gêmeo. Parte do primeiro gráfico ficava abaixo da janela.
- **Causa.** O layout empilhava o gêmeo e os gráficos abaixo de 1100 px mesmo
  quando os 320 px do gêmeo deixavam largura suficiente para os gráficos.
- **Correção.** O encaixe usa a largura útil e depende do modo do gêmeo. Em
  900x650, Ao vivo usa duas colunas. Reprodução e Simulação mantêm seus campos
  em uma coluna de largura inteira.
- **Como evitar regressão.** `test_live_layout_fits_and_prioritizes_the_pendulum_plot`
  mede as colunas e a área relativa dos gráficos. `verify_bench_workflows`
  verifica a visibilidade dos dois gráficos e a rolagem nas cinco resoluções.
- **Evidência.** Em 900x650, a rolagem vertical da aba ao vivo passou de 221 px
  para zero com o modelo e a escala recolhidos. Os dois gráficos ficam visíveis.

### 3.27 Teste de fila depende da ordem entre conexões (01/12/2026)

- **Sintoma.** `test_handle_pending_respects_limit` esperava a sequência `[0, 1]`
  depois de processar dois pedidos e recebeu `[0, 2]`.
- **Causa.** O teste envia pedidos em três conexões. As threads podem inseri-los
  na fila em ordem diferente da usada para abrir as conexões.
- **Evidência.** A falha apareceu durante a primeira suíte da revisão do firmware.
  O teste passou ao rodar isolado e a repetição da suíte passou com 534 testes em
  211,391 s. O código da ponte e o teste foram preservados.

### 3.28 Texto do SVG da arquitetura ilegível no tema escuro (01/12/2026)

- **Sintoma.** Nos diagramas `docs/architecture/rendered/*.svg`, no tema escuro,
  só as caixas claras apareciam. Título, rótulos, setas e notas ficavam pretos
  sobre o fundo escuro do visualizador, sem contraste.
- **Causa.** O PlantUML 1.2020.02 grava `fill="#000000"` nos textos e não emite
  fundo no SVG; `skinparam backgroundColor` só vale no PNG. O arquivo ficava
  transparente e herdava o fundo de quem o exibia.
- **Correção.** `embed_background()` em `scripts/render_architecture.py`
  insere um retângulo branco de tela inteira como primeiro elemento do SVG.
- **Como evitar regressão.** `tests/test_render_architecture.py` exige o
  retângulo antes de `defs` e do conteúdo, com as dimensões do `viewBox`.
- **Evidência.** Geração refeita no Devcontainer e comparação rasterizada sobre
  `#0f172a` em `.cache/architecture-dark/`.

### 3.29 Comando de testes focados lista testes C++ como módulos Python (02/12/2026)

- **Sintoma.** `ModuleNotFoundError: No module named 'test_lqr_closed_loop'`
  (2.37), `No module named 'test_sensor_continuous_mode'` (2.38) e
  `No module named 'test_serial_commands'` (2.42) ao montar o comando de
  testes focados com `python3 -m unittest`.
- **Causa.** Vários testes em `tests/` existem só como `.cpp` compilados por
  um `.py` de mesmo nome; `test_lqr_closed_loop.cpp` e
  `test_sensor_continuous_mode.cpp` não têm módulo Python correspondente. O
  nome foi colocado direto na linha de comando.
- **Correção.** Usar apenas módulos Python existentes (`test_firmware_services`,
  `test_motor_driver`, `test_serial_protocol`, `test_encoder_calibration`,
  `test_controller`, `test_balance_adaptation`, `test_lqr_continuous`,
  `test_balance_persistence`). A suíte completa por `unittest discover -s tests`
  continua cobrindo os testes C++ e passou nos seis incrementos.
- **Como evitar regressão.** Conferir a existência do `.py` antes de incluir o
  nome no comando focado; o erro é do invólucro, não do código refatorado.
- **Evidência.** `.cache/refactor-survey/inc4/verify.log` (falha) e
  `.cache/refactor-survey/inc4/verify-final.log` (9 testes focados OK);
  `.cache/refactor-survey/inc5/verify.log` (falha) e
  `.cache/refactor-survey/inc5/verify-extra.log` (27 testes focados OK);
  `.cache/refactor-next/c/verify.log` (falha) e
  `.cache/refactor-next/c/verify-final.log` (34 testes focados OK).

### 3.30 Harness Python fatia main.cpp e depende dos nomes locais (02/12/2026)

- **Sintoma.** `test_balance_persistence` falhou ao compilar o harness depois
  de `motor_driver` virar `motor` em `src/main.cpp`: o bloco recortado usava
  `motor`, mas o fake definia `FakeMotor motor_driver`.
- **Causa.** `test_balance_persistence.py` recorta o trecho de decisão da
  referência de equilíbrio de `main.cpp` por marcadores de texto e compila
  junto com um fake escrito à mão; o fake compartilhava o nome da variável do
  firmware.
- **Correção.** O fake passou a declarar `FakeMotor motor`, acompanhando o
  `main.cpp`.
- **Como evitar regressão.** Ao renomear variável local em `src/main.cpp`,
  procurar o nome em `tests/*.py` (os harnesses recortam `main.cpp`) e rodar
  o teste de persistência antes de concluir. O mesmo vale para função nova: em
  03/12 um auxiliar do watchdog colocado entre `bench_link_task` e `app_main`
  caiu na fatia de `test_bench_link.py` e o harness passou a compilar sem o tipo
  `esp_task_wdt_config_t`; o auxiliar foi movido para antes de
  `read_serial_command`.
- **Resolvido em 03/12/2026 (§2.53, etapa D).** O teste do enlace deixou de
  recortar `main.cpp`: `tests/test_bench_link.py` compila e liga
  `src/telemetry/bench_link.cpp`, com UART, filas e NVS simuladas, então a posição
  das funções em `main.cpp` não importa mais. `test_balance_persistence`
  continua recortando apenas o bloco de decisão da referência de equilíbrio, e o
  novo `test_burst_schedule` recorta o bloco da rajada; os dois recortes são
  pequenos, nomeados e falham de forma explícita se o texto mudar.
- **Atualização de 06/12/2026 (§2.75).** A captura autônoma, a rajada e
  a leitura da NVS são testadas nos módulos compilados do firmware.
  O cenário que simula a ponte ainda em nível alto e a fila cheia
  recorta somente a decisão de persistência em `control_loop.cpp`.
- **Evidência.** `.cache/motor-merge/step3/failure.log` (falha) e
  `.cache/motor-merge/step3/verify-final.log` (490 testes OK).

### 3.31 Classes ausentes e soltas no diagrama de arquitetura (02/12/2026)

- **Sintoma.** O diagrama `firmware.puml` (e o SVG gerado) mostrava
  `MotorCalibration` apenas como tipo do atributo de `MotorController`, sem caixa
  de classe, e desenhava
  `EncoderCurveCalibration` e `EncoderOffsetCalibration` isoladas no topo,
  sem relação com o `EncoderCalibrationService` que as contém.
- **Causa.** As etapas de refatoração editaram a lista de classes e atributos,
  mas não a seção de relações. O PlantUML só cria a caixa com `class Nome {...}`;
  citar o tipo em um atributo não cria a classe, e uma classe declarada sem
  relação fica solta no desenho. A tabela de responsabilidades também não
  listava as três classes.
- **Correção.** `MotorCalibration` foi declarada com os membros e métodos que o
  controlador usa, ligada por composição ao `MotorController` e por dependência
  à `MotorDriver`; o `EncoderCalibrationService` recebeu as composições das
  duas coletas (substituído pela fusão em 2.44). README, tabela da §4 e
  assinaturas defasadas do diagrama foram atualizados, e o SVG foi regerado.
- **Como evitar regressão.** `tests/test_render_architecture.py` lê o PUML e a
  árvore `src/`: falha se alguma classe do firmware não estiver declarada ou se
  alguma classe declarada não participar de relação. O SVG deve ser regerado
  pelo script, nunca editado à mão.
- **Evidência.** Os dois testes novos falhavam no diagrama anterior (classes
  soltas: `EncoderCurveCalibration` e `EncoderOffsetCalibration`; ausente:
  `MotorCalibration`) e passam no atual; 6 testes OK no módulo,
  `render_architecture.py --check` OK e SVG/PNG regerados.

### 3.32 Rajada por tick excede a capacidade da UART no perfil de 10 kHz (03/12/2026)

- **Condição.** Durante os 2 s de captura, `publish_burst()` tenta enfileirar
  uma amostra a cada tick. No perfil de 100 µs, isso exige 260.000 B/s. A UART
  a 921600 baud em 8N1 comporta no máximo 92.160 B/s.
- **Consequência.** A fila de 16 quadros absorve atrasos curtos. Uma rajada
  sustentada a 10 kHz excede o enlace mesmo com a telemetria de ângulos suspensa.
  O benchmark conta lacunas, mas ainda calcula espectros pela mediana dos
  intervalos entre os quadros recebidos.
- **Correção (03/12/2026, §2.53-A).** A rajada passou a ser agendada por prazo
  absoluto de 500 us, independente do tick do FOC. Em atraso, publica no máximo
  uma amostra real por passagem, reancora o prazo na grade e os períodos vencidos
  entram na sequência (e no timestamp); a fila continua sem espera. Com relógio
  controlado, os perfis de 500 us e 100 us produzem 4.000 oportunidades em 2 s,
  o equivalente a 52.000 B/s (56% da UART), sem exceder o enlace.
- **Espectro.** `analyze_burst()` separa trechos contínuos por lacuna de sequência
  ou descontinuidade temporal (inclusive a volta do relógio de 32 bits), usa um
  único trecho de pelo menos 0,25 s na FFT e informa qual trecho foi usado;
  trechos distintos não são concatenados. A normalização de banda foi corrigida
  para o zero-padding.
- **Evidência.** Inspeção de `publish_burst()`, `frame_message()` e
  `scripts/bench_control_session.py`; o encoder Python no Devcontainer produzia
  26 B para 18 B de dados. A correção tem harness nativo com relógio controlado
  (`.cache/plano-melhoria/rajada/`) e sessão sintética. A taxa real com a UART e
  a placa continua pendente de ensaio autorizado.

### 3.33 Sessão fora do workspace gravou o firmware do ssl_firmware na placa (04/12/2026)

- **Sintoma.** A placa deixou de responder à bancada do pêndulo; o monitor
  mostrava o boot e a telemetria do projeto Oxebots/ssl_firmware.
- **Causa.** O teste foi iniciado na sessão session-31446853-dbe4-44c0-ac7b-07923b78eb05,
  com diretório de trabalho em /home/erick/Sync/Development/dtlabs e permissão
  total. A sessão procurou um projeto de firmware fora do workspace, encontrou
  ssl_firmware, leu o dump da flash e gravou bootloader, tabela e aplicativo do
  outro projeto em 0x1000/0x8000/0x10000. O dump de 2 MiB continha, na verdade,
  o aplicativo reaction_wheel_ctrl 23a1767-dirty e a NVS pendulum; a tabela de
  partições era idêntica à do build do pêndulo, então a NVS não foi apagada.
- **Correção.** O dump foi copiado para .cache/hw-test/2026-12-04-pre-flash/
  (sha256 f98765dd23bcbedd2fc947f6dfec924635be392a46d977666826de4ff4f12d84) e
  restaurado em 0x0; o aplicativo novo do pêndulo foi gravado em 0x10000. O
  procedimento e os hashes estão no MANIFEST.md da pasta.
- **Como evitar.** Teste de hardware só a partir do workspace e do projeto
  corretos; confirmar o descritor do aplicativo, a tabela de partições e a
  identidade da placa antes de gravar; nunca gravar um projeto encontrado fora
  do workspace; manter o dump completo antes de qualquer flash.
- **Evidência.** .cache/hw-test/2026-12-04-pre-flash/ (dump, NVS, app antigo,
  MANIFEST.md, hashes) e o GET pós-restauração em .cache/hw-test/pos-nvs/.

### 3.34 Chaves NVS sem sufixo ignoram a calibração antiga (04/12/2026)

- **Sintoma.** O firmware novo subiu com os valores iniciais: Kt 0, ganhos do
  LQR 0, zero da haste 0, calibrated 0 e torque_constant_unm_a = 0; a placa
  recusava ARM por falta de alinhamento.
- **Causa.** A mudança de 02/12 (§2.31) removeu o sufixo de versão das chaves.
  A NVS gravada em 01/12 ainda tinha settings_v11, motor_align_v1 e
  balance_adc_v1; o firmware novo procura settings, motor_align e balance_adc.
  Não há migração automática; o plano de 03/12 afirmava que as chaves não
  mudaram, mas a mudança de 02/12 já estava na árvore.
- **Correção.** O registro mais novo de cada chave foi escolhido pela sequência
  de página e pelo índice de entrada (settings_v11 em 0x3900, motor_align_v1 em
  0x33c0, balance_adc_v1 em 0x3a60), as chaves foram renomeadas e o CRC de cada
  entrada recalculado. A NVS migrada (sha256
  ef7a540601e9122e6586118a598c47397d7f0aab5bbe7e39c874cb15d476bf5e) foi
  gravada em 0x9000. O GET confirmou todos os ajustes; a calibração foi salva em
  .cache/hw-test/migrated/calibration_backup.json e CALIBRACAO.md.
- **Como evitar.** Migrar as chaves antes do primeiro boot do firmware novo ou
  manter um script de migração no repositório; conferir a calibração por GET
  logo após o flash; corrigir no plano a afirmação de que as chaves não mudaram.
- **Evidência.** .cache/hw-test/2026-12-04-pre-flash/nvs_0x9000_0x6000.bin,
  .cache/hw-test/migrated/, .cache/hw-test/pos-nvs/ e .cache/hw-test/pos-save/.

### 3.35 Sessão da bancada perde quadros da rajada a 2 kHz (04/12/2026)

- **Sintoma.** A captura da rajada pela sessão Python recebeu 3.769 e 3.829
  quadros de 4.000, com 220 e 170 lacunas de sequência e 70 e 78 trechos; nenhum
  trecho contínuo de 0,25 s, então o espectro não foi calculado.
- **Causa.** A leitura e a decodificação em tempo real não acompanham a taxa de
  2 kHz: a sessão lê no máximo 4.096 B por chamada, com timeout de 10 ms, e o
  laço de leitura/eventos compete com o restante da sessão. A captura bruta, com
  leitura em blocos e decodificação offline, recebeu os 4.000 quadros sem
  lacuna; a decodificação offline leva 0,16 s para 2 s de dados, então o custo
  não é o parser isolado.
- **Correção (04/12/2026, §2.55).** O passo burst usa porta exclusiva, leitura
  crua com timeout de 1 ms e blocos de 64 KiB, decodificação offline e reabre a
  sessão; a captura com telemetria ligada recebeu 4.000 quadros sem lacuna. O
  caminho sintético continua em memória. A sessão em tempo real não foi alterada
  e a GUI não usa o burst.
- **Evidência.** .cache/hw-test/raw-capture-idle/ (4.000 quadros),
  .cache/hw-test/burst-500us-idle/ e .cache/hw-test/burst-500us-bigread/
  (capturas da sessão).

### 3.36 Cadência da rajada de 500 us medida pela mediana gera falso aviso (04/12/2026)

- **Sintoma.** No perfil de 500 us, analyze_burst informou 1.770 Hz e avisou que
  a cadência diferia de 2.000 Hz, embora a captura tivesse 4.000 quadros em
  1,9996 s e 0 lacunas.
- **Causa.** Os timestamps alternam entre ~429 e ~571 us (média 500,018 us)
  porque a grade de 500 us é amostrada por um tick de 500 us; a mediana dos
  intervalos fica em 565 us e _burst_rate usa a mediana. A média e a
  contagem/duração dão 2.000 Hz.
- **Correção (04/12/2026, §2.55).** _burst_rate usa a média dos intervalos;
  um teste novo com timestamps alternando 429/571 us verifica 2.000 Hz e a
  ausência do aviso. A sequência e os timestamps continuam separando trechos; o
  perfil de 100 us mede 2.000,0 Hz.
- **Evidência.** .cache/hw-test/burst-500us-idle/burst_analysis.json,
  .cache/hw-test/burst-500us-idle/jitter_summary.json e
  .cache/hw-test/raw-capture-500us-note.md; o perfil de 100 us mede 2.000,0 Hz.

### 3.37 Guarda de 1,5x do estimador derruba o LQR no perfil de 100 us (04/12/2026)

- **Sintoma.** O LQR de 60 s no perfil de 100 us caiu em 2,56 s com falha 4
  (SAMPLE_TIMING), com a haste em -0,57° e a roda a 14,2 rad/s; o ensaio de 2 s
  anterior havia funcionado.
- **Causa.** LqrController::estimate_speed rejeitava intervalo entre amostras
  acima de 1,5x o período nominal. Com aquisição de 1 ms e a referência I2C de
  10 Hz, uma amostra pode atrasar até ~1,5 ms; o intervalo ultrapassa o limite e
  o controle desliga.
- **Correção.** O limite passou a 2x; o teste test_controller foi atualizado
  (10,000 ms aceito; 10,001 ms recusado) e os testes focados test_controller e
  test_lqr_continuous passaram (4 OK). O perfil de 100 us foi recompilado com
  CONTROL_TICK_US=100 (app sha256
  d75ce5c26a92d8b9461a64a76b6edd37419cfb6abe283acde3dc15dc5dae17b8, 336.336 B;
  movi a12,100 no ELF) e gravado. O ensaio de 60 s com a guarda 2x ainda não
  iniciou porque a haste permaneceu em 87,7°.
- **Evidência.** .cache/hw-test/lqr-100us-60s/lqr-oldguard.json,
  tests/test_controller.cpp, .cache/hw-test/guard2x/verify/ e
  .cache/hw-test/profiles/100us-guard2x/.

### 3.38 Controle a 10 kHz perde 24 períodos em 20 s ociosos (04/12/2026)

- **Sintoma.** No perfil de 100 us, 20 s com o motor desarmado mostraram
  missed_periods máximo 24 e control_work máximo 124 us, acima do tick de
  100 us; a mediana foi 21 us e o foc_work máximo ficou em 32 us.
- **Causa.** O laço de controle a 10 kHz com LQR de 250 us e telemetria tem
  picos ocasionais acima do tick; o contador de períodos perdidos os registra,
  mas não houve falha de temporização do controle (seria necessário mais de 4
  períodos consecutivos). O perfil de 100 us fica sem margem nesses picos.
- **Correção.** Pendente. Medir o pico com contadores do caminho quente e
  considerar o tick de 500 us ou reduzir o trabalho do laço; o ensaio de 60 s
  com a guarda 2x deve confirmar a estabilidade antes de adotar o perfil.
- **Evidência.** .cache/hw-test/idle-diag-100us/idle.json e o diagnóstico do
  sistema em .cache/hw-test/guard2x/verify/.

### 3.39 Curva Após da roda e leitura bruta pareciam oscilação (04/12/2026)

- **Sintoma.** Nas capturas da GUI, a haste e a roda mostravam oscilação de alta
  frequência; a velocidade da roda chegava a ±30 rad/s no gráfico, embora o
  painel mostrasse `ω roda rel` ≈ −3,5 rad/s e o controle estivesse ativo.
- **Causa.** A curva Antes é a leitura bruta do encoder e estava ligada por
  padrão; o ruído de quantização do AS5600 aparece nela. A curva Após do motor
  era a derivada da posição filtrada, não a velocidade estimada e filtrada que
  o LQR usa; a derivada preserva o degrau de 2π/4096 e os picos. O
  ControlStatus já publica a velocidade filtrada no cutoff de rate, mas ela só
  aparecia no painel lateral.
- **Correção (04/12/2026, §2.56).** A curva filtrada do motor passou a usar
  `ControlStatus.wheel_speed_urad_s`; o bruto e o I2C continuam derivados. A
  curva bruta passou a ficar desligada por padrão, com tooltip. O histórico de
  controle é limpo junto com o de telemetria.
- **Como evitar.** A curva Após deve ser a grandeza que o controlador usa, não
  uma derivada equivalente; a curva bruta é diagnóstico e deve ser opt-in.
  Conferir a velocidade do painel contra a do gráfico ao validar a interface.
- **Evidência.** §2.56; `test_plot_data` 11 OK; `test_gui` 119 OK; suíte
  completa 532 testes OK; `verify_bench_workflows` passou nas cinco resoluções
  (.cache/hw-test/gui-oscillation/).

### 3.40 Adaptação 1 s/3°/s desloca a referência de equilíbrio (04/12/2026)

- **Sintoma.** No ensaio com a janela de 1 s e o rate de 3°/s, a referência de
  equilíbrio saiu de 1,80° para -0,77° em ~6 s e a roda chegou a -2,1 rad/s;
  depois voltou para 2,16°. O ponto de 2,19° não foi mantido no transitório.
- **Causa.** A adaptação integral de equilíbrio é um modo lento por projeto; ao
  reduzir a janela para 1 s e elevar o rate para 3°/s, a referência acompanha o
  erro de velocidade da roda rápido demais e se desloca antes de o LQR
  estabilizar o ângulo. O filtro e os ganhos não foram alterados.
- **Correção (04/12/2026, §2.57).** Os limites ficaram configuráveis
  (1 s..120 s e 1..3000 mdeg/s) e o valor ativo 1 s/3°/s foi mantido a pedido do
  usuário, que testará outros pontos. A configuração estável anterior era
  5 s/0,2°/s; a referência de 2,19° deve ser revalidada após cada mudança.
- **Como evitar.** Testar a adaptação com degraus pequenos e observar a
  referência, não só o ângulo; começar por 1 s com rate baixo e subir aos
  poucos; não salvar na NVS antes de validar.
- **Evidência.** §2.57; push-adapt1s.json; status da placa; app a721c9d3…;
  testes de ajustes 17 OK. A recorrência com inserção de peso e a
  comparação de sintonias para reduzir o sobressinal estão em §2.79.

### 3.41 Peso externo satura o deslocamento máximo da adaptação (04/12/2026)

- **Sintoma.** Com um peso externo, a roda ficou em giro contínuo (~26 rad/s) e
  a referência de equilíbrio parou em −2,0°, embora o ângulo estivesse em −3,95°.
- **Causa.** O deslocamento máximo da adaptação era 2000 mdeg (2°); o novo peso
  exige cerca de 4°. A adaptação chegou ao limite (phase 4) e não pôde mover a
  referência; o LQR continuou segurando o ângulo com a roda girando.
- **Correção (06/12/2026, §2.76).** O limite fixo de 5°/25% do limite foi
  removido; a referência e a janela de recuperação passam a usar o limite de
  segurança da haste (15° no ajuste atual), suficiente para o equilíbrio perto
  de 8° com o peso. O campo `balance_max_offset_mdeg` fica reservado ao layout
  da NVS e não limita mais a adaptação.
- **Como evitar.** Ao adicionar massa, conferir o limite de segurança da haste e
  a fase da adaptação antes de concluir que o LQR ou o filtro estão errados; a
  saturação aparece como phase 4 com a roda em giro contínuo.
- **Evidência.** Status phase 4, referência −2,0°, roda 26,19 rad/s; ativo
  5000/1000/3000; app a721c9d3…; §2.58. Regressão em
  `tests/test_balance_adaptation.cpp` (`check_high_offset_adaptation`) com
  referência de 8° nas duas fontes; §2.76.

### 3.42 LQR encerra na primeira leitura inválida em I2C (04/12/2026)

- **Sintoma.** Com aquisição I2C, o LQR estabilizava e parava com “Controle
  interrompido: amostra inválida” (falha 1); as leituras seguintes voltavam
  válidas. A falha aparecia em segundos e, numa captura, em menos de 50 ms
  depois do ENABLE.
- **Causa.** `LqrController::update` latcheava `INVALID_SAMPLE` na primeira
  amostra inválida, embora o `MotorController` já tolerasse até duas leituras
  perdidas por encoder. A transitória durava menos que a telemetria de 10 ms e
  não aparecia na captura da GUI; a ponte energizada (PWM) é a fonte provável
  da transação I2C perdida.
- **Correção (04/12/2026, §2.59).** O LQR passou a contar amostras inválidas
  por carimbo novo e a tolerar duas por encoder, mantendo o último torque e
  reiniciando a estimação; a terceira consecutiva encerra. A idade é conferida
  antes da validade, e a troca de modo continua falha imediata.
- **Como evitar.** Não latchear falha de aquisição na primeira leitura
  transitória; comparar a tolerância do LQR com a do `MotorController`;
  capturar a telemetria bruta em taxa maior que o evento suspeito. Se a falha
  persistir por três leituras, conferir cabeamento/pull-ups do I2C e a
  alimentação dos AS5600 com a ponte ligada.
- **Evidência.** §2.59; `capture.json`; testes `test_controller` e
  `test_lqr_continuous`; build 100 us. O ensaio físico de 60 s ficou pendente
  porque a haste permaneceu em 86,5° e o ENABLE exige ±15°.

### 3.43 Calibração ADC↔I2C era gravada, mas a interface dizia que a persistência não estava confirmada (04/12/2026)

- **Sintoma.** Depois de **Alinhar ao I2C e salvar**, a calibração era aplicada
  e o gráfico mudava, mas o aviso da bancada continuava em "Confirmado na placa;
  persistência ainda não confirmada nesta sessão". O usuário concluiu que o
  ajuste não estava indo para a NVS; no gráfico, a curva I2C continuava com um
  desvio em relação à analógica (resíduo local da curva e atraso de amostragem
  durante o movimento).
- **Causa.** O firmware grava a calibração automaticamente quando o comando
  leva `save=1` e só publica `APPLIED` depois do commit; a sessão, porém, só
  marcava `saved_settings` ao receber uma resposta `SAVE`. O caminho não tinha
  teste, então os 0,358/2,993 V gravados voltavam corretamente após EN/RESET
  enquanto a interface seguia dizendo o contrário.
- **Correção (04/12/2026, §2.60).** A sessão passou a registrar o pedido com
  gravação e a confirmar o conjunto ativo no `APPLIED`, com descarte em
  rejeição, timeout, cancelamento, reinício e desconexão. O texto do modo desvio
  não mostra mais a cobertura 0° e o estado aplicado informa "Ajustes gravados
  na placa".
- **Como evitar.** Um estado de conclusão deve carregar a confirmação de
  persistência que o firmware já deu; sem campo explícito no protocolo, o
  contrato de `APPLIED` precisa estar documentado no código. Ao investigar
  "não salvou", conferir com um `GET` após EN/RESET se os valores voltaram da
  NVS antes de suspeitar da gravação. O desvio estático corrige a pose
  calibrada; resíduo em outras poses é da curva do ADC e pede **Calibrar e
  salvar**.
- **Evidência.** §2.60; calibração com gravação automática e sem SAVE manual,
  seguida de EN/RESET, devolveu 0,358/2,993 V; testes novos de sessão e GUI.

### 3.44 "Calibrar e salvar" ficava em 0 amostras e expirava (04/12/2026)

- **Sintoma.** A calibração da volta completa da haste ficava em "0% · 0° · 0
  amostras" e terminava com erro; o comando era aceito pela placa.
- **Causa.** A coleta usa a referência I2C como ângulo verdadeiro e exige
  atraso de no máximo 5 ms, mas em modo analógico de alta taxa a referência é
  cacheada a 10 Hz e chegava com até ~90 ms. Todas as amostras eram rejeitadas
  e a coleta expirava (`ESP_ERR_TIMEOUT`).
- **Correção (04/12/2026, §2.61).** Durante a calibração a aquisição força uma
  referência I2C fresca antes de cada amostra, com o motor desarmado. O modo de
  desvio estático foi incorporado ao cálculo da curva (resíduo médio rígido) e
  as rotinas passaram a não gravar na NVS; a gravação é só pelo botão único
  **Gravar ajustes na placa**.
- **Como evitar.** Rotinas que dependem da referência I2C em aquisição de alta
  taxa precisam forçar a leitura em vez de usar o cache; validar a coleta na
  placa, não só com amostras sintéticas, e lembrar que a calibração aplica na
  RAM — persistir é uma ação explícita.
- **Evidência.** §2.61; status da placa com `error=263` e 0 amostras antes da
  correção; amostras de coleta e persistência após a gravação do firmware novo.

### 3.45 Coleta da calibração da haste ficava em 99% e expirava (04/12/2026)

- **Sintoma.** A calibração da volta completa da haste coletava milhares de
  amostras, chegava a 99% com ~164° e terminava em erro após 90 s.
- **Causa.** A rotina exigia percurso real de 180° (`π − 2π/4096`), mas o
  anteparo da bancada limita o curso a ~172°; a coleta nunca satisfazia o
  critério e ia até o timeout.
- **Correção (04/12/2026, §2.62).** O critério de percurso da haste passou a ser
  a mesma cobertura mínima do ajuste (162°), alcançável até o anteparo, e o
  comando de calibração ganhou a ação "concluir agora", exposta no botão
  **Concluir calibração**. A conclusão manual só é aceita com a cobertura
  mínima; abaixo disso o status pede para continuar varrendo.
- **Como evitar.** Não exigir um percurso maior que o curso mecânico disponível;
  validar a rotina na bancada com o anteparo real e oferecer conclusão explícita
  para coletas limitadas por mecanismo. A cobertura angular do ajuste é o
  critério útil; o percurso total é redundante quando a cobertura já é checada.
- **Evidência.** §2.62; status da placa com 99%/164°/16.128 amostras antes do
  timeout; testes de conclusão e do botão; build com ação 2.

### 3.46 Concluir calibração em 162° abortava a coleta por arredondamento (05/12/2026)

- **Sintoma.** A interface mostrava 162° de cobertura e o botão concluir
  encerrava a calibração com "cobertura insuficiente" (`0x108`).
- **Causa.** O firmware exige fração ≥ 0,45 (162,0°), mas a interface arredonda
  a cobertura exibida para inteiro; o clique era enviado com a fração interna
  ainda abaixo do limiar e a recusa encerrava a coleta.
- **Correção (05/12/2026, §2.63).** A interface só envia a conclusão com 163° de
  cobertura; abaixo disso informa quantos graus faltam e mantém a coleta, que
  conclui sozinha ao atingir o critério. O botão vale só para a volta completa.
- **Como evitar.** Não comparar um valor arredondado exibido com um limiar
  interno sem margem; validar o clique contra o mesmo critério do cálculo e, se
  faltar cobertura, orientar o operador em vez de abortar a rotina.
- **Evidência.** §2.63; status `coverage_deg=162`, `error=0x108`; testes de
  clique adiantado, conclusão válida e modo de refino central.

### 3.47 Calibração da haste não fechava apesar da cobertura (05/12/2026)

- **Sintoma.** A coleta mostrava 162–165° de cobertura, mas não concluía
  sozinha e a conclusão manual respondia `0x108` ("cobertura insuficiente ou
  curva rejeitada").
- **Causa.** Três efeitos somados: (1) a varredura manual passava de 1 rad/s em
  parte do curso e essas amostras eram descartadas; (2) o percurso era somado
  somente depois da guarda de velocidade, encolhendo de 174° para ~88°; (3) a
  cobertura máxima alcançável com os batentes e a janela de fração ficava em
  ~161,9°, logo abaixo do limiar de 162,0°.
- **Correção (05/12/2026, §2.64).** O percurso passou a contar todas as amostras
  com intervalo válido; a guarda de velocidade subiu para 2,5 rad/s com a
  referência I2C fresca; a cobertura exigida da haste caiu para 0,44 (158,4°) e
  a interface só envia a conclusão com 160° exibidos.
- **Como evitar.** Requisitos de "percurso" devem contar o caminho mesmo nos
  trechos descartados para o ajuste; ao limitar velocidade, lembrar que a
  referência I2C antiga (100 ms) era o motivo do limite conservador. Validar a
  rotina com captura da telemetria real e replay nativo antes de gravar, e não
  confundir cobertura arredondada na interface com a fração interna.
- **Evidência.** §2.64; captura `capture_500hz.json`; replay
  `calculate_curve=0x0`; duas varreduras concluídas em 158° na placa; gravação
  apenas pelo botão.

### 3.48 Tema claro com painéis escuros e textos quase transparentes (05/12/2026)

- **Sintoma.** Depois de adicionar a paleta clara, o GUI alternava para claro mas
  algumas áreas continuavam escuras (painel do gêmeo, abas, linhas de tabela) e
  rótulos com cor explícita sumiam; após a troca ao vivo, textos ficavam quase
  invisíveis por alfa baixo.
- **Causa.** O ImGui preenche slots de cor não definidos com o estilo escuro
  padrão; faltavam `ChildBg`, `MenuBarBg`, `TitleBg*`, `Tab*`, `TableRowBg` e
  outros no tema. Na troca ao vivo, `configure_item(color=...)` espera
  componentes 0..255 (inclusive alfa), enquanto a configuração devolve floats
  0..1; passar RGB 0..255 com alfa 1,0 deixava o texto com alfa ~1/255.
- **Correção (05/12/2026, §2.65).** Slots ausentes explicitados para as duas
  paletas; remapeamento de cores normaliza 0..1 → 0..255 e converte o alfa para
  byte; teste de troca verifica cor e `alpha == 1.0`.
- **Como evitar.** Ao trocar de tema em runtime, revisar os slots que o ImGui
  herda do estilo padrão e testar um item de cada tipo (texto com cor explícita,
  drawlist, plot, aba, tabela). Cores sempre com a mesma convenção de canais do
  DPG (config em 0..1, configure em 0..255).
- **Evidência.** §2.65; capturas `final_light.png`/`final_dark.png`;
  `tests.test_bench_theme` e teste de troca ao vivo.

### 3.49 Suíte completa abortava com SIGABRT em medições de texto e Ctrl+C por vazamento de conexões X11 (05/12/2026)

- **Sintoma.** Na rodada completa da suíte, dezenas de mensagens
  `Maximum number of clients reached` apareciam no Xvfb, dois testes de
  `test_twin` que medem texto num subprocesso Dear PyGui abortavam com SIGABRT
  e `test_ctrl_c_closes_visible_gui_and_its_worker` falhava sem receber
  `"Interface aberta"`. Os mesmos testes passavam isolados.
- **Causa.** Inicialmente atribuído à carga/ordem no Xvfb, o problema era um
  vazamento real de conexões X11: `_read_xsettings_theme_name()`
  (`pendulum_bench/bench_theme.py`) e `install_window_properties()`
  (`pendulum_bench/bench_icon.py`) abriam conexões com `x11.XOpenDisplay(...)`
  e nunca chamavam `x11.XCloseDisplay(display)` (além de `XFetchName` sem
  `XFree`). Ao longo dos 124 testes de `test_gui`, o número de clientes X11
  atingia o limite do servidor Xvfb e recusava novas conexões dos testes
  seguintes.
- **Correção (05/12/2026, §2.67).** Configurado `XCloseDisplay` e fechado
  `display` em bloco `finally` nas duas funções, liberado o ponteiro de
  `XFetchName` com `XFree` e adicionados testes de regressão em
  `tests/test_bench_theme.py`.
- **Como evitar.** Todo `XOpenDisplay` via ctypes deve estar pareado com
  `XCloseDisplay` em `finally`, e strings/listas alocadas pela Xlib devem ser
  liberadas com `XFree`. Nunca classificar `SIGABRT` em Xvfb como intermitência
  de ambiente sem inspecionar a saída completa do servidor X.
- **Evidência.** §2.67; testes de regressão em `tests/test_bench_theme.py`;
  suíte completa sob Xvfb passou com **550/550 OK** e zero mensagens
  `Maximum number of clients reached`.

### 3.50 `form_to_settings` sobrescrevia `balance_max_offset_mdeg` sem edição do usuário (05/12/2026)

- **Sintoma.** Ao abrir a interface com um snapshot cujo
  `balance_max_offset_mdeg` diferia de `pendulum_limit_mdeg` (caso do próprio
  `BenchSettings()` padrão: 2° vs 15°), a GUI acusava formulário editado sem o
  usuário alterar nenhum campo, bloqueava calibração LQR / centro pela vertical
  e causava 20 falhas + 1 erro na suíte (`test_settings_view` e `test_gui`).
- **Causa.** `pendulum_bench/settings_view.py` atribuía
  `values["balance_max_offset_mdeg"] = values["pendulum_limit_mdeg"]`
  incondicionalmente, mesmo quando o campo vinha explícito no formulário ou
  quando `pendulum_limit_mdeg` não havia mudado em relação à base.
- **Correção (05/12/2026, §2.67).** A derivação agora ocorre apenas quando
  `balance_max_offset_mdeg` é omitido do formulário e `pendulum_limit_mdeg`
  muda em relação a `base`, mantendo o vínculo na GUI sem gerar edição falsa.
- **Como evitar.** Campos ocultos derivados de outro campo na GUI só devem ser
  recalculados quando o campo-fonte realmente muda e o campo oculto não foi
  fornecido; atualizar ou rodar todos os testes afetados na mesma mudança.
- **Evidência.** §2.67; regressão em `tests/test_settings_view.py`; suíte
  completa **550/550 OK**.

### 3.51 `clangd` acusava `no member named 'load' in 'std::atomic<unsigned int>'` e perdia includes de sistema em headers (06/12/2026)

- **Sintoma.** No editor com `clangd` 14, `src/main.cpp` e
  `src/telemetry/bench_link.cpp` exibiam erros falsos de lint em membros de
  `std::atomic` inteiro (`no member named 'load' in 'std::atomic<unsigned int>'`,
  além de `store`, `fetch_add`, `exchange` e `std::isfinite`), enquanto
  `std::atomic<bool>` não falhava. Sem `Suppress: [pp_file_not_found]` no
  `.clangd`, cabeçalhos em `src/` e `include/` acusavam
  `'machine/endian.h' file not found`.
- **Causa.** Três falhas encadeadas:
  1. `compile_commands.json` gravava `xtensa-esp32-elf-g++` sem caminho
     absoluto e `devcontainer.json`/`Dockerfile` não incluíam
     `toolchain-xtensa-esp-elf/bin` no `PATH`; o `clangd` falhava em
     `System include extraction: driver xtensa-esp32-elf-g++ not found in PATH`
     e misturava headers do host (`glibc`/`libstdc++` 12) com
     `newlib/platform_include`.
  2. Mesmo encontrando o compilador, o `clangd` 14 ignora o target
     `xtensa-esp-elf` e não define `__XTENSA__`; com isso `esp_cpu.h` e
     `spinlock.h` entravam no ramo RISC-V, emitiam ~19 erros antes de
     `#include <atomic>` e estouravam `-ferror-limit=19`, abortando a
     instanciação do template `std::__atomic_base` (base de `std::atomic<int>`/
     `<unsigned int>`/`<long>`, mas não da especialização completa
     `std::atomic<bool>`).
  3. Ao transferir comandos de `.cpp` para `.h`, o `clangd` 14 descartava os
     `-isystem` obtidos via `--query-driver`, fazendo cabeçalhos caírem nos
     headers do host sem `machine/endian.h`.
- **Correção (06/12/2026, §2.72).** `scripts/regenerate_compiledb.sh` passou a
  gravar o caminho absoluto do compilador e os `-isystem` extraídos da própria
  toolchain Xtensa em `compile_commands.json`; `devcontainer.json` e
  `Dockerfile` incluíram `toolchain-xtensa-esp-elf/bin` no `PATH`; `.clangd`
  definiu `__XTENSA__`/`__xtensa__`/`__XTENSA_EL__`, removeu a supressão de
  `pp_file_not_found`/`bad_member_call` e isolou `tests/` com
  `CompilationDatabase: None` (removendo `--compile-commands-dir` de
  `.vscode/settings.json`).
- **Como evitar.** Sempre regenerar `compile_commands.json` com
  `./scripts/regenerate_compiledb.sh` após mudanças de build/SDK e manter
  `tests/test_clangd_config.py` na suíte para detectar regressões de includes ou
  macros do alvo no `clangd`.
- **Evidência.** §2.72; varredura `clangd --check` limpa nos 38 arquivos do
  firmware; `tests/test_clangd_config.py` (2/2 OK); `pio run` e `pio check`
  aprovados.

### 3.52 Gráficos paravam de ajustar o eixo Y e travavam o zoom/arraste no Y (06/12/2026)

- **Sintoma.** Com **Seguir tempo** ativo e **Escala e zoom** recolhido, as
  curvas de **Ângulo da haste** saíam pela borda inferior do gráfico (com área
  vazia acima de 0 rad) e picos de **Velocidade do motor** ultrapassavam as
  bordas superior e inferior.
- **Causa.** Quatro defeitos encadeados em `pendulum_bench/gui.py`:
  1. `add_mouse_down_handler(callback=self.manual_view)` disparava em qualquer
     clique sobre um gráfico (foco de janela, clique simples, clique direito,
     duplo clique e todos os quadros durante arraste), desligando `auto_y` e
     `follow`.
  2. `freeze_axis` sem limites explícitos chamava `dpg.set_axis_limits` com os
     limites antigos por 2 quadros a cada evento de roda ou botão pressionado,
     bloqueando o zoom e o arraste no eixo Y mesmo no modo manual.
  3. Reativar **Seguir tempo** (`change_follow`) ou alterar **Janela (s)**
     (`change_window`) retomava o eixo X sem restaurar o `auto_y` suspenso por
     `manual_view`, que permanecia desligado e oculto dentro de **Escala e
     zoom**.
  4. `toggle_curve` dependia de `isinstance(sender, str)` para identificar o
     gráfico; em cliques reais do Dear PyGui `sender` pode chegar como inteiro,
     pulando `fit_axis_to_curves`/`enable_axis_auto_fit`. Além disso, faltava
     `range_fit=True` nos eixos Y para ignorar referências I2C em cache com
     carimbo anterior ao início da janela X.
- **Correção (06/12/2026, §2.73).** `manual_view` passou a responder só a roda
  do mouse e arraste (`threshold=4`), sem travar limites em `freeze_axis`
  quando não há faixa explícita; duplo clique (`refit_hovered_plot`),
  **Seguir tempo** e **Janela (s)** restauram o Y automático suspenso sem
  sobrescrever faixas manuais explícitas; `toggle_curve` extrai o gráfico de
  `curve_tag`; `pendulum_y` e `motor_y` usam `range_fit=True` e `raw_curve`
  inicia com `show=False`.
- **Como evitar.** Testar callbacks do Dear PyGui também com `sender` numérico
  e manter regressões cobrindo interação de mouse, restauração de `auto_y` e
  preservação de faixa manual explícita em `tests/test_gui.py`.
- **Evidência.** §2.73; `verify_bench_workflows` aprovado nas 5 resoluções e
  suíte completa **554/554 OK**.

### 3.53 LQR dependia da conexão serial para iniciar (06/12/2026)

- **Sintoma.** Levantar a haste até o equilíbrio com a serial desconectada
  deixava a ponte desarmada.
- **Causa.** A habilitação dependia do comando `ENABLE` e o watchdog serial
  supervisionava qualquer acionamento.
- **Correção.** A task de controle passou a reconhecer a aproximação
  controlada da referência e só aplica o timeout serial a acionamentos de
  bancada. Habilitação e proteção do LQR e da ponte continuam no mesmo
  caminho para ambas as origens.
- **Evidência.** Teste de integração nativo em `tests/test_motor_driver.cpp`
  (§2.74–2.75). O executor vincula o módulo de controle usado na task.
  Os testes que incluem o simulador do motor compilam seus próprios cenários.

### 3.54 Extração do controle deslocou auxiliares do tick para a flash (06/12/2026)

- **Sintoma.** O ELF do primeiro build após a extração colocou auxiliares do
  ciclo de controle em `.flash.text`. Com `inline` e `IRAM_ATTR` juntos,
  o linker Xtensa reportou `dangerous relocation: l32r: literal placed after use`.
- **Correção.** Os auxiliares que mudaram de seção usam
  `IRAM_ATTR` na definição sem `inline`. O laço, a espera pelo próximo tick
  e a publicação da rajada também ficam em `.iram0.text`.
- **Evidência.** Inspeção do ELF com `xtensa-esp32-elf-objdump -tC` no
  Devcontainer, em `.cache/main-split/symbols-500us.txt`. A medição da
  duração do tick depende de ensaio na placa.

### 3.55 Instabilidade e falha na busca de equilíbrio com adaptação rápida, IIR ordem 3 e guarda cega à tensão (06/12/2026)

- **Sintoma.** Ao habilitar o LQR sem peso externo (~0°), o pêndulo saturava a
  corrente (`−555 mA`) e desarmava por `PENDULUM_LIMIT` (`fault=5`) em `< 1 s`,
  sem estabilizar nem convergir da referência validada `+3,374°` para `0°`.
- **Causa.** Combinação de ajustes ativos agressivos (`balance_adaptation_time_ms
  = 1000` acoplando com o polo de roda em `−1,32 rad/s` com `M_s = 4,7`,
  `filter_order = 3` a `10 Hz` dobrando o atraso de grupo e ganhos a 60%
  saturando os `55 mN·m` da fonte acima de `~2,5°` de desvio) com a guarda de
  saturação de `LqrController::update_balance` avaliada só pelo limite de
  corrente (`0,276 N·m`), ignorando o envelope de tensão/fem (`0,055 N·m`).
- **Correção.** `LqrController` passou a limitar a guarda de saturação e a
  validação da adaptação pelo envelope direcional de tensão/fem quando `R` e
  `V_lim` estão configurados; perfil de 100 µs regravado e ajustes estáveis
  (`filter_order=1`, `5000 ms`, `500 mdeg/s`, ganhos a 80%) aplicados em RAM por
  `SET` (ver §2.77).
- **Como evitar.** Manter `filter_order = 1` em 10 Hz, `balance_adaptation_time_ms
  ≥ 5000` (separação de escala em relação ao polo de roda) e regressão
  `check_voltage_saturation_pauses_adaptation()` em
  `tests/test_balance_adaptation.cpp`.
- **Evidência.** §2.77; 108 testes unitários OK, `pio check` limpo e placa
  verificada em 300/300 amostras válidas após upload e `SET`.

### 3.56 Queda ao retirar o peso após deslocar o equilíbrio (06/12/2026)

- **Sintoma.** A haste sai do equilíbrio com carga e chega ao anteparo após a
  proteção `PENDULUM_LIMIT` interromper o controle a ±15°.
- **Causa reproduzida.** O equilíbrio aprendido permanece deslocado durante
  os primeiros ciclos. O atraso acumulado de posição e velocidade e a queda
  do torque disponível com a rotação limitam o transitório. O teto só de
  corrente permitia integrar um pedido já limitado em tensão.
- **Correção e evidência.** Anti-windup direcional por tensão e ensaio de
  sintonia com retirada de ±5,5°. Resultados, ajustes e limites em §2.78.

### 3.57 Observação pela serial interferia na captura autônoma (07/12/2026)

- **Sintoma.** O pêndulo cai quando o computador é desconectado após um
  levantamento manual com a bancada aberta.
- **Causas reproduzidas no código.** Com heartbeat recente, o firmware voltava
  a esperar um novo levantamento a cada tick. Ao fechar a bancada, o worker
  enviava uma parada explícita mesmo durante uma sessão de observação.
- **Correção.** A captura local segue as guardas de ângulo, velocidade e
  qualidade das leituras com ou sem serial. Fechar uma sessão de observação
  encerra o heartbeat sem enviar uma parada. Evidências em §2.81.

### 3.58 ESP32 reinicia ao retirar o USB com o pêndulo em equilíbrio (07/12/2026)

- **Sintoma.** O LQR capturado localmente estabilizou a haste com o computador
  conectado. A haste caiu quando o cabo USB saiu, com a fonte externa ligada.
- **Evidência.** A telemetria mostra LQR ativo e falha zero antes da desconexão.
  Ao reconectar, o tempo de atividade havia voltado e o primeiro diagnóstico
  registrou watchdog do RTC (`0x10`). Com a ponte desarmada, a retirada não
  reiniciou a placa nessa repetição, mas houve oscilação visível no LED.
- **Pendente.** Medir a linha de 3,3 V e o pino `CHIP_PU/EN` do ESP32 no
  instante da retirada do USB. Os dados disponíveis confirmam o reinício e
  ainda não determinam o que o provocou. Ver §2.81.

## 4. Manual consolidado (referência)

Esta seção descreve o que existe hoje, sem repetir o histórico. Onde um detalhe
depende de um ensaio, o texto aponta para a seção 5.

### Aparência, tema e janela

O GUI acompanha o tema claro/escuro do sistema. Como o app roda no container e
não enxerga o dconf/portal do host, a ponte **scripts/system_theme_bridge.py**
executa no host e grava `.cache/system_theme.json` a cada segundo com a opção
`color-scheme` e o tema GTK do GNOME. O GUI relê o arquivo a cada 1,5 s e troca
a paleta sem reiniciar. Para reativar a ponte depois de reiniciar a máquina:
`python3 scripts/system_theme_bridge.py >/dev/null 2>&1 &`.

Sem a ponte, a detecção tenta, nesta ordem: `PENDULUM_BENCH_THEME=dark|light`,
`gsettings`, `~/.config/gtk-{3,4}.0/settings.ini`, `Net/ThemeName` do
XSETTINGS e, por fim, escuro. A janela aparece como
**bench — bancada do pêndulo**, com `WM_CLASS=bench/Bench` e o ícone do pêndulo
(`assets/bench_icon_64.png` e `assets/bench_icon_128.png`, gerados por
`python3 scripts/generate_bench_icon.py`).

### Hardware e acionamento M0

O driver usa a saída **M0/P1 da MKS**: PWM nos GPIO32/33/25, enable no GPIO22 e
correntes A/B nos GPIO39/36, conforme Kconfig. M1 permanece desabilitado. Os
AS5600 continuam na aquisição existente e GPIO0 permanece reservado.

A leitura usa shunt R010 de 0,01 Ω, ganho 50, fase A no GPIO39 e B no GPIO36. O
ensaio de campo girante na V3.2 Plus da bancada mostrou A e B crescentes com a
corrente positiva: `I = (leitura_mv − offset_mv) / 500` nos dois canais. O
esquema [Deng FOC 3.0](../components/mks_dual_foc_v32/schematic_deng_foc_3.0.pdf)
mostra U7 invertido em relação a U6; outra placa com essa diferença exige
mudança no código e nova validação na bancada. A correlação entre PWM e corrente
medida nesta placa prevalece sobre a referência.

As duas correntes medidas produzem `Ic = −Ia − Ib`; Clarke/Park alimenta os PIs
d/q. O driver mede as fases a cada ciclo após os offsets, inclusive parado. A
interface mostra A/B/C continuamente. Durante o acionamento, a proteção verifica
as fases antes de validar o ângulo, preservando as correntes se o encoder falhar.
Não usa o alvo de torque como substituto da corrente medida.

O exemplo 9 (`9_online_current_sense_test.ino` dos exemplos MKS-DUALFOC)
mostra leitura isolada e inverte apenas B. O exemplo 7
(`7_current_control_example`) é a referência de controle em corrente, com
`foc_current`, vínculo do sensor de corrente e `initFOC()`. A implementação
ESP-IDF também verifica a resposta das correntes antes de concluir o alinhamento,
em vez de confiar apenas nos sinais fixos. Na falha `CURRENT_ALIGNMENT`, o
diagnóstico preserva as médias da janela usadas na decisão; a interface as
distingue das correntes instantâneas dos outros erros. O diagnóstico ADC também
informa tensões e offsets, sem acrescentar leituras ao ciclo FOC. Assim é
possível separar um offset incorreto de um problema na corrente medida quando a
validação das correntes não passa.

Configurações antigas podem conservar GPIO36/39 na ordem incorreta: confira
`M0_OUT1_CS_GPIO=39` e `M0_OUT2_CS_GPIO=36` em menuconfig antes de gravar.

O firmware implementa FOC em corrente com recursos do ESP-IDF. Os ensaios
adaptam os procedimentos de
[identificação R/L do SimpleFOC](https://docs.simplefoc.com/motor_characterisation)
e [medição de KV](https://docs.simplefoc.com/kv_rating_measure); não chamam a
biblioteca Arduino. Nenhuma dependência nova foi instalada. As etapas permitem
cancelar e acompanhar o ensaio sem bloquear a serial. O pulso de indutância usa
espera adaptativa de 0–200 us. A confirmação do PWM e a leitura do ADC entram no
limite de 350 us da tentativa.

A linha **Ponte M0** mostra EN solicitado e lido no GPIO22, os três duties lidos
do LEDC, o último comando Vd/Vq, os dois ângulos usados e a velocidade
calculada. O registro fica congelado na falha, antes de baixar EN, o que separa
uma rejeição anterior à habilitação de uma interrupção após aplicar tensão. EN é
lido no pad do ESP32; os duties são registros do periférico. Esses dados não
medem os sinais nos terminais do motor nem confirmam a alimentação da ponte. Uma
divergência de EN interrompe o acionamento com a causa própria
`BRIDGE_ENABLE`.

**Testar acionamento · 3 s · sem encoder** é um ensaio manual separado. Prenda a
haste e deixe a roda livre. O campo fica parado por 0,5 s e gira lentamente por
mais 2,5 s, com teto na tensão de alinhamento e a mesma rampa regulada pelas
correntes A/B/C. A parada é automática. Continua verificando corrente, ADC, EN,
prazo do controle e heartbeat; **Parar motor** também cancela. Somente esse teste
dispensa o ângulo e o limite de velocidade derivado do encoder. Ele não estima
parâmetros, não confirma movimento, invalida o alinhamento e não permite ativar o
controle. Os ensaios de identificação continuam exigindo encoder. O botão só
fica disponível após receber o diagnóstico novo do firmware.

Confira a tensão informada em **Sensores e calibração** (aba 2): uma fonte de
14 V exige informar 14 V e aplicar. O campo não mede a fonte. Não aumente o
limite de corrente apenas para contornar uma falha de comunicação.

### Motor 2805: Kt, KV e limites elétricos

A [ReadytoSky](https://www.readytosky.com/e_productshow/?512-2805-140kv-Gimbal-Brushless-Motor-for-3-Axis-Camera-Gimbal-512.html=)
confirma 140KV, dimensões aproximadas de 34,5 × 14 mm e furo de 5,4 mm. Não
publica corrente contínua, duração de pico ou torque nessa página. A
[Flycat/AMOV](https://amovrobotlab.com/products/brushless-gimbal-motor-2208-for-gopro-motors)
informa 41 ± 0,5 g para o 2805. Os valores de 11,2 Ω, 14,8 V e 5 A aparecem em
outro bloco, identificado como 22804 100T, e não comprovam a capacidade do 2805.
Uma carga de câmera em gramas também não define torque sem o braço de alavanca.

Pela [convenção do ODrive](https://docs.odriverobotics.com/v/latest/fibre_types/com_odriverobotics_ODrive.html),
`Kt = 8,27 / KV`: 140KV corresponde a aproximadamente 0,0591 N·m/A. Essa relação
usa tensão entre fases e corrente de fase de pico, conforme as
[unidades declaradas pelo fabricante do controlador](https://docs.odriverobotics.com/v/latest/hardware/odrive-motors.html).
Multiplicar por 0,5/1/5 A dá 0,0295/0,0591/0,295 N·m, mas não estabelece quais
correntes o motor suporta nem por quanto tempo.

O ensaio do projeto usa a força contraeletromotriz de fase no eixo q:
`KVq = rpm / Eq` e `Kt = 1,5 * Eq / velocidade_rad_s = 14,324 / KVq`. Os
últimos ajustes registrados na bancada foram KVq de 117,763 rpm/Vq e Kt de
0,121633 N·m/A. Na convenção entre fases, esse KV equivale a cerca de 68 rpm/V,
ainda diferente dos 140 nominais. A diferença exige conferir a identificação ou
aferir o torque; não é resolvida somente trocando o coeficiente.

Com R medida de 11,278 Ω por fase, Id zero e rotor parado, as estimativas são
`Iq ≈ Vq/R` e `P_cobre = 1,5 * R * Iq²`. Usando o Kt registrado:

| Torque comandado | Iq necessária | Queda resistiva de fase | Perda no cobre |
| --- | ---: | ---: | ---: |
| 0,010 N·m | 0,082 A | 0,93 V | 0,11 W |
| 0,030 N·m | 0,247 A | 2,78 V | 1,03 W |
| 0,060 N·m | 0,493 A | 5,56 V | 4,12 W |

São cálculos elétricos, sem validação térmica ou aferição mecânica de torque.
Com limite FOC de 2 V, a corrente estacionária estimada é 0,177 A e o torque
eletromagnético estimado é 0,0216 N·m antes do teto de software de 0,010 N·m.
Em movimento, a força contraeletromotriz reduz a tensão disponível para corrente.
O limite de corrente de 2 A usado nos ensaios é uma proteção, não uma referência
de operação. O código aceita até 3 A; essa faixa também não é uma especificação
do motor. O PWM atual limita o vetor de tensão à metade da fonte: 7 V com 14 V.
Cinco amperes de fase exigiriam cerca de 56,4 V resistivos e dissipariam 423 W
nesse modelo; esse ponto não é atingível em retenção com esta alimentação.

Uma próxima etapa de bancada pode ensaiar teto de torque de 0,030 N·m, limite FOC
de 4 V e proteção de fase de 0,4 A, preservando o alinhamento em 2 V. É um ponto
proposto para validação breve, não uma capacidade contínua aprovada. Esses
ajustes entram pela GUI sem rebuild. Esta pesquisa não os aplicou à placa nem
alterou os valores iniciais; 0,060 N·m contínuos e 0,300 N·m de pico permanecem
sem comprovação para o exemplar da bancada.

**Limite de 12 V entre fases.** Com fonte confirmada em 14 V, foi aplicado e
relido pela serial o limite FOC de 6928 mV: amplitude senoidal de fase de
6,928 V, equivalente a 11,99965 V de pico entre duas fases
(`V_entre_fases = √3 * V_fase`). O PWM senoidal atual permite até 7 V de fase
com essa fonte. A tensão se refere à componente comandada pelo PWM; os pulsos de
chaveamento continuam usando o barramento de 14 V.

O teto não força essa tensão continuamente. O controle de corrente calcula a
tensão necessária até o limite. Os tetos de torque de 0,010 N·m e de corrente de
fase de 2 A foram preservados, assim como o alinhamento em 2 V. `SET` e `GET`
confirmaram o ajuste; a ponte terminou desarmada, com EN baixo e os três duties
zerados. O ajuste vale na RAM, sem `SAVE`. Como `SET` invalida o alinhamento,
ele foi refeito em 2 V e concluído com sete pares de polos. O motor terminou
alinhado e desarmado.

### Firmware, tasks, filas e aquisição

O [diagrama do firmware](architecture/rendered/firmware.svg) detalha as classes
e as tasks. A [visão geral](architecture/rendered/presentation.svg) mostra os
fluxos entre os encoders, o ESP32, o motor e a bancada. As fontes são
[firmware.puml](architecture/diagrams/firmware.puml) e
[presentation.puml](architecture/diagrams/presentation.puml).

| Classe | Arquivo ou pasta | Responsabilidade |
| --- | --- | --- |
| `AS5600_driver` | `src/encoders/` | Adquirir ADC/I2C, configurar o sensor e aplicar zero, sentido e curva calibrada. |
| `LowPassFilter` | `src/filters/` | Preparar e aplicar filtros IIR/FIR. |
| `LqrController` | `src/control/` | Estimar o estado, calcular o LQR e ajustar a referência de equilíbrio. |
| `MotorController` | `src/control/` | Controlar e proteger o motor: ciclo por amostra, FOC em corrente, modos manuais, ensaios e limites. |
| `MotorDriver` | `src/motor/` | Só hardware: PWM, ponte, ADC de corrente e tensões aplicadas. |
| `MotorCalibration` | `src/motor/` | Procedimentos de bancada: alinhamento de polos, R/L, KV, spin e teste de acionamento. |
| `EncoderCalibration` | `src/encoders/` | Coletar, calcular e aplicar a calibração do encoder no firmware. |
| `SerialCommandParser` | `src/telemetry/` | Validar e reunir comandos completos. |
| `BenchLink` | `src/telemetry/` | Executar uma passagem do enlace: UART, confirmações, telemetria, rajada e gravação na NVS. |
| `BenchLinkStore` | `src/telemetry/` | Gravar registros; o firmware adapta o `NVSManager` e o teste nativo usa memória. |
| `NVSManager` | `src/storage/` | Ler e gravar registros na NVS. |
| `BenchWindow` | `pendulum_bench/gui.py` | Exibir controles, estado, diagnósticos, gráficos e status da calibração. |
| `BenchSession` / `BenchState` | `pendulum_bench/session.py` | Ser dona da conexão e entregar um instantâneo imutável da sessão. |
| `LqrCalibration` | `pendulum_bench/lqr_calibration.py` | Identificar a dinâmica e validar ganhos pela thread serial. |
| `ActuatorModel` | `pendulum_bench/model.py` | Limitar tensão, corrente e torque a partir dos ajustes ativos. |
| `TwinLive` / `TwinReplay` | `pendulum_bench/twin.py` | Converter telemetria e registros em quadros do gêmeo. |
| `Recording` / `load_recording()` | `pendulum_bench/recording.py` | Ler CSV/JSON/JSON.GZ e reconstruir eventos por `time_us`. |
| `TwinView` | `pendulum_bench/twin_view.py` | Desenhar haste, roda, referência e limites, sem gerar comandos. |
| `TwinPanel` | `pendulum_bench/twin_panel.py` | Coordenar os modos ao vivo e reprodução e a abertura de registros. |

`src/main.cpp` inicializa os recursos e contém as tasks. A aquisição, o
controle e a serial executam `EncoderAcquisition`, `ControlLoop` e
`BenchLink`. `BurstCapture` publica amostras do controle na fila do
enlace. Os ajustes de software ficam no par
`src/config/bench_settings.{h,cpp}`; o Kconfig contém somente hardware. Os
headers sem `.cpp` ficam em `include/<domínio>/`; os headers dos módulos com
implementação continuam em `src/<domínio>/`, ao lado do `.cpp`. Os codecs do
protocolo são gerados do mesmo esquema: C em `src/telemetry/generated/` e Python
em `pendulum_bench/telemetry_bp.py`.

| Task | Núcleo / prioridade | Trabalho |
| --- | --- | --- |
| `acquisition_task` | 0 / 10 | Ler os encoders, aplicar filtros e confirmar ajustes. |
| `control_task` | 1 / 10 | Decidir a captura autônoma, executar FOC no tick de `CONTROL_TICK_US`, atender as malhas manuais e executar o LQR no período configurado. |
| `bench_link_task` | 0 / 2 | Laço fino de `BenchLink::process_pending()`: atender UART, transmitir dados e gravar ajustes e calibrações. |

No boot, `app_main()` chama `FirmwareStorage::load()` para ler da NVS os
ajustes, o alinhamento e as referências de equilíbrio por modo de leitura.
A `control_task` restaura os
registros compatíveis e acompanha o levantamento da haste pelas amostras da
aquisição. A captura autônoma e o comando `ENABLE` passam por
`enable_lqr()`. O `LqrController` calcula o torque e o `MotorController`
executa o FOC e protege a ponte. O enlace fornece o heartbeat usado para
supervisionar acionamentos da bancada e sinaliza `DISABLE` com prioridade.

O núcleo 1 separa o FOC das esperas de I2C e ADC2. O PWM usa LEDC a 25 kHz; as
correntes de fase usam ADC1 em modo contínuo (DMA, 20 kHz total, 10 kHz por
canal) e o tick só lê o último frame pronto. O controle não acessa I2C ou ADC2.
Um timer de disparo único desperta a aquisição no próximo prazo de encoder ou
telemetria, descontando o trabalho já executado; cada encoder mantém seu prazo,
em atraso conta os períodos perdidos e lê uma vez. Os períodos iniciais são 5 ms
no motor e 10 ms na haste; o controle recebe notificações a cada tick do FOC
(500 us no build padrão, 100 us na variante de 10 kHz) e a taxa do LQR é
configurada separadamente (inicialmente 5 ms).

No modo analógico acima de 2 ms, a referência I2C de comparação é pulada no
passe da conferência de CONF, as referências dos dois encoders são alternadas e
as conferências ficam em fases de 0/50 ms na grade de 100 ms (a primeira depois
do boot cai em 100/150 ms). Em aquisições **abaixo de 2 ms**
(1 kHz) a conferência de CONF roda em `service_config()` e a referência de
comparação em `service_reference()`, depois das duas leituras, para não
deslocar o timestamp das amostras. `service_reference()` lê a referência a
10 Hz (fases de 25/75 ms da grade de 100 ms) e só quando a folga até o próximo
prazo comporta a transação; o resultado fica em cache e as amostras seguintes o
repetem com o timestamp original, então a curva verde anda em degraus. As fases
(25/75 ms da referência fora do passe e 0/50 ms da conferência de CONF) e a
seleção dos ajustes de cada canal ficam em `src/config/bench_settings.cpp`: o
`AS5600_driver` recebe um `EncoderSettings` já resolvido, com o
`EncoderSchedule` do canal, e não distingue motor de haste. O
estimador também ignora a primeira amostra publicada antes de uma troca de
ajustes. O conjunto de taxas máximas validado em 17/11 é aquisição de 1 ms com
oversampling 2, telemetria de 10 ms e LQR de 250 us (4 kHz); o conjunto de 5 ms
continua na NVS até um `SAVE` autorizado. Para calibrar o ADC pela referência
I2C, use aquisição de 2 ms ou mais lenta: em 1 kHz a referência atualiza a
10 Hz e fica até 100 ms atrás da amostra, o que excede a janela de 5 ms da
calibração. Esta leitura fora do passe está no firmware gravado em 30/11
(sha256 `9da72cbb…`).

| Fila | Capacidade | Conteúdo |
| --- | ---: | --- |
| `latest_samples` | 1 | Últimas amostras dos dois encoders; publicação por `xQueueOverwrite()`. |
| `telemetry_frames` | 1 | Último quadro de ângulos disponível para transmissão. |
| `control_frames` | 1 | Estado, correntes, identificação e diagnóstico do controle. |
| `settings_commands` | 1 | Ajustes enviados à aquisição. |
| `acquisition_replies` | 1 | Confirmação da aquisição para o controle. |
| `control_commands` | 4 | Ações enviadas pela bancada. |
| `settings_replies` | 4 | Confirmações e pedidos de persistência enviados à serial. |
| `burst_frames` | 16 | Amostras da rajada de 2 kHz aguardando transmissão; descarte contado. |

A aquisição publica após cada leitura, sem esperar o outro encoder. Timestamps
individuais identificam amostras novas. O estimador aceita repetições sem
derivar novamente; dados antigos, inválidos ou fora do prazo desarmam o motor. As
filas de quatro itens permitem atender uma parada durante um pedido pendente.

Somente `bench_link_task` acessa a UART0 a 921600 baud. Envios parciais continuam
quando há espaço no FIFO, por notificação do timer de aquisição. A serial alterna
ângulos e diagnósticos para evitar privação dos quadros de aquisição. A task é um
laço fino sobre `BenchLink::process_pending()` e o mesmo módulo é compilado pelo teste
nativo, com UART e NVS simuladas. A pilha da
serial tem 8 KiB para quadros e gravação NVS (4 KiB causaram estouro na placa); a
aquisição usa 6 KiB, pois a versão com 4 KiB deixou apenas 448 bytes livres após
aplicar ajustes. O diagnóstico informa a margem mínima de cada task.

**Aquisição e estimador.**

```text
ANALOG: OUT → ADC → calibração → filtro angular → estimador
        STATUS/ANGLE por I2C → referência independente no gráfico
I2C:    STATUS/ANGLE → estimador e gráfico
```

Os dois modos usam o mesmo `LqrController`; a referência I2C não substitui o ADC no
modo analógico. O driver força `PM=NOM` e watchdog desligado nos dois sensores.
No analógico, confirma OUT em REDUCED (10–90% VCC) nos dois encoders, o que
mantém a saída em 330..2970 mV e evita a saturação do ADC perto de 3,1 V; no
I2C, preserva OUT e confere a configuração a cada 100 ms. Uma escrita descarta a
primeira amostra para aguardar estabilização. Ímã ausente invalida o I2C; campo
fraco ou forte gera aviso. Cada amostra ADC exige a quantidade configurada de
conversões válidas e permite até duas tentativas extras para rejeitar picos;
falhas persistentes invalidam a amostra. O driver desfaz 0/2π antes de filtrar e
retorna o ângulo em `[0, 2π)`. Timestamp não crescente ou lacuna maior que 1,5
período reinicia o histórico.

O `LowPassFilter` oferece IIR Butterworth de ordens 1–3, em cascata de seções de
segunda ordem (uma de primeira quando a ordem é ímpar), e FIR Hamming de ordens
2–64. Tipo e ordem são comuns; cortes e períodos são próprios dos encoders. Os
coeficientes são preparados ao aplicar ajustes, sem alocação durante a leitura. O
projeto usa `double`; o processamento por amostra usa `float`, porque o ESP32 só
tem FPU de precisão simples. Os cortes iniciais são 20 Hz no motor e 10 Hz na
haste (detalhes em [Filtros](#filtros)).

O estado do LQR contém ângulo da haste, velocidade da haste e velocidade da roda
relativa à haste. Diferenças circulares e timestamps próprios produzem as
velocidades. Passa-baixas de primeira ordem usam os cortes de velocidade e o
intervalo real; esses cortes são independentes dos filtros angulares.

A correção de recuperação do I2C é aplicada pelo CMake ao fonte usado no build.
Reinicia e mascara interrupções antes de reconectar os pinos e evita que um erro
persistente na ISR impeça a task de concluir a recuperação. O SDK instalado não é
alterado; se o fonte do SDK mudar, o build exige revisar a correção. Os testes
reproduzem a falha e exercitam a versão corrigida.

**Captura autônoma.** Alimente a placa pela fonte externa com a haste afastada
pelo menos 10° do equilíbrio. Levante a haste manualmente e mantenha-a próxima
da referência até o LQR assumir. A referência é a calibração de
equilíbrio persistida compatível com a leitura ativa, ou o zero calibrado da
haste. A janela de captura é de ±3° ou metade do limite angular configurado,
o menor dos dois. Por pelo menos 100 ms, o ângulo bruto e o filtrado precisam
estar nessa janela, a velocidade da haste precisa ficar em até 0,5 rad/s e a
roda precisa respeitar seu limite de velocidade. A task também exige leituras
válidas dos dois encoders, offsets de corrente prontos, alinhamento do motor,
ganho angular e constante de torque válidos.

O LQR autônomo pode iniciar e continuar com ou sem a bancada conectada para
observação. Mantenha a alimentação externa ao remover o cabo USB.
**Parar motor** desarma e bloqueia a captura até o próximo boot.
Comandos de acionamento aceitos pela bancada assumem o controle da sessão e
passam a depender do heartbeat. Aplicar ou salvar ajustes também encerra a
captura autônoma até reiniciar.

**Proteções e sessão.** Amostras inválidas, antigas, fora de sincronia, atrasos de
controle e limites de movimento desarmam o motor. Perda de heartbeat desarma os
acionamentos comandados pela bancada. A primeira causa da parada é conservada
durante a queda. Uma falha com o LQR autônomo ativo bloqueia nova captura até
o próximo boot. `DISABLE` interrompe também os ensaios. Habilitação e comandos
manuais não são persistidos. `BenchSession` é a única dona da conexão, do CSV,
do heartbeat e dos pedidos. Sua thread recebe dados e atende a parada e o
cancelamento sem esperar pelo desenho. `poll()` reduz os eventos em ordem e
entrega `BenchState`. A janela mantém o formulário, os históricos e os estados
de apresentação.
`active_settings` vem da confirmação serial; `saved_settings` só é conhecido
após confirmar uma gravação — um `GET` não comprova persistência.

Cada `SampleRecord` conserva o timestamp de aquisição, a geração dos ajustes e o
controle/equilíbrio que já haviam chegado naquele ponto. O gêmeo usa esse contexto
por amostra, sem antecipar o último controle de um lote. Alterar os ajustes cria
outra geração; salvar o mesmo conjunto não a altera. A fila de amostras é
limitada e conta descartes da apresentação; o CSV recebe os quadros antes dessa
fila e não perde dados por lentidão do desenho.

`run_gui()` supervisiona o processo gráfico para permitir Ctrl+C durante
bloqueios de X11/OpenGL. Pausa e zoom afetam a apresentação. Fechar a sessão de
observação encerra o heartbeat. O fechamento encaminha uma parada explícita
pendente ou cancela a calibração LQR em andamento. A proteção de perda de
heartbeat do firmware cobre os acionamentos da bancada.

A política de descoberta é única: `discovery.scan_decision()` classifica a
varredura (conectar à única placa, escolher entre várias ou repetir);
`__main__.discover_port` (terminal) e `BenchSession._resolve_port` (GUI)
mantêm apenas o laço e a interação. O evento de parada chega a `scan_ports()` e
`probe_port()`. `settings_view.py` concentra unidades e conversão do formulário;
`plot_data.py` monta as curvas escolhidas, centra o ângulo da haste em zero e
deriva a velocidade da roda; nenhum dos dois acessa serial. `telemetry.py` define
amostras e decodifica a telemetria; `__init__.py` apenas reexporta os tipos e a
sessão pública, sem imports tardios.

### Filtros

O filtro atua na leitura analógica. O firmware aceita IIR Butterworth de ordem
1–3 ou FIR Hamming de ordem 2–64 (`ordem + 1` coeficientes). Na interface, o
IIR também fica limitado às ordens 1–3 e o FIR não tem ordem livre:
`settings.minimum_fir_order()` calcula a menor ordem Hamming que atinge os dois
cortes e o campo de ordem fica só de leitura. Uma placa com ordem fora dessa
faixa continua aparecendo no formulário com o valor confirmado. Tipo e ordem são
comuns; **Corte do motor (Hz)** e **Corte da haste (Hz)** são independentes. Os
cortes representam meia potência (−3,0103 dB) e devem ficar abaixo de metade da
frequência de aquisição de cada sensor. FIR com ordem insuficiente é rejeitado.

O IIR segue o método do livro de referência (Ibrahim & Ibrahim, *Practical Audio
DSP Projects with the ESP32*, cap. 11 §11.4.1): transformação bilinear com
prewarping, realizada em cascata de seções de segunda ordem; ordem ímpar
acrescenta uma seção de primeira ordem (cap. 13 §13.3). Cada seção tem ganho
unitário em corrente contínua. Ordens altas estreitam a transição perto do corte
e aumentam o atraso de fase; `tests/test_low_pass_filter.cpp` confere a resposta
medida contra a curva de Butterworth analítica (ordens 1–3) e contra o
Exemplo 11.2 do livro.

Se o intervalo entre leituras ultrapassar 1,5 vez o período configurado, o
firmware reinicia o histórico. A primeira saída coincide com a entrada. Quando
isso ocorre continuamente, as curvas ficam sobrepostas mesmo com o filtro
configurado. Confira **Períodos perdidos** em Diagnóstico: reduza **Conversões
ADC por amostra** ou aumente os intervalos de aquisição. A telemetria pode omitir
amostras intermediárias; seu intervalo não mede sozinho a cadência do ADC.

Na bancada de 03/11/2026, 16 conversões e períodos de 2/5 ms excederam a
capacidade da aquisição analógica. Com uma conversão e os mesmos períodos, as
perdas cessaram e as curvas passaram a apresentar valores distintos. Esse ajuste
foi aplicado somente na sessão, sem alterar os ganhos LQR nem gravar na NVS
([analog_filter_2026-11-03.json](measurements/analog_filter_2026-11-03.json)).

A GUI informa o atraso FIR: `ordem * intervalo / 2` por encoder. IIR tem atraso
dependente da frequência. Para comparar filtros, mantenha cortes e intervalos
iguais e registre cada configuração em um ensaio. O CSV guarda medições, sem os
ajustes; anote a configuração de cada ensaio. A seção
[Firmware, tasks, filas e aquisição](#firmware-tasks-filas-e-aquisição) explica os cortes
iniciais de 20 Hz no motor e 10 Hz na haste.

### Encoders e calibração

| Sensor | OUT | SDA | SCL | Barramento |
| --- | --- | --- | --- | --- |
| Motor | GPIO13 | GPIO23 | GPIO5 | I2C1 |
| Haste | GPIO15 | GPIO19 | GPIO18 | I2C0 |

Alimente os AS5600 com 3,3 V e GND comum. Cada sensor usa `0x36` em barramento
separado. No modo analógico, OUT e I2C precisam estar ligados: antes de aceitar
amostras, o firmware verifica `CONF_H/L`, configura OUT, força modo contínuo
`PM=00` e desliga o watchdog `WD=0`. A primeira amostra após escrever é
descartada para estabilização. Nos dois modos, a conferência de `CONF_H/L` é
cacheada por 100 ms: um reset do sensor é detectado nesse prazo e aplicar ajustes
força nova conferência. No analógico, o cache evita uma transação I2C por amostra
e libera o período de aquisição. No modo I2C, confere PM/WD e preserva OUT; esse
modo não depende da faixa analógica do DAC.

O [datasheet do AS5600](https://look.ams-osram.com/m/7059eac7531a86fd/original/AS5600-DS000365.pdf)
define intervalos de 5, 20 e 100 ms nos modos de economia. O watchdog pode
selecionar LPM3 após um minuto sem movimento. Esses modos não servem como base
para a comutação e o LQR a poucos milissegundos. Ler I2C mais rápido não garante
um ângulo novo: a captura de 03/11 mostrou degraus de cerca de 100 ms no motor,
mesmo com quadros a cada 5 ms. A escrita permanece restrita a CONF; não altera
posições programadas, filtros internos nem OTP.

No modo analógico, os dois encoders usam **OUT REDUCED (10–90% VCC)**.
REDUCED/FULL define a faixa elétrica de OUT; ANALOG/I2C define a fonte do ângulo.
Em FULL (0–100% VCC) a saída chega a ~3,3 V; com a atenuação de 12 dB o ADC do
ESP32 satura perto de 3,1 V (raw 4095), a amostra vira `ADC_SATURATED` e é
descartada. REDUCED mantém uma volta completa em 330..2970 mV, abaixo do fundo de
escala. OTP e faixa angular permanecem intactas. O sensor representa uma volta
completa; posicione os 180° de movimento da haste longe dos extremos da saída.
Os extremos iniciais são **330/2970 mV nos dois encoders**; os campos
**ADC a 0°/360°** definem a conversão de tensão em uma volta completa. Zero e
sentido valem em ADC e I2C; alterar esse zero compartilhado não elimina a
diferença entre os dois caminhos. O curso da haste é limitado pelo anteparo; a
calibração usa a cobertura alcançável (mínimo de 158,4°, 0,44 da volta) e pode
ser concluída com
**Concluir calibração**.

**Calibração automática por I2C.** Em **Configuração e calibração →
Sensores e calibração**, clique em **Calibrar encoder do motor** ou **Calibrar
encoder da haste**. Use modo analógico com telemetria ativa; a coleta usa o
conjunto aplicado na placa, então campos ainda não aplicados não bloqueiam o
botão. Gire manualmente e devagar: uma volta completa no motor ou o curso
disponível na haste (o anteparo limita o percurso); se a coleta não fechar
sozinha, clique em **Concluir calibração**. O botão só envia a conclusão com
cobertura mínima de 160° (o cálculo exige 158,4°); abaixo disso o status informa
quantos graus faltam e a coleta continua, sem abortar.
A bancada coleta posições, calcula os limites e o alinhamento contra o I2C e
aplica o conjunto por `SET`; a calibração não grava na NVS. O `SET` leva só os
campos da calibração (mínimo, máximo, curva e deslocamento rígido I2C); as demais
edições continuam no formulário e precisam de **Aplicar alterações**. Para
persistir, use **Gravar ajustes na placa** no topo da janela. A coleta pode ser
cancelada antes da aplicação; termina sem enviar ajustes se faltar cobertura
após 90 s. Mantenha o motor desabilitado durante a coleta manual. Durante a
coleta a aquisição renova a referência I2C antes de cada amostra, então a rotina
funciona também em 1 kHz.

Os dois encoders usam OUT **REDUCED (10–90% VCC)**; as colunas da calibração
mostram **Motor · REDUCED (10–90% VCC)** e **Haste · REDUCED (10–90% VCC)**. A
mudança de faixa da haste exige recalibrar a haste (ajuste ADC↔I2C) e invalida a
referência de equilíbrio adaptativo da haste; recalibrar a haste não afeta o
alinhamento do motor. Ajustes salvos por firmware anterior são ignorados no boot:
ao atualizar, reaplique os ajustes, recalibre os encoders e refaça o alinhamento
do motor. A faixa aceita continua ampla (−500..4000 mV, mínimo < máximo).

No encoder do motor, **Calibrar encoder do motor** dispensa o giro manual. A
placa gira o rotor em malha aberta por 1,25 volta a cerca de 0,5 rad/s e a
bancada usa a mesma coleta e o mesmo ajuste. A velocidade elétrica é corrigida
pela leitura do encoder, então o giro não exige alinhamento prévio. Mantenha a
haste presa e a roda livre, com leitura analógica e telemetria ativas. Edições
pendentes de outras rotinas (polos, R/L/KV/Kt, zero da haste) não bloqueiam o
giro e não são aplicadas por ele. A ponte
desliga sozinha na etapa 16; sem cobertura em 45 s, ou se a proteção de corrente,
o prazo do controle ou a amostra interromperem o ensaio, nada é aplicado. `SPIN`
é a etapa 15 e a conclusão 16 no resultado do motor. Aplicar a calibração
invalida o alinhamento elétrico: refaça **Identificar polos e alinhar** antes do
LQR ou de ensaios que dependam do alinhamento.

O ajuste usa tensão ADC anterior ao filtro e ANGLE por I2C. Desfaz o zero e
sentido da referência e estima o instante correspondente ao ADC pelos timestamps.
Descarta leituras inválidas, repetidas, perto da passagem de volta ou com
movimento acima de 2,5 rad/s (a referência I2C é renovada antes de cada amostra
durante a calibração, então a compensação de instante continua válida). Reúne
médias em setores de 10°, com pelo menos cinco amostras por setor: exige 24
setores distribuídos pela volta no motor e 16 na haste, além de um percurso real
compatível com o anteparo (cobertura mínima de 158,4°). O percurso conta as
amostras descartadas pela guarda de velocidade, para o anteparo não encurtar a
conta. Isso evita que uma posição parada domine a regressão. Se o anteparo
interromper a varredura antes de a coleta fechar, **Concluir calibração** encerra
e calcula com a cobertura atingida. O ajuste inicial exige amplitude efetiva de
1000..4500 mV e resíduo menor que 2% dessa amplitude. A faixa REDUCED da haste,
2640 mV, continua dentro dessa amplitude. Depois estima a tensão em 33 posições
de uma volta e interpola entre elas. A tabela exige tensões crescentes, correções
de até 120 mV e resíduo final RMS de até 0,005 rad, com pico de até 0,015 rad. Um
OUT constante ou sem relação consistente com I2C encerra a calibração sem aplicar
ou salvar ajustes.

```text
V_ADC[i] = V_min + (V_max - V_min) * i/32 + correção_mv[i]
ANGLE = interpolação inversa entre as tensões da tabela
```

Os limites são extrapolados para 0° e 360°; o movimento da haste limitado pelo
anteparo não vira
uma volta inteira. São coeficientes da conversão ADC em mV, que podem incluir um
mínimo negativo ou máximo acima de 3300 mV. A faixa permitida é −500..4000 mV
para o mínimo e 1..4000 mV para o máximo, com mínimo menor que máximo. As tensões
físicas dependem da alimentação de 3,3 V; no modo analógico o firmware mantém OUT
em REDUCED (10–90% VCC) nos dois encoders.

Ao concluir, compare as curvas em outras posições. O resíduo mostrado mede o
desvio das médias coletadas após a correção por 32 faixas. Essa correção compensa
ganho, offset e a curvatura medida do ADC antes do filtro e do controle. Na
haste, a reta continua fora da região percorrida. Ruído e deriva ainda podem
deixar erro residual; confira outras posições após calibrar. Avisos magnéticos
continuam visíveis e são indicados no resultado da coleta. ANGLE e OUT derivam da
mesma medida do AS5600; a referência I2C evita a conversão adicional do ADC do
ESP32. No modo analógico, essa referência de comparação é atualizada a cada
quatro amostras e reaproveitada nas demais com o timestamp original, porque a
curva I2C do sensor anda em degraus; a curva verde fica em patamares e não atrasa
a aquisição. Registradores:
[ANGLE/OUT do AS5600](https://www.mouser.com/pdfdocs/AMS_AS5600_Datasheet_EN.PDF).

**Alinhamento I2C incorporado à calibração.** A calibração da volta completa
mede cada posição contra a referência ANGLE por I2C e, além da reta e das 31
correções, desloca `pendulum_min_mv` e `pendulum_max_mv` pelo resíduo médio do
conjunto — um deslocamento rígido que fecha o offset residual (1,4° custam
10 mV em 2640 mV). Não existe mais um botão separado de alinhamento estático: a
mesma coleta cobre curva e alinhamento. Se o desvio aparecer só perto da
vertical, o erro é local e o caminho é **Refinar perto do centro**; a varredura
até o anteparo continua sendo a que confere o curso inteiro. Deslocar os extremos muda
a assinatura do equilíbrio adaptativo, então a referência adaptativa anterior
precisa ser refeita, como em qualquer recalibração do ADC.

O ADC pode saturar antes de 3,3 V; uma conversão em 4095 é inválida e não pode ser
recuperada por calibração. Por isso o firmware usa OUT REDUCED nos dois encoders
no modo analógico: a saída fica em 330..2970 mV, longe do fundo de escala (~3,1 V
com atenuação de 12 dB). Confira também o efeito dos pull-ups de 4,7 kΩ da MKS em
GPIO13/15. O datasheet especifica carga mínima de 100 kΩ para FULL e 10 kΩ para
REDUCED. A validade analógica indica aquisição sem erro ou saturação; um OUT
desconectado pode produzir tensão aparentemente válida.

**Diagnóstico dos sensores.** Use a etapa de aquisição junto com o erro:

| Etapa / resultado | Interpretação |
| --- | --- |
| `CONFIG_READ`, `CONFIG_WRITE`, `STATUS_READ`, `ANGLE_READ` | Falha na transação I2C; confira alimentação, GND, SDA/SCL e pull-ups. `0x103` sozinho não identifica a causa. |
| `CONFIG_VERIFY` / `0x108` | O modo OUT relido difere do solicitado. |
| `MAGNET` / `0x108` | STATUS respondeu, mas o ímã está ausente, fraco ou forte demais. |
| `ADC` | Falha ou saturação da leitura analógica. |
| `SETTLING` | Amostra descartada após alterar OUT. |

O ângulo I2C exige MD=1 (`STATUS & 0x20`). Com MD=1, ML/MH geram aviso de campo
fraco/forte, sem descartar ANGLE. `STATUS=0x33` permite ler com aviso de ímã
fraco; `0x67` permite ler sem aviso. MD=0 continua inválido (`0x108`). Falhas
I2C, saturação ADC e falhas de configuração continuam erros. Confira
magnetização diametral, distância e alinhamento. O ADC pode produzir ângulo
enquanto o I2C rejeita o campo. STATUS é consultado para a referência verde, sem
invalidar o resultado analógico. `CONF_L=0x00` corresponde a FULL; `0x10`, a
REDUCED. No modo analógico, a etapa esperada de OUT é REDUCED (`CONF_L=0x10`)
para motor e haste; no modo I2C o OUT é preservado. A GUI mostra
OUT <observado> (esperado REDUCED). Se a etapa chega a `MAGNET`, o barramento
comunica; inverter SDA/SCL não corrige o campo magnético. Registradores não lidos
aparecem como `-1`. Trocar ajustes, reset, desconexão ou ausência de diagnóstico
por 3 s limpa o texto antigo.

**Centro pelos batentes.** Na seção **Equilíbrio LQR** (aba 2), com a ponte
desligada, selecione **Iniciar medição dos batentes**. Percorra lentamente até os
dois batentes e permaneça cerca de dois segundos em cada extremo. Selecione
**Concluir medição**. O curso é o medido — não se supõe 180° — e o ponto médio
do arco percorrido vai para **Zero do ângulo** da haste; o status mostra o curso
e os dois ângulos medidos. Revise, aplique e use **Gravar ajustes na placa** para gravar
na NVS. Com esse zero aplicado, o gêmeo desenha os batentes como medidos. Esse é
o centro geométrico do curso; o equilíbrio gravitacional pode ficar deslocado por
assimetria dos batentes ou da massa. Se o LQR não mantiver a haste parada perto
da vertical, meça o equilíbrio com **Centro pela vertical** (abaixo) antes de
usar esse zero no LQR.

A medição usa a referência I2C, inclusive durante aquisição analógica. No
analógico acima de 2 ms, a referência atualiza a cada quatro amostras, mas
conserva o timestamp da leitura real; no passe da conferência de CONF ela é
pulada e os dois encoders ficam defasados (referências alternadas e conferências
em fases de 100/150 ms). Em 1 kHz a referência passa a ser lida fora do passe,
a 10 Hz, e fica até 100 ms atrás da amostra; durante a calibração do encoder a
aquisição força uma leitura fresca antes de cada amostra, então a rotina funciona
em 1 kHz. A interpolação do percurso não muda. Desenrola o percurso antes
de calcular o centro; extremos em lados opostos de 0° não produzem uma média
errada. Rejeita captura sem dois extremos distintos, salto de ângulo, lacuna,
leitura inválida ou falta de permanência nos batentes. Reinício, alteração de ajustes, perda da
conexão ou acionamento descartam a coleta. Durante a coleta, os comandos de
acionamento ficam bloqueados; **Parar motor** continua disponível.

**Centro pela vertical.** Ainda em **Equilíbrio LQR**, com a ponte desligada,
segure a haste o mais vertical possível (mesmo que a leitura na tela esteja longe
de 0°) e selecione **Calibrar centro na vertical**. Mantenha-a parada: a rotina
confere o repouso pelo desvio-padrão do ângulo filtrado (≤0,4°) e usa essa pose
como vertical, coloca o novo zero no formulário e envia por `SET`; **Salvar na
placa** grava na NVS. A barra de progresso mostra repouso e aplicação, e o texto
mostra θ e oscilação ao vivo. Exige taxa efetiva de telemetria de 60 Hz ou mais
(o conjunto 5/5 ms dá ~190 Hz); abaixo disso o botão avisa antes de começar.
Reinício, alteração de ajustes, perda de conexão ou acionamento descartam a
medição, e a espera é limitada a 120 s. O motor fica desligado e o alinhamento
elétrico não muda. A precisão desse zero é a da mão do operador (tipicamente
~1°); o equilíbrio adaptativo compensa o resíduo e o **Centro pelos batentes**
continua disponível como referência geométrica. Não substitui a calibração
automática do LQR, que identifica ganhos.

Enquanto qualquer rotina longa roda (centro pela vertical, centro pelos
batentes, calibração automática do LQR, calibrações do ADC e ensaios do motor),
o botão que a iniciou fica destacado em âmbar (e habilitado, para a cor cheia);
ao terminar, cancelar, reiniciar a placa ou perder a conexão, ele volta ao normal.
O painel correspondente mostra uma barra de progresso — no centro pela vertical
ela avança por fase e dentro da queda. Rotinas que só leem a placa não dependem
de diagnóstico recente do acionamento; se o driver estiver em falha latente, use
**Parar motor** antes de armar ou iniciar a calibração automática do LQR.

**Refinamento ADC perto do centro.** Em **Sensores e calibração** (aba 2), use
**Refinar perto do centro** com o motor desarmado e aquisição analógica
aplicada. Percorra lentamente de −16° a +16°. A coleta usa setores de 1°, exige
cobertura dos dois lados e calcula a curva com a referência I2C, compensando a
diferença de instante das leituras; os campos reaproveitados mantêm o timestamp
original, então o instante continua válido. Somente os nós observados da tabela
ADC são atualizados. Zero geométrico, extremos de tensão e regiões distantes
permanecem iguais. A interface informa o resíduo anterior e posterior, aplica e
salva após confirmação pela serial. O I2C usado para calibrar não substitui o ADC
durante o controle.

Os cortes de **Estimativa de velocidade** são independentes dos cortes do filtro
angular e valem nos dois modos. Uma ordem angular menor reduz atraso; a velocidade
continua filtrada antes de entrar no LQR. Ajustar estes cortes não exige
recompilar, nem invalida um alinhamento compatível.

### LQR

O estado é `[ângulo da haste, velocidade da haste, velocidade da roda relativa
à haste]`, em rad e rad/s. O zero ajustado da haste deve ser a vertical superior.
Os três ganhos têm entrada em torque: `u = −Kx`, em N·m. O torque positivo é no
sentido positivo do encoder da roda; use esse mesmo sinal no modelo mecânico.

O estimador deriva os ângulos filtrados com os timestamps de cada encoder. Trata
a passagem de 0/2π, exige duas amostras novas por encoder e não deriva amostras
repetidas. A derivada passa por um filtro de primeira ordem, usando o corte do
respectivo encoder e o intervalo real. Isso reduz os degraus de quantização: um
passo do AS5600 em 5 ms equivale a 0,307 rad/s. Esse filtro também atua na
aquisição I2C; o ângulo digital permanece direto.

O FOC usa o ângulo **sem filtro**, com extrapolação pela velocidade das duas
últimas amostras do motor. Limita o torque por `torque_limit` e
`Kt * current_limit`; o PI de corrente tem limite vetorial de tensão. O alvo de
corrente muda na cadência do controle (LQR ou PI manual, tipicamente 5 ms), mas o
FOC roda a cada tick. Para não repetir degraus de torque em 200/400/600 Hz, o
firmware interpola o alvo linearmente ao longo de `control_period_us` em cada
tick: o PI e o feedforward `R·Iq` usam o valor suavizado (`applied_current_a`),
enquanto `target_current_a` continua sendo o valor final publicado na
telemetria. O atraso médio é o mesmo do ZOH anterior (meio período de controle),
mas sem degraus; **Parar motor** zera a rampa na hora.

O FOC é solicitado a cada 500 us no núcleo 1 (período do tick definido no build
por `CONTROL_TICK_US`; a variante de 10 kHz usa 100 us); o LQR começa em 5 ms.
A taxa do LQR pode ser maior que a da aquisição: com aquisição de 1 ms, o LQR de
250 us (4 kHz) foi validado sem falhas e reduz a idade da amostra no instante do
torque. Os ganhos mudam com o período e devem ser recalculados para ele; a
calibração automática agora preserva o `control_period_us` ativo ao recalcular e
gravar. A Riccati da bancada certifica até 4 kHz com os pesos validados (o
limite de iterações subiu para 60 mil) e a simulação de sintonia usa o mesmo
período do LQR; acima de 4 kHz o ajuste não tem certificação. A rampa de corrente
usa o maior entre `control_period_us` e `motor_period_us`, para não encurtar a
suavização quando o LQR é mais rápido que a aquisição. As
correntes de fase são lidas pelo
ADC1 em modo contínuo com DMA a 20 kHz (10 kHz por canal): o tick do FOC só drena
o último frame pronto, sem esperar conversão. A amostragem é assíncrona à PWM; o
diagnóstico usa a última amostra de cada fase e, na identificação de indutância,
o instante da leitura (erro de até um período de amostragem, 50 us). A aquisição
fica no núcleo 0, com períodos iniciais de 5/10 ms para motor/haste. Esses
períodos não garantem estabilidade nem precisão de comutação. Meça latência e
reduza os períodos conforme a velocidade e a resposta elétrica do motor. A
ativação rejeita `velocidade_limite * período_motor >= π/2`, para reduzir
ambiguidade angular.

O motor só habilita com alinhamento válido, estado estimado, Kt positivo, algum
ganho não nulo e haste/roda dentro dos limites. Ganhos começam em zero.
Identificar o motor não determina os ganhos LQR: ainda são necessários os
parâmetros mecânicos da haste e da roda, a convenção de sinais e as matrizes Q/R.
A validação dos ganhos deve incluir o período de controle e os atrasos dos
filtros. O LQR de equilíbrio atua perto do centro: partir de um batente próximo
de ±90° exige primeiro demonstrar torque suficiente para tirar a haste do apoio,
e o limite angular de ativação não deve ser ampliado para substituir essa
verificação.

**Ativar controle** é a operação contínua: não existe prazo máximo de execução.
Os 25 s pertencem somente ao ensaio de validação da calibração. **Parar motor**,
falha de aquisição, corrente, limites de movimento ou perda de conexão desligam o
acionamento. A primeira causa da parada é conservada até a próxima ativação ou
aplicação de ajustes; a queda posterior não substitui o diagnóstico.

**Cálculo dos ganhos.** `pendulum_bench/lqr.py` calcula `u = −Kx` a partir de um
modelo contínuo medido, com entrada em N·m e o mesmo estado. O arquivo JSON do
modelo contém:

| Campo | Conteúdo |
| --- | --- |
| `a` | Matriz contínua 3×3 na convenção dos encoders configurados. |
| `b` | Três coeficientes da entrada de torque em N·m. |
| `control_period_us` | Período de controle entre 250 e 100.000 us. |
| `state_weights` | Três pesos positivos da diagonal de Q. |
| `torque_weight` | Peso positivo R. |

No Devcontainer:

```sh
python3 -m pendulum_bench.lqr modelo_medido.json
xvfb-run -a python3 tests/test_lqr.py
```

O cálculo discretiza por retenção de ordem zero, resolve a Riccati discreta e
verifica a estabilidade também após arredondar os ganhos para o protocolo.
Imprime os quatro campos de ajuste; não envia comandos à placa. Um modelo sem
convergência ou sem estabilidade certificada é rejeitado. Essa verificação vale
para o modelo linear informado; a recuperação com saturação e os atrasos reais
ainda precisam de ensaio físico.

### Equilíbrio adaptativo em tempo real

Em **Equilíbrio LQR → Equilíbrio adaptativo** (aba 2), habilite o ajuste, aplique
e salve. O zero geométrico continua sendo o centro medido pelos batentes. A
referência do LQR passa a ser ajustada lentamente para reduzir o momento da roda,
proporcional à sua velocidade absoluta. O objetivo é retirar a rotação contínua
causada por erro no centro de massa ou na medição; as correções rápidas seguem
com o LQR. Analógico e I2C usam a mesma implementação.

A compensação usa `r_dot = −(K_roda / K_ângulo) * ω_absoluta / T` em cada ciclo do
LQR. A velocidade vem do estimador comum; não passa por outro filtro lento antes
da integração. Isso permite frear e inverter a roda quando o estado exigir, sem
esperar uma janela de RMS. A prioridade continua sendo estabilizar a haste.
A integração pausa com velocidade da haste acima de 1 rad/s ou ângulo além
de `pendulum_limit_mdeg`, o mesmo limite de segurança que encerra o LQR.
Sob saturação, só permite passos que reduzam o módulo do torque pedido.
O teto de torque usa a corrente e, com resistência configurada, o
envelope direcional de tensão e força contraeletromotriz. A janela de
validação pausa durante saturação. O passo respeita a taxa configurada e
o limite angular da referência. O campo
`balance_max_offset_mdeg` permanece no registro para preservar o layout da NVS e
do protocolo, mas não limita mais a adaptação: os batentes físicos ficam além do
limite de segurança e não podem ser ponto de equilíbrio do controle.

A validação é independente da correção: mede janelas de `max(60 s, 3T)`, com a
haste próxima da referência, baixa velocidade média e torque moderado. Exige giro
médio abaixo de 0,5 rad/s, deriva linear da referência menor que 0,05° na janela
e RMS até 10% acima da janela anterior (tolerância mínima 0,05 rad/s). Picos
isolados pausam a coleta; afastamento da referência, velocidade média da haste ou
torque médio altos descartam a janela. Salva a referência média da janela. Essa
medição não bloqueia nem torna lenta a compensação. O valor aprendido não altera
os ganhos, a curva ADC ou o zero.

| Ajuste | Inicial | Faixa |
| --- | ---: | ---: |
| Autoajuste habilitado | não | não/sim |
| Tempo de compensação | 5 s | 1–120 s (recomendado ≥ 5 s) |
| Deslocamento máximo (reservado) | 2° | 0,1–45° |
| Velocidade máxima | 0,1°/s | 0,001–3°/s (recomendado ≤ 0,5°/s) |

O deslocamento efetivo segue `pendulum_limit_mdeg`, o mesmo limite angular de
segurança que encerra o LQR. Os
limites da haste e da roda permanecem absolutos. A interface mostra a referência,
a rotação média, o RMS e o estado: medindo base, ajustando, validado, limite ou
pausado. Desativar o aprendizado mantém a última referência validada.

O aprendizado roda em RAM durante o equilíbrio. Ao parar, a referência validada é
salva automaticamente, com EN desligado, em `balance_adc` ou `balance_i2c`. O salvamento isolado não grava outros ajustes temporários. A
interface confirma **salvo na NVS** ou mostra o erro. A referência é restaurada no
próximo boot se a fonte, zero, sentido e curva ADC forem compatíveis. Interromper
a alimentação antes de parar conserva apenas a última referência que já havia
sido salva. Esse cuidado evita desgaste e pausas de flash durante o controle. O
aprendizado reinicia a partir da última referência validada.

Erros no centro de massa podem causar velocidade residual da roda; o problema é
discutido em
[Muehlebach e D'Andrea, seção III-B.1.b](https://ethz.ch/content/dam/ethz/special-interest/mavt/dynamic-systems-n-control/idsc-dam/Research_DAndrea/Cubli/RevisedManuscript.pdf).
Este projeto usa compensação integral limitada, com validação por RMS. A correção
começa no primeiro ciclo e continua enquanto o controle estiver ativado.

### Calibração automática do LQR pela interface

Na seção **Equilíbrio LQR** (aba 2), use **Calibrar LQR**, com a haste
apoiada no batente e a roda livre. Kt e resistência devem estar identificados em
**Motor e operação**. Os campos editados precisam estar aplicados ou recarregados
antes de começar.

O zero da calibração é o centro dos batentes. Faça nesta ordem: **(1)** meça o
centro dos batentes; **(2)** use **Aplicar** para levar o zero à sessão;
**(3)** use **Gravar ajustes na placa** para gravá-lo; **(4)** inicie a calibração do LQR
com a haste apoiada num batente. Com esse zero aplicado, o apoio fica a cerca de
±90° e o curso medido precisa ficar entre 170° e 190°. A rotina recusa iniciar a
excitação da roda com a haste em outra posição.

A rotina conserva a fonte aplicada em **Aquisição**: **ANALOG** ou **I2C**.
Prepara motor/haste a 5/5 ms no analógico, com quatro conversões ADC por amostra,
ou 2/5 ms no I2C. No analógico, usa IIR de primeira ordem, cortes angulares de
40/30 Hz e cortes de velocidade de 20/15 Hz. No I2C, os cortes de velocidade são
40/20 Hz. O controle permanece a 5 ms.

Antes do alinhamento e antes de medir a roda, a rotina confere o apoio. Com o zero
conhecido, o ângulo no batente precisa ficar entre 80° e 100° e a velocidade da
haste abaixo de 0,15 rad/s. Para entrar na fase da roda, a roda também precisa
estar abaixo de 1 rad/s e a haste em repouso pela mesma janela de dispersão usada
na detecção da soltura. Enquanto faltar apoio, a interface repete a orientação a
cada 0,5 s, mostra o θ atual e, se o θ no apoio não fica perto de ±90°, pede para
refazer o centro dos batentes e aplicar. Nenhum pulso de torque da roda é enviado
antes dessas condições; a espera das fases de offsets não tem prazo fixo. Se
depois do alinhamento a roda não parar ou a haste não estiver apoiada em 15 s, o
ensaio termina antes da excitação, informando que a medição da roda não foi
iniciada por falta de apoio.

A rotina roda na thread da serial. Os prazos de vivacidade em tempo de host são
folgados (1,0 s sem amostras, 0,4 s para confirmar um `MOTOR`) porque a thread da
GUI pode segurar o GIL durante um quadro; a lacuna real de aquisição é conferida
pelos timestamps do firmware e encerra a rotina acima de 0,5 s. As esperas do
operador não têm prazo.

Durante a excitação da roda a haste precisa ficar **apoiada e solta** no
batente: a conferência usa a faixa de apoio (80–100° com o zero conhecido) e a
velocidade da haste (≤0,15 rad/s), não uma janela estreita em torno do ângulo
inicial — a reação dos pulsos e a folga do batente mexem alguns décimos de grau.
Não segure a haste nessa fase; se ela sair do apoio, a mensagem mostra o ângulo
e a velocidade medidos.

Alinha o motor e mede a inércia e o atrito da roda. No primeiro aviso, leve a
haste perto da vertical, mantenha-a parada por dois segundos e solte sem
empurrar. Pulsos curtos e a queda livre identificam a gravidade, o equilíbrio e a
resposta ao torque. O cálculo usa integrais de posição para reduzir o efeito da
quantização. O ajuste da roda separa o pequeno torque residual dos offsets de
corrente. A identificação usa os ângulos brutos da fonte selecionada; a detecção
da soltura e a validação usam seus ângulos filtrados, como o controlador. A curva
I2C de comparação não substitui a aquisição analógica. Se OUT ficar inválido
durante o posicionamento, a rotina aguarda uma leitura válida com a ponte
desligada e reinicia a detecção de repouso; durante o acionamento, uma amostra
inválida ou antiga interrompe o ensaio. Na queda livre, depois de desligar os
pulsos, uma leitura inválida encerra a captura; o cálculo usa somente o trecho
válido e rejeita uma queda insuficiente. Se somente a medição de polos for
rejeitada, a rotina desarma, aguarda o rotor assentar e repete uma única vez.
Falhas de corrente ou encoder nunca são rearmadas.

No analógico, nove combinações de pesos LQR são avaliadas antes de aplicar os
ganhos. A simulação inclui os períodos reais, IIR angular de primeira ordem,
filtro de velocidade, quantização, ruído ADC de 0,20° RMS e limites de tensão e
torque. Exige recuperação de ±2° e ±5° e de uma perturbação de velocidade. O
escore considera posição, torque, rotação da roda e saturação. Isso seleciona um
candidato; somente o ensaio físico confirma a calibração. A avaliação avança
entre mensagens seriais, com a ponte desligada e cancelamento disponível.

Os ganhos são calculados, verificados e aplicados na sessão. Após realinhar, a
interface pede o segundo posicionamento perto da vertical. Solte e afaste a mão:
a rotina ativa o controle e valida por 25 segundos, sem toques. O resultado mostra
os ganhos, o erro angular, o pico de corrente e a saturação da tensão.

Os cálculos e comandos são automáticos. Os dois posicionamentos são necessários
porque a capacidade atual não permite subir do batente até a vertical. Não é
preciso medir ângulos, preencher matrizes, copiar ganhos ou executar scripts. As
etapas de posicionamento aguardam sem prazo fixo, com a ponte desligada; sensores
e conexão continuam supervisionados. O repouso é avaliado pela dispersão e pela
tendência da posição em uma janela de 250 a 300 ms. Ruído em uma única diferença
de ângulo não reinicia a espera.

Os limites de corrente e tensão são preservados. O teto de torque nunca supera o
valor aplicado pelo operador nem `Kt * Imax`; a síntese usa a capacidade
estimada de torque com o motor parado. Isso permite explorar frenagem sem
presumir que o motor entrega o alvo quando a tensão satura.

**Cancelar calibração** e **Parar motor** desarmam e restauram os ajustes
anteriores. Falhas, amostras antigas, reinício ou falta de confirmação também
interrompem. A janela informa quando não conseguiu confirmar a restauração ou a
parada. A sequência roda na thread serial existente e continua atendendo seus
prazos quando o gráfico pausa. O a rotina não grava na NVS: após passar na
validação e confirmar EN e PWM desligados, informa o resultado e mantém os
ganhos validados aplicados na sessão. Use **Gravar ajustes na placa** para
persistir. Ensaio rejeitado ou cancelado não altera a memória.

O alinhamento (polos, sentido e zero elétrico) fica ativo na RAM ao concluir
**Identificar polos e alinhar** e é gravado em `pendulum/motor_align` junto com o
conjunto ativo quando você usa **Gravar ajustes na placa**, separado dos ajustes. No boot, o firmware
valida o registro e recupera o alinhamento sem energizar a ponte. Mede novamente
os offsets de corrente com EN baixo antes de permitir armar. Não ativa motor nem
controle automaticamente.

Aplicar ganhos, filtros, limites ou o zero da haste preserva o alinhamento. Mudar
modo de leitura, zero/sentido do motor ou sua calibração ADC invalida a referência
elétrica. Registro incompatível, tamanho/versão inválidos, polos divergentes ou
troca da ordem dos pinos de fase não são aceitos. Alterações mecânicas no encoder
ou nos cabos do motor exigem nova identificação e gravação.

O registro de ajustes é `settings`. Registros de chaves anteriores são
ignorados no boot; ao atualizar de um firmware antigo, reaplique os ajustes,
recalibre os encoders e refaça **Identificar polos e alinhar**. Revalide a
referência de equilíbrio adaptativo (`balance_adc`, invalidada pela assinatura
do sensor). O registro `motor_align` não é apagado, mas só é restaurado no boot
quando a assinatura do encoder do motor coincide com os ajustes ativos.

### Controle manual pela GUI

Na aba **Configuração e calibração**, seção **Motor e operação**, escolha
**Torque**, **Velocidade** ou **Posição** e use **Aplicar comando**. Exige
alinhamento válido e Kt aplicado. O LQR e o comando manual são exclusivos:
iniciar um encerra o outro.

Os parâmetros e a calibração ficam à esquerda, com rolagem própria. O dial
permanece à direita e **Aplicar comando** fica logo abaixo dele. Uma única parada
global fica na lateral direita do cabeçalho, em todas as abas. Diagnósticos e
ajustes avançados ficam em seções recolhíveis; uma falha abre o diagnóstico. O
dial mostra o ângulo atual em azul, mesmo com o gráfico pausado. Arraste o
marcador laranja para preparar uma posição: o dial escolhe o caminho mais curto
até esse ângulo e o campo numérico permite deslocamentos multivoltas. Arrastar não
envia comandos; confirme no botão abaixo do dial. Em velocidade, informe o módulo
e escolha **Horário** ou **Anti-horário**; o sentido segue o encoder configurado,
confira a correspondência física em baixa velocidade. Leituras inválidas ou sem
atualização ocultam o ponteiro e impedem usar o dial. Com o envio de ângulos
desativado, ele usa o diagnóstico do driver a 20 Hz.

- **Torque:** referência em N·m com sinal. A corrente q segue `torque / Kt`. Ao
  atingir o limite local de velocidade, deixa de aplicar torque que acelere no
  mesmo sentido. Esse modo não mantém uma velocidade.
- **Velocidade:** referência em rad/s com sinal. O PI de velocidade calcula o
  torque necessário, respeitando o teto escolhido.
- **Posição:** deslocamento em rad desde o início do controle manual, com voltas
  acumuladas. O ganho de posição gera uma referência de velocidade limitada; o
  mesmo PI de velocidade gera o torque. Atualizar o comando preserva a origem;
  depois de parar, o próximo início define outra origem.

Velocidade e torque não são referências independentes: em velocidade ou posição, o
torque varia com o erro e a carga. O limite permite comparar movimentos com pouca
ou muita capacidade de aceleração. A fonte, a tensão máxima e a corrente
admissível também limitam o resultado.

O teto de torque manual não supera o ajuste global nem `Kt * Imax`. O campo limita
a edição ao valor disponível, sem aumentar os ajustes da placa. Ao receber Kt e os
limites pela primeira vez, a GUI inicia o teto manual com o torque disponível;
reduções feitas pelo usuário permanecem no formulário. O teto global fica em
**Motor e operação → Ajustes do acionamento** (aba 2). A velocidade inicial do
formulário é 1 rad/s; escolher zero mantém o motor parado. Valores inválidos
mostram o campo e a faixa permitida antes do envio. O teto local de velocidade
deve ficar abaixo da proteção global da roda. Ganhos, referências e limites
manuais são temporários; não entram no `SAVE`. A GUI mostra o modo e as
referências confirmadas, posição acumulada, velocidade e torque alvo já limitado.
`Id/Iq` continuam disponíveis no estado do controle; o torque físico depende da
precisão de Kt e da medição de corrente.

As malhas externas avançam apenas com uma amostra nova e aceita do encoder ativo.
O FOC mantém o último alvo entre leituras. O PI suspende a integração na saturação
de torque ou tensão e permite descarregar o integrador. O ganho proporcional de
velocidade começa em 0,02 N·m/(rad/s), o integral em 0,002 N·m/rad e o ganho de
posição em 8 s⁻¹. Integral zero deixa erro sob atrito ou carga constante; um
integral grande diante do atrito estático da roda (cerca de 0,0045 N·m) acumula
torque com o rotor parado e produz ciclos lentos de aderência e deslizamento. A
velocidade manual usa um passa-baixas de primeira ordem no corte configurado para
o motor. A posição continua acumulando o ângulo sem filtro; as proteções e a
extrapolação do FOC usam a derivada bruta. Uma lacuna que torne o deslocamento
ambíguo interrompe o controle manual. Corrente, ADC, encoder, EN, prazo e
heartbeat conservam as proteções do driver. **Parar motor** desarma a ponte em
qualquer modo.

A tensão q antecipa `R * Iq_alvo` com a resistência identificada. Sem essa
parcela, a malha de corrente dependia do integral para construir a queda resistiva
após cada mudança de torque, e o atraso prejudicava a posição. O PI continua
corrigindo a corrente; os limites de tensão e corrente permanecem.

Os testes de software verificam velocidade, inversão, posição multivoltas,
amostras repetidas, limites e os dois modos de aquisição, com sentido invertido.
Uma planta adicional inclui PWM, circuito RL, força contraeletromotriz, inércia,
atrito e ruído no encoder; o movimento depende da corrente simulada, sem supor
que a corrente medida seja igual ao alvo. Os ganhos iniciais foram ensaiados com
a haste presa e a roda livre (seção 5). Outra carga ou montagem exige nova
avaliação.

### Ensaios de identificação e execução

Compile e grave pelo Devcontainer. Abra `python3 -m pendulum_bench` e use a
seção **Motor e operação** para o acionamento e **Equilíbrio LQR** para o
controlador, na aba **Configuração e calibração**. A ponte inicia desarmada.
Os ensaios dependem de comandos da bancada. **Aplicar alterações**,
**Gravar ajustes na placa** e **Recarregar da placa** ficam no topo da janela,
disponíveis em qualquer aba.
Aplicar usa o formulário completo da aba 2 mesmo quando as seções não estão
visíveis.

A calibração do encoder do motor é feita pelo próprio acionamento em
**Sensores e calibração → Calibrar encoder do motor**, na aba 2. Aplicar os
limites invalida o alinhamento elétrico; refaça **Identificar polos e alinhar** em
seguida.

A identificação de polos, R/L e KV funciona com **ANALOG** ou **I2C**, conforme o
modo aplicado em **Sensores e calibração**. Os dois caminhos entregam o mesmo
`AngleSample` ao `MotorDriver`. Os ensaios usam o ângulo da interface ativa antes
do filtro, com calibração, zero e sentido já aplicados. No modo analógico, a
referência I2C do gráfico não substitui o ângulo ADC nem determina sua validade;
ela é atualizada a cada quatro amostras e conserva o timestamp da última leitura
real. A conferência de OUT é feita no máximo a cada 100 ms nos dois modos, o que
libera o período de aquisição. No modo I2C, a identificação não lê OUT nem depende
de sua faixa de tensão. Alterar o modo desabilita o motor e exige novo alinhamento
por mudar a referência usada. O modo analógico continua exigindo I2C para
verificar/configurar OUT.

1. **Ajustes iniciais.** Confira a tensão real da fonte e ajuste o limite de
   corrente e as tensões de FOC/alinhamento. Aplique os campos. Aguarde a medição
   dos offsets de corrente com a ponte desabilitada: 128 amostras,
   aproximadamente 64 ms. Antes de cada habilitação, o firmware mantém EN baixo
   por 80 us após programar o vetor neutro e confirma os três duties em 50%. A
   atualização do LEDC só entra em vigor no ciclo seguinte; habilitar antes pode
   produzir um pulso entre fases. A espera também vale ao armar e ao ativar o
   controle com a ponte desligada; com o motor já armado, o LQR não reinicia EN.
2. **Identificar polos e alinhar.** Prenda a haste e deixe a roda livre. O ensaio
   aplica um campo parado por 0,5 s, percorre duas voltas elétricas em 1,5 s com
   aceleração suave, espera 0,5 s, retorna em 1,5 s e espera mais 1 s. Mede médias
   de posição nos patamares para não confundir ruído ou acomodação da roda com o
   deslocamento. Compara os percursos de ida/volta, estima pares de polos
   inteiros e encontra sentido e zero elétrico. Na segunda metade do campo
   parado, verifica a média das correntes: Ia deve ser positiva, pelo menos
   10 mA, e Ib negativa, próxima de −Ia/2. Falta de resposta, polaridade ou fases
   incompatíveis interrompem o ensaio antes da varredura; escorregamento ou
   deslocamentos incompatíveis invalidam o resultado. A tensão sobe gradualmente,
   chegando ao teto de alinhamento em 200 ms quando a corrente permite; se o pico
   de fase superar metade do limite, a amplitude é reduzida na razão entre esse
   alvo e a corrente medida. Isso dá margem antes da proteção instantânea, que
   permanece no limite configurado e continua interrompendo qualquer leitura acima
   dele. O ensaio não aplica mais o degrau completo de tensão em um motor de
   resistência desconhecida.
3. **Medir R/L.** Imobilize o rotor com um dispositivo mecânico. O ensaio aumenta
   a tensão d em 300 ms, mede a corrente estacionária e estima a resistência de
   fase. Depois estima Ld e Lq pelo transitório RL. Confirma o novo duty no
   hardware e usa o instante central da conversão da fase com maior projeção no
   eixo ensaiado, evitando misturar instantes de dois ADCs na inversão do modelo.
   Mede oito pulsos por lote e adapta a espera de 0 a 200 us se a resposta média
   estiver abaixo de 10% ou acima de 85% da corrente estacionária. Aceita quatro
   lotes por eixo, com dispersão máxima de 25%, em até 96 tentativas por eixo.
   Uma leitura isolada ruim não encerra o ensaio; corrente acima do limite, falha
   de ADC/PWM e tentativa acima de 350 us continuam interrompendo. O diagnóstico
   mostra base, variação de corrente, duração medida, razão `R·ΔI/V` e motivo da
   rejeição. Se mesmo a menor espera já encontrar corrente estabilizada, a medição
   falha e não inventa uma indutância. Movimento acima de 0,03 rad invalida o
   teste.
4. **Medir KV.** Libere a roda, mantendo a haste presa. O ensaio aplica a tensão de
   alinhamento no eixo q. Compara velocidades médias em janelas de 1 s; termina
   quando duas janelas diferem menos de 5%, ou falha após 10 s. Exige velocidade
   acima de 1 rad/s e resistência disponível, além de alinhamento válido, que pode
   ser recuperado da NVS. Após **Testar acionamento sem encoder** ou mudar a
   referência do encoder, clique novamente em **Identificar polos e alinhar** e
   depois em **Medir KV**, sem outro teste sem encoder entre essas etapas. A
   interface mostra a condição que impede R/L/KV junto aos botões; KV também fica
   indisponível enquanto não houver resistência medida ou aplicada.
5. **Aplicar e gravar.** Ao concluir cada ensaio, a bancada copia os valores
   medidos para o formulário (polos, R, Ld, Lq, KV e Kt quando existirem). Revise e
   aplique; **Copiar resultados para os ajustes** refaz a cópia. **Aplicar
   alterações** desabilita o motor e preserva o alinhamento quando a referência do
   motor é a mesma. Ao concluir **Identificar polos e alinhar** (etapa 5), o
   alinhamento fica ativo na sessão, sem gravação automática; use **Gravar ajustes
   na placa** com o motor parado para persistir. R/L, KV e teste sem encoder
   também não são salvos automaticamente. **Gravar ajustes na placa** no topo da
   janela aplica o formulário e grava em seguida. **Recarregar da placa** devolve
   o conjunto gravado e avisa se descartou alterações não aplicadas. A seção
   **Parâmetros identificados** indica o que foi medido e ainda não está aplicado.

**Armar com torque zero** energiza a ponte e não ativa o controle. É opcional:
**Aplicar comando** arma o motor automaticamente após o alinhamento. Exige
alinhamento válido, medido ou recuperado da NVS; Kt e ganhos não são necessários.
O motor armado continua sujeito a amostra antiga, prazo do controle, corrente e
heartbeat, e é desarmado por falha, **Parar motor**, aplicação ou salvamento de
ajustes e perda de conexão. Enquanto o LQR está desligado, a linha de estado
mostra `motor armado · torque zero`. **Ativar controle** é independente: com a
ponte já armada, ele assume o torque sem reiniciar EN.

**Parar motor**, no topo da janela, desabilita a ponte e cancela ensaios. Falha de
corrente, ADC, encoder ou prazo interrompe o acionamento. A perda de heartbeat
interrompe o acionamento da bancada. Após falha do driver, a interface mantém
**Parar motor** disponível e desabilita os botões que o firmware rejeitaria.
Use **Parar motor** para reiniciar os offsets e recuperar o alinhamento
compatível. Repita a identificação se ela tiver falhado. Corrija a causa antes
de repetir. Reiniciar a placa volta a permitir a captura autônoma após um novo
levantamento manual.

Os valores iniciais são 0,25 A de limite e 0,5 V de alinhamento. São limites
iniciais de bancada, sem validação do motor acoplado. Tensão baixa pode não
produzir movimento ou corrente suficiente; o ensaio rejeita sinal insuficiente. O
limite de corrente é verificado por software a cada ciclo, não é uma proteção
independente do firmware nem uma determinação da corrente nominal.

**O que é medido.** A resistência usa `R = Vd / Id`, na convenção de Clarke/Park
com amplitude de pico. É resistência de fase equivalente estrela; não é a
resistência entre dois terminais. As indutâncias usam a resposta ao degrau:

```text
L = −R * dt / log(1 − R * ΔI / V)
```

O firmware rejeita transitórios muito pequenos, praticamente estacionários ou com
aquisição acima de 350 us. Não mede indutâncias cujo transitório seja rápido
demais para PWM/ADC/timing disponíveis. O PWM a 25 kHz e a leitura em frame do
ADC contínuo introduzem erro de carimbo de até um período de amostragem (50 us);
compare com instrumento antes de usar para ajuste fino. No ensaio de velocidade,
`E = |Vq| − R * Iq` desconta a queda resistiva. A interface apresenta **KV em
rpm/Vq**, calculado a partir de `E`; essa convenção não é diretamente
intercambiável com KV de catálogo, que pode usar tensão de linha, RMS ou tensão do
barramento. Com corrente q de pico:

```text
Kt estimado = (3/2) * E / velocidade_rad_s
```

Kt é uma estimativa elétrica; atrito, corrente, perdas da ponte e aceleração
residual afetam o resultado. A detecção de polos pressupõe que o rotor acompanhe o
campo sem perder sincronismo. O ensaio não descobre a corrente contínua
admissível, que depende de aquecimento e condições mecânicas.

### Ajustes

Os campos abaixo vêm depois dos 21 ajustes de aquisição no protocolo v5. São
inteiros assinados de 32 bits e a interface converte as unidades exibidas.

| Campo | Unidade no protocolo | Faixa | Inicial |
| --- | --- | --- | --- |
| `control_period_us` | us | 250–100000 | 5000 |
| `sample_timeout_us` | us | 2000–200000 | 30000 |
| `sample_skew_us` | us | 1000–200000 | 15000 |
| `pendulum_limit_mdeg` | miligraus | 1000–45000 | 15000 |
| `wheel_limit_mrad_s` | mrad/s | 1000–500000 | 100000 |
| `lqr_angle_gain_micro` | 10⁻⁶ N·m/rad | −100000000–100000000 | 0 |
| `lqr_pendulum_rate_gain_micro` | 10⁻⁶ N·m·s/rad | −100000000–100000000 | 0 |
| `lqr_wheel_rate_gain_micro` | 10⁻⁶ N·m·s/rad | −100000000–100000000 | 0 |
| `torque_limit_unm` | µN·m | 1–1000000 | 10000 |
| `torque_constant_unm_a` | µN·m/A de pico | 0–1000000 | 0 |
| `current_limit_ma` | mA de fase | 10–3000 | 250 |
| `motor_voltage_limit_mv` | mV | 100–12000 e ≤ fonte/2 | 2000 |
| `alignment_voltage_mv` | mV | 100–3000 e ≤ limite FOC | 500 |
| `current_kp_milli` | 10⁻³ V/A | 1–100000 | 1000 |
| `current_ki_milli` | 10⁻³ V/A/s | 0–10000000 | 100000 |
| `command_timeout_ms` | ms sem heartbeat | 100–10000 | 1000 |
| `motor_pole_pairs` | pares identificados | 0–64 | 0 |
| `motor_resistance_mohm` | mΩ de fase | 0–1000000 | 0 |
| `motor_inductance_d_uh` | µH | 0–1000000 | 0 |
| `motor_inductance_q_uh` | µH | 0–1000000 | 0 |
| `motor_kv_milli` | 10⁻³ rpm/Vq | 0–10000000 | 0 |

Os parâmetros elétricos salvos são resultados de identificação. A sessão sempre
redescobre polos/sentido/zero antes de ativar o controle. R e L não alteram os
ganhos PI automaticamente. Sem eFuse, a calibração ADC1 usa a referência
informada pela bancada. O controle prepara essa calibração antes de encaminhar os
ajustes à aquisição; falha de preparação preserva o conjunto anterior.

### Persistência, NVS e Kconfig

`SAVE` responde `OK` após `nvs_commit()`; falhas de abertura, escrita ou commit
retornam `ERROR`. A NVS existente não é apagada. O registro atual é
`pendulum/settings` (260 bytes), validado no boot. Os limites de tensão são
assinados para guardar extremos efetivos negativos. Sem registro válido, valem os
ajustes iniciais. Registros de versões anteriores são ignorados: não há migração
entre layouts. Ao atualizar de um firmware antigo, reaplique os ajustes, recalibre
os encoders, refaça a identificação de polos e o alinhamento do motor e revalide a
referência de equilíbrio adaptativo `balance_adc`. O registro
`motor_align` não é apagado, mas só é restaurado no boot quando a assinatura do
encoder do motor coincide com os ajustes ativos. O gerenciador segue o papel de
armazenamento do
[NVSManager de referência](https://github.com/OxeBots/embedded-drivers/tree/main/NVSManager).

`SET` desarma, prepara os dois encoders e confirma os ajustes após publicar novas
amostras e atualizar o controle. Há um `SET` pendente por vez. `SAVE` também
desarma e confirma sucesso somente depois de gravar a NVS. No boot, só o registro
atual é lido; sem registro válido, valem os valores iniciais. O Kconfig contém
somente hardware (`pio run -t menuconfig`); os ajustes de software entram pela
bancada, com validação e confirmação pela serial, sem rebuild. Gravar ajustes na placa é
uma ação explícita da interface.

### Diagnóstico e proteções

**Falha ao iniciar o ensaio.** `0x103` é o erro genérico
`ESP_ERR_INVALID_STATE`. Ele pode indicar amostra inválida, idade excessiva,
intervalo irregular ou corrente de fase acima do limite. O código isolado não
identifica a causa. Id/Iq mostrados no quadro normal podem pertencer ao último
ciclo válido; não são evidência da corrente que interrompeu o ensaio.

Falhas do encoder preservam o código nativo e distinguem a etapa: CONF por I2C,
configuração de OUT, estabilização, conversão ADC, tensão fora da faixa calibrada,
saturação, STATUS/ANGLE e ausência de ímã. Um erro de ângulo não é erro de leitura
da corrente de fase. Aumentar o limite de idade não corrige uma amostra inválida.
O LQR descarta até duas leituras inválidas consecutivas por encoder, mantendo o
último torque; a terceira encerra e desabilita a ponte. Falhas persistentes
continuam desabilitando. Para isolar o caminho
analógico, selecione **I2C** em **Sensores e calibração** e aplique; o estimador, o
controlador e as proteções são os mesmos nos dois modos. Nesse modo, o firmware lê
STATUS/ANGLE diretamente, sem verificar ou escrever CONF/OUT. A estabilização do
DAC não invalida uma leitura digital de ângulo. No modo analógico, OUT continua
sendo confirmado antes de aceitar o ADC, com a conferência refeita no máximo a
cada 100 ms.

A linha **Driver** informa a causa, a etapa, a idade e o intervalo da amostra, o
limite temporal e a duração do ciclo FOC. Quando a leitura de corrente foi
concluída, informa as três correntes de fase, o pico e o limite no instante da
falha. Esses dados ficam preservados até Parar, aplicar ajustes ou iniciar um novo
ensaio autorizado. O cabeçalho confirma que o ensaio foi interrompido.

Início e execução exigem amostra com idade até `sample_timeout_us`, o ajuste
**Idade máxima da amostra** da interface (inicial de 30 ms). O período nominal de
aquisição não impõe outro limite de idade. A aquisição publica cada encoder ao
concluir sua leitura; a amostra do motor não espera a leitura da haste.

O driver deriva o ângulo sem filtro usando o intervalo real entre leituras. Esse
intervalo deve ser positivo, não superar `sample_timeout_us` e permitir menos de
meia volta na velocidade máxima configurada da roda:
`velocidade_limite * intervalo < π`. A 100 rad/s, a lacuna deve ser menor que
31,416 ms, respeitando também os 30 ms de idade máxima. Assim, um período perdido
de uma aquisição a 5 ms não interrompe sozinho o ensaio. O estimador LQR e os
filtros mantêm suas próprias verificações de continuidade, pois processam o ângulo
filtrado.

Uma leitura inválida ou salto incompatível é descartada, sem integrar seu
deslocamento. Três leituras novas descartadas consecutivamente interrompem o
acionamento; amostra antiga ou timestamp fora de ordem interrompe imediatamente.
A proteção de corrente permanece instantânea. Uma amostra repetida tem intervalo
zero no diagnóstico e não altera a derivada; sua idade continua sendo verificada.
O novo ensaio ancora seu histórico na amostra aceita para começar, descartando a
pausa anterior.

Se a causa for corrente, confira o pico registrado e a tensão de alinhamento. Se
for idade ou intervalo, confira os períodos perdidos e os tempos de aquisição. O
limite de corrente não deve ser aumentado para contornar um erro genérico. A
mensagem de diagnóstico foi acrescentada ao protocolo v5: a interface ainda
conecta a firmwares v5 anteriores, mas precisa do firmware atualizado para mostrar
a causa detalhada. Após atualizar, reinicie `pendulum_bench`, use Parar, aguarde
os offsets e repita **Identificar polos e alinhar** com a roda livre.

**Diagnóstico do driver (tipo 7).** `WireMotorDiagnostic` inclui causa
`MotorFault`, etapa, erro nativo, idade/intervalo da amostra e duração do ciclo em
us, limite de amostra em us, validade da corrente e correntes A/B/C e limite em
µA. A causa e as medidas são congeladas ao falhar; quadros normais Id/Iq podem
conter medidas anteriores. O diagnóstico tem envio próprio a 20 Hz, mesmo sem
telemetria de ângulos. Sem falha, contém as correntes de fase atuais após a
medição dos offsets, mesmo com o motor parado. As correntes vêm do ADC1 em modo
contínuo (DMA, 20 kHz total); o quadro publica a última amostra drenada no tick do
FOC, não um instante próprio de conversão. Novas causas distinguem as etapas do
encoder e a resposta de corrente incompatível durante o alinhamento, sem alterar o
formato.

**EN, PWM e ângulos (tipo 8).** `WireMotorDriveDiagnostic` complementa o
diagnóstico do driver. O payload little-endian é `uint64 time_us`, dois `uint8`
para EN solicitado/lido, três `uint16` para duties A/B/C (0–2047), dois `int32`
para Vd/Vq em mV, `uint64 previous_sample_time_us`, três `int32` para ângulo
anterior/atual em µrad e velocidade em µrad/s, e `uint8 sample_valid`. As flags
aceitam 0/1. O instante coincide com o tipo 7; uma falha conserva os registros
antes da desabilitação; o PWM lido é o registro LEDC, não uma medição no motor.

**Pulsos da indutância (tipo 11).** `WireInductanceDiagnostic` informa eixo,
estado (`InductanceStatus`), tentativas/96, lotes aceitos/4, espera programada,
tempo entre a confirmação do PWM e a conclusão do frame do ADC contínuo da fase
usada (o carimbo do frame; erro de até um período de amostragem, 50 us), corrente
de base, variação de corrente e `R·ΔI/V`, em milionésimos. Valores de corrente
são assinados em µA e os tempos em µs. O contexto permanece na falha. Entre lotes,
mostra o último pulso; no fechamento de cada lote, mostra suas médias. A seção
**Motor e operação** mostra o motivo concreto: resposta fraca, corrente
estabilizada, aquisição fora do prazo, PWM sem confirmação, ruído excessivo ou
resultado fora da faixa. Não cria leituras adicionais fora do próprio ensaio; a
corrente acima do limite continua sendo falha imediata.

**ADC e offsets da corrente (tipo 10).** `WireCurrentSenseDiagnostic` informa as
tensões calibradas lidas no ADC1 e os offsets medidos com EN baixo. `-1 mV`
indica valor ainda indisponível. A validade informa se a leitura de ambos os
canais foi concluída. Não cria outra aquisição: usa o contexto já registrado por
`MotorDriver`, inclusive na falha. A seção **Motor e operação** mostra esse
diagnóstico a 20 Hz. Na falha de alinhamento, as correntes do tipo 7 são médias da
janela; as tensões do tipo 10 pertencem à última tentativa de leitura e não
representam as médias dessa janela.

**Reset e memória do ESP32.** `WireSystemDiagnostic` (tipo 9) informa o tempo
desde o boot, o motivo do último reset do ESP-IDF, os códigos brutos de reset das
duas CPUs, heap livre/mínimo e menor folga de stack das tasks de controle,
aquisição e serial, em bytes. Também publica a duração do corpo da task de
controle e a do `MotorDriver::update` (FOC) em microssegundos, com o maior valor
desde o relatório anterior. Comparar esse máximo com o período do tick mostra a
margem para aumentar a taxa; no relatório seguinte o máximo recomeça em zero. Ao
aplicar ajustes, a janela do máximo é reiniciada e as duas primeiras medições são
ignoradas: a primeira leitura do ADC contínuo pode esperar até 2 ms pelo primeiro
frame, o que não é trabalho do tick e não deve aparecer como máximo. A aba
**Diagnóstico** mostra esses valores e os descartes da apresentação. O motivo
permanece disponível após reconectar e não é apagado por Parar motor.

No enum do ESP-IDF, 1 indica energização, 4 panic, 5 watchdog de interrupção, 6
watchdog de task e 9 brownout. Os códigos da ROM são outro enum e aparecem
separadamente. O firmware configura o watchdog de tarefa com `trigger_panic`
(5 s) e inscreve as três tasks; o watchdog de interrupção não é alterado. Um
reset durante ensaio, principalmente com motivo 6 (watchdog de task), deve ser
investigado pelo backtrace do arquivo bruto.

A aba **Diagnóstico** informa o motivo do último reset, heap livre/mínimo e
menor folga das stacks. Para preservar também panic e backtrace:

```sh
python3 -m pendulum_bench --port /dev/ttyUSB0 --raw-log serial-reset.bin
```

O arquivo é binário e inclui os quadros válidos e os textos recebidos. Use o ELF
do mesmo build ao decodificar endereços. A confirmação do comando de ensaio indica
somente que ele começou; um reset antes da conclusão não é sucesso.

**Rajada de alta taxa para espectros.** O comando `BURST` grava 2 s de amostras a
2 kHz (um quadro por tick do FOC) com corrente de quadratura, velocidade bruta da
roda e torque alvo. É a forma de medir o ripple do acionamento entre 10 Hz e
1 kHz — a telemetria normal a 20 Hz não alcança as réplicas de 200/400/600 Hz do
controle. No Devcontainer:

```sh
python3 -m scripts.benchmark_control capture --port /dev/ttyUSB0 \
    --scenario spin --duration 2 --burst --output .cache/bench_control/burst
```

O script desativa o envio de ângulos durante a janela e restaura ao terminar.
Prenda a haste antes de girar a roda. Analise o `burst.csv` com
`.cache/motor/analyze_burst.py`: a rampa do alvo de corrente deve reduzir as
réplicas de 200/400/600 Hz (meta de 12/18/22 dB nas bandas 150–250/350–450/
550–650 Hz) sem alterar a banda 0–100 Hz. Nenhum ajuste é gravado na NVS.

### Protocolo serial

O esquema está em [`proto/telemetry.bitproto`](../proto/telemetry.bitproto). O
compilador bitproto 1.3.2 é instalado pelo Dockerfile através de `.[dev]`. Os
bindings C gerados ficam em `src/telemetry/generated/`; o CMake os regenera ao
configurar o build. Para gerar manualmente:

```sh
python3 scripts/generate_protocol.py
```

O C é gerado com `-O --endian=little`, sem biblioteca de runtime. O Python é
gerado pelo mesmo esquema em `pendulum_bench/telemetry_bp.py` e depende do
runtime `bitprotolib` (declarado em `pyproject.toml`); `EncoderTelemetry` e
`BurstTelemetry` usam esse codec, e as demais mensagens continuam com `struct`.
Os campos continuam alinhados em bytes e os `uint24` preservam a ordem
little-endian. Os testes executam os codecs C e Python nos dois sentidos, com
vetores de zeros, extremos, sinais e larguras de 24 bits, e comparam os bytes com
a referência anterior. O módulo é gerado de forma determinística (duas gerações
produzem os mesmos hashes) e entra no pacote instalável.

O transporte é `0x00 | COBS(PB, versão, tipo, payload bitproto, CRC16) | 0x00`. A
versão é **10**. Firmware e bancada precisam ser atualizados juntos; quadros de
versões anteriores são rejeitados. O CRC16-CCITT usa polinômio `0x1021`, valor
inicial `0xffff`, sem reflexão, e cobre o cabeçalho e o payload; seus bytes são
little-endian. COBS divide sequências de 254 bytes não nulos em blocos. Os buffers
são de 384 bytes e aceitam os ajustes completos do registro atual (260 bytes). O
delimitador zero recupera o próximo quadro após ruído ou dados truncados. Buffers
têm tamanho limitado; frames inválidos nunca executam comandos.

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
| 14 | `BurstTelemetry` (rajada) | 18 B | 26 B |

`BURST=14` liga uma janela de 2 s com uma amostra a cada 500 us (2 kHz),
independente do tick do FOC: sequência, instante truncado em 32 bits, corrente
de quadratura em mA (16 bits), velocidade bruta do encoder do motor em mrad/s e
torque comandado em µN·m (ambos em 32 bits, porque os tetos da bancada não cabem
em 16). O prazo é absoluto na grade de 500 us: em atraso o firmware publica no
máximo uma amostra real por passagem e avança o prazo, e os períodos vencidos
entram na sequência, então a lacuna aparece na sequência e no timestamp. O envio
para a fila nunca espera; descartes por fila cheia também viram lacuna. A rajada
tem prioridade sobre os diagnósticos periódicos e não muda o acionamento; ao
terminar, o envio normal continua. Serve para espectros de 10 Hz a 1 kHz do
acionamento (ruído/ripple), não para a operação normal. A análise da bancada usa
apenas um trecho contínuo de pelo menos 0,25 s, sem concatenar trechos separados
por lacuna ou descontinuidade de timestamp. Use
`python3 -m scripts.benchmark_control capture --burst`, que desativa a telemetria
de ângulos durante a janela e grava `burst.csv`.

A 921600 baud, um quadro de ângulos leva cerca de 1,17 ms em 8N1. Com envio a cada
5 ms, ocupa 23,4% da capacidade do enlace; ajustes e os dois diagnósticos por
segundo acrescentam 302 B/s. Estado do controle e identificação a 20 Hz
acrescentam 2100 B/s; o diagnóstico do driver acrescenta 1120 B/s a 20 Hz, e
EN/PWM/ângulos acrescentam 1080 B/s a 20 Hz. O diagnóstico do ESP32 acrescenta
40 B/s a 1 Hz. ADC/offsets de corrente acrescentam 520 B/s a 20 Hz; o contexto da
indutância acrescenta 780 B/s, também a 20 Hz. O heartbeat usa o sentido
PC → ESP32: 14 bytes a cada 50 ms, ou 280 B/s (antes, 4900 B/s). A redução dos
quadros de ângulos economiza outros 2000 B/s a 200 Hz. Isso não mede a latência
USB, do sistema operacional ou do desenho da GUI. `MotionTelemetry` acrescenta
1240 B/s a 20 Hz. A rajada de `BurstTelemetry`, quando solicitada, envia uma
amostra a cada 500 us (2 kHz) em prazo absoluto, independente do tick do FOC:
52 kB/s, cerca de 56% do enlace, durante 2 s nos dois perfis (§2.53-A).
Desative o envio de ângulos antes; o `capture --burst` do benchmark faz isso e
restaura o valor ao terminar.

**Comandos.** `GET` lê o conjunto ativo. `SET` recebe o conjunto completo. `SAVE`
persiste o conjunto ativo, sem parâmetros extras. `BenchCommand` contém somente o
identificador de 32 bits e a ação de um byte. `SET` usa `BenchSettingsCommand`,
com esse prefixo seguido dos ajustes completos. `MOTOR=13` usa
`BenchMotorCommand`, com o prefixo e as referências manuais. O parser exige o
tamanho exato de cada ação: rejeita `SET` sem ajustes e ações simples com bytes
extras. As ações são `GET=0`, `SET=1`, `SAVE=2`, `STATUS=3` (somente resposta),
`ENABLE=4`, `DISABLE=5`, `CALIBRATE=6`, `HEARTBEAT=7`, `MEASURE_RL=8`,
`MEASURE_KV=9`, `TEST_DRIVE=10`, `ARM=11`, `SPIN=12` e `BURST=14`.

`BURST` inicia 2 s de rajada de alta taxa sem alterar acionamento ou ajustes; a
resposta confirma apenas o início. `ARM` liga a ponte com alvo de corrente zero,
sem ativar o controle, e exige alinhamento válido; a confirmação não indica
movimento. `SPIN` gira o rotor em malha aberta para a calibração do encoder do
motor (etapa 15, conclusão 16) e desliga ao completar 1,25 volta. `DISABLE`
desarma, interrompe ensaios e inibe a captura autônoma até reiniciar a placa.
`CALIBRATE`, `MEASURE_RL` e `MEASURE_KV` confirmam o
início do ensaio; o resultado chega em `WireMotorIdentification`. `TEST_DRIVE`
inicia o teste manual de 3 s sem encoder (etapa 13, conclusão 14); ele não produz
parâmetros nem alinhamento, e a confirmação serial indica apenas que o teste
começou. `HEARTBEAT` não recebe resposta.

`AcquisitionSettings` contém o modo em um byte e os demais campos como um vetor de
48 inteiros assinados de 32 bits, seguido por duas tabelas de 31 correções ADC em
mV, uma por encoder. Cada correção usa um inteiro assinado de 8 bits. Os extremos
têm correção zero; a tabela inicial inteira é zero. Os valores 43–44 são
`motor_rate_cutoff_hz` e `pendulum_rate_cutoff_hz` (1–1000 Hz). Os quatro
seguintes configuram o equilíbrio adaptativo: habilitação, tempo em ms,
deslocamento máximo (reservado; o limite efetivo é `pendulum_limit_mdeg`) e
velocidade máxima em mdeg/s. O boot lê esses valores
do registro `settings` e não grava flash.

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
| `filter_order` | ordem | IIR: 1–3; FIR: 2–64, quando realizável | 1 |
| `motor_supply_mv` | mV, tensão informada da fonte MKS | 12000–24000 | 12000 |
| `pendulum_filter_cutoff_hz` | Hz | 1–1000 | 10 |

`motor_supply_mv` informa a fonte conectada à MKS (12–24 V), sem medi-la ou
regulá-la. Essa faixa não confirma a tensão admissível do motor. `MotorDriver`
usa o valor para converter tensão em PWM. A calibração dos sensores em 3,3 V e os
cortes não são recalculados ao mudar esse campo. Os extremos de cada sensor também
precisam satisfazer `min_mv < max_mv`. No modo analógico, cada corte deve ser
menor que `500000 / period_us` Hz usando o período do respectivo sensor. Um corte
de motor a 80 Hz, por exemplo, é válido com motor a 200 Hz e haste a 100 Hz quando
a haste usa seu próprio corte de 10 Hz. FIR precisa atingir meia potência em cada
corte com a ordem comum escolhida. O zero e o sentido valem nos dois modos;
extremos, sobreamostragem e filtro atuam no caminho analógico. Nesse caminho, o
driver confere REDUCED em `CONF_L` nos dois encoders antes de ler, mas repete a
conferência no máximo a cada 100 ms, e não escreve a OTP do AS5600. Atrasos em
relação ao período solicitado aparecem nos contadores de períodos perdidos.

`SettingsSnapshot` inclui o identificador, a ação e o status (`OK=0`, `BUSY=1`,
`INVALID=2`, `ERROR=3`), seguidos pelo conjunto ativo. `OK` confirma leitura,
aplicação ou salvamento, conforme a ação. `INVALID` rejeita valores fora das
faixas; `ERROR` informa falha na preparação dos recursos ou na gravação NVS.
`BUSY` rejeita outro pedido enquanto um `SET` está em andamento. `DISABLE` é
aceito mesmo durante outro pedido. `SAVE` desabilita antes de gravar na flash. A
ação `STATUS=3` anuncia o conjunto ativo a cada segundo, mesmo sem ângulos.
Anúncios e confirmações não entram no CSV de medições. O parser verifica versão,
tipo, tamanho e CRC antes de decodificar; o firmware valida os ajustes completos
antes de aplicá-los. O protocolo ASCII anterior foi substituído; atualizar apenas
a bancada não basta.

### Gêmeo digital

Na aba **Bancada**, escolha **Ao vivo**, **Reprodução** ou **Simulação**. O
desenho separa haste, pivô, roda, referência de equilíbrio, batentes físicos e
limite angular do LQR. A vista 2D desenha qualquer ângulo medido e ajusta a
geometria para que haste, roda, referência, batentes e limite caibam no desenho
mesmo fora do curso de ±90°, sem invadir os rótulos inferiores. A vista espelha o
eixo horizontal para coincidir com a montagem física: θ positivo desenha a haste,
a referência de equilíbrio, os batentes e o limite LQR para a esquerda; a altura
acima do pivô é preservada. Quando |θ| > 100° (fora do curso dos batentes, com
folga de 10°), o aviso mostra "fora do curso dos batentes" e pede para conferir o
apoio e o zero da haste. Os valores numéricos continuam na convenção do firmware.
A qualidade da amostra (válida, antiga, inválida, lacuna, reinício) aparece em
`qualidade:`. O torque estimado é `sensor_direction × Kt × Iq`, no mesmo sentido
do torque comandado: o sentido da montagem é inferido do par corrente alvo/torque
do quadro de controle. O torque entregue pela simulação aparece em
`τ_entregue:`. Sem modelo identificado, a vista mostra o ângulo medido.

O texto de status usa uma linha por grandeza no formato `PARÂMETRO: VALOR`, com
números de largura e precisão fixas (sinal + largura) e `—` para indisponível; é
reescrito no máximo a cada 0,25 s e o desenho continua acompanhando a telemetria a
~30 Hz. Sem mudança de conteúdo o texto não é reescrito e a altura do texto é
fixa (uma linha por grandeza), sem reflow.

A roda mostra sempre um ponteiro na posição relativa do encoder (zero do encoder)
e uma seta de rotação derivada de ω_roda relativa, na convenção espelhada: com
`direction +1`, ω>0 desenha anti-horário e ω<0 horário (invertido para
`direction −1`). O status escreve a rotação da vista espelhada em `rotação:`, a
partir de ω_roda rel. Sem modelo identificado, usa-se `direction +1` apenas para
desenhar a posição relativa e o status mostra `sentido: +1 (assumido)` e
`marcador: relativo (+1 assumido)`.

- **Ao vivo:** acompanha a aquisição. Perda de conexão e dados antigos são
  indicados no desenho. O aviso mostra o instante da amostra e a idade desde a
  aquisição, para não confundir "amostra de X s" com idade. A animação não
  interpola valores usados nas métricas.
- **Reprodução:** informe um CSV, JSON ou JSON.GZ e use **Abrir registro**. Em
  JSON com vários ensaios, selecione o trial; `−1` escolhe o primeiro com dados.
  É possível pausar, avançar uma amostra, mudar velocidade e posição no registro.
  CSV não contém ajustes nem torque comandado. JSON informa os campos ausentes;
  seus valores padrão não são tratados como parâmetros medidos. JSON com recuo do
  relógio é rejeitado, pois suas séries separadas não preservam uma ordem comum
  entre partidas. Selecione um trial sem reinício.
- **Simulação:** em **Modelo e limites da simulação**, carregue um modelo JSON
  identificado. Os limites elétricos vêm da sessão confirmada ou de um registro
  que contenha todos os parâmetros necessários. Informe ângulo, torque assumido e
  duração; **Calcular simulação** não envia comandos. O limite LQR é comparado no
  ângulo de aquisição (θ + equilíbrio), como a proteção do firmware, e aparece
  como parada distinta de batente; o torque entregue pelo envelope é mostrado na
  legenda; a integração é Euler com dt = período/10. Batentes medidos pelo
  **Centro pelos batentes** são usados quando o zero aplicado é o mesmo da
  medição; sem eles, os batentes opcionais são hipóteses do operador, com rótulo
  próprio. **Cancelar cálculo / abertura**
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

O modelo inclui gravidade, inércias, acoplamento haste/roda, atrito viscoso da roda
e envelope de tensão/corrente. Não identifica atrito do pivô ou de Coulomb, não
integra transitórios elétricos L/R nem representa elasticidade de impactos. Kt e
força contraeletromotriz continuam aproximações. `direction` converte os eixos dos
encoders; o amortecimento dissipa energia nos dois sentidos. Modelos legados com
sinal de amortecimento que injeta energia são rejeitados e exigem novo cálculo.
Nenhuma animação ou simulação comprova levantamento ou estabilização reais. As
equações compartilhadas estão em [`model.py`](../pendulum_bench/model.py).

O JSON do modelo aceita `direction`, `pendulum_inertia_kg_m2`,
`wheel_inertia_kg_m2`, `wheel_damping_nm_s` (ou `damping_nm_s`),
`gravity_torque_nm` (ou `A`/`B`) e `equilibrium_offset_deg`; o zero geométrico vem
de `geometric_zero_saved_mdeg`, `geometric_zero_mdeg` ou `pendulum_zero_mdeg`. As
chaves valem no topo ou dentro de `identification`. Sem equilíbrio informado,
assume-se 0 como hipótese (limitada a ±12°). Com o zero do modelo conhecido, a
comparação recusa registro com zero diferente.

### Bancada e interface

`pendulum_bench` mostra ângulos, ajusta a aquisição e registra ensaios em CSV.
Use o terminal do Devcontainer para compilar, gravar e abrir a bancada:

```sh
pio run -e esp32dev
pio run -e esp32dev -t upload
python3 -m pendulum_bench
python3 -m pendulum_bench --csv ensaio.csv
```

A bancada usa 921600 baud e protocolo binário bitproto. Firmware e bancada
precisam ser atualizados juntos; o monitor textual do PlatformIO não mostra os
quadros. O motor começa desabilitado; o acionamento fica na seção **Motor e
operação** e em **Equilíbrio LQR** da aba **Configuração e calibração**. O
Kconfig contém apenas hardware (`pio run -t menuconfig`); os ajustes de software
entram pela bancada. Feche outros monitores antes de acessar a serial. O CSV deve
ser novo: a bancada recusa sobrescrever um ensaio existente.

**Conexão e opções.** A busca USB é passiva e verifica até 4,5 s por porta.
Reconhece o firmware por telemetria ou anúncio de ajustes com CRC válido, mesmo
com sensores inválidos ou transmissão de ângulos desativada. Uma placa é conectada
automaticamente; com várias, selecione uma na janela. Sem placa, a busca se repete
após 4 s. A GUI abre enquanto a busca continua. Se a conexão cair, **Reconectar**
aparece na barra superior e retoma a sessão; sem porta disponível, a busca
continua. A mensagem da queda mostra a causa, sem o nome da exceção.

```sh
python3 -m pendulum_bench --list-ports
python3 -m pendulum_bench --port /dev/ttyUSB0
python3 -m pendulum_bench --window 20
python3 -m pendulum_bench --no-plot --csv ensaio.csv
python3 -m pendulum_bench --port /dev/ttyUSB0 --raw-log serial-reset.bin
```

`--list-ports` procura uma vez. `--port` escolhe uma porta e pula a descoberta.
`--window` define os segundos visíveis. `--no-plot` funciona sem display; se houver
várias placas, a escolha é feita no terminal. Abrir a serial pode causar reset
pelo circuito DTR/RTS. `--raw-log` preserva todos os bytes recebidos, incluindo
boot, panic e backtrace, antes de validar o protocolo; o arquivo deve ser novo.
Sem essa opção, textos fora do protocolo não são exibidos.

A conexão, o modo de leitura ativo e o estado de persistência dos ajustes aparecem
no cabeçalho, acima das três abas, em poucas linhas; o conjunto confirmado
completo fica no topo da aba 2. Cada linha da barra usa o espaço restante para a
dica do mesmo assunto. **Aplicar** vale nesta sessão e **Gravar ajustes na placa** aplica e
grava na NVS. Na lateral direita do cabeçalho ficam **Parar motor**, **Armar
motor** e **Ativar controle**, disponíveis também durante calibração ou cálculo
offline. Os dois botões rápidos repetem as ações e os motivos das seções **Motor e
operação** e **Equilíbrio LQR**; a linha ao lado explica a condição que falta. Eles
aparecem em todas as abas, inclusive na 1. O motor só pode ser armado com as
condições confirmadas; ativar o controle e enviar um comando manual continuam
sendo ações separadas.

| Aba | Controles |
| --- | --- |
| **Bancada** | Gêmeo digital, estado e idade das amostras, controles e gráficos dos encoders. |
| **Configuração e calibração** | Sensores e calibração, motor e operação, e equilíbrio LQR. |
| **Diagnóstico** | Etapas de leitura, registradores, erros dos sensores, idade das amostras, descartes da apresentação e contadores. |

Os botões **Armar motor**/**Ativar controle** e a ponte do agente usam a mesma
decisão (`session.control_block_reason()`) e o mesmo envio; cada um recebe o
`request_id` ou o motivo da recusa, e o ACK atrasado de outro pedido não confirma
a ação. `ARM` arma a ponte com torque zero (exige alinhamento); `ENABLE` ativa o
LQR e exige a haste dentro do limite; `DISABLE` tem prioridade, substitui o
pedido pendente e cancela as rotinas locais e a calibração do LQR.

Ao vivo, o gêmeo ocupa uma coluna de 320 px à esquerda e os gráficos ocupam o
restante. A partir de 1500 px, os dois gráficos ficam lado a lado, com mais
largura para o ângulo da haste. Em janelas menores, o gráfico da haste fica acima
do gráfico do motor e recebe mais altura. Reprodução e Simulação reservam
510 px para os campos do gêmeo. Quando falta largura para a segunda coluna,
os gráficos vão para baixo do gêmeo.

O resumo dos encoders, **Pausar**, **Seguir tempo**, **Janela (s)**,
**Limpar histórico**, os seletores de curvas e **Escala e zoom** ficam acima das
colunas. A faixa de controles quebra em linhas conforme a largura disponível.
**Parar motor**, **Armar motor** e **Ativar controle** ficam no cabeçalho global.

**Gráficos.** **Pausar** congela as curvas. A aquisição, o histórico e o CSV
continuam. Os seletores **Antes**, **Após** e **I2C** identificam as curvas por
cor e controlam a visibilidade das leituras de cada encoder. Ocultar uma curva não interrompe
aquisição, histórico ou CSV; ao reativá-la, o gráfico recupera o trecho guardado
na hora, sem esperar a próxima amostra. Durante a pausa, mantém os pontos
congelados até retomar e a curva recém-marcada mostra só o trecho até o instante
da pausa. O gráfico da haste mostra
o ângulo em radianos centrado em zero, sem saltos na passagem por 0/2π; um eixo
secundário à direita repete a escala em graus, convertida do eixo em radiano
(rad × 180/π). O gráfico do motor mostra a velocidade angular da roda em rad/s,
derivada dos ângulos do encoder.

Por padrão os dois gráficos usam auto-fit no eixo Y: o checkbox **Y automático**
começa marcado e o eixo acompanha só as curvas habilitadas do trecho visível, sem
margem. As opções de Y automático são independentes em **Escala e zoom**; zoom ou
arraste desativa o auto-fit apenas do gráfico usado e congela os limites atuais.
Com o auto-fit desligado, marcar uma curva ajusta o eixo uma vez para incluir as
leituras dela e continua no modo manual; a curva não fica escondida fora dos
limites antigos.
**Aplicar aos dois** aplica os limites numéricos aos dois eixos Y (rad na haste,
rad/s no motor) e desliga o ajuste automático; o item **Auto-Fit** do menu de
contexto do gráfico reflete a mesma opção. **Seguir tempo** acompanha os dados
novos. Roda do mouse e arraste exploram as curvas e desativam o acompanhamento.
**Restaurar** volta ao auto-fit dos dois gráficos, ao acompanhamento do tempo e ao
padrão −π..π dos campos de escala manual; **Limpar** apaga o histórico visual. O
histórico guarda até 60000 quadros e a janela aceita até 300 s. Desenho lento pode
perder pontos visuais; o CSV conserva os quadros recebidos e aceitos.

O gráfico usa o timestamp de cada encoder, ignora amostras repetidas e interrompe
a curva em falhas, trocas de modo ou passagem por ±π (para não ligar +π a −π). A
velocidade da roda usa a diferença angular mínima entre amostras, então a passagem
por 0/2π não gera salto. Reset e mudança confirmada dos ajustes começam outro
histórico visual; o CSV mantém os trechos. A idade das amostras é medida no ESP32
antes de transmitir, sem incluir o atraso da serial/computador.

**Ângulos, curvas e CSV.** `EncoderTelemetry` inclui sequência de transmissão,
sequência de aquisição, instante do quadro, modo, duas leituras e contadores de
períodos perdidos. Cada leitura inclui timestamp de 64 bits em us, ângulo após o
filtro, ângulo antes do filtro, erro `esp_err_t` de 32 bits e tensão em mV.
Inclui também a referência I2C: timestamp, ângulo e erro próprios, mais STATUS
magnético (`-1` se não lido). A GUI deriva os avisos de ML/MH desses bits, sem
transformar uma leitura recebida em erro de comunicação. Os seis ângulos usam
inteiros sem sinal de 24 bits em microrradianos (`1 unidade = 1e-6 rad`),
convertidos para radianos pelo PC. Uma volta cabe nessa faixa, mantendo a
resolução anterior, menor que um passo do AS5600. A validade de cada caminho é
derivada de `error == 0`, sem transmitir quatro flags redundantes. Os timestamps,
erros e contadores mantêm suas faixas. O CSV e a interface continuam recebendo os
mesmos campos e unidades. O CSV atual contém os quadros de ângulos; estado do
controle e identificação são apresentados na interface, sem colunas extras no
CSV.

A curva **Antes do filtro** vem depois da calibração ADC, sobreamostragem, zero e
sentido, antes do IIR/FIR. A curva **Após o filtro** usa a mesma leitura com o
passa-baixas aplicado. Azul mostra o resultado; laranja, a entrada. A curva verde
**I2C** mostra ANGLE sem filtro do firmware, com o mesmo zero e sentido. STATUS e
ANGLE são lidos juntos em uma transação de cinco bytes (0x0B..0x0F), após o ADC.
São leituras próximas, mas não simultâneas; cada caminho tem seu timestamp. No
modo analógico acima de 2 ms, a referência é atualizada a cada quatro amostras;
abaixo de 2 ms (1 kHz), `service_reference()` a lê a 10 Hz fora do passe. Nas
demais, `pendulum_i2c_*` e `motor_i2c_*` repetem a última leitura real com o
timestamp original, então a curva verde anda em patamares (e pode ficar até
100 ms atrás da azul em 1 kHz). No modo I2C as três curvas
coincidem e não há leitura extra. As curvas não representam ADC individual nem
RAW_ANGLE. As três entram no CSV; os campos `pendulum_i2c_*` e `motor_i2c_*`
conservam o resultado da referência. O aviso aparece junto do valor I2C, enquanto
a curva continua verde. Campo fora da faixa pode reduzir a qualidade da leitura; o
aviso não corrige distância ou alinhamento.

Uma falha na referência I2C interrompe só a curva verde; não invalida o ADC nem
reinicia seu filtro, e uma amostra analógica inválida também não apaga a última
referência válida. Ela é tentada de novo na próxima amostra da cadência. A
consulta usa o timeout I2C configurado e pode atrasar a aquisição se o barramento
travar; os contadores registram os períodos perdidos. O firmware gravado em 30/11
lê a referência fora do passe em 1 kHz e ajusta o eixo ao marcar uma curva.

A configuração de aquisição é independente do envio. Para comparar ruído amostra a
amostra com os períodos iniciais de 5/10 ms, use envio a cada 5 ms; um intervalo
maior omite amostras intermediárias. Ajustes já salvos na NVS, inclusive um
intervalo antigo de 40 ms, são preservados: mude **Intervalo de envio** em
**Configuração e calibração → Sensores e calibração → Ajustes avançados** e
aplique; salve se quiser mantê-lo no boot. Um salto da sequência de transmissão
indica prazo perdido, substituição na fila do ESP32 ou perda/corrupção serial.
Cada quadro tem CRC. Duplicações da haste durante a aquisição do motor são
removidas do gráfico pelo timestamp. Falhas geram lacunas nas curvas do caminho
afetado; não se desenha o zero de uma leitura inválida.

A cada segundo são enviados dois `EncoderStatus`, mesmo sem ângulos. Eles contêm
sensor, timestamp, modo, etapa, erro, CONF_L e STATUS. Etapas são `INIT`, `OK`,
`CONFIG_READ`, `CONFIG_WRITE`, `CONFIG_VERIFY`, `SETTLING`, `ADC`,
`STATUS_READ`, `MAGNET`, `ANGLE_READ`, `ADC_RANGE` e `ADC_SATURATED`, na ordem
numérica do esquema. Registradores não lidos valem `-1`. Como a conferência de
CONF é cacheada por 100 ms, as amostras entre conferências trazem CONF_L=-1 e o
Diagnóstico mostra "OUT não confirmado"; a última conferência vale até a próxima.
São cópias da aquisição: o envio não faz novas transações I2C e não grava esses
registradores no CSV.

A comunicação roda na task de prioridade 2; a aquisição permanece na de prioridade
10. A aquisição não formata nem transmite bytes. Há uma cópia em envio e uma fila
de um quadro, sem acumular telemetria antiga. O controle roda no outro núcleo e
recebe os comandos de reconfiguração antes da aquisição. `SET` e `SAVE`
desabilitam a ponte antes de reconfigurar sensores ou gravar na NVS.

**Aplicar e gravar pela bancada.** Ao conectar, a bancada lê o conjunto ativo da
placa. Editar campos não muda o firmware. **Aplicar alterações** envia o conjunto
completo e espera confirmação; uma falha na preparação mantém os ajustes
anteriores; sensor inválido não impede confirmar ajustes aplicados; o prazo é de
pelo menos 3 s, considerando I2C. **Gravar ajustes na placa** grava na NVS o conjunto do
formulário; se houver campos ainda não aplicados, a bancada envia o `SET`, espera
a confirmação e só então grava — a placa sempre persiste o conjunto aplicado.
**Recarregar da placa** substitui os campos pelo conjunto ativo e avisa quando
descarta alterações que não tinham sido aplicadas. Ao concluir **Identificar polos
e alinhar**, a bancada copia polos/Kt ao formulário e mantém o alinhamento ativo
na sessão; use **Gravar ajustes na placa** com o motor parado para persistir.
R/L, KV e teste sem encoder também não são gravados automaticamente. A seção **Parâmetros identificados** mostra quais valores medidos
ainda não estão nos ajustes aplicados. Aplicar e salvar ficam indisponíveis com o
motor armado, porque aplicar desarma e invalida o alinhamento. Sem registro salvo
válido, o firmware usa os valores iniciais. Erros de NVS são informados sem apagar
a flash. Desativar **Enviar leituras pela serial** interrompe apenas os quadros de
ângulo; aquisição, comandos e identificação continuam ativos.

**Inicialização e ambiente.** O upload que para em `Connecting` exige o gesto
manual BOOT/EN descrito em [3.2](#32-upload-fica-em-connecting--boot-en-manual). A
GUI não abrir com `BadValue / MIT-SHM / X_ShmPutImage` indica IPC incompatível:
aplique os mounts e `--ipc=host` com **Dev Containers: Rebuild Container**. As
dependências Python são instaladas pelo Dockerfile; mudanças em `pyproject.toml`
exigem rebuild. Fora do ambiente do VS Code, use
`$HOME/.platformio/penv/bin/python`. `--no-plot` permite registrar dados sem
display. Ctrl+C cancela a sessão, inclusive durante descoberta ou chamada nativa
da GUI; o processo principal supervisiona a janela em um processo filho e encerra
o processo gráfico. O fechamento da serial encerra o heartbeat, e o firmware
desarma os acionamentos comandados pela bancada no timeout. A verificação
inicial de X11 tem limite de 3 s. O CSV descarrega cada
quadro de ângulos validado e inclui os ângulos brutos, filtrados e as referências
I2C.

### Acesso local do agente

A GUI em execução pode ser lida e comandada por um agente local pela mesma
sessão serial, sem abrir a porta duas vezes. Ao iniciar
`python3 -m pendulum_bench`, ela anuncia
`Agente local: 127.0.0.1:<porta> (somente esta máquina)` (padrão 47600) e atende
pedidos JSON de uma linha em `127.0.0.1`. O servidor é local e sem autenticação;
qualquer processo da máquina pode enviar comandos — use `--no-agent` para
desligar ou `--agent-port` para trocar a porta. O servidor só processa pedidos na
thread da GUI e todos os comandos passam pelos mesmos guards dos botões.

**Rede e segurança.** O bind é validado no código: só loopback IPv4
(`127.0.0.1/8` ou `localhost`); `0.0.0.0`, endereços de LAN e públicos são
recusados com erro, e o servidor confere o endereço efetivo depois do bind. Logo
a API não é alcançável pela rede local nem pela web — só por processos da própria
máquina (o agente usa o CLI dentro do container). O devcontainer usa rede bridge
sem portas publicadas; se o VS Code encaminhar a porta, mantenha a visibilidade
privada. Acesso de outros dispositivos da LAN não é oferecido: exigiria opt-in
explícito com token e continuaria sem exposição à web.

| Método | Efeito |
| --- | --- |
| `ping` | Responde com porta e versão do protocolo. |
| `status` | Conexão, ajustes ativos/salvos, última amostra, estatísticas, controle, balance, diagnóstico, calibração e pedido pendente. |
| `samples {"count": N}` | Últimas N amostras do histórico (1–600), mais nova por último. |
| `settings` | Ajustes ativos confirmados pela placa. |
| `apply {"settings": {...}}` | Mescla sobre os ajustes ativos, valida e envia `SET`; devolve o `request_id`. |
| `save [{"settings": {...}}]` | Envia `SAVE`; com `settings`, aplica antes (`SET` + `SAVE`). |
| `arm` / `stop` / `enable` / `disable` | Armam a ponte, param (`DISABLE`), ativam ou desativam o controle, com os guards da GUI. |
| `lqr.start` / `lqr.cancel` | Iniciam/cancelam a calibração automática do LQR. |
| `center.start` / `center.finish` / `center.cancel` | Medição do centro pelos batentes. |

Pela linha de comando:

```sh
python3 -m pendulum_bench.agent status
python3 -m pendulum_bench.agent samples '{"count": 20}'
python3 -m pendulum_bench.agent apply '{"settings": {"current_limit_ma": 250}}'
python3 -m pendulum_bench.agent save
```

O CLI imprime o resultado em JSON e sai com código 1 em erro. Uma GUI antiga
rodando na porta 47600 faz a nova apenas avisar e continuar sem agente. Sem a
ponte (`--no-agent`), a GUI funciona normalmente.

### Testes e verificação

No Devcontainer em execução, na raiz do repositório:

```sh
xvfb-run -a python3 -m unittest discover -s tests -v
ruff check pendulum_bench tests scripts
python3 scripts/render_architecture.py --check
xvfb-run -a -s "-screen 0 1920x1080x24" python3 -m scripts.verify_bench_workflows --output-dir docs/measurements/<pasta>
python3 -m scripts.benchmark_bench --frames 20000 --curve-points 20000 --iterations 3 --json docs/measurements/<pasta>/benchmark_after.json
xvfb-run -a python3 -m scripts.benchmark_bench_gui --duration 5 --rate 200 --iterations 3 --json docs/measurements/<pasta>/gui_reception.json --capture-dir docs/measurements/<pasta>
```

A suíte `tests/` cobre protocolo, descoberta serial, sessão e reconexão, stream,
GUI em Xvfb, gêmeo (modelo, recording, twin e painel), plot_data, settings_view,
benchmark, filtros, calibração, reserva de GPIO0, modelo físico, LQR,
identificação/calibração automática, persistência de NVS, a ponte local do
agente (protocolo, servidor, cliente e integração com a GUI), os codecs C e
Python e o agendamento da rajada. `tests/test_bench_link.py` compila e liga
`src/telemetry/bench_link.cpp` com UART, filas e NVS simuladas, exercitando o
mesmo código que o ESP32 executa. Os cenários de captura autônoma, rajada e
leitura dos registros de inicialização vinculam `ControlLoop`, `BurstCapture`
e `FirmwareStorage`, respectivamente. O cenário de adiamento da gravação
do equilíbrio exercita o bloco de `ControlLoop::step()` com fila e ponte
simuladas.
`verify_bench_workflows` percorre conectar, verificar condições, operar, analisar e
os três modos do gêmeo com placa sintética, gravando capturas e `workflows.json`
na pasta indicada. O roteiro usa uma placa sintética. A captura exige tela Xvfb
de pelo menos 1920x1080. O modo Ao vivo é verificado com os painéis recolhidos
em 1920x1080, 1366x768, 1366x700, 1280x800 e 900x650.

Firmware e código nativo continuam validados à parte:

```sh
pio run -e esp32dev
pio check -e esp32dev
python3 tests/test_gpio_reservation.py -v
python3 scripts/count_hotspots.py
```

O `count_hotspots.py` usa o `firmware.elf` e a ROM do ESP32 para rankear o custo
estático das funções quentes (instruções + chamadas de soft-float); o resultado
fica em `.cache/timing/hotspots/`. Os testes exercitam aquisição, FOC,
alinhamento, identificação, estimador, LQR, persistência, cancelamento, codecs
C/Python e interface. As plantas simuladas incluem quantização, ruído, atrasos e
saturação. Aquecimento, interferência elétrica e estabilidade física exigem os
ensaios registrados na seção 5. R/L e KV analógicos continuam sem validação física
registrada.

Serviços do firmware usam respostas simuladas do SDK. Campo magnético, calibração
ADC, latência e períodos efetivos exigem ensaio com a placa e os sensores.

Referências: [datasheet AS5600](https://files.seeedstudio.com/wiki/Grove-12-bit-Magnetic-Rotary-Position-Sensor-AS5600/res/Magnetic%20Rotary%20Position%20Sensor%20AS5600%20Datasheet.pdf),
[ADC do ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/peripherals/adc_oneshot.html),
[pyserial](https://pyserial.readthedocs.io/en/latest/pyserial_api.html) e
[Dear PyGui](https://dearpygui.readthedocs.io/en/latest/documentation/plots.html).

## 5. Ensaios e evidências

Os registros ficam em `docs/measurements/` (pasta ignorada pelo git; ver
`.gitignore`). Cada JSON guarda ajustes, medições e limitações do ensaio.
Capturas acima de 5 MiB usam gzip; a descompressão recupera os bytes originais.
Para abrir uma captura comprimida:

```python
import gzip
import json

with gzip.open("captura.json.gz", "rt") as stream:
    capture = json.load(stream)
```

SHA-256 do conteúdo descomprimido:

| Captura | SHA-256 |
| --- | --- |
| [balance_adaptation_2026-11-03.json.gz](measurements/balance_adaptation_2026-11-03.json.gz) | `1e83f4d6d240deb4f3fe34b3842361565bc8d92af65257a4ec9c9b525225d014` |
| [balance_adaptation_2026-11-04.json.gz](measurements/balance_adaptation_2026-11-04.json.gz) | `b2ab87327a19e954dc09ce8ff4b7d1d2b7a245799f96e4364342ac701478558a` |
| [lqr_continuous_2026-11-03.json.gz](measurements/lqr_continuous_2026-11-03.json.gz) | `c3976ae3782d76c789168ebe7598ddd7fe682b21c45631bbc65b1e09ce931e6b` |

### Validação disponível

Índice do que cada registro prova. Resultados completos e contexto estão nas
seções 2 e 3; esta lista existe para localizar a evidência.

| Registro | Data | O que prova |
| --- | --- | --- |
| [lqr_model_2026-11-02.json](measurements/lqr_model_2026-11-02.json) | 02/11 | Modelo inicial identificado com duas quedas livres e pulsos de ±0,020 N·m; percurso manual de 176,50° e centro de 175,720° salvos. |
| [lqr_model_2026-11-03.json](measurements/lqr_model_2026-11-03.json) | 03/11 | Modelo atualizado que acompanha a validação aprovada de 25 s. |
| [lqr_after_motor_alignment_2026-11-03.json](measurements/lqr_after_motor_alignment_2026-11-03.json) | 03/11 | Alinhamento persistente após reset, `ARM` sem recalibrar, +0,977/−1,157 rad/s em I2C, centro dos batentes de 32,321°, `K = [−1,355708; −0,156108; −0,002126]`, 25 s com +0,416° ± 0,075° em 4.991 quadros, roda a 7,22 rad/s, torque 0,0662 N·m, corrente 0,638 A, sem saturação de tensão. |
| [motor_alignment_2026-11-03.json](measurements/motor_alignment_2026-11-03.json) | 03/11 | Registro antes/depois do reset com as confirmações de `ARM`, `SAVE` e as médias de velocidade. |
| [pendulum_center_2026-11-03.json](measurements/pendulum_center_2026-11-03.json) | 03/11 | Curso de 177,888°, ponto médio de 32,321° e percurso com I2C atravessando 360°→0° mesmo com ADC inválido. |
| [analog_release_detection_2026-11-03.json](measurements/analog_release_detection_2026-11-03.json) | 03/11 | Comparação da detecção de repouso: 44% das velocidades acima de 0,08 rad/s e espera de 0,24 s antes; repouso reconhecido em 2,25 s com a janela de posições. |
| [analog_filter_2026-11-03.json](measurements/analog_filter_2026-11-03.json) | 03/11 | 16 conversões ADC com períodos de 2/5 ms excedem a aquisição analógica; uma conversão elimina as perdas e separa as curvas. Ajuste só na sessão, sem gravar. |
| [analog_refinement_2026-11-03.json](measurements/analog_refinement_2026-11-03.json) | 03/11 | 36 setores de 1°, três nós ADC atualizados, erro RMS 0,249°→0,137°, zero em 32,321°, filtro IIR 1 a 40/30 Hz, cortes de velocidade 20/15 Hz, `K = [−0,960298; −0,113227; −0,001292]`, 25 s com a tabela de jitter da seção 2.3. |
| [encoder_continuous_mode_2026-11-03.json](measurements/encoder_continuous_mode_2026-11-03.json) | 03/11 | Após corrigir o modo de economia, o ângulo da roda renova em mediana de 5 ms durante o giro, em vez de saltos de ~100 ms. |
| [lqr_continuous_2026-11-03.json.gz](measurements/lqr_continuous_2026-11-03.json.gz) | 03/11 | Primeira amostra rejeitada (3063 mV acima de 3046,78 mV) e trecho bruto da parada após 17,55 s. |
| [lqr_continuous_verified_2026-11-03.json](measurements/lqr_continuous_verified_2026-11-03.json) | 03/11 | Operação contínua de 149,24 s, 29.680 quadros, 41,14 voltas da roda, nenhuma amostra inválida ou período perdido, ADC +0,059° ± 0,182°. |
| [lqr_nvs_2026-11-03.json](measurements/lqr_nvs_2026-11-03.json) | 03/11 | Gravação na NVS e leitura dos 45 campos após EN/RESET, iguais ao gravado. |
| [balance_adaptation_2026-11-03.json.gz](measurements/balance_adaptation_2026-11-03.json.gz) | 03/11 | Primeira rodada de compensação adaptativa, com a validação por janelas e o comportamento que motivou a correção dos picos isolados. |
| [balance_adaptation_2026-11-04.json.gz](measurements/balance_adaptation_2026-11-04.json.gz) | 04/11 | Compensação a 5 s, 0,1°/s e 2°; 548,9 s com 10.953 estados habilitados; giro unilateral removido; 180,8 s de referência média +0,120°; 267,8 s com roda +0,080 rad/s e RMS 1,590 rad/s; salvamento automático da referência. |
| [automatic_lift_feasibility_2026-11-04.json](measurements/automatic_lift_feasibility_2026-11-04.json) | 04/11 | Ajustes relidos, cálculos, hipóteses e limitações da partida automática; não houve ensaio de subida nem alteração de firmware/NVS. |
| [current_stop_lift_2026-11-04.json](measurements/current_stop_lift_2026-11-04.json) | 04/11 | Leitura do batente em ~67,5° da referência de equilíbrio e exigência estimada de 0,317 N·m; são cálculos, não aferição mecânica. |
| [manual_position_2026-11-08.json](measurements/manual_position_2026-11-08.json) | 08/11 | Reajuste dos ganhos do controle manual de posição (0,02/0,002/8), com sobressinal, retenção, degraus e velocidades medidas. |
| [pendulum_center_2026-11-14.json](measurements/pendulum_center_2026-11-14.json) | 14/11 | Novo zero do centro dos batentes: com o zero antigo os apoios liam 54,040°/243,708° (I2C); captura de 150 s (25.336 amostras, modo analógico, referência I2C válida), curso de 170,33° (170,39° no ADC), centro −31,489°, zero de 357000 mdeg aplicado por `SET` (pedido 2) e gravado por `SAVE` (pedido 3), ambos `OK`; pose no apoio 84,55°/85,09°. Persistência após reboot não verificada. |
| [highrate_2026-11-17.json](measurements/highrate_2026-11-17.json) | 17/11 | Firmware final (sha256 `d4f8e1f932ac…`) com timer de disparo único, referência I2C desligada em 1 ms e conferência de CONF fora do passe: aquisição de 1 ms (1 kHz) com oversampling 1 e 2 validada por 90 s por taxa, LQR de 2 e 4 kHz sem falhas e telemetria de 2 e 10 ms. Conjunto final por `SET` e depois gravado com `SAVE` (`OK`); antes do `SAVE` houve uma falha 4 isolada, sem reprodução em 180 s. |

**Validação de 30/11/2026 — firmware `fix-i2c-reference-plot` gravado.**
A consulta à GUI em execução confirmou o sintoma: `read_mode=ANALOG`, aquisição
1/1 ms, I2C a 400 kHz, telemetria de 10 ms e `pendulum_i2c_time_us =
motor_i2c_time_us = 0` (erro 0x103) em 40 amostras seguidas. No devcontainer,
`PLATFORMIO_BUILD_FLAGS="-D CONTROL_TICK_US=100" pio run -e esp32dev` concluiu
com flash de 308.711 bytes (29,4%) e RAM de 5,4%; o `firmware.bin` tem 309.120
bytes e sha256 `9da72cbb…` (tick de 10 kHz). `pio check -e esp32dev` PASSED
(clangtidy e cppcheck; restaram os 3 MEDIUM antigos de `src/motor`) e a suíte sob
`xvfb-run` passou com **534 testes OK**; o link relativo `docs/measurements`
fornece as capturas ignoradas pelo git.

A gravação em 30/11 usou o `firmware.bin` de 10 kHz e o upload padrão. A
primeira tentativa parou em 83% do app ("The chip stopped responding") e deixou a
placa sem aplicação completa; o procedimento documentado em 3.2 — segurar BOOT,
apertar e soltar EN, soltar BOOT — restaurou o modo de gravação, e a segunda
tentativa gravou os 309.120 bytes com hash verificado. Como o auto-reset não está
ligado a EN nesta bancada, foi preciso apertar EN para sair do bootloader.

Depois do EN, a leitura serial direta a 921600 viu **410 quadros em 4 s, todos
com referência I2C válida**, e os timestamps de referência da haste avançaram
em passos de **100,0 ms** (42 valores distintos). A GUI aberta a partir da
worktree conectou em `/dev/ttyUSB0`: **600/600** amostras com I2C válido, idade
máxima **0,262 ms**, `missed_periods` de aquisição **2 → 2** (sem crescimento) e
`fault = 0`. O controle estava habilitado pelo operador durante a revisão; o
agente não enviou comandos de acionamento. Nenhum `SAVE` foi feito e a NVS
permaneceu com o conjunto de 1/1 ms.

**Registro textual de 21/10/2026 — primeiro controle manual verificado.** Não há
JSON dessa data em `docs/measurements/`; o registro é o texto da época. Firmware
gravado com verificação dos dados, haste presa e roda livre, aquisição analógica a
5 ms e corte de 5 Hz. Limites de 0,010 N·m, 2 A e 2 V, fonte de 14 V e R de
11,278 Ω. Ganhos manuais: `Kp` de velocidade 0,005, `Ki` 0,01 e `Kp` de posição 2.

| Comando | Resultado medido |
| --- | --- |
| Posição +0,500 rad por 6 s | Final +0,523 rad; últimos 2 s entre +0,516 e +0,532 rad |
| Posição −0,500 rad por 6 s | Final −0,504 rad; últimos 2 s entre −0,514 e −0,479 rad |
| Posição +2,866 rad por 8 s | Final +2,879 rad; últimos 2 s entre +2,878 e +2,904 rad |
| Velocidade +1 rad/s por 5 s | Média +0,961 rad/s |
| Velocidade −1 rad/s por 5 s | Média −1,009 rad/s |
| Velocidade +3 rad/s por 5 s | Média +3,009 rad/s |
| Torque +0,005 N·m por 2 s | Deslocamento +19,918 rad; Iq final −46 mA para alvo −41 mA |

As médias de velocidade usam o deslocamento e o tempo nos dois segundos finais. A
leitura instantânea variava: no ensaio de +1 rad/s ficou entre 0,221 e
1,685 rad/s nessa janela. A posição mantinha pequena variação residual; esses
resultados não equivalem a controle de precisão nem a torque aferido. Os sete
ensaios receberam 659 quadros de ângulos, todos válidos, sem reinício ou falha do
driver; o contador da aquisição do motor avançou em alguns ensaios e não houve
atraso registrado no ciclo do controlador. O diagnóstico do LQR indicou falhas de
posição/tempo da haste, com LQR desabilitado, sem interromper o modo manual. Ao
terminar cada ensaio, EN estava baixo e os três duties zerados; nenhum `SAVE` foi
enviado.

**Registro textual de 08/11/2026 — reajuste do controle manual.** Também sem JSON
próprio para a configuração; o resultado está em
[manual_position_2026-11-08.json](measurements/manual_position_2026-11-08.json).
Ganhos reajustados na bancada com haste presa e roda livre, aquisição analógica a
5 ms, filtro IIR de ordem 3 com cortes de 40/30 Hz, corte de velocidade do motor
em 20 Hz, fonte de 14 V, limite FOC de 6,928 V, corrente de 2 A, Kt de
0,125737 N·m/A, R de 11,278 Ω e 7 pares de polos. Ganhos manuais: `Kp` de
velocidade 0,02 N·m/(rad/s), `Ki` 0,002 N·m/rad e `Kp` de posição 8 s⁻¹. O teto
de torque foi 0,075 N·m e o limite local de velocidade, 10 rad/s.

| Comando | Resultado medido |
| --- | --- |
| Posição +0,950 rad, retenção de 25 s | Sobressinal 0,017 rad; erro médio +0,001 rad nos últimos 15 s |
| Posição +0,950 rad, retenção de 60 s | Erro entre −0,021 e +0,018 rad; pico a pico 0,039 rad; 1 excursão acima de 0,02 rad |
| Degraus +0,5/−0,3/+0,6/−0,4 rad, 10 s cada | Sobressinal 0,017–0,025 rad; erro final entre −0,008 e +0,013 rad |
| Velocidade +1 rad/s por 6 s | Média +0,959 rad/s |
| Velocidade +3 rad/s por 6 s | Média +2,957 rad/s |

Ainda restam escorregamentos ocasionais de até 0,02 rad quando um pico de ruído
vence o atrito estático; não é um servo de posição de precisão. O modo velocidade
continua acompanhando a referência. Os ganhos manuais são temporários e não entram
no `SAVE`; os valores iniciais do formulário e do firmware acompanham este
ensaio.

**Resultado de bancada de 19/10/2026.** Identificação de polos com sete pares em
ADC e I2C (127 quadros, nenhum inválido, nenhum período perdido, picos de 0,317 e
0,291 A), R/L em I2C repetido três vezes (média 11,278 Ω / 1,739 mH / 1,162 mH) e
KV de 142,222 rpm/Vq com Kt de 0,100715 N·m/A. Detalhes e limitações na seção 2.2.

### Validação de 04/12/2026 — firmware novo na placa

- **Backup e recuperação.** Dump completo de 2 MiB em
  .cache/hw-test/2026-12-04-pre-flash/ (sha256
  f98765dd23bcbedd2fc947f6dfec924635be392a46d977666826de4ff4f12d84), com NVS,
  app antigo e MANIFEST.md. O dump foi lido antes da gravação equivocada do
  ssl_firmware e restaurou o firmware do pêndulo.
- **Calibração.** NVS migrada a partir de settings_v11, motor_align_v1 e
  balance_adc_v1; calibração decodificada em
  .cache/hw-test/migrated/calibration_backup.json e CALIBRACAO.md. GET após a
  migração em .cache/hw-test/pos-nvs/; SAVE e EN/RESET em
  .cache/hw-test/pos-save/ mostraram calibrated = 1 e os 65 campos iguais.
- **Rajada.** Captura bruta do perfil de 100 us em .cache/hw-test/raw-capture-idle/:
  4.000 quadros em 1,9995 s, 0 lacunas, intervalo médio 500,0 us e espectro em
  um trecho. O perfil de 500 us também produziu 4.000 quadros em 2 s, 0
  lacunas, mas com timestamps alternando 429/571 us. A sessão Python perdeu
  4,2–5,5% dos quadros (.cache/hw-test/burst-500us-idle/ e burst-500us-bigread/).
- **LQR.** Ensaio de 2 s com o alinhamento e SAVE: haste em 1,4–2,7°, torque até
  55 mN·m, roda até 62 rad/s, sem falha. O ensaio de 60 s com a guarda 1,5x caiu
  em 2,56 s com falha 4 (.cache/hw-test/lqr-100us-60s/lqr-oldguard.json); a
  guarda foi para 2x e o app foi recompilado (sha256 d75ce5c2...). O ensaio de
  60 s com a guarda 2x não iniciou porque a haste permaneceu em 87,7°.
- **Estado final.** App de 100 us guarda 2x gravado, NVS migrada e alinhamento
  salvos, motor desarmado e fault 0. O app de 500 us está salvo em
  .cache/hw-test/profiles/500us/firmware.bin.

- **Correção da captura e da cadência (04/12/2026, §2.55).** A captura bruta
  exclusiva do passo burst recebeu 4.000 quadros em 2 s, 0 lacunas e 2.000,0 Hz
  com a telemetria ligada; a sessão em tempo real não foi alterada e a GUI não
  usa o burst. _burst_rate passou a usar a média dos intervalos; o caso bimodal
  429/571 us mede 2.000 Hz sem aviso. A saída do caminho completo está em
  .cache/hw-test/capture-burst-path.log. Testes: test_bench_control_session
  20 OK, test_session 61 OK em conjunto, ruff limpo e suíte completa 531 testes
  OK.

- **Curvas da GUI (04/12/2026, §2.56).** A curva Após do motor passou a usar
  ControlStatus.wheel_speed_urad_s e a curva bruta ficou opt-in; a velocidade
  exibida é a que fecha a malha. test_gui 119 OK, test_plot_data 11 OK, suíte
  completa 532 testes OK e verify_bench_workflows passed nas cinco resoluções,
  sem rolagem ou estouro; capturas em .cache/hw-test/gui-oscillation/.

### Ensaios por pasta

As pastas de 06–08/11 guardam capturas e `workflows.json` do roteiro sintético
(sem serial física nem firmware):

| Pasta | O que prova |
| --- | --- |
| [bench_refactor_2026-11-06/](measurements/bench_refactor_2026-11-06/README.md) | Refatoração da arquitetura e da UI/UX: benchmarks antes/depois (recepção 8.146→17.821 quadros/s sem CSV e 4.599→9.274 com CSV; curvas combinadas 78,4→46,7 ms; duas curvas 45,8→15,8 ms), capturas dos três modos do gêmeo e da comparação em malha aberta, desconexão, rolagem das abas. |
| [bench_ui_twin_2026-11-08/](measurements/bench_ui_twin_2026-11-08/README.md) | OUT REDUCED nos dois encoders, três abas, layout responsivo em quatro tamanhos sem rolagem horizontal, gêmeo espelhado com ponteiro/seta, barra rápida e alturas fixas, textos sem overflow. |
| [bench_layout_2026-11-08/](measurements/bench_layout_2026-11-08/README.md) | Compactação do cabeçalho e da aba 1: cabeçalho de 258→104 px, rolagem (0,0) em 1920x1080, 1366x768, 1366x700 e 1280x800, 0,281 em 900x650, correções de aviso longo, **Escala e zoom** e dial. |

### Registros de 15/11/2026

Não há JSON em `docs/measurements/` para esta data; as evidências estão no cache
da sessão (não copiadas para o repositório):

| Artefato | O que prova |
| --- | --- |
| `GET` de 15/11 | `pendulum_zero_mdeg = 357000` depois de reenergizar: a NVS de 14/11 persistiu. |
| `.cache/lead/validated_set.json` | `SET` do conjunto analógico validado (5/5 ms, IIR 1 40/30, velocidades 20/15) e janela de 60 s: 10.454 amostras, 0 inválidas, 0 períodos perdidos, falha 0. |
| `.cache/lead/closed_loop_test.json` | Malha fechada manual: `ARM`/`ENABLE` confirmados, torque saturado em +0,075 N·m, roda a 83,18 rad/s, falha de driver 7 em 8,9 s; sem estabilização. |
| `.cache/lead/lqr_calibration_run.log` | Calibração automática iniciada e barrada pela guarda de apoio (haste a ~70°, fora de 80–100°); encerrada por prazo sem excitar a roda. |
| `.cache/lead/restore_gains.json` | Ganhos zerados pelo `SET` de configuração da rotina e restaurados por `SET` (-960298/-113227/-1292) com `OK`. |
| Suíte de 15/11 | 515 testes OK (calibração do centro pela vertical pela pose mantida, com barra de progresso; visual de alternância das rotinas; guarda do diagnóstico do acionamento; atualização em lotes; guarda de taxa efetiva); ruff OK; `pio run` SUCCESS; `pio check` PASSED; PlantUML válido. |
| Aquisição de 15/11 (segunda parte) | Captura direta da placa com o conjunto 5/5 ms reaplicado por `SET`: taxa efetiva 190 Hz, 0 amostras inválidas, falha 0; com o conjunto da NVS (2 ms, IIR ordem 3) a taxa caía para ~50 Hz (medição em `.cache/lead/apply_validated2.py`, não copiada para o repositório). |
| Calibração do centro pela vertical | Fluxo da GUI coberto por `tests/test_lqr.py` (pose parada vira zero, encoder invertido, pose grande, lotes de atualização, timeout com a haste oscilando, guarda de taxa, motor armado e driver em falha). A captura da bancada de 15/11 mostrou que a queda livre era freada (67° em 0,82 s, ~1,3 rad/s no fim) e sem modelo de gravidade; por isso a rotina usa a pose mantida vertical. Validação física pendente: a GUI aberta precisa ser reaberta para carregar as mudanças. |
| Ponte do agente | smoke test real: GUI + `/dev/ttyUSB0`, `ping`/`status`/`samples` via CLI na porta 47610. |
| Restrição de rede | na GUI real, `ss -ltn` mostrou o socket só em `127.0.0.1:47611`; `ping` por loopback OK e conexão pelo IP do container (`172.17.0.2`) recusada; testes unitários rejeitam `0.0.0.0`, IPs de LAN/públicos e conferem o bind. |

### Registros de 17/11/2026

As capturas brutas ficam no cache da sessão (não copiadas para o repositório);
o resumo está em
[highrate_2026-11-17.json](measurements/highrate_2026-11-17.json).

| Artefato | O que prova |
| --- | --- |
| Build de 17/11 (`-D CONTROL_TICK_US=100`) | `pio run` SUCCESS; binário de 307.136 bytes, sha256 `d4f8e1f932ac…`, gravado em 0x10000. ELF com `movi a12,100` antes de `esp_timer_start_periodic`, `esp_timer_start_once` na aquisição e `AS5600_driver::service_config`. |
| `.cache/bench_control/altas_taxas_2026-11-17/long_interval_probe.json` | Firmware anterior a 2 ms analógico: 4 e 3 intervalos acima de 3 ms em 60 s (motor/haste); maiores 3919/3136 us. |
| `.cache/bench_control/altas_taxas_2026-11-17/i2c_vs_analog_2ms.json` | Com o firmware anterior: modo I2C a 2 ms sem violações (0 em 45 s); analógico com 88/80 violações em 45 s. |
| `.cache/bench_control/altas_taxas_2026-11-17/final_validation.json` | Firmware com margem: 120 s com LQR 500 Hz + 30 s com LQR 1 kHz, 0 falhas, 0 períodos perdidos, 0 intervalos acima de 3 ms; máximos 2927/2865 us. |
| `.cache/bench_control/altas_taxas_2026-11-17/verify_fix2/results.json` | Boot pós-gravação: protocolo v10, `control_work` 31/52 us, `foc_work` 12/35 us. |
| `.cache/bench_control/altas_taxas_2026-11-17/fast_rates2_phase1.json` | Firmware final, telemetria 2 ms: 1 ms (oversampling 1 e 2), 1,2 e 1,5 ms e LQR 2 kHz sem falha publicada depois do `SET` e sem período perdido (20–30 s por taxa). |
| `.cache/bench_control/altas_taxas_2026-11-17/fast_rates2_phase2.json` | Firmware final, telemetria 10 ms: 60 s por taxa (1 ms com oversampling 1 e 2; 1,2 ms) sem falhas e sem período perdido; `control_work` 27 us (máx. 53) e `foc_work` 14 us (máx. 35). |
| `.cache/bench_control/altas_taxas_2026-11-17/applied_final.json` | Conjunto final por `SET` sem `SAVE`: 1 ms, oversampling 2, LQR 250 us, telemetria 10 ms; desarmado, falha 0, EN baixo e duties 0. |
| Firmware intermediário (`5476be2c…`) | Mostrou o motivo da falha em 1 ms: falha 4 no instante do `SET` (transição) e 1,2/1,5 ms falhando em regime; levou à conferência fora do passe e à guarda de transição. |
| `.cache/lead/filter_ab.py` (log em `.cache/lead/filter_ab.log`) | A/B de filtros desarmado (quatro janelas de 6 s): com IIR 1 a 10/20 Hz e velocidades 10/5 Hz a velocidade da haste cai de 0,128–0,138 para 0,0328 rad/s (−75%), a da roda de 0,185 para 0,067 rad/s (−64%) e o ângulo filtrado de ~1,9 para ~1,34 mrad. Aplicado por `SET` em RAM, sem `SAVE`; placa desarmada. |
| `.cache/lead/oscillation_diag.json` | Diagnóstico da fuga: falha 7 (driver), roda acima de 100 rad/s, limite de velocidade, sem saturação de corrente; placa desarmada e falha limpa ao final. |
| `.cache/lead/stability_trial_t2.json` | Ensaio supervisionado com ganhos completos e filtros 10/20 Hz (haste na mão): ângulo estável, mas chatter de ~3,4 Hz com torque σ 13 mN·m e saturações. |
| `.cache/lead/stability_trial_gain06.json` | **20 s de equilíbrio sem as mãos** com ganhos a 60%, filtros 10/20 Hz e limites 10°/20 rad/s/30 mN·m: ângulo -1,18° ± 0,23°, roda -4,2 a +6,0 rad/s, torque σ 7,7 mN·m, 0 saturações e 0 falhas. |
| `SAVE` do conjunto estável (17/11) | Resposta da placa ao `SAVE` e `saved_settings` igual ao ativo em todos os campos conferidos (aquisição 1/1 ms, LQR 250 us, telemetria 10 ms, filtros 10/20 Hz, velocidades 20/15, ganhos a 60%, limites 10°/20 rad/s/30 mN·m). Persistência após EN/RESET pendente (devcontainer encerrado). |
| Firmware com estimador por regressão (17/11) | Build em cópia limpa com `-D CONTROL_TICK_US=100` (`.cache/lead/firmware_reg/firmware.bin`, 308032 bytes, sha256 `3c938757e77e…`); `pio check` PASSED (3 MEDIUM pré-existentes em `src/motor`); upload OK com hash verificado. A placa exigiu RESET manual para sair do modo boot (ver 3.18). |
| `.cache/lead/fault_capture.json` | Ensaio de 25 s com o firmware novo e controle ativo: 0 falhas, 0 `driver_error`, 0 `motor_fault`, 0 saturações, ângulo -1,1° ± 0,23°, torque σ 7,3 mN·m. Confirmou que o estimador por regressão não reproduz a falha 7 vista logo após o flash. |
| `.cache/lead/hands_off_60s_new_fw.json` | **Ensaio hands-off de 60 s** com o firmware novo: 31,9 s equilibrado (ângulo -1,07° ± 0,20°, torque σ 6,7 mN·m, roda -3,4 a +6,1 rad/s), sem saturação de torque; aos 31,98 s a placa desarmou por **falha 7 de driver com `motor_fault` 6 = WHEEL_LIMIT e `driver_error` 263 (ESP_ERR_TIMEOUT)** — proteção do limite conservador de 20 rad/s, não oscilação. Limites originais restaurados em RAM; depois os limites foram ampliados e gravados (ver linha acima). Desarmado: velocidade da haste σ 0,072 rad/s com cortes 10/20 Hz e velocidade 20 Hz. |
| Limites ampliados e `SAVE` (17/11) | Com o firmware novo e os limites originais a malha rodou mais de 176 s sem falhas; a pedido do usuário foram gravados **45°, 500 rad/s e 1000 mN·m** (torque efetivo 183,8 mN·m com 2 A) e o `saved_settings` devolvido ficou igual ao ativo. Corrente de **3 A** testada por 60 s sem falhas e sem chegar ao teto (torque máx 26 mN·m), reverter para 2 A em RAM. |
| `.cache/lead/live_capture.jsonl`, `.cache/lead/capture_3a.jsonl` | Capturas read-only: falha 4 aparece exatamente no instante do `SAVE` (âmbar, controle desligado, `driver_error` 0) e o ensaio de 3 A fica 60 s habilitado sem falhas. |
| Correção da falha 4 pós-`SAVE` (17/11) | `Controller::update` não latcheia SAMPLE_TIMING com `!state.enabled`; teste de regressão no `test_controller.cpp` cobre a lacuna de 10 ms e o `ENABLE` seguinte. 33 testes de controlador/LQR OK; build `.cache/lead/firmware_timing_fix/firmware.bin` (308032 bytes, sha256 `4ee5b069…`) com tick de 100 us conferido no disassembly; **gravado na placa** (BOOT+RESET para download e RESET para rodar). Um `SAVE` depois do flash terminou com `fault = 0`, validando a correção no hardware. |
| Firmware da falha 4 + 3 A na NVS (17/11) | Flash do build `4ee5b069…` OK (hash verificado); `SET` de corrente para 3 A (teto efetivo 275,7 mN·m) seguido de `SAVE` com `saved_settings` igual ao ativo; `fault = 0` após a gravação. |
| Sintonia do LQR com o estimador novo (17/11) | `_simulate_feedback` (pendulum_bench/lqr.py) passou a modelar a regressão em janela do firmware; o melhor candidato off-line ficou em `-959534`/`-111675`/`-1293` (quase o projeto). Ensaios reais: 80% por 60 s sem falhas (torque σ 9,7 mN·m) e 100% por 60 s sem falhas (torque σ 11,9 mN·m, máx 71 mN·m, sem saturação). |
| Calibração automática: bloqueios corrigidos e conclusão (17/11) | `calibration_motor_period_us` evita `wheel_limit·período ≥ π/2` (2827 µs para 500 rad/s); a fase `tune` tolera quadros atrasados/truncados e zera a referência de lacuna antes do `SET`. 45 testes de calibração OK; suíte completa 530 OK. Tentativas anteriores falharam na fase 0/2, na sintonia e na identificação da roda; a tentativa de 17/11 concluiu em ~96 s com uma repetição automática do alinhamento (falha 7 transitória): ganhos -1060974/-131565/-1659, referência -7297 µrad, validado por 25 s e salvo na NVS (`.cache/lead/calib_diag.jsonl`). |
| Ganhos calibrados recusados e volta ao conjunto suave (17/11) | Ganhos da calibração (-1060974/-131565/-1659) ficaram duros/ruidosos (torque σ 32 mN·m; roda ±20 rad/s no ensaio rápido). Volta ao conjunto rápido + ganhos a 60% com limites 45°/500 rad/s/1000 mN·m e corrente 3 A: ensaio de 60 s ativo, 0 falhas, torque σ 9,9 mN·m, 0 saturações; `SAVE` posterior com `saved_settings` igual ao ativo e `fault = 0`. |
| Firmware f3e295ae: falhas transitórias não latcheiam (17/11) | Build em cópia limpa com `-D CONTROL_TICK_US=100` (`.cache/lead/firmware_transient_faults/firmware.bin`, 308032 bytes, sha256 `f3e295ae…`, `movi a12, 100` conferido); upload OK após BOOT+RESET. Validação: `SET` + `SAVE` seguidos com `fault = 0` (antes latcheava falha 1/4) e 77/77 amostras válidas; placa desarmada. |
| Firmware 11861e85: opção sem filtro (17/11) | `FilterType::NONE` no firmware (bypass em `LowPassFilter`), validação, GUI (“Sem filtro”), simulação e testes (filtro, driver, GUI, formulário). Build em cópia limpa (`-D CONTROL_TICK_US=100`): `.cache/lead/firmware_no_filter/firmware.bin` (308048 bytes, sha256 `11861e85…`, tick de 100 us conferido); upload OK após BOOT+RESET e RESET para rodar. Suíte completa **532 testes OK**. |
| Firmware 2389c2ce: robustez do I2C (17/11) | Falha de CONF por I2C não invalida a amostra analógica, reagenda a checagem (100 ms) e reinicia o filtro; após 3 falhas seguidas chama `i2c_master_bus_reset`. Testes no `test_firmware_services.cpp` (amostra válida, reagendamento, reset e settle) e stub do reset nos harnesses. Build `.cache/lead/firmware_i2c_recovery/firmware.bin` (308592 bytes, sha256 `2389c2ce…`, tick 100 us conferido); upload OK após BOOT+RESET. Validação: 5 ms desarmado 393/393 amostras válidas e 0 falhas; conjunto rápido 72/72 válidas e `fault = 0`. Suíte completa **532 testes OK**. |
| Comparação com e sem filtro (17/11) | Desarmado: velocidade da haste σ≈0,07 rad/s (IIR 10/20) contra 0,33 rad/s (sem filtro); malha fechada: torque σ 9,9 mN·m (IIR) contra **26,7 mN·m** (sem filtro, máx 107 mN·m). Sem filtro equilibrou 30 s, mas bem mais áspero. |
| Conjunto mais suave 10/5 Hz (17/11) | IIR 10/20 com velocidades **10/5 Hz**: 60 s ativo, 0 falhas, torque σ **7,35 mN·m**, ângulo σ 6,4 mrad; `SAVE` com `saved_settings` igual ao ativo. |
| Encoder analógico inválido por erro de I2C (17/11) | Com aquisição de 5 ms, 308/317 amostras inválidas (erro 259 = 0x103, depois 264 = 0x108) até RESET; depois do RESET 73/73 válidas. Causa: conferência de CONF inline sem recuo/reset de barramento (ver 3.21). Contorno atual: conjunto rápido de 1 ms, timeout I2C 10 ms e skew 30 ms. |
| `status` da ponte com `motor_diagnostic` (17/11) | Testes de `test_agent_bridge`, `test_gui` e `test_gui_startup`: 158 testes OK; o JSON do `status` passou a incluir o diagnóstico do driver. |
| `.cache/lead/filter_step2_validation.json` | Segunda rodada de suavização (60 s desarmado): com oversampling 2 e IIR 1 a 5 Hz na haste, 20 Hz no motor e velocidades 5/2 Hz, 0 falhas, ângulo σ 0,86 mrad e velocidade da haste σ 0,0085 rad/s. Com oversampling 4 a falha 4 apareceu em ~1,4 s: configuração rejeitada por temporização. |
| Tentativas de correção da GUI (17/11) | `wait_for_input=False` e `vsync=False` fizeram a ponte responder com a janela minimizada/cobria em alguns momentos, mas o congelamento voltou; alterações revertidas. Ponte confiável só com a janela visível. |
| `.cache/lead/save_nvs.py`, `.cache/lead/verify_persistence2.py` | `SAVE` de 17/11 a pedido do usuário: resposta `OK`, `saved_settings` igual ao ativo (1/1 ms, LQR 250 us, telemetria 10 ms). Após EN/RESET, o `GET` devolveu o conjunto novo e `calibrated = 1`; placa desarmada, EN baixo, duties 0, falha 0. Referência de equilíbrio inválida no `SAVE` (nada validado a restaurar). Monitoramento de 180 s antes do reset: 0 falhas e 0 períodos perdidos; antes do `SAVE`, uma falha 4 isolada sem reprodução. |
| Suíte de 17/11 | **530 testes OK** no devcontainer sob `xvfb-run` (526 + 4 novos de calibração/estimador); Ruff OK; `pio check` PASSED (clang-tidy e cppcheck; restaram os 3 MEDIUM antigos de `src/motor`). |
| Suíte de 30/11 (faixa de controles dos gráficos) | **546 testes OK** no devcontainer sob `xvfb-run` (`python3 -m unittest discover -s tests`), incluindo os 130 de GUI e os dois novos de faixa livre e de Reprodução/Simulação sem rolagem. `python -m scripts.verify_bench_workflows` nos cinco tamanhos: `passed: true`, altura dos gráficos 236 px (1366x714), 263 (1366x768), 229 (1366x700), 279 (1280x800), 620 (1920x1080) e 130 (900x650); em 900x650 só a rolagem vertical (221 px na aba). Capturas em `.cache/gui-verify-strip/` e `.cache/lead/bench_final.png`. Nada foi gravado na placa. |

### Limitações das evidências

- As pastas de 06–08/11 são sintéticas: não medem serial real, sensores, hardware
  nem atraso do firmware. Os tempos dependem da carga do host e comparam o melhor
  de três execuções no mesmo container.
- A comparação medida × simulada é de malha aberta e horizonte curto; RMSE de
  0,16 rad **não** demonstra aderência do modelo ao conjunto real e não valida
  levantamento ou estabilização.
- Ensaio aprovado por configuração não demonstra repetibilidade estatística nem
  recuperação de perturbações arbitrárias.
- Nenhum ensaio de R/L ou KV analógico tem validação física registrada; R/L e KV
  em I2C têm os resultados de 19/10.
- `final_*.png` das pastas sintéticas é capturado depois que o envio para; a
  idade da amostra aparece como "dados antigos" de propósito.
- A partida automática a partir do batente não foi demonstrada; a capacidade
  estimada de torque nesta montagem não vence a gravidade na posição de apoio.

## 6. Como manter este documento

A regra completa fica em `AGENTS.md`; este resumo existe para quem edita o
histórico.

- `docs/history.md` é o **único** registro de desenvolvimento do projeto. Não crie
  changelog, relatório de sessão ou arquivo de histórico paralelo; consolide aqui.
- **Antes de reportar qualquer mudança como concluída** — código, firmware,
  scripts, documentação, bancada, ajustes ou calibração —, adicione ou atualize
  uma entrada na seção **2. Linha do tempo do desenvolvimento**. Sem isso, a
  mudança está incompleta: reporte como pendente.
- Cada entrada da linha do tempo contém: **data**, **motivação** (pedido,
  problema ou requisito), **o que mudou** (resumo e arquivos afetados),
  **problemas encontrados e soluções** (inclui tentativas que falharam, reversões
  e becos sem saída) e **evidências** (testes, build, medições, inspeções ou
  commits). Detalhes de ensaio podem ficar na seção 5 e ser referenciados.
- Mudanças da mesma frente atualizam a entrada existente; não crie uma entrada
  nova para cada passo. Problema novo ou recorrente entra também na seção 3.
- Leia o histórico antes de começar: ele mostra o que já falhou e evita repetir
  tentativas.
- Mantenha as âncoras usadas por links externos: `Ajustes`, `Gêmeo digital`,
  `Filtros`, `Protocolo serial`, `Validação disponível` e `Equilíbrio adaptativo
  em tempo real`.
- Se este arquivo for renomeado ou dividido, atualize os links em `README.md`
  e nos READMEs de `docs/measurements/`.
