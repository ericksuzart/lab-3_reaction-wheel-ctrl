# Arquitetura do firmware

Estão implementados a aquisição dos AS5600, os filtros, a configuração serial,
a persistência NVS e a bancada `pendulum_bench`. `Controller`, `MotorDriver` e
`control_task` estão planejados; os motores permanecem desabilitados.

[PlantUML](diagrams/firmware.puml) · [SVG](rendered/firmware.svg)

Para apresentações, use a visão resumida: [PNG](rendered/presentation.png) ·
[SVG](rendered/presentation.svg) · [PlantUML](diagrams/presentation.puml).

Verde indica módulos implementados; amarelo, pendentes de implementação.
As tasks são retângulos ligados às classes que utilizam.

![Classes e tasks](rendered/firmware.svg)

## Classes e arquivos

| Classe                    | Local                           | Responsabilidade                                                                                       |
| ------------------------- | ------------------------------- | ------------------------------------------------------------------------------------------------------ |
| `AS5600_driver`           | `src/encoders/`                 | Ler ADC/I2C, verificar OUT, tratar continuidade angular e aplicar o filtro analógico. Duas instâncias. |
| `LowPassFilter`           | `src/filters/`                  | Calcular coeficientes e processar IIR/FIR. Um filtro ativo e um preparado por encoder.                 |
| `NVSManager`              | `src/storage/`                  | Inicializar NVS e ler/gravar blobs; retornar o resultado do commit.                                    |
| `SerialCommandParser`     | `src/telemetry/`                | Reunir bytes e validar comandos completos.                                                             |
| `BenchWindow`             | `pendulum_bench/gui.py`         | Manter controles, histórico e gráficos Dear PyGui.                                                     |
| `EncoderCalibration`      | `pendulum_bench/calibration.py` | Reunir pares ADC/I2C por posição e ajustar os extremos efetivos da tensão.                             |
| `Controller` (planejado)  | —                               | Estimar o estado e calcular o torque LQR nos dois modos de leitura.                                    |
| `MotorDriver` (planejado) | —                               | Configurar SimpleFOC e executar o FOC com corrente medida.                                             |

`src/config/bench_settings.h` define os ajustes e suas faixas. `angle_sample.h`
define as amostras; `angle_math.h` contém conversão, zero e sentido.
`src/main.cpp` inicializa os recursos e contém as tasks. O CMake lista as fontes
explicitamente; includes entre pastas usam o caminho do módulo.

## Tasks e transferência de dados

| Task                       | Núcleo / prioridade | Trabalho                                                                     |
| -------------------------- | ------------------- | ---------------------------------------------------------------------------- |
| `acquisition_task`         | 0 / 10              | Ler os encoders em seus períodos e aplicar ajustes confirmados.              |
| `bench_link_task`          | 0 / 2               | Receber comandos, transmitir dados e atender leitura/salvamento dos ajustes. |
| `control_task` (planejada) | 1 / 10              | Estimar estado, calcular LQR e executar FOC sem esperar pelos sensores.      |

Um `esp_timer` notifica a aquisição a cada 1 ms. Os períodos iniciais são
5 ms para o motor, 10 ms para a haste e 5 ms para a telemetria. Cada encoder
mantém um prazo absoluto. Em atraso, conta os períodos perdidos e lê uma vez.
Esses períodos são de bancada; a realimentação do FOC ainda exige medição.

As filas FreeRTOS têm um item:

| Fila                | Conteúdo / uso                                                                                                                       |
| ------------------- | ------------------------------------------------------------------------------------------------------------------------------------ |
| `latest_samples`    | Última amostra de cada encoder, modo e sequência. A aquisição usa `xQueueOverwrite()`; consumidores copiam com `xQueuePeek(..., 0)`. |
| `telemetry_frames`  | Quadro montado pela aquisição. Um quadro novo substitui o ainda não enviado.                                                         |
| `settings_commands` | Conjunto solicitado pela telemetria para aplicação pela aquisição.                                                                   |
| `settings_replies`  | Resultado e cópia do conjunto aplicado.                                                                                              |

Cada `AngleSample` contém ângulos antes/depois do filtro, timestamp, validade,
erro, tensão e diagnóstico, além da referência I2C com timestamp, validade e erro próprios.
Os encoders conservam timestamps próprios; tensão só existe no modo analógico.
A bancada usa UART0 a 921600 baud. Somente `bench_link_task` acessa a UART,
sem formatação de floats ou envio na aquisição. `uart_tx_chars()` copia apenas
os bytes que cabem no FIFO; um envio parcial é retomado sem criar uma fila de
quadros antigos. O timer existente de 1 ms notifica a bancada somente enquanto
há bytes pendentes; não há polling ativo nem mudança no tick do FreeRTOS.
A fila de um item preserva a leitura mais recente. Comandos
são lidos sem espera; a espera por telemetria acorda quando há um novo quadro.
Ajustes e diagnósticos são anunciados a cada segundo, mesmo sem ângulos.

O esquema `proto/telemetry.bitproto` gera C otimizado em
`src/telemetry/generated/`, sem runtime C. O PC usa `struct`, como no
`robot_bench`, com testes de compatibilidade C ↔ Python. Cada mensagem usa
COBS e CRC16-CCITT, com versão e tipo no cabeçalho. Há quatro tipos: telemetria,
diagnóstico, ajustes e comandos. Na versão 4, um quadro de ângulos ocupa 118 bytes;
seu transporte em 8N1 leva cerca de 1,28 ms. A 200 quadros/s são 23,6 kB/s,
cerca de 25,6% da capacidade serial, além dos anúncios e comandos ocasionais.
Logs do ESP-IDF ficam desativados após o boot para preservar os quadros.
Os erros dos sensores continuam nos dados e diagnósticos.
Os saltos de sequência indicam quadros ausentes, sem contar a redução normal da
frequência de aquisição para a de transmissão.

Há no máximo um `SET` pendente; outro recebe `BUSY`. A aquisição prepara recursos
e coeficientes dos dois drivers antes de alterar o conjunto ativo. Se a preparação
falhar, cancela os recursos preparados. Ao aplicar, reinicia filtros e prazos,
descarta o quadro antigo e lê ambos os sensores antes de confirmar.
Uma leitura inválida não desfaz ajustes aplicados. `GET` e `SAVE` usam a cópia
confirmada na telemetria; ela não acessa os drivers.

## Aquisição e filtros

```text
ANALOG: OUT → ADC, sobreamostragem e calibração → radianos → LowPassFilter → ângulo
        STATUS e ANGLE por I2C → validação do ímã → radianos → referência no gráfico
I2C:    STATUS e ANGLE → detecção do ímã e avisos de campo → radianos → ângulo e referência
```

O ADC2 é compartilhado pelos drivers. A calibração linear usa os dados de eFuse
ou a referência de reserva de 1100 mV. Cada amostra reúne inicialmente oito
conversões com média circular. Uma conversão saturada invalida a leitura.
O I2C começa em 400 kHz, com timeout de 20 ms por transação. Uma falha pode
atrasar o outro encoder; os contadores registram esse atraso. O timestamp marca
o meio da operação, não a conversão interna do AS5600.

STATUS e ANGLE são lidos em uma transação sequencial de cinco bytes, iniciada
em 0x0B, conforme o [mapa de registradores e a leitura sequencial do AS5600](https://www.mouser.com/pdfdocs/AMS_AS5600_Datasheet_EN.PDF).
No modo analógico, essa leitura ocorre após o ADC, sem outra task.
Seu erro não invalida o ADC nem reinicia o filtro analógico. O modo I2C
reutiliza a leitura principal como referência. As duas recebem o mesmo zero e sentido.
MD=0 invalida o ângulo I2C. Com MD=1, ML/MH indicam campo fraco/forte e geram
aviso, mantendo ANGLE disponível. STATUS acompanha cada amostra na serial e no CSV.

Antes de aceitar uma amostra, o driver verifica `OUTS` em `CONF_L`: motor em
REDUCED, haste em FULL. Corrige somente os bits 5:4, confirma a escrita e descarta
a primeira amostra para estabilização. Por isso, OUT e I2C precisam estar ligados
mesmo na aquisição analógica. A OTP e a faixa angular permanecem intactas.
Os 180° de movimento da haste devem ficar mecanicamente longe dos extremos de OUT.

`LowPassFilter` recebe escalares, sem acessar hardware ou interpretar ângulos.
O driver desfaz a passagem por 0/2π antes de filtrar e retorna o resultado a
`[0, 2π)`. Zero e sentido são aplicados nos dois modos; o I2C usa leitura direta.

- **IIR Butterworth:** ordens 1–3, transformação bilinear com prewarping. Ordem 3
  combina seções de primeira e segunda ordem.
- **FIR Hamming:** ordens 2–64, sinc janelada e ajuste para atingir o corte de meia
  potência (−3,0103 dB). Ordem é número de coeficientes menos um; uma ordem
  insuficiente é rejeitada.

Tipo e ordem são comuns. `motor_filter_cutoff_hz` e
`pendulum_filter_cutoff_hz` são independentes; cada filtro usa seu próprio período.
O corte deve ficar abaixo de Nyquist. Coeficientes são preparados ao configurar;
o processamento de amostras não faz projeto nem alocação dinâmica.

O primeiro ponto preenche os estados do filtro. A continuidade exige menos de
meia volta entre amostras e durante a sobreamostragem. Falha, timestamp não
crescente ou intervalo maior que 1,5 período reinicia o histórico.
O FIR tem atraso de `ordem * período / 2`; o atraso IIR depende da frequência.
Igualar os cortes não iguala a atenuação ou o atraso.

## Ajustes e NVS

O Kconfig mantém hardware. `BenchSettings` reúne modo, períodos, I2C, filtros,
ADC, calibração, zero, sentido, telemetria e tensão informada da fonte do motor.
As entradas são feitas pelo `pendulum_bench`; o firmware valida o conjunto.
**Aplicar alterações** muda a execução. **Salvar na placa** persiste o conjunto.

`app_main()` lê `pendulum/settings_v6` antes de inicializar os drivers. Depois,
somente a telemetria usa `NVSManager`. O salvamento é síncrono e responde `OK`
após `nvs_commit()`. Erros chegam à bancada; o gerenciador não apaga a NVS.
Sem registro válido, usa os valores iniciais. A v6 mantém o tamanho de 88 bytes,
com mínimos/máximos de tensão assinados. A migração v5 preserva os cortes independentes;
v4/v3/v2 preservam calibração e copiam o corte antigo para os dois sensores.
Somente `SAVE` grava v6. A v1, que podia conter calibração do motor em FULL, não é reutilizada.
Faixas, unidades e compatibilidade estão no [protocolo](../telemetry.md#configuração).

`EncoderCalibration` roda no PC durante a coleta solicitada na GUI. Usa pares
ADC/I2C válidos, faz médias por setores de 10° e calcula ganho e offset por
regressão linear. Desfaz zero/sentido e compensa a diferença de timestamps para
movimentos lentos. Exige cobertura angular antes de extrapolar os extremos da
volta completa. `BenchWindow` envia `SET`, aguarda confirmação e então envia
`SAVE`; apresenta sucesso após o commit confirmado. Falha, cancelamento ou
reinício encerram a sessão. A aquisição e suas tasks não ganham processamento extra.

## Escolha inicial dos cortes

Para o motor gimbal 2805 de 140 kV, a estimativa sem carga é
`rpm ≈ 140 * tensão_v`. Carga e perdas reduzem essa rotação. A interpretação de
kV segue a [constante de velocidade da maxon](https://support.maxongroup.com/hc/en-us/articles/360013761160-Motor-data-and-simulation).
A ficha do fabricante deste exemplar, com RPM máximo e tensão admissível,
ainda precisa ser confirmada.

| Fonte | RPM estimado sem carga | Voltas por segundo | Corte inicial de velocidade |
| ----- | ---------------------- | ------------------ | --------------------------- |
| 12 V  | 1680                   | 28 Hz              | 140 Hz                      |
| 24 V  | 3360                   | 56 Hz              | 280 Hz                      |

A última coluna usa `corte ≈ 5 * rpm / 60`, orientação inicial do
[SimpleFOC para velocidade](https://docs.simplefoc.com/tuning_velocity_loop).
A extrapolação a 24 V não confirma a tensão admissível do motor.
Esse cálculo não define o filtro angular: após desfazer voltas, rotação constante
é uma rampa. O atraso angular precisa ser avaliado antes da comutação FOC.

A haste começa em **10 Hz, IIR de primeira ordem**. Com massa concentrada a
150 mm do pivô, `sqrt(9,81 / 0,15) / (2π) ≈ 1,29 Hz` estima pequenas oscilações
na posição pendente. O [pêndulo físico](https://openstax.org/books/university-physics-volume-1/pages/15-4-pendulums)
usa `sqrt(m*g*d/J_p) / (2π)`. A vertical superior é instável; esse cálculo não
define a banda do LQR. O ensaio deve verificar ruído e atraso nas correções.

O filtro angular começa em **20 Hz no motor e 10 Hz na haste**. Com aquisição
de 200/100 Hz, Nyquist limita os cortes a menos de 100/50 Hz. Cortes de
140/280 Hz exigem aquisição mais rápida; a 1 kHz cabem matematicamente, mas
latência e período efetivos precisam ser medidos. Alterar a tensão informada
não recalcula os cortes nem muda a aquisição.

## Controle planejado

Um único `Controller` atenderá ADC e I2C. O estado será
`[pendulum_angle_rad, pendulum_speed_rad_s, wheel_speed_rad_s]`, com zero da haste
na vertical superior e velocidade do volante relativa à haste. O estimador
atualizará cada histórico somente com amostras novas, usando diferenças de
ângulo e tempo com tratamento da passagem entre voltas.

`calculate_torque()` calculará `torque_nm = -lqr_gains · state`.
`MotorDriver::set_torque()` aplicará limites e converterá
`current_target_a = torque_nm / torque_constant` (N.m/A).
SimpleFOC usará `MotionControlType::torque` e `TorqueControlType::foc_current`.
`motor_supply_mv` configurará `voltage_power_supply`; o campo informa a fonte
conectada à MKS (12–24 V), sem medi-la ou regulá-la.

`getSensorAngle()` copia a última amostra válida do motor pela fila para
`foc_sample`. A aquisição usa `last_sample`, filtro e modo; o controle usará
`foc_sample` e os objetos SimpleFOC. O método exigido pela biblioteca não fará
ADC/I2C. A integração como `Sensor` será feita com `MotorDriver`.

O controle verificará validade, idade e diferença entre timestamps. Ausência,
falha ou amostras antigas desabilitarão o motor. O FOC seguirá seu período sem
esperar pelos sensores. A telemetria passará a receber uma fila do controle.
Pedidos de ajuste passarão por `Controller::apply_settings()`, que desabilitará
o motor, aguardará aplicação e reiniciará a estimação. A habilitação exigirá
amostras suficientes para calcular as velocidades.

O modelo segue o [artigo](../belascuen2018.pdf) e o
[exemplo SimpleFOC](https://github.com/simplefoc/Arduino-FOC-reaction-wheel-inverted-pendulum).
Os ganhos devem usar entrada de torque; o exemplo usa tensão.

## pendulum_bench

`BenchWindow` tem abas Monitor, Encoders e Diagnóstico. Uma thread procura a
placa, mantém a serial, grava CSV e envia comandos. Amostras chegam à GUI por
uma fila limitada a 256 itens; busca e confirmações usam outra fila, e comandos
usam uma fila de um item. Só a thread serial acessa a conexão.

`run_gui()` supervisiona um processo filho com a janela e a thread serial.
Essa separação permite atender Ctrl+C durante chamadas nativas bloqueadas de
X11/OpenGL. A verificação inicial do display tem limite de 3 s.
O Devcontainer compartilha o socket X11 e o IPC com o host.

Os gráficos podem atualizar até 60 vezes/s e guardam até 60000 quadros
(300 s no intervalo mínimo de 5 ms). Somente o trecho visível é enviado ao
Dear PyGui. Azul indica o ângulo após o filtro; laranja, antes. Ambos usam o
mesmo timestamp. Verde mostra a referência I2C, com timestamp próprio.
No modo I2C as três curvas coincidem, pois não há filtro de software.
Os toggles acima de cada gráfico controlam as curvas daquele encoder. Ocultar
uma curva não interrompe sua aquisição ou CSV; o histórico permite reativá-la.
Só curvas habilitadas são preparadas para desenho e cálculo da escala automática.
O eixo Y do motor se ajusta às curvas habilitadas no trecho visível, com margem.
Os eixos Y têm opções independentes de ajuste automático; a haste começa em modo manual.
Zoom manual desativa o ajuste automático do gráfico utilizado. A pausa congela curvas e escala.
Pausa, zoom e escala afetam a visualização; recepção e CSV continuam. Comandos incluem versão
e identificador, e a GUI espera confirmação do mesmo pedido. Diagnósticos usam
o resultado da aquisição, sem novas transações I2C, e não entram no CSV.
O [manual da bancada](../telemetry.md) descreve uso e formatos.

## Hardware e validação

O [pinout da MKS](../../components/mks_dual_foc_v32/README.md) usa OUT13/15,
SDA19/SCL18 para haste e SDA23/SCL5 para motor. Os AS5600 têm endereço `0x36`
em barramentos separados. ADC2 exige Wi-Fi desativado e não oferece DMA no ESP32.
GPIO0 é reservado para boot/gravação; Kconfig, CMake e driver rejeitam seu uso.
A net `I_0` da placa corresponde a GPIO15.

No Devcontainer:

```sh
python3 scripts/test/render_architecture.py --check
python3 scripts/test/render_architecture.py --format svg
```

Use `--format png` para gerar PNG. O script verifica as ferramentas e a sintaxe
antes de renderizar.
Os testes e suas limitações estão no [manual](../telemetry.md#validação).

Referência dos filtros: Dogan Ibrahim, *Practical Audio DSP Projects With the
ESP32*, capítulos 9–11 e 13: FIR nas pp. 160 e 163–164, Butterworth e transformação
bilinear nas pp. 182–183, cascata na p. 194 e biquads nas pp. 235–236.

Referências de implementação: [FreeRTOS](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/system/freertos_idf.html),
[ESP Timer](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/system/esp_timer.html),
[ADC](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/peripherals/adc_oneshot.html),
[calibração ADC](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/peripherals/adc_calibration.html)
e [laço FOC](https://github.com/simplefoc/Arduino-FOC/blob/master/src/common/base_classes/FOCMotor.cpp).
