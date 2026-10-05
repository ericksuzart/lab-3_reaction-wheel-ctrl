# Arquitetura do firmware

Três classes e três tasks: aquisição, controle e telemetria. O controlador tem um único estimador de estado e um único LQR, usados nos dois modos de leitura. A telemetria é opcional.

[PlantUML](diagrams/firmware.puml) · [SVG](rendered/firmware.svg)

![Classes e tasks do firmware](rendered/firmware.svg)

| Classe          | Instâncias         | Função                                                                                                                     |
| --------------- | ------------------ | -------------------------------------------------------------------------------------------------------------------------- |
| `AS5600_driver` | 2: pêndulo e motor | Ler o ângulo por ADC ou I2C. Aplicar o filtro passa-baixas na leitura analógica e fornecer o ângulo do motor ao SimpleFOC. |
| `Controller`    | 1                  | Solicitar o modo de leitura, estimar o estado e calcular o torque LQR.                                                     |
| `MotorDriver`   | 1                  | Configurar o SimpleFOC e controlar o motor com corrente medida.                                                            |

## Tasks FreeRTOS

As tasks são funções em `src/main.cpp`. Elas chamam as classes indicadas no diagrama.

| Task               | Núcleo | Trabalho                                                                             |
| ------------------ | ------ | ------------------------------------------------------------------------------------ |
| `acquisition_task` | 0      | Ler os dois encoders, calibrar o ADC, filtrar o analógico e publicar as amostras.    |
| `control_task`     | 1      | Consumir as amostras, executar o estimador, o LQR e o FOC com medição de corrente.   |
| `telemetry_task`   | 0      | Enviar cópias dos dados pela serial. Opcional, com prioridade menor que a aquisição. |

`app_main()` inicializa os recursos e cria as tasks com `xTaskCreatePinnedToCore()`.

## Amostras entre as tasks

`latest_samples` é uma fila FreeRTOS de **dez itens**, contendo as amostras do pêndulo e do motor e o modo de leitura. Cada `AngleSample` contém `angle_rad`, `time_us` e `valid`; os dois encoders conservam seus próprios instantes de aquisição.

1. A aquisição chama `read_angle()` nos períodos de cada encoder e publica o conjunto com `xQueueOverwrite()`. Uma amostra nova substitui a anterior.
2. A task de controle recebe uma cópia com `xQueuePeek(..., 0)` e chama `Controller::update(samples)`. A leitura da fila retorna imediatamente e preserva o item para o SimpleFOC.
3. `getSensorAngle()` também copia da fila a última amostra válida do motor para `foc_sample`. Esse método é chamado pelo SimpleFOC na task de controle, inclusive durante a calibração, e não faz leitura de ADC ou I2C.

`last_sample`, o filtro e o modo de leitura são usados somente pela aquisição. `foc_sample` e os objetos internos do SimpleFOC são usados somente pelo controle. A transferência entre os núcleos ocorre pela fila, sem acesso direto ao cache da outra task. O nome `getSensorAngle()` é exigido pela biblioteca; os demais métodos usam `snake_case`.

O motor é amostrado no período necessário à realimentação do FOC, e o pêndulo no período do equilíbrio. Ao publicar, a aquisição inclui a última amostra de cada um. O controle verifica a validade, a idade das amostras e a diferença entre seus instantes antes de usá-las. O estimador só atualiza o histórico de cada encoder quando recebe uma nova amostra.

O FOC segue seu período sem esperar pelos sensores. Amostras ausentes, inválidas ou antigas demais desabilitam o motor. A telemetria recebe cópias em uma fila separada, com envio sem espera pela task de controle; a transmissão serial não segura o laço de controle.

## Leitura dos encoders

`AS5600_driver::read_angle()` escolhe o caminho definido por `read_mode`:

```text
ANALOG: OUT → ADC, sobreamostragem e calibração → radianos → low_pass_filter() → ângulo
I2C:    registrador ANGLE → radianos → ângulo
```

`read_analog()` faz a aquisição pelo ADC. `read_i2c()` lê o registrador de ângulo. `low_pass_filter()` aplica um IIR passa-baixas, com histórico próprio para cada encoder. Para o filtro inicial de primeira ordem:

```text
filter_weight = exp(-2*pi*cutoff_hz*sample_period_s)
filtered_angle_rad = filter_weight*filtered_angle_rad + (1-filter_weight)*angle_rad
```

O filtro começa no primeiro ângulo válido e trabalha com ângulo contínuo entre voltas. A saída retorna ao intervalo de uma volta. A sobreamostragem também deve tratar a passagem por 0/2pi. Os dois modos usam o mesmo zero e sentido de rotação; a leitura I2C não recebe esse filtro.

## Controle e troca de modo

`Controller::update(samples)` calcula o estado no período do equilíbrio e chama `MotorDriver::update()` em cada ciclo FOC. O estado é `state = [pendulum_angle_rad, pendulum_speed_rad_s, wheel_speed_rad_s]`. As velocidades usam diferenças de ângulo e tempo entre amostras novas, considerando a passagem entre voltas. O ângulo do pêndulo tem zero na vertical superior; a velocidade do volante é relativa ao pêndulo.

`calculate_torque()` calcula `torque_nm = -lqr_gains · state`. `MotorDriver::set_torque(torque_nm)` aplica os limites e converte `current_target_a = torque_nm / torque_constant`, com `torque_constant` em N.m/A. O SimpleFOC usa `MotionControlType::torque` e `TorqueControlType::foc_current`. A medição das correntes permanece integrada ao FOC na task de controle.

`Controller::set_read_mode(ANALOG | I2C)` desabilita o motor e envia o pedido por uma fila de comandos à aquisição. A aquisição muda os dois encoders, reinicia os filtros e publica um conjunto identificado com o novo modo. O controle aguarda essa confirmação, reinicia a estimação e exige novas amostras suficientes para calcular as velocidades antes de permitir a habilitação. Pedidos recebidos pela serial passam pela task de controle.

Compare os modos registrando as medições em ensaios separados. Use os mesmos ganhos LQR quando ambos atenderem aos limites de amostragem e atraso do projeto. Meça também a idade das amostras, a variação do período FOC e os períodos perdidos; separar as tasks não garante redução da latência total.

## Implementação e hardware

Implemente as classes em `src/`, com um `.h` e um `.cpp` para cada uma. As filas transportam registros de dados; ADC, filtro e estimação continuam como métodos das três classes. Esta documentação descreve o firmware a implementar.

Mantenha o [pinout da placa](../../components/mks_dual_foc_v32/README.md): GPIO13 para o ângulo analógico do motor e GPIO15 para o do pêndulo; SDA19/SCL18 para o I2C do pêndulo e SDA23/SCL5 para o do motor. Os AS5600 usam `0x36` em barramentos separados. O ADC2 nesses pinos exige a configuração do projeto sem Wi-Fi/Bluetooth e não oferece DMA no ESP32. Calibrações, frequência de corte, períodos, constante de torque e ganhos serão definidos na bancada.

O modelo segue o [artigo fornecido](../belascuen2018.pdf) e o [exemplo SimpleFOC](https://github.com/simplefoc/Arduino-FOC-reaction-wheel-inverted-pendulum). Calcule os ganhos para entrada de torque; o exemplo usa entrada de tensão.

Referências de implementação: [FreeRTOS e filas](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/system/freertos_idf.html), [GPTimer](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/peripherals/gptimer.html), [ADC](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/peripherals/adc_oneshot.html) e [laço FOC do SimpleFOC](https://github.com/simplefoc/Arduino-FOC/blob/master/src/common/base_classes/FOCMotor.cpp).

## Diagramas

O Dockerfile inclui PlantUML, Java, Graphviz e fontes. No devcontainer em execução:

```sh
make check         # verificar a sintaxe
make diagrams      # gerar o SVG
make diagrams-png  # gerar PNG, se necessário
```
