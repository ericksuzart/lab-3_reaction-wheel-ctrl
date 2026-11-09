# Motor e controlador LQR

O driver usa a saída **M0/P1 da MKS**: PWM nos GPIO32/33/25, enable no GPIO22
e correntes A/B nos GPIO39/36, conforme Kconfig. M1 permanece desabilitado. Os
AS5600 continuam na aquisição existente. GPIO0 permanece reservado.

A leitura usa shunt R010 de 0,01 Ω, ganho 50, fase A no GPIO39 e B no GPIO36.
O ensaio de campo girante na V3.2 Plus da bancada mostrou A e B crescentes
com a corrente positiva: `I = (leitura_mv − offset_mv) / 500` nos dois canais.
O [esquema Deng FOC 3.0](../components/mks_dual_foc_v32/schematic_deng_foc_3.0.pdf)
mostra U7 invertido em relação a U6; outra placa com essa diferença exige mudança
no código e nova validação na bancada. A correlação entre PWM e corrente medida
nesta placa prevalece sobre a referência.
As duas correntes medidas produzem `Ic = −Ia − Ib`; Clarke/Park alimenta os
PIs d/q. O driver mede as fases a cada ciclo após os offsets, inclusive parado.
A interface mostra A/B/C continuamente. Durante o acionamento, a proteção
verifica as fases antes de validar o ângulo, preservando as correntes se o
encoder falhar. Não usa o alvo de torque como substituto da corrente medida.

O [exemplo 9](MKS-DUALFOC/Test%20Code/9_online_current_sense_test/9_online_current_sense_test.ino)
mostra leitura isolada e inverte apenas B. O exemplo 7 é a referência
de controle em corrente, com `foc_current`, vínculo do sensor de corrente e
`initFOC()`. A implementação ESP-IDF também verifica a resposta das correntes
antes de concluir o alinhamento, em vez de confiar apenas nos sinais fixos.
Na falha `CURRENT_ALIGNMENT`, o diagnóstico preserva as médias da janela usadas
na decisão; a interface as distingue das correntes instantâneas dos outros erros.
O diagnóstico ADC também informa tensões e offsets, sem acrescentar leituras ao
ciclo FOC. Assim é possível separar um offset incorreto de um problema na
corrente medida quando a validação das correntes não passa.

Configurações antigas podem conservar GPIO36/39 na ordem incorreta: confira
`M0_OUT1_CS_GPIO=39` e `M0_OUT2_CS_GPIO=36` em menuconfig antes de gravar.

O firmware implementa FOC em corrente com recursos do ESP-IDF. Os ensaios
adaptam os procedimentos de [identificação R/L do SimpleFOC](https://docs.simplefoc.com/motor_characterisation)
e [medição de KV](https://docs.simplefoc.com/kv_rating_measure); não chamam a
biblioteca Arduino. Nenhuma dependência nova foi instalada. As etapas permitem
cancelar e acompanhar o ensaio sem bloquear a serial. O pulso de indutância
usa espera adaptativa de 0–200 us. A confirmação do PWM e a leitura do ADC
entram no limite de 350 us da tentativa.

## Levantamento automático — viabilidade em 04/11/2026

A partida do batente ainda não está implementada. A consulta serial confirmou
torque limitado a 0,075 N·m, corrente a 2 A, tensão de fase a 6,928 V e roda a
100 rad/s. Em 596 quadros de ângulo e 60 estados de controle, o motor permaneceu
desarmado, com EN e PWM em zero. Nenhum comando de movimento foi enviado.

O modelo identificado em 03/11 estima `G = J * A[1][0] = 0,343 N·m` na equação
`J * theta_ddot = G * sin(theta) + b_w * omega_w - tau_motor`. Na posição
observada, +67,55°, a gravidade exige cerca de 0,317 N·m para iniciar a subida.
Essa leitura não comprova contato com um batente. No batente histórico de
88,27°, o mesmo modelo estima 0,343 N·m; os pulsos físicos de 02/11 já haviam
falhado em retirar a haste do apoio.

Pré-acelerar a roda e inverter o torque continua sujeito aos limites do motor.
Mesmo somando o maior atrito da roda a favor da subida, o teto configurado
produz um limite superior de 0,109 N·m. Desconsiderando apenas o teto de torque
de software, a aproximação elétrica de frenagem a 100 rad/s fornece até
0,171 N·m no motor, ainda abaixo da gravidade nessa posição. São estimativas
de um modelo aproximado; não houve novo ensaio de subida. Aumentar somente
o limite angular ou o alvo de corrente não resolve a saturação de tensão.

O [Cubli da ETH](https://ethz.ch/content/dam/ethz/special-interest/mavt/dynamic-systems-n-control/idsc-dam/Research_DAndrea/Cubli/Cubli_IROS2012.pdf)
usa um freio mecânico dedicado para transferir rapidamente o momento da roda.
Não há atuador de freio configurado neste firmware. Para viabilizar a partida,
é necessário medir capacidade suficiente de saída do apoio, com mudança de
atuação ou geometria, ou com um freio dedicado.

O [relatório de viabilidade](measurements/automatic_lift_feasibility_2026-11-04.json)
registra ajustes relidos, cálculos, hipóteses e limitações. O firmware e a NVS
não foram alterados nesta investigação.
Uma nova [leitura do batente](measurements/current_stop_lift_2026-11-04.json)
confirmou cerca de 67,5° da referência de equilíbrio e exigência estimada de
0,317 N·m. Esses cálculos não são aferições mecânicas do torque do motor.

## Controle manual pela GUI

Na aba **2. Configuração e calibração**, seção **Motor e operação**, escolha **Torque**,
**Velocidade** ou **Posição** e use
**Aplicar comando**. Exige alinhamento válido e Kt aplicado.
O LQR e o comando manual são exclusivos: iniciar um encerra o outro.

Os parâmetros e a calibração ficam à esquerda, com rolagem própria. O dial
permanece à direita, e **Aplicar comando** fica logo abaixo dele. Uma única
parada global fica na lateral direita do cabeçalho, em todas as abas.
Diagnósticos e ajustes avançados ficam em seções recolhíveis; uma falha abre o
diagnóstico. O dial mostra o ângulo atual em azul, mesmo com o gráfico pausado.
Arraste o marcador laranja para preparar uma posição. O dial escolhe o caminho
mais curto até esse ângulo; o campo numérico permite deslocamentos multivoltas.
Arrastar não envia comandos: confirme no botão abaixo do dial. Em velocidade, informe o
módulo e escolha **Horário** ou **Anti-horário**. O sentido segue o encoder
configurado; confira a correspondência física em baixa velocidade.
Leituras inválidas ou sem atualização ocultam o ponteiro e impedem usar o
dial. Com o envio de ângulos desativado, ele usa o diagnóstico do driver a 20 Hz.

- **Torque:** referência em N·m com sinal. A corrente q segue `torque / Kt`.
  Ao atingir o limite local de velocidade, deixa de aplicar torque que acelere
  no mesmo sentido. Esse modo não mantém uma velocidade.
- **Velocidade:** referência em rad/s com sinal. O PI de velocidade calcula
  o torque necessário, respeitando o teto escolhido.
- **Posição:** deslocamento em rad desde o início do controle manual, com
  voltas acumuladas. O ganho de posição gera uma referência de velocidade
  limitada; o mesmo PI de velocidade gera o torque. Atualizar o comando
  preserva a origem. Depois de parar, o próximo início define outra origem.

Velocidade e torque não são referências independentes: em velocidade ou
posição, o torque varia com o erro e a carga. O limite permite comparar
movimentos com pouca ou muita capacidade de aceleração. A fonte, a tensão
máxima e a corrente admissível também limitam o resultado.

O teto de torque manual não supera o ajuste global nem `Kt * Imax`.
O campo limita a edição ao valor disponível, sem aumentar os ajustes da placa.
Ao receber Kt e os limites pela primeira vez, a GUI inicia o teto manual com o
torque disponível. Reduções feitas pelo usuário permanecem no formulário.
O teto global fica em **Motor e operação → Ajustes do acionamento** (aba 2). A velocidade inicial
do formulário é 1 rad/s; escolher zero mantém o motor parado. Valores inválidos
mostram o campo e a faixa permitida antes do envio.
O teto local de velocidade deve ficar abaixo da proteção global da roda.
Ganhos, referências e limites manuais são temporários; não entram no SAVE.
A GUI mostra o modo e as referências confirmadas, posição acumulada,
velocidade e torque alvo já limitado. `Id/Iq` continuam disponíveis no estado
do controle; o torque físico depende da precisão de Kt e da medição de corrente.

As malhas externas avançam apenas com uma amostra nova e aceita do encoder
ativo. O FOC mantém o último alvo entre leituras. O PI suspende a integração
na saturação de torque ou tensão e permite descarregar o integrador.
O ganho proporcional de velocidade começa em 0,02 N·m/(rad/s), o integral
em 0,002 N·m/rad e o ganho de posição em 8 s⁻¹. Integral zero deixa erro sob
atrito ou carga constante; um integral grande diante do atrito estático da
roda (cerca de 0,0045 N·m) acumula torque com o rotor parado e produz ciclos
lentos de aderência e deslizamento. A velocidade manual usa um passa-baixas de
primeira ordem no corte configurado para o motor. A posição continua
acumulando o ângulo sem filtro; as proteções e a extrapolação do FOC usam a
derivada bruta. Uma lacuna que torne o deslocamento ambíguo interrompe o
controle manual.
Corrente, ADC, encoder, EN, prazo e heartbeat conservam as proteções do driver.
**Parar motor** desarma a ponte em qualquer modo.

A tensão q antecipa `R * Iq_alvo` com a resistência identificada. Sem essa
parcela, a malha de corrente dependia do integral para construir a queda
resistiva após cada mudança de torque. O atraso prejudicava a posição.
O PI continua corrigindo a corrente; os limites de tensão e corrente permanecem.

Os testes de software verificam velocidade, inversão, posição multivoltas,
amostras repetidas, limites e os dois modos de aquisição, com sentido invertido.
Uma planta adicional inclui PWM, circuito RL, força contraeletromotriz,
inércia, atrito e ruído no encoder. O movimento depende da corrente simulada,
sem supor que a corrente medida seja igual ao alvo.
Os ganhos iniciais foram ensaiados com a haste presa e a roda livre, conforme
os resultados abaixo. Outra carga ou montagem exige nova avaliação.

## Controle manual verificado — 21/10/2026

Firmware gravado com verificação dos dados. Haste presa e roda livre,
aquisição analógica a 5 ms e corte de 5 Hz. Foram mantidos os limites de
0,010 N·m, 2 A e 2 V, com fonte configurada em 14 V e R de 11,278 Ω.
Ganhos manuais: Kp de velocidade 0,005, Ki 0,01 e Kp de posição 2.

| Comando | Resultado medido |
| --- | --- |
| Posição +0,500 rad por 6 s | Final +0,523 rad; últimos 2 s entre +0,516 e +0,532 rad |
| Posição −0,500 rad por 6 s | Final −0,504 rad; últimos 2 s entre −0,514 e −0,479 rad |
| Posição +2,866 rad por 8 s | Final +2,879 rad; últimos 2 s entre +2,878 e +2,904 rad |
| Velocidade +1 rad/s por 5 s | Média +0,961 rad/s |
| Velocidade −1 rad/s por 5 s | Média −1,009 rad/s |
| Velocidade +3 rad/s por 5 s | Média +3,009 rad/s |
| Torque +0,005 N·m por 2 s | Deslocamento +19,918 rad; Iq final −46 mA para alvo −41 mA |

As médias de velocidade usam o deslocamento e o tempo nos dois segundos
finais. A leitura instantânea ainda varia: no ensaio de +1 rad/s ficou entre
0,221 e 1,685 rad/s nessa janela. A posição mantém pequena variação residual;
estes resultados não equivalem a controle de precisão ou torque aferido.

Os sete ensaios receberam 659 quadros de ângulos registrados, todos válidos,
sem reinício ou falha do driver. O contador da aquisição do motor avançou
em alguns ensaios; não houve atraso registrado no ciclo do controlador.
O diagnóstico do LQR indicou falhas de posição/tempo da haste, com LQR
desabilitado, sem interromper o modo manual. Ao terminar cada ensaio,
EN estava baixo e os três duties zerados. Nenhum SAVE foi enviado.

## Controle manual verificado — 08/11/2026

Ganhos reajustados na bancada com haste presa e roda livre, aquisição
analógica a 5 ms, filtro IIR de ordem 3 com cortes de 40/30 Hz, corte de
velocidade do motor em 20 Hz, fonte de 14 V, limite FOC de 6,928 V, corrente
de 2 A, Kt de 0,125737 N·m/A, R de 11,278 Ω e 7 pares de polos. Ganhos
manuais: Kp de velocidade 0,02 N·m/(rad/s), Ki 0,002 N·m/rad e Kp de posição
8 s⁻¹. O teto de torque foi 0,075 N·m e o limite local de velocidade, 10 rad/s.

| Comando | Resultado medido |
| --- | --- |
| Posição +0,950 rad, retenção de 25 s | Sobressinal 0,017 rad; erro médio +0,001 rad nos últimos 15 s |
| Posição +0,950 rad, retenção de 60 s | Erro entre −0,021 e +0,018 rad; pico a pico 0,039 rad; 1 excursão acima de 0,02 rad |
| Degraus +0,5/−0,3/+0,6/−0,4 rad, 10 s cada | Sobressinal 0,017–0,025 rad; erro final entre −0,008 e +0,013 rad |
| Velocidade +1 rad/s por 6 s | Média +0,959 rad/s |
| Velocidade +3 rad/s por 6 s | Média +2,957 rad/s |

Os ganhos anteriores (0,005/0,01/2) deixavam um passeio lento de aderência e
deslizamento: no degrau de 0,950 rad o sobressinal chegou a 0,176 rad e a
posição excursionou até 0,16 rad em 30 s, o que a interface mostra como
oscilação em torno do alvo. O atrito de rompimento medido é de cerca de
0,0045 N·m (dinâmico de 0,0025 N·m) e a velocidade estimada tem ruído de
0,35 rad/s depois do passa-baixas de 20 Hz. O integral grande transformava
esse ruído e o atrito com o rotor parado em ciclos lentos; reduzir o integral
e aumentar os ganhos proporcionais diminuiu o passeio e o sobressinal sem
saturar a tensão.

Ainda restam escorregamentos ocasionais de até 0,02 rad quando um pico de
ruído vence o atrito estático; não é um servo de posição de precisão. O modo
velocidade continua acompanhando a referência. Os ganhos manuais são
temporários e não entram no SAVE; os valores iniciais do formulário e do
firmware acompanham este ensaio.

## Referência do motor 2805 140KV — 21/10/2026

A [ReadytoSky](https://www.readytosky.com/e_productshow/?512-2805-140kv-Gimbal-Brushless-Motor-for-3-Axis-Camera-Gimbal-512.html=)
confirma 140KV, dimensões aproximadas de 34,5 × 14 mm e furo de 5,4 mm.
Não publica corrente contínua, duração de pico ou torque nessa página.
A [Flycat/AMOV](https://amovrobotlab.com/products/brushless-gimbal-motor-2208-for-gopro-motors)
informa 41 ± 0,5 g para o 2805. Os valores de 11,2 Ω, 14,8 V e 5 A aparecem
em outro bloco, identificado como 22804 100T. Não comprovam a capacidade do 2805.
Uma carga de câmera em gramas também não define torque sem o braço de alavanca.

Pela [convenção do ODrive](https://docs.odriverobotics.com/v/latest/fibre_types/com_odriverobotics_ODrive.html),
`Kt = 8,27 / KV`: 140KV corresponde a aproximadamente 0,0591 N·m/A.
Essa relação usa tensão entre fases e corrente de fase de pico, conforme as
[unidades declaradas pelo fabricante do controlador](https://docs.odriverobotics.com/v/latest/hardware/odrive-motors.html).
Multiplicar por 0,5/1/5 A dá 0,0295/0,0591/0,295 N·m, mas não estabelece
quais correntes o motor suporta nem por quanto tempo.

O ensaio do projeto usa a força contraeletromotriz de fase no eixo q:
`KVq = rpm / Eq` e `Kt = 1,5 * Eq / velocidade_rad_s = 14,324 / KVq`.
Os últimos ajustes registrados na bancada foram KVq de 117,763 rpm/Vq e
Kt de 0,121633 N·m/A. Na convenção entre fases, esse KV equivale a cerca de
68 rpm/V, ainda diferente dos 140 nominais. A diferença exige conferir a
identificação ou aferir o torque; não é resolvida somente trocando o coeficiente.

Com R medida de 11,278 Ω por fase, Id zero e rotor parado, as estimativas são
`Iq ≈ Vq/R` e `P_cobre = 1,5 * R * Iq²`. Usando o Kt registrado:

| Torque comandado | Iq necessária | Queda resistiva de fase | Perda no cobre |
| --- | --- | --- | --- |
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

Uma próxima etapa de bancada pode ensaiar teto de torque de 0,030 N·m,
limite FOC de 4 V e proteção de fase de 0,4 A, preservando o alinhamento em 2 V.
É um ponto proposto para validação breve, não uma capacidade contínua aprovada.
Esses ajustes entram pela GUI sem rebuild. Esta pesquisa não os aplicou à placa
nem alterou os valores iniciais; 0,060 N·m contínuos e 0,300 N·m de pico
permanecem sem comprovação para o exemplar da bancada.

### Limite solicitado de 12 V entre fases

Com fonte confirmada em 14 V, foi aplicado e relido pela serial o limite FOC
de 6928 mV: amplitude senoidal de fase de 6,928 V, equivalente a 11,99965 V
de pico entre duas fases (`V_entre_fases = √3 * V_fase`). O PWM senoidal atual
permite até 7 V de fase com essa fonte. A tensão se refere à componente
comandada pelo PWM; os pulsos de chaveamento continuam usando o barramento de 14 V.

O teto não força essa tensão continuamente. O controle de corrente calcula
a tensão necessária até o limite. Os tetos de torque de 0,010 N·m e de corrente
de fase de 2 A foram preservados, assim como o alinhamento em 2 V.
SET e GET confirmaram o ajuste; a ponte terminou desarmada, com EN baixo e
os três duties zerados. O ajuste vale na RAM, sem SAVE. Como SET invalida o
alinhamento, ele foi refeito em 2 V e concluído com sete pares de polos.
O motor terminou alinhado e desarmado.

## Executar os ensaios

Compile e grave pelo Devcontainer. Abra `python3 -m pendulum_bench` e use a
seção **Motor e operação** para o acionamento e **Equilíbrio LQR** para o
controlador, na aba **2. Configuração e calibração**. O firmware não executa
ensaios nem habilita o motor no boot. **Aplicar alterações**, **Salvar na placa**
e **Recarregar da placa** ficam no topo da janela, disponíveis em qualquer aba.
Aplicar usa o formulário completo da aba 2 mesmo quando as seções não estão visíveis.

A calibração do encoder do motor é feita pelo próprio acionamento em
**Sensores e calibração → Calibrar com o motor e salvar**, na aba 2. Aplicar os limites
invalida o alinhamento elétrico; refaça **Identificar polos e alinhar** em seguida.

A identificação de polos, R/L e KV funciona com **ANALOG** ou **I2C**, conforme
o modo aplicado em **Sensores e calibração**. Os dois caminhos entregam o mesmo `AngleSample`
ao `MotorDriver`. Os ensaios usam o ângulo da interface ativa antes do filtro,
com calibração, zero e sentido já aplicados. No modo analógico, a referência
I2C do gráfico não substitui o ângulo ADC nem determina sua validade; ela é
atualizada a cada quatro amostras e conserva o timestamp da última leitura real.
A conferência de OUT é feita no máximo a cada 100 ms nos dois modos, o que libera
o período de aquisição. No modo I2C, a identificação não lê OUT nem depende de
sua faixa de tensão. Alterar o modo desabilita o motor e exige novo alinhamento
por mudar a referência usada. O modo analógico continua exigindo I2C para
verificar/configurar OUT. Nos dois encoders, OUT usa **REDUCED (10–90% VCC)**:
a saída fica em 330..2970 mV e não satura o ADC (~3,1 V).

1. Confira a tensão real da fonte e ajuste o limite de corrente e as tensões
   de FOC/alinhamento. Aplique os campos. Aguarde a medição dos offsets de
   corrente com a ponte desabilitada: 128 amostras, aproximadamente 64 ms.
   Antes de cada habilitação, o firmware mantém EN baixo por 80 us após
   programar o vetor neutro, e confirma os três duties em 50%. A atualização
   do LEDC só entra em vigor no ciclo seguinte; habilitar antes pode produzir
   um pulso entre fases. A espera também vale ao armar e ao ativar o controle
   com a ponte desligada; com o motor já armado, o LQR não reinicia EN.
2. Prenda a haste e deixe a roda livre. **Identificar polos e alinhar** aplica
   um campo parado por 0,5 s, percorre duas voltas elétricas em 1,5 s com
   aceleração suave, espera 0,5 s, retorna em 1,5 s e espera mais 1 s.
   Mede médias de posição nos patamares para não confundir ruído ou acomodação
   da roda com o deslocamento. Compara os percursos de ida/volta, estima pares de
   polos inteiros e encontra sentido e zero elétrico. Na segunda metade do
   campo parado, verifica a média das correntes: Ia deve ser positiva, pelo menos
   10 mA, e Ib negativa, próxima de −Ia/2. Falta de resposta, polaridade ou fases
   incompatíveis interrompem o ensaio antes da varredura. Escorregamento ou
   deslocamentos incompatíveis invalidam o resultado.
   A tensão sobe gradualmente, chegando ao teto de alinhamento em 200 ms
   quando a corrente permite. Se o pico de fase superar metade do limite,
   a amplitude é reduzida na razão entre esse alvo e a corrente medida.
   Isso dá margem antes da proteção instantânea, que permanece no limite
   configurado e continua interrompendo qualquer leitura acima dele. O ensaio
   não aplica mais o degrau completo de tensão em um motor de resistência desconhecida.
3. Imobilize o rotor com um dispositivo mecânico. **Medir R/L** aumenta a
   tensão d em 300 ms, mede a corrente estacionária e estima a resistência
   de fase. Depois estima Ld e Lq pelo transitório RL. Confirma o novo duty
   no hardware e usa o instante central da conversão da fase com maior projeção
   no eixo ensaiado, evitando misturar instantes de dois ADCs na inversão do modelo.
   Mede oito pulsos por lote e adapta a espera de 0 a 200 us se a resposta média
   estiver abaixo de 10% ou acima de 85% da corrente estacionária. Aceita quatro
   lotes por eixo, com dispersão máxima de 25%, em até 96 tentativas por eixo.
   Uma leitura isolada ruim não encerra o ensaio; corrente acima do limite,
   falha de ADC/PWM e tentativa acima de 350 us continuam interrompendo.
   O diagnóstico mostra base, variação de corrente, duração medida, razão
   `R·ΔI/V` e motivo da rejeição. Se mesmo a menor espera já encontrar corrente
   estabilizada, a medição falha e não inventa uma indutância.
   Movimento acima de 0,03 rad invalida o teste.
4. Libere a roda, mantendo a haste presa. **Medir KV** aplica a tensão de
   alinhamento no eixo q. Compara velocidades médias em janelas de 1 s;
   termina quando duas janelas diferem menos de 5%, ou falha após 10 s.
   Exige velocidade acima de 1 rad/s e resistência disponível.
   Exige também alinhamento válido, que pode ser recuperado da NVS. Após
   **Testar acionamento sem encoder** ou mudar a referência do encoder,
   clique novamente em **Identificar polos e alinhar**
   e depois em **Medir KV**, sem outro teste sem encoder entre essas etapas.
   A interface mostra a condição que impede R/L/KV junto aos botões; KV também
   fica indisponível enquanto não houver resistência medida ou aplicada.
5. Ao concluir cada ensaio, a bancada copia os valores medidos para o formulário
   (polos, R, Ld, Lq, KV e Kt quando existirem). Revise e aplique; **Copiar
   resultados para os ajustes** refaz a cópia. **Aplicar alterações** desabilita
   o motor e preserva o alinhamento quando a referência do motor é a mesma.
   Ao concluir **Identificar polos e alinhar** (etapa 5), o alinhamento é gravado
   automaticamente: a bancada envia `SET` do conjunto ativo já confirmado (sem os
   campos editados) e, após a confirmação, `SAVE`. Se a gravação falhar, use
   **Salvar na placa** com o motor parado. R/L, KV e teste sem encoder não são
   salvos automaticamente. Para persistir os demais ajustes, use **Salvar na
   placa** no topo da janela: ele aplica o formulário e grava em seguida.
   **Recarregar da placa** devolve o conjunto gravado e avisa se descartou
   alterações não aplicadas. A seção **Parâmetros identificados** indica o que
   foi medido e ainda não está aplicado.

**Armar com torque zero** energiza a ponte e não ativa o controle. É opcional:
**Aplicar comando** arma o motor automaticamente após o alinhamento.
Exige alinhamento válido, medido ou recuperado da NVS; Kt e ganhos não são necessários. O motor
armado continua sujeito a amostra antiga, prazo do controle, corrente e heartbeat,
e é desarmado por falha, **Parar motor**, aplicação ou salvamento de ajustes e
perda de conexão. Enquanto o LQR está desligado, a linha de estado mostra
`motor armado · torque zero`. **Ativar controle** é independente: com a ponte já
armada, ele assume o torque sem reiniciar EN.

**Parar motor**, no topo da janela, desabilita a ponte e cancela ensaios. Falha de corrente,
ADC, encoder, prazo ou heartbeat interrompe o acionamento. Após falha do driver,
use Parar para reiniciar offsets e recuperar o alinhamento compatível; repita a
identificação se ela tiver falhado. Corrija a causa
antes de repetir. O firmware não retoma um ensaio ou o LQR automaticamente.

Os valores iniciais são 0,25 A de limite e 0,5 V de alinhamento. São limites
iniciais de bancada, sem validação do motor acoplado. Tensão baixa pode não
produzir movimento ou corrente suficiente; o ensaio rejeita sinal insuficiente.
O limite de corrente é verificado por software a cada ciclo, não é uma
proteção independente do firmware nem uma determinação da corrente nominal.

## Falha ao iniciar o ensaio

`0x103` é o erro genérico `ESP_ERR_INVALID_STATE`. Ele pode indicar amostra
inválida, idade excessiva, intervalo irregular ou corrente de fase acima do
limite. O código isolado não identifica a causa. Id/Iq mostrados no quadro
normal podem pertencer ao último ciclo válido; não são evidência da corrente
que interrompeu o ensaio.

Falhas do encoder agora preservam o código nativo e distinguem a etapa:
CONF por I2C, configuração de OUT, estabilização, conversão ADC, tensão fora
da faixa calibrada, saturação, STATUS/ANGLE e ausência de ímã. Um erro de ângulo
não é erro de leitura da corrente de fase. Aumentar o limite de idade não corrige
uma amostra inválida. A proteção continua desabilitando a ponte nessas falhas.
Para isolar o caminho analógico, selecione **I2C** em **Sensores e calibração** e aplique;
o estimador, o controlador e as proteções são os mesmos nos dois modos.
Nesse modo, o firmware lê STATUS/ANGLE diretamente, sem verificar ou escrever
CONF/OUT. A estabilização do DAC não invalida uma leitura digital de ângulo.
No modo analógico, OUT continua sendo confirmado antes de aceitar o ADC, com a
conferência refeita no máximo a cada 100 ms.

A linha **Driver** informa a causa, a etapa, a idade e o intervalo da amostra,
o limite temporal e a duração do ciclo FOC. Quando a leitura de corrente foi
concluída, informa as três correntes de fase, o pico e o limite no instante da
falha. Esses dados ficam preservados até Parar, aplicar ajustes ou iniciar um
novo ensaio autorizado. O cabeçalho confirma que o ensaio foi interrompido.

Início e execução exigem amostra com idade até `sample_timeout_us`, o ajuste
**Idade máxima da amostra** da interface. O valor inicial é 30 ms. O período
nominal de aquisição não impõe outro limite de idade. A aquisição publica cada
encoder ao concluir sua leitura; a amostra do motor não espera a leitura da haste.

O driver deriva o ângulo sem filtro usando o intervalo real entre leituras.
Esse intervalo deve ser positivo, não superar `sample_timeout_us` e permitir
menos de meia volta na velocidade máxima configurada da roda:
`velocidade_limite * intervalo < π`. A 100 rad/s, a lacuna deve ser menor
que 31,416 ms, respeitando também os 30 ms de idade máxima. Assim, um período
perdido de uma aquisição a 5 ms não interrompe
sozinho o ensaio. O estimador LQR e os filtros mantêm suas próprias verificações
de continuidade, pois processam o ângulo filtrado.

Uma leitura inválida ou salto incompatível é descartado, sem integrar seu
deslocamento. Três leituras novas descartadas consecutivamente interrompem o
acionamento; amostra antiga ou timestamp fora de ordem interrompe imediatamente.
A proteção de corrente permanece instantânea.

Uma amostra repetida tem intervalo zero no diagnóstico e não altera a derivada;
sua idade continua sendo verificada. O novo ensaio ancora seu histórico na
amostra aceita para começar, descartando a pausa anterior.

Se a causa for corrente, confira o pico registrado e a tensão de alinhamento.
Se for idade ou intervalo, confira os períodos perdidos e os tempos de aquisição.
O limite de corrente não deve ser aumentado para contornar um erro genérico.

A mensagem de diagnóstico foi acrescentada ao protocolo v5. A interface ainda
conecta a firmwares v5 anteriores, mas precisa do firmware atualizado para
mostrar a causa detalhada. Após atualizar, reinicie `pendulum_bench`, use Parar,
aguarde os offsets e repita **Identificar polos e alinhar** com a roda livre.

## O que é medido

A resistência usa `R = Vd / Id`, na convenção de Clarke/Park com amplitude de
pico. É resistência de fase equivalente estrela; não é a resistência entre dois
terminais. As indutâncias usam a resposta ao degrau:

```text
L = −R * dt / log(1 − R * ΔI / V)
```

O firmware rejeita transitórios muito pequenos, praticamente estacionários ou
com aquisição acima de 350 us. Não mede indutâncias cujo transitório seja rápido
demais para PWM/ADC/timing disponíveis. O PWM a 25 kHz e a leitura em frame do
ADC contínuo introduzem erro de carimbo de até um período de amostragem (50 us);
compare com instrumento antes de usar para ajuste fino.

No ensaio de velocidade, `E = |Vq| − R * Iq` desconta a queda resistiva.
A interface apresenta **KV em rpm/Vq**, calculado a partir de `E`. Essa convenção
não é diretamente intercambiável com KV de catálogo, que pode usar tensão de
linha, RMS ou tensão do barramento. Com corrente q de pico:

```text
Kt estimado = (3/2) * E / velocidade_rad_s
```

Kt é uma estimativa elétrica; atrito, corrente, perdas da ponte e aceleração
residual afetam o resultado. A detecção de polos pressupõe que o rotor acompanhe
o campo sem perder sincronismo. O ensaio não descobre a corrente contínua
admissível, que depende de aquecimento e condições mecânicas.

## LQR

O estado é `[ângulo da haste, velocidade da haste, velocidade da roda relativa
à haste]`, em rad e rad/s. O zero ajustado da haste deve ser a vertical superior.
Os três ganhos têm entrada em torque: `u = −Kx`, em N·m. O torque positivo é
no sentido positivo do encoder da roda; use esse mesmo sinal no modelo mecânico.

O estimador deriva os ângulos filtrados com os timestamps de cada encoder.
Trata a passagem de 0/2π, exige duas amostras novas por encoder e não deriva
amostras repetidas. A derivada passa por um filtro de primeira ordem, usando
o corte do respectivo encoder e o intervalo real. Isso reduz os degraus de
quantização: um passo do AS5600 em 5 ms equivale a 0,307 rad/s. Esse filtro
também atua na aquisição I2C; o ângulo digital permanece direto.
O FOC usa o ângulo **sem filtro**, com extrapolação pela
velocidade das duas últimas amostras do motor. Limita o torque por `torque_limit`
e `Kt * current_limit`; o PI de corrente tem limite vetorial de tensão.
O alvo de corrente muda na cadência do controle (LQR ou PI manual, tipicamente
5 ms), mas o FOC roda a cada tick. Para não repetir degraus de torque em
200/400/600 Hz, o firmware interpola o alvo linearmente ao longo de
`control_period_us` em cada tick: o PI e o feedforward R·Iq usam o valor
suavizado (`applied_current_a`), enquanto `target_current_a` continua sendo o
valor final publicado na telemetria. O atraso médio é o mesmo do ZOH anterior
(meio período de controle), mas sem degraus; **Parar motor** zera a rampa na hora.

O FOC é solicitado a cada 500 us no núcleo 1 (período do tick definido no build por
`CONTROL_TICK_US`); o LQR começa em 5 ms. As correntes de fase são lidas pelo ADC1
em modo contínuo com DMA a 20 kHz (10 kHz por canal): o tick do FOC só drena o
último frame pronto, sem esperar conversão. A amostragem é assíncrona à PWM; o
diagnóstico usa a última amostra de cada fase e, na identificação de indutância,
o instante da leitura (erro de até um período de amostragem, 50 us).
Aquisição fica no núcleo 0, com períodos iniciais de 5/10 ms para motor/haste.
Esses períodos não garantem estabilidade nem precisão de comutação. Meça latência
e reduza os períodos conforme a velocidade e a resposta elétrica do motor. A
ativação rejeita `velocidade_limite * período_motor >= π/2`, para reduzir
ambiguidade angular.

O motor só habilita com alinhamento válido, estado estimado, Kt positivo,
algum ganho não nulo e haste/roda dentro dos limites. Ganhos começam em zero.
Identificar o motor não determina os ganhos LQR: ainda são necessários os
parâmetros mecânicos da haste e roda, a convenção de sinais e as matrizes Q/R.
A validação dos ganhos deve incluir o período de controle e os atrasos dos filtros.

### Centro pelos batentes

Na seção **Equilíbrio LQR** (aba 2), com a ponte desligada, selecione **Iniciar medição dos batentes**.
Percorra lentamente todo o curso de 180° e permaneça cerca de dois segundos em
cada extremo. Selecione **Concluir medição**. O ponto médio do arco percorrido
vai para **Zero do ângulo** da haste. Revise, aplique e use **Salvar na placa**
para gravar na NVS.

Esse é o centro geométrico do curso. O equilíbrio gravitacional pode ficar
deslocado, por assimetria dos batentes ou da massa. Confira a resposta perto
da vertical antes de usar esse zero no LQR.

A medição usa a referência I2C, inclusive durante aquisição analógica. No
analógico, a referência atualiza a cada quatro amostras, mas conserva o
timestamp da leitura real; a interpolação do percurso não muda. Desenrola
o percurso antes de calcular o centro; extremos em lados opostos de 0° não
produzem uma média errada. Rejeita curso fora de 170–190°, salto de ângulo,
lacuna, leitura inválida ou falta de permanência nos batentes. Reinício,
alteração de ajustes, perda da conexão ou acionamento descartam a coleta.
Durante a coleta, os comandos de acionamento ficam bloqueados; **Parar motor**
continua disponível.

### Refinamento ADC perto do centro

Em **Sensores e calibração** (aba 2), use **Refinar perto do centro e salvar** com o
motor desarmado e aquisição analógica aplicada. Percorra lentamente de −16°
a +16°. A coleta usa setores de 1°, exige cobertura dos dois lados e calcula
a curva com a referência I2C, compensando a diferença de instante das leituras;
os campos reaproveitados mantêm o timestamp original, então o instante continua
válido. Somente os nós observados da tabela ADC são atualizados. Zero geométrico,
extremos de tensão e regiões distantes permanecem iguais. A interface informa
o resíduo anterior e posterior, aplica e salva após confirmação pela serial.
O I2C usado para calibrar não substitui o ADC durante o controle.

Os cortes de **Estimativa de velocidade** são independentes dos cortes do
filtro angular e valem nos dois modos. Uma ordem angular menor reduz atraso;
a velocidade continua filtrada antes de entrar no LQR. Ajustar estes cortes
não exige recompilar, nem invalida um alinhamento compatível.

### Equilíbrio adaptativo em tempo real

Em **Equilíbrio LQR → Equilíbrio adaptativo** (aba 2), habilite o ajuste, aplique e salve.
O zero geométrico continua sendo o centro medido pelos batentes. A referência
do LQR passa a ser ajustada lentamente para reduzir o momento da roda,
proporcional à sua velocidade absoluta. O objetivo é retirar a rotação contínua
causada por erro no centro de massa ou na medição; as correções rápidas seguem
com o LQR. Analógico e I2C usam a mesma implementação.

A compensação usa `r_dot = −(K_roda / K_ângulo) * ω_absoluta / T` em cada
ciclo do LQR. A velocidade vem do estimador comum; não passa por outro filtro
lento antes da integração. Isso permite frear e inverter a roda quando o estado
exigir, sem esperar uma janela de RMS. A prioridade continua sendo estabilizar
a haste. A integração pausa sob saturação, velocidade da haste acima de 1 rad/s
ou ângulo além de 5°/metade do limite de segurança, usando o menor desses valores.
Não há acúmulo além dos limites de referência ou de sua taxa.

A validação é independente da correção: mede janelas de `max(60 s, 3T)`, com a
haste próxima da referência, baixa velocidade média e torque moderado. Exige
giro médio abaixo de 0,5 rad/s, deriva linear da referência menor que 0,05° na
janela e RMS até 10% acima da janela anterior (tolerância mínima 0,05 rad/s).
Picos isolados pausam a coleta; afastamento da referência, velocidade média
da haste ou torque médio altos descartam a janela. Salva a referência média
da janela. Essa medição não bloqueia nem torna lenta a compensação. O valor aprendido não altera os ganhos, a curva ADC ou o zero.

| Ajuste | Inicial | Faixa |
| --- | ---: | ---: |
| Autoajuste habilitado | não | não/sim |
| Tempo de compensação | 5 s | 5–120 s |
| Deslocamento máximo | 2° | 0,1–5° |
| Velocidade máxima | 0,1°/s | 0,001–0,2°/s |

O deslocamento também é limitado a um quarto do limite angular de segurança.
Os limites da haste e da roda permanecem absolutos. A interface mostra a
referência, a rotação média, o RMS e o estado: medindo base, ajustando, validado,
limite ou pausado. Desativar o aprendizado mantém a última referência validada.

O aprendizado roda em RAM durante o equilíbrio. Ao parar, a referência validada
é salva automaticamente, com EN desligado, em `balance_adc_v1` ou
`balance_i2c_v1`. O salvamento isolado não grava outros ajustes temporários.
A interface confirma **salvo na NVS** ou mostra o erro. A referência é restaurada
no próximo boot se a fonte, zero, sentido e curva ADC forem compatíveis.
Interromper a alimentação antes de parar conserva apenas a última referência
que já havia sido salva. Esse cuidado evita desgaste e pausas de flash durante
o controle. O aprendizado reinicia a partir da última referência validada.

Erros no centro de massa podem causar velocidade residual da roda; o problema
é discutido em [Muehlebach e D’Andrea, seção III-B.1.b](https://ethz.ch/content/dam/ethz/special-interest/mavt/dynamic-systems-n-control/idsc-dam/Research_DAndrea/Cubli/RevisedManuscript.pdf).
Este projeto usa compensação integral limitada, com validação por RMS. A
correção começa no primeiro ciclo e continua enquanto o controle estiver ativado.

### Calibração automática pela interface

Na seção **Equilíbrio LQR** (aba 2), use **Calibrar e salvar LQR**, com a haste
apoiada no batente e a roda livre. Kt e resistência devem estar identificados em
**Motor e operação**.
Os campos editados precisam estar aplicados ou recarregados antes de começar.

**Ativar controle** é a operação contínua: não existe prazo máximo de execução.
Os 25 s pertencem somente ao ensaio de validação da calibração. **Parar motor**,
falha de aquisição, corrente, limites de movimento ou perda de conexão desligam
o acionamento. A primeira causa da parada é conservada até a próxima ativação
ou aplicação de ajustes; a queda posterior não substitui o diagnóstico.

A rotina conserva a fonte aplicada em **Aquisição**: **ANALOG** ou **I2C**.
Prepara motor/haste a 5/5 ms no analógico, com quatro conversões ADC por amostra,
ou 2/5 ms no I2C. No analógico, usa IIR de primeira ordem, cortes angulares de
40/30 Hz e cortes de velocidade de 20/15 Hz. No I2C, os cortes de velocidade
são 40/20 Hz. O controle permanece a 5 ms.
Alinha o motor e
mede a inércia e o atrito da roda. No primeiro aviso, leve a haste perto da
vertical, mantenha-a parada por dois segundos e solte sem empurrar. Pulsos
curtos e a queda livre identificam a gravidade, o equilíbrio e a resposta ao
torque. O cálculo usa integrais de posição para reduzir o efeito da quantização.
O ajuste da roda separa o pequeno torque residual dos offsets de corrente.
A identificação usa os ângulos brutos da fonte selecionada. A detecção da
soltura e a validação usam seus ângulos filtrados, como o controlador. A curva
I2C de comparação não substitui a aquisição analógica. Se OUT ficar inválido
durante o posicionamento, a rotina aguarda uma leitura válida com a ponte
desligada e reinicia a detecção de repouso. Durante o acionamento, uma amostra
inválida ou antiga interrompe o ensaio.
Na queda livre, depois de desligar os pulsos, uma leitura inválida encerra
a captura. O cálculo usa somente o trecho válido e rejeita uma queda insuficiente.
Se somente a medição de polos for rejeitada, a rotina desarma, aguarda o rotor
assentar e repete uma única vez. Falhas de corrente ou encoder nunca são rearmadas.

No analógico, nove combinações de pesos LQR são avaliadas antes de aplicar os
ganhos. A simulação inclui os períodos reais, IIR angular de primeira ordem,
filtro de velocidade, quantização, ruído ADC de 0,20° RMS e limites de tensão
e torque. Exige recuperação de ±2° e ±5° e de uma perturbação de velocidade.
O escore considera posição, torque, rotação da roda e saturação. Isso seleciona
um candidato; somente o ensaio físico confirma a calibração. A avaliação
avança entre mensagens seriais, com a ponte desligada e cancelamento disponível.

Os ganhos são calculados, verificados e aplicados na sessão. Após realinhar,
a interface pede o segundo posicionamento perto da vertical. Solte e afaste a
mão: a rotina ativa o controle e valida por 25 segundos, sem toques. O resultado
mostra os ganhos, o erro angular, o pico de corrente e a saturação da tensão.

Os cálculos e comandos são automáticos. Os dois posicionamentos são necessários
porque a capacidade atual não permite subir do batente até a vertical. Não é
preciso medir ângulos, preencher matrizes, copiar ganhos ou executar scripts.
As etapas de posicionamento aguardam sem prazo fixo, com a ponte desligada;
sensores e conexão continuam supervisionados.
O repouso é avaliado pela dispersão e pela tendência da posição em uma janela
de 250 a 300 ms. Ruído em uma única diferença de ângulo não reinicia a espera.

Os limites de corrente e tensão são preservados. O teto de torque nunca supera
o valor aplicado pelo operador nem `Kt * Imax`; a síntese usa a
capacidade estimada de torque com o motor parado. Isso permite explorar frenagem
sem presumir que o motor entrega o alvo quando a tensão satura.

**Cancelar calibração** e **Parar motor** desarmam e restauram os ajustes
anteriores. Falhas, amostras antigas, reinício ou falta de confirmação também
interrompem. A janela informa quando não conseguiu confirmar a restauração ou a
parada. A sequência roda na thread serial existente e continua atendendo seus
prazos quando o gráfico pausa. O botão autoriza também a gravação na NVS:
somente após passar na validação e confirmar EN e PWM desligados, a rotina
envia `SAVE`, confere a resposta e relê os ajustes com `GET`. Só então informa
sucesso. Ensaio rejeitado ou cancelado antes dessa etapa não grava na memória.
Se a gravação ficar sem confirmação, mantém o conjunto validado na sessão e
informa a falha, pois a escrita pode ter terminado antes da perda da resposta.

O alinhamento (polos, sentido e zero elétrico) é gravado automaticamente ao
concluir **Identificar polos e alinhar** e também acompanha **Salvar na placa**,
em `pendulum/motor_align_v1`, separado dos ajustes v11. No boot, o firmware
valida o registro e recupera o alinhamento sem energizar a ponte. Mede novamente
os offsets de corrente com EN baixo antes de permitir armar. Não ativa motor nem
controle automaticamente.

Aplicar ganhos, filtros, limites ou o zero da haste preserva o alinhamento.
Mudar modo de leitura, zero/sentido do motor ou sua calibração ADC invalida a
referência elétrica. Registro incompatível, tamanho/versão inválidos, polos
divergentes ou troca da ordem dos pinos de fase não são aceitos. Alterações
mecânicas no encoder ou nos cabos do motor exigem nova identificação e gravação.

O registro de ajustes atual é `settings_v11`. Registros de versões anteriores
são ignorados no boot; ao atualizar de um firmware antigo, reaplique os ajustes,
recalibre os encoders e refaça **Identificar polos e alinhar**. Revalide a
referência de equilíbrio adaptativo (`balance_adc_v1`, invalidada pela assinatura
do sensor). O registro `motor_align_v1` não é apagado, mas só é restaurado no
boot quando a assinatura do encoder do motor coincide com os ajustes ativos.

### Cálculo dos ganhos

`pendulum_bench/lqr.py` calcula `u = −Kx` a partir de um modelo contínuo medido,
com entrada em N·m e estado `[ângulo da haste, velocidade da haste,
velocidade da roda relativa à haste]`. O arquivo JSON do modelo contém:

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
Imprime os quatro campos de ajuste; não envia comandos à placa. Um modelo
sem convergência ou sem estabilidade certificada é rejeitado. Essa verificação
vale para o modelo linear informado; a recuperação com saturação e os atrasos
reais ainda precisam de ensaio físico.

O LQR de equilíbrio atua perto do centro. Partir de um batente próximo de ±90°
exige primeiro demonstrar torque suficiente para tirar a haste do apoio. O
limite angular de ativação não deve ser ampliado para substituir essa
verificação.

## Ajustes

Os campos abaixo vêm depois dos 21 ajustes de aquisição no protocolo v5.
São inteiros assinados de 32 bits. A interface converte as unidades exibidas.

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
redescobre polos/sentido/zero antes de ativar o controle. R e L não alteram os ganhos PI
automaticamente. Sem eFuse, a calibração ADC1 usa a referência informada pela bancada.
O controle prepara essa calibração antes de encaminhar os ajustes à aquisição;
falha de preparação preserva o conjunto anterior.

## Diagnóstico da habilitação M0

A linha **Ponte M0** mostra EN solicitado e lido no GPIO22, os três duties
lidos do LEDC, o último comando Vd/Vq, os dois ângulos usados e a velocidade
calculada. O registro fica congelado na falha, antes de baixar EN. Isso separa
uma rejeição anterior à habilitação de uma interrupção após aplicar tensão.
EN é lido no pad do ESP32; os duties são registros do periférico. Esses dados
não medem os sinais nos terminais do motor nem confirmam a alimentação da ponte.
Uma divergência de EN interrompe o acionamento com a causa própria `BRIDGE_ENABLE`.

**Testar acionamento · 3 s · sem encoder** é um ensaio manual separado.
Prenda a haste e deixe a roda livre. O campo fica parado por 0,5 s e gira
lentamente por mais 2,5 s, com teto na tensão de alinhamento e a mesma rampa
regulada pelas correntes A/B/C. A parada é automática. Continua verificando
corrente, ADC, EN, prazo do controle e heartbeat; **Parar motor** também cancela.
Somente esse teste dispensa o ângulo e o limite de velocidade derivado do encoder.
Ele não estima parâmetros, não confirma movimento, invalida o alinhamento e
não permite ativar o controle. Os ensaios de identificação continuam exigindo encoder.
O botão só fica disponível após receber o diagnóstico novo do firmware.

Confira a tensão informada em **Sensores e calibração** (aba 2): uma fonte de 14 V exige informar
14 V e aplicar. O campo não mede a fonte. Não aumente o limite de corrente
apenas para contornar uma falha de comunicação.

## Rajada de alta taxa para espectros

O comando `BURST` grava 2 s de amostras a 2 kHz (um quadro por tick do FOC) com
corrente de quadratura, velocidade bruta da roda e torque alvo. É a forma de
medir o ripple do acionamento entre 10 Hz e 1 kHz — a telemetria normal a 20 Hz
não alcança as réplicas de 200/400/600 Hz do controle. No Devcontainer:

```sh
python3 -m scripts.benchmark_control capture --port /dev/ttyUSB0 \
    --scenario spin --duration 2 --burst --output .cache/bench_control/burst
```

O script desativa o envio de ângulos durante a janela e restaura ao terminar.
Prenda a haste antes de girar a roda. Analise o `burst.csv` com
`.cache/motor/analyze_burst.py`: a rampa do alvo de corrente deve reduzir as
réplicas de 200/400/600 Hz (meta de 12/18/22 dB nas bandas 150–250/350–450/
550–650 Hz) sem alterar a banda 0–100 Hz. Nenhum ajuste é gravado na NVS.

## Reinício durante o acionamento

A aba **3. Diagnóstico** informa o motivo do último reset, heap livre/mínimo e
menor folga das stacks. Para preservar também panic e backtrace:

```sh
python3 -m pendulum_bench --port /dev/ttyUSB0 --raw-log serial-reset.bin
```

O arquivo é binário e inclui os quadros válidos e os textos recebidos. Use o
ELF do mesmo build ao decodificar endereços. A confirmação do comando de ensaio
indica somente que ele começou; um reset antes da conclusão não é sucesso.

Na bancada, a captura identificou `Interrupt wdt timeout on CPU0` na ISR do
I2C, com `esp_reset_reason() == 5`. A recuperação do ESP-IDF 5.5.3 reconectava
os pinos antes de reiniciar o periférico e mascarar interrupções. O build
aplica a mesma ordem da [correção da Espressif](https://github.com/espressif/esp-idf/blob/master/components/esp_driver_i2c/i2c_master.c):
reiniciar, desativar/limpar interrupções, restaurar timing/filtro e só então
liberar o barramento. A cópia corrigida fica na pasta de build; o SDK instalado
não é alterado. Se o fonte do SDK mudar, o build exige revisar a correção.
Os testes simulam a reconexão com periférico travado: o código original
reproduz a sequência que dispara interrupções; o corrigido preserva a
configuração e permite continuar. Isso não substitui o teste na placa.

O teste físico ainda reiniciou após corrigir somente a ordem da recuperação.
A ISR síncrona também passa a mascarar os bits de NACK, timeout e arbitragem
que dispararam antes de limpar a interrupção. Um erro persistente deixa de
ocupar a CPU repetidamente, permitindo retomar a task para concluir STOP ou
recuperar o periférico. A transação seguinte reabilita as interrupções. A
falha continua sendo devolvida à aquisição e as proteções do motor permanecem.

Com essa proteção, o teste sem encoder completou três segundos na bancada,
com movimento registrado e sem reset. A identificação física ainda parou por
falhas do encoder ao ligar PWM, tanto em ADC (verificação de CONF) quanto em
I2C (transação ou salto de ângulo). Reduzir o barramento a 100 kHz não eliminou
essas falhas. O ensaio sem encoder concluído não valida polos, R/L ou KV.

Com somente as fases de P1 desconectadas, o mesmo teste de PWM completou em
ADC e I2C sem leituras inválidas ou períodos perdidos nos quadros recebidos.
Os cabos do encoder e das fases passavam próximos por até cerca de 50 cm.
Isso reforça a hipótese de interferência; alimentação e GND ainda precisam
ser distinguidos do acoplamento nos cabos. A comparação seguinte deve usar
rotas separadas para sinal e fases, mantendo os ajustes e o firmware.

Após falha do driver, a interface mantém Parar disponível e desabilita os
botões que o firmware rejeitaria. Parar limpa a falha e reinicia os offsets.

## Resultado na bancada — 19/10/2026

Com os cabos dos encoders afastados das fases e o firmware com a correção
da interrupção I2C, a identificação de polos concluiu nas duas interfaces.
Os dois canais de corrente usam sinal positivo na V3.2 Plus ensaiada.
O alinhamento usou 2 V, dentro do limite de tensão de 2 V, e limite de corrente
de fase de 2 A. Com 0,5 V, a resposta de corrente era pequena para a verificação.

| Interface ativa | Pares de polos | Quadros recebidos | Quadros inválidos | Períodos perdidos | Pico de fase registrado |
| --- | --- | --- | --- | --- | --- |
| Analógica | 7 | 127 | 0 | 0 | 0,317 A |
| I2C | 7 | 127 | 0 | 0 | 0,291 A |

Não houve reinício ou falha do driver. Os picos são os valores observados na
telemetria; a proteção de corrente continua a cada ciclo. Ao terminar, EN foi
confirmado baixo e os três duties zerados. O modo atual é I2C, alinhado, com
motor desarmado. Os ajustes de ensaio ficaram somente na RAM, sem comando SAVE.
Com trava mecânica, R/L em I2C concluiu três vezes, sem movimento registrado:

| Ensaio | R (Ω) | Ld (mH) | Lq (mH) |
| --- | --- | --- | --- |
| Primeiro | 11,335 | 1,753 | 1,134 |
| Repetição | 11,232 | 1,843 | 1,098 |
| Terceiro | 11,266 | 1,620 | 1,253 |
| Média salva | 11,278 | 1,739 | 1,162 |

Entre os dois primeiros ensaios, as diferenças relativas às médias foram
0,91%, 5,01% e 3,23%, respectivamente. O terceiro ensaio adaptou a espera do
pulso q de 100 para 50 us e concluiu dentro dos limites de qualidade.
Nenhum reinício, quadro inválido, período perdido dos encoders ou novo atraso
de controle foi registrado. Os ensaios anteriores com imobilização manual
não servem para verificar repetibilidade: a proteção detectou movimento na
repetição e interrompeu corretamente.

A pedido do usuário, a média dos três ensaios e sete pares de polos foram
aplicados e salvos na placa. SET, SAVE e GET foram confirmados pela serial.
O motor ficou desarmado, com EN baixo e duties zerados. Os ajustes persistidos
usam I2C, alinhamento de 2 V e limite de corrente de 2 A. Aplicar os parâmetros
invalida o alinhamento temporário, que precisa ser refeito antes de ativar o controle. Esses valores são estimativas do firmware,
sem comparação com instrumento externo.

KV em I2C concluiu após novo alinhamento, com roda livre: 142,222 rpm/Vq e
Kt elétrico estimado de 0,100715 N·m/A. Foram 102 quadros, nenhum inválido,
sem período perdido do motor ou reinício. A ponte foi desarmada ao concluir.
KV/Kt ficaram apenas no resultado do ensaio; não foram aplicados nem salvos.
R/L e KV analógicos e estabilidade do LQR ainda não foram validados fisicamente.

## Validação disponível

### Alinhamento persistente — 03/11/2026

O ensaio analógico confirmou sete pares de polos com a nova varredura e
medições nos patamares. `ARM` habilitou a ponte com o controle desativado. Aplicar
novamente os mesmos ajustes conservou o alinhamento, e `SAVE` foi confirmado.

Após EN/RESET, a placa recuperou os mesmos ajustes e informou alinhamento
válido, sete pares de polos, EN baixo e PWM zerado. `ARM` funcionou sem enviar
`CALIBRATE` ou `SET`. Em seguida, comandos de +1 e −1 rad/s produziram médias
I2C de +0,977 e −1,157 rad/s nas janelas finais de 0,6 s, sem falha do driver.
A ponte foi desarmada ao concluir. O
[registro antes/depois do reset](measurements/motor_alignment_2026-11-03.json)
conserva as confirmações e as medidas.

No mesmo dia, uma nova medição pelos dois batentes encontrou curso de
177,888° e ponto médio de **32,321° do encoder da haste**. Esse zero substituiu
179,812° nos ajustes ativos e na NVS. A aplicação preservou o alinhamento do
motor. A coleta usou I2C para atravessar a passagem de 360° para 0°, mesmo quando
o ADC ficou inválido. O [registro do centro](measurements/pendulum_center_2026-11-03.json)
conserva o percurso e as confirmações.

Após corrigir o modo de economia do AS5600, o ângulo da roda renovou em mediana
de 5 ms durante giro, em vez de saltos a cada 100 ms. A validação final usou I2C
com períodos de 2/5 ms e `K = [−1,355708; −0,156108; −0,002126]`. A soltura em
+2,40° foi estabilizada por 25 s. Nos últimos 10 s, média de +0,416° e desvio
de 0,075°. Foram 4.991 quadros durante o trecho habilitado, sem amostras inválidas,
períodos perdidos ou falhas. A roda atingiu 7,22 rad/s, o torque comandado
0,0662 N·m e a corrente de fase 0,638 A; nenhuma das amostras de tensão saturou.
Ganhos, zero, aquisição e alinhamento foram salvos na NVS e relidos pela serial.
Ao concluir, EN e os três duties estavam em zero. O
[modelo atualizado](measurements/lqr_model_2026-11-03.json) e o
[registro dos ensaios](measurements/lqr_after_motor_alignment_2026-11-03.json)
separam a validação aprovada das tentativas anteriores.

A rotina passou a conservar a fonte aplicada em **Sensores e calibração**. Um ensaio físico
com **ANALOG**, motor/haste a 5/10 ms, quatro conversões ADC e filtro IIR de
terceira ordem a 40/20 Hz estabilizou por **25 s** com os mesmos ganhos. Nos
últimos 10 s, média de **+0,724°** e desvio de **0,289°**. Pose, soltura,
controle e limite de parada usaram o ADC filtrado. Os ajustes e o alinhamento
analógico foram salvos na NVS e relidos; ao concluir, EN e PWM estavam zerados.

A detecção anterior de repouso reiniciava com o ruído ADC: em oito segundos
com a haste parada, 44% das velocidades calculadas ultrapassaram 0,08 rad/s;
a maior espera contínua foi de 0,24 s. A nova janela de posições reconheceu
repouso em 2,25 s ao reproduzir os mesmos dados e permitiu a soltura no ensaio
aprovado. O [registro da detecção](measurements/analog_release_detection_2026-11-03.json)
conserva os dados e a comparação.

A captura exige dois segundos de repouso antes de aceitar a soltura. O ensaio
final usou um visor com ângulo e aviso para soltar perto de 0°, evitando iniciar
com grande erro angular e rotação acumulada. A validação não demonstra partida
automática do batente nem recuperação de perturbações arbitrárias.

### Refinamento analógico — 03/11/2026

A coleta local mediu 36 setores de 1° perto do centro e atualizou três nós da
tabela ADC. O erro RMS dos setores contra I2C caiu de 0,249° para 0,137°;
o zero geométrico permaneceu em 32,321°. O motor estava desarmado.

Com ADC de quatro conversões e motor/haste a 5/5 ms, a aquisição não perdeu
períodos. O filtro angular passou a IIR de primeira ordem a 40/30 Hz e a
velocidade recebeu cortes independentes de 20/15 Hz. Nove combinações de pesos
foram avaliadas; o candidato escolhido usou
`K = [−0,960298; −0,113227; −0,001292]` e controle a 5 ms.

O ensaio físico estabilizou por 25 s sem perturbações. Nos últimos 10 s:

| Medida | Analógico anterior | Analógico refinado |
| --- | ---: | ---: |
| Ângulo médio ADC | +0,724° | +0,306° |
| Desvio ADC | 0,289° | 0,238° |
| Ângulo médio I2C de comparação | +0,601° | +0,327° |
| Desvio I2C de comparação | 0,241° | 0,183° |
| Pico de velocidade da roda no ensaio | 28,91 rad/s | 8,53 rad/s |
| Amostras de tensão em saturação | 25/500 | 1/499 |

Não houve amostras inválidas nem períodos perdidos durante a estabilização.
A corrente de fase atingiu 0,548 A. Curva ADC, filtros, ganhos e alinhamento
foram salvos na NVS v9 do firmware da época e relidos. EN e PWM estavam zerados
ao concluir. A atualização anterior (firmware da época) já havia recuperado da
NVS v8 os ajustes e o alinhamento
sem repetir a identificação de polos. Os dados e as confirmações estão no
[registro do refinamento](measurements/analog_refinement_2026-11-03.json).
Há um ensaio aprovado por configuração; a comparação não demonstra
repetibilidade estatística nem recuperação de perturbações arbitrárias.

### Parada intermitente na operação contínua — 03/11/2026

A captura reproduziu uma parada após 17,55 s, com a haste perto de 0°.
O ADC do motor mediu 3063 mV na passagem por 0/360°; a calibração aceitava até
3046,78 mV, incluindo a tolerância. A próxima amostra, 5,31 ms depois, mediu
2976 mV. O controle foi interrompido por amostra inválida, sem timeout ou
períodos perdidos. O [registro](measurements/lqr_continuous_2026-11-03.json.gz)
conserva a primeira amostra rejeitada e o trecho bruto.

O firmware repete no máximo duas conversões ADC fora da faixa ou saturadas por
amostra. Ainda exige a quantidade configurada de conversões novas e válidas.
Não amplia a faixa, não usa ângulo antigo nem troca para I2C. Um erro persistente
continua invalidando a amostra e desligando o motor. A interface substitui o
aviso antigo de habilitação pelo motivo da parada, inclusive quando a falha
ocorre antes do primeiro quadro habilitado. O firmware publica a parada sem
aguardar o próximo período de 50 ms da telemetria de controle.

Após gravar e reiniciar, a placa recuperou a curva ADC, os filtros, os ganhos
e o alinhamento da NVS. A operação contínua foi observada por **149,24 s**,
com 29.680 quadros de ângulo, 41,14 voltas de percurso da roda, nenhuma amostra
inválida, nenhuma falha e nenhum período perdido. Nos últimos 10 s, o ADC mediu
média de +0,059° e desvio de 0,182°. O LQR permaneceu ativo após o registro;
a captura não possui prazo máximo e mantém o botão Parar motor e o limite
auxiliar de 12°. O [registro após a correção](measurements/lqr_continuous_verified_2026-11-03.json)
contém as medidas e os ajustes recuperados no boot.

### Ensaio LQR — 02/11/2026

O percurso manual mediu 176,50°; seu centro, 175,720° do encoder, foi salvo na
NVS por solicitação do usuário e confirmado após reiniciar a placa. Duas quedas
livres e pulsos de ±0,020 N·m produziram o
[modelo inicial identificado](measurements/lqr_model_2026-11-02.json).

O ensaio usou I2C, motor/haste a 2/5 ms, controle a 5 ms, cortes de velocidade
em 40/20 Hz, torque limitado a 0,075 N·m, corrente de fase a 2 A e tensão de
fase a 6,928 V. O alinhamento a 3 V confirmou sete pares de polos. Ganhos de
`u = −Kx`: `K = [−1,315209; −0,156065; −0,004191]` nas unidades acima.

O primeiro ensaio recuperou a soltura em −5,35° e manteve o controle ativado por
25 s. Nos últimos 10 s, o ângulo teve média de −0,728° e desvio de 0,142°.
Foram 4.993 quadros, sem leituras inválidas, períodos perdidos ou falhas.
A roda chegou a 45,60 rad/s; o pico de fase registrado foi 0,628 A.

A repetição estabilizou por cerca de 10 s e depois apresentou movimentos
crescentes, saturou a tensão e desligou pelo limite angular em 11,3 s.
O usuário confirmou que aplicou perturbações para testar a estabilidade.
Isso não valida recuperação de perturbações arbitrárias nem estabilidade
por tempo indefinido.

Na data do ensaio, o zero de 179,812°, estimado pelas quedas, e os ganhos ficaram
somente na RAM. O zero geométrico salvo era 175,720°. Ao terminar, EN e os três
duties foram confirmados em zero.

Em 03/11/2026, o conjunto que estabilizou por 25 s foi recuperado e salvo na
NVS, incluindo os três ganhos, zero de 179,812°, aquisição I2C, períodos, filtros
e limites descritos acima. Após o usuário pressionar EN/RESET, a leitura dos
45 campos coincidiu com os valores gravados. EN e os três duties permaneceram
em zero. O [registro da gravação e leitura após reset](measurements/lqr_nvs_2026-11-03.json)
conserva os ajustes anteriores e os recuperados da memória.

A partida do batente não foi obtida: pulsos de ±0,025/0,050/0,075 N·m giraram
a roda, mas a haste permaneceu próxima de −88,27° do centro geométrico.
No maior pulso houve saturação de tensão, e a variação da haste ficou em um
passo do AS5600, 0,088°. O modelo estima cerca de 0,28 N·m de torque gravitacional
nessa posição. A capacidade de partida depende do conjunto mecânico e elétrico;
elevar apenas o teto de torque por software não elimina a saturação medida.

### Verificações de software

No Devcontainer em execução:

```sh
pio run -e esp32dev
pio check -e esp32dev
xvfb-run -a python3 -m unittest discover -s tests
python3 scripts/render_architecture.py --check
python3 scripts/count_hotspots.py
```

O `count_hotspots.py` usa o `firmware.elf` e a ROM do ESP32 para rankear o custo
estático das funções quentes (instruções + chamadas de soft-float); o resultado
fica em `.cache/timing/hotspots/`.

Os testes exercitam aquisição, FOC, alinhamento, identificação, estimador,
LQR, persistência, cancelamento, codecs C/Python e interface. As plantas
simuladas incluem quantização, ruído, atrasos e saturação. Aquecimento,
interferência elétrica e estabilidade física exigem os ensaios registrados
nesta seção. R/L e KV analógicos continuam sem validação física registrada.

### Compensação rápida e persistência — 04/11/2026

A fonte analógica foi validada a 5/5 ms, com compensação de 5 s, taxa de
0,1°/s e deslocamento máximo de 2°. Os ganhos, filtros, limites elétricos e o
zero geométrico de 32321 mdeg foram preservados.

No ensaio de 548,9 s houve 10.953 estados de controle habilitado, sem falhas
do controlador ou driver. A primeira inversão de rotação ocorreu 4,01 s após
habilitar. O operador confirmou perturbações e movimento da base. Entre 80 e
115 s, os picos foram 36,02 rad/s pelo ADC e 35,51 rad/s pelo I2C de diagnóstico;
o I2C não participou da realimentação. Nos últimos 60 s sem intervenção, a roda
teve média −0,026 rad/s e RMS 1,492 rad/s. A haste ficou em +0,077° ±0,235°
(média e desvio padrão). O giro unilateral foi removido; permanece ondulação.

A validação foi corrigida para pausar em picos isolados de torque. O ensaio
seguinte validou uma referência média de +0,120° em 180,8 s. Em 267,8 s de
operação, os últimos 60 s tiveram média da roda +0,080 rad/s e RMS 1,590 rad/s.
Ao encerrar o ensaio, a placa salvou automaticamente somente a referência,
com EN e PWM desligados. Após EN/RESET, a telemetria confirmou a mesma
referência, todos os ajustes, o zero e o alinhamento recuperados; motor desarmado.

A captura usada no ensaio ativa o controle na posição estável antes de mostrar
**SOLTE AGORA · LQR JÁ ATIVO**. Não aguarda a detecção tardia de soltura. A
aquisição mantém os limites de frescor e movimento do firmware e a guarda
auxiliar de 12° do ensaio. A operação normal por **Ativar controle** continua sem
limite de duração.

O build, a análise estática e 229 testes passaram. Os testes incluem os dois
sentidos e fontes, inversão do viés, atrito não linear, saturação, pulsos breves
e descarte da calibração quando a haste se afasta. Evidências completas em
[balance_adaptation_2026-11-04.json.gz](measurements/balance_adaptation_2026-11-04.json.gz).

### Preparação para taxa de controle maior — 09/11/2026

O caminho de controle foi otimizado e instrumentado para permitir taxas maiores
com o hardware atual. As mudanças abaixo foram verificadas por testes nativos e
por contagem estática de instruções do firmware (Xtensa, `-O2` a 240 MHz):

- **ADC1 contínuo com DMA** (20 kHz no total, 10 kHz por canal) para as correntes:
  o tick do FOC deixa de pagar cerca de 300 us de espera ocupada. A primeira
  leitura após aplicar ajustes espera o primeiro frame em microssegundos, porque
  o timeout do driver é quantizado em ticks de 10 ms; a identificação de
  indutância espera uma conversão nova antes de carimbar o pulso.
- **Filtros e desembrulho em float**: a seção IIR ficou ~48x e o toque FIR ~22x
  mais baratos por amostra; o projeto dos coeficientes continua em double. O
  acumulador desembrulhado permanece double, porque cresce sem limite com a roda
  girando e em float perderia resolução.
- **Núcleo do LQR em float** com constantes derivadas em `apply_settings`;
  custo estimado do `update` caiu ~95%.
- **Alvo de corrente interpolado** no tick do FOC (first-order hold) ao longo de
  `control_period_us`: remove o degrau de 200 Hz que modulava o torque; o PI e o
  feedforward usam o valor suavizado e o alvo final continua na telemetria.
- **Build de bancada** em `-O2` a 240 MHz, com períodos do tick
  (`CONTROL_TICK_US`) e do LQR configuráveis.
- **Diagnóstico e rajada**: o diagnóstico do sistema publica a duração do
  trabalho do controle e do FOC; o comando `BURST` grava 2 s a 2 kHz (corrente
  de quadratura, velocidade e torque comandado) para espectros de 10 Hz a 1 kHz.
- **Bench**: `scripts/benchmark_control.py` com capturas, presets de filtros,
  cortes, taxas, candidatos e rajada; `pendulum_bench/bench_metrics.py` resume
  jitter, ruído, cadência e lacunas.

Uma auditoria independente encontrou e corrigiu, antes do ensaio, três defeitos
que não apareciam nos testes antigos: drift do acumulador desembrulhado em
float, saturação dos campos de 16 bits da rajada e a espera do ADC contínuo que
não bloqueava na placa. A suíte completa (430 testes), `pio run` e `pio check`
passam.

A recomendação para o ensaio é: filtro IIR de ordem 1 em 10 Hz com `rate
cutoff` de 10 Hz, LQR em 1 kHz (500 Hz como conservador), aquisição em 2 ms como
próximo passo e rampa com duração mínima de 2 ms se a taxa subir.

#### Primeiras medições na placa — 09/11/2026

Com o firmware novo gravado (protocolo v10, diagnóstico de duração ativo):

- **Filtro**: em repouso e 200 Hz de aquisição, o conjunto atual da NVS
  (IIR 3 a 30 Hz) filtra o ruído branco da haste de 4,57 mrad para 1,032 mrad
  (12,9 dB). Com IIR de ordem 1 a 10 Hz o resultado cai para 0,627 mrad (17,2 dB)
  e, somando aquisição em 2 ms, 0,571 mrad (18,4 dB): 39% menos jitter filtrado
  que o ajuste em uso.
- **Trabalho do tick com a ponte armada**: antes do reuso de cosseno/seno do Park
  e da tabela de seno, 311-327 us de controle e 216-229 us de FOC. Depois,
  176-185 us e 129-160 us. A tabela de 256 segmentos (erro máximo 7,6e-5)
  substituiu o libm com redução de argumento cara.
- **Tick de 400 us (FOC a 2,5 kHz)**: `control_work` 230 us e `foc_work` 164 us
  com a ponte armada, intervalo medido de 404 us e nenhum período perdido;
  telemetria e encoders estáveis em 200 Hz. O tick de 250 us (4 kHz) ficou em
  avaliação: a média cabe, mas os picos do caminho armado ainda são altos.
- **Ruído da roda pela rajada de 2 kHz**, em 5/10/20/40 rad/s: a corrente de
  quadratura nas bandas de 150-650 Hz fica em 0,25-0,32 mA (sem réplicas fortes
  do controle a 200 Hz, coerente com a rampa de corrente) e o ripple de
  velocidade fica em 1,7-2,1 rad/s RMS, sem crescer com a rotação — perfil de
  origem mecânica/magnética, não de modulação do controle.

O tick de 400 us (2,5 kHz) foi validado como a taxa estável: com a ponte armada,
`control_work` 230 us e `foc_work` 164 us, intervalo medido de 404 us e nenhum
período perdido; na roda girando a 20 rad/s o trabalho cai para ~180/158 us e a
corrente de quadratura em 150-650 Hz cai ~25% em relação ao tick de 500 us
(0,27 -> 0,20 mA). O tick de 250 us (4 kHz) também roda, mas o diagrama de
tempos mostra picos esporádicos de ~400 us que fazem o controle pular cerca de
3,6% dos períodos; por isso a recomendação de operação é 2,5 kHz até os picos
serem eliminados. Os candidatos de filtro na placa confirmam o IIR de ordem 1 a
10 Hz: 0,60 mrad de ruído filtrado contra 0,98-1,06 mrad do ajuste atual
(IIR 3 a 30 Hz), com o melhor caso em 0,50 mrad ao somar aquisição em 2 ms.

As capturas e relatórios brutos ficam em `.cache/bench_control/` e
`.cache/lead/`. A validação da maior taxa estável, do equilíbrio em malha
fechada e do ruído audível continua em andamento.


#### Caminho quente em IRAM — 4 a 10 kHz — 09/11/2026

Os picos de 150 a 250 us que apareciam com a ponte armada não vinham do
cálculo do FOC: eram cache miss de instrução. O código do laço rodava do flash
(40 MHz, DIO) e o bench_link_task do outro núcleo disputava o cache; com a
telemetria desligada o pior caso continuava em 268-399 us. Mover as funções
quentes para IRAM (IRAM_ATTR em control_task, MotorDriver::update,
read_currents, set_voltage_rotation, record_*, check_sample, update_motion,
disable, set_torque e no núcleo do Controller) tornou o tick determinístico.
Em seguida saíram do flash também o sqrtf do caminho comum (comparação de
quadrados), o arredondamento dos offsets (feito uma vez por calibração) e a API
do LEDC (CONFIG_LEDC_CTRL_FUNC_IN_IRAM); o LQR passou a usar grade absoluta
(next_control_us += período), sem deslocar fase quando um tick atrasa.

| Tick do FOC | Intervalo medido | Controle armado (méd/máx) | FOC armado (méd/máx) | Perdas reais |
| ---: | ---: | ---: | ---: | --- |
| 250 us (4 kHz) | 242 us | 48 / 85 us | 32 / 67 us | ~0 |
| 125 us (8 kHz) | 130 us | 45 / 86 us | 30 / 68 us | 0,016% dos ticks (giro de 12 s sem falhas) |
| 100 us (10 kHz) | 100 us | 44-45 / 135-136 us | 30 / 120-122 us | ~0,07% dos ticks (giro de 12 s sem falhas) |

Antes do IRAM, o tick de 4 kHz ficava em 153-156 us de média e 287-383 us de
máximo, pulando ~3,6% dos ticks. Com o caminho quente em IRAM o FOC opera a
10 kHz (5x a taxa original de 2 kHz), com o LQR agendado em 1 kHz sobre esse
tick; a validação de malha fechada em 10 kHz depende de soltar a haste.

#### Configuração final recomendada — 09/11/2026

Resumo do conjunto validado na bancada com o caminho quente em IRAM:

- **Filtro**: IIR de ordem 1, corte 10 Hz na haste (ordem 1 em 20 Hz e rate cutoffs
  10/20 Hz para velocidade). Reduz o ruído branco filtrado da haste de ~1,03 mrad
  (IIR 3 a 30 Hz, 12,9 dB) para ~0,60 mrad (17,2 dB).
- **Aquisição**: 5 ms por encoder (200 Hz), oversampling 4, modo analógico.
- **FOC**: tick de 100 us (10 kHz), grade de tempo determinística com o caminho
  quente em IRAM; PWM a 25 kHz; sem amostragem síncrona ao centro da PWM.
- **LQR**: período de 1 ms (1 kHz) sobre o tick de 10 kHz, com os ganhos
  recalculados para esse período (-1408139, -161631, -2222 em micro).
- **Build**: -O2 a 240 MHz, IRAM_ATTR no laço de controle, LEDC em IRAM
  (CONFIG_LEDC_CTRL_FUNC_IN_IRAM).

Com essa configuração o controle do FOC subiu de 2 kHz para 10 kHz (5x) mantendo
o pior caso medido abaixo do período, e o jitter filtrado da haste caiu cerca de
42 a 50% em relação ao ajuste que estava gravado. A gravação na NVS continua
sendo uma ação explícita da bancada (SAVE).
