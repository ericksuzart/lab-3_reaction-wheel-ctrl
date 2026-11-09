# Controle por volante de inércia

Experimento de pêndulo invertido com volante de inércia da disciplina ENGG54
(Laboratório Integrado III-A) da UFBA.

O conjunto usa ESP32, placa [MKS DUAL FOC V3.2](docs/MKS_DUAL_FOC_V3.2.jpg),
motor gimbal 2805 de 140 KV e dois encoders AS5600. O firmware implementa
leitura analógica/I2C, telemetria, estimador de estado,
LQR e FOC com corrente medida na saída M0 da MKS. A bancada inclui
[identificação do motor](docs/motor_control.md). O acionamento começa desabilitado
e exige alinhamento e ativação do controle explícitos. Os
[ensaios registrados](docs/motor_control.md#validação-disponível) distinguem
resultados de bancada das simulações.

## Ambiente e firmware

Abra o projeto no VS Code e escolha **Dev Containers: Reopen in Container**.
Execute os comandos no terminal do Devcontainer:

```sh
pio run -e esp32dev
pio run -e esp32dev -t upload
python3 -m pendulum_bench
```

Nesta bancada o auto-reset do ESP32 não está ligado ao adaptador serial. Para
gravar, segure **BOOT**, aperte e solte **EN** (ou reconecte o USB com BOOT
pressionado) e solte **BOOT**; depois do upload, aperte **EN** para sair do
bootloader e voltar à aplicação. Sem esses passos o `-t upload` não sincroniza e
a aplicação continua rodando.

O container inclui PlatformIO, ESP-IDF e as dependências Python. O
`devcontainer.json` seleciona o Python do PlatformIO para o terminal e o editor.
As dependências de `pyproject.toml` são instaladas no build da imagem pelo
Dockerfile. A instalação editável acompanha mudanças no código da bancada.
Mudanças nas dependências, no Dockerfile ou no ambiente de `devcontainer.json` exigem
**Dev Containers: Rebuild Container** para aplicar a configuração.
A GUI compartilha o socket X11 do host e usa `--ipc=host` para o Mesa/MIT-SHM.
Antes de iniciar o container, `initialize-command.sh` executa `xhost +local:docker`
no host quando `DISPLAY` está definido. Se a sessão gráfica mudar com o container
aberto e o acesso ao X11 falhar, execute esse comando novamente no host.

## Bancada

`pendulum_bench` detecta a placa pela serial e organiza a operação em três abas:

- **1. Bancada:** condições atuais, gêmeo digital, controles e gráficos dos encoders.
  O gráfico da haste mostra o ângulo centrado em zero; o do motor, a velocidade da
  roda. Layout responsivo: ≥1500 px com gêmeo e gráficos lado a lado, 1100–1499 px com
  gêmeo à esquerda e gráficos empilhados à direita, <1100 px com gêmeo acima e
  gráficos empilhados. A altura das colunas e dos gráficos vem da área da aba:
  em 1920x1080, 1366x768, 1366x700 e 1280x800 tudo cabe sem rolagem; em 900x650
  só aparece a rolagem vertical (nunca a horizontal) e **Parar motor** e a barra
  superior ficam sempre visíveis.
- **2. Configuração e calibração:** seções de sensores e calibração (aquisição,
  filtros, encoders e calibração), motor e operação, e equilíbrio LQR.
- **3. Diagnóstico:** etapas de leitura, registradores, erros dos sensores, idade
  das amostras e descartes da apresentação.

**Parar motor**, **Armar motor** e **Ativar controle** ficam na lateral
direita, visíveis em todas as abas; as dicas da barra explicam a condição
que falta. Armar a ponte, ativar o controle e comandar torque,
velocidade ou posição são ações separadas. O estado dos ajustes (formulário
editado, pedido enviado, confirmação e gravação na placa) aparece na mesma
faixa. **Aplicar** vale nesta sessão; **Salvar na placa** aplica e grava.
Se a conexão cair, **Reconectar** na barra superior retoma a sessão; a aba 1
mostra a idade das amostras e o Diagnóstico mostra os descartes da apresentação.

O gêmeo tem modos **Ao vivo**, **Reprodução** de CSV/JSON/JSON.GZ e **Simulação**.
Reprodução e simulação funcionam sem comandos à placa. Carregue um modelo
identificado para simular; limites do atuador precisam vir de ajustes confirmados
ou de um registro completo. Batentes assumidos são opcionais e identificados.
O [manual](docs/telemetry.md#gêmeo-digital) descreve comparação e limitações.

Os ajustes de software são aplicados pela bancada. **Salvar na placa** conserva
os ajustes e a calibração na NVS; o alinhamento do motor é gravado
automaticamente ao concluir **Identificar polos e alinhar** (os demais valores
exigem Aplicar/Salvar explícito). O Kconfig mantém somente hardware.
Os filtros têm cortes independentes para motor e haste; tipo e ordem são comuns.
O enlace usa bitproto a 921600 baud; firmware e bancada devem usar o mesmo esquema.
Os dois encoders usam OUT em REDUCED (10–90% VCC). A mudança de faixa da haste exige recalibração ADC↔I2C e invalida a referência de equilíbrio adaptativo; ajustes salvos por firmware anterior são ignorados no boot, e o alinhamento do motor só é restaurado quando a assinatura do encoder coincide com os ajustes ativos.

Consulte o [manual da bancada e protocolo serial](docs/telemetry.md) e o
[pinout da MKS](components/mks_dual_foc_v32/README.md). Para registrar um ensaio:

```sh
python3 -m pendulum_bench --csv ensaio.csv
```

## Arquitetura

A [documentação](docs/architecture/README.md) descreve classes, tasks e filas.
Edite [firmware.puml](docs/architecture/diagrams/firmware.puml) e, no Devcontainer:

```sh
python3 scripts/render_architecture.py --check
python3 scripts/render_architecture.py --format svg
```

## Modelos 3D

O modelo original está em `3d/modelo_3D.FCStd`; a referência de impressão atual
está em `3d/imprimir/peças.3mf`.

## Licença

[LICENSE](LICENSE).
