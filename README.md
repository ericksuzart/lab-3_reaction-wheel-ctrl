# Controle por volante de inércia

Experimento de pêndulo invertido com volante de inércia da disciplina ENGG54
(Laboratório Integrado III-A) da UFBA.

O conjunto usa ESP32, placa [MKS DUAL FOC V3.2](docs/MKS_DUAL_FOC_V3.2.jpg),
motor gimbal 2805 de 140 KV e dois encoders AS5600. O firmware implementa
leitura analógica/I2C, telemetria, estimador de estado,
LQR e FOC com corrente medida na saída M0 da MKS.

## Ambiente e firmware

Abra o projeto no VS Code e escolha **Dev Containers: Reopen in Container**. Execute os comandos no terminal do
Devcontainer:

```sh
pio run -e esp32dev
pio run -e esp32dev -t upload
python3 -m pendulum_bench
```

Nesta bancada o auto-reset do ESP32 não está ligado ao adaptador serial. Para gravar, segure **BOOT**, aperte e solte
**EN** (ou reconecte o USB com BOOT pressionado) e solte **BOOT**; depois do upload, aperte **EN** para sair do
bootloader e voltar à aplicação. Sem esses passos o `-t upload` não sincroniza e a aplicação continua rodando.

O container inclui PlatformIO, ESP-IDF e as dependências Python. As dependências de `pyproject.toml` são instaladas no
build da imagem pelo Dockerfile. Mudanças nas dependências, no Dockerfile ou no ambiente de `devcontainer.json` exigem
**Dev Containers: Rebuild Container** para aplicar a configuração.

## Bancada

`pendulum_bench` detecta a placa pela serial e organiza a operação em três abas:

- **Bancada** reúne o estado dos encoders, o gêmeo digital, o ângulo da haste
  centrado em zero e a velocidade do motor.
- **Configuração e calibração** reúne sensores, filtros, motor e equilíbrio LQR.
- **Diagnóstico** mostra etapas de leitura, registradores, erros, idade das
  amostras e descartes da apresentação.

## Arquitetura

A seção [Firmware, tasks, filas e aquisição](docs/history.md#firmware-tasks-filas-e-aquisição)
e o diagrama [firmware.svg](docs/architecture/rendered/firmware.svg) descrevem classes, tasks e filas.
Edite [firmware.puml](docs/architecture/diagrams/firmware.puml) e, no Devcontainer:

```sh
python3 scripts/render_architecture.py --check
python3 scripts/render_architecture.py --format svg
```

## Modelos 3D

O modelo original está em `3d`; a referência de impressão está em
`3d/imprimir/peças.3mf`. As imagens abaixo mostram a montagem completa e a
vista explodida, que separa a base, a coluna, o motor e o volante para
conferir a ordem de montagem.

![Modelo 3D montado](docs/modelo_3D.png)

![Modelo 3D explodido](docs/modelo_3D_explodido.png)

## Licença

[LICENSE](LICENSE).
