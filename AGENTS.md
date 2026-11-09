# AGENTS.md

Instruções para agentes de código neste repositório.

## Preferências de código e arquitetura

Convenções do projeto:

- **KISS:** use a solução mais simples que atende ao requisito. Evite abstrações, camadas, classes e configurações para necessidades apenas hipotéticas. Complexidade adicional precisa de um motivo concreto.
- **Responsabilidades claras:** cada classe deve ter uma finalidade definida. Uma etapa de processamento pode ser um método; não precisa virar uma classe. Tasks do FreeRTOS podem ser funções que chamam essas classes.
- **Nomes diretos:** escreva os identificadores em inglês e use `snake_case` para variáveis, funções e métodos próprios. Prefira `low_pass_filter` a `IIR_low_pass_filter`; documente o tipo do filtro onde ele é definido. Preserve nomes exigidos por bibliotecas, como `getSensorAngle()`, e mantenha os nomes de classes já adotados pelo projeto.
- **Legibilidade e manutenção:** prefira fluxo explícito e fácil de acompanhar. Deixe unidades claras nos nomes quando forem relevantes, como `angle_rad`, `time_us` e `torque_nm`. Comentários devem explicar decisões e detalhes que o código não deixa claros.
- **Imports Python:** declare todos os imports no início do arquivo. Não faça imports dentro de funções ou métodos.
- **Dependências:** instale dependências somente no Dockerfile. Os scripts do ciclo de vida do Devcontainer não instalam pacotes. Mudanças em `pyproject.toml` exigem reconstruir a imagem pelo VS Code.
- **Configuração:** mantenha no Kconfig do projeto apenas as ligações e características de hardware. Ajustes de software entram pelo `pendulum_bench`, com validação e confirmação pela serial, sem rebuild. Salvar na placa é uma ação explícita da interface.
- **GPIO0 reservado:** não use IO0/GPIO0 para LED, encoder, motor, I2C, UART ou outra função da aplicação. Esse pino pertence à seleção de boot e gravação. Não conecte periféricos nem mantenha um jumper para GND durante a operação normal. Preserve essa reserva nas configurações e na validação do firmware.
- **Lógica compartilhada:** evite duplicar o processamento comum entre modos de operação. Neste firmware, os caminhos analógico e I2C alimentam o mesmo estimador de estado e o mesmo controlador LQR.
- **Arquitetura ligada ao código:** os diagramas PlantUML devem representar o que será implementado. Cada caixa de classe corresponde a uma classe com propósito definido; indique as tasks e suas responsabilidades sem criar estruturas extras só para o diagrama. Atualize a arquitetura quando essas decisões mudarem.
- **Concorrência com propósito:** justifique tasks, filas e divisão entre núcleos pelos requisitos de aquisição e controle. Deixe claros os períodos, a transferência dos dados e o tratamento de amostras repetidas ou perdidas; não escolha essas estruturas apenas por convenção.
- **Texto direto:** escreva documentação, explicações do diagrama e comentários em português. Use frases curtas e concretas; remova jargão desnecessário, frases genéricas e repetições. Os identificadores do código permanecem em inglês.
- **Sem arquivos sobrando:** ao substituir uma solução, remova os arquivos antigos ou redundantes da própria tarefa. Mantenha uma versão clara da arquitetura, sem cópias e alternativas abandonadas.

## Build e validação: somente no Devcontainer em execução

Todo build, checagem e validação roda **dentro do Devcontainer** definido em `.devcontainer/`, usando o container que já está em execução. Nunca na máquina host: o host não tem PlatformIO nem ESP-IDF, e instalar toolchain no host é proibido.

Processo:

1. Localize o container do devcontainer **deste projeto** (pareado pelo mount do workspace):

   ```sh
   CTN=$(for c in $(docker ps -q); do
     docker inspect "$c" 2>/dev/null | grep -q "lab-3_reaction-wheel-ctrl" \
       && docker inspect "$c" --format '{{.Name}}' | sed 's|^/||'
   done | head -1)
   ```

2. Resolva o caminho do workspace dentro do container (normalmente `/workspaces/lab-3_reaction-wheel-ctrl`):

   ```sh
   WS=$(docker inspect "$CTN" --format '{{range .Mounts}}{{.Destination}} {{end}}' \
     | tr ' ' '\n' | grep 'lab-3_reaction-wheel-ctrl' | head -1)
   ```

3. Execute os comandos nele, com `docker exec -w "$WS" "$CTN" ...`:

   ```sh
   docker exec -w "$WS" "$CTN" pio run -e esp32dev      # build
   docker exec -w "$WS" "$CTN" pio check -e esp32dev    # clangtidy/cppcheck
   ```

Se `CTN` ficar vazio, o devcontainer não está rodando: **não** faça build no host e **não** suba container por conta própria — informe o usuário para abrir o projeto no VS Code ("Reopen in Container") e pare.

O que roda onde:

- **Host (livre)**: editar arquivos, ler `docs/`, `git`, revisões e checagens estáticas que não dependem de toolchain (ex.: parse de `src/Kconfig.projbuild` com `kconfiglib`).
- **Container (obrigatório)**: `pio`, `idf.py`, build do firmware ESP-IDF, `pio check`, regeneração do `compile_commands.json`, flash e monitor serial (o container tem acesso a `/dev/ttyUSB*` pelas regras `--device-cgroup-rule`).
