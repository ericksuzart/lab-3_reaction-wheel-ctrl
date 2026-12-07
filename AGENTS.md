# AGENTS.md — controle do pêndulo por volante de inércia

## Build, lint e testes

Execute build, análise estática, geração de código, validação e acesso à placa
dentro do Devcontainer deste projeto que já estiver em execução. Confira o
mount do workspace com `docker ps` e `docker inspect`, depois execute no
diretório montado com `docker exec -w "$WS" "$CTN" ...`. Se o container não
estiver rodando, peça para abrir o projeto com **Reopen in Container**. Use o
host para ler e editar arquivos. Instale dependências só pelo Dockerfile.
Mudanças de dependências em `pyproject.toml` exigem reconstruir a imagem.

```sh
pio run -e esp32dev
pio check -e esp32dev
./scripts/regenerate_compiledb.sh
python3 scripts/generate_protocol.py
ruff check pendulum_bench tests scripts
python3 scripts/validate_kconfig.py
python3 scripts/pin_conflict_scan.py
xvfb-run -a -s "-screen 0 1920x1080x24" python3 -m unittest discover -s tests
python3 scripts/render_architecture.py --check
```

`esp32dev` é o ambiente do firmware (`CONFIG_CONTROL_TICK_US=100` em Kconfig e
`sdkconfig.defaults`, 10 kHz de FOC; pode ser alterado via menuconfig/sdkconfig
ou sobrescrito em build com `-D CONTROL_TICK_US=...`).
Os testes Python em `tests/` executam os testes C++ nativos com o SDK
simulado em `tests/fakes/` e exercitam a bancada (para rodar só os serviços
do firmware: `PYTHONPATH=tests:. python3 -m unittest test_firmware_services`).
Agrupe cenários do mesmo contrato e mantenha casos com efeitos ou falhas
distintos. Atualize os testes afetados na mesma mudança. Para um problema que
não deve voltar, adicione uma regressão que falhe antes da correção. Ao
alterar diagramas em `docs/architecture/diagrams/`, regenere os SVGs com
`python3 scripts/render_architecture.py --format svg`.

Com autorização para acessar a placa, confira o workspace e o binário antes
de gravar, libere a porta serial na bancada e use `pio run -e esp32dev -t
upload` para gravar e `pio device monitor -b 921600` para monitorar. Nesta
bancada não há auto-reset: segure **BOOT**, aperte e solte **EN** e solte
**BOOT** para gravar; ao final do upload, aperte **EN** para iniciar o app.

## Trabalho e comunicação

- Responda primeiro à pergunta do usuário. Ao receber uma correção ou análise,
  diga em poucas palavras se concorda e por quê. Liste dúvidas em aberto ao
  fim de um plano, quando houver.
- Escreva em português técnico e direto. Evite emojis, elogios genéricos,
  jargão e repetição em respostas, código e mensagens de entrega.
- Leia os arquivos envolvidos por inteiro antes de alterações amplas e em
  auditorias. Confira chamadas e tipos nas APIs reais.
- Preserve o trabalho local e o escopo pedido. Peça confirmação para remover
  funcionalidade deliberada ou ampliar o escopo.
- Use Git quando solicitado. Commit, tag e push exigem pedido explícito.
- Escreva sondagens e scripts avulsos em `/tmp` ou `.cache/`. Execute pelo
  caminho do arquivo e retire o script quando terminar. Deixe as evidências
  locais em `.cache/` ou no destino de medições já adotado pelo projeto.
- Conclua com evidência de build, testes, inspeção ou medição. Indique o
  que ainda depende de validação na placa.

## Código

- Use a menor solução que atende à necessidade atual. Reaproveite o código
  existente, elimine código sem uso e mantenha expressões simples no ponto
  de uso quando só houver uma chamada. Evite camadas, herança e estado
  introduzidos por hipótese.
- Firmware sem lambdas. Use funções nomeadas para operações compartilhadas,
  `switch` para selecionar por comando ou estado e cláusulas de guarda para
  encerrar casos inválidos. Evite sequências longas de `if/else if`.
- Não aninhe `if` cujo bloco externo contém apenas outro `if`. Combine as
  condições com `&&`, use `else if` ou uma cláusula de guarda. Se o bloco
  externo tiver `else`, reordene as condições; não basta acrescentar a
  condição interna ao `if` externo.
- Use identificadores em inglês, `snake_case` em funções, métodos, variáveis
  e constantes `constexpr` em C++, e `PascalCase` em classes novas. Preserve
  nomes consolidados e APIs externas. Use `UPPER_SNAKE_CASE` em macros,
  valores de enum e constantes de módulo em Python. Inclua unidades nos
  identificadores quando fizerem diferença, como `time_us`.
- Siga `.clang-format` em trechos C++ modificados. Use quatro espaços, chaves
  Allman, colunas de até 100 caracteres e ponteiros como `int * ptr`.
  Preserve a convenção `#pragma once` dos headers existentes.
- Coloque includes e imports no início do arquivo. Use `<...>` para headers
  do sistema e `"..."` para headers do projeto. Use inteiros de largura fixa
  onde o formato depende da largura e os tipos do ESP-IDF nas suas APIs.
- Use `ESP_ERROR_CHECK` na inicialização obrigatória. Propague `esp_err_t`
  nas operações recuperáveis e mantenha o diagnóstico que explica a falha.
  Preserve proteções e formatos persistidos em refatorações.
- Defina structs internos de classes dentro do corpo da própria classe, no
  header correspondente; não declare apenas o tipo na classe para defini-lo no
  `.cpp`.
- Documente as funções implementadas em `.cpp` com blocos Doxygen em
  português. Use `@brief`, um `@param` por parâmetro e `@return` quando
  houver retorno. Descreva unidades, saídas e códigos de erro relevantes.
  Nos headers, mantenha declarações, funções inline necessárias e comentários
  `//` curtos junto aos dados, sem blocos Doxygen. Explique as decisões na
  implementação.
- Comentários e docstrings devem descrever apenas o funcionamento atual da base
  de código e suas decisões técnicas no presente. Não registre funcionamento
  anterior, histórico de mudanças, comparações com implementações antigas,
  bugs já corrigidos, datas de ensaios, códigos de etapas/revisões ou planos
  futuros em comentários de código; esse registro pertence a `docs/history.md`.

## Arquitetura e bancada

- `src/main.cpp` inicializa hardware e coordena as tasks de aquisição,
  controle e serial. Os módulos em `src/` implementam encoders, filtros,
  controle, motor, protocolo e persistência, com seus headers ao lado do
  `.cpp`; contratos e tipos compartilhados ficam em `include/`. Mantenha os
  diagramas em `docs/architecture/` coerentes com essas responsabilidades.
- A aquisição publica cada encoder com seu próprio timestamp. As leituras
  analógica e I2C alimentam o mesmo estimador e LQR. Preserve períodos,
  afinidade, prioridades, contagem de amostras perdidas e ordem das
  proteções. Mantenha o caminho crítico sem espera adicional ou novas
  alocações. Só a task serial usa a UART e grava em NVS durante a operação.
- Reserve GPIO0 para seleção de boot e gravação. Mantenha no Kconfig apenas
  hardware e parâmetros fixos de compilação que não são alterados pela bancada
  (como `CONFIG_CONTROL_TICK_US`). A bancada aplica e confirma ajustes pela
  serial. `SET` aplica e `SAVE` persiste. `GET` confirma o estado ativo.
- O esquema Bitproto fica em `proto/telemetry.bitproto`. Inicialize a zero
  os destinos de `Decode*`, que monta os campos por OR bit a bit. Gere os
  codecs C e Python pelo mesmo script ao mudar o esquema.
- Flash, persistência e qualquer comando que mude o estado da placa exigem
  autorização explícita. Avise antes de um ensaio que mova o motor. Confira a
  calibração na placa e registre o resultado. Ao terminar um ensaio autorizado,
  desarme o motor, restaure modo e ajustes da sessão e informe o estado final.
- Na interface, use mensagens curtas e alturas estáveis. Preserve o espaço
  dos gráficos e mantenha os controles acessíveis sem rolagem horizontal.
  Valide em 900×650, 1280×800, 1366×700, 1366×768 e 1920×1080 (usando
  `xvfb-run -a -s "-screen 0 1920x1080x24" python3 -m scripts.verify_bench_workflows --output-dir .cache/bench-verify`).
  Exiba as confirmações reais da placa.

## Histórico obrigatório

Leia `docs/history.md` antes de começar. Ele é o registro único do
desenvolvimento. Preserve sua estrutura de estado atual, linha do tempo,
problemas, manual, evidências e manutenção. Antes de concluir, atualize a
entrada da frente de trabalho na seção 2 com data, motivação, mudança,
problemas encontrados e evidências. Registre problemas novos ou recorrentes
também na seção 3. Consolide a documentação no arquivo que já cobre o assunto.
