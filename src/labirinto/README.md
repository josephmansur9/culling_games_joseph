# labirinto: como ensinamos um robô a sair do labirinto

Este repositório de ROS 2 (Jazzy, Python) resolve o desafio do labirinto do simulador
[Culling Games](https://github.com/rmnicola/culling_games). Este README foi pensado para contar
como o projeto foi construído com um passo a passo. Primeiro explicando o que o enunciado pedia, o que
foi descoberto lendo o simulador, por que foi escolhido cada algoritmo, os problemas
que apareceram e como foi provado que funciona. No final há um resumo de como
compilar, rodar e testar.

---

## 1. entender o que estava sendo pedido

O enunciado tinha duas partes:

- Parte 1, navegar com o mapa: o robô recebe o labirinto inteiro e deve
  chegar ao alvo pela rota ótima, usando um algoritmo de busca em grafo.
- Parte 2, mapear sem o mapa: o robô só tem os próprios sensores. Ele tem que
  explorar o labirinto, montar um mapa e provar que esse mapa basta para
  refazer a rota da Parte 1.

Porém antes de escrever código eu li o código do simulador (`src/cg/cg/Game.py`,
`Robot.py`, `Utils/`) para entender as regras, e depois joguei com o
cg_teleop com o teclado. Descobri que

| O que o simulador oferece | Tipo | Detalhe que importou |
|---|---|---|
| `/get_map` | serviço `cg_interfaces/srv/GetMap` | devolve o labirinto "achatado" numa lista, linha por linha, junto com o formato `[linhas, colunas]` |
| `/move_command` | serviço `cg_interfaces/srv/MoveCmd` | recebe `up`/`down`/`left`/`right` e responde se o passo deu certo |
| `/culling_games/robot_sensors` | tópico `cg_interfaces/msg/RobotSensors` | o que existe nas **8 células vizinhas** do robô |
| `/reset` | serviço `cg_interfaces/srv/Reset` | reinicia o labirinto |

- No mapa, `b` é parede, `f` é livre, `r` é o robô e `t` é o alvo.
- As posições são `(linha, coluna)`, com a linha crescendo para baixo.
- Ao pisar no alvo o jogo termina e recusa os movimentos seguintes. Esse
  detalhe mudou o desenho da Parte 2 (ver seção 5).

---

## 2. Preparar o ambiente (e por que no Mac foi diferente)

Para o projeto acredito que a maioria usou Ubuntu para instalar o ROS via apt. Porém como eu usei um Mac com M2 eu pedi ajuda pra IA e usamos o [RoboStack](https://robostack.github.io/), que
distribui o ROS pelo conda. O gerenciador é o `micromamba`, e o ROS fica dentro
de ambientes e não em uma pasta do sistema.

Foram criados dois ambientes nesta máquina:

- `ros_env`: ROS 2 Jazzy desktop, com Python 3.12.
- `nav2_env`: o Nav2 e o Gazebo, usados nos tutoriais. Foi criado separado
  porque instalar o Nav2 no `ros_env` ia trocar mais ou menos 370 pacotes.

O simulador usa pygame que não existe para o Python 3.14 do `nav2_env`.
Então o projeto ficou no `ros_env`, onde instalamos o que faltava para compilar
pacotes. A opção `--freeze-installed` impede que o micromamba atualize o que já
estava funcionando:

```bash
micromamba install -n ros_env -c conda-forge -c robostack-jazzy \
  colcon-common-extensions compilers cmake make ninja pkg-config pygame \
  --freeze-installed
```

Na prática, os comandos mudam assim:

| No Ubuntu (como no curso) | No Mac (como fizemos) |
|---|---|
| `source /opt/ros/jazzy/setup.bash` | `micromamba activate ros_env` |
| `sudo apt install ros-jazzy-...` | `micromamba install -n ros_env ...` |
| `source install/setup.bash` | `source install/setup.zsh` (o terminal do Mac usa zsh) |

Outras diferenças que apareceram no Mac:

- Mensagens `Problem to set affinity of thread` aparecem ao iniciar os nós.
  Vêm do Fast DDS, que tenta fixar threads em núcleos, algo que o macOS não
  permite. São inofensivas.
- Comentários na linha de comando: no zsh, um `# comentário` colado no fim
  de um comando pode virar argumento. Por isso os comandos deste README não
  têm comentários na mesma linha.
- O simulador ocupa um núcleo inteiro. No Mac isso deixou os sensores
  lentos, e virou o maior problema da Parte 2 (ver seção 6).

---

## 3. Criar o pacote, separando o algoritmo do ROS

O pacote `labirinto` segue o modelo do `cg_teleop`: é um pacote `ament_python`
que depende de `rclpy` e `cg_interfaces`. A principal decisão tomada de arquitetura
foi separar os algoritmos dos nós ROS:

```
labirinto/
├── labirinto/
│   ├── busca.py              # grafo do labirinto, BFS e A* (sem ROS)
│   ├── exploracao.py         # explorador DFS e o mapa construído (sem ROS)
│   ├── parte1_navegacao.py   # nó ROS 2 da Parte 1
│   └── parte2_mapeamento.py  # nó ROS 2 da Parte 2
├── test/
│   ├── test_busca.py         # BFS e A* nos 11 mapas do jogo
│   └── test_exploracao.py    # exploração simulada nos 11 mapas do jogo
├── package.xml
└── setup.py
```

`busca.py` e `exploracao.py` só recebem matrizes e leituras de sensores e
devolvem rotas e decisões. Os nós só conversam com o simulador. Isso trouxe
duas vantagens:

1. Os algoritmos podiam ser testados sem abrir o jogo nos 11 mapas da
   pasta `src/cg/maps`.
2. A Parte 2 usa a mesma busca da Parte 1, então a comparação
   entre as rotas acaba sendo justa.

---

## 4. Parte 1: escolher o algoritmo de busca

O labirinto vira um grafo. Cada célula que não é parede é um nó, ligado às
vizinhas livres de cima, de baixo, da esquerda e da direita. Todo passo custa 1.

Por isso foram implementados dois algoritmos para comparar:

- BFS (busca em largura): O algoritmo explora em "ondas" ou "camadas" a partir do robô, primeiro
  todas as células a 1 passo, depois as a 2 passos, e assim por diante. Como
  todo passo custa 1, a primeira vez que a onda chega ao alvo é pelo caminho
  mais curto
- A\*: também encontra o caminho mais curto, mas ele expande primeiro nas
  células com menor `f = g + h`. `g` são os passos que já foram dados e `h` é a
  distância de Manhattan até o alvo. Como `h` não superestima a distância
  real, o resultado continua ótimo, e a busca visita menos células.

As duas guardam de onde veio cada célula (`veio_de`). No fim, reconstroem o
caminho de trás para frente e o convertem em comandos `up`/`down`/`left`/`right`,
que o nó envia um por um pelo `/move_command`.

Antes de rodar no simulador, os testes conferiram nos 11 mapas que as rotas são
válidas e que BFS e A\* chegam sempre ao mesmo tamanho de rota.

---

## 5. Parte 2: explorar sem mapa

Para essa parte o `/get_map` não podia ser utilizado, o robô começa de certa forma cego. Por isso foi pensado na exploração como um robô real faria.

Partindo da pergunta: *onde estou?* O robô não sabe sua posição no labirinto, só quanto já andou.
Por isso ele começa em (0, 0) e soma cada passo aceito, como a odometria
de um robô de verdade. O robot_pos e o target_pos que o /move_command
devolve não são usados para navegar.

*Como explorar?* Foi utilizado o DFS (busca em profundidade) com volta física:

1. Em cada célula nova, o robô lê os 8 sensores e anota no mapa as paredes, as
   células livres e o alvo, se aparecer.
2. Ele vai para um vizinho livre que ainda não visitou.
3. Num beco sem saída, ele volta uma célula pelo caminho de ida, que fica
   guardado em uma pilha.
4. Quando a pilha volta a ter só o início, toda a área alcançável foi visitada,
   e o robô está de novo no ponto de partida.

Durante a construção foram tomadas três decisões principais:

- **Explorar tudo sem parar ao ver o alvo.** Fazer o robô parar ao achar o alvo poderia
  deixar corredores sem explorar, e um deles poderia ser um atalho. Com a
  exploração completa, a rota no mapa construído garante o tamanho
  da rota ótima.
- **Não pisar no alvo durante a exploração.** Como o jogo acaba no alvo (seção
  1), ele é anotado mas não visitado. Isso não afeta a rota que termina nele.
- **Desconhecido conta como parede.** Na hora de planejar, o mapa construído
  vira uma matriz, e o que o robô não viu é tratado como parede. O plano só usa
  o que foi de fato observado.

Com o mapa pronto, os algoritmos BFS e A\* da Parte 1 calculam a rota, e o robô
executa ela até o alvo.

---

## 6. O maior problema com sensores atrasados

Nos testes offline, a Parte 2 funcionava em todos os mapas. No simulador de
verdade, ela parava com a mensagem de Nenhuma leitura dos sensores.

Foi medida a frequência real do tópico de sensores. O código publica a cada
0,01 s, ou seja, 100 mensagens por segundo, mas estava chegando apenas mais ou menos 4 por
segundo, com atrasos de até ~180 ms. A causa estava no simulador: o loop do
pygame rodava sem pausa ocupando um núcleo inteiro, e a thread do ROS que publica
os sensores quase não tinha vez para publicar.

Isso levava a um problema maior que a lentidão: depois de um passo, a última
mensagem recebida ainda podia ser de antes do passo, mostrando os vizinhos da
posição antiga. Isso acabaria estragando o mapa.

Por isso a solução teve duas partes:

- Leituras com horário. O callback da subscription recebe também o
  source_timestamp, o horário em que a mensagem foi publicada. O nó anota o
  horário em que cada movimento foi confirmado e só aceita leituras
  publicadas depois dele.
- Não ler na volta dos becos. Nas células já visitadas os sensores já
  foram lidos, então o robô não espera por eles na volta. Isso cortou cerca de
  metade das esperas.

Depois dessas correções o mapa construído passou a sair sem nenhuma célula errada.

---

## 7. Prova que funciona

Porém montar o mapa não era suficiente, era necessário mostrar que ele reproduz a Parte 1.
Por isso, no fim da exploração, depois que o mapa próprio já está pronto, o nó
da Parte 2 chama o `/get_map` como gabarito e faz três conferências:

1. confere cada célula anotada contra o mapa oficial;
2. conta quantas células livres do labirinto o robô conheceu;
3. calcula a rota no mapa oficial e compara com a rota do mapa construído.

Resultados com o simulador real:

| | `7.csv` (labirinto) | `test.csv` (área aberta) |
|---|---|---|
| Rota ótima (Parte 1) | 96 passos | 25 passos |
| Células visitadas pela BFS | 123 | 365 |
| Células visitadas pelo A\* | 105 | 207 |
| Exploração da Parte 2 | 780 passos, ~2 min | 1454 passos, ~3 min |
| Células erradas no mapa construído | 0 | 0 |
| Células livres conhecidas | 392 de 392 | 729 de 729 |
| Rota no mapa construído (Parte 2) | 96 passos, **idêntica** à da Parte 1 | 25 passos, **idêntica** à da Parte 1 |

O que esses números mostram:

- BFS e A\* encontram rotas do mesmo tamanho, e o A\* visita menos células.
- A diferença é grande na área aberta, onde a heurística aponta direto para o
  alvo. Nos corredores estreitos ela é menor, porque as paredes obrigam a busca
  a contornar.
- O tempo da exploração vem da espera pelos sensores, não dos algoritmos: cada
  busca leva menos de 1 ms.

Este foi o mapa que a Parte 2 construiu no labirinto `7.csv`, com a rota
calculada em cima dele (`S` início, `T` alvo, `*` rota, `#` parede):

```
#############################
#S#.#...........#...#.......#
#*#.#.#####.###.###.#.#####.#
#*#...#.....#...#...#...#...#
#*#.###.#####.###.#.###.#.#.#
#*#.#...#.....#...#.#...#.#.#
#*###.#######.#.#####.###.#.#
#***#.......#...#.......#.#.#
###*#####.#.#####.#######.#.#
#***#***#.#...#...#...#...#.#
#*###*#*###.#.#.###.#.#.#####
#*****#***#.#.......#.#.....#
#########*#.###########.###.#
#***..#***#.#.........#.#...#
#*#*###*###.#*T######.#.#.#.#
#*#*****#...#*#...#.#.#.#.#.#
#*###########*#.#.#.#.###.#.#
#*#....*****#*#.#.#.#.#...#.#
#*#.###*###*#*#.#.#.#.#.###.#
#*#.#.#***#***#.#...#...#...#
#*#.#.###*#####.#########.###
#*#.....#*****#.#.......#.#.#
#*###.#######*#.#.#####.#.#.#
#*#...#*******#...#...#...#.#
#*###.#*#######.###.#.#####.#
#***#.#*#...#...#...#...#...#
###*###*#.#.#.#######.#.#.#.#
#..*****#.#...........#...#.#
#############################
```

---

## 8. O que isso tem a ver com navegação autônoma

O projeto é uma versão menor do que o Nav2 faz num robô real:

| Neste projeto | Num robô real (Nav2) |
|---|---|
| Exploração e construção do mapa (Parte 2) | SLAM |
| BFS / A\* no grid | Planner Server (o NavFn usa A\*/Dijkstra) |
| Grid de células livres e ocupadas | Costmap |
| Posição pela soma dos passos | Odometria (`/odom`) |
| Sensores das 8 células vizinhas | LiDAR (`/scan`) |
| Leituras filtradas pelo horário | Sincronização por timestamp (tf2, filtros de mensagens) |

---

## Como rodar (aqui foi IA)

### Compilar

O pacote fica em `src/` do workspace do Culling Games, ao lado de `cg`,
`cg_interfaces` e `cg_teleop`. Na raiz do workspace:

**No Mac (RoboStack):**

```bash
micromamba activate ros_env
colcon build
source install/setup.zsh
```

**No Ubuntu:**

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

Repita a ativação do ambiente e o `source` em todo terminal novo.

### Executar

Terminal 1, o simulador:

```bash
ros2 run cg maze
```

Para um labirinto específico: `ros2 run cg maze -- --map 7.csv`.

Terminal 2, uma das partes:

```bash
ros2 run labirinto parte1
```

```bash
ros2 run labirinto parte2
```

Antes de rodar de novo, reinicie o labirinto, porque depois de chegar ao alvo o
jogo recusa movimentos:

```bash
ros2 service call /reset cg_interfaces/srv/Reset "{is_random: false}"
```

### Parâmetros

Os parâmetros são passados com `--ros-args -p nome:=valor`. Por exemplo:
`ros2 run labirinto parte2 --ros-args -p algoritmo:=astar`.

| Parâmetro | Nó | Padrão | Descrição |
|---|---|---|---|
| `algoritmo` | parte1, parte2 | `bfs` | `bfs` ou `astar` |
| `intervalo` | parte1 | `0.1` | segundos entre passos, para acompanhar o robô na janela |
| `intervalo` | parte2 | `0.0` | pausa extra entre passos da exploração |
| `verificar` | parte2 | `true` | compara o mapa construído com o oficial no final |
| `executar_rota` | parte2 | `true` | anda até o alvo pela rota do mapa construído |

### Testes

Os testes não precisam do simulador. Com o ambiente ativado:

```bash
cd src/labirinto
python -m pytest test -v
```

Eles rodam BFS, A\* e a exploração completa nos 11 mapas do jogo e conferem
que o mapa construído não tem erros e que a rota tem o tamanho ótimo
(29 testes).