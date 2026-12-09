# Roteiro do Leomax: Frente 2, Navegação com Nav2

> Guia de estudo para apresentar os **slides 7, 8 e 9** da apresentação "Robô no Armazém" (09/12/2026).
> Tudo aqui saiu do PDF dos slides e do código do pacote `navegacao_armazem/`: `config/nav2_params.yaml`, `scripts/previsao_obstaculos.py`, `scripts/testa_estacoes.py`, `launch/navegacao.launch.py` e `NOTAS.md`.

---

## Sumário

0. [Cola de 30 segundos (leia antes de subir)](#0-cola-de-30-segundos)
1. [Onde você entra na apresentação](#1-onde-você-entra-na-apresentação)
2. [Roteiro falado, slide por slide](#2-roteiro-falado-slide-por-slide)
3. [Slide 7 a fundo: Nav2, MPPI, footprint e 10 Hz](#3-slide-7-a-fundo-navegação-com-nav2)
4. [Slide 8 a fundo: previsão dos carrinhos](#4-slide-8-a-fundo-prever-onde-o-carrinho-vai-estar)
5. [Slide 9 a fundo: as cinco configurações](#5-slide-9-a-fundo-cinco-configurações-até-a-final)
6. [Como medimos (o `testa_estacoes.py`)](#6-como-medimos-o-testa_estacoespy)
7. [Integração com as outras frentes](#7-integração-com-as-outras-frentes)
8. [Números para decorar](#8-números-para-decorar)
9. [Perguntas que a banca pode fazer (com respostas)](#9-perguntas-que-a-banca-pode-fazer)
10. [Glossário](#10-glossário)

---

## 0. Cola de 30 segundos

- **O que é minha frente:** "o navegador". Pergunta que ela responde: *como chego lá sem bater?*
- **Nav2** = planejador global (**NavFn**, traça a rota no mapa todo) + controlador local (**MPPI**, decide a velocidade a cada 0,1 s) + **costmaps** (mapas de custo).
- **MPPI no lugar do DWB** por 3 motivos: **dá ré** (`vx_min: -0.3`), **confere o corpo inteiro** (`consider_footprint: true`) e **olha 4 s à frente** (40 passos × 0,1 s).
- **Corpo não centrado:** o `base_link` fica no eixo das rodas e o chassi vai para trás. Footprint `[[0.12, 0.17], [0.12, -0.17], [-0.32, -0.17], [-0.32, 0.17]]`. Girando, a traseira varre um círculo de **0,36 m**.
- **10 Hz:** o `/clock` do Gazebo sai a 10 Hz, então tudo foi ajustado a ele: `controller_frequency: 10`, `smoothing_frequency: 10`, `transform_tolerance: 0.5`.
- **Previsão** (`previsao_obstaculos.py`): **detectar → estimar → projetar (3 s) → pesar**. Usa **só o LiDAR**.
- **Custo gradual, nunca parede:** grade de 0 a 99, que vira custo até **251** (letal é 254). Previsão letal fazia o robô se ver cercado, parar e ser atingido.
- **Configurações:** A DWB (9 colisões) → B MPPI sem previsão (carrinho 1 bateu 3×) → C previsão como parede (robô cercado) → D gradual perto/parede longe (14 batidas, 9 m de erro) → **E gradual nos dois costmaps (final: 24/24 chegadas, 0 colisões)**.
- **Lição:** *a previsão precisa sugerir um desvio, não proibir uma região.*

---

## 1. Onde você entra na apresentação

### A apresentação inteira (15 slides)

| # | Slide | Quem fala |
|---|---|---|
| 1 | Capa: "Robô no Armazém" | Luis |
| 2 | O desafio | Luis |
| 3 | Três frentes, um contrato | Luis |
| 4 | Das práticas ao projeto | Luis |
| 5 | Ruído de propósito (Frente 1) | Luis |
| 6 | Onde eu estou? EKF, mapa, AMCL (Frente 1) | Luis |
| **7** | **Navegação com Nav2** | **Leomax** |
| **8** | **Prever onde o carrinho vai estar** | **Leomax** |
| **9** | **Cinco configurações até a final** | **Leomax** |
| 10 | Uma árvore que decide (Frente 3) | Marcos |
| 11 | O melhor caminho, por força bruta | Marcos |
| 12 | Quando a área de entrega fecha | Marcos |
| 13 | Resultados: 29,6 / 30 | (equipe) |
| 14 | Problemas e melhorias | (equipe) |
| 15 | Obrigado / Perguntas | (equipe) |

> Os slides 8 e 9 não têm o rótulo "LEOMAX" no topo, mas ficam entre o seu slide 7 e o "FRENTE 3 · MARCOS". São seus.

### O contrato das três frentes (slide 3)

```
 ┌───────────────┐  TF map→odom  ┌──────────────────┐ NavigateToPose ┌────────────────┐
 │ robo_armazem  │   + /map      │navegacao_armazem │◀───────────────│ missao_armazem │
 │  Frente 1     │──────────────▶│    Frente 2      │                │   Frente 3     │
 │ Luis: o corpo │               │ Leomax: navegador│                │ Marcos: gerente│
 └───────────────┘               └──────────────────┘                └────────────────┘
   "onde eu estou?"                "como chego lá sem bater?"         "o que fazer e em que ordem?"
```

- **O que eu recebo do Luis:** o `/map`, a TF `map → odom` (AMCL), a TF `odom → base_link` e a odometria `/odometry/filtered` (EKF), e o `/scan` do LiDAR.
- **O que eu entrego para o Marcos:** a ação `/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`). A árvore dele manda "vá para (x, y)" e meu Nav2 leva o robô até lá.
- **Substituto para testar sozinho** (a "decisão" do slide 3): enquanto não havia o mapa oficial, usei o `dev_slam.launch.py`, que sobe o `slam_toolbox` e publica `/map` e `map → odom` como o AMCL. Para o Nav2 tanto faz quem publica. E o `testa_estacoes.py` fez o papel da árvore do Marcos.

---

## 2. Roteiro falado, slide por slide

> Tempo sugerido: **3 a 4 minutos** para os três slides. Fale com as suas palavras; os textos abaixo são uma base.

### Transição (fim do slide 6, do Luis)

O Luis termina com o AMCL corrigindo a deriva e o mapa batendo com o mundo da prova. A ponte natural:

> "O Luis mostrou como o robô sabe **onde está**. Agora a pergunta é: **como ele chega lá sem bater?**"

### Slide 7: Navegação com Nav2 (~1 min 15 s)

> "A navegação usa o Nav2, a pilha de navegação padrão do ROS 2. Ela tem duas camadas.
>
> Em cima fica o **planejador global**, que olha o mapa inteiro e traça o caminho da estação atual até a próxima. Usamos o NavFn.
>
> Embaixo fica o **controlador local**, que a cada 0,1 segundo decide a velocidade do robô para seguir esse caminho. Começamos com o DWB, o padrão, e trocamos pelo **MPPI**. O MPPI simula **duas mil trajetórias possíveis**, quatro segundos à frente, dá nota para cada uma e fica com a de menor custo. Ele trouxe duas coisas que o DWB não tinha no nosso caso: **ele dá ré** e **confere o corpo inteiro do robô** contra os obstáculos.
>
> Isso importa porque o nosso robô tem o **corpo não centrado**: o ponto de referência fica no eixo das rodas, e o chassi se estende mais para trás. Quando ele gira no lugar, a traseira varre um círculo de 36 centímetros. As estações RACK ficam dentro do vão das prateleiras; com o DWB, que só andava para frente, o robô girava, batia a traseira no painel e ficou 39 segundos preso. Com o MPPI ele simplesmente dá ré e sai.
>
> Por fim, o **ritmo da simulação**: medimos que o relógio do Gazebo anda a 10 Hz. Qualquer coisa que pedíamos acima disso rodava a 10 Hz de qualquer jeito, então ajustamos o controle, o suavizador de velocidade e as tolerâncias de tempo a esse ritmo."

### Slide 8: Prever onde o carrinho vai estar (~1 min 15 s)

> "O maior problema foram os carrinhos. Eles andam em faixas fixas, a uns 35 centímetros por segundo, e **não desviam**. O mapa de custo do Nav2 só marca onde o obstáculo **está agora**. Então o robô entrava na faixa, ou parava nela, e era atingido.
>
> A solução foi **prever onde o carrinho vai estar**, usando **só o LiDAR do próprio robô**. São quatro passos.
>
> **Detectar:** comparamos a leitura atual do LiDAR com a de 0,6 segundo atrás. Se onde antes o laser passava livre agora tem alguma coisa, essa coisa se mexeu.
>
> **Estimar:** agrupamos esses pontos em objetos, acompanhamos cada um e calculamos a velocidade por uma reta de mínimos quadrados da posição no último segundo.
>
> **Projetar:** deslocamos o objeto pela velocidade e marcamos a faixa que ele vai varrer nos próximos **3 segundos**.
>
> **Pesar:** essa faixa vira **custo** nos dois mapas de custo do Nav2. Custo maior onde o carrinho chega primeiro.
>
> E a decisão mais importante: **custo gradual, nunca parede**. Quando a previsão entrava como parede, a faixa caía em cima do robô, ele se via cercado, parava... e era atingido."

### Slide 9: Cinco configurações até a final (~1 min)

> "Chegamos lá em cinco configurações, sempre medindo com um teste automático que visita as oito estações com os carrinhos andando.
>
> **A**, o DWB clássico: 9 colisões, e a localização se perdeu, porque o carrinho empurra o robô e a odometria não vê o empurrão.
>
> **B**, MPPI sem previsão: a primeira rodada passou, mas na segunda o carrinho 1 bateu três vezes.
>
> **C**, MPPI com a previsão como parede: o robô ficou cercado pela própria previsão, todas as trajetórias davam colisão, ele parou e foi atingido.
>
> **D**, previsão gradual perto e parede longe: o planejador global ficou sem caminho, o Nav2 parou o robô no cruzamento das duas faixas, e ele levou 14 batidas, com 9 metros de erro de localização.
>
> **E**, custo gradual nos dois mapas de custo, é a configuração final: três rodadas seguidas, 24 de 24 chegadas, nenhuma colisão.
>
> A lição: **a previsão precisa sugerir um desvio, não proibir uma região.**"

### Transição para o Marcos (slide 10)

> "Com o robô chegando com segurança em qualquer estação, falta decidir **para qual estação ir e em que ordem**. Isso é com o Marcos."

---

## 3. Slide 7 a fundo: Navegação com Nav2

### 3.1 O que é o Nav2 e o que sobe no nosso launch

O Nav2 é um conjunto de servidores ROS 2 (nós com ciclo de vida, *lifecycle nodes*), coordenados por uma árvore de comportamentos própria (o `bt_navigator`). O `launch/navegacao.launch.py` reaproveita o `navigation_launch.py` do `nav2_bringup` e sobe:

| Servidor | Plugin que usamos | Papel |
|---|---|---|
| `planner_server` | `nav2_navfn_planner/NavfnPlanner` | **Planejador global:** caminho no mapa inteiro |
| `controller_server` | `nav2_mppi_controller::MPPIController` | **Controlador local:** gera `cmd_vel` a 10 Hz |
| `smoother_server` | `nav2_smoother::SimpleSmoother` | Suaviza o caminho |
| `behavior_server` | `spin`, `backup`, `wait`, `drive_on_heading`... | **Recoveries**, quando o robô trava |
| `bt_navigator` | árvore `navigate_to_pose_w_replanning_and_recovery.xml` | Orquestra tudo: replaneja a 1 Hz e chama recoveries |
| `velocity_smoother` | — | Limita aceleração do `cmd_vel` |
| `waypoint_follower` | — | Sequência de poses (não usamos na prova) |
| `lifecycle_manager_navigation` | — | Ativa os nós na ordem certa (`autostart`) |
| `previsao_obstaculos.py` | **nosso** | Previsão dos carrinhos (slide 8) |

**Não sobe** AMCL nem `map_server`: isso é da Frente 1 (`robo_armazem/localizacao.launch.py`).

O trecho mais interessante do launch é o `RewrittenYaml`, que deixa ligar e desligar a previsão sem ter dois arquivos de parâmetros:

```python
parametros = RewrittenYaml(
    source_file=LaunchConfiguration('params_file'),
    param_rewrites={
        # liga/desliga a camada de previsão do costmap local
        'local_costmap.local_costmap.ros__parameters.previsao_layer.enabled':
            previsao_ligada,
        # o global lê /mapa_navegacao (mapa + previsão) ou o /map puro
        'global_costmap.global_costmap.ros__parameters.static_layer.map_topic':
            PythonExpression(["'/mapa_navegacao' if '", previsao_ligada,
                              "'.lower() == 'true' else '/map'"]),
    },
    convert_types=True)
```

- `RewrittenYaml` (de `nav2_common.launch`) reescreve chaves do YAML na hora do launch.
- `PythonExpression` avalia uma expressão Python com o valor do argumento: se `previsao:=true`, o tópico é `/mapa_navegacao`; senão, `/map`.
- **Por que precisa disso:** sem o nó de previsão, a `previsao_layer` esperaria para sempre uma grade que nunca chega e o global ficaria sem mapa.

### 3.2 Costmaps: os mapas de custo

O Nav2 não planeja sobre o mapa cru, e sim sobre **costmaps**: grades de 5 cm com um custo de 0 a 255 em cada célula.

| Custo | Significado |
|---|---|
| 0 | Livre |
| 1–252 | Custo crescente (perto de obstáculo, ou **a nossa previsão**) |
| 253 | *Inscribed*: o centro do robô aqui = o corpo encosta no obstáculo |
| **254** | **Letal**: obstáculo |
| 255 | Desconhecido |

Temos **dois** costmaps, cada um empilhando camadas (*layers*); o valor final de cada célula é o **máximo** das camadas (`use_maximum: True`):

| | Costmap **global** (para o NavFn) | Costmap **local** (para o MPPI) |
|---|---|---|
| Frame | `map` | `odom` |
| Tamanho | mapa inteiro | janela de **5 × 5 m** que anda com o robô (`rolling_window: true`) |
| Atualização | 2 Hz | 5 Hz |
| Camadas | `static_layer` (lê `/mapa_navegacao`), `obstacle_layer`, `inflation_layer` | `previsao_layer`, `obstacle_layer`, `inflation_layer` |

**Por que 5 × 5 m no local:** o MPPI simula 4 s à frente; a 0,5 m/s isso dá 2 m, então a janela precisa cobrir pelo menos 2 m para cada lado.

#### `obstacle_layer`: o que o LiDAR vê agora

```yaml
obstacle_layer:
  plugin: "nav2_costmap_2d::ObstacleLayer"
  observation_sources: scan
  scan:
    topic: /scan
    data_type: "LaserScan"
    marking: True        # marca onde o raio bateu
    clearing: True       # apaga as células por onde o raio passou livre
    inf_is_valid: True   # raio sem retorno (inf) também apaga
    obstacle_max_range: 5.5
    raytrace_max_range: 6.0
```

- `clearing: True` é o que faz o "rastro" do carrinho sumir do costmap quando ele sai do lugar.
- **`inf_is_valid: True`**: o LiDAR do Gazebo devolve `inf` quando o raio não bate em nada (36 de 360 leituras em HOME). Sem essa opção, esses raios eram descartados e não limpavam nada, deixando lixo no costmap.

#### `inflation_layer`: margem de segurança

```yaml
inflation_layer:
  plugin: "nav2_costmap_2d::InflationLayer"
  inflation_radius: 0.55
  cost_scaling_factor: 3.0
```

Em volta de cada obstáculo, o custo decai exponencialmente com a distância `d`:

```
custo(d) = 252 · exp(−cost_scaling_factor · (d − raio_inscrito))     até inflation_radius
```

Começamos com 0,45 m e subimos para **0,55 m** para o planejador passar mais longe dos painéis das prateleiras.

### 3.3 Planejador global: NavFn

```yaml
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_navfn_planner/NavfnPlanner"
      tolerance: 0.5      # aceita chegar até 0,5 m do objetivo se ele cair em custo alto
      use_astar: false    # Dijkstra
      allow_unknown: true # pode planejar por área desconhecida
```

- O NavFn calcula uma **função de navegação** (um campo de potencial) sobre o costmap global com **Dijkstra** (`use_astar: false`) e desce o gradiente desse campo do robô até o objetivo.
- Ele **soma o custo das células**: uma célula com custo 200 é "cara", mas atravessável. É isso que faz a previsão gradual funcionar: o NavFn **desvia da faixa quando o desvio compensa** e atravessa quando não há alternativa.
- `tolerance: 0.5`: se a estação cair dentro da inflação de uma prateleira (no modo aleatório as estações se deslocam até 0,25 m), ele ainda gera caminho.
- **Limitação conhecida:** o NavFn planeja para um **ponto**, não para o corpo inteiro. Quem cuida do corpo é o MPPI. Melhoria possível: Smac Hybrid-A* ou Smac Lattice, que consideram o footprint.

### 3.4 Controlador local: MPPI no lugar do DWB

#### Como o DWB funciona (e por que falhou)

O **DWB** (*Dynamic Window Approach*) amostra pares de velocidade (v, ω) dentro da "janela dinâmica" que o robô consegue atingir, simula cada um por pouco tempo com velocidade constante e pontua com críticos. Os problemas no nosso caso:

1. **Só andava para frente** na nossa configuração. Dentro do vão da RACK_D, girar no lugar batia a traseira no painel. Resultado: trecho RACK_D → HOME com **8 recoveries** ("No valid trajectories", "Collision Ahead - Exiting Spin") e **39 s parado**.
2. O crítico `ObstacleFootprint` do DWB **só proíbe células LETAIS**. Ele não penaliza ficar perto; a folga medida pelo LiDAR chegou a **2,7 cm** do painel.

#### Como o MPPI funciona

**MPPI = Model Predictive Path Integral.** É controle preditivo por amostragem:

1. Parte de uma **sequência nominal de comandos** para os próximos `time_steps` passos (40 passos × `model_dt` 0,1 s = **4 s**).
2. Gera **`batch_size` = 2000** variações, somando ruído gaussiano aos comandos (`vx_std: 0.2`, `wz_std: 0.4`).
3. **Simula** cada uma com o modelo do robô (`motion_model: "DiffDrive"`), obtendo 2000 trajetórias.
4. Cada **crítico** dá um custo a cada trajetória; o custo total é a soma ponderada.
5. Calcula pesos `w_k = exp(−(custo_k − custo_min) / temperature)` (um *softmax*): trajetórias baratas pesam muito, caras quase nada.
6. A nova sequência nominal é a **média ponderada** das 2000. Aplica o primeiro comando, desliza a janela e repete no próximo ciclo (0,1 s depois).

Diferente do DWB, o MPPI varia o comando **ao longo** da trajetória (pode, por exemplo, dar ré e depois virar) e não só escolhe um par (v, ω) constante.

#### A configuração do MPPI, linha a linha

```yaml
FollowPath:
  plugin: "nav2_mppi_controller::MPPIController"
  time_steps: 40        # 40 passos ...
  model_dt: 0.1         # ... de 0,1 s = 4 s à frente (model_dt = período do controller)
  batch_size: 2000      # 2000 trajetórias por ciclo
  vx_std: 0.2           # ruído da amostragem em vx
  wz_std: 0.4           # ruído da amostragem em ω
  vx_max: 0.5           # até 0,5 m/s para frente
  vx_min: -0.3          # ← PODE DAR RÉ a até 0,3 m/s
  vy_max: 0.0           # diferencial: não anda de lado
  wz_max: 1.5           # até 1,5 rad/s
  temperature: 0.3      # quão "seletiva" é a média ponderada
  gamma: 0.015          # peso do custo de controle (suavidade)
  motion_model: "DiffDrive"
  critics: ["ConstraintCritic", "CostCritic", "GoalCritic", "PathAlignCritic",
            "PathFollowCritic", "PathAngleCritic", "PreferForwardCritic"]
```

#### Os críticos

| Crítico | Peso | O que penaliza |
|---|---|---|
| `ConstraintCritic` | 4,0 | Velocidades fora dos limites |
| **`CostCritic`** | 3,81 | **Custo do costmap** ao longo da trajetória, com o **footprint inteiro** (`consider_footprint: true`). É aqui que a previsão e a inflação entram no MPPI |
| `GoalCritic` | 5,0 | Distância ao objetivo (perto dele, a menos de 1,4 m) |
| `PathAlignCritic` | 14,0 | Desalinhamento com o caminho do NavFn |
| `PathFollowCritic` | 5,0 | Não avançar ao longo do caminho |
| `PathAngleCritic` | 2,0 | Apontar muito diferente da direção do caminho |
| `PreferForwardCritic` | 5,0 | Andar de ré **sem necessidade** (ré é permitida, mas cara) |

O `CostCritic` em detalhe:

```yaml
CostCritic:
  cost_weight: 3.81
  critical_cost: 300.0
  consider_footprint: true   # confere o polígono do robô, não só o centro
  collision_cost: 1000000.0  # trajetória que encosta em célula letal é descartada na prática
  near_goal_distance: 0.5
  trajectory_point_step: 2
```

**Não tem `GoalAngleCritic` de propósito:** o avaliador não mede o ângulo final, então o robô não perde tempo girando no fim. Combina com:

```yaml
general_goal_checker:
  plugin: "nav2_controller::SimpleGoalChecker"
  xy_goal_tolerance: 0.20   # chegou = a 20 cm do objetivo (na estimativa)
  yaw_goal_tolerance: 3.14  # qualquer ângulo serve
```

Por que 0,20 m e não 0,25: somado ao erro de localização, 0,25 às vezes deixava a pose **real** a mais de 0,4 m da estação.

E o detector de travamento:

```yaml
progress_checker:
  plugin: "nav2_controller::SimpleProgressChecker"
  required_movement_radius: 0.5   # se não sair de um raio de 0,5 m ...
  movement_time_allowance: 10.0   # ... em 10 s, o controller falha → recoveries
```

Esperar um carrinho passar leva menos de 10 s, então isso não dispara à toa.

### 3.5 Corpo não centrado: o footprint

```yaml
# base_link no eixo das rodas: o robô vai de x -0,32 a +0,12 (com folga)
footprint: "[[0.12, 0.17], [0.12, -0.17], [-0.32, -0.17], [-0.32, 0.17]]"
footprint_padding: 0.0
robot_base_frame: base_link   # não existe base_footprint no my_robot
```

```
             y
             ▲
   (-0.32, 0.17) ┌──────────────────────┬────┐ (0.12, 0.17)
                 │       chassi         │    │
                 │   (vai para trás)    ●────┼──▶ x     ● = base_link (eixo das rodas)
                 │                      │    │
   (-0.32,-0.17) └──────────────────────┴────┘ (0.12, -0.17)
                 ◀────── 0,32 m ───────▶◀0,12▶
```

- **Corpo real** (do URDF): x de −0,30 a +0,10 m e y de −0,155 a +0,155 m. O footprint tem **2 cm de folga** em cada lado.
- **Raio de giro da traseira:** `√(0,32² + 0,17²) ≈ 0,36 m`. Ao girar no lugar, a frente varre pouco, mas a traseira varre um círculo de 36 cm. Um modelo de robô circular e centrado esconderia isso.
- **As estações RACK_B, RACK_C e RACK_D** (x = 3,25) ficam **dentro do vão das prateleiras**, a ~0,42 m do painel da ponta. As prateleiras D e E só têm painéis de colisão nas pontas e no meio abaixo de 0,73 m; o LiDAR, a 0,25 m do chão, só vê esses painéis. Girar ali bate a traseira. Por isso a ré do MPPI é decisiva.

### 3.6 Ritmo da simulação: tudo a 10 Hz

Medimos que o `/clock` do Gazebo sai a **10 Hz**. Consequências: o EKF publica `/odometry/filtered` e a TF `odom → base_link` a ~10 Hz, e **qualquer timer em tempo simulado roda no máximo a 10 Hz**.

| Parâmetro | Valor | Por quê |
|---|---|---|
| `controller_frequency` | 10,0 | Igual ao relógio. E `model_dt` do MPPI = 1/10 = 0,1 s |
| `velocity_smoother.smoothing_frequency` | 10,0 | Com 20 Hz, o timer rodava a 10 Hz de verdade e as **rampas de aceleração saíam pela metade** |
| `transform_tolerance` | **0,5 s** em todos os nós | O padrão (0,1 s) é **igual ao período da TF**; qualquer atraso fazia a TF "expirar" |
| `velocity_smoother.max_velocity` | `[0.5, 0.0, 1.5]` | O padrão do Nav2 limita a **0,26 m/s**; tem que acompanhar o MPPI |
| `odom_topic` | `/odometry/filtered` | Odometria do EKF (com o ruído de odometria). O `/odom` do diff_drive não tem esse ruído, então usar o EKF é "o mais honesto" |

```yaml
velocity_smoother:
  ros__parameters:
    smoothing_frequency: 10.0
    max_velocity: [0.5, 0.0, 1.5]
    min_velocity: [-0.3, 0.0, -1.5]   # a ré do MPPI também precisa passar aqui
    max_accel: [1.0, 0.0, 2.0]
    max_decel: [-1.0, 0.0, -2.0]
```

> Esse é o primeiro item de "Problemas encontrados" do slide 14: *"O relógio da simulação anda a 10 Hz: o que pedíamos acima disso rodava a 10 Hz."*

---

## 4. Slide 8 a fundo: Prever onde o carrinho vai estar

### 4.1 O problema

Três obstáculos móveis (`warehouse_task_challenge/config/dynamic_obstacles.json`), **cinemáticos** (movidos pelo `/gazebo/set_entity_state`, não desviam e empurram o robô):

| Obstáculo | Faixa (início → fim) | Velocidade | Tamanho |
|---|---|---|---|
| `cart_1` | (−2,15, −2,65) → (2,15, −2,65) | 0,38 m/s | 0,82 × 0,62 m |
| `cart_2` | (2,1, −3,75) → (2,1, −6,25) | 0,31 m/s | 0,92 × 0,64 m |
| `drum_1` (cilindro) | (−2,85, −5,25) → (−0,35, −5,25) | 0,34 m/s | — |

- A **PACK_A (0, −3)** fica a **4 cm** da faixa do carrinho 1 (y de −2,96 a −2,34), que fica sobre ela cerca de **60% do tempo**.
- A aproximação da **RACK_C** passa pela ponta da faixa do carrinho 2.
- O costmap só marca onde o obstáculo **está agora**; o robô entrava na faixa, ou parava nela, e era atingido.
- **Pior:** a colisão estraga a localização. O empurrão não aparece na odometria, então o erro foi de 0,1 m para 1,6 m e depois 3,3 m.

**Regra da prova:** o tópico `/challenge04/dynamic_obstacles/state` (diagnóstico do avaliador) **não pode ser usado**. Os obstáculos têm que ser percebidos pelo LiDAR. Por isso: *"A previsão usa só o LiDAR do próprio robô."*

### 4.2 Visão geral do nó `previsao_obstaculos.py`

```
 /scan ──▶ fila (espera a TF) ──▶ processar()
                                     │
            1. DETECTAR   pontos_moveis()   compara com o scan de 0,6 s atrás
            2. ESTIMAR    agrupar() + acompanhar() + Trilha.atualizar()   velocidade
            3. PROJETAR   publicar()        pontos deslocados por v·t, t = 0..3 s
            4. PESAR      grade_custo()     custo gradual 0..99
                                     │
     ┌───────────────────────────────┼──────────────────────────────────┐
     ▼                               ▼                                  ▼
 /obstaculos_moveis/custo      /mapa_navegacao                /obstaculos_moveis/previsao
 (8×8 m em volta do robô,      (/map + previsão, 2 Hz,        /obstaculos_moveis/marcadores
  frame odom, 10 Hz)            transient local)               (só para ver no RViz)
     │                               │
 previsao_layer (costmap LOCAL)  static_layer (costmap GLOBAL)
     │                               │
   MPPI                            NavFn
```

Parâmetros principais (declarados no `__init__` com `declare_parameter`, então dá para mudar com `--ros-args -p`):

| Parâmetro | Padrão | Significado |
|---|---|---|
| `frame_fixo` | `odom` | Frame onde os pontos ficam parados |
| `janela_s` | 0,6 | Compara com o scan de 0,6 s atrás |
| `margem_livre` | 0,15 m | Quanto o raio antigo tem que passar além do ponto |
| `alcance_max` | 6,0 m | Ignora pontos mais longe |
| `dist_cluster` | 0,3 m | Vizinhos no scan a menos disso = mesmo grupo |
| `min_pontos` | 3 | Grupo menor é ruído |
| `dist_associacao` | 0,6 m | Distância máxima para ligar grupo a trilha |
| `min_deteccoes` | 4 | Detecções para confirmar a trilha |
| `vel_min` / `vel_max` | 0,12 / 0,8 m/s | Faixa de velocidade aceita |
| `horizonte_s` | **3,0** | Quanto tempo à frente prever |
| `passo_s` | 0,2 | Passo da projeção (16 instantes: 0; 0,2; ...; 3,0) |
| `tempo_perda_s` | 0,8 | Trilha sem detecção por 0,8 s é apagada |
| `raio_nucleo` | 0,40 m | Custo máximo até essa distância |
| `raio_externo` | 0,85 m | Custo cai a zero nessa distância |
| `urgencia_final` | 0,5 | Peso da previsão em t = 3 s |
| `janela_custo_m` | 8,0 m | Lado da grade local |

### 4.3 Antes de detectar: a fila que espera a TF

Este foi o **problema 5** das notas, e é um ótimo detalhe técnico para mostrar domínio.

- O scan sai com carimbo ~0,06 s **à frente** do `/clock`, e a TF `odom → base_link` do EKF chega em média **0,1 s depois** (às vezes até 1 s).
- A primeira versão consultava a TF no instante do scan e **falhava sempre** (não detectava nada; foi por isso que na configuração B "a previsão não funcionava").
- Usar a TF mais recente também não serve: **girando**, 0,1 s de erro no rumo desloca todos os pontos e **o mundo inteiro parece se mover**.

**Solução: uma fila.** Cada scan espera a TF do **seu** instante:

```python
def scan_cb(self, msg):
    """Põe o scan na fila e processa, em ordem, os que já têm TF."""
    self.fila.append(msg)
    while self.fila:
        antigo = self.fila[0]
        atraso = (Time.from_msg(msg.header.stamp) -
                  Time.from_msg(antigo.header.stamp)).nanoseconds * 1e-9
        pose = self.pose_sensor(antigo)
        if pose is None:
            if atraso > 1.5:         # a TF não veio: desiste deste scan
                self.fila.popleft()
                self.n_sem_tf += 1
                continue
            break                    # espera a TF chegar (próximo scan)
        self.fila.popleft()
        self.processar(antigo, pose)
```

E a consulta da TF no instante exato:

```python
def pose_sensor(self, msg):
    stamp = Time.from_msg(msg.header.stamp)
    if not self.tf_buffer.can_transform(self.frame_fixo, msg.header.frame_id, stamp):
        return None
    tf = self.tf_buffer.lookup_transform(self.frame_fixo, msg.header.frame_id, stamp)
    tr = tf.transform
    return tr.translation.x, tr.translation.y, yaw_do_quaternio(tr.rotation)
```

- `can_transform(destino, origem, stamp)` pergunta se já existe TF para aquele instante.
- `lookup_transform(...)` devolve a pose do LiDAR no frame `odom` naquele instante.
- `TransformListener(self.tf_buffer, self, spin_thread=True)`: a TF roda numa **thread própria**. Sem isso, com o executor ocupado no callback do scan, a TF nunca chegaria.

E a conversão do quatérnio para o ângulo (yaw):

```python
def yaw_do_quaternio(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
```

### 4.4 Passo 1, DETECTAR: o que se mexeu entre uma leitura e a seguinte

**Por que no frame `odom`:** é contínuo (não pula como o `map` quando o AMCL corrige) e nele **objetos parados ficam parados**, mesmo com o robô andando. Então, se um ponto "aparece" onde antes era livre, foi o objeto que se mexeu, não o robô.

Primeiro, `processar()` calcula até onde cada raio viu espaço livre:

```python
r = np.asarray(msg.ranges, dtype=float)
ang = msg.angle_min + msg.angle_increment * np.arange(n)
valido = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
sem_retorno = np.isposinf(r) | (np.isfinite(r) & (r > msg.range_max))
# livre = alcance medido; sem retorno (inf) = livre até o alcance máximo; inválido = 0
livre = np.where(valido, r, np.where(sem_retorno, msg.range_max, 0.0))
```

Depois guarda isso no `historico` e escolhe como **referência** o scan de pelo menos 0,6 s atrás. Aí vem o coração da detecção:

```python
def pontos_moveis(self, r, ang, valido, xs, ys, yaw, ref):
    """Pontos que estão onde o scan de referência via espaço livre."""
    _, xr, yr, yawr, amin, inc, livre_ref = ref
    sel = valido & (r < self.alcance_max)
    # (a) ponto atual no frame odom
    px = xs + r[sel] * np.cos(ang[sel] + yaw)
    py = ys + r[sel] * np.sin(ang[sel] + yaw)
    # (b) o mesmo ponto visto do LiDAR na pose de REFERÊNCIA (0,6 s atrás)
    dx, dy = px - xr, py - yr
    rho = np.hypot(dx, dy)                                    # distância
    phi = np.mod(np.arctan2(dy, dx) - yawr - amin, 2.0 * math.pi)
    idx = np.rint(phi / inc).astype(int) % nref               # qual raio antigo
    # (c) menor alcance livre entre esse raio e os dois vizinhos
    livre = np.minimum(np.minimum(livre_ref[idx], livre_ref[(idx - 1) % nref]),
                       livre_ref[(idx + 1) % nref])
    # (d) MÓVEL: o raio antigo passava ALÉM do ponto (+15 cm de margem)
    movel = livre > rho + self.margem_livre
    return np.column_stack([px[movel], py[movel]])
```

Em palavras:

1. **(a)** Converte cada leitura (distância `r`, ângulo `ang`) para x, y no frame `odom`, usando a pose do LiDAR (`xs`, `ys`, `yaw`). É a conversão polar → cartesiana + rotação + translação.
2. **(b)** Pergunta: "se eu estivesse onde estava 0,6 s atrás, em que raio e a que distância eu veria esse ponto?"
3. **(c)** Pega o alcance livre daquele raio antigo. Usa o **mínimo com os dois vizinhos** para evitar falsos positivos na borda dos objetos e em paredes rasantes.
4. **(d)** Se o raio antigo passava **mais de 15 cm além** do ponto, aquele lugar estava livre e agora tem algo: **o ponto é de um objeto que se moveu**.

Tudo é **vetorizado com NumPy** (sem laço em Python sobre os 360 raios), por isso roda a 10 Hz com folga.

### 4.5 Passo 2, ESTIMAR: a velocidade de cada obstáculo

**Agrupar** (`agrupar`): os pontos móveis vêm na ordem do scan; vizinhos a menos de 0,3 m formam um grupo.

```python
for p_ant, p in zip(pts[:-1], pts[1:]):
    if np.hypot(*(p - p_ant)) <= self.dist_cluster:
        atual.append(p)
    else:
        grupos.append(np.array(atual))
        atual = [p]
```

Mais dois detalhes: o scan **dá a volta** (360°), então o último grupo é juntado ao primeiro se encostam; e grupos com centros a menos de 0,6 m são unidos (mesmo objeto). Grupos com menos de 3 pontos são descartados.

**Acompanhar** (`acompanhar`): cada grupo é ligado à **trilha** (objeto acompanhado ao longo do tempo) cujo **centro previsto** está mais perto (até 0,6 m). Se nenhuma serve, nasce uma trilha nova. Trilha sem detecção por 0,8 s é apagada. É uma associação gulosa por vizinho mais próximo.

```python
for g in grupos:
    c = g.mean(axis=0)
    melhor, dmin = None, self.dist_associacao
    for tr in livres:
        d = float(np.hypot(*(tr.centro_previsto(t) - c)))
        if d < dmin:
            melhor, dmin = tr, d
    if melhor is not None:
        melhor.atualizar(t, c, g)
        livres.remove(melhor)
    else:
        self.trilhas.append(Trilha(self.proximo_id, t, c, g))
        self.proximo_id += 1
```

**Velocidade por mínimos quadrados** (`Trilha.atualizar`): guarda `(t, cx, cy)` do último ~1 s e ajusta uma reta da posição contra o tempo. A inclinação da reta é a velocidade:

```python
h = np.array(self.hist)                 # colunas: t, cx, cy
tt = h[:, 0] - h[:, 0].mean()           # tempo centrado
den = float((tt * tt).sum())
self.vel = np.array([(tt * (h[:, 1] - h[:, 1].mean())).sum() / den,
                     (tt * (h[:, 2] - h[:, 2].mean())).sum() / den])
```

Isso é a fórmula fechada da regressão linear:

```
        Σ (tᵢ − t̄)(xᵢ − x̄)
  vx = ────────────────────        (idem para vy)
          Σ (tᵢ − t̄)²
```

Por que reta e não "posição atual menos posição anterior": a diferença de dois pontos amplifica o ruído do LiDAR; a reta de ~10 medidas média esse ruído.

**Confirmação** (`confirmada`): a trilha só vira previsão se foi vista em **≥ 4 scans**, por **≥ 0,4 s**, com velocidade entre **0,12 e 0,8 m/s**.

```python
def confirmada(self, tr):
    v = float(np.hypot(*tr.vel))
    return (tr.deteccoes >= self.min_deteccoes and tr.duracao() >= 0.4
            and self.vel_min <= v <= self.vel_max)
```

Por que o teto de 0,8 m/s: os carrinhos andam a até 0,38 m/s. Acima de 0,8 é ruído; por exemplo, quando o robô é **empurrado numa batida**, a odometria não vê e o mundo inteiro parece andar.

### 4.6 Passo 3, PROJETAR: onde ele vai estar nos próximos 3 segundos

Em `publicar()`: para cada trilha confirmada, os pontos do objeto são deslocados por `v·t` para t de 0 a 3 s, de 0,2 em 0,2 s. O resultado é a **faixa que o carrinho vai varrer**:

```python
tempos = np.arange(0.0, self.horizonte + 1e-6, self.passo)   # 0, 0.2, ..., 3.0
for tr in self.trilhas:
    if not self.confirmada(tr) or t - tr.t_ultimo > 0.3:
        continue
    atraso = t - tr.t_ultimo
    for dt in tempos:
        desloc = tr.vel * (dt + atraso)
        for p in tr.pontos:
            pontos.append((p[0] + desloc[0], p[1] + desloc[1], Z_PREVISAO))
            tempos_pontos.append(dt)        # guarda QUANDO o carrinho chega ali
```

- Modelo de **velocidade constante**.
- Guarda o **tempo** de cada ponto previsto, que será usado no passo 4 (urgência).
- Publica também a nuvem `/obstaculos_moveis/previsao` (PointCloud2) e setas `/obstaculos_moveis/marcadores` para ver no RViz.

### 4.7 Passo 4, PESAR: a região vira custo nos costmaps

A fórmula do custo de cada célula:

```
custo(célula) = máximo, sobre os pontos previstos p, de   urgência(t_p) · f(distância até p)

f(d) = 1                          se d ≤ 0,40 m      (raio_nucleo)
     = (0,85 − d) / 0,45          se 0,40 < d < 0,85
     = 0                          se d ≥ 0,85 m      (raio_externo)

urgência: 1,0 (t = 0)  →  0,5 (t = 3 s), em 4 níveis: 1,0 · 0,83 · 0,67 · 0,5
```

- **0,40 m** de núcleo: o robô gira num círculo de 0,36 m.
- **Urgência:** onde o carrinho chega **antes** custa mais. Uma região que ele só alcança em 3 s é "evite se der", não "fuja".

O código (`grade_custo`) usa a **transformada de distância** do SciPy, que calcula, para cada célula, a distância até o ponto previsto mais próximo, de uma vez só:

```python
for k in range(N_NIVEIS):                          # 4 faixas de tempo
    sel = nivel <= k                               # pontos que chegam até o fim da faixa k
    livre = np.ones(sub.shape, dtype=bool)
    livre[iy[sel] - y0, ix[sel] - x0] = False      # marca os pontos previstos
    dist = distance_transform_edt(livre) * res     # distância (m) de cada célula ao ponto mais próximo
    urg = 1.0 - (1.0 - self.urgencia_final) * k / max(N_NIVEIS - 1, 1)
    np.maximum(sub, urg * np.clip((self.raio_externo - dist) / faixa, 0.0, 1.0), out=sub)
return np.rint(grade * CUSTO_MAX).astype(np.int8)  # 0 a 99
```

- `distance_transform_edt` (*Euclidean Distance Transform*) é muito mais rápido que medir a distância de cada célula a cada ponto.
- Só calcula no **retângulo em volta dos pontos** (`sub`), não na grade inteira.
- `np.clip((0,85 − d) / 0,45, 0, 1)` é exatamente o `f(d)` acima.
- `np.maximum(..., out=sub)` mantém o maior custo entre os níveis.

#### Por que 99 e não 100: o "nunca parede" no código

```python
# Maior valor da grade: 99 → custo 251 no costmap. 100 seria letal (254).
CUSTO_MAX = 99
```

A grade é uma `OccupancyGrid` (valores de 0 a 100). No costmap, com **`trinary_costmap: False`**, a `StaticLayer` converte o valor **proporcionalmente**: `custo = valor / 100 · 254`. Então 99 vira **251**: alto, mas **nunca letal**. Com o padrão (`trinary_costmap: True`), a grade viraria só livre/ocupado, e a previsão seria parede de novo.

#### Como entra em cada costmap

**Local (MPPI):** uma `StaticLayer` "emprestada" que, em vez do mapa, lê a grade de 8 × 8 m em volta do robô:

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      plugins: ["previsao_layer", "obstacle_layer", "inflation_layer"]
      trinary_costmap: False    # 0..99 vira custo proporcional, não só livre/ocupado
      use_maximum: True         # camadas combinam pelo máximo
      lethal_cost_threshold: 100
      previsao_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        map_topic: /obstaculos_moveis/custo
        map_subscribe_transient_local: False
        subscribe_to_updates: False
        footprint_clearing_enabled: False
```

**Global (NavFn):** o nó republica o `/map` com a previsão somada por cima, em `/mapa_navegacao`, e a `static_layer` do global lê esse tópico no lugar do `/map`:

```python
def publicar_mapa_navegacao(self):
    dados = np.frombuffer(array.array('b', mapa.data).tobytes(), dtype=np.int8)
    saida = dados.copy()
    pts_mapa = self.para_frame(pts, mapa.header.frame_id)        # odom → map
    faixa = self.grade_custo(info.origin.position.x, info.origin.position.y,
                             info.resolution, nx, ny, pts_mapa, tempos).ravel()
    maior = faixa > saida
    saida[maior] = faixa[maior]          # célula = máximo(mapa, previsão)
    ...
    self.pub_mapa.publish(msg)
```

- Paredes (100) continuam letais; desconhecido (−1) continua desconhecido.
- Publica a **2 Hz** (`periodo_mapa_s: 0.5`) com QoS **transient local** (*latched*): quem se inscreve depois recebe a última mensagem, como acontece com o `/map`.
- `para_frame()` converte os pontos de `odom` para `map` com a TF mais recente (rotação 2D + translação).

**Por que não uma segunda `StaticLayer` no global?** Porque a `StaticLayer` **redimensiona o costmap** para o tamanho da grade que recebe. A cada grade de 8 × 8 m o costmap global encolheria e **apagaria o mapa**. Daí o truque de republicar o mapa inteiro com a previsão somada.

**E a colisão de verdade?** Continua sendo o carrinho visto no `/scan` pela `obstacle_layer`, que é letal. A previsão é só uma **sugestão** de onde não ficar.

---

## 5. Slide 9 a fundo: Cinco configurações até a final

**Protocolo de teste:** sequência HOME → RACK_A → AUDIT → RACK_B → PACK_A → RACK_C → PACK_B → RACK_D → HOME (8 trechos, ~35–40 m), localização por SLAM, obstáculos andando, `noise_scale` 1 e ruído no movimento ligado. Ela foi escolhida porque passa por todas as estações e **cruza as rotas dos três obstáculos**.

### A história de cada configuração

#### Config. 0 (referência, não está no slide): DWB com obstáculos **parados**
8/8, 86 s, 0 colisões, mas folga mínima de **2,7 cm** do painel. Mostra que o problema real são os obstáculos móveis.

#### A: DWB clássico → 9 colisões, localização perdida
- v 0,5 m/s, ω 1,5 rad/s, inflação 0,45, tolerância 0,25.
- Rodada 1: 8/8 chegadas, mas **8 recoveries, 9 colisões, 39,3 s parado** (preso no vão da RACK_D).
- Rodada 2: só **4/8** chegadas, erro de até **3,2 m**, SLAM perdido (o carrinho empurra, a odometria não vê).

#### B: MPPI sem previsão → carrinho 1 bateu 3 vezes
- MPPI, inflação 0,55, tolerância 0,20. (A previsão existia, mas não funcionava por causa da TF atrasada.)
- Rodada 1 passou: 8/8, 1 recovery, 0 colisões. **O MPPI resolveu o vão das prateleiras.**
- Rodada 2: o **carrinho 1 bateu 3 vezes**. Teste interrompido. O MPPI só vê onde o carrinho **está**.

#### C: MPPI + previsão como parede → robô cercado pela previsão
- A previsão entrava nos dois costmaps como **obstáculo letal** (uma `ObstacleLayer` lendo a nuvem de pontos).
- Rodadas 1 e 2 passaram. Na rodada 3, trecho RACK_B → PACK_A, o robô estava em (1,54, −3,21), **entre a ponta da faixa do carrinho 2 e a faixa do carrinho 1**, quando as duas faixas previstas encostaram nele.
- Com células letais em volta do footprint, **todas as 2000 trajetórias do MPPI davam colisão** (`Optimizer fail to compute path`).
- Recoveries: BackUp e Spin falharam (`Collision Ahead`); o **Wait deixou o robô parado 5 s**; o carrinho 1 bateu nele **durante o Wait**.
- A PACK_A teve 6, 4 e 11 recoveries nas três rodadas.

#### D: gradual perto, parede longe → 14 batidas, 9 m de erro
- Previsão gradual só no costmap **local**; o **global** continuava letal.
- Rodada 1: perfeita, nenhum recovery.
- Rodada 2: a faixa **letal do global** caiu sobre o robô no cruzamento entre o fim da faixa do carrinho 1 e o começo da do carrinho 2, por volta de (2,3, −3,0). O **NavFn não achou caminho** (`failed to create plan with tolerance 0.50`), a árvore do Nav2 **cancelou o controller** (`Goal was canceled. Stopping the robot`). Parado ali, o robô foi atingido **14 vezes** pelos dois carrinhos e o SLAM se perdeu (**erro de 9 m**, 114 recoveries).
- Lição: não basta o MPPI ter saída; o **planejador** também precisa sempre ter caminho.

#### E: gradual nos dois mapas de custo → configuração final

| Rodada | Chegadas | Tempo | Erro médio / máx | Recoveries | Colisões | Maior parada | Dist. mín. ao carrinho |
|---|---|---|---|---|---|---|---|
| 1 | 8/8 | 142 s | 0,21 / 0,29 m | 3 | 0 | 4,1 s | 0,05 m |
| 2 | 8/8 | 118 s | 0,20 / 0,25 m | 0 | 0 | 2,5 s | 0,08 m |
| 3 | 8/8 | 125 s | 0,20 / 0,25 m | 0 | 0 | 2,8 s | 0,14 m |

**3 rodadas seguidas aprovadas, 24/24 chegadas, erro máximo de 0,29 m da pose real, zero colisões.**

### A lição, explicada

> *"A previsão precisa sugerir um desvio, não proibir uma região."*

Com previsão **letal**, quando o carrinho vem na direção do robô, a faixa cai **em cima dele**. Do ponto de vista do Nav2, o robô já está "dentro da parede": nenhuma trajetória é válida, nenhum caminho existe, e o comportamento padrão é **parar**. Parar dentro da faixa é exatamente o pior a fazer.

Com previsão **gradual**, o robô dentro da faixa vê um custo alto, mas finito, e **o caminho mais barato é sair dela**. O NavFn sempre acha caminho, o MPPI sempre tem saída.

### Pontos fracos da configuração final (seja honesto se perguntarem)

- A margem para os carrinhos ainda é pequena em dois trechos: **5 cm** do carrinho 1 na PACK_A e **8 cm** do carrinho 2 na RACK_C.
- Velocidade constante: os carrinhos **invertem o sentido no fim da faixa** e a previsão "passa do fim".
- As trilhas se perdem e são recriadas com frequência (cada recriação deixa ~0,4 s sem previsão), e a velocidade às vezes sai alta (0,5 m/s para carrinhos de 0,31–0,38 m/s).
- Não testamos `mission.randomize: true` (estações deslocadas até 0,25 m) no teste de estações.

---

## 6. Como medimos (o `testa_estacoes.py`)

Teste automático que faz o papel da árvore da Frente 3. Usa o **`nav2_simple_commander`**:

```python
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

nav = BasicNavigator(node_name='testa_estacoes_navegador')
...
if not nav.goToPose(objetivo(alvo[0], alvo[1], yaw)):    # manda o NavigateToPose
    resultado = TaskResult.FAILED
else:
    while not nav.isTaskComplete():                       # espera terminar
        fb = nav.getFeedback()                            # feedback da ação
        if fb is not None:
            recoveries = max(recoveries, fb.number_of_recoveries)
        if agora - t0 > p['tempo_max_trecho']:
            nav.cancelTask()                              # 180 s sem chegar: cancela
    resultado = nav.getResult()                           # SUCCEEDED / FAILED / CANCELED
```

| Método | O que faz |
|---|---|
| `BasicNavigator(...)` | Cliente pronto da ação `NavigateToPose` |
| `goToPose(pose)` | Envia o objetivo (PoseStamped no frame `map`) |
| `isTaskComplete()` | `True` quando a ação termina |
| `getFeedback()` | Distância restante, número de recoveries, tempo |
| `cancelTask()` | Cancela o objetivo |
| `getResult()` | `TaskResult.SUCCEEDED`, `FAILED` ou `CANCELED` |

**O yaw do objetivo** aponta na direção da viagem (`atan2(Δy, Δx)`), para o robô não girar no fim. A árvore do Marcos faz o mesmo.

**O que conta como sucesso:**

- **Chegada:** SUCCEEDED do Nav2 **e** pose **real** (`/ground_truth`) a menos de **0,4 m** da estação. (O avaliador aceita 0,65 m; usamos um critério mais rígido.)
- **Erro de localização:** TF `map → base_link` contra o `/ground_truth` no fim do trecho.
- **Travamento:** maior tempo sem sair de um círculo de 0,10 m.
- **Colisão com obstáculo móvel:** sobreposição entre o corpo real do robô (x −0,30 a +0,10, y ±0,155) e a forma exata de cada obstáculo (poses do `/gazebo/model_states`, tamanhos do `dynamic_obstacles.json`). É um teste de interseção de polígonos (eixos separadores).
- **Contato com prateleira/parede:** folga do LiDAR abaixo de 2 cm em 2 scans seguidos.

**Importante:** `/ground_truth` e `/gazebo/model_states` são usados **só para medir**. A navegação recebe apenas as coordenadas das estações.

Uso:

```bash
ros2 run navegacao_armazem testa_estacoes.py --ros-args -p rodadas:=3 -p csv:=/tmp/testes.csv
ros2 run navegacao_armazem testa_estacoes.py --ros-args -p localizador:=amcl   # com o AMCL do Luis
```

Detalhe curioso (problema 7): o parâmetro `rotulo` **não pode ter `:`**, porque o `--ros-args` lê o valor como YAML.

---

## 7. Integração com as outras frentes

**Como rodar o sistema todo:**

```bash
ros2 launch warehouse_task_challenge arena.launch.py   # terminal 1: arena e avaliador
ros2 launch robo_armazem sistema.launch.py             # terminal 2: tudo
```

O `sistema.launch.py` sobe em sequência: robô (0 s), localização (5 s), **navegação (10 s)** e missão (20 s). Ele inclui o `navegacao.launch.py` **sem argumentos**, por isso os valores padrão do launch são os da prova (`previsao:=true`, `use_sim_time:=true`, `autostart:=true`).

**Desenvolvimento, cada um num terminal:**

```bash
ros2 launch warehouse_task_challenge arena.launch.py
ros2 launch robo_armazem robo.launch.py
ros2 launch navegacao_armazem dev_slam.launch.py        # dublê da localização (SLAM) + RViz
ros2 launch navegacao_armazem navegacao.launch.py
ros2 run navegacao_armazem testa_estacoes.py
```

**Como a árvore do Marcos chama o meu Nav2** (`missao_armazem/src/nos.cpp`), em C++:

```cpp
NavigateToPose::Goal goal;
goal.pose.header.frame_id = ctx_->frame_mapa;          // "map"
goal.pose.pose.position.x = destino.x;
goal.pose.pose.position.y = destino.y;
goal.pose.pose.orientation.z = std::sin(yaw / 2.0);    // yaw → quatérnio (só eixo z)
goal.pose.pose.orientation.w = std::cos(yaw / 2.0);
cliente->async_send_goal(goal, opcoes);                // ação assíncrona
```

**O acordo sobre a chegada (resolvido em 08/12):** o avaliador dá `ARRIVED` a 0,65 m da estação. Se a árvore cancelasse o Nav2 nesse instante, o robô pararia onde estivesse, e perto da PACK_A isso pode ser **dentro da faixa do carrinho 1**. Decisão: a árvore manda o `complete` no `ARRIVED` e **deixa o Nav2 terminar**; o próximo objetivo substitui o atual. O cancelamento imediato ficou atrás do parâmetro `cancelar_nav2_na_chegada` (padrão `false`) do `missao.yaml`.

**Problema de integração do slide 14:** *"Na integração, um parâmetro da localização vazava para o Nav2, que não subia."* É por isso que o `nav2_params.yaml` **não tem** `amcl` nem `map_server`: cada frente tem seu próprio arquivo.

**Resultado final (slide 13):** **29,6 / 30** de média em 3 rodadas do perfil oficial, **7 de 7 tarefas** em todas (29,60 · 29,69 · 29,64; 79 s, 62 s, 72 s).

---

## 8. Números para decorar

| Número | O que é |
|---|---|
| **10 Hz** | `/clock` do Gazebo, `controller_frequency`, `smoothing_frequency` |
| **0,5 s** | `transform_tolerance` em todos os nós (padrão 0,1 s = período da TF) |
| **2000** | Trajetórias simuladas pelo MPPI a cada ciclo |
| **40 × 0,1 s = 4 s** | Horizonte do MPPI |
| **0,5 m/s / −0,3 m/s / 1,5 rad/s** | Velocidade máx. para frente / ré / giro |
| **0,26 m/s** | Limite padrão do `velocity_smoother` (que tivemos que subir) |
| **−0,32 a +0,12 m, ±0,17 m** | Footprint (corpo real −0,30 a +0,10, ±0,155) |
| **0,36 m** | Raio que a traseira varre girando no lugar |
| **0,55 m** | `inflation_radius` (era 0,45) |
| **5 × 5 m** | Costmap local |
| **0,20 m** | `xy_goal_tolerance` (yaw: 3,14, qualquer ângulo) |
| **0,6 s** | Janela de comparação de scans na detecção |
| **3 s** | Horizonte da previsão (passo 0,2 s) |
| **4 / 0,4 s / 0,12–0,8 m/s** | Critérios para confirmar uma trilha |
| **0,40 m / 0,85 m** | Núcleo / borda do custo gradual |
| **99 → 251** | Valor máximo da grade → custo no costmap (letal = 254) |
| **0,31–0,38 m/s** | Velocidade dos carrinhos |
| **4 cm / 60%** | PACK_A até a faixa do carrinho 1 / tempo que o carrinho fica sobre ela |
| **39 s, 8 recoveries** | Robô preso no vão da RACK_D com o DWB |
| **9 / 3 / 14** | Colisões na A / batidas do carrinho 1 na B / batidas na D |
| **9 m** | Erro de localização na D |
| **24/24, 0 colisões** | Configuração E (3 rodadas) |
| **29,6 / 30** | Nota média final da equipe |

---

## 9. Perguntas que a banca pode fazer

**Por que MPPI e não DWB?**
O DWB só andava para frente e o robô ficava preso no vão das prateleiras, onde girar no lugar batia a traseira. Além disso, o crítico de footprint do DWB só proíbe células letais e não penaliza a proximidade. O MPPI dá ré (`vx_min: -0.3`), confere o footprint inteiro no `CostCritic` e simula 4 s à frente, então reage antes aos obstáculos e à previsão.

**E o Regulated Pure Pursuit (RPP)?**
O RPP segue o caminho geometricamente e só reduz a velocidade perto de obstáculos; ele não desvia de nada que não esteja no caminho global. Com obstáculos móveis, precisávamos de um controlador que **otimiza** a trajetória contra o costmap, como o MPPI.

**Por que NavFn e não Smac?**
O NavFn é simples, rápido e funcionou: com custo gradual ele desvia das faixas. A limitação é que planeja para um ponto, não para o corpo inteiro. O Smac Hybrid-A* ou Lattice consideraria o footprint e está na lista de melhorias.

**O que é um costmap e por que dois?**
Grade de custo de 0 a 255. O global (frame `map`, mapa inteiro) serve para o planejador traçar a rota; o local (frame `odom`, janela de 5 × 5 m que anda com o robô) serve para o controlador reagir rápido ao que o LiDAR vê.

**Por que o costmap local fica no frame `odom` e não `map`?**
O `odom` é contínuo; o `map` pode dar saltos quando o AMCL corrige a pose. Para reagir rápido a obstáculos perto do robô, um frame sem saltos é melhor. Pelo mesmo motivo, a previsão trabalha em `odom`.

**Por que não usar o tópico do avaliador com a posição dos obstáculos?**
A regra da prova exige que os obstáculos sejam percebidos pelo LiDAR. O `/challenge04/dynamic_obstacles/state` é diagnóstico, e não usamos.

**Como vocês sabem que um ponto é móvel e não uma parede?**
No frame `odom`, objetos parados ficam parados. Comparamos com o scan de 0,6 s atrás: se naquela direção o raio antigo passava mais de 15 cm além do ponto atual, o lugar estava livre e agora tem algo. Usamos o mínimo com os raios vizinhos para evitar falso positivo em bordas e paredes rasantes. E a trilha só é confirmada com 4 detecções, 0,4 s e velocidade plausível.

**Por que 3 segundos de horizonte?**
A ~0,35 m/s, o carrinho anda ~1 m em 3 s, mais que o tamanho dele. É tempo suficiente para o robô sair da faixa (a 0,5 m/s ele anda 1,5 m) sem marcar áreas enormes que bloqueariam corredores à toa. Além disso, a urgência cai para 0,5 no fim, então o futuro distante pesa menos.

**Por que não um filtro de Kalman por trilha?**
Começamos com mínimos quadrados no último segundo, que é simples e já dá a velocidade com boa precisão para movimento retilíneo uniforme. O Kalman é a melhoria natural: suavizaria a velocidade e manteria a trilha quando ela some por alguns scans. Está na lista de melhorias.

**O que acontece quando o carrinho inverte no fim da faixa?**
A previsão por velocidade constante passa do fim da faixa por alguns instantes, e no primeiro momento depois da inversão a velocidade estimada ainda está errada. É um ponto fraco conhecido; como o custo é gradual, um erro de previsão não trava o robô.

**Por que `trinary_costmap: False`?**
Com o padrão (`True`), a `StaticLayer` transforma a grade em só três valores: livre, ocupado ou desconhecido. A previsão viraria parede. Com `False`, o valor 0–99 vira custo proporcional, até 251.

**Por que a previsão no global não é uma segunda camada?**
A `StaticLayer` redimensiona o costmap para o tamanho da grade recebida. Uma segunda `StaticLayer` com a grade de 8 × 8 m encolheria o costmap global e apagaria o mapa. Por isso o nó republica o `/map` inteiro com a previsão somada em `/mapa_navegacao`.

**O que o Nav2 faz quando o robô trava?**
A árvore padrão do `bt_navigator` (`navigate_to_pose_w_replanning_and_recovery.xml`) replaneja a 1 Hz e, quando o controller falha, tenta recoveries: limpar os costmaps, Spin, Wait e BackUp. O `progress_checker` declara travamento se o robô não sair de 0,5 m em 10 s.

**Por que o yaw não importa?**
O avaliador só mede a distância até a estação (até 0,65 m). Por isso `yaw_goal_tolerance: 3.14` e nenhum `GoalAngleCritic`: o robô não perde tempo girando no fim.

**O que é `inf_is_valid`?**
O LiDAR do Gazebo devolve `inf` quando o raio não bate em nada (36 de 360 leituras em HOME). Com `inf_is_valid: True`, esses raios também limpam o costmap até o alcance do raytrace; sem isso, rastros de obstáculos ficavam para trás.

**Por que a colisão estraga a localização?**
O carrinho é cinemático e empurra o robô. O empurrão não passa pelas rodas, então a odometria e o EKF não o veem, e a estimativa diverge da realidade (de 0,1 m para 3,3 m). Na configuração D chegou a 9 m. Mais um motivo para não deixar o carrinho encostar.

**O que vocês melhorariam?** (slide 14)
- **Esperar o carrinho passar** antes de entrar na faixa da PACK_A.
- Ligar a **camada de segurança do Nav2** (o *Collision Monitor*), que freia antes de um contato.
- Subir a velocidade aos poucos (0,7–0,8 m/s), medindo colisões e tempo a cada passo.
- Previsão melhor: Kalman por trilha e forma do obstáculo inteira.
- Mais margem para os carrinhos: aumentar o peso do `CostCritic` ou os raios `raio_nucleo` e `raio_externo`.
- Planejador que considere o footprint (Smac).

**Qual a diferença entre o tempo de parede e o tempo simulado?**
O avaliador conta tempo de parede. O Nav2 roda com `use_sim_time: True`, seguindo o `/clock` do Gazebo, que é o que limita tudo a 10 Hz.

---

## 10. Glossário

| Termo | Significado |
|---|---|
| **Nav2** | Pilha de navegação do ROS 2: planejador, controlador, costmaps, recoveries e árvore de comportamentos |
| **Planejador global** | Calcula o caminho completo no mapa (NavFn, com Dijkstra) |
| **Controlador local** | Gera `cmd_vel` a cada ciclo para seguir o caminho e desviar (MPPI) |
| **DWB** | *Dynamic Window Approach*: amostra pares (v, ω) e pontua com críticos |
| **MPPI** | *Model Predictive Path Integral*: amostra sequências de comandos, simula, pontua e faz média ponderada |
| **Crítico** | Função que dá custo a uma trajetória (custo do costmap, distância ao caminho...) |
| **Costmap** | Grade de custo de 0 a 255 (254 = letal, 253 = inscrito, 255 = desconhecido) |
| **Layer** | Camada do costmap (static, obstacle, inflation, a nossa previsao_layer) |
| **Inflação** | Custo que decai com a distância ao obstáculo; margem de segurança |
| **Footprint** | Polígono do corpo do robô em relação ao `base_link` |
| **`base_link`** | Frame do robô; no `my_robot`, no centro do eixo das rodas |
| **`odom`** | Frame contínuo da odometria (deriva, mas sem saltos) |
| **`map`** | Frame global do mapa (corrigido pelo AMCL, pode saltar) |
| **TF** | Sistema de transformações entre frames do ROS |
| **EKF** | Filtro de Kalman estendido: funde odometria e giroscópio (Frente 1) |
| **AMCL** | Localização por filtro de partículas comparando LiDAR e mapa (Frente 1) |
| **SLAM** | Mapeamento e localização simultâneos (`slam_toolbox`) |
| **Recovery** | Comportamento de recuperação do Nav2 (spin, backup, wait, limpar costmap) |
| **Lifecycle** | Nós com estados (unconfigured → inactive → active), ativados pelo lifecycle manager |
| **OccupancyGrid** | Mensagem de grade com valores 0–100 (−1 = desconhecido) |
| **Transient local** | QoS em que a última mensagem fica guardada para quem se inscrever depois |
| **Trilha** | Um obstáculo móvel acompanhado ao longo dos scans |
| **Transformada de distância** | Calcula, para cada célula, a distância até o ponto marcado mais próximo |
| **`NavigateToPose`** | Ação do Nav2 "vá até esta pose" (a interface com a Frente 3) |
| **`/clock`** | Tópico com o tempo simulado do Gazebo (a 10 Hz aqui) |
