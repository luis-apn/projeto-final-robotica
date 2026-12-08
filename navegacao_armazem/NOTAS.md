# Frente 2: navegação autônoma com Nav2 (`navegacao_armazem`)

Notas de desenvolvimento: o que foi feito, os problemas encontrados e as configurações testadas. Este arquivo serve de base para a seção da Frente 2 no README final.

## O que tem no pacote

| Arquivo | O que faz |
|---|---|
| `config/nav2_params.yaml` | Todos os parâmetros do Nav2 para o `my_robot`: MPPI, NavFn, costmaps com a camada de previsão, velocity_smoother e behaviors |
| `launch/navegacao.launch.py` | **Só a navegação** (controller, planner, smoother, behaviors, bt_navigator, waypoint_follower, velocity_smoother e lifecycle manager) + o `previsao_obstaculos.py`. Sem AMCL e sem map_server. Funciona sem argumentos, como o `sistema.launch.py` do `robo_armazem` o chama |
| `launch/dev_slam.launch.py` | Dublê da localização: slam_toolbox online com o `config/slam.yaml` do `robo_armazem`. Publica `/map` e `map → odom`, como o AMCL |
| `scripts/previsao_obstaculos.py` | Detecta pelo LiDAR o que está se movendo, estima a velocidade e publica onde cada obstáculo **vai** estar nos próximos 3 s, como custo gradual: `/obstaculos_moveis/custo` (costmap local) e `/mapa_navegacao`, o `/map` com a previsão somada (costmap global) |
| `scripts/testa_estacoes.py` | Teste automático: lê as estações de `/challenge04/mission`, visita todas em sequência e mede chegada, tempo, recoveries, travamentos e colisões |
| `rviz/navegacao.rviz` | RViz com mapa, costmaps, caminho global, trajetória local, footprint, scan, estações e a previsão dos obstáculos |

## Como rodar

```bash
cd ~/robotica_ws && colcon build --symlink-install && source install/setup.bash

# Desenvolvimento (sem o mapa oficial), cada um num terminal:
ros2 launch warehouse_task_challenge arena.launch.py
ros2 launch robo_armazem robo.launch.py
ros2 launch navegacao_armazem dev_slam.launch.py          # abre o RViz
ros2 launch navegacao_armazem navegacao.launch.py
ros2 run navegacao_armazem testa_estacoes.py --ros-args -p rodadas:=3 -p csv:=/tmp/testes.csv

# Com o mapa oficial e o AMCL da Frente 1, troca só a localização:
ros2 launch robo_armazem localizacao.launch.py rviz:=true
ros2 launch navegacao_armazem navegacao.launch.py
ros2 run navegacao_armazem testa_estacoes.py --ros-args -p localizador:=amcl
```

O `testa_estacoes.py` chama o `/challenge04/start` sozinho (os obstáculos só andam depois dele). Parâmetros úteis: `rodadas`, `ordem`, `rotulo` (texto da configuração, sem `:`), `csv`, `iniciar_prova`, `tempo_max_trecho`. Ele imprime uma linha por trecho e, no fim, uma tabela em Markdown pronta para o README.

O `/ground_truth` e o `/gazebo/model_states` são usados **só para medir** (erro de chegada e colisões). A navegação recebe apenas as coordenadas das estações.

## Como o `testa_estacoes.py` mede

- **Chegada**: SUCCEEDED do Nav2 **e** pose real a menos de 0,4 m da estação.
- **Erro de localização**: TF `map → base_link` contra o `/ground_truth` no fim do trecho.
- **Travamento**: maior tempo que o robô passou sem sair de um círculo de 0,10 m durante um trecho.
- **Colisão com obstáculo móvel**: sobreposição entre o corpo real do robô (x de −0,30 a +0,10 m, y ±0,155 m em relação ao `base_link`) e a forma exata de cada obstáculo (poses em `/gazebo/model_states`, tamanhos em `dynamic_obstacles.json`).
- **Contato com prateleira ou parede**: folga do LiDAR (distância do ponto mais próximo do `/scan` ao corpo do robô) abaixo de 0,02 m em 2 scans seguidos.

## Decisões de configuração (e por quê)

| Parâmetro | Valor | Por quê |
|---|---|---|
| `robot_base_frame` | `base_link` | Não existe `base_footprint` no `my_robot` |
| `footprint` | `[[0.12, 0.17], [0.12, -0.17], [-0.32, -0.17], [-0.32, 0.17]]` | O `base_link` fica no eixo das rodas e o chassi vai para trás. Girando no lugar, a traseira varre um círculo de 0,36 m |
| `controller_frequency` | 10 Hz | O `/clock` do Gazebo sai a 10 Hz (medido). EKF e TF `odom → base_link` saem a ~10 Hz |
| `transform_tolerance` | 0,5 s em todos os nós (costmaps, controller, behaviors, bt_navigator) | O padrão do bt_navigator e do behavior_server (0,1 s) é igual ao período da TF |
| `odom_topic` | `/odometry/filtered` | Odometria do EKF (rodas com ruído + giroscópio). O `/odom` do diff_drive não tem o ruído de odometria |
| `velocity_smoother.max_velocity` | igual ao controller | O padrão do Nav2 limita a 0,26 m/s |
| `velocity_smoother.smoothing_frequency` | 10 Hz | Com o tempo simulado a 10 Hz, um timer de 20 Hz roda a 10 Hz e as rampas de aceleração saem pela metade |
| `xy_goal_tolerance` / `yaw_goal_tolerance` | 0,20 m / 3,14 | O yaw não conta na prova. Com o erro do SLAM somado, 0,25 m às vezes passava de 0,4 m da pose real |
| `inf_is_valid` | `true` | O LiDAR do Gazebo devolve `inf` quando o raio não bate em nada (36 de 360 leituras em HOME). Sem isso, esses raios não limpam o costmap |
| `inflation_radius` | 0,55 m | Mantém o caminho longe dos painéis das prateleiras |
| Controlador | MPPI (no lugar do DWB) | Ver problemas 2 e 3 |
| `previsao_layer` (local) | `StaticLayer` lendo `/obstaculos_moveis/custo`, `trinary_costmap: False` | Previsão como custo gradual (0 a 251, nunca letal). Ver problemas 3 e 8 |
| `static_layer` (global) | `map_topic: /mapa_navegacao`, `trinary_costmap: False` | O `/map` com a previsão somada como custo. Com `previsao:=false` o launch volta para `/map`. Ver problema 8 |
| Local costmap | 5 × 5 m | O MPPI simula 4 s à frente (2 m a 0,5 m/s) |

## Problemas encontrados

1. **Estações RACK dentro do vão das prateleiras.** As prateleiras D e E (x de 2,77 a 6,69) só têm painéis de colisão nas pontas e no meio abaixo de 0,73 m. O LiDAR, a 0,25 m do chão, vê apenas esses painéis, e o robô passa por baixo das prateleiras. As estações RACK_B, RACK_C e RACK_D (x = 3,25) ficam dentro desse vão, a ~0,42 m do painel da ponta. Foi conferido na malha de colisão (`ShelfD_01_collision.DAE`) e no mapa do SLAM.

2. **Robô preso no vão da RACK_D (DWB).** O DWB só andava para frente, e girar no lugar bate a traseira (0,32 m atrás do eixo) no painel. Na primeira rodada com obstáculos o trecho RACK_D → HOME teve 8 recoveries ("No valid trajectories", "Collision Ahead - Exiting Spin") e o robô ficou 39 s parado. Além disso, o crítico `ObstacleFootprint` do DWB só proíbe células LETHAL, e a folga medida pelo LiDAR chegou a 2,7 cm do painel. **Solução:** MPPI com `CostCritic` (footprint inteiro) e `vx_min: -0.3` (pode dar ré para sair do vão).

3. **Obstáculos móveis batendo no robô.** O costmap só marca onde o obstáculo está agora. Os carrinhos andam a 0,31–0,38 m/s por faixas fixas e não desviam: o robô entrava na faixa, ou parava nela, e era atingido. A PACK_A (0, −3) fica colada à faixa do carrinho 1 (y de −2,96 a −2,34), e a aproximação da RACK_C passa pela ponta da faixa do carrinho 2. Na configuração A houve colisões já na primeira rodada. Na B (MPPI sem previsão), a primeira rodada passou, mas o carrinho 1 bateu 3 vezes no robô na segunda. **Solução:** `previsao_obstaculos.py` + `previsao_layer` (abaixo).

4. **Colisão estraga a localização.** O carrinho é cinemático e empurra o robô. O empurrão não aparece na odometria e o SLAM se perde: o erro de localização foi de 0,1 m para 1,6 m e depois 3,3 m, e as chegadas seguintes ficaram a mais de 1 m da estação. Mais um motivo para não deixar o carrinho encostar.

5. **TF do EKF chega atrasada.** O scan sai com o carimbo ~0,06 s à frente do `/clock`, e a TF `odom → base_link` chega em média 0,1 s depois, às vezes até 1 s. A primeira versão do `previsao_obstaculos.py` consultava a TF no instante do scan e falhava sempre (não detectava nada). Usar a TF mais recente não serve: girando, 0,1 s de erro no rumo faz o mundo todo parecer se mover. **Solução:** fila de scans, e cada um espera a TF do seu instante.

6. **`/clock` a 10 Hz.** Tudo que é temporizado em tempo simulado roda no máximo a 10 Hz (controller, smoother, EKF). Ver as frequências na tabela acima.

7. **`rotulo` do `testa_estacoes.py` com `:`** quebra o `--ros-args` (ele lê o valor como YAML).

8. **Faixa prevista letal prende o robô na frente do carrinho.** Na configuração C, a previsão entrava nos dois costmaps como obstáculo letal (uma `ObstacleLayer` com a nuvem de pontos). Duas das três rodadas passaram. Na terceira, no trecho RACK_B → PACK_A, o robô estava em (1,54, −3,21), entre a ponta da faixa do carrinho 2 e a faixa do carrinho 1, quando as duas faixas previstas encostaram nele. Com células letais em volta do footprint, **todas** as trajetórias do MPPI davam colisão (`Optimizer fail to compute path`). A árvore do Nav2 tentou os recoveries: BackUp e Spin falharam (`Collision Ahead`) e o Wait deixou o robô parado 5 s. O carrinho 1 bateu nele durante o Wait. O trecho da PACK_A teve 6, 4 e 11 recoveries nas três rodadas: a estação fica a 4 cm da faixa do carrinho 1, que fica sobre ela cerca de 60% do tempo.
   - **Configuração D:** previsão como custo gradual só no costmap local. A primeira rodada passou sem nenhum recovery. Na segunda, a faixa **letal do global** caiu sobre o robô no cruzamento entre o fim da faixa do carrinho 1 e o começo da do carrinho 2, por volta de (2,3, −3,0). O NavFn não achou caminho (`failed to create plan with tolerance 0.50`) e a árvore cancelou o controller (`Goal was canceled. Stopping the robot`). Parado ali, o robô foi atingido 14 vezes pelos dois carrinhos e o SLAM se perdeu (erro de 9 m).
   - **Solução (configuração E):** a previsão é **custo gradual nos dois costmaps**, nunca letal. O `previsao_obstaculos.py` calcula uma grade de 0 a 99: custo máximo até 0,40 m de um ponto previsto, caindo a zero em 0,85 m, e maior para onde o carrinho chega antes. No local, uma `StaticLayer` com `trinary_costmap: False` lê `/obstaculos_moveis/custo` (janela de 8 × 8 m em volta do robô). No global, o nó republica o `/map` com a faixa somada em `/mapa_navegacao`, e a `static_layer` lê esse tópico. Uma segunda `StaticLayer` no global não serve: a cada grade ela redimensionaria o costmap e apagaria o mapa. O NavFn desvia da faixa quando compensa e nunca fica sem caminho por causa dela; o MPPI sempre tem saída. Colisão de verdade continua sendo só o carrinho visto no `/scan`.

### Como funciona a previsão dos obstáculos móveis

1. Cada scan vira pontos no frame `odom` (objetos parados ficam parados).
2. Um ponto é **móvel** se, no scan de 0,6 s antes, o raio naquela direção passava além dele (o lugar estava livre e agora tem algo).
3. Os pontos móveis são agrupados e acompanhados (trilhas). A velocidade é a reta de mínimos quadrados da posição no último segundo.
4. Trilha confirmada (4 detecções, 0,4 s, 0,12–0,8 m/s): os pontos são deslocados por `v·t`, com t de 0 a 3 s, e publicados em `/obstaculos_moveis/previsao`.
5. Os pontos previstos viram custo gradual. O custo de cada célula é `urgência(t) · f(d)`: `f` = 1 até 0,40 m do ponto previsto e cai a 0 em 0,85 m; a urgência vai de 1 (t = 0) a 0,5 (t = 3 s). O valor máximo é 99, que vira custo 251 no costmap (nunca letal, ver problema 8).
6. **Costmap local:** grade de 8 × 8 m em volta do robô (frame `odom`, 0,05 m, 10 Hz) em `/obstaculos_moveis/custo`, lida pela `previsao_layer` (`StaticLayer`).
7. **Costmap global:** o `/map` com a mesma previsão somada (célula = máximo dos dois), em `/mapa_navegacao` (2 Hz, transient local). Paredes seguem letais e o desconhecido segue desconhecido.
8. A nuvem de pontos `/obstaculos_moveis/previsao` e as setas `/obstaculos_moveis/marcadores` continuam sendo publicadas, para ver no RViz.

Resultado: o planejador prefere caminhos por fora da faixa que o carrinho vai varrer, e o MPPI evita entrar nela e sai dela quando o carrinho vem. Só usa o LiDAR; o tópico de diagnóstico `/challenge04/dynamic_obstacles/state` não é usado, como a prova exige.

## Configurações testadas

Sequência: HOME → RACK_A → AUDIT → RACK_B → PACK_A → RACK_C → PACK_B → RACK_D → HOME (8 trechos, ~35 m), localização por SLAM, obstáculos andando, `noise_scale` 1 e ruído no movimento ligado.

Uma linha por rodada (8 trechos). Tempo = soma dos trechos; folga = menor distância do LiDAR ao corpo do robô; dist. móvel = menor distância entre o corpo do robô e um obstáculo móvel (pela pose real).

| Config. | Rodada | Chegadas | Tempo (s) | Erro médio / máx (m) | Recoveries | Colisões | Maior parada (s) | Folga mín (m) | Dist. móvel mín (m) | OK? |
|---|---|---|---|---|---|---|---|---|---|---|
| 0: DWB, obstáculos **parados** | 1 | 8/8 | 86 | 0,19 / 0,36 | 0 | 0 | – | 0,027 | – | sim |
| A: DWB v0,5 w1,5, infl. 0,45, tol. 0,25 | 1 | 8/8 | 164 | 0,19 / 0,34 | 8 | 9 | 39,3 | 0,000 | 0,00 | não |
| A | 2 | 4/8 | 132 | 1,07 / 3,20 | 14 | 4 | 21,7 | 0,000 | 0,00 | não (SLAM perdido) |
| B: MPPI v0,5, previsão sem funcionar (TF), infl. 0,55, tol. 0,20 | 1 | 8/8 | 137 | 0,19 / 0,27 | 1 | 0 | 2,4 | 0,035 | 0,03 | sim |
| B | 2 | – | – | – | – | 3 | – | – | – | não (interrompida) |
| C: MPPI + previsão **letal** nos dois costmaps | 1 | 8/8 | 145 | 0,19 / 0,22 | 6 | 0 | 6,0 | 0,162 | 0,35 | sim |
| C | 2 | 8/8 | 129 | 0,19 / 0,27 | 8 | 0 | 5,5 | 0,093 | 0,39 | sim |
| C | 3 | 8/8 | 132 | 0,18 / 0,23 | 13 | 2 | 5,9 | 0,000 | 0,00 | não |
| D: previsão gradual no local, letal no global | 1 | 8/8 | 143 | 0,17 / 0,27 | 0 | 0 | 2,4 | 0,110 | 0,35 | sim |
| D | 2 | 3/8 | 151 | 2,58 / 5,66 | 114 | 14 | 16,2 | 0,000 | 0,00 | não (SLAM perdido) |
| **E: previsão gradual nos dois costmaps (final)** | 1 | 8/8 | 142 | 0,21 / 0,29 | 3 | 0 | 4,1 | 0,026 | 0,05 | sim |
| **E** | 2 | 8/8 | 118 | 0,20 / 0,25 | 0 | 0 | 2,5 | 0,062 | 0,08 | sim |
| **E** | 3 | 8/8 | 125 | 0,20 / 0,25 | 0 | 0 | 2,8 | 0,129 | 0,14 | sim |

**Configuração final (E): 3 rodadas seguidas aprovadas**, 24/24 chegadas, erro máximo de 0,29 m da pose real, nenhuma colisão, maior parada de 4,1 s e 118–142 s por rodada (~40 m).

Pontos de atenção da E: a margem para os carrinhos ainda é pequena em dois trechos. No da PACK_A (R1), o robô passou a 5 cm do carrinho 1; no da RACK_C (R2), a 8 cm do carrinho 2. Ver "O que pode ser melhorado".

Não testado: `mission.randomize: true` (estações deslocadas até 0,25 m).

## Para a integração

- Trocar `dev_slam.launch.py` por `robo_armazem/localizacao.launch.py` e rodar `testa_estacoes.py --ros-args -p localizador:=amcl`.
- O `sistema.launch.py` já inclui o `navegacao.launch.py` sem argumentos; a previsão sobe junto.
- **Frente 3:** a prova dá `ARRIVED` a 0,65 m da estação. Se a árvore cancelar o Nav2 no `ARRIVED`, o robô para onde estiver; perto da PACK_A isso pode ser **dentro da faixa do carrinho 1** (que passa entre y −2,96 e −2,34). **Resolvido (08/12):** a árvore manda o `complete` no `ARRIVED` e deixa o Nav2 terminar; o próximo objetivo substitui o atual. O cancelamento imediato ficou atrás do parâmetro `cancelar_nav2_na_chegada` (padrão `false`) do `missao.yaml`.

## O que pode ser melhorado

- Mapa oficial (sem os rastros dos carrinhos que o SLAM deixa) + AMCL: menos erro de localização que o SLAM em movimento.
- Previsão com modelo de movimento melhor (filtro de Kalman por trilha, forma do obstáculo inteira em vez dos pontos móveis). As trilhas se perdem e são recriadas com frequência (cada recriação deixa ~0,4 s sem previsão), e a velocidade às vezes sai alta (0,5 m/s para carrinhos de 0,31–0,38 m/s).
- Mais margem para os carrinhos: aumentar o peso do `CostCritic` ou os raios da grade de custo (`raio_nucleo`, `raio_externo`) e medir de novo. Os carrinhos invertem o sentido no fim da faixa e a previsão (velocidade constante) passa do fim.
- Rodar o `testa_estacoes.py` com `mission.randomize: true` em 2 sementes.
- Testar velocidades maiores (0,7–0,8 m/s) para ganhar pontos de tempo, sempre medindo colisões.
- Planejador que considere o footprint inteiro (Smac Hybrid ou Lattice) em vez do NavFn, que planeja para um ponto.
