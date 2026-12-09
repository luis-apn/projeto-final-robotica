# Robô no Armazém

> *Ele pega, ele entrega, ele desvia de carrinho desgovernado e, quando fecham a expedição no meio do expediente, ele respira fundo e replaneja.*

Projeto final de Robótica: um robô diferencial (o nosso querido `my_robot`) solto no **AWS RoboMaker Small Warehouse**, com uma missão logística para cumprir em até 10 minutos. Ele precisa se localizar com sensores ruidosos, navegar sozinho entre prateleiras, fugir de carrinhos que **não freiam para ninguém** e decidir a melhor ordem das tarefas, inclusive quando o avaliador muda as regras no meio do jogo.

<p align="center">
  <img src="docs/gifs/robo-no-armazem.gif" alt="O robô passeando pelo armazém" width="720">
</p>

---

## A missão (ou: um dia normal de trabalho)

O avaliador entrega uma lista de tarefas com dependências:

| Tarefa | O quê | Onde |
|---|---|---|
| T1 | Coletar SKU-A | RACK_A |
| T2 | Entregar SKU-A *(depois de T1)* | PACK_A |
| T3 | Coletar SKU-B | RACK_B |
| T4 | Entregar SKU-B *(depois de T3)* | PACK_A |
| T5 | Auditoria de inventário | AUDIT |

Aí, aos **45 segundos**, chega a notícia:

> *"PACK_A interditada; redirecionar entregas pendentes para PACK_B e incluir T6/T7."*

Novas tarefas (coletar SKU-C na RACK_D e levar à PACK_B), entregas redirecionadas, e o robô tem que se virar **sem nunca** tentar ir para a estação bloqueada, porque uma única tentativa zera os pontos de replanejamento. Sem pressão. :S

---

## Como está organizado

O trabalho foi dividido em três frentes, cada uma num pacote ROS 2 (Humble):

```
                    ┌─────────────────────────────┐
                    │  warehouse_task_challenge   │  arena, avaliador e carrinhos
                    │   (o mundo e o juiz)        │      (fornecido pela disciplina)
                    └──────────────┬──────────────┘
                                   │ missão, eventos, pontuação
        ┌──────────────────────────┼──────────────────────────┐
        ▼                          ▼                          ▼
┌───────────────┐        ┌──────────────────┐        ┌────────────────┐
│ robo_armazem  │  TF +  │navegacao_armazem │ Nav2   │ missao_armazem │
│   Frente 1    │──/map─▶│    Frente 2      │◀───────│   Frente 3     │
│ corpo + onde  │        │  como chegar lá  │ goals  │ o que fazer e  │
│   eu estou?   │        │sem ser atropelado│        │  em que ordem  │
└───────────────┘        └──────────────────┘        └────────────────┘
```

| Pacote | Apelido carinhoso | O que faz |
|---|---|---|
| [`robo_armazem`](robo_armazem/README.md) | *O Corpo* | URDF, ruído nos sensores e no movimento, EKF, mapa e AMCL |
| [`navegacao_armazem`](navegacao_armazem/NOTAS.md) | *O GPS Paranoico* | Nav2 com MPPI + previsão de onde os carrinhos **vão** estar |
| [`missao_armazem`](missao_armazem/README.md) | *O Gerente* | Árvore de comportamentos que planeja, executa e replaneja a missão |
| [`warehouse_task_challenge`](warehouse_task_challenge/README.md) | *O Juiz* | Arena, avaliador e obstáculos dinâmicos da prova |

### A equipe

| Integrante | Frente | Pacote |
|---|---|---|
| **Luis Alves** | Frente 1: robô, ruído, mapa e localização | `robo_armazem` |
| **Leomax da Costa** | Frente 2: navegação com Nav2 | `navegacao_armazem` |
| **Marcos Vinicius** | Frente 3: missão com árvore de comportamentos | `missao_armazem` |

---

## Frente 1: o corpo e o "onde é que eu tô?"

*Responsável: **Luis Alves***

Um robô perfeito numa simulação perfeita não tem graça. Então colocamos **ruído em tudo**: no LiDAR, na odometria e até nos comandos de velocidade (`/cmd_vel → ruido_movimento → /cmd_vel_ruidoso`). Para não se perder:

- **EKF** (`robot_localization`) funde a odometria ruidosa com o giroscópio → `odom → base_link`
- **slam_toolbox** gerou o mapa do armazém uma vez (dirigindo *devagarinho* por todos os corredores)
- **AMCL** localiza o robô nesse mapa → `map → odom`
- `erro_localizacao.py` compara tudo com o ground truth, para ninguém mentir no relatório

---

## Frente 2: navegar sem virar notícia

*Responsável: **Leomax da Costa***

O armazém tem carrinhos andando em faixas fixas a ~0,35 m/s, e eles **não desviam**. A PACK_A fica a 4 cm da faixa do carrinho 1, que passa por cima dela 60% do tempo. Divertido, né? :/

A solução final ficou assim:

1. **MPPI no lugar do DWB.** O DWB só andava para frente e o robô ficava preso no vão das prateleiras (39 s parado, 8 recoveries, uma tristeza). O MPPI pode dar ré e considera o footprint inteiro.
2. **Previsão de obstáculos caseira** (`previsao_obstaculos.py`): pelo LiDAR, detecta o que está se mexendo, estima a velocidade e projeta onde cada carrinho vai estar nos próximos **3 segundos**.
3. **Custo gradual, nunca letal.** A previsão entra nos dois costmaps como "evite se puder", nunca como "parede". Quando ela era letal, o robô ficava cercado pela própria previsão, congelava... e era atropelado durante o `Wait`. :(

<p align="center">
  <img src="docs/gifs/robo-no-mapa.gif" alt="O robô se movendo no mapa (RViz)" width="720">
</p>

### A jornada até a configuração final

| Config. | Ideia | Resultado |
|---|---|---|
| A | DWB clássico | 9 colisões, SLAM perdido |
| B | MPPI sem previsão | carrinho 1 bateu 3× na 2ª rodada |
| C | MPPI + previsão **letal** | robô encurralado pela previsão |
| D | Gradual no local, letal no global | 14 batidas, erro de localização de 9 m |
| **E** | **Gradual nos dois costmaps** | **24/24 chegadas, 0 colisões, 3 rodadas seguidas** |

Os detalhes de cada problema (e são muitos) estão nas [notas da Frente 2](navegacao_armazem/NOTAS.md).

---

## Frente 3: o gerente com árvore de comportamentos

*Responsável: **Marcos Vinicius***

Feita com **BehaviorTree.CPP v4**. São 19 nós, um a menos que o limite do Groot2 gratuito. Coincidência? Não.

```
Sequence Missao
├── AguardarMissao
├── IniciarProva
├── PlanejarTarefas  ──▶ força bruta nas permutações: menor rota que respeita as dependências
├── SubmeterPlano
└── RetryUntilSuccessful(∞)
    └── Fallback
        ├── MissaoConcluida
        └── ForceFailure
            └── ReactiveFallback          ◀── checa o evento A CADA tick
                ├── Replanejar             evento? cancela o Nav2 e refaz o plano
                └── ExecutarTarefa         próxima tarefa → ir até a estação → concluir
```

O pulo do gato é o **`ReactiveFallback`**: se a interdição chega com o robô no meio do caminho, a navegação é interrompida na hora (`onHalted()` cancela o Nav2) e o ramo de replanejamento assume.

<p align="center">
  <img src="docs/arvore-comportamentos.png" alt="Árvore de comportamentos da missão" width="900">
</p>

### Placar nos testes sem Gazebo

9 rodadas (cenário estático, 6 sementes aleatórias e o modo automático):

| Critério | Pontos |
|---|---|
| Planejamento | 8 / 8 |
| Eficiência da rota | 5 / 5 |
| Execução | 8 / 8 |
| Replanejamento dinâmico | 6 / 6 |
| **Total** | **29,3 a 29,7 / 30** |

O que falta para o 30 é só tempo. O robô é cuidadoso, não lento. :p

---

## Bora rodar

Pré-requisitos: Ubuntu 22.04, ROS 2 Humble, Gazebo Classic, Nav2, slam_toolbox, robot_localization e BehaviorTree.CPP.

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
                 ros-humble-robot-localization ros-humble-behaviortree-cpp ros-humble-nav2-msgs

cd ~/robotica_ws/src && git clone <este-repo> projeto-final
cd ~/robotica_ws && colcon build --symlink-install && source install/setup.bash
```

### A prova completa (três terminais e muita fé)

```bash
# Terminal 1: o mundo e o juiz
ros2 launch warehouse_task_challenge arena.launch.py

# Terminal 2: robô + localização + Nav2 + missão, tudo de uma vez
ros2 launch robo_armazem sistema.launch.py

# Terminal 3: acompanhar a pontuação, roendo as unhas
ros2 topic echo /challenge04/score
```

O `sistema.launch.py` sobe as partes em sequência: robô (0 s), localização (5 s), navegação (10 s) e missão (20 s). A árvore chama o `/challenge04/start` sozinha.

### Atalhos úteis

| Quero... | Comando |
|---|---|
| Só dirigir o robô | `ros2 launch robo_armazem robo.launch.py teleop:=true` |
| Testar a navegação nas 8 estações | `ros2 run navegacao_armazem testa_estacoes.py` |
| Testar a missão sem Gazebo (~1 min) | `missao_armazem/test/sem_gazebo/testar_missao.sh true true 3` |
| Ver a árvore ao vivo | Groot2 → **Monitor** → `localhost:1667` |
| Rodar os testes do planejador | `colcon test --packages-select missao_armazem` |

---

## Estações do armazém

```
        x →
   RACK_A ●                 ● AUDIT
  (-3.9, -1.0)    HOME ★    (0.8, -0.8)      ● RACK_B (3.25, -1.2)
                 (0, 0)
                    ● PACK_A (0, -3)  ← interditada aos 45 s

                                             ● RACK_C (3.25, -6.75)
                         ● PACK_B (1.5, -7.6)
                                             ● RACK_D (3.25, -8.7)
   y ↓
```

*(Com `randomize: true`, as estações podem se deslocar até 25 cm. O robô não se importa.)*

---

## Lições aprendidas (na marra)

- O `/clock` do Gazebo sai a **10 Hz**. Tudo que você configurar a 20 Hz vai rodar a 10 Hz e você vai passar uma tarde descobrindo por quê.
- O LiDAR do Gazebo devolve `inf` quando não bate em nada. Sem `inf_is_valid: true`, esses raios não limpam o costmap.
- Carrinho cinemático empurra o robô, a odometria não percebe e o SLAM vai passear. Melhor não deixar encostar.
- Prateleiras têm vãos por baixo. O LiDAR vê só os painéis, e o robô entra onde não devia.
- Em `--ros-args`, um `:` no valor de um parâmetro vira YAML e quebra tudo.
- Previsão letal em volta do robô = robô congelado = robô atropelado.

---

<p align="center">
  <i>Feito com ROS 2, muito <code>colcon build</code> e uma quantidade não divulgada de café :D</i>
</p>
