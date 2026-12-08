# missao_armazem: Frente 3, planejamento da missão com árvore de comportamentos

Árvore BehaviorTree.CPP (v4) que conduz a prova inteira:
1. lê a missão do avaliador;
2. calcula a ordem ótima das tarefas;
3. submete o plano;
4. leva o robô a cada estação com o Nav2 e conclui as tarefas;
5. replaneja no evento dinâmico (estação bloqueada + T6/T7).

## Dependências

```bash
sudo apt install ros-humble-behaviortree-cpp ros-humble-nav2-msgs
```

Para ver a árvore ao vivo, baixe o Groot2 em https://www.behaviortree.dev/groot/ (AppImage).
A árvore tem 19 nós e cabe no limite de 20 do monitor gratuito.

## Como rodar

```bash
colcon build --packages-select missao_armazem && source install/setup.bash

# Oficial: avaliador, robô, localização e Nav2 já rodando
ros2 launch missao_armazem missao.launch.py

# Desenvolvimento: nav_stub teleporta o robô no lugar do Nav2 (NUNCA na rodada oficial)
ros2 launch missao_armazem missao.launch.py stub:=true
```

Groot2: **Monitor**, conectar em `localhost:1667`.

### Teste sem Gazebo

`test/sem_gazebo/testar_missao.sh` roda o avaliador real do professor com um Gazebo falso
(só publica a pose e aceita teleporte). A missão roda inteira em cerca de 1 minuto.
O script aceita os argumentos `[require_plan_submission] [randomize] [seed] [velocidade]`:

```bash
./test/sem_gazebo/testar_missao.sh true true 3
```

Testes do planejador: `colcon test --packages-select missao_armazem`.

## Arquivos

| Arquivo | O que faz |
|---|---|
| `behavior_trees/missao.xml` | A árvore (abre no Groot2) |
| `src/planejador.cpp` | Força bruta sobre as permutações: menor rota que respeita `depends_on` (mesma conta do avaliador) |
| `src/contexto.cpp` | Única parte que fala com o ROS: missão, eventos, comandos, Nav2, pose |
| `src/nos.cpp` | Os nós da árvore |
| `src/missao_bt.cpp` | `main`: monta a árvore, liga o Groot2, laço de tick a cada 100 ms |
| `scripts/nav_stub.py` | Dublê do Nav2 (teleporte) |
| `config/missao.yaml` | Parâmetros |

## Como a árvore funciona

```
Sequence Missao
├── AguardarMissao            missão (QoS transient-local) e pose do robô
├── IniciarProva              /challenge04/start
├── PlanejarTarefas           ordem ótima a partir da pose atual -> {plano}
├── SubmeterPlano             submit_plan, espera PLAN_ACCEPTED
└── RetryUntilSuccessful(∞)   laço até FINISHED
    └── Fallback
        ├── MissaoConcluida   FINISHED recebido -> encerra
        └── ForceFailure      (cada volta "falha" para o laço repetir)
            └── ReactiveFallback   reavalia o evento a CADA tick
                ├── Sequence Replanejar
                │   ├── EventoDinamicoPendente
                │   ├── PlanejarTarefas
                │   ├── SubmeterPlano
                │   └── ConfirmarReplanejamento   replan_ack depois do plano aceito
                └── Sequence ExecutarTarefa
                    ├── ProximaTarefa   -> {tarefa}, {estacao}
                    ├── IrParaEstacao   navigate + Nav2; SUCCESS no ARRIVED
                    └── ConcluirTarefa  complete, espera TASK_COMPLETED
```

O **ReactiveFallback** é o ponto principal. Enquanto `IrParaEstacao` está rodando, a condição
`EventoDinamicoPendente` é checada a cada tick. Quando o evento chega, o ramo de execução é
interrompido: `onHalted()` cancela o objetivo do Nav2, e o ramo de replanejamento assume.

Cuidados para não perder pontos:
- `IrParaEstacao` **nunca** manda `navigate` para estação bloqueada. Uma tentativa zera os 6 pontos de replanejamento.
- Perto do instante do evento (45 s), ela espera o evento chegar antes de pedir um destino novo.
  Assim não há corrida entre o nosso comando e o bloqueio.
- Ao receber `ARRIVED`, ela já manda o `complete`, mas deixa o Nav2 terminar a aproximação
  (o avaliador aceita a chegada a 0,65 m, e parar ali pode deixar o robô na faixa do carrinho 1
  perto da PACK_A). Com `cancelar_nav2_na_chegada: true` no `missao.yaml`, ela para o Nav2 na hora.
- Funciona nos dois modos do avaliador: manual (`require_plan_submission: true`, plano da equipe)
  e automático (segue `automatic_reference_order`).

## Resultados (teste sem Gazebo, nav_stub de 0,2 a 0,4 m/s)

9 rodadas:
- cenário estático;
- sementes aleatórias 0 a 5;
- modo automático.

Todas terminaram `COMPLETED`, com planejamento 8/8, eficiência 5/5, execução 8/8 e replanejamento 6/6.
Total entre 29,3 e 29,7 de 30; a diferença é só o tempo.
Em 6 das rodadas o evento interrompeu uma navegação no meio.
