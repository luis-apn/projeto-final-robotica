# robo_armazem: robô, ruído, mapa e localização (Frente 1)

Este pacote coloca o `my_robot` (o robô das práticas 02 a 05) dentro do armazém da prova. O robô tem ruído nos sensores e no movimento, estima a odometria com um EKF e se localiza num mapa salvo com o AMCL. O plano completo e o contrato de interfaces estão em `docs/planejamento.md` do repositório da disciplina.

> **Status (08/12):** robô, ruído, EKF e mapa oficial já rodaram no ROS: o mapa `mapas/armazem.pgm` foi gerado com o pacote e os testes da Frente 2 usaram o robô com ruído e o EKF. **Falta validar o AMCL** (erro contra o ground truth numa volta pelas 8 estações) e escolher o `noise_scale` oficial. Para um primeiro teste, siga a [lista de verificação](#lista-de-verificação-primeiro-teste-no-ubuntu). O passo a passo completo, com o que esperar de cada teste e os problemas prováveis, está em `docs/como-rodar-e-testar.md` do repositório da disciplina.

## O que o pacote entrega (contrato)

| Item | Valor |
|---|---|
| Modelo no Gazebo | `my_robot`, nasce em HOME (0, 0), yaw 0 |
| LiDAR | `/scan` (`sensor_msgs/LaserScan`), 360°, frame `lidar_link` |
| Comando | o robô obedece `/cmd_vel` (passa pelo `ruido_movimento` antes de chegar ao `diff_drive_controller`) |
| Odometria | `/odom` (rodas, sem ruído extra), `/odom_ruidosa` (com ruído), `/odometry/filtered` (EKF) |
| TF | `map → odom` (AMCL), `odom → base_link` (EKF). Não existe `base_footprint` |
| `base_link` | No chão, no centro do eixo das rodas (centro de giro do robô) |
| Footprint (Nav2) | `[[0.12, 0.17], [0.12, -0.17], [-0.32, -0.17], [-0.32, 0.17]]`: o robô se estende mais para trás do `base_link` |
| Mapa | `/map`, frame `map` = `world` do Gazebo |
| Ground truth | `/ground_truth` (frame `world`), **só para avaliação** |

## Arquivos

| Arquivo | Conteúdo |
|---|---|
| `urdf/my_robot.urdf` | Robô da prática 05 com o LiDAR em `LaserScan` 360°, o `diff_drive` escutando `/cmd_vel_ruidoso` e o `base_link` no eixo das rodas |
| `launch/robo.launch.py` | Spawn + controladores + `ruido_movimento` + EKF (não abre o Gazebo) |
| `launch/mapeamento.launch.py` | slam_toolbox + RViz, para gerar o mapa |
| `launch/localizacao.launch.py` | map_server + AMCL (via `nav2_bringup/localization_launch.py`) |
| `launch/sistema.launch.py` | Integração: robô, localização, Nav2 (Frente 2) e missão (Frente 3) |
| `scripts/ruido_movimento.py` | Ruído de atuação (`/cmd_vel → /cmd_vel_ruidoso`) e de odometria (`/odom → /odom_ruidosa`) |
| `scripts/erro_localizacao.py` | Compara a pose estimada com o `/ground_truth`: erro médio, RMS e máximo |
| `config/ruido.yaml` | Desvios-padrão do ruído no movimento |
| `config/ekf.yaml` | EKF: `/odom_ruidosa` (vx, vy, vyaw) + giroscópio (vyaw), sem GPS |
| `config/slam.yaml` | slam_toolbox com `base_frame: base_link` |
| `config/amcl.yaml` | AMCL + map_server, pose inicial em HOME |
| `config/diff_drive_controller.yaml` | Controlador das rodas (o launch ajusta `enable_odom_tf`) |
| `rviz/robo_armazem.rviz` | Mapa, scan, robô, partículas do AMCL e ferramenta "2D Pose Estimate" |
| `mapas/` | Onde fica o `armazem.yaml` e o `armazem.pgm` gerados |

## Como usar

Em todos os terminais: `source ~/robotica_ws/install/setup.bash`. O `config/challenge.yaml` citado abaixo é o do pacote `warehouse_task_challenge`.

### 1. Só o robô no armazém

```bash
# T1
ros2 launch warehouse_task_challenge arena.launch.py
# T2
ros2 launch robo_armazem robo.launch.py teleop:=true
```

Argumentos do `robo.launch.py`:

| Argumento | Padrão | Efeito |
|---|---|---|
| `noise_scale` | `1.0` | Multiplica o desvio-padrão de todos os ruídos dos sensores |
| `ruido_movimento` | `true` | Liga o ruído de atuação e de odometria; `false` só repassa as mensagens |
| `usar_ekf` | `true` | `true`: o EKF publica `odom → base_link`. `false`: o `diff_drive` publica (mínimo viável) |
| `teleop` | `false` | Abre o teleop num xterm |

### 2. Gerar o mapa (uma vez)

No `challenge.yaml`, coloque `simulation.mapping_mode: true` e `mission.randomize: false`.

```bash
# T1
ros2 launch warehouse_task_challenge arena.launch.py
# T2: ruído do movimento desligado deixa o mapa mais limpo
ros2 launch robo_armazem robo.launch.py teleop:=true ruido_movimento:=false
# T3
ros2 launch robo_armazem mapeamento.launch.py
```

Dirija **devagar** por todos os corredores (tecla `x` do teleop reduz a velocidade), passando perto das 8 estações e fechando loops. Depois, com o slam_toolbox ainda aberto:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/Robotica/projeto-final/robo_armazem/mapas/armazem
cd ~/robotica_ws && colcon build --symlink-install --packages-select robo_armazem
```

Depois do mapeamento, volte o `mapping_mode` para `false`.

### 3. Localização

```bash
# T1
ros2 launch warehouse_task_challenge arena.launch.py
# T2
ros2 launch robo_armazem robo.launch.py teleop:=true
# T3
ros2 launch robo_armazem localizacao.launch.py rviz:=true
```

### 4. Medir o erro da localização

```bash
# T4: erro de map → base_link (AMCL + EKF) contra o /ground_truth
ros2 run robo_armazem erro_localizacao.py --ros-args -p use_sim_time:=true
# ou, para ver a deriva só da odometria fundida (sem AMCL):
ros2 run robo_armazem erro_localizacao.py --ros-args -p use_sim_time:=true -p frame_global:=odom
```

O script imprime o erro a cada 5 s e um resumo ao fechar (Ctrl+C). Para os obstáculos se moverem durante o teste, chame `ros2 service call /challenge04/start std_srvs/srv/Trigger "{}"`.

No PlotJuggler, compare:
- `/pose2d_real` × `/pose2d_estimada`;
- `/erro_localizacao/posicao` e `/erro_localizacao/rumo`;
- a deriva do ruído no movimento: `/ground_truth` × `/odom_ruidosa` (posição x, y).

### 5. Sistema completo (integração)

```bash
# T1
ros2 launch warehouse_task_challenge arena.launch.py
# T2
ros2 launch robo_armazem sistema.launch.py
```

O `sistema.launch.py` sobe o robô, a localização (5 s depois), o `navegacao_armazem/navegacao.launch.py` (10 s) e o `missao_armazem/missao.launch.py` (20 s). Se o pacote de uma frente ainda não existir, essa parte é pulada com um aviso. Use `navegacao:=false` ou `missao:=false` para desligar uma parte.

## Lista de verificação (primeiro teste no Ubuntu)

Tudo foi escrito sem rodar. Siga nesta ordem; cada item depende do anterior.

- [ ] `colcon build --symlink-install --packages-select robo_armazem` compila. Se `ros2 run robo_armazem ruido_movimento.py` disser que não acha o executável: `chmod +x scripts/*.py` e compile de novo.
- [ ] `robo.launch.py`: o robô aparece em HOME no armazém. Os dois spawners terminam sem erro e `ros2 control list_controllers` mostra os dois ativos.
- [ ] `ros2 topic hz /scan` dá cerca de 10 Hz e `ros2 topic echo /scan --once` mostra 360 leituras.
- [ ] O teleop move o robô, o que confirma a cadeia `/cmd_vel → ruido_movimento → /cmd_vel_ruidoso → diff_drive`.
- [ ] `ros2 run tf2_tools view_frames` mostra `odom → base_link` com **um** publicador (o EKF). Com `usar_ekf:=false`, quem publica é o `diff_drive`.
- [ ] `ros2 service call /challenge04/start std_srvs/srv/Trigger "{}"` é aceito, ou seja, o avaliador vê o `my_robot`.
- [ ] Mapeamento: o mapa salvo cobre as 8 estações. Com o robô parado no RACK_B, a TF `map → base_link` fica a menos de 0,1 m do `/ground_truth`.
- [ ] Localização: o AMCL sobe sem erro de frame (`base_footprint` não pode aparecer em nenhum log) e as partículas convergem no RViz.
- [ ] Numa volta pelas 8 estações com obstáculos móveis: erro médio menor que 0,15 m e máximo menor que 0,30 m. Se passar disso, aumente `alpha1` a `alpha4` no `amcl.yaml` ou reduza o ruído em `ruido.yaml`.
- [ ] Anote o valor de `ros2 topic hz /clock` (ver riscos no planejamento).

## Relação com as práticas

| Prática | O que vem dela |
|---|---|
| 02 | URDF do robô diferencial, `gazebo_ros2_control`, `diff_drive_controller`, teleop |
| 04 | Sensores com ruído (`NOISE_STD × noise_scale`) e o ground truth (p3d) |
| 05 | EKF do `robot_localization` (agora sem GPS e com a odometria ruidosa) |
