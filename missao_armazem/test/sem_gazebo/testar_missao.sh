#!/bin/bash
# Testa a missão inteira SEM Gazebo, com o avaliador real do professor:
#   gazebo_falso.py (pose do robô + teleporte) + evaluator + nav_stub + missao_bt.
#
# Uso (com o workspace já compilado e "source install/setup.bash" feito):
#   ./testar_missao.sh [require_plan_submission=true] [randomize=false] [seed=-1] [velocidade=0.4]
# Exemplo, cenário aleatório semente 3:  ./testar_missao.sh true true 3
# Os logs ficam em /tmp/teste_missao_<pid>/ e o placar final aparece no fim.
REQ=${1:-true}; RND=${2:-false}; SEED=${3:--1}; VEL=${4:-0.4}
AQUI=$(cd "$(dirname "$0")" && pwd)
CFG=$(ros2 pkg prefix warehouse_task_challenge)/share/warehouse_task_challenge/config
PARAMS=$(ros2 pkg prefix missao_armazem)/share/missao_armazem/config/missao.yaml
LOG=/tmp/teste_missao_$$; mkdir -p $LOG
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}
# Cada processo roda no próprio grupo (setsid) para o "ros2 run" e o filho
# serem encerrados juntos no fim.
PIDS=()
bg() { setsid "$@" & PIDS+=($!); }
trap 'for p in "${PIDS[@]}"; do kill -- -$p 2>/dev/null; done' EXIT

bg python3 $AQUI/gazebo_falso.py > $LOG/gazebo_falso.log 2>&1
bg ros2 run warehouse_task_challenge evaluator --ros-args -p robot_name:=my_robot \
  -p stations_file:=$CFG/stations.json -p mission_file:=$CFG/mission.json \
  -p require_plan_submission:=$REQ -p dynamic_event_enabled:=true \
  -p randomize_mission:=$RND -p random_seed:=$SEED -p verbose:=true > $LOG/avaliador.log 2>&1
bg ros2 run missao_armazem nav_stub.py --ros-args -p use_sim_time:=true -p velocidade:=$VEL > $LOG/nav_stub.log 2>&1
sleep 3
ros2 run missao_armazem missao_bt --ros-args --params-file $PARAMS -p fonte_pose:=gazebo 2>&1 | tee $LOG/missao_bt.log
echo "Logs em $LOG"
