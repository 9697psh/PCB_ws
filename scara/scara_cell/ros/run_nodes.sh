#!/bin/bash
# 비전 노드 + SCARA 피커 노드 (시스템 ROS 2 Jazzy). 시뮬레이터(run_sim.sh)와 다른 터미널에서 실행한다.
#   ~/scara_cell/ros/run_nodes.sh          # 피커 노드 (추적 평균 + 미리 계획)
#   ~/scara_cell/ros/run_nodes.sh epson    # Epson 컨베이어 트래킹 에뮬레이터 (SPEL+ 예제 흐름)
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}
D="$(cd "$(dirname "$0")" && pwd)"
python3 "$D/vision_node.py" --ros-args -p use_sim_time:=true &
V=$!
NODE=scara_picker_node.py
[ "${1:-}" = "epson" ] && NODE=epson_cnv_node.py
python3 "$D/$NODE" --ros-args -p use_sim_time:=true &
P=$!
trap 'kill $V $P 2>/dev/null; wait' INT TERM EXIT
wait
