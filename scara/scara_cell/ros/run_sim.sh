#!/bin/bash
# Isaac Sim 셀 시뮬레이터 (카메라/컨베이어/로봇 컨트롤러 역할). ROS 를 source 하지 않은 새 터미널에서 실행한다.
#   ~/scara_cell/ros/run_sim.sh                 # 화면으로
#   ~/scara_cell/ros/run_sim.sh --headless --duration 60 --report ~/scara_cell/out/ros_report.json
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DISTRO=jazzy
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}   # 팀 네트워크에 토픽이 새지 않게 (필요하면 바꾼다)
exec ~/isaacsim/python.sh "$(dirname "$0")/sim_cell_ros.py" "$@"
