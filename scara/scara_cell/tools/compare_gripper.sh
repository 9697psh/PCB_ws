#!/bin/bash
# 가상 흡착 vs 실제 흡착 (Surface Gripper) 비교: 같은 시드, 같은 시간. 결과는 각각 test_logs/ 에 남는다
#   tools/compare_gripper.sh [이름 꼬리표]     예) tools/compare_gripper.sh j4fix
TAG=${1:+_$1}
T=~/scara_cell/tools/run_test.sh
$T ros_vacuum_60s$TAG   ros  --duration 60 --seed 1 --gripper vacuum
$T ros_virtual_60s$TAG  ros  --duration 60 --seed 1 --gripper virtual
$T cell_vacuum_60s$TAG  cell --duration 60 --seed 1 --gripper vacuum
$T cell_virtual_60s$TAG cell --duration 60 --seed 1 --gripper virtual
