#!/bin/bash
# 3단계: 벨트 속도 x 로봇 속도 실험표. 벨트 위 PCB 간격은 약 0.17 m 로 유지 (벨트가 빨라지면 투입량도 늘어난다).
# 한 프로세스 버전 + 실제 흡착 + 정답값 비전(잡음 0.3 mm). 로봇 속도별로 3 개를 동시에 돌린다.
#   tools/speed_sweep.sh [시간 s] [꼬리표]   (꼬리표를 주면 폴더 이름이 <시각>_<꼬리표>_sweep_v.._s.. 가 된다)
DUR=${1:-60}
TAG=${2:+${2}_}
T=~/scara_cell/tools/run_test.sh
for V in 0.08 0.12 0.16 0.24; do
  A=$(python3 -c "print(round(0.17/$V*0.88,3))"); B=$(python3 -c "print(round(0.17/$V*1.12,3))")
  for S in 1.0 1.5 2.0; do
    $T ${TAG}sweep_v${V}_s${S} cell --duration $DUR --seed 1 --gripper vacuum --vision gt --belt-speed $V --interval $A $B --speed $S > /dev/null 2>&1 &
  done
  wait
done
