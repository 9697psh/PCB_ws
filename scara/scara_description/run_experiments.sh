#!/bin/bash
# 흡착 실험 전체 (약 10 분). 결과는 실행마다 새 폴더 experiments/<날짜_시각>_all/ 에 남는다 (덮어쓰지 않음)
#   calib/ sweep_main/ sweep_missing/ cases/ figures/  + command.txt, gripper_params.json, gripper_version.txt
# 실행: bash ~/scara_description/run_experiments.sh
#   흡착 세기·동작 바꾸기: DP="5,10,20,30,40,60" MOTIONS="hang,spin:0.15" bash run_experiments.sh
set -eo pipefail
cd "$(dirname "$0")"
SIM=~/isaacsim/python.sh
DP=${DP:-"2,5,10,20,40,60"}
MOTIONS=${MOTIONS:-"hang,move:0.4,move:0.15,spin:0.2"}
RUN=experiments/$(date +%Y%m%d_%H%M%S)_all
mkdir -p "$RUN"
echo "DP=\"$DP\" MOTIONS=\"$MOTIONS\" bash run_experiments.sh" > "$RUN/command.txt"
cp gripper_params.json "$RUN/"
sha256sum urdf/scara_gripper/scara_gripper.usd > "$RUN/gripper_version.txt"
show() { grep --line-buffered -E "^\[(calib|sweep|case|save)\]|^  [^ ]|Traceback|Error:" | grep --line-buffered -v "\[Warning\]" || true; }   # Isaac 로그는 숨기고 결과만
echo "== 기록 폴더: $RUN"

echo "== 실험 0: Surface Gripper 성질 확인"
$SIM tools/suction_experiments.py --exp calib --out "$RUN/calib" 2>&1 | tee "$RUN/calib.log" | show
echo "== 실험 1·2: 흡착 세기 x 동작 x 배치"
$SIM tools/suction_experiments.py --exp sweep --dp "$DP" --motions "$MOTIONS" --images --out "$RUN/sweep_main" 2>&1 | tee "$RUN/sweep_main.log" | show
echo "== 고장 시나리오: RP2040 이 없는 보드"
$SIM tools/suction_experiments.py --exp sweep --configs missing_rp2040 --dp "$DP" --motions "$MOTIONS" --images --out "$RUN/sweep_missing" 2>&1 | tee "$RUN/sweep_missing.log" | show
echo "== 트러블슈팅 사례: 고치기 전 / 고친 후"
$SIM tools/suction_experiments.py --exp cases --out "$RUN/cases" 2>&1 | tee "$RUN/cases.log" | show
echo "== 그림"
python3 tools/plot_experiments.py "$RUN/sweep_main" "$RUN/sweep_missing" --calib "$RUN/calib" --cases "$RUN/cases" --out "$RUN/figures" 2>&1 | grep -v -i "findfont\|glyph\|tight"
echo "== 끝: $RUN/figures"
