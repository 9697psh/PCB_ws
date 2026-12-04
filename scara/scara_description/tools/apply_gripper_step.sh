#!/bin/bash
# 고친 그리퍼 STEP (와 gripper_style.json 색) 을 로봇에 다시 적용한다
#   bash ~/scara_description/tools/apply_gripper_step.sh [STEP 경로, 기본 cad/gripper.step]
# 순서: STEP -> 메시·질량·컵 위치 (FreeCAD) -> URDF -> USD (Isaac Sim, 색 포함) -> 미리보기 그림
set -eo pipefail
cd "$(dirname "$0")/.."
STEP=$(realpath "${1:-cad/gripper.step}")
echo "== 1. STEP 읽기: $STEP"
GRIPPER_CAD_MODE=import GRIPPER_STEP="$STEP" freecad.cmd "$PWD/tools/gripper_cad.py" 2>&1 | grep -E "\[cad\]|Error|Exception|Traceback|assert" || true
test -f work/gripper_from_step.json
echo "== 2. URDF"
python3 tools/make_gripper.py --from-step
echo "== 3. USD (Isaac Sim)"
~/isaacsim/python.sh tools/import_gripper_robot.py 2>&1 | grep -E "^\[(import|drive|gripper|style|mass|done)\]|Traceback|Error:" | grep -v "\[Warning\]" || true
echo "== 4. 미리보기"
python3 tools/preview_gripper.py 2>&1 | grep -v -i "findfont\|glyph" || true
echo "끝. 확인: gripper_preview.png, 창으로 보기: ~/isaacsim/python.sh tools/test_gripper_pick.py --gui"
