#!/bin/bash
# gripper_dims.py 치수로 그리퍼 STEP 을 만든다 -> cad/gripper.step (FreeCAD 에서 열어 고친다)
#   bash ~/scara_description/tools/export_gripper_step.sh [저장 경로]
set -eo pipefail
cd "$(dirname "$0")/.."
OUT=$(realpath -m "${1:-cad/gripper.step}")
GRIPPER_CAD_MODE=export GRIPPER_STEP="$OUT" freecad.cmd "$PWD/tools/gripper_cad.py" 2>&1 | grep -E "\[cad\]|Error|Exception|Traceback" || true
