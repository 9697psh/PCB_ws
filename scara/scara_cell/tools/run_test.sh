#!/bin/bash
# 시험 실행 + 기록 남기기. 시험마다 test_logs/<날짜_시각>_<이름>/ 에 명령, 설정 사본, 로그, 보고서, 사진을 모으고
# test_logs/TEST_INDEX.md 에 한 줄 요약을 덧붙인다.
#
#   tools/run_test.sh <이름> ros    [시뮬레이터 옵션...]   ROS 2 통합 (Isaac 시뮬레이터 + 비전 노드 + 피커 노드)
#   tools/run_test.sh <이름> cell   [run_scara_cell 옵션...] 한 프로세스 버전 (run_scara_cell.py, 헤드리스)
#   tools/run_test.sh <이름> dual   [run_dual_cell 옵션...]  4단계 2모듈 그리퍼 셀 (run_dual_cell.py, 헤드리스)
#   tools/run_test.sh <이름> vision [--n N --seed S]        비전 정확도 (사진 촬영 + 정답 비교)
#
# 예) tools/run_test.sh ros_baseline ros --duration 60 --seed 1
#     tools/run_test.sh cell_fast cell --duration 90 --vision gt --interval 1.0 1.4
#     tools/run_test.sh d455_acc vision --n 25 --seed 11
set -u
NAME=$1; KIND=$2; shift 2
CELL="$(cd "$(dirname "$0")/.." && pwd)"
STAMP=$(date +%Y%m%d_%H%M%S)
DIR="$CELL/test_logs/${STAMP}_${NAME}"
mkdir -p "$DIR"
cp "$CELL/cell_config.py" "$DIR/cell_config_snapshot.py"
[ -f "$CELL/cam_calib.json" ] && cp "$CELL/cam_calib.json" "$DIR/"
# 그리퍼는 다른 세션(~/scara_description)이 고치는 파일을 경로로 참조한다 -> 시험 시점의 지문과 설계값을 남긴다
GD="${SCARA_DESC_DIR:-$(cd "$CELL/../scara_description" && pwd)}"
{
  echo "# 시험 시점 그리퍼 파일 (sha256, 수정 시각)"
  for f in "$GD/urdf/scara_gripper/scara_gripper.usd" "$GD"/urdf/scara_gripper/configuration/*.usd "$GD/tools/vacuum_gripper.py" \
           "$GD/tools/suction_configs.py" "$GD/gripper_params.json" "$GD/cad/gripper.step"; do
    [ -f "$f" ] && echo "$(sha256sum "$f" | cut -c1-16)  $(date -r "$f" '+%F %T')  ${f#$GD/}"
  done
} > "$DIR/gripper_version.txt"
[ -f "$GD/gripper_params.json" ] && cp "$GD/gripper_params.json" "$DIR/"
echo "${PICKER:+PICKER=$PICKER }${PICKER_ARGS:+PICKER_ARGS=\"$PICKER_ARGS\" }$KIND $*" > "$DIR/command.txt"
date '+%Y-%m-%d %H:%M:%S' > "$DIR/started.txt"
echo "[test] $DIR"
SUMMARY=""

case "$KIND" in
  ros)
    "$CELL/ros/run_sim.sh" --headless --report "$DIR/report.json" --snapshot "$DIR/scene" "$@" > "$DIR/sim.log" 2>&1 &
    SIM=$!
    (
      set +u                                    # ROS setup.bash 는 정의 안 된 변수를 쓴다 (set -u 면 여기서 끝나 버렸다)
      source /opt/ros/jazzy/setup.bash
      export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}
      python3 "$CELL/ros/vision_node.py" --ros-args -p use_sim_time:=true -p debug_dir:="$DIR/vision" > "$DIR/vision_node.log" 2>&1 &
      V=$!
      PNODE=scara_picker_node.py; [ "${PICKER:-}" = "epson" ] && PNODE=epson_cnv_node.py   # PICKER=epson 이면 Epson 에뮬레이터
      echo "$PNODE" > "$DIR/picker_node.txt"
      python3 "$CELL/ros/$PNODE" --ros-args -p use_sim_time:=true -p debug:=true ${PICKER_ARGS:-} > "$DIR/picker_node.log" 2>&1 &
      P=$!
      while kill -0 $SIM 2>/dev/null; do sleep 2; done
      sleep 1; kill -INT $V $P 2>/dev/null; sleep 2; kill $V $P 2>/dev/null
    ) &
    wait $SIM
    sleep 5
    [ -s "$DIR/picker_node.log" ] || echo "[test] 경고: 피커 노드 로그가 없다 (노드가 안 떴다)" | tee -a "$DIR/sim.log"
    SUMMARY=$(grep -E "^\[sim\] 요약" "$DIR/sim.log" | sed 's/^\[sim\] 요약 //')
    grep -E "^\[sim\]" "$DIR/sim.log" > "$DIR/sim_events.log"
    ;;
  cell)
    ~/isaacsim/python.sh "$CELL/run_scara_cell.py" --headless --report "$DIR/report.json" --snapshot "$DIR/scene" \
        --vision-debug "$DIR/vision" "$@" > "$DIR/run.log" 2>&1
    SUMMARY=$(grep -E "^\[cell\] 요약" "$DIR/run.log" | sed 's/^\[cell\] 요약 //')
    grep -E "^\[cell\]" "$DIR/run.log" > "$DIR/cell_events.log"
    ;;
  dual)
    ~/isaacsim/python.sh "$CELL/run_dual_cell.py" --headless --report "$DIR/report.json" --snapshot "$DIR/scene" \
        --vision-debug "$DIR/vision" "$@" > "$DIR/run.log" 2>&1
    SUMMARY=$(grep -E "^\[cell\] 요약" "$DIR/run.log" | sed 's/^\[cell\] 요약 //')
    grep -E "^\[cell\]" "$DIR/run.log" > "$DIR/cell_events.log"
    cp "$CELL/robot/dual_gripper_params.json" "$DIR/" 2>/dev/null
    ;;
  vision)
    ~/isaacsim/python.sh "$CELL/tools/vision_capture.py" --out "$DIR/shots" "$@" > "$DIR/capture.log" 2>&1
    python3 -I "$CELL/tools/vision_eval.py" "$DIR/shots" | tee "$DIR/eval.txt"
    SUMMARY=$(head -2 "$DIR/eval.txt" | tr '\n' ' ')
    ;;
  *)
    echo "종류는 ros | cell | dual | vision"; exit 1 ;;
esac

date '+%Y-%m-%d %H:%M:%S' > "$DIR/finished.txt"
echo "$SUMMARY" > "$DIR/summary.txt"
IDX="$CELL/test_logs/TEST_INDEX.md"
[ -f "$IDX" ] || printf "# 시험 기록\n\n| 시각 | 이름 | 종류 | 명령 | 요약 | 폴더 |\n|---|---|---|---|---|---|\n" > "$IDX"
echo "| $STAMP | $NAME | $KIND | \`$*\` | ${SUMMARY//|//} | [${STAMP}_${NAME}](${STAMP}_${NAME}/) |" >> "$IDX"
echo "[test] 요약: $SUMMARY"
echo "[test] 기록: $DIR"
