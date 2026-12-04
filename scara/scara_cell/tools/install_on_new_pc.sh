#!/bin/bash
# 새 PC 설치·확인 (scara_bundle_*.run 이 풀고 나서 자동으로 부른다. 직접 다시 돌려도 된다)
#   bash ~/scara_cell/tools/install_on_new_pc.sh            # 확인 + 경로 맞추기 + 짧은 시험 2 개 (약 1 분)
#   bash ~/scara_cell/tools/install_on_new_pc.sh --no-test  # 시험 없이
CELL="$(cd "$(dirname "$0")/.." && pwd)"
DESC="$(cd "$CELL/../scara_description" 2>/dev/null && pwd)"
OK=1
say() { echo "[설치] $*"; }
bad() { echo "[설치] !! $*"; OK=0; }

say "셀 폴더 $CELL"
[ -n "$DESC" ] || { bad "scara_description 폴더가 scara_cell 옆에 없다"; exit 1; }
say "로봇·그리퍼 폴더 $DESC"

# 1) Isaac Sim 5.1 (~/isaacsim/python.sh 를 쓴다)
if [ ! -x "$HOME/isaacsim/python.sh" ]; then
  for c in "${ISAACSIM_PATH:-}" "$HOME/isaac-sim" "$HOME/isaacsim-5.1" /isaac-sim /opt/isaacsim; do
    if [ -n "$c" ] && [ -x "$c/python.sh" ]; then ln -s "$c" "$HOME/isaacsim"; say "Isaac Sim 연결: ~/isaacsim -> $c"; break; fi
  done
fi
if [ -x "$HOME/isaacsim/python.sh" ]; then
  say "Isaac Sim: $(head -1 "$HOME/isaacsim/VERSION" 2>/dev/null)   (이 셀은 5.1.0 에서 만들었다)"
else
  bad "Isaac Sim 5.1 을 찾지 못했다. ~/isaacsim 에 설치하거나, ISAACSIM_PATH=<설치 폴더> 로 다시 실행"
fi
command -v nvidia-smi > /dev/null && say "GPU: $(nvidia-smi --query-gpu=name,driver_version --format=csv,noheader | head -1)" || bad "nvidia-smi 없음 (NVIDIA 드라이버)"

# 2) ROS 2 Jazzy (ROS 버전 셀에만 필요) + 시스템 파이썬 패키지 + 한글 글꼴
[ -f /opt/ros/jazzy/setup.bash ] && say "ROS 2 Jazzy 있음" || say "ROS 2 Jazzy 없음 (ROS 버전 셀을 쓸 때만 필요. 한 프로세스 셀은 상관없음)"
MISS=""
python3 -c "import cv2" 2>/dev/null || MISS="$MISS python3-opencv"
python3 -c "import matplotlib" 2>/dev/null || MISS="$MISS python3-matplotlib"
python3 -c "import numpy" 2>/dev/null || MISS="$MISS python3-numpy"
fc-list 2>/dev/null | grep -qi nanum || MISS="$MISS fonts-nanum"
if [ -n "$MISS" ]; then
  say "빠진 패키지:$MISS"
  read -r -p "[설치] 지금 sudo apt install 할까요? (y/N) " a
  if [ "$a" = "y" ]; then sudo apt install -y $MISS || bad "패키지 설치 실패"; else bad "나중에: sudo apt install$MISS"; fi
else
  say "파이썬 패키지·글꼴 있음"
fi

# 3) 경로 맞추기: 셀 코드는 폴더 기준이라 그대로 된다. 그리퍼 세션 파일(scara_description)에는 만든 PC 의 경로가 박혀 있어서 바꾼다
OLD=/home/rokey/scara_description
if [ "$DESC" != "$OLD" ]; then
  n=$(grep -rlI "$OLD" "$DESC" 2>/dev/null | wc -l)
  grep -rlI "$OLD" "$DESC" 2>/dev/null | xargs -r sed -i "s#$OLD#$DESC#g"
  say "scara_description 안의 경로 $n 개 파일을 $DESC 로 바꿈"
fi
python3 "$CELL/tools/make_dual_gripper_urdf.py" > /dev/null && say "2모듈 그리퍼 URDF 를 이 PC 경로로 다시 만듦 (USD 는 그대로 씀)"
find "$CELL" "$DESC" -name __pycache__ -type d -prune -exec rm -rf {} + 2>/dev/null

# 4) RealSense D455 모델은 실행할 때 인터넷에서 받는다
URL=$(python3 -c "import sys; sys.path.insert(0, '$CELL'); import cell_config as C; print(C.RS_D455_URL)")
curl -sfI --max-time 10 "$URL" > /dev/null && say "D455 모델 주소 접속 됨" || bad "D455 모델 주소에 접속 안 됨 (인터넷 필요: $URL)"

# 5) 짧은 시험 2 개 (한 장 그리퍼 셀, 2모듈 셀) -> 만든 PC 의 결과와 비교
if [ "${1:-}" != "--no-test" ] && [ -x "$HOME/isaacsim/python.sh" ]; then
  say "확인 시험 2 개 (각 시뮬레이션 20 s, 동시에, 약 1 분)"
  "$CELL/tools/run_test.sh" newpc_check_cell cell --duration 20 --seed 1 --vision gt > /dev/null 2>&1 &
  "$CELL/tools/run_test.sh" newpc_check_dual dual --duration 20 --seed 1 --vision gt > /dev/null 2>&1
  wait
  python3 - "$CELL" <<'PY'
import json, glob, sys
from pathlib import Path
cell = Path(sys.argv[1])
ref = json.loads((cell / "tools" / "move_reference.json").read_text())
ok = True
for k in ("cell", "dual"):
    d = sorted(glob.glob(str(cell / "test_logs" / f"*_newpc_check_{k}")))
    rp = Path(d[-1]) / "report.json" if d else None
    if not rp or not rp.exists():
        print(f"[설치] !! {k} 시험 결과가 없다 ({d[-1] if d else '-'}/run.log 확인)"); ok = False; continue
    s = json.loads(rp.read_text())["summary"]; r = ref[k]
    same = abs(s["placed"] - r["placed"]) <= 1 and (s["place_xy_err_max_mm"] or 0) < 1.0
    ok &= same
    print(f"[설치] {k}: 놓음 {s['placed']} (만든 PC {r['placed']}), 놓침 {s['missed']} ({r['missed']}), 흡착 실패 {s['grip_fail']} ({r['grip_fail']}), "
          f"놓은 오차 최대 {s['place_xy_err_max_mm']} mm -> {'같음' if same else '다름: run.log 확인'}   ({d[-1]})")
print("[설치] 확인 시험 통과" if ok else "[설치] !! 확인 시험 결과가 만든 PC 와 다르다")
PY
fi
[ $OK = 1 ] && say "끝. 안내: $CELL/docs/MOVE_TO_NEW_PC.md" || say "끝 (위 !! 항목 확인). 안내: $CELL/docs/MOVE_TO_NEW_PC.md"
