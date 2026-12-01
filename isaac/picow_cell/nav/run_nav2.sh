#!/bin/bash
# 공장 지도로 Nav2 를 켠다 (AMR = Isaac 의 iw_hub). Isaac 을 먼저 켜 둘 것 (--no-ros 없이)
#   bash nav/run_nav2.sh              v4 공장 (직사각형, 하역 구역 3 개. run_scene_v4.py 로 켠 Isaac)
#   bash nav/run_nav2.sh --base       예전 공장 (라인 3 개, 출하장. run_scene.py 로 켠 Isaac)
#   bash nav/run_nav2.sh --local      이 PC 안에서만 보이는 도메인 (99, LOCALHOST). Isaac 도 같은 값으로 켜야 한다
#   bash nav/run_nav2.sh --rviz       RViz 도 같이
#   bash nav/run_nav2.sh --amcl       위치를 라이다로 추정한다 (AMCL). 아래 설명 참고
#   bash nav/run_nav2.sh --no-lanes   통로 가중치 지도를 쓰지 않는다 (가장 짧은 길로 간다)
# 통로: v4 공장은 기본으로 통로 가중치 지도(nav/pcb_factory_v4_lanes.yaml, build_lane_mask.py 가 만든다)를 쓴다.
#       AMR 이 바닥 노란 선의 통로로 다닌다 (근거: docs/amr_lane_decision.md). 예전 공장(--base)에는 통로 지도가 없다
# 지도, 처음 위치, 라인 1 도킹 자리는 배치 파일(cell_config_v4.py / cell_config.py)에서 읽어 nav2_params.yaml 에 넣는다
# 위치 (map -> odom):
#   기본      Isaac 의 오도메트리(/chassis/odom, tf odom -> base_link)는 오차가 없다. 그래서 map -> odom 을
#             "AMR 이 시작한 자리 = 라인 1 AMR 자리" 로 고정해서 준다. Isaac 을 --amr-at-dock (--team 이면 저절로) 으로 켜야 맞는다
#   --amcl    실제 로봇처럼 AMCL 이 라이다로 추정한다. 1 m/s 로 달릴 때 0.2 ~ 0.4 m 틀어져서 (2026-11-30 측정)
#             라인 자리에 후진으로 들어가는 도킹이 실패한다. 설정을 더 맞춰야 쓸 수 있다
# Isaac 과 달리 이 스크립트는 /opt/ros/jazzy 를 쓴다 (새 터미널에서. isaac_env.sh 를 source 한 터미널 말고)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RVIZ=0; AMCL=0; LAYOUT=v4; LANES=1
for a in "$@"; do
    case "$a" in
        --local) export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
                 unset FASTRTPS_DEFAULT_PROFILES_FILE ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ;;
        --rviz)  RVIZ=1 ;;
        --amcl)  AMCL=1 ;;
        --base)  LAYOUT=base ;;
        --v4)    LAYOUT=v4 ;;
        --no-lanes) LANES=0 ;;
    esac
done
source /opt/ros/jazzy/setup.bash
PARAMS="$(mktemp /tmp/pcb_nav2_params_XXXXXX.yaml)"
# 배치 값 -> 설정 파일 (임시). 출력: 지도 경로, 시작 x, y, yaw(rad), 통로 지도 경로 (없으면 -)
INFO="$(cd "$HERE/.." && python3 - "$LAYOUT" "$AMCL" "$HERE/nav2_params.yaml" "$PARAMS" "$LANES" <<'PY'
import importlib, math, sys, yaml
sys.path.insert(0, ".")
layout, amcl, src, out, want_lanes = sys.argv[1], sys.argv[2] == "1", sys.argv[3], sys.argv[4], sys.argv[5] == "1"
cfg = importlib.import_module("cell_config_v4" if layout == "v4" else "cell_config")
x, y, yaw = cfg.AMR_DOCK[0], cfg.AMR_DOCK[1], math.radians(cfg.AMR_DOCK[2])
params = yaml.safe_load(open(src))
a = params["amcl"]["ros__parameters"]
a["initial_pose"].update(x=float(x), y=float(y), yaw=float(yaw))
a["tf_broadcast"] = amcl                    # 기본: AMCL 은 tf 를 내지 않는다 (map -> odom 은 아래에서 고정 값으로)
# 후진 도킹: dock 의 yaw = 들어가는 방향 = AMR 이 끝에 보는 방향의 반대
params["docking_server"]["ros__parameters"]["line1"]["pose"] = [float(x), float(y), float(yaw + math.pi)]
# 통로 가중치 지도: 지도 파일 이름의 _map -> _lanes. 없거나 안 쓰면 global costmap 에서 필터를 뺀다
lanes = cfg.NAV_MAP_YAML.with_name(cfg.NAV_MAP_YAML.stem.replace("_map", "_lanes") + ".yaml")
use_lanes = want_lanes and lanes.is_file()
if not use_lanes:
    g = params["global_costmap"]["global_costmap"]["ros__parameters"]
    g.pop("filters", None)
    g.pop("lane_filter", None)
yaml.safe_dump(params, open(out, "w"), sort_keys=False, allow_unicode=True, width=1000)
print(cfg.NAV_MAP_YAML, x, y, yaw, lanes if use_lanes else "-")
PY
)"
if [ -z "$INFO" ]; then echo "배치 값을 읽지 못했습니다 (cell_config 확인)"; rm -f "$PARAMS"; exit 1; fi
read -r MAP START_X START_Y START_YAW LANE_MAP <<< "$INFO"
PIDS=""
if [ "$LANE_MAP" != "-" ]; then
    ros2 launch "$HERE/lane_filter.launch.py" mask:="$LANE_MAP" &
    PIDS="$PIDS $!"
fi
if [ "$AMCL" = 0 ]; then
    ros2 run tf2_ros static_transform_publisher --x "$START_X" --y "$START_Y" --yaw "$START_YAW" \
        --frame-id map --child-frame-id odom --ros-args -r __node:=pcb_map_to_odom &
    PIDS="$PIDS $!"
fi
echo "Nav2: 배치 $LAYOUT, 지도 $MAP, 통로 지도 $([ "$LANE_MAP" != "-" ] && echo "$LANE_MAP" || echo '안 씀 (가장 짧은 길)'), 라인 1 자리 ($START_X, $START_Y)," \
     "위치 $([ "$AMCL" = 1 ] && echo 'AMCL (라이다 추정)' || echo 'Isaac 오도메트리 그대로 (map -> odom 고정)'), ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
if [ "$RVIZ" = 1 ]; then
    ros2 launch nav2_bringup rviz_launch.py use_sim_time:=True &
    PIDS="$PIDS $!"
fi
trap 'kill $PIDS 2>/dev/null; rm -f "$PARAMS"' EXIT
ros2 launch nav2_bringup bringup_launch.py use_sim_time:=True map:="$MAP" params_file:="$PARAMS"
