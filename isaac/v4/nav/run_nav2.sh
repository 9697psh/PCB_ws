#!/bin/bash
# 공장 지도로 Nav2 를 켠다 (AMR = Isaac 의 iw_hub). Isaac 을 먼저 켜 둘 것 (--no-ros 없이)
#   bash nav/run_nav2.sh              v4 공장 (직사각형, 하역 구역 3 개. run_scene_v4.py 로 켠 Isaac)
#   bash nav/run_nav2.sh --base       예전 공장 (라인 3 개, 출하장. run_scene.py 로 켠 Isaac)
#   bash nav/run_nav2.sh --local      이 PC 안에서만 보이는 도메인 (99, LOCALHOST). Isaac 도 같은 값으로 켜야 한다
#   bash nav/run_nav2.sh --rviz       RViz 도 같이
#   bash nav/run_nav2.sh --amcl       위치를 라이다로 추정한다 (AMCL). 아래 설명 참고
#   bash nav/run_nav2.sh --no-lanes   통로 가중치 지도를 쓰지 않는다 (가장 짧은 길로 간다)
#   bash nav/run_nav2.sh --only amr1  한 대만 (v4 기본은 두 대: amr1 = 이름공간 없음, amr2 = 이름공간 amr2)
# 6 차 (2026-12-04 밤): v4 는 AMR 두 대 모두 Nav2 (제어기 Regulated Pure Pursuit) 를 띄운다.
#   amr1: /cmd_vel, /chassis/odom, /tf          amr2: /amr2/cmd_vel, /amr2/chassis/odom, /amr2/tf (bringup 이 tf 를 이름공간 아래로 돌린다)
#   설정은 nav2_params.yaml 하나에서 AMR 마다 임시 파일을 만든다 (amr2 는 절대 토픽 /front_2d_lidar ... 앞에 /amr2)
#   Isaac 의 AMR 은 cmd_vel_safe 를 듣는다: 셀 (smt_amr.Traffic) 이 cmd_vel 을 두 AMR 사이 거리로 줄여 cmd_vel_safe 로 보낸다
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
RVIZ=0; AMCL=0; LAYOUT=v4; LANES=1; ONLY=""; NEXT=""
for a in "$@"; do
    if [ "$NEXT" = only ]; then ONLY="$a"; NEXT=""; continue; fi
    case "$a" in
        --only)  NEXT=only ;;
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
TMPD="$(mktemp -d /tmp/pcb_nav2_XXXXXX)"
# 배치 값 -> AMR 마다 설정 파일 (임시). 한 줄에 AMR 하나: 이름 이름공간 설정파일 지도 x y yaw(rad) 통로지도(없으면 -)
INFO="$(cd "$HERE/.." && python3 - "$LAYOUT" "$AMCL" "$HERE/nav2_params.yaml" "$TMPD" "$LANES" "$ONLY" <<'PY'
import copy, importlib, math, sys, yaml
sys.path.insert(0, ".")
layout, amcl, src, tmpd, want_lanes, only = sys.argv[1], sys.argv[2] == "1", sys.argv[3], sys.argv[4], sys.argv[5] == "1", sys.argv[6]
cfg = importlib.import_module("cell_config_v4" if layout == "v4" else "cell_config")
units = getattr(cfg, "AMR_UNITS", None) if layout == "v4" else None
robots = [(n, u.get("ns", ""), u["dock"]) for n, u in units.items()] if units else [("amr1", "", cfg.AMR_DOCK)]
if only:
    robots = [r for r in robots if r[0] == only]
base = yaml.safe_load(open(src))
lanes = cfg.NAV_MAP_YAML.with_name(cfg.NAV_MAP_YAML.stem.replace("_map", "_lanes") + ".yaml")
use_lanes = want_lanes and lanes.is_file()
# 이름공간 AMR: Isaac 쪽 토픽 (/front_2d_lidar, /back_2d_lidar, /chassis) 과 Nav2 의 절대 토픽 (/local_costmap) 앞에 /<ns>
PREFIX = ("/front_2d_lidar", "/back_2d_lidar", "/chassis", "/local_costmap")


def ns_topics(v, ns):
    if isinstance(v, dict):
        return {k: ns_topics(x, ns) for k, x in v.items()}
    if isinstance(v, list):
        return [ns_topics(x, ns) for x in v]
    if isinstance(v, str) and ns and v.startswith(PREFIX):
        return f"/{ns}{v}"
    return v


for name, ns, (x, y, yaw_deg) in robots:
    yaw = math.radians(yaw_deg)
    params = ns_topics(copy.deepcopy(base), ns)
    a = params["amcl"]["ros__parameters"]
    a["initial_pose"].update(x=float(x), y=float(y), yaw=float(yaw))
    a["tf_broadcast"] = amcl                # 기본: AMCL 은 tf 를 내지 않는다 (map -> odom 은 아래에서 고정 값으로)
    # 후진 도킹: dock 의 yaw = 들어가는 방향 = AMR 이 끝에 보는 방향의 반대
    params["docking_server"]["ros__parameters"]["line1"]["pose"] = [float(x), float(y), float(yaw + math.pi)]
    if not use_lanes:
        g = params["global_costmap"]["global_costmap"]["ros__parameters"]
        g.pop("filters", None)
        g.pop("lane_filter", None)
    out = f"{tmpd}/{name}.yaml"
    yaml.safe_dump(params, open(out, "w"), sort_keys=False, allow_unicode=True, width=1000)
    print(name, ns or "-", out, cfg.NAV_MAP_YAML, x, y, yaw, lanes if use_lanes else "-")
PY
)"
if [ -z "$INFO" ]; then echo "배치 값을 읽지 못했습니다 (cell_config 확인, --only 이름 확인)"; rm -rf "$TMPD"; exit 1; fi
PIDS=""
trap 'kill $PIDS 2>/dev/null; rm -rf "$TMPD"' EXIT
LANE_STARTED=0
while read -r NAME NS PARAMS MAP START_X START_Y START_YAW LANE_MAP; do
    if [ "$LANE_MAP" != "-" ] && [ "$LANE_STARTED" = 0 ]; then       # 통로 지도는 하나를 같이 쓴다 (/costmap_filter_info, /lane_mask)
        ros2 launch "$HERE/lane_filter.launch.py" mask:="$LANE_MAP" &
        PIDS="$PIDS $!"; LANE_STARTED=1
    fi
    if [ "$NS" = "-" ]; then NSARGS=""; TFREMAP=""; NSNAME="없음"; else NSARGS="namespace:=$NS use_namespace:=True"; TFREMAP="-r /tf_static:=/$NS/tf_static"; NSNAME="$NS"; fi
    if [ "$AMCL" = 0 ]; then
        ros2 run tf2_ros static_transform_publisher --x "$START_X" --y "$START_Y" --yaw "$START_YAW" \
            --frame-id map --child-frame-id odom --ros-args -r __node:=pcb_map_to_odom_$NAME $TFREMAP &
        PIDS="$PIDS $!"
    fi
    echo "Nav2 $NAME (이름공간 $NSNAME, 제어기 RPP): 배치 $LAYOUT, 지도 $MAP, 통로 지도 $([ "$LANE_MAP" != "-" ] && echo "$LANE_MAP" || echo '안 씀 (가장 짧은 길)'), 도킹 자리 ($START_X, $START_Y)," \
         "위치 $([ "$AMCL" = 1 ] && echo 'AMCL (라이다 추정)' || echo 'Isaac 오도메트리 그대로 (map -> odom 고정)'), ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
    ros2 launch nav2_bringup bringup_launch.py use_sim_time:=True map:="$MAP" params_file:="$PARAMS" $NSARGS &
    PIDS="$PIDS $!"
    if [ "$RVIZ" = 1 ]; then
        ros2 launch nav2_bringup rviz_launch.py use_sim_time:=True $NSARGS &
        PIDS="$PIDS $!"
    fi
done <<< "$INFO"
wait
