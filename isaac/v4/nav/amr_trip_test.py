#!/usr/bin/env python3
"""AMR (iw_hub) 를 Nav2 로 몇 곳 보내 보고, 걸린 시간과 선 자리의 오차를 잰다.

    먼저:  Isaac (run_scene_v4.py --team) 과 Nav2 (nav/run_nav2.sh) 를 켠다
    실행:  source /opt/ros/jazzy/setup.bash
           python3 nav/amr_trip_test.py  fwd:2.5,0.3  go:repair  wait:3  back:2.5,0.2  dock:line1
    단계:  go:이름           Nav2 로 그 구역의 정차 자리까지 (cell_config 의 AMR_STOPS: v4 는 scrap / repair / shipping)
           go:x,y,yaw도      Nav2 로 그 자리까지 (지도 좌표 = 씬 좌표)
           back:거리[,속도]  그대로 뒤로 (m, m/s. 기본 0.15)
           fwd:거리[,속도]   그대로 앞으로
           wait:초
           dock:line1        Nav2 도킹 (nav2_params.yaml 의 docks). 대기 자리로 간 뒤 후진으로 들어간다
           dock:line1,here   대기 자리로 가지 않고 지금 선 곳에서 곧장 후진으로 들어간다 (자리의 정면, 같은 방향으로 서 있을 때)
           undock            자리에서 앞으로 나온다
           out:거리[,속도]   그대로 앞으로 (Nav2 를 거치지 않고 /cmd_vel 로 직접. 장애물 검사 없음: 셀 옆 틈이 좁은 라인 자리에서 나올 때만)
           tour[:구역,...]   순회: 라인 자리 -> 남북 통로 -> 구역들 (전진으로 들어가고 후진으로 통로까지 나온다) -> 후진으로 라인 자리
                             구역을 안 적으면 세 구역 모두. 라인 자리 정면의 구역(repair)을 마지막에 들른다
           spin:yaw도        제자리에서 그 방향까지 돈다 (/cmd_vel 로 직접, 오도메트리로 본다)
           line:x,y,yaw도[,속도]   그 자리까지 yaw 방향으로 곧게 앞으로 (/cmd_vel 로 직접. 장애물 검사 없음: 라인 자리에 들어갈 때만)
           lineb:x,y,yaw도[,속도]  같은 것을 후진으로 (라인 자리에서 나올 때만)
           hold:구역          --serve: 셀이 그 구역의 하역을 끝냈다고 알릴 때까지 (/amr/zone_status) 선다. 단계로만 돌릴 때는 2 초
           enter:구역         통로(x AMR_SPINE_X)에서 그 구역 정차 자리까지 동쪽으로 곧게 (/cmd_vel 직선 주행. 2026-12-02: 구역 안 갠트리 다리 / 하역대 옆에서
                              Nav2 가 경로를 틀다 포기했다 -> 구역 안 5 m 는 늘 같은 직선이라 Nav2 를 쓰지 않는다)
           leave:구역         정차 자리에서 통로까지 후진으로 곧게
           aisle:x,y,yaw도[,속도]  통로에서 그 자리까지: 제자리에서 그쪽으로 돌고 -> 곧게 -> 제자리에서 yaw 로 (/cmd_vel 직접. 장애물 검사 없음.
                              2026-12-02: 순회의 통로 구간을 Nav2 대신 이것으로. Nav2 는 69 deg 넘게 어긋날 때만 제자리에서 돌고 나머지는 달리면서 돌아 큰 호를 그렸다)
           clear             장애물 지도를 지운다 (시작할 때 한 번은 저절로 한다)
    --serve      단계를 주지 않고 기다린다: 셀(Isaac, smt_amr.py)이 /amr/tour_request 로 반출을 요청하면 그 구역들을 순회하고
                 /amr/tour_status 로 진행을 알린다. 시나리오 14 (AMR 반출) 를 셀과 연결할 때 쓴다
    --csv 파일   1 초마다 진짜 위치와 Nav2 가 아는 위치를 남긴다
    --base       예전 공장 (run_scene.py, run_nav2.sh --base). 기본은 v4 공장

5 차 순회 (기본, 오도메트리 직선): 도킹 자리 -> 자기 구역까지 앞으로 일자 -> 하역 -> 후진으로 일자 (회전 없음). 교차점 앞뒤에서 허락
    --nav2 (선택): Nav2 를 쓰는 단계 (go: / nav: / dock:). amr2 도 된다 (Nav2 이름공간 amr2, run_nav2.sh 가 두 대를 띄운다)
           nav:x,y,yaw도     Nav2 (RPP) 로 그 자리까지 (실패하면 장애물 지도를 지우고 두 번까지 다시). --nav2 가 없으면 aisle 과 같다
    두 AMR 사이 감속 / 정지는 셀 (Isaac, smt_amr.Traffic) 이 한다: 이 노드와 Nav2 는 /cmd_vel 로 내고, Isaac AMR 은 줄인 cmd_vel_safe 를 듣는다

v4 (SMT 셀, 15 x 10 m) 의 예전 순회 (4 차까지):  python3 nav/amr_trip_test.py tour          (= tour:scrap,shipping,repair)
    AMR 은 늘 동쪽을 본다. 구역에서 180 도 돌지 않고 후진으로 남북 통로까지 나온 뒤 다음 구역으로 간다.
    마지막 구역(repair)은 라인 자리의 정면이라 후진으로 통로까지 나온 뒤 그대로 후진 도킹한다 (회전 없음).

진짜 위치 = Isaac 의 /chassis/odom (시작 자리 기준, 오차 없음) + 시작 자리(--start, 기본 라인 1 AMR 자리).
Nav2 가 아는 위치 = tf map -> base_link (AMCL).
"""
import argparse
import importlib
import math
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

parser = argparse.ArgumentParser()
parser.add_argument("steps", nargs="*")
parser.add_argument("--serve", action="store_true", help="셀의 반출 요청(/amr/tour_request)을 기다렸다가 순회를 돈다")
parser.add_argument("--base", action="store_true", help="예전 공장 배치 (cell_config.py). 기본은 v4 (cell_config_v4.py)")
parser.add_argument("--start", default="", help="Isaac 이 시작할 때 AMR 이 있던 자리 x,y,yaw도 (기본: 배치의 라인 1 AMR 자리)")
parser.add_argument("--csv", default="")
parser.add_argument("--amr", default="amr1", help="v4: 움직일 AMR (amr1 = 예제 iw_hub, 토픽 /cmd_vel. amr2 = 복사본, 토픽 /amr2/cmd_vel). 셀과의 토픽도 /amr, /amr2")
parser.add_argument("--nav2", action="store_true", help="Nav2 (run_nav2.sh) 를 쓴다 (go: / nav: / dock: 단계용. amr2 는 Nav2 이름공간 amr2). 기본은 Nav2 없이 오도메트리 직선 주행")
parser.add_argument("--timeout", type=float, default=300.0, help="한 단계에 주는 시간 (시뮬레이션 초)")
parser.add_argument("--zone-timeout", type=float, default=600.0, help="--serve: 구역 하역을 기다리는 시간 (시뮬레이션 초)")
args = parser.parse_args()
if not args.steps and not args.serve:
    parser.error("단계를 주거나 --serve 를 붙인다")
# 배치 값 (라인 1 자리, 구역 정차 자리)은 Isaac 쪽과 같은 파일에서 읽는다
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
cfg = importlib.import_module("cell_config" if args.base else "cell_config_v4")
STOPS = {name: tuple(float(v) for v in pose) for name, pose in cfg.AMR_STOPS.items()}
UNIT = getattr(cfg, "AMR_UNITS", {}).get(args.amr, dict(ns="", topic="amr", dock=STOPS["line1"]))
NS = ("/" + UNIT["ns"]) if UNIT.get("ns") else ""         # Isaac ROS 그래프 토픽 앞 (amr2: /amr2/cmd_vel, /amr2/chassis/odom)
TOPIC = UNIT["topic"]                                    # 셀과 주고받는 토픽 앞 (/amr/..., /amr2/...)
# 기본 = Nav2 없이 오도메트리 직선 주행 (5 차 그대로. 6 차에 Nav2 기본으로 바꿨다가 사용자 요청으로 되돌림). --nav2 는 두 대 모두 된다
DIRECT = not args.nav2
HOME = tuple(float(v) for v in UNIT["dock"])
STOPS["line1"] = HOME                                    # 이 AMR 의 라인 자리
X0, Y0, YAW0 = (float(v) for v in args.start.split(",")) if args.start else HOME
DOCK_GOALS = {"line1": HOME}                             # 도킹이 끝났을 때 AMR 이 있어야 할 자리 (오차 계산용)
# 2026-12-03 시연용 최대 속도: 0.35 / 0.5 / 0.4 / 1.0 -> 1.0 / 1.2 / 1.2 / 1.5 m/s. 가감속은 일정하게 LIN_ACCEL (예전: 남은 거리에 비례해 줄여 끝이 길었다)
# 2026-12-03 밤 (사용자 요청 "amr 속도 올려줘"): 직선 1.2 -> 2.0, 후진 1.0 -> 1.5, 가감속 0.5 -> 0.8, 회전 1.2 -> 1.5 rad/s (2.0 -> 3.0 rad/s^2)
#   트레이 위 보드 / Tripler 는 포켓에 얹혀 있을 뿐이다 -> 시험에서 끝난 뒤 포켓 / 자리에서 벗어난 거리를 잰다 (run_scene_v4 의 "미리 채운 것 끝난 뒤 자리")
BACK_SPEED, OUT_SPEED, ZONE_WAIT, LINE_SPEED = 2.5, 3.0, 2.0, 3.0   # 5 차 (사용자 "AMR 더 빠르게"): 1.5 / 2.0 / 2.0 -> 2.5 / 3.0 / 3.0 m/s
AISLE_SPEED = 3.0          # 통로 직선 주행 (m/s). 5 차 2.0 -> 3.0
LIN_ACCEL = 1.2            # 직선 주행 가속 / 감속 (m/s^2). 5 차 0.8 -> 1.2 (포켓에 얹힌 보드 / 조립체가 미끄러지지 않게 더 올리지 않았다. 시험하지 않음)
SPIN_SPEED, SPIN_ACCEL = 1.5, 3.0   # 제자리 회전 최대 각속도 (rad/s), 각가속 (rad/s^2)


def ramp_speed(done, left, top, v_min=0.03):
    """일정 가감속 속도: 출발 sqrt(0.2^2 + 2 a done), 정지 sqrt(2 a left) + v_min, 최고 top"""
    return max(v_min, min(top, math.sqrt(0.04 + 2 * LIN_ACCEL * max(done, 0.0)), math.sqrt(2 * LIN_ACCEL * max(left, 0.0)) + v_min))
def tour_steps(zones, hold=False):
    """순회를 단계로 푼다. 5 차 (2026-12-04, 사용자 "AMR 경로는 꺾이지 말고 일자로"): 도킹 자리와 구역 정차 자리가 한 줄 위에 있다.
    앞으로 곧게 구역까지 -> 하역 -> 후진으로 곧게 도킹 자리까지 (제자리 회전 없음). 교차점 (AMR 1 동서 길 x AMR 2 남북 길) 앞뒤에서 acq / rel
        amr1: [acq] 도킹 -> 교차점 지나 (x + 여유) [rel] -> 수리 구역 -> 후진으로 교차점 앞 -> [acq] 후진으로 도킹 [rel]
        amr2: [acq] 도킹 -> 교차점 지나 (y - 여유) [rel] -> 조립 완료 구역 -> 후진으로 교차점 앞 -> [acq] 후진으로 도킹 [rel]"""
    cx, cy = (float(v) for v in cfg.AMR_CROSSING)
    clear = float(cfg.AMR_CROSSING_CLEAR)
    steps = []
    for zone in zones:
        zx, zy, zyaw = STOPS[zone]
        if abs(zyaw) < 45:                                      # 동쪽을 본다 (amr1, 수리 가능)
            past = (cx + clear, HOME[1])
        else:                                                   # 남쪽을 본다 (amr2, 조립 완료)
            past = (HOME[0], cy - clear)
        steps += ["acq:crossing", f"line:{past[0]},{past[1]},{zyaw},{LINE_SPEED}", "rel:crossing", f"enter:{zone}",
                  f"hold:{zone}" if hold else f"wait:{ZONE_WAIT}", f"lineb:{past[0]},{past[1]},{zyaw},{BACK_SPEED}"]
    return steps + ["acq:crossing", f"lineb:{HOME[0]},{HOME[1]},{HOME[2]},{BACK_SPEED}", "rel:crossing"]


steps = []
for step in args.steps:
    kind, _, value = step.partition(":")
    if kind == "tour":
        zones = [z for z in value.split(",") if z] or [z for z in STOPS if z != "line1"]
        unknown = [z for z in zones if z not in STOPS or z == "line1"]
        if unknown:
            sys.exit(f"모르는 구역: {unknown} (있는 구역: {[z for z in STOPS if z != 'line1']})")
        steps += tour_steps(zones)
    else:
        steps.append(step)
args.steps = steps


def yaw_of(q):
    return math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


def wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


rclpy.init()
if DIRECT:                                               # Nav2 없이: 보통 노드. Nav2 를 부르던 곳은 아무것도 하지 않는다
    from rclpy.node import Node

    nav = Node(f"amr_trip_{args.amr}")
    nav.clearAllCostmaps = lambda: None
else:
    nav = BasicNavigator(f"amr_trip_{args.amr}", namespace=UNIT.get("ns", ""))
nav.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
tf_buffer = Buffer()
tf_listener = TransformListener(tf_buffer, nav)
state = {"odom": None, "log_at": -1.0, "path": 0.0, "last_xy": None}
csv = open(args.csv, "w") if args.csv else None
if csv:
    csv.write("sim_t,step,true_x,true_y,true_yaw,nav_x,nav_y,nav_yaw\n")


def true_pose():
    """Isaac 의 진짜 위치 (씬 좌표)"""
    o = state["odom"]
    if o is None:
        return None
    c, s = math.cos(math.radians(YAW0)), math.sin(math.radians(YAW0))
    p = o.pose.pose.position
    return X0 + c * p.x - s * p.y, Y0 + s * p.x + c * p.y, wrap(YAW0 + yaw_of(o.pose.pose.orientation))


def nav_pose():
    """Nav2 가 알고 있는 위치 (AMCL). Nav2 없이 돌 때는 None"""
    if DIRECT or NS:                                     # amr2: tf 가 /amr2/tf (이 노드의 리스너는 /tf) -> 비교하지 않는다
        return None
    try:
        t = tf_buffer.lookup_transform("map", "base_link", Time())
    except Exception:
        return None
    return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)


def sim_now():
    return nav.get_clock().now().nanoseconds * 1e-9


def on_odom(msg):
    state["odom"] = msg
    tp = true_pose()
    if state["last_xy"] is not None:
        state["path"] += math.hypot(tp[0] - state["last_xy"][0], tp[1] - state["last_xy"][1])
    state["last_xy"] = tp[:2]
    now = sim_now()
    if csv and now - state["log_at"] >= 1.0:
        state["log_at"] = now
        n = nav_pose() or (float("nan"),) * 3
        csv.write(f"{now:.2f},{state.get('step', '')},{tp[0]:.4f},{tp[1]:.4f},{tp[2]:.2f},{n[0]:.4f},{n[1]:.4f},{n[2]:.2f}\n")
        csv.flush()


nav.create_subscription(Odometry, f"{NS}/chassis/odom", on_odom, 10)
# 긴급 정지 ⑰ /cell/estop_state (std_msgs/Bool, RELIABLE + TRANSIENT_LOCAL, depth 1): true 인 동안 AMR 을 세운다. 풀리면 하던 단계를 다시 한다
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

state.update(estop=False, estop_hit=False)
nav.create_subscription(Bool, "/cell/estop_state", lambda m: state.update(estop=bool(m.data)),
                        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))


def hold_while_estop():
    """긴급 정지 중이면 풀릴 때까지 선다. 섰으면 True"""
    if not state["estop"]:
        return False
    say("긴급 정지: AMR 을 세웁니다")
    while state["estop"] and rclpy.ok():
        cmd_pub.publish(Twist())
        rclpy.spin_once(nav, timeout_sec=0.1)
    say("긴급 정지 풀림: 이어서 갑니다")
    return True
cmd_pub = nav.create_publisher(Twist, f"{NS}/cmd_vel", 10)
# 교차점 허락 (셀 = Isaac 의 smt_amr.Traffic). /<topic>/traffic_request 로 청하고 /<topic>/traffic_grant 의 granted 를 기다린다
import json as _json

from std_msgs.msg import String as _String

traffic_pub = nav.create_publisher(_String, f"/{TOPIC}/traffic_request", 10)
nav.create_subscription(_String, f"/{TOPIC}/traffic_grant", lambda m: state.update(grant=_json.loads(m.data)), 10)


def traffic(op, area="crossing"):
    """acquire: 허락이 올 때까지 선 채로 1 초마다 청한다. release: 한 번 알린다 (셀이 다른 AMR 을 들여보낸다)"""
    t0, d0 = sim_now(), state["path"]
    msg = _String()
    msg.data = _json.dumps(dict(op=op, area=area, amr=args.amr))
    if op == "release":
        for _ in range(3):
            traffic_pub.publish(msg)
            rclpy.spin_once(nav, timeout_sec=0.05)
        state["grant"] = None
        return "RELEASED", 0.0, 0.0
    sent, waited_logged = -9.0, False
    while rclpy.ok():
        g = state.get("grant") or {}
        if g.get("granted") and g.get("holder") == args.amr:
            break
        if sim_now() - sent > 1.0:
            traffic_pub.publish(msg)
            sent = sim_now()
        if not waited_logged and g.get("holder") not in (None, args.amr):
            waited_logged = True
            say(f"교차점: {g.get('holder')} 가 지나가는 중 -> 기다림")
        cmd_pub.publish(Twist())
        rclpy.spin_once(nav, timeout_sec=0.05)
    return "GRANTED", sim_now() - t0, state["path"] - d0


def drive_straight(dist, speed):
    """Nav2 를 거치지 않고 그대로 앞으로 (오도메트리로 거리와 방향을 본다). 끝 1 m 는 줄이면서 선다"""
    start = true_pose()
    t0, d0 = sim_now(), state["path"]
    c, s = math.cos(math.radians(start[2])), math.sin(math.radians(start[2]))
    result = TaskResult.SUCCEEDED
    while True:
        rclpy.spin_once(nav, timeout_sec=0.02)
        if hold_while_estop():
            t0 = sim_now()
        tp = true_pose()
        along = (tp[0] - start[0]) * c + (tp[1] - start[1]) * s
        side = -(tp[0] - start[0]) * s + (tp[1] - start[1]) * c
        left = dist - along
        if left <= 0.01:
            break
        if sim_now() - t0 > dist / speed * 3 + 15:
            result = TaskResult.FAILED
            break
        cmd = Twist()
        cmd.linear.x = ramp_speed(along, left, speed, 0.05)                              # 일정 가감속
        cmd.angular.z = max(-0.3, min(0.3, -2.0 * side - 1.5 * math.radians(wrap(tp[2] - start[2]))))
        cmd_pub.publish(cmd)
    for _ in range(10):
        cmd_pub.publish(Twist())
        rclpy.spin_once(nav, timeout_sec=0.02)
    return result, sim_now() - t0, state["path"] - d0


def drive_line(target, speed, backward=False):
    """target (x, y, yaw도) 까지 yaw 방향 직선을 따라 곧게 (Nav2 를 거치지 않고 /cmd_vel. 오도메트리로 옆 어긋남과 방향을 맞춘다)
    앞으로: AMR 이 yaw 를 보고 앞으로 가서 target 에 선다. backward: yaw 를 본 채 뒤로 가서 선다"""
    t0, d0 = sim_now(), state["path"]
    c, s = math.cos(math.radians(target[2])), math.sin(math.radians(target[2]))
    start = true_pose()
    total = abs((start[0] - target[0]) * c + (start[1] - target[1]) * s)
    sign = -1.0 if backward else 1.0
    result = TaskResult.SUCCEEDED
    while True:
        rclpy.spin_once(nav, timeout_sec=0.02)
        if hold_while_estop():
            t0 = sim_now()
        tp = true_pose()
        along = (tp[0] - target[0]) * c + (tp[1] - target[1]) * s          # target 기준 yaw 방향 (앞으로 갈 때는 음수에서 0 으로)
        side = -(tp[0] - target[0]) * s + (tp[1] - target[1]) * c
        left = -along if not backward else along
        if left <= 0.003:
            break
        if sim_now() - t0 > total / speed * 3 + 20:
            result = TaskResult.FAILED
            break
        done = total - left
        v = ramp_speed(done, left, speed, 0.03)                              # 일정 가감속 (끝은 sqrt 로 줄이며 선다)
        head = math.radians(wrap(tp[2] - target[2]))
        cmd = Twist()
        cmd.linear.x = sign * v
        cmd.angular.z = max(-0.3, min(0.3, (-2.0 if not backward else 2.0) * side - 1.5 * head))
        cmd_pub.publish(cmd)
    for _ in range(10):
        cmd_pub.publish(Twist())
        rclpy.spin_once(nav, timeout_sec=0.02)
    return result, sim_now() - t0, state["path"] - d0


def _odom_speed():
    o = state["odom"]
    return math.hypot(o.twist.twist.linear.x, o.twist.twist.linear.y) if o is not None else 0.0


def _wait_still(limit=3.0):
    """차체가 설 때까지 (0.3 초 동안 0.003 m/s 아래). 멈춤 명령 뒤에도 조금 미끄러진다"""
    t0, still = sim_now(), None
    while sim_now() - t0 < limit:
        cmd_pub.publish(Twist())
        rclpy.spin_once(nav, timeout_sec=0.02)
        if _odom_speed() < 0.003:
            still = sim_now() if still is None else still
            if sim_now() - still > 0.3:
                return
        else:
            still = None


def settle(target, tol=0.003, rounds=3):
    """target (x, y, yaw도) 의 yaw 방향 어긋남을 맞춘다 (2026-12-03 밤: 2 m/s 로 달리다 서면 목표를 1 ~ 2 cm 지나친다).
    선 뒤에 재고 -> 0.03 ~ 0.08 m/s 로 앞 / 뒤로 -> 다시 선 뒤에 잰다. 세 번까지"""
    c, s_ = math.cos(math.radians(target[2])), math.sin(math.radians(target[2]))

    def err():
        tp = true_pose()
        return ((tp[0] - target[0]) * c + (tp[1] - target[1]) * s_, -(tp[0] - target[0]) * s_ + (tp[1] - target[1]) * c,
                math.radians(wrap(tp[2] - target[2])))
    for _ in range(rounds):
        _wait_still()
        along, side, head = err()
        if abs(along) <= tol:
            return
        sign = -1.0 if along > 0 else 1.0                                    # 지나쳤으면 (along > 0) 뒤로
        t0 = sim_now()
        while sim_now() - t0 < 5.0:
            rclpy.spin_once(nav, timeout_sec=0.02)
            along, side, head = err()
            if sign * along >= -tol * 0.5:                                    # 목표에 닿았다 (반 tol 앞에서 멈춘다: 미끄러짐)
                break
            cmd = Twist()
            cmd.linear.x = sign * max(0.03, min(0.08, 1.0 * abs(along)))
            cmd.angular.z = max(-0.2, min(0.2, (-2.0 if sign > 0 else 2.0) * side - 1.5 * head))
            cmd_pub.publish(cmd)
    _wait_still()


def spin_to(yaw_deg):
    """제자리에서 yaw_deg 까지 돈다 (/cmd_vel. 왼쪽으로 돌지 오른쪽으로 돌지는 가까운 쪽)"""
    t0, d0 = sim_now(), state["path"]
    result = TaskResult.SUCCEEDED
    settled = None
    spin_w = [0.0, sim_now()]                                             # 지금 각속도, 그 시각 (시뮬레이션 시간으로 각가속을 맞춘다)
    while True:
        rclpy.spin_once(nav, timeout_sec=0.02)
        if hold_while_estop():
            t0 = sim_now()
        err = wrap(yaw_deg - true_pose()[2])
        if abs(err) < 0.3:
            settled = sim_now() if settled is None else settled
            if sim_now() - settled > 0.5:
                break
        else:
            settled = None
        if sim_now() - t0 > 60.0:
            result = TaskResult.FAILED
            break
        want = math.radians(err) * 2.0
        want = math.copysign(min(SPIN_SPEED, max(0.05, abs(want)), math.sqrt(2 * SPIN_ACCEL * 0.8 * abs(math.radians(err))) + 0.05), want)
        now_t = sim_now()
        dw = SPIN_ACCEL * max(now_t - spin_w[1], 0.0)                     # 지난번부터 지난 시뮬레이션 시간만큼만 각속도를 바꾼다
        w = max(spin_w[0] - dw, min(spin_w[0] + dw, want))
        spin_w[0], spin_w[1] = w, now_t
        cmd = Twist()
        cmd.angular.z = w
        cmd_pub.publish(cmd)
    for _ in range(10):
        cmd_pub.publish(Twist())
        rclpy.spin_once(nav, timeout_sec=0.02)
    return result, sim_now() - t0, state["path"] - d0


def aisle_to(target, speed):
    """통로에서 target (x, y, yaw도) 까지: 제자리에서 target 쪽으로 돌고 -> 곧게 -> 제자리에서 yaw 로 (달리면서 돌지 않는다)"""
    t0, d0 = sim_now(), state["path"]
    here = true_pose()
    dx, dy = target[0] - here[0], target[1] - here[1]
    if math.hypot(dx, dy) > 0.05:
        bearing = math.degrees(math.atan2(dy, dx))
        for part in (lambda: spin_to(bearing), lambda: drive_line((target[0], target[1], bearing), speed)):
            result = part()[0]
            if result != TaskResult.SUCCEEDED:
                return result, sim_now() - t0, state["path"] - d0
    result = spin_to(target[2])[0]
    return result, sim_now() - t0, state["path"] - d0


def say(text):
    print(f"[trip] {text}", flush=True)


def run_task(name):
    """지금 보낸 Nav2 작업이 끝날 때까지. (결과, 걸린 시뮬레이션 초, 간 거리)"""
    t0, d0 = sim_now(), state["path"]
    while not nav.isTaskComplete():
        if state["estop"]:                                # 긴급 정지: 가던 것을 취소한다. 풀리면 부른 쪽이 그 단계를 다시 한다
            nav.cancelTask()
            hold_while_estop()
            state["estop_hit"] = True
            break
        if sim_now() - t0 > args.timeout:
            nav.cancelTask()
            say(f"{name}: 시간 초과 ({args.timeout:.0f} 초) -> 취소")
            break
    return nav.getResult(), sim_now() - t0, state["path"] - d0


def report(name, result, seconds, dist, goal=None):
    for _ in range(20):                                   # 멈춘 뒤의 위치
        rclpy.spin_once(nav, timeout_sec=0.1)
    tp, n = true_pose(), nav_pose()
    text = f"{name}: {result.name if hasattr(result, 'name') else result}, {seconds:.1f} 초, {dist:.2f} m"
    text += f" | 진짜 위치 ({tp[0]:.3f}, {tp[1]:.3f}, {tp[2]:.1f} deg)"
    if goal:
        text += f" 목표에서 x {tp[0] - goal[0]:+.3f} y {tp[1] - goal[1]:+.3f} m, yaw {wrap(tp[2] - goal[2]):+.1f} deg"
    if n:
        text += f" | Nav2 가 아는 위치의 오차 x {n[0] - tp[0]:+.3f} y {n[1] - tp[1]:+.3f} m, yaw {wrap(n[2] - tp[2]):+.1f} deg"
    say(text)
    return result == TaskResult.SUCCEEDED


def pose_msg(x, y, yaw_deg):
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x, pose.pose.position.y = float(x), float(y)
    pose.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2.0)
    pose.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2.0)
    return pose


if not DIRECT:
    say("Nav2 가 준비될 때까지 기다립니다")
    # waitUntilNav2Active 는 처음 위치를 한 번 보낸다. 안 정해 주면 (0, 0) 을 보내 AMCL 이 엉뚱한 곳에서 시작한다
    nav.setInitialPose(pose_msg(X0, Y0, YAW0))
    nav.waitUntilNav2Active()
else:
    say(f"{args.amr}: Nav2 없이 오도메트리 ({NS}/chassis/odom) 로 직선 주행. 셀 토픽 /{TOPIC}/...")
wall0 = time.time()
while state["odom"] is None or (not DIRECT and not NS and nav_pose() is None):
    rclpy.spin_once(nav, timeout_sec=0.2)
    if time.time() - wall0 > 60:
        say(f"60 초 동안 {NS}/chassis/odom" + ("" if DIRECT or NS else " 또는 tf map -> base_link") + " 가 안 옵니다")
        sys.exit(2)
# Nav2 를 켤 때 AMR 가까이에 장애물 자국이 남아 첫 출발이 "Collision Ahead" 로 거절된 적이 있다 -> 한 번 지우고 시작한다
#   (진짜 장애물은 다음 라이다 스캔에서 바로 다시 잡힌다)
nav.clearAllCostmaps()
t_clear = sim_now()
while sim_now() - t_clear < 1.0:
    rclpy.spin_once(nav, timeout_sec=0.1)
report("시작", "READY", 0.0, 0.0, (X0, Y0, YAW0))

def run_steps(steps, on_step=None):
    """단계를 차례로 한다. 하나라도 실패하면 거기서 멈추고 False"""
    ok_all = True
    for i, step in enumerate(steps):
        kind, _, value = step.partition(":")
        if kind == "go" and value in STOPS:                   # go:repair 처럼 이름으로
            nums = list(STOPS[value])
        else:
            nums = [float(v) for v in value.split(",") if v] if kind not in ("dock", "undock", "clear", "tour", "hold", "enter", "leave", "acq", "rel") else []
        state["step"] = i
        hold_while_estop()
        state["estop_hit"] = False
        if kind == "go":
            while True:
                nav.goToPose(pose_msg(*nums))
                ok = report(step, *run_task(step), goal=tuple(nums))
                if not state["estop_hit"]:
                    break
                state["estop_hit"] = False
        elif kind == "nav":                                   # 6 차: Nav2 (RPP) 로 그 자리까지. --direct 면 제자리 회전 + 직선 + 제자리 회전
            target = tuple(nums[:3])
            if DIRECT:
                ok = report(step, *aisle_to(target, AISLE_SPEED), goal=target)
            else:
                # Nav2 가 "Collision Ahead" (빈 바닥에 남은 라이다 자국, 다른 AMR) 로 그만두면 장애물 지도를 지우고 두 번까지 다시
                attempt = 0
                while True:
                    nav.goToPose(pose_msg(*target))
                    ok = report(step if attempt == 0 else f"{step} (다시 {attempt})", *run_task(step), goal=target)
                    if ok:
                        break
                    if state["estop_hit"]:
                        state["estop_hit"] = False
                        continue
                    attempt += 1
                    if attempt > 2:
                        break
                    nav.clearAllCostmaps()
                    t_wait = sim_now()
                    while sim_now() - t_wait < 2.0:
                        rclpy.spin_once(nav, timeout_sec=0.1)
        elif kind in ("back", "fwd"):
            speed = nums[1] if len(nums) > 1 else 0.15
            allow = int(nums[0] / speed * 2 + 10)
            before = true_pose()
            sign = -1.0 if kind == "back" else 1.0
            rad = math.radians(before[2])
            goal = (before[0] + sign * nums[0] * math.cos(rad), before[1] + sign * nums[0] * math.sin(rad), before[2])
            # 가다가 "Collision Ahead" 로 멈추면 (빈 바닥에 라이다 자국이 남을 때가 있다. 2026-12-01 조립 완료 구역에서 한 번) 장애물 지도를 지우고
            #   남은 거리만큼 다시 간다. 두 번까지. 진짜 장애물이면 다음 스캔에서 다시 잡혀 또 멈춘다
            attempt = 0
            while attempt < 3:
                now_pose = true_pose()
                left = nums[0] - sign * ((now_pose[0] - before[0]) * math.cos(rad) + (now_pose[1] - before[1]) * math.sin(rad))
                if left < 0.03:
                    ok = True
                    break
                (nav.backup if kind == "back" else nav.driveOnHeading)(left, speed, int(left / speed * 2 + 10))
                ok = report(step if attempt == 0 else f"{step} (다시 {attempt}: 남은 {left:.2f} m)", *run_task(step), goal=goal)
                if ok:
                    break
                if state["estop_hit"]:                    # 긴급 정지로 멈춘 것은 횟수에 넣지 않는다
                    state["estop_hit"] = False
                    continue
                attempt += 1
                nav.clearAllCostmaps()
                t_wait = sim_now()
                while sim_now() - t_wait < 1.0:
                    rclpy.spin_once(nav, timeout_sec=0.1)
        elif kind == "out":                                   # 라인 자리에서 나올 때: 장애물 검사 없이 그대로 앞으로
            before = true_pose()
            rad = math.radians(before[2])
            goal = (before[0] + nums[0] * math.cos(rad), before[1] + nums[0] * math.sin(rad), before[2])
            ok = report(step, *drive_straight(nums[0], nums[1] if len(nums) > 1 else 0.3), goal=goal)
            nav.clearAllCostmaps()                            # 자리 옆 설비가 남긴 자국을 지우고 다음 단계로
        elif kind == "dock" and DIRECT:                       # Nav2 없이: 지금 줄에서 라인 자리까지 후진 직선 (라인 자리 정면, 같은 방향으로 서 있을 때)
            r = drive_line(HOME, BACK_SPEED, backward=True)
            settle(HOME)
            ok = report(step, *r, goal=HOME)
        elif kind in ("acq", "rel"):                          # 교차점: 셀의 허락을 받고 들어가고, 지나면 알린다
            r, sec, dist = traffic("acquire" if kind == "acq" else "release", value or "crossing")
            if kind == "acq" and sec > 0.5:
                say(f"{step}: {sec:.1f} 초 기다려 들어감")
            ok = True
        elif kind == "dock":                                  # Nav2 도킹: 대기 자리까지 간 뒤 (here 면 바로) 후진으로 자리에 들어간다
            dock_id, _, how = value.partition(",")
            while True:
                nav.dockRobotByID(dock_id, nav_to_dock=(how != "here"))
                ok = report(step, *run_task(step), goal=DOCK_GOALS.get(dock_id))
                if not state["estop_hit"]:
                    break
                state["estop_hit"] = False
        elif kind == "undock":                                # 자리에서 곧장 앞으로 나온다 (대기 자리까지)
            nav.undockRobot(value or "tray_dock")
            ok = report(step, *run_task(step))
        elif kind in ("line", "lineb"):                       # 라인 자리로 곧게 들어가거나 (line) 나온다 (lineb). 장애물 검사 없음
            target = tuple(nums[:3])
            r = drive_line(target, nums[3] if len(nums) > 3 else LINE_SPEED, backward=(kind == "lineb"))
            home = math.hypot(target[0] - HOME[0], target[1] - HOME[1]) < 0.05
            settle(target, tol=0.003 if home else 0.02, rounds=3 if home else 1)   # 7 차: 도킹 자리만 3 mm. 교차점 앞 / 지난 자리는 2 cm 한 번 (앞뒤로 고쳐 서는 시간 줄임)
            ok = report(step, *r, goal=target)
            nav.clearAllCostmaps()
        elif kind in ("enter", "leave"):                      # 구역 안 5 m: 직선 주행 (enter = 앞으로 정차 자리까지, leave = 후진으로 통로까지)
            zx, zy, zyaw = STOPS[value]
            target = (zx, zy, zyaw) if kind == "enter" else (float(cfg.AMR_SPINE_X), zy, zyaw)
            r = drive_line(target, LINE_SPEED if kind == "enter" else BACK_SPEED, backward=(kind == "leave"))
            settle(target, tol=0.01, rounds=2)                               # 7 차: 구역 정차 자리 3 mm -> 1 cm (갠트리는 트레이의 실제 자리를 재서 집는다)
            ok = report(step, *r, goal=target)
            nav.clearAllCostmaps()
        elif kind == "aisle":                                 # 통로: 제자리 회전 -> 직선 -> 제자리 회전 (장애물 검사 없음)
            target = tuple(nums[:3])
            ok = report(step, *aisle_to(target, nums[3] if len(nums) > 3 else AISLE_SPEED), goal=target)
            nav.clearAllCostmaps()
        elif kind == "spin":                                  # 제자리 회전 (통로에서)
            here = true_pose()
            ok = report(step, *spin_to(nums[0]), goal=(here[0], here[1], nums[0]))
            nav.clearAllCostmaps()
        elif kind == "hold":                                  # 셀이 구역 하역을 끝낼 때까지 (--serve). 없으면 2 초
            t0 = sim_now()
            if state.get("zone_wait") is None:
                while sim_now() - t0 < ZONE_WAIT:
                    rclpy.spin_once(nav, timeout_sec=0.1)
                ok = True
            else:
                ok = False
                while sim_now() - t0 < args.zone_timeout:
                    rclpy.spin_once(nav, timeout_sec=0.1)
                    msg = state["zone_wait"](value)
                    if msg is not None:
                        ok = True
                        break
                if not ok:
                    say(f"{step}: {args.zone_timeout:.0f} 초 동안 셀이 하역을 끝냈다고 알리지 않음 -> 그대로 다음으로")
                    ok = True                                 # 하역이 늦어도 AMR 은 돌아온다 (셀 쪽 기록에 남는다)
            report(step, "HELD", sim_now() - t0, 0.0)
        elif kind == "clear":                                 # 장애물 지도를 지운다 (남은 자국 때문에 막힐 때)
            nav.clearAllCostmaps()
            ok = True
        elif kind == "wait":
            t0 = sim_now()
            while sim_now() - t0 < nums[0]:
                rclpy.spin_once(nav, timeout_sec=0.1)
            report(step, "WAITED", nums[0], 0.0)
            ok = True
        else:
            say(f"모르는 단계: {step}")
            ok = False
        ok_all = ok_all and ok
        if on_step:
            on_step(step, ok)
        if not ok:
            say("실패한 단계에서 멈춥니다")
            break
    return ok_all


if args.serve:
    # 셀(Isaac 의 smt_amr.AmrStation)이 반출을 요청하면 순회를 한 바퀴 돈다. Ctrl+C 로 끝낸다
    import json

    from std_msgs.msg import String

    requests = []
    done_trips = set()                                    # 이미 받은 순회 번호
    zone_done = []                                        # 셀이 알린 구역 하역 끝 [(trip, zone)]
    status_pub = nav.create_publisher(String, f"/{TOPIC}/tour_status", 10)
    nav.create_subscription(String, f"/{TOPIC}/tour_request", lambda m: requests.append(m.data), 10)

    def on_zone_status(m):
        try:
            d = json.loads(m.data)
            if d.get("state") == "done":
                zone_done.append((int(d.get("trip", -1)), str(d.get("zone"))))
        except (ValueError, TypeError):
            pass

    nav.create_subscription(String, f"/{TOPIC}/zone_status", on_zone_status, 10)
    current = {"trip": None}
    state["zone_wait"] = lambda zone: next((z for z in zone_done if z == (current["trip"], zone)), None)

    def tell(**data):
        msg = String()
        msg.data = json.dumps(data)
        status_pub.publish(msg)

    say(f"순회 요청을 기다립니다 (/{TOPIC}/tour_request)")
    ok_all = True
    last_ready = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(nav, timeout_sec=0.2)
            if not requests:
                if time.time() - last_ready > 2.0:            # 셀에 "준비됨" 을 알린다 (run_scene_v4.py --wait-amr 이 이것을 기다렸다가 패널을 넣는다)
                    last_ready = time.time()
                    tell(state="ready")
                continue
            try:
                req = json.loads(requests.pop(0))
                trip, kind = int(req["trip"]), req.get("kind", "tour")
                zones = [z for z in req.get("zones", []) if z in STOPS and z != "line1"]
                if kind != "tour":
                    raise ValueError(kind)
            except (ValueError, KeyError, TypeError):
                say("알 수 없는 요청을 버립니다")
                continue
            requests.clear()
            if trip in done_trips:                                 # 셀이 같은 요청을 다시 보낸 것 (순회 노드가 늦게 켜질 때를 위해 2 초마다 보낸다)
                continue
            done_trips.add(trip)
            say(f"순회 {trip} 요청: {zones}")
            steps_now = tour_steps(zones, hold=True)
            current["trip"] = trip
            zone_done.clear()
            tell(trip=trip, kind=kind, state="accepted", zones=zones)
            nav.clearAllCostmaps()
            done = run_steps(steps_now, on_step=lambda step, ok: tell(trip=trip, kind=kind, state="step", step=step, ok=bool(ok)))
            tell(trip=trip, kind=kind, state="done" if done else "failed")
            say(f"순회 {trip} {'끝' if done else '실패'}. 다음 요청을 기다립니다")
            ok_all = ok_all and done
    except KeyboardInterrupt:
        pass
else:
    ok_all = run_steps(args.steps)

tp = true_pose()
say(f"끝: {'모두 성공' if ok_all else '실패 있음'}. 마지막 진짜 위치 ({tp[0]:.3f}, {tp[1]:.3f}, {tp[2]:.1f} deg), "
    f"시작 자리에서 x {tp[0] - X0:+.3f} y {tp[1] - Y0:+.3f} m, yaw {wrap(tp[2] - YAW0):+.1f} deg")
if csv:
    csv.close()
nav.destroy_node()
rclpy.shutdown()
sys.exit(0 if ok_all else 1)
