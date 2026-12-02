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
           clear             장애물 지도를 지운다 (시작할 때 한 번은 저절로 한다)
    --serve      단계를 주지 않고 기다린다: 셀(Isaac, smt_amr.py)이 /amr/tour_request 로 반출을 요청하면 그 구역들을 순회하고
                 /amr/tour_status 로 진행을 알린다. 시나리오 14 (AMR 반출) 를 셀과 연결할 때 쓴다
    --csv 파일   1 초마다 진짜 위치와 Nav2 가 아는 위치를 남긴다
    --base       예전 공장 (run_scene.py, run_nav2.sh --base). 기본은 v4 공장

v4 (SMT 셀, 15 x 10 m) 의 순회:  python3 nav/amr_trip_test.py tour          (= tour:scrap,shipping,repair)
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
parser.add_argument("--timeout", type=float, default=300.0, help="한 단계에 주는 시간 (시뮬레이션 초)")
args = parser.parse_args()
if not args.steps and not args.serve:
    parser.error("단계를 주거나 --serve 를 붙인다")
# 배치 값 (라인 1 자리, 구역 정차 자리)은 Isaac 쪽과 같은 파일에서 읽는다
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
cfg = importlib.import_module("cell_config" if args.base else "cell_config_v4")
STOPS = {name: tuple(float(v) for v in pose) for name, pose in cfg.AMR_STOPS.items()}
X0, Y0, YAW0 = (float(v) for v in args.start.split(",")) if args.start else STOPS["line1"]
DOCK_GOALS = {"line1": STOPS["line1"]}           # 도킹이 끝났을 때 AMR 이 있어야 할 자리 (오차 계산용)
BACK_SPEED, OUT_SPEED, ZONE_WAIT = 0.35, 0.5, 2.0


def tour_steps(zones):
    """순회를 단계로 푼다. 라인 자리와 같은 y 의 구역은 마지막에 (거기서 후진만으로 라인 자리까지 돌아온다)"""
    dock, spine_x = STOPS["line1"], float(cfg.AMR_SPINE_X)
    zones = sorted(zones, key=lambda z: (abs(STOPS[z][1] - dock[1]) < 0.01, -STOPS[z][1]))
    steps = [f"out:{spine_x - dock[0]:.3f},{OUT_SPEED}"]
    for zone in zones:
        steps += [f"go:{zone}", f"wait:{ZONE_WAIT}", f"back:{STOPS[zone][0] - spine_x:.3f},{BACK_SPEED}"]
    if not zones or abs(STOPS[zones[-1]][1] - dock[1]) >= 0.01:      # 통로의 라인 자리 정면으로 와서 동쪽을 본다
        steps.append(f"go:{spine_x},{dock[1]},{dock[2]}")
    return steps + ["dock:line1,here"]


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
nav = BasicNavigator("amr_trip_test")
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
    """Nav2 가 알고 있는 위치 (AMCL)"""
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


nav.create_subscription(Odometry, "/chassis/odom", on_odom, 10)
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
cmd_pub = nav.create_publisher(Twist, "/cmd_vel", 10)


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
        cmd.linear.x = max(0.05, min(speed, 0.6 * left + 0.05, 0.25 + 0.5 * along))      # 천천히 출발, 천천히 정지
        cmd.angular.z = max(-0.3, min(0.3, -2.0 * side - 1.5 * math.radians(wrap(tp[2] - start[2]))))
        cmd_pub.publish(cmd)
    for _ in range(10):
        cmd_pub.publish(Twist())
        rclpy.spin_once(nav, timeout_sec=0.02)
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


say("Nav2 가 준비될 때까지 기다립니다")
# waitUntilNav2Active 는 처음 위치를 한 번 보낸다. 안 정해 주면 (0, 0) 을 보내 AMCL 이 엉뚱한 곳에서 시작한다
nav.setInitialPose(pose_msg(X0, Y0, YAW0))
nav.waitUntilNav2Active()
wall0 = time.time()
while state["odom"] is None or nav_pose() is None:
    rclpy.spin_once(nav, timeout_sec=0.2)
    if time.time() - wall0 > 60:
        say("60 초 동안 /chassis/odom 또는 tf map -> base_link 가 안 옵니다")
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
            nums = [float(v) for v in value.split(",") if v] if kind not in ("dock", "undock", "clear", "tour") else []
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
    status_pub = nav.create_publisher(String, "/amr/tour_status", 10)
    nav.create_subscription(String, "/amr/tour_request", lambda m: requests.append(m.data), 10)

    def tell(**data):
        msg = String()
        msg.data = json.dumps(data)
        status_pub.publish(msg)

    say("순회 요청을 기다립니다 (/amr/tour_request)")
    ok_all = True
    try:
        while rclpy.ok():
            rclpy.spin_once(nav, timeout_sec=0.2)
            if not requests:
                continue
            try:
                req = json.loads(requests.pop(0))
                trip, zones = int(req["trip"]), [z for z in req["zones"] if z in STOPS and z != "line1"]
            except (ValueError, KeyError, TypeError):
                say("알 수 없는 요청을 버립니다")
                continue
            requests.clear()
            say(f"순회 {trip} 요청: {zones}")
            tell(trip=trip, state="accepted", zones=zones)
            nav.clearAllCostmaps()
            done = run_steps(tour_steps(zones), on_step=lambda step, ok: tell(trip=trip, state="step", step=step, ok=bool(ok)))
            tell(trip=trip, state="done" if done else "failed")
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
