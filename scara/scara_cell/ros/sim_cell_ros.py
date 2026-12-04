"""[Isaac Sim] SCARA 셀 시뮬레이터 = 실제 장비 자리 (카메라 드라이버 + 컨베이어 + 로봇 컨트롤러 + 흡착기)

실제 장비라면 realsense-ros, 컨베이어 엔코더, Epson 컨트롤러가 내는 것을 ROS 2 로 낸다. 비전과 로봇 판단은 하지 않는다.

내는 것 (sim -> ROS)
    /clock                           rosgraph_msgs/Clock          시뮬레이션 시각 (노드는 use_sim_time)
    /camera/color/image_raw          sensor_msgs/Image (rgb8)     D455 컬러, CAM_PERIOD 마다
    /camera/color/camera_info        sensor_msgs/CameraInfo
    /tf_static                       world -> camera_link -> camera_color_optical_frame (카메라 장착 보정값)
    /tf                              world -> scara_tcp (보기용)
    /conveyor/joint_states           sensor_msgs/JointState       name [conveyor], position = 엔코더 (m), velocity (m/s)
    /conveyor/latch                  sensor_msgs/JointState       촬영 순간의 엔코더 값 (stamp = 영상 stamp). Epson 트리거 I/O 의 엔코더 래치
    /scara/joint_states              sensor_msgs/JointState       joint1..4
    /scara/gripper/state             std_msgs/Bool                흡착 중인가
    /container/state                 std_msgs/Int32MultiArray     [준비됨 0/1, 찬 칸 비트마스크, 교체 횟수]
    /sim/events                      std_msgs/String (JSON)       평가용 (놓음, 놓침, 흡착, 놓은 오차 ...)
받는 것 (ROS -> sim)
    /scara/joint_trajectory          trajectory_msgs/JointTrajectory   header.stamp = 시작 시각. 컨트롤러가 그 시각부터 따라간다
    /scara/gripper/command           std_msgs/Bool                흡착 켜기 / 끄기
    /scara/pick_target               geometry_msgs/PoseStamped    (평가용) 로봇이 집으려는 보드 자세 -> 실제와 비교

실행: ros/run_sim.sh  (환경 변수를 맞춰서 이 파일을 Isaac 파이썬으로 돌린다)
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.stdout.reconfigure(line_buffering=True)

ap = argparse.ArgumentParser()
ap.add_argument("--headless", action="store_true")
ap.add_argument("--duration", type=float, default=0.0, help="이 시뮬레이션 시간(s) 뒤 종료 (0 = 계속)")
ap.add_argument("--belt-speed", type=float, default=None)
ap.add_argument("--interval", type=float, nargs=2, default=None)
ap.add_argument("--seed", type=int, default=None)
ap.add_argument("--rtf", type=float, default=1.0, help="실시간 배율 (1 = 실제 시간과 같은 속도. ROS 노드와 맞추려면 1 권장)")
ap.add_argument("--report", type=str, default="")
ap.add_argument("--gripper", choices=["vacuum", "virtual"], default=None, help="흡착 방식 (기본 cell_config.GRIPPER_MODE)")
ap.add_argument("--vacuum-kpa", type=float, default=None)
ap.add_argument("--robot-speed", type=float, default=1.0, help="물리 쪽 관절 속도 상한 배율 (피커의 -p speed:= 와 같이 올린다)")
ap.add_argument("--force-render", action="store_true", help="(시험용) 헤드리스에서도 화면 모드처럼 world.step(render=True) 로 돌린다")
ap.add_argument("--snapshot", type=str, default="", help="장면 사진 폴더 (snapshot-every 초마다 + 컨테이너가 찼을 때 + 끝)")
ap.add_argument("--snapshot-every", type=float, default=15.0)
args, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": args.headless})

from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension("isaacsim.ros2.bridge")
enable_extension("isaacsim.robot.surface_gripper")
app.update()

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
import rclpy  # noqa: E402
from builtin_interfaces.msg import Time as TimeMsg  # noqa: E402
from geometry_msgs.msg import PoseStamped, TransformStamped  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim, SingleXFormPrim  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from pxr import UsdGeom  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rosgraph_msgs.msg import Clock as ClockMsg  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, JointState  # noqa: E402
from std_msgs.msg import Bool, Int32MultiArray, String  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402
from trajectory_msgs.msg import JointTrajectory  # noqa: E402

import cell_config as C  # noqa: E402
import cell_scene  # noqa: E402
import scara_kin as K  # noqa: E402

DT = C.PHYSICS_DT
if args.belt_speed:
    C.BELT_SPEED = args.belt_speed
if args.interval:
    C.SPAWN_INTERVAL = tuple(args.interval)
if args.vacuum_kpa:
    C.VACUUM_KPA = args.vacuum_kpa
if args.robot_speed != 1.0:
    C.PHYSX_VMAX_MARGIN *= args.robot_speed
rng = np.random.default_rng(args.seed)
PCB_Z = C.BELT_TOP_Z + C.PCB_BOTTOM_BELOW_ORIGIN


class Clock:
    t = 0.0


def stamp(t):
    """초 -> ROS 시각. 나노초 정수로 바꾼 뒤 나눈다 (19.9999999999 를 반올림하면 나노초가 10^9 가 되어
    초가 1 줄어든 채로 찍히던 버그를 고침, 2026-12-03)"""
    ns = int(round(t * 1e9))
    m = TimeMsg()
    m.sec, m.nanosec = ns // 1000000000, ns % 1000000000
    return m


def to_sec(m):
    return m.sec + m.nanosec * 1e-9


def yaw_of(quat):
    w, x, y, z = [float(v) for v in quat]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def quat_z(yaw):
    return np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])


def pose4(rigid):
    p, q = rigid.get_world_pose()
    return np.array([p[0], p[1], p[2], yaw_of(q)])


def mat_to_quat_xyzw(R):
    R = np.asarray(R, float)
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


_parked = [0]


def park(stage, pcb):
    """실행 중에 강체 prim 을 지우면 물리 뷰가 깨진다. 대신 화면 밖 바닥으로 옮기고 숨긴다"""
    r = pcb.get("rigid")
    if r is not None:
        k = _parked[0]
        _parked[0] += 1
        r.set_world_pose(position=np.array([3.0 + 0.06 * (k % 30), 3.0 + 0.08 * (k // 30), C.FLOOR_Z + 0.01]),
                         orientation=np.array([1.0, 0, 0, 0]))
        r.set_linear_velocity(np.zeros(3))
        r.set_angular_velocity(np.zeros(3))
    UsdGeom.Imageable(stage.GetPrimAtPath(pcb["path"])).MakeInvisible()
    pcb["rigid"] = None


class Events:
    def __init__(self, pub):
        self.pub, self.log = pub, []

    def __call__(self, kind, **kw):
        e = dict(t=round(Clock.t, 3), event=kind, **kw)
        self.log.append(e)
        self.pub.publish(String(data=json.dumps(e, ensure_ascii=False)))
        if kind in ("placed", "missed", "grip", "seal_fail", "partial", "place_off", "exchange_done", "release"):
            print(f"[sim] {json.dumps(e, ensure_ascii=False)}")


# ============================================================
# 컨베이어 (표면 속도 벨트) + PCB 투입 + 엔코더
# ============================================================
class Feeder:
    def __init__(self, stage, ev):
        self.stage, self.ev, self.n = stage, ev, 0
        self.pcbs, self.next_spawn, self.encoder, self.missed = [], 0.2, 0.0, 0

    def on_belt(self):
        return [p for p in self.pcbs if p["state"] == "belt" and p["rigid"] is not None]

    def step(self):
        if Clock.t >= self.next_spawn:
            last = self.pcbs[-1] if self.pcbs else None
            if last is None or last["rigid"] is None or last["state"] != "belt" or \
                    last["rigid"].get_world_pose()[0][0] - C.SPAWN_X >= C.SPAWN_MIN_GAP:
                self.spawn()
                self.next_spawn = Clock.t + rng.uniform(*C.SPAWN_INTERVAL)
        end_x = C.BELT_X[1] - C.BELT_END_MARGIN
        for p in self.pcbs:
            if p["state"] != "belt":
                continue
            if p["rigid"] is None:
                p["rigid"] = SingleRigidPrim(p["path"], name=p["path"].split("/")[-1])
                p["rigid"].initialize()
                continue
            if p["rigid"].get_world_pose()[0][0] > end_x:
                p["state"] = "missed"
                self.missed += 1
                park(self.stage, p)
                self.ev("missed", pcb=p["id"])

    def spawn(self):
        yaw = math.radians(rng.choice(C.SPAWN_YAW_BASES_DEG) + rng.uniform(-C.SPAWN_YAW_JITTER_DEG, C.SPAWN_YAW_JITTER_DEG))
        y0 = (C.BELT_Y[0] + C.BELT_Y[1]) / 2
        pos = (C.SPAWN_X, y0 + rng.uniform(-C.SPAWN_JITTER_Y, C.SPAWN_JITTER_Y), PCB_Z + 0.0015)
        path = f"/World/PCBs/pcb_{self.n:04d}"
        cell_scene.add_pcb(self.stage, path, pos, yaw)
        self.pcbs.append(dict(id=self.n, path=path, rigid=None, state="belt", t_spawn=Clock.t, spawn_yaw=math.degrees(yaw)))
        self.n += 1


# ============================================================
# 트레이 컨테이너: 놓인 보드로 찬 칸을 판단, 6 칸이 차면 교체
# ============================================================
class Container:
    def __init__(self, stage, slots, ev):
        self.stage, self.slots, self.ev = stage, slots, ev
        self.usd = SingleXFormPrim("/World/Container", name="container_usd")
        self.rigid = SingleRigidPrim("/World/Container", name="container")
        self.rigid.initialize()
        self.offset, self.filled, self.ready, self.exchanges, self.mover = 0.0, {}, True, 0, None

    def target(self, i):
        tx, ty, floor_top, yaw = self.slots[i]
        return np.array([tx + self.offset, ty, floor_top + C.PCB_BOTTOM_BELOW_ORIGIN, yaw])

    def nearest_slot(self, xy):
        d = [(math.hypot(self.target(i)[0] - xy[0], self.target(i)[1] - xy[1]), i) for i in range(len(self.slots))]
        return min(d)

    def mask(self):
        return sum(1 << i for i in self.filled)

    def _place(self, offset):
        delta = offset - self.offset
        self.offset = offset
        pos = np.array([offset, 0.0, 0.0])
        self.rigid.set_world_pose(position=pos, orientation=np.array([1.0, 0, 0, 0]))
        self.usd.set_world_pose(position=pos, orientation=np.array([1.0, 0, 0, 0]))
        for p in self.filled.values():
            if p["rigid"] is None:
                continue
            q, o = p["rigid"].get_world_pose()
            p["rigid"].set_world_pose(position=np.array([q[0] + delta, q[1], q[2]]), orientation=o)
            p["rigid"].set_linear_velocity(np.zeros(3))
            p["rigid"].set_angular_velocity(np.zeros(3))

    def exchange(self, delay):
        self.ready = False
        for _ in range(int(delay / DT)):
            yield
        while abs(self.offset - C.EXCHANGE_DX) > 1e-6:
            self._place(self.offset + math.copysign(min(abs(C.EXCHANGE_DX - self.offset), C.EXCHANGE_SPEED * DT), C.EXCHANGE_DX - self.offset))
            yield
        for p in self.filled.values():
            park(self.stage, p)
        self.filled.clear()
        yield
        while abs(self.offset) > 1e-6:
            self._place(self.offset + math.copysign(min(abs(self.offset), C.EXCHANGE_SPEED * DT), -self.offset))
            yield
        self.exchanges += 1
        self.ready = True
        self.ev("exchange_done", count=self.exchanges)


# ============================================================
# 로봇 컨트롤러 (궤적 따라가기) + 흡착기 (임시: 가상 흡착)
# ============================================================
class Robot:
    def __init__(self, world):
        self.art = world.scene.add(SingleArticulation("/World/scara", name="scara"))
        self.buf = K.TrajBuffer()
        self.idx, self.hold = None, None

    def setup(self, q0):
        self.idx = np.array([self.art.get_dof_index(n) for n in K.NAMES])
        self.art.set_joint_positions(np.asarray(q0, float), joint_indices=self.idx)
        self.art.set_joint_velocities(np.zeros(4), joint_indices=self.idx)
        self.hold = np.asarray(q0, float)

    def q_meas(self):
        return np.array(self.art.get_joint_positions())[self.idx]

    def qd_meas(self):
        return np.array(self.art.get_joint_velocities())[self.idx]

    def tcp(self):
        return K.fk(self.q_meas())

    def step(self):
        s = self.buf.sample(Clock.t + DT)
        q, qd = (self.hold, np.zeros(4)) if s is None else s
        self.hold = q
        self.art.apply_action(ArticulationAction(joint_positions=q, joint_velocities=qd, joint_indices=self.idx))


class Suction:
    """흡착기. mode=vacuum: 그리퍼 세션의 VacuumGripper (컵 A/B Surface Gripper, 물리로 붙고 물리로 들고 간다)
              mode=virtual: 예전 가상 흡착 (TCP 가 GRIP_TOL 안이면 보드를 TCP 에 고정) — 비교용
    공통: 흡착 순간 밀봉 검사 (컵 중심이 칩 안), 컵 A 입술 - RP2040 윗면 높이, 비전 대 실제 오차를 기록한다"""

    def __init__(self, robot, feeder, ev, mode, robot_path="/World/scara"):
        self.robot, self.feeder, self.ev, self.mode = robot, feeder, ev, mode
        self.cmd, self.held, self.rel, self.t_on = False, None, None, None
        self.pick_target = None            # (시각, 보드 자세) 로봇이 집으려던 자리 (평가용)
        self.vac, self.cups, self.partial = None, {}, None
        self.container = None                # 놓기 직전 기록에 쓴다 (main 에서 넣는다)
        if mode == "vacuum":
            sys.path.insert(0, str(C.GRIPPER_TOOLS))
            from vacuum_gripper import VacuumGripper
            self.vac = VacuumGripper(robot_path)
            self.vac.set_vacuum(C.VACUUM_KPA)
            self.vac.off()

    def command(self, on):
        if on and not self.cmd:
            self.t_on = Clock.t
        if not on and self.cmd and self.held is not None:
            self._release_log()
        self.cmd = bool(on)
        if self.vac is not None:
            self.vac.on() if on else self.vac.off()

    def _board_in_tcp(self, p):
        tcp, b = self.robot.tcp(), pose4(p["rigid"])
        c, s = math.cos(tcp[3]), math.sin(tcp[3])
        d = b[:2] - tcp[:2]
        return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], b[2] - tcp[2], K.wrap(b[3] - tcp[3])])

    def _track_hold(self):
        """들고 있는 동안 보드-TCP 상대 자세 변화의 최대 (그리퍼에서 밀리거나 떨어지는지)"""
        p = self.held
        if p is None or self.rel is None or p.get("rigid") is None:
            return
        d = self._board_in_tcp(p) - self.rel
        p["drift_xy"] = max(p.get("drift_xy", 0.0), float(np.hypot(d[0], d[1])) * 1000)
        p["drift_z"] = max(p.get("drift_z", 0.0), abs(float(d[2])) * 1000)
        p["drift_deg"] = max(p.get("drift_deg", 0.0), abs(math.degrees(d[3])))

    def _release_log(self):
        """진공을 끄기 직전: 가장 가까운 칸 대비 보드 위치 오차, 보드 아랫면 - 놓는 면 간격, TCP 속도, 관절 오차"""
        p = self.held
        b = pose4(p["rigid"])
        q, qd = self.robot.q_meas(), self.robot.qd_meas()
        J = (K.fk(q + qd * 1e-3) - K.fk(q)) / 1e-3
        info = dict(pcb=p["id"], tcp_speed_mmps=round(float(np.hypot(J[0], J[1])) * 1000, 3),
                    joint_err=[round(float(v), 5) for v in (q - self.robot.hold)],
                    hold_drift_mm=round(p.get("drift_xy", 0.0), 4), hold_drift_z_mm=round(p.get("drift_z", 0.0), 4),
                    hold_drift_deg=round(p.get("drift_deg", 0.0), 4))
        if self.container is not None:
            d, i = self.container.nearest_slot(b[:2])
            g = self.container.target(i)
            info.update(slot=i, board_err_xy_mm=round(d * 1000, 3), board_err_yaw_deg=round(math.degrees(K.wrap(b[3] - g[3])), 3),
                        gap_mm=round((b[2] - g[2]) * 1000, 3))
        self.ev("release", **info)

    def _gripped(self, p, b, tcp, extra):
        c, s = math.cos(tcp[3]), math.sin(tcp[3])
        d = b[:2] - tcp[:2]
        self.rel = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], b[2] - tcp[2], K.wrap(b[3] - tcp[3])])
        self.held = p
        p["state"], p["t_grip"] = "held", Clock.t
        vis = None
        if self.pick_target is not None and abs(self.pick_target[0] - Clock.t) < 1.0:
            tg = self.pick_target[1].copy()
            tg[0] -= C.BELT_SPEED * (self.pick_target[0] - Clock.t)     # 목표 시각과 흡착 시각 차이만큼 벨트 이동 보정
            vis = dict(xy_mm=round(float(np.hypot(*(tg[:2] - b[:2]))) * 1000, 2), yaw_deg=round(math.degrees(K.wrap(tg[3] - b[3])), 2))
        want = K.tcp_for_board(b, K.ideal_rel())
        lip_gap = (tcp[2] - (b[2] + C.TCP_Z_ABOVE_BOARD)) * 1000        # 컵 A 입술 (TCP) - RP2040 윗면
        self.ev("grip", pcb=p["id"], mode=self.mode, grip_err_mm=round(float(np.hypot(*(tcp[:2] - want[:2]))) * 1000, 2),
                lip_gap_mm=round(float(lip_gap), 3), j3_sag_mm=round(float(self.robot.q_meas()[2] - self.robot.hold[2]) * 1000, 3),
                vision_vs_truth=vis, **extra)

    def step(self, on_release):
        tcp = self.robot.tcp()
        if self.vac is None:                                            # ---- 가상 흡착 ----
            if self.cmd and self.held is None:
                best = None
                for p in self.feeder.on_belt():
                    b = pose4(p["rigid"])
                    want = K.tcp_for_board(b, K.ideal_rel())
                    exy, ez = float(np.hypot(*(tcp[:2] - want[:2]))), abs(float(tcp[2] - want[2]))
                    yaw_ok = abs(K.wrap(tcp[3] - want[3])) < math.radians(5)
                    if exy <= C.GRIP_TOL_XY and ez <= C.GRIP_TOL_Z and yaw_ok and (best is None or exy < best[0]):
                        best = (exy, p, b)
                if best is not None:
                    _, p, b = best
                    seal_ok, seal = K.seal_check(tcp, b)
                    self._gripped(p, b, tcp, dict(seal_ok=seal_ok, seal=seal))   # 가상 흡착은 밀봉 검사를 기록만 한다
            if not self.cmd and self.held is not None:
                p, self.held = self.held, None
                p["state"] = "released"
                on_release(p)
            self._track_hold()
            if self.held is not None:
                b = K.board_from_tcp(tcp, self.rel)
                r = self.held["rigid"]
                r.set_world_pose(position=b[:3], orientation=quat_z(b[3]))
                r.set_linear_velocity(np.zeros(3))
                r.set_angular_velocity(np.zeros(3))
            return
        # ---- 실제 흡착 (Surface Gripper) ----
        self._track_hold()
        self.cups = self.vac.cup_status()
        if self.cmd and self.held is None:
            paths = set(sum(self.vac.gripped().values(), []))
            for p in self.feeder.on_belt():
                if p["path"] not in paths:
                    continue
                j = self.vac.judge(p["path"])
                b = pose4(p["rigid"])
                if j == "ok":
                    seal_ok, seal = K.seal_check(tcp, b)
                    if seal_ok:
                        self._gripped(p, b, tcp, dict(seal_ok=True, seal=seal, cups=dict(self.cups)))
                    else:                                               # 컵이 칩 밖에 걸침 -> 실제로는 샌다: 놓고 실패
                        self.ev("seal_fail", pcb=p["id"], seal=seal)
                        self.command(False)
                elif j == "partial" and self.partial is None:
                    self.partial = (p, Clock.t)
                break
        if not self.cmd and self.partial is not None and self.held is None:
            p, t0 = self.partial
            self.ev("partial", pcb=p["id"], cups=dict(self.cups), since=round(t0, 3))   # 한 컵만 붙음 = 부품 누락·위치 어긋남 의심
            self.partial = None
        if self.cmd and self.held is not None:
            self.partial = None
        if not self.cmd and self.held is not None and not self.vac.holding(self.held["path"]):
            p, self.held = self.held, None
            p["state"] = "released"
            on_release(p)


# ============================================================
# 실행
# ============================================================
def main():
    # 렌더링 주기 = 물리 주기: world.step(render=True) 는 렌더링 주기만큼 물리를 진행한다 (1/60 이면 한 번에 2 스텝).
    # 화면 모드에서 벨트가 엔코더보다 2 배 빨리 움직여 하나도 못 집던 버그를 고침 (2026-12-03, test_logs/*_check_render_step)
    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=DT)
    stage = omni.usd.get_context().get_stage()
    world.scene.add_default_ground_plane(z_position=C.FLOOR_Z)
    slots = cell_scene.build_all(stage)
    robot = Robot(world)
    if not args.headless:
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=[0.70, -1.15, 0.85], target=[-0.25, -0.06, 0.10])
    world.reset()
    y0 = (C.BELT_Y[0] + C.BELT_Y[1]) / 2
    q0 = K.ik(np.array(K.tcp_for_board(np.array([C.PICK_WINDOW_X[0] + 0.02, y0, PCB_Z, math.pi / 2]), K.ideal_rel())) + [0, 0, C.TRAVEL_CLEAR, 0],
              np.array([0.6, 1.0, 0.0, 0.0]))
    robot.setup(q0)

    # ---------------- ROS ----------------
    rclpy.init()
    node = rclpy.create_node("scara_cell_sim")
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    pub_clock = node.create_publisher(ClockMsg, "/clock", 10)
    pub_img = node.create_publisher(Image, "/camera/color/image_raw", 2)
    pub_info = node.create_publisher(CameraInfo, "/camera/color/camera_info", 10)
    pub_tf_static = node.create_publisher(TFMessage, "/tf_static", latched)
    pub_tf = node.create_publisher(TFMessage, "/tf", 10)
    pub_belt = node.create_publisher(JointState, "/conveyor/joint_states", 10)
    pub_latch = node.create_publisher(JointState, "/conveyor/latch", 10)   # 촬영 순간 엔코더 래치 (Epson 트리거 I/O 와 같은 역할)
    pub_js = node.create_publisher(JointState, "/scara/joint_states", 10)
    pub_grip = node.create_publisher(Bool, "/scara/gripper/state", 10)
    pub_cups = node.create_publisher(String, "/scara/gripper/cups", 10)      # {"a": "Closed", "b": "Open"} (실제 흡착일 때)
    pub_cont = node.create_publisher(Int32MultiArray, "/container/state", 10)
    ev = Events(node.create_publisher(String, "/sim/events", 50))

    feeder = Feeder(stage, ev)
    container = Container(stage, slots, ev)
    suction = Suction(robot, feeder, ev, args.gripper or C.GRIPPER_MODE)
    suction.container = container
    checks = []

    def on_traj(msg):
        if not msg.points:
            return
        names = list(msg.joint_names)
        order = [names.index(n) for n in K.NAMES]
        ts = [to_sec(p.time_from_start) for p in msg.points]
        Q = [[p.positions[i] for i in order] for p in msg.points]
        QD = [[p.velocities[i] for i in order] if p.velocities else [0.0] * 4 for p in msg.points]
        robot.buf.add(to_sec(msg.header.stamp), ts, Q, QD)

    def on_target(msg):
        p, q = msg.pose.position, msg.pose.orientation
        suction.pick_target = (to_sec(msg.header.stamp), np.array([p.x, p.y, p.z, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))]))

    node.create_subscription(JointTrajectory, "/scara/joint_trajectory", on_traj, 10)
    node.create_subscription(Bool, "/scara/gripper/command", lambda m: suction.command(m.data), 10)
    node.create_subscription(PoseStamped, "/scara/pick_target", on_target, 10)

    def on_release(p):
        b = pose4(p["rigid"])
        d, i = container.nearest_slot(b[:2])
        if d < 0.015 and container.ready and i not in container.filled:
            container.filled[i] = p
            checks.append((Clock.t + C.CHECK_DELAY, p, i))
            if len(container.filled) == len(container.slots):
                container.mover = container.exchange(delay=C.CHECK_DELAY + 0.05)
                snap_req.append(f"container_full_{container.exchanges + 1}_t{Clock.t:05.1f}")
        else:
            ev("place_off", pcb=p["id"], nearest_slot=i, dist_mm=round(d * 1000, 1))

    # 카메라 (D455 컬러) + 고정 TF (보정값)
    import vision
    k = json.loads(C.CAM_CALIB.read_text())
    R_opt = np.array(k["R_world_cam"]) @ np.diag([1.0, -1.0, -1.0])
    M = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]], float)      # camera_link (x 앞, y 왼쪽, z 위) <- 광학 축
    R_link = R_opt @ M
    tf_static = TFMessage()
    for parent, child, R, t in [("world", "camera_link", R_link, k["t_world_cam"]),
                                ("camera_link", "camera_color_optical_frame", M.T, [0.0, 0.0, 0.0])]:
        ts_ = TransformStamped()
        ts_.header.stamp = stamp(0.0)
        ts_.header.frame_id, ts_.child_frame_id = parent, child
        ts_.transform.translation.x, ts_.transform.translation.y, ts_.transform.translation.z = [float(v) for v in t]
        qx, qy, qz, qw = mat_to_quat_xyzw(R)
        ts_.transform.rotation.x, ts_.transform.rotation.y, ts_.transform.rotation.z, ts_.transform.rotation.w = qx, qy, qz, qw
        tf_static.transforms.append(ts_)
    pub_tf_static.publish(tf_static)
    info = CameraInfo()
    info.header.frame_id = "camera_color_optical_frame"
    info.width, info.height = k["W"], k["H"]
    info.distortion_model = "plumb_bob"
    info.d = [0.0] * 5
    info.k = [k["fx"], 0.0, k["cx"], 0.0, k["fy"], k["cy"], 0.0, 0.0, 1.0]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    info.p = [k["fx"], 0.0, k["cx"], 0.0, 0.0, k["fy"], k["cy"], 0.0, 0.0, 0.0, 1.0, 0.0]
    snap_dir = Path(args.snapshot) if args.snapshot else None
    snap = None
    if snap_dir:
        snap_dir.mkdir(parents=True, exist_ok=True)
        scam = rep.create.camera(position=(0.70, -1.15, 0.85), look_at=(-0.25, -0.06, 0.10))
        snap = rep.AnnotatorRegistry.get_annotator("rgb")
        snap.attach(rep.create.render_product(scam, (1280, 800)))
    snap_req = []

    def take_snap(name):
        from PIL import Image as PILImage
        rep.orchestrator.step(rt_subframes=16, pause_timeline=False, delta_time=0.0)
        out = snap_dir / f"{name}.png"
        PILImage.fromarray(np.asarray(snap.get_data())[:, :, :3]).save(out)
        print(f"[sim] 사진 {out}")
    next_snap = args.snapshot_every
    rp = rep.create.render_product(C.VISION_CAM_PRIM, C.CAM_RES)
    ann = rep.AnnotatorRegistry.get_annotator("rgb")
    ann.attach(rp)
    _ = vision  # 보정값은 씬을 만들 때 vision.build_camera 가 썼다

    print(f"[sim] 시작: 흡착 {suction.mode} ({C.VACUUM_KPA:g} kPa), 로봇 {C.ROBOT_USD.name}, 벨트 {C.BELT_SPEED} m/s, 투입 간격 {C.SPAWN_INTERVAL} s, 물리 {1 / DT:.0f} Hz, 실시간 배율 {args.rtf}")
    wall0 = time.time()
    next_shot, step_i = 0.0, 0
    while app.is_running():
        for _ in range(20):                      # 들어온 ROS 메시지 처리
            rclpy.spin_once(node, timeout_sec=0.0)
        feeder.step()
        if container.mover is not None:
            try:
                next(container.mover)
            except StopIteration:
                container.mover = None
        robot.step()
        suction.step(on_release)
        world.step(render=(not args.headless) or args.force_render)
        t_new = float(world.current_time)                  # 시계는 Isaac 이 진행한 실제 시뮬레이션 시각을 따른다
        if abs(t_new - Clock.t - DT) > 1e-6 and step_i < 5:
            print(f"[sim] 경고: 한 번에 {t_new - Clock.t:.4f} s 진행 (물리 주기 {DT:.4f} s 와 다름)")
        Clock.t = t_new
        feeder.encoder = C.BELT_SPEED * Clock.t            # 벨트는 처음부터 일정 속도 (표면 속도)
        step_i += 1
        st = stamp(Clock.t)
        cm = ClockMsg()
        cm.clock = st
        pub_clock.publish(cm)
        if step_i % 2 == 0:
            js = JointState()
            js.header.stamp = st
            js.name = list(K.NAMES)
            js.position = [float(v) for v in robot.q_meas()]
            js.velocity = [float(v) for v in robot.qd_meas()]
            pub_js.publish(js)
            bj = JointState()
            bj.header.stamp = st
            bj.name, bj.position, bj.velocity = ["conveyor"], [feeder.encoder], [C.BELT_SPEED]
            pub_belt.publish(bj)
            pub_grip.publish(Bool(data=suction.held is not None))
            pub_cups.publish(String(data=json.dumps(suction.cups)))
        if step_i % 6 == 0:
            pub_cont.publish(Int32MultiArray(data=[int(container.ready), container.mask(), container.exchanges]))
            tcp = robot.tcp()
            tt = TransformStamped()
            tt.header.stamp, tt.header.frame_id, tt.child_frame_id = st, "world", "scara_tcp"
            tt.transform.translation.x, tt.transform.translation.y, tt.transform.translation.z = [float(v) for v in tcp[:3]]
            tt.transform.rotation.z, tt.transform.rotation.w = math.sin(tcp[3] / 2), math.cos(tcp[3] / 2)
            pub_tf.publish(TFMessage(transforms=[tt]))
        if Clock.t >= next_shot:                 # 카메라 촬영 -> 영상 발행 (촬영 시각 = 헤더 시각)
            next_shot = Clock.t + C.CAM_PERIOD
            rep.orchestrator.step(rt_subframes=2, pause_timeline=False, delta_time=0.0)
            img = np.ascontiguousarray(np.asarray(ann.get_data())[:, :, :3])
            m = Image()
            m.header.stamp, m.header.frame_id = st, "camera_color_optical_frame"
            m.height, m.width, m.encoding, m.is_bigendian, m.step = img.shape[0], img.shape[1], "rgb8", 0, img.shape[1] * 3
            m.data = img.tobytes()
            pub_img.publish(m)
            lj = JointState()
            lj.header.stamp = st
            lj.name, lj.position, lj.velocity = ["conveyor"], [feeder.encoder], [C.BELT_SPEED]
            pub_latch.publish(lj)
            info.header.stamp = st
            pub_info.publish(info)
            if step_i <= 1:
                pub_tf_static.publish(tf_static)
        for c in [c for c in checks if Clock.t >= c[0]]:  # 놓은 뒤 보드 자세 측정 (평가)
            checks.remove(c)
            _, p, i = c
            if p["rigid"] is None:
                continue
            b, g = pose4(p["rigid"]), container.target(i)
            ev("placed", pcb=p["id"], slot=i, xy_err_mm=round(float(np.hypot(*(b[:2] - g[:2]))) * 1000, 2),
               yaw_err_deg=round(math.degrees(K.wrap(b[3] - g[3])), 2), spawn_yaw_deg=round(p["spawn_yaw"], 1))
        if snap is not None:
            if Clock.t >= next_snap:
                next_snap += args.snapshot_every
                snap_req.append(f"scene_t{Clock.t:05.1f}")
            while snap_req:
                take_snap(snap_req.pop(0))
        if args.rtf > 0:                         # 실제 시간 속도에 맞춘다 (ROS 노드가 실제처럼 반응하게)
            ahead = Clock.t / args.rtf - (time.time() - wall0)
            if ahead > 0:
                time.sleep(ahead)
        if args.duration and Clock.t >= args.duration:
            break
    if snap is not None:
        take_snap(f"end_t{Clock.t:05.1f}")
    summary(ev.log, feeder, container, time.time() - wall0)
    node.destroy_node()
    rclpy.shutdown()
    app.close()


def summary(log, feeder, container, wall):
    placed = [e for e in log if e["event"] == "placed"]
    grips = [e for e in log if e["event"] == "grip"]
    tp = [e["t"] for e in placed]
    cyc = list(np.diff(tp)) if len(tp) > 1 else []
    vis = [e["vision_vs_truth"] for e in grips if e.get("vision_vs_truth")]
    s = dict(sim_time_s=round(Clock.t, 2), wall_time_s=round(wall, 1), spawned=feeder.n, placed=len(placed), missed=feeder.missed,
             place_off=sum(1 for e in log if e["event"] == "place_off"), exchanges=container.exchanges,
             throughput_per_min=round(len(placed) / max(Clock.t, 1e-9) * 60, 1),
             cycle_mean_s=round(float(np.mean(cyc)), 3) if cyc else None,
             place_xy_err_max_mm=max((e["xy_err_mm"] for e in placed), default=None),
             place_yaw_err_max_deg=max((abs(e["yaw_err_deg"]) for e in placed), default=None),
             vision_err_max_mm=max((v["xy_mm"] for v in vis), default=None),
             vision_yaw_err_max_deg=max((abs(v["yaw_deg"]) for v in vis), default=None),
             gripper=args.gripper or C.GRIPPER_MODE, vacuum_kpa=C.VACUUM_KPA,
             grips=len(grips), seal_fail=sum(1 for e in log if e["event"] == "seal_fail"),
             partial=sum(1 for e in log if e["event"] == "partial"),
             seal_would_fail=sum(1 for e in grips if e.get("seal_ok") is False),
             release_board_err_max_mm=max((e.get("board_err_xy_mm", 0) for e in log if e["event"] == "release"), default=None),
             release_gap_mm_range=[min((e["gap_mm"] for e in log if e["event"] == "release" and "gap_mm" in e), default=None),
                                   max((e["gap_mm"] for e in log if e["event"] == "release" and "gap_mm" in e), default=None)],
             hold_drift_max_mm=max((e.get("hold_drift_mm", 0) for e in log if e["event"] == "release"), default=None),
             lip_gap_mm_range=[min((e["lip_gap_mm"] for e in grips), default=None), max((e["lip_gap_mm"] for e in grips), default=None)])
    print("[sim] 요약", json.dumps(s, ensure_ascii=False))
    if args.report:
        out = Path(args.report)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(dict(summary=s, events=log), ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"[sim] 보고서 {out}")


if __name__ == "__main__":
    main()
