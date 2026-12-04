"""그리퍼 USD 진단: (1) J3 처짐 실측 vs 계산, (2) 오래 들고 있을 때 / 멈춘 뒤 보드가 밀리는지, (3) J4 가 버티는지.
셀(~/scara_cell)이 쓰는 그대로 로봇 USD 의 컵별 Surface Gripper (VacuumGripper) 를 쓴다.

실행: ~/isaacsim/python.sh ~/scara_description/tools/diag_gripper.py [--hold 10]
"""
import argparse
import json
import math
import sys
from pathlib import Path

sys.stdout.reconfigure(line_buffering=True)
ap = argparse.ArgumentParser()
ap.add_argument("--hold", type=float, default=10.0, help="들고 기다리는 시간 s")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402

enable_extension("isaacsim.robot.surface_gripper")
app.update()
sys.path.insert(0, str(Path(__file__).resolve().parent))
from vacuum_gripper import PICK_GAP, VacuumGripper  # noqa: E402
from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics  # noqa: E402

ROOT = Path("/home/rokey/scara_description")
PICO_USD = Path("/home/rokey/share/picow_cell_smt_20261201/assets/pcb/normal/PicoW_normal.usd")
GP = json.loads((ROOT / "gripper_params.json").read_text(encoding="utf-8"))
import os
DT = 1.0 / float(os.environ.get("DIAG_HZ", "240"))            # 셀은 120 Hz
TABLE_TOP, J3_UP = 0.020, 0.020
PICK_Q, PLACE_Q = (0.40, 1.20), (-0.40, -1.20)

world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=1.0 / 60.0)
stage = omni.usd.get_context().get_stage()
world.scene.add_default_ground_plane()
stage.DefinePrim("/World/scara", "Xform").GetReferences().AddReference(str(ROOT / "urdf/scara_gripper/scara_gripper.usd"))


def fk_xy(q1, q2):
    return (-0.22 * math.cos(q1) - 0.13 * math.cos(q1 + q2), -0.22 * math.sin(q1) - 0.13 * math.sin(q1 + q2))


def contact(prim):
    api = PhysxSchema.PhysxCollisionAPI.Apply(prim)
    api.CreateContactOffsetAttr().Set(0.0005)
    api.CreateRestOffsetAttr().Set(0.0)


for name, q in (("pick_table", PICK_Q), ("place_table", PLACE_Q)):
    c = UsdGeom.Cube.Define(stage, f"/World/{name}")
    c.CreateSizeAttr(1.0)
    xy = fk_xy(*q)
    c.AddTranslateOp().Set(Gf.Vec3d(xy[0], xy[1], TABLE_TOP / 2))
    c.AddScaleOp().Set(Gf.Vec3f(0.12, 0.12, TABLE_TOP))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    contact(c.GetPrim())
stage.DefinePrim("/World/picow", "Xform").GetReferences().AddReference(str(PICO_USD))
for n, (cx, cy), (sx, sy), top in [("rp2040", (0.0, 1.55), (7.0, 7.0), 1.43), ("rf_shield", (0.0, -12.30), (12.0, 10.0), 2.18)]:
    c = UsdGeom.Cube.Define(stage, f"/World/picow/collision/{n}")
    c.CreateSizeAttr(1.0)
    h = top - 0.48
    c.AddTranslateOp().Set(Gf.Vec3d(cx * 1e-3, cy * 1e-3, (0.48 + h / 2) * 1e-3))
    c.AddScaleOp().Set(Gf.Vec3f(sx * 1e-3, sy * 1e-3, h * 1e-3))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    contact(c.GetPrim())
contact(stage.GetPrimAtPath("/World/picow/collision/board"))

robot = world.scene.add(SingleArticulation("/World/scara", name="scara"))
board = SingleRigidPrim("/World/picow", name="picow")
tcp = SingleRigidPrim("/World/scara/suction_tcp", name="tcp")
world.reset()
grip = VacuumGripper("/World/scara")
J = {n: i for i, n in enumerate(robot.dof_names)}
ctrl = robot.get_articulation_controller()


def qv(j1, j2, j3, j4):
    q = np.zeros(len(J))
    q[J["joint1"]], q[J["joint2"]], q[J["joint3"]], q[J["joint4"]] = j1, j2, j3, j4
    return q


def step(n=1):
    for _ in range(n):
        world.step(render=False)


def hold(q, sec):
    ctrl.apply_action(ArticulationAction(joint_positions=q))
    step(int(round(sec / DT)))


def move(q0, q1, sec):
    n = int(round(sec / DT))
    for i in range(1, n + 1):
        t = i / n
        ctrl.apply_action(ArticulationAction(joint_positions=q0 + (q1 - q0) * (10 * t ** 3 - 15 * t ** 4 + 6 * t ** 5)))
        step()


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def rel():
    pt, qt = tcp.get_world_pose()
    pb, qb = board.get_world_pose()
    yt = yaw_of(qt)
    d = pb - pt
    c, s = math.cos(-yt), math.sin(-yt)
    return np.array([c * d[0] - s * d[1], s * d[0] + c * d[1], d[2]]), math.degrees((yaw_of(qb) - yt + math.pi) % (2 * math.pi) - math.pi)


# ---- 1) J3 처짐: 정지 상태 측정 - 명령 (빈 손)
print("[sag] J3 강성", GP.get("mass_kg"), "kg 그리퍼, USD 드라이브는 import_gripper_robot.py 의 GAINS")
for j3 in (0.0, 0.03, 0.06, 0.10):
    q = qv(*PICK_Q, j3, 0.0)
    robot.set_joint_positions(q)
    hold(q, 1.0)
    jp = robot.get_joint_positions()
    tz = tcp.get_world_pose()[0][2]
    nominal = 0.124 - j3 - GP["tool_length_mm"] * 1e-3
    print(f"[sag] J3 명령 {j3 * 1000:6.1f} mm: 측정-명령 {(jp[J['joint3']] - j3) * 1000:+.3f} mm, "
          f"TCP z - 공칭 {(tz - nominal) * 1000:+.3f} mm")
kps, kds = ctrl.get_gains()
print(f"[sag] 실행 중 J3 게인 kp {kps[J['joint3']]:.1f}, kd {kds[J['joint3']]:.2f}")
masses = {}
for p in stage.Traverse():
    if p.HasAPI(UsdPhysics.RigidBodyAPI) and str(p.GetPath()).startswith("/World/scara/"):
        m_ = p.GetAttribute("physics:mass").Get() if p.GetAttribute("physics:mass") else None
        masses[p.GetName()] = m_
print("[sag] 강체 질량 (USD):", {k: round(v, 4) if v else v for k, v in masses.items()})

# ---- 2) 집고 오래 들고 있기
q_up = qv(*PICK_Q, J3_UP, 0.0)
robot.set_joint_positions(q_up)
hold(q_up, 0.5)
pt, qt = tcp.get_world_pose()
yb = yaw_of(qt) - math.pi / 2
c, s = math.cos(yb), math.sin(yb)
my = GP["board_to_tcp"]["tcp_xy_in_board_mm"][1] * 1e-3
board.set_world_pose(np.array([pt[0] + s * my, pt[1] - c * my, TABLE_TOP + 0.00048 + 0.0002]), np.array([math.cos(yb / 2), 0, 0, math.sin(yb / 2)]))
hold(q_up, 0.5)
chip = board.get_world_pose()[0][2] + GP["board_to_tcp"]["tcp_z_above_board_center_mm"] * 1e-3
j3 = J3_UP + tcp.get_world_pose()[0][2] - (chip + PICK_GAP)
q_dn = qv(*PICK_Q, j3, 0.0)
move(q_up, q_dn, 0.3)
hold(q_dn, 0.3)
for _ in range(2):
    j3 += tcp.get_world_pose()[0][2] - (chip + PICK_GAP)
    q_dn = qv(*PICK_Q, j3, 0.0)
    hold(q_dn, 0.2)
grip.on()
hold(q_dn, 0.15)
print(f"[grip] {grip.cup_status()} 판정 {grip.judge('/World/picow')}")
o0, y0 = rel()
move(q_dn, q_up, 0.25)
t0_tcp = tcp.get_world_pose()[0].copy()
log = []
for k in range(int(args.hold / 0.5)):
    hold(q_up, 0.5)
    o, y = rel()
    jp = robot.get_joint_positions()
    log.append(((k + 1) * 0.5, np.linalg.norm(o - o0) * 1000, y - y0, np.linalg.norm(tcp.get_world_pose()[0] - t0_tcp) * 1000,
                math.degrees(jp[J["joint4"]]), " ".join(f"{a}:{b}" for a, b in grip.cup_status().items())))
for t, d, dy, dt_, j4, st in log[:: max(1, len(log) // 10)] + [log[-1]]:
    print(f"[hold] {t:5.1f} s: 보드-TCP 변위 {d:.4f} mm, yaw {dy:+.4f} deg | TCP 이동 {dt_:.4f} mm | J4 {j4:+.4f} deg | {st}")

# ---- 3) 옮기고 멈춘 뒤 들고 있기 (감속 직후)
q_pl = qv(*PLACE_Q, J3_UP, math.radians(90))
o0, y0 = rel()
move(q_up, q_pl, 0.4)
for k in range(6):
    hold(q_pl, 0.5)
    o, y = rel()
    jp = robot.get_joint_positions()
    print(f"[stop] 멈춘 뒤 {(k + 1) * 0.5:.1f} s: 보드-TCP 변위 {np.linalg.norm(o - o0) * 1000:.4f} mm, yaw {y - y0:+.4f} deg | "
          f"J4 오차 {math.degrees(jp[J['joint4']] - math.radians(90)):+.4f} deg | J1 오차 {math.degrees(jp[J['joint1']] - PLACE_Q[0]):+.4f} deg | {grip.cup_status()}")
app.close()
