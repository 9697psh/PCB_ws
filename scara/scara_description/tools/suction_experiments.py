"""흡착 실험: 흡착 세기와 컵 배치를 바꿔 가며 Pico W 를 집고, 들고, 옮기고, 놓는다. 결과는 CSV.

실행 (안내: ~/scara_description/EXPERIMENTS.md)
  ~/isaacsim/python.sh tools/suction_experiments.py --exp calib
  ~/isaacsim/python.sh tools/suction_experiments.py --exp sweep --configs two_cup,rp2040_only,shield_only
  ~/isaacsim/python.sh tools/suction_experiments.py --exp sweep --configs missing_rp2040      (보드가 달라서 따로)
옵션: --dp 5,10,20,40,60  --motions hang,move:0.4,move:0.15,spin:0.2  --limit-mode per_point|total
      --images (배치마다 들고 있는 장면 + 첫 실패 장면 저장)  --out experiments/이름
"""
import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

sys.stdout.reconfigure(line_buffering=True)
sys.path.insert(0, str(Path(__file__).resolve().parent))
import suction_configs as sc  # noqa: E402
import suction_forces as sf  # noqa: E402
import troubleshoot_cases as tc  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--exp", choices=["calib", "sweep", "cases"], required=True)
ap.add_argument("--case", default=None, help="cases: 이 사례만 (예: T2 또는 T1,T4)")
ap.add_argument("--configs", default="two_cup,rp2040_only,shield_only,usb_only,bare_pcb_end,crystal_only,two_cup_degraded")
ap.add_argument("--dp", default="2,5,10,20,40,60", help="흡착 세기 kPa 목록")
ap.add_argument("--motions", default="hang,move:0.4,move:0.15,spin:0.2")
ap.add_argument("--limit-mode", default="total", choices=["per_point", "total"],
                help="total: 점마다 컵 전체 힘 (보정 결과 기본값), per_point: 컵 힘을 점 개수로 나눔")
ap.add_argument("--board-mass", type=float, default=0.010, help="kg (에셋 값 10 g. 실물을 달아서 넣으면 더 현실적)")
ap.add_argument("--images", action="store_true")
ap.add_argument("--gui", action="store_true", help="Isaac Sim 창을 띄워서 본다 (물리 스텝마다 그려서 느리다. 결과는 같다)")
ap.add_argument("--out", default=None)
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": not args.gui})

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402

enable_extension("isaacsim.robot.surface_gripper")
app.update()
from isaacsim.robot.surface_gripper import GripperView  # noqa: E402
from isaacsim.robot.surface_gripper._surface_gripper import GripperStatus  # noqa: E402
from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics  # noqa: E402
from usd.schema.isaac import robot_schema  # noqa: E402

ROOT = Path("/home/rokey/scara_description")
ROBOT_USD = ROOT / "urdf" / "scara_gripper" / "scara_gripper.usd"
PICO_USD = Path("/home/rokey/share/picow_cell_smt_20261201/assets/pcb/normal/PicoW_normal.usd")
OUT = Path(args.out) if args.out else ROOT / "experiments" / f"{args.exp}_{time.strftime('%m%d_%H%M%S')}"
OUT.mkdir(parents=True, exist_ok=True)
DT = 1.0 / 240.0
TABLE_TOP, GAP, J3_UP = 0.020, 0.0003, 0.020
PICK_Q, PLACE_Q = (0.40, 1.20), (-0.40, -1.20)
BODY = "/World/scara/vacuum_gripper"
DOWN = Gf.Quatf(math.sqrt(0.5), 0.0, math.sqrt(0.5), 0.0)       # 관절 +x(흡착 방향) -> 몸체 -z
OK_SLIP_MM, OK_YAW_DEG, OK_PLACE_MM = 0.1, 0.1, 0.2               # 성공 판정 기준
DROP_MM = 2.0                                                    # 이보다 벌어지면 떨어진 것

# ---------------------------------------------------------------- 실험 0 (보정) 에 쓰는 배치: 점 개수만 다르다
CALIB_SETS = {   # 이름: ([(보드 x, 보드 y, 윗면, 점 개수, 원 반지름 mm)], 부착점 회전도 잠그나)
    "c_center_1pt":   ([(0.0, 0.0, 1.43, 1, 0.0)], True),
    "c_center_2pt":   ([(-1.5, 0.0, 1.43, 1, 0.0), (1.5, 0.0, 1.43, 1, 0.0)], True),
    "c_center_ring4": ([(0.0, 0.0, 1.43, 4, 1.5)], False),
    "c_shield_1pt":   ([(0.0, -12.30, 2.18, 1, 0.0)], True),
    "c_shield_ring4": ([(0.0, -12.30, 2.18, 4, 3.2)], False),
}
# 실험 1·2 의 원주 점: 이동만 잠그고 회전은 푼다. 회전까지 잠그면 점 하나가 토크·모멘트를 직접 버텨서
# 컵 개수·위치의 차이가 안 보인다 (실험 0 의 0c / 0d 가 그 근거)
RING_LOCK_ROT = False

# ---------------------------------------------------------------- 장면
# 창 모드: 그리기 주기를 물리 주기와 같게 -> world.step 한 번 = 물리 한 스텝 (창 없이 돌릴 때와 결과가 같다)
world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=DT if args.gui else 1.0 / 60.0)
stage = omni.usd.get_context().get_stage()
world.scene.add_default_ground_plane()
UsdLux.DomeLight.Define(stage, "/World/Dome").CreateIntensityAttr(1500)
stage.DefinePrim("/World/scara", "Xform").GetReferences().AddReference(str(ROBOT_USD))
for p in ("/World/scara/SurfaceGripper", "/World/scara/SurfaceGripper_a", "/World/scara/SurfaceGripper_b",
          "/World/scara/suction_tip_a/attach_a", "/World/scara/suction_tip_b/attach_b"):
    if stage.GetPrimAtPath(p):
        stage.GetPrimAtPath(p).SetActive(False)      # 로봇 USD 의 그리퍼는 끄고 실험용 컵(원주 4점 모델)을 새로 만든다


def tiny_contact(prim):
    api = PhysxSchema.PhysxCollisionAPI.Apply(prim)
    api.CreateContactOffsetAttr().Set(0.0005)
    api.CreateRestOffsetAttr().Set(0.0)


def fk_xy(q1, q2):
    return (-0.22 * math.cos(q1) - 0.13 * math.cos(q1 + q2), -0.22 * math.sin(q1) - 0.13 * math.sin(q1 + q2))


for name, q in (("pick_table", PICK_Q), ("place_table", PLACE_Q)):
    c = UsdGeom.Cube.Define(stage, f"/World/{name}")
    c.CreateSizeAttr(1.0)
    xy = fk_xy(*q)
    c.AddTranslateOp().Set(Gf.Vec3d(xy[0], xy[1], TABLE_TOP / 2))
    c.AddScaleOp().Set(Gf.Vec3f(0.12, 0.12, TABLE_TOP))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    tiny_contact(c.GetPrim())

# 보드: 판 충돌 + 부품 윗면 충돌 상자. 질량·무게중심·관성은 고정값으로 (실험마다 같게)
CASES = [c for c in tc.CASES if not args.case or c["id"] in args.case.split(",")] if args.exp == "cases" else []
if args.exp == "sweep":
    need = {sc.CONFIGS[n].get("board", "normal") for n in args.configs.split(",")}
    assert len(need) == 1, f"보드가 다른 배치는 따로 실행 ({need})"
elif args.exp == "cases":
    need = {ph.get("board", "normal") for c in CASES for ph in (c["before"], c["after"])}
else:
    need = {"normal"}
BOARD_VARIANT = sorted(need)[0]
BOARD_PATHS = {"normal": "/World/picow", "missing_rp2040": "/World/picow_missing"}
m = args.board_mass
L, W, T = 0.051, 0.021, 0.001
IZZ = m / 12 * (L * L + W * W)


def make_board(path, variant):
    stage.DefinePrim(path, "Xform").GetReferences().AddReference(str(PICO_USD))
    for part, (cx, cy, w, l, top) in sc.PARTS.items():
        if part == "pcb" or (variant == "missing_rp2040" and part == "rp2040"):
            continue
        c = UsdGeom.Cube.Define(stage, f"{path}/collision/{part}")
        c.CreateSizeAttr(1.0)
        c.AddTranslateOp().Set(Gf.Vec3d(cx * 1e-3, cy * 1e-3, (0.48 + (top - 0.48) / 2) * 1e-3))
        c.AddScaleOp().Set(Gf.Vec3f(w * 1e-3, l * 1e-3, (top - 0.48) * 1e-3))
        c.CreatePurposeAttr().Set(UsdGeom.Tokens.guide)
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
        tiny_contact(c.GetPrim())
    tiny_contact(stage.GetPrimAtPath(f"{path}/collision/board"))
    if variant == "missing_rp2040":
        for p in stage.Traverse():
            if str(p.GetPath()).startswith(path + "/") and "RPI_RP2040" in p.GetName():
                UsdGeom.Imageable(p).MakeInvisible()
    mass = UsdPhysics.MassAPI.Apply(stage.GetPrimAtPath(path))
    mass.CreateMassAttr().Set(m)
    mass.CreateCenterOfMassAttr().Set(Gf.Vec3f(0, 0, 0))
    mass.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(m / 12 * (L * L + T * T), m / 12 * (W * W + T * T), IZZ))
    mass.CreatePrincipalAxesAttr().Set(Gf.Quatf(1, 0, 0, 0))


for v in sorted(need):
    make_board(BOARD_PATHS[v], v)


def add_gripper(name, points, lock_rot=True):
    """points: [(보드 x, 보드 y, 윗면 mm)] -> SurfaceGripper 하나 + 부착점들 (vacuum_gripper 에)"""
    path = f"/World/scara/SG_{name}"
    sg = robot_schema.CreateSurfaceGripper(stage, path)
    joints = []
    for k, (bx, by, top) in enumerate(points):
        jp = f"{BODY}/att_{name}_{k}"
        j = UsdPhysics.Joint.Define(stage, jp)
        robot_schema.ApplyAttachmentPointAPI(j.GetPrim())
        j.GetPrim().GetAttribute(robot_schema.Attributes.FORWARD_AXIS.name).Set(UsdPhysics.Tokens.x)
        j.GetPrim().GetAttribute(robot_schema.Attributes.CLEARANCE_OFFSET.name).Set(0.0002)
        for dof in (("rotX", "rotY", "rotZ") if lock_rot else ()) + ("transX", "transY", "transZ"):
            lim = UsdPhysics.LimitAPI.Apply(j.GetPrim(), dof)
            lim.CreateLowAttr().Set(1.0)
            lim.CreateHighAttr().Set(-1.0)
        j.CreateBody0Rel().SetTargets([BODY])
        j.CreateLocalPos0Attr().Set(Gf.Vec3f(*sc.board_to_gripper(bx, by, top)))
        j.CreateLocalRot0Attr().Set(DOWN)
        j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
        j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        j.CreateExcludeFromArticulationAttr().Set(True)
        joints.append(jp)
    sg.GetRelationship(robot_schema.Relations.ATTACHMENT_POINTS.name).SetTargets(joints)
    sg.GetAttribute(robot_schema.Attributes.MAX_GRIP_DISTANCE.name).Set(0.0006)   # 부품 밖으로 걸친 점은 안 붙게
    sg.GetAttribute(robot_schema.Attributes.RETRY_INTERVAL.name).Set(0.1)
    sg.GetAttribute(robot_schema.Attributes.COAXIAL_FORCE_LIMIT.name).Set(1000.0)  # 실행 중 바꾼 값이 먹는지 보려고 크게
    sg.GetAttribute(robot_schema.Attributes.SHEAR_FORCE_LIMIT.name).Set(1000.0)
    return path


# 실험에 필요한 그리퍼를 모두 만들어 둔다 (닫은 것만 붙으므로 같이 있어도 된다)
GRIPPERS = {}        # 배치 이름 -> [(그리퍼 이름, 경로, 컵 지름, 점 개수)]


def build_set(cname):
    if cname in GRIPPERS:
        return
    GRIPPERS[cname] = []
    if cname in CALIB_SETS:
        pts, lock = CALIB_SETS[cname]
        for i, (bx, by, top, n, r) in enumerate(pts):
            ring = [(bx, by, top)] if n == 1 else [(bx + r * math.cos(2 * math.pi * k / n), by + r * math.sin(2 * math.pi * k / n), top) for k in range(n)]
            g = f"{cname}_{i}"
            GRIPPERS[cname].append((g, add_gripper(g, ring, lock), 0.0, n))
    else:
        for cup in sc.CONFIGS[cname]["cups"]:
            g = f"{cname}_{cup[0]}"
            top = sc.PARTS[cup[1]][4]
            GRIPPERS[cname].append((g, add_gripper(g, [(x, y, top) for x, y in sc.ring_points(cup)], RING_LOCK_ROT), cup[4], sc.N_RING))


if args.exp == "calib":
    for cname in CALIB_SETS:
        build_set(cname)
elif args.exp == "cases":
    for c in CASES:
        build_set(c["before"]["config"])
        build_set(c["after"]["config"])
else:
    for cname in args.configs.split(","):
        build_set(cname)

robot = world.scene.add(SingleArticulation("/World/scara", name="scara"))
BOARDS = {v: SingleRigidPrim(BOARD_PATHS[v], name=f"board_{v}") for v in sorted(need)}
board = BOARDS[BOARD_VARIANT]
tcp = SingleRigidPrim("/World/scara/suction_tcp", name="tcp")
world.reset()
PARK = {"normal": (0.45, 0.45), "missing_rp2040": (0.45, 0.55)}     # 안 쓰는 보드를 치워 두는 자리 (바닥)


def set_board(variant):
    """이번 시행에 쓸 보드를 고르고, 나머지는 멀리 치운다"""
    global board
    board = BOARDS[variant]
    for v, b in BOARDS.items():
        if v != variant:
            b.set_world_pose(np.array([*PARK[v], 0.002]), np.array([1.0, 0, 0, 0]))
            b.set_linear_velocity(np.zeros(3))
            b.set_angular_velocity(np.zeros(3))


set_board(BOARD_VARIANT)
if args.gui:                                       # 두 테이블이 다 보이게, 로봇 반대편에서 비스듬히
    from isaacsim.core.utils.viewports import set_camera_view
    set_camera_view(eye=[-0.62, -0.05, 0.30], target=[-0.20, 0.0, 0.03], camera_prim_path="/OmniverseKit_Persp")
VIEWS = {g: GripperView(paths=p) for c in GRIPPERS.values() for g, p, _, _ in c}
J = {n: i for i, n in enumerate(robot.dof_names)}
ctrl = robot.get_articulation_controller()
GP = json.loads((ROOT / "gripper_params.json").read_text(encoding="utf-8"))
TOOL_LEN = GP["tool_length_mm"] * 1e-3
J3_NOMINAL_Z0 = 0.124                                  # J3 = 0 일 때 샤프트 끝 높이 (URDF)


# ---------------------------------------------------------------- 동작 도구
def qvec(j1, j2, j3, j4):
    q = np.zeros(len(J))
    q[J["joint1"]], q[J["joint2"]], q[J["joint3"]], q[J["joint4"]] = j1, j2, j3, j4
    return q


def hold(q, sec, log=None):
    ctrl.apply_action(ArticulationAction(joint_positions=q))
    for _ in range(max(1, int(round(sec / DT)))):
        if args.gui and not app.is_running():       # 창을 닫으면 끝낸다
            sys.exit(0)
        world.step(render=args.gui)
        if log:
            log()


def move(q0, q1, sec, log=None):
    n = max(1, int(round(sec / DT)))
    for i in range(1, n + 1):
        t = i / n
        ctrl.apply_action(ArticulationAction(joint_positions=q0 + (q1 - q0) * (10 * t ** 3 - 15 * t ** 4 + 6 * t ** 5)))
        if args.gui and not app.is_running():       # 창을 닫으면 끝낸다
            sys.exit(0)
        world.step(render=args.gui)
        if log:
            log()


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def board_in_tcp():
    pt, qt = tcp.get_world_pose()
    pb, qb = board.get_world_pose()
    yt = yaw_of(qt)
    d = pb - pt
    c, s = math.cos(-yt), math.sin(-yt)
    return np.array([c * d[0] - s * d[1], s * d[0] + c * d[1], d[2]]), (yaw_of(qb) - yt + math.pi) % (2 * math.pi) - math.pi


def board_pose_under_tcp():
    """지금 TCP 가 보드 (0, MID_Y) 에 오려면 보드가 어디 있어야 하나 -> (x, y, yaw)"""
    pt, qt = tcp.get_world_pose()
    yb = yaw_of(qt) - math.pi / 2
    c, s = math.cos(yb), math.sin(yb)
    my = sc.MID_Y * 1e-3
    return pt[0] + s * my, pt[1] - c * my, yb


def set_grippers(names, close):
    for g in names:
        VIEWS[g].apply_gripper_action([1.0 if close else -1.0])


def gstatus(g):
    return GripperStatus(VIEWS[g].get_surface_gripper_status()[0]).name


def gripped(g):
    return board.prim_path in VIEWS[g].get_gripped_objects()[0]          # 지금 쓰는 보드 (부품 누락 보드는 경로가 다르다)


def shoot(name, target, offset=None):
    import omni.replicator.core as rep
    if offset is None:                                 # 놓는 테이블(y > 0) 쪽은 반대편에서 (기본 자리는 로봇 베이스 안)
        offset = (-0.14, 0.20, 0.10) if target[1] > 0 else (0.16, -0.20, 0.10)
    cam = rep.create.camera(position=tuple(float(t + o) for t, o in zip(target, offset)), look_at=tuple(float(v) for v in target),
                            focal_length=18.0, clipping_range=(0.005, 100.0))
    rp = rep.create.render_product(cam, (1024, 768))
    ann = rep.AnnotatorRegistry.get_annotator("rgb")
    ann.attach([rp])
    for _ in range(12):
        rep.orchestrator.step(rt_subframes=8, pause_timeline=False, delta_time=0.0)
    img = ann.get_data()[:, :, :3]
    ann.detach()
    rp.destroy()
    if not world.is_playing():
        world.play()
    (OUT / f"{name}.png").parent.mkdir(parents=True, exist_ok=True)
    try:
        from PIL import Image
        Image.fromarray(img).save(OUT / f"{name}.png")
    except ImportError:
        np.save(OUT / f"{name}.npy", img)


# ---------------------------------------------------------------- 한 번의 시행
ALL_G = list(VIEWS)


def trial(cname, motion, limits, image_hold=False, image_fail=False, lift_time=0.25, tag=None,
          j3_k=None, correct_pick=True, drop_mm=0.3, shot=None, image_end=False, correct_place=True):
    """limits: {그리퍼 이름: (축방향, 전단)}. 결과 dict
    j3_k: J3 강성 (N/m) 을 이 시행만 바꾼다, correct_pick: 내려간 뒤 TCP 높이를 재서 보정,
    drop_mm: 놓을 때 보드 아랫면 - 테이블 (음수 = 눌러 넣음), shot: 이미지 이름 앞부분"""
    gains0 = None
    if j3_k is not None:
        gains0 = ctrl.get_gains()
        kps, kds = np.array(gains0[0], float).copy(), np.array(gains0[1], float).copy()
        kps[J["joint3"]] = j3_k
        kds[J["joint3"]] = 2 * math.sqrt(j3_k * (0.349 + GP["mass_kg"]))
        ctrl.set_gains(kps=kps, kds=kds)
    try:
        return _trial(cname, motion, limits, image_hold, image_fail, lift_time, tag, correct_pick, drop_mm, shot, image_end, correct_place)
    finally:
        if gains0 is not None:
            ctrl.set_gains(kps=np.array(gains0[0]), kds=np.array(gains0[1]))


def _trial(cname, motion, limits, image_hold, image_fail, lift_time, tag, correct_pick, drop_mm, shot, image_end, correct_place):
    kind, _, tv = motion.partition(":")
    tsec = float(tv) if tv else 0.0
    use = [g for g, _, _, _ in GRIPPERS[cname] if g.split("_")[-1] not in sc.CONFIGS.get(cname, {}).get("disable", [])]
    for g, (c, s) in limits.items():
        VIEWS[g].set_surface_gripper_properties(coaxial_force_limit=[c], shear_force_limit=[s])
    row = dict(config=cname, motion=motion, outcome="", fail_phase="", max_slip_mm=0.0, max_yaw_slip_deg=0.0,
               place_err_mm="", place_yaw_err_deg="", peak_acc_g=0.0)

    # 준비: 진공 끄고 대기 자세, TCP 아래에 보드
    set_grippers(ALL_G, False)
    q_up = qvec(*PICK_Q, J3_UP, 0.0)
    robot.set_joint_positions(q_up)
    robot.set_joint_velocities(np.zeros(len(J)))
    hold(q_up, 0.4)
    bx, by, yb = board_pose_under_tcp()
    board.set_world_pose(np.array([bx, by, TABLE_TOP + 0.00048 + 0.0002]), np.array([math.cos(yb / 2), 0, 0, math.sin(yb / 2)]))
    board.set_linear_velocity(np.zeros(3))
    board.set_angular_velocity(np.zeros(3))
    hold(q_up, 0.4)

    # 내려가기: TCP(RP2040 면 높이) 를 보드의 RP2040 윗면 + GAP 에 (처짐을 재서 보정)
    chip_top = board.get_world_pose()[0][2] + sc.RP2040_TOP * 1e-3
    target = chip_top + GAP
    if correct_pick:
        j3 = J3_UP + (tcp.get_world_pose()[0][2] - target)
    else:                                              # 고치기 전: URDF 공칭 기구학만 (처짐을 모른다)
        j3 = J3_NOMINAL_Z0 - TOOL_LEN - target
    q_dn = qvec(*PICK_Q, j3, 0.0)
    move(q_up, q_dn, 0.3)
    hold(q_dn, 0.2)
    for _ in range(2 if correct_pick else 0):
        j3 += tcp.get_world_pose()[0][2] - target
        q_dn = qvec(*PICK_Q, j3, 0.0)
        hold(q_dn, 0.2)
    row["lip_gap_mm"] = round((tcp.get_world_pose()[0][2] - chip_top) * 1000, 3)   # 음수 = 칩을 파고듦

    # 흡착
    set_grippers(use, True)
    hold(q_dn, 0.15)
    row["cup_status"] = " ".join(f"{g.split('_')[-1]}:{gstatus(g)}" for g, _, _, _ in GRIPPERS[cname])
    if not any(gripped(g) for g in use):
        row["outcome"], row["fail_phase"] = "no_grip", "grip"
        set_grippers(ALL_G, False)
        return row
    off0, yaw0 = board_in_tcp()
    trace = dict(dev=[0.0], dyaw=[0.0], pos=[], t=[], bpos=[], byaw=[], bdev=[], phases=[("lift", 0)])

    def log():
        o, y = board_in_tcp()
        trace["dev"].append(float(np.linalg.norm(o - off0)) * 1000)
        trace["dyaw"].append(abs(math.degrees(y - yaw0)))
        trace["pos"].append(tcp.get_world_pose()[0].copy())
        pb, qb = board.get_world_pose()                       # 힘 계산용 보드 궤적
        trace["t"].append(len(trace["t"]) * DT)
        trace["bpos"].append(pb.copy())
        trace["byaw"].append(yaw_of(qb))
        trace["bdev"].append(trace["dev"][-1])

    def save_trace():
        """보드 궤적 -> 필요한 힘. 붙어 있던 구간만 (떨어진 뒤는 자른다). traces/<tag>.npz + row 의 최대값"""
        if not trace["t"]:
            return
        t, pos, yaw, dev = (np.array(trace[k]) for k in ("t", "bpos", "byaw", "bdev"))
        held = int(np.argmax(dev > DROP_MM)) if (dev > DROP_MM).any() else len(t)
        F = sf.required_forces(t[:held], pos[:held], yaw[:held], args.board_mass, IZZ)
        if held > 0:
            row["req_coax_peak_N"] = round(float(F["coax"].max()), 4)
            row["req_shear_peak_N"] = round(float(F["shear"].max()), 4)
            row["req_torque_peak_mNm"] = round(float(np.abs(F["torque"]).max()) * 1000, 4)
        cups = [g.split("_")[-1] for g in use]
        (OUT / "traces").mkdir(exist_ok=True)
        np.savez_compressed(OUT / "traces" / f"{tag or cname}.npz", t=t, pos=pos, yaw=yaw, dev=dev, held=held,
                            coax=F["coax"], shear=F["shear"], torque=F["torque"],
                            phase_names=np.array([p[0] for p in trace["phases"]]), phase_idx=np.array([p[1] for p in trace["phases"]]),
                            cups=np.array(cups), cup_coax=np.array([limits[g][0] for g in use]),
                            cup_shear=np.array([limits[g][1] for g in use]),
                            mass=args.board_mass, izz=IZZ, config=cname, motion=motion, outcome=row["outcome"])

    def dropped(phase):
        if trace["dev"][-1] > DROP_MM or not any(gripped(g) for g in use):
            row["outcome"], row["fail_phase"] = f"drop_{phase}", phase
            return True
        return False

    # 들기 -> 동작
    q_lift = qvec(*PICK_Q, J3_UP, 0.0)
    move(q_dn, q_lift, lift_time, log)
    hold(q_lift, 0.2, log)
    if image_hold or shot:
        shoot(f"{shot}_hold" if shot else f"hold_{cname}", tcp.get_world_pose()[0] + np.array([0, 0, -0.01]))
    phase_ok = not dropped("lift")
    place_q, place_j4 = PICK_Q, 0.0
    if phase_ok:
        trace["pos"] = []
        trace["phases"].append((kind, len(trace["t"])))
        if kind == "hang":
            hold(q_lift, 2.0, log)
        elif kind == "move":
            place_q, place_j4 = PLACE_Q, math.radians(90)
            q2 = qvec(*PLACE_Q, J3_UP, place_j4)
            move(q_lift, q2, tsec, log)
            hold(q2, 0.3, log)
        elif kind == "spin":
            place_j4 = math.pi
            q2 = qvec(*PICK_Q, J3_UP, place_j4)
            move(q_lift, q2, tsec, log)
            hold(q2, 0.3, log)
        P = np.array(trace["pos"])
        if len(P) > 3:
            A = np.diff(P[:, :2], 2, axis=0) / DT ** 2
            row["peak_acc_g"] = round(float(np.linalg.norm(A, axis=1).max() / 9.81), 2)
        phase_ok = not dropped(kind)
    row["max_slip_mm"] = round(max(trace["dev"]), 4)
    row["max_yaw_slip_deg"] = round(max(trace["dyaw"]), 4)
    if not phase_ok:
        if image_fail or shot:
            shoot(f"{shot}_end" if shot else f"fail_{cname}_{motion.replace(':', '_')}", board.get_world_pose()[0])
        set_grippers(ALL_G, False)
        save_trace()
        return row

    # 놓기: 보드 아랫면을 테이블 위 DROP 에 맞추고 진공을 끊는다
    q_up2 = qvec(*place_q, J3_UP, place_j4)
    DROP = drop_mm * 1e-3
    if correct_place:
        j3p = J3_UP + (board.get_world_pose()[0][2] - 0.00048) - (TABLE_TOP + DROP)
    else:                                              # 고치기 전: 공칭 기구학 (처짐을 모르고, 집을 때 입술-칩 간격이 GAP 이라고 가정)
        j3p = J3_NOMINAL_Z0 - TOOL_LEN - (TABLE_TOP + DROP + 0.00048 + sc.RP2040_TOP * 1e-3 + GAP)
    q_pl = qvec(*place_q, j3p, place_j4)
    move(q_up2, q_pl, 0.3)
    hold(q_pl, 0.2)
    for _ in range(2 if correct_place else 0):
        j3p += (board.get_world_pose()[0][2] - 0.00048) - (TABLE_TOP + DROP)
        q_pl = qvec(*place_q, j3p, place_j4)
        hold(q_pl, 0.2)
    press = (board.get_world_pose()[0][2] - 0.00048) - TABLE_TOP
    ex, ey, eyaw = board_pose_under_tcp()
    set_grippers(ALL_G, False)
    hold(q_pl, 0.2)
    move(q_pl, q_up2, 0.25)
    hold(q_up2, 0.3)
    pb, qb = board.get_world_pose()
    perr = float(np.hypot(pb[0] - ex, pb[1] - ey)) * 1000
    yerr = abs(math.degrees((yaw_of(qb) - eyaw + math.pi) % (2 * math.pi) - math.pi))
    row["place_err_mm"], row["place_yaw_err_deg"] = round(perr, 4), round(yerr, 4)
    row["gap_before_release_mm"] = round(press * 1000, 3)   # 진공 끊기 직전 보드 아랫면 - 테이블 (0 이면 닿아서 눌리는 중)
    good = row["max_slip_mm"] < OK_SLIP_MM and row["max_yaw_slip_deg"] < OK_YAW_DEG and perr < OK_PLACE_MM and yerr < OK_YAW_DEG
    row["outcome"] = "success" if good else "slip"
    if image_end or shot:
        shoot(f"{shot}_end" if shot else f"end_{cname}", pb + np.array([0, 0, 0.01]))
    save_trace()
    return row


def write_csv(rows, name):
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(OUT / name, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    print(f"[save] {OUT / name}")


# ---------------------------------------------------------------- 실험 0: Surface Gripper 성질 확인
if args.exp == "calib":
    BIG = 1000.0
    W_N = args.board_mass * 9.81
    # 0a 는 천천히 든다 (1 s): 0.25 s 로 들면 위로 가속하는 힘이 무게의 약 50 % 더 붙는다
    plan = [   # (id, 배치, 동작, 부착점당 (축방향, 전단), 예상, 확인하려는 것, 드는 시간)
        ("0a-1", "c_center_1pt", "hang", (1.2 * W_N, BIG), "hold", "한 점, 무게의 1.2 배", 1.0),
        ("0a-2", "c_center_1pt", "hang", (0.8 * W_N, BIG), "drop", "한 점, 무게의 0.8 배 (실행 중 바꾼 값이 먹는지도)", 1.0),
        ("0a-3", "c_center_1pt", "hang", (1.2 * W_N, BIG), "hold", "다시 1.2 배 (원래대로 돌아오나)", 1.0),
        ("0a-4", "c_center_ring4", "hang", (0.4 * W_N, BIG), "?", "대칭 4점, 각각 0.4 배 (합 1.6 배): hold=부착점마다, drop=그리퍼 전체", 1.0),
        ("0a-5", "c_center_ring4", "hang", (0.2 * W_N, BIG), "drop", "대칭 4점, 각각 0.2 배 (합 0.8 배): 부착점마다여도 떨어져야", 1.0),
        ("0a-6", "c_center_2pt", "hang", (0.6 * W_N, BIG), "?", "회전 잠근 2점, 각각 0.6 배: 0a-4 와 다르면 잠근 점끼리 힘이 고르게 안 나뉜다", 1.0),
        ("0c-1", "c_center_1pt", "spin:0.3", (BIG, 0.06), "?", "한 점(회전 잠금) 회전: hold 면 토크를 점이 직접 버틴다", 1.0),
        ("0c-2", "c_center_ring4", "spin:0.3", (BIG, 0.06), "drop", "원주 4점(회전 풂) 회전: 토크가 전단으로 바뀌어 떨어져야", 1.0),
        ("0d-1", "c_shield_1pt", "hang", (1.5 * W_N, BIG), "?", "실드 위 한 점(회전 잠금): hold 면 모멘트를 점이 직접 버틴다", 1.0),
        ("0d-2", "c_shield_ring4", "hang", (1.5 * W_N, BIG), "drop", "실드 위 원주 4점(회전 풂): 모멘트로 먼 점이 떨어져야", 1.0),
    ]
    rows = []
    for tid, cname, motion, (c, s), expect, what, lt in plan:
        lim = {g: (c, s) for g, _, _, _ in GRIPPERS[cname]}
        r = trial(cname, motion, lim, lift_time=lt, tag=tid)
        held = r["outcome"] == "success"          # 미끄러짐(slip)도 '못 버팀' 으로 본다
        r.update(id=tid, coaxial_N=round(c, 4), shear_N=round(s, 4), expect=expect, observed="hold" if held else "drop", what=what)
        rows.append(r)
        print(f"[calib] {tid} {cname:15s} {motion:9s} 축 {c:7.3f} N 전단 {s:7.3f} N -> {r['observed']:4s} (예상 {expect}) {r['outcome']} | {what}")
    write_csv(rows, "calib.csv")
    o = {r["id"]: r["observed"] for r in rows}
    concl = []
    concl.append("힘 한계가 작동하고 실행 중 변경도 반영된다" if (o["0a-1"], o["0a-2"]) == ("hold", "drop")
                 else "주의: 0a-1/0a-2 가 예상과 다르다 (한계가 안 먹거나 실행 중 변경이 안 된다)")
    concl.append("힘이 부착점마다 고르게 나뉜다 -> --limit-mode per_point" if o["0a-4"] == "hold" else
                 "대칭 4점도 합이 아니라 한 점 한계로 떨어진다 (힘이 고르게 안 나뉨) -> --limit-mode total (점마다 컵 전체 힘)")
    concl.append("0a-5 정상 (합이 무게보다 작으면 떨어진다)" if o["0a-5"] == "drop" else "주의: 0a-5 가 안 떨어졌다")
    if o["0a-6"] != o["0a-4"]:
        concl.append("회전을 잠근 점끼리는 힘이 고르게 안 나뉜다 (0a-6) -> 실험에서는 회전을 푼 원주 점을 쓴다")
    concl.append("회전을 잠근 한 점은 토크를 직접 버틴다 -> 원주 점(회전 풂) 모델이 필요" if o["0c-1"] == "hold" else "한 점도 토크로 떨어진다")
    concl.append("원주 4점은 토크로 미끄러지거나 떨어진다 (모델 유효)" if o["0c-2"] == "drop" else "주의: 원주 4점도 회전에 버텼다")
    concl.append("회전을 잠근 한 점은 모멘트를 직접 버틴다" if o["0d-1"] == "hold" else "한 점도 모멘트로 떨어진다")
    concl.append("원주 4점은 모멘트로 떨어진다 (모델 유효)" if o["0d-2"] == "drop" else "주의: 원주 4점도 모멘트에 버텼다")
    (OUT / "calib_conclusion.txt").write_text("\n".join(concl) + "\n", encoding="utf-8")
    print("[calib] 결론:\n  " + "\n  ".join(concl))

# ---------------------------------------------------------------- 트러블슈팅 사례: 고치기 전 / 고친 후
elif args.exp == "cases":
    rows = []
    KNOBS = ("lift_time", "j3_k", "correct_pick", "drop_mm", "correct_place")
    for case in CASES:
        print(f"\n[case] {case['id']} {case['title']}")
        print(f"[case]   증상: {case['symptom']}")
        res = {}
        for phase in ("before", "after"):
            spec = case[phase]
            set_board(spec.get("board", "normal"))
            cname = spec["config"]
            if "limits" in spec:
                lim = {g: tuple(spec["limits"]) for g, _, _, _ in GRIPPERS[cname]}
            else:
                lim = {g: sc.cup_limits(spec["dp"], d, n, mode=args.limit_mode) for g, _, d, n in GRIPPERS[cname]}
            kw = {k: spec[k] for k in KNOBS if k in spec}
            r = trial(cname, spec["motion"], lim, tag=f"{case['id']}__{phase}", shot=f"{case['id']}/{phase}", **kw)
            statuses = [s.split(":")[1] for s in r.get("cup_status", "").split()]
            held = r["outcome"] in ("success", "slip")
            moved = "정상 (옮김)" if r["outcome"] == "success" else "옮겼지만 미끄러짐" if held else "실패 (떨어짐/못 잡음)"
            if spec.get("judge", "all") == "any":
                r["judgement"] = moved
            else:
                r["judgement"] = "불량 의심 (컵 일부 안 붙음)" if statuses and not all(x == "Closed" for x in statuses) else moved
            r.update(case=case["id"], phase=phase, board=spec.get("board", "normal"), dp_kpa=spec.get("dp", ""),
                     limits=str(spec.get("limits", "")), **{k: spec.get(k, "") for k in KNOBS}, judge=spec.get("judge", "all"))
            rows.append(r)
            res[phase] = r
            print(f"[case]   {'고치기 전' if phase == 'before' else '고친 후  '}: {cname} {spec['motion']} -> {r['outcome']:10s} "
                  f"{case['metric']}={r.get(case['metric'], '')} | 판정 {r['judgement']} | 컵 {r.get('cup_status', '')}")
        print(f"[case]   원인: {case['cause']}")
        print(f"[case]   조치: {case['fix']}")
        write_csv(rows, "cases.csv")
    (OUT / "cases.json").write_text(json.dumps(dict(cases=CASES, rows=rows), indent=2, ensure_ascii=False, default=str), encoding="utf-8")

# ---------------------------------------------------------------- 실험 1·2: 흡착 세기 x 동작 x 배치
else:
    dps = [float(v) for v in args.dp.split(",")]
    motions = args.motions.split(",")
    rows = []
    meta = dict(limit_mode=args.limit_mode, board_mass=args.board_mass, n_ring=sc.N_RING, ring_ratio=sc.RING_RATIO,
                board_variant=BOARD_VARIANT, dp=dps, motions=motions)
    (OUT / "meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")
    for cname in args.configs.split(","):
        cfg = sc.CONFIGS[cname]
        seal = all(sc.seal_ok(c, cfg.get("board", "normal")) for c in cfg["cups"] if c[0] not in cfg.get("disable", []))
        failed_shot = False
        for i, dp in enumerate(sorted(dps, reverse=True)):
            lim = {g: sc.cup_limits(dp, d, n, mode=args.limit_mode) for g, _, d, n in GRIPPERS[cname]}
            for motion in motions:
                t0 = time.time()
                r = trial(cname, motion, lim, image_hold=args.images and i == 0 and motion == motions[0],
                          image_fail=args.images and not failed_shot, tag=f"{cname}__{dp:g}__{motion.replace(':', '_')}")
                if r["outcome"] not in ("success", "slip"):
                    failed_shot = True
                r.update(dp_kpa=dp, seal_ok=seal, n_cups=len(cfg["cups"]) - len(cfg.get("disable", [])),
                         **{f"cup_{g.split('_')[-1]}_coax_N": round(v[0], 4) for g, v in lim.items()},
                         **{f"cup_{g.split('_')[-1]}_shear_N": round(v[1], 4) for g, v in lim.items()})
                rows.append(r)
                print(f"[sweep] {cname:16s} {dp:5.1f} kPa {motion:9s} -> {r['outcome']:12s} 미끄러짐 {r['max_slip_mm']:.4f} mm "
                      f"{r['max_yaw_slip_deg']:.3f} deg | {r.get('cup_status', '')} ({time.time() - t0:.1f} s)")
            write_csv(rows, "sweep.csv")          # 중간에 끊겨도 남게 매번 쓴다
if args.gui:                                       # 끝난 뒤에도 창을 열어 둔다 (닫으면 종료)
    print("[gui] 끝. 창을 닫으면 종료합니다")
    world.pause()
    while app.is_running():
        app.update()
app.close()
