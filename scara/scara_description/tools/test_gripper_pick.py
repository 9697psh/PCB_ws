"""흡착 그리퍼 검증: Pico W 를 집고 -> 들고 -> 빠르게 옮겨서 -> 각도 바꿔 놓는다. 숫자로 확인한다.

실행: ~/isaacsim/python.sh ~/scara_description/tools/test_gripper_pick.py [--image] [--move-time 0.4]
  --image      들고 있는 장면과 놓은 장면을 사진으로 저장 (렌더러를 켜서 느리다)
  --gif        전체 동작을 GIF 로 (약 15 fps, 20~30 s 더 걸린다)
  --out DIR    기록 폴더 (기본: experiments/<날짜_시각>_pick[_missing]). 명령·설정 사본·보고서·사진을 남긴다 (덮어쓰지 않음)
  --move-time  옮기는 시간 (s). 짧을수록 가속이 크다

IK 는 아직 없다: 관절 값으로 자세를 정하고, 그때의 suction_tcp 자리에 보드를 놓는다
(보드 -> TCP 변환은 gripper_params.json 의 board_to_tcp).
"""
import argparse
import json
import math
import sys
from pathlib import Path

sys.stdout.reconfigure(line_buffering=True)
ap = argparse.ArgumentParser()
ap.add_argument("--image", action="store_true")
ap.add_argument("--gui", action="store_true", help="Isaac Sim 창을 띄워서 본다 (물리 스텝마다 그려서 느리다. 결과는 같다)")
ap.add_argument("--missing-rp2040", action="store_true", help="RP2040 이 없는 보드 (컵별 판정이 partial 로 나오는지)")
ap.add_argument("--move-time", type=float, default=0.4)
ap.add_argument("--gif", action="store_true")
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
sys.path.insert(0, str(Path(__file__).resolve().parent))
from vacuum_gripper import VacuumGripper  # noqa: E402  (컵별 Surface Gripper 묶음)
from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics  # noqa: E402

ROOT = Path("/home/rokey/scara_description")
import hashlib  # noqa: E402
import shutil  # noqa: E402
import time as _time  # noqa: E402
OUTD = Path(args.out) if args.out else ROOT / "experiments" / f"{_time.strftime('%Y%m%d_%H%M%S')}_pick{'_missing' if args.missing_rp2040 else ''}"
OUTD.mkdir(parents=True, exist_ok=True)
(OUTD / "command.txt").write_text(" ".join(sys.argv) + "\n", encoding="utf-8")
shutil.copy(ROOT / "gripper_params.json", OUTD / "gripper_params.json")
(OUTD / "gripper_version.txt").write_text(
    hashlib.sha256((ROOT / "urdf/scara_gripper/scara_gripper.usd").read_bytes()).hexdigest() + "  scara_gripper.usd\n", encoding="utf-8")
print(f"[log] 기록 폴더 {OUTD}")
ROBOT_USD = ROOT / "urdf" / "scara_gripper" / "scara_gripper.usd"
PICO_USD = Path("/home/rokey/share/picow_cell_smt_20261201/assets/pcb/normal/PicoW_normal.usd")
GP = json.loads((ROOT / "gripper_params.json").read_text(encoding="utf-8"))
MID_Y = GP["board_to_tcp"]["tcp_xy_in_board_mm"][1] * 1e-3          # TCP 는 보드 (0, MID_Y)
TCP_Z_ABOVE_BOARD = GP["board_to_tcp"]["tcp_z_above_board_center_mm"] * 1e-3
DT = 1.0 / 240.0
TABLE_TOP = 0.020
GAP = 0.0003                                   # 내려갔을 때 컵 A 입술과 RP2040 윗면 사이 (m)
J3_UP = 0.020
PICK_Q = (0.40, 1.20)                          # (J1, J2) rad
PLACE_Q = (-0.40, -1.20)
PLACE_J4 = math.radians(90.0)                  # 놓을 때 보드를 90 deg 돌린다

# 창 모드: 그리기 주기를 물리 주기와 같게 -> world.step 한 번 = 물리 한 스텝 (창 없이 돌릴 때와 결과가 같다)
world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=DT if args.gui else 1.0 / 60.0)
stage = omni.usd.get_context().get_stage()
world.scene.add_default_ground_plane()
UsdLux.DomeLight.Define(stage, "/World/Dome").CreateIntensityAttr(1500)

robot_prim = stage.DefinePrim("/World/scara", "Xform")
robot_prim.GetReferences().AddReference(str(ROBOT_USD))


def tiny_contact(prim):
    api = PhysxSchema.PhysxCollisionAPI.Apply(prim)
    api.CreateContactOffsetAttr().Set(0.0005)
    api.CreateRestOffsetAttr().Set(0.0)


def table(path, xy):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.AddTranslateOp().Set(Gf.Vec3d(xy[0], xy[1], TABLE_TOP / 2))
    c.AddScaleOp().Set(Gf.Vec3f(0.12, 0.12, TABLE_TOP))
    c.CreateDisplayColorAttr().Set([Gf.Vec3f(0.35, 0.37, 0.40)])
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    tiny_contact(c.GetPrim())


def fk_xy(q1, q2):
    """샤프트 축 xy (URDF: 팔이 -x 로 뻗고 L1 0.22, L2 0.13)"""
    return (-0.22 * math.cos(q1) - 0.13 * math.cos(q1 + q2), -0.22 * math.sin(q1) - 0.13 * math.sin(q1 + q2))


table("/World/pick_table", fk_xy(*PICK_Q))
table("/World/place_table", fk_xy(*PLACE_Q))

# Pico W: 기존 에셋(강체 10 g, 판 충돌 상자) + RP2040 / RF 실드 충돌 상자 추가 (컵이 실제 부품 윗면을 맞히게)
board_prim = stage.DefinePrim("/World/picow", "Xform")
board_prim.GetReferences().AddReference(str(PICO_USD))
PARTS_COL = [("rp2040", (0.0, 1.55), (7.0, 7.0), 1.43), ("rf_shield", (0.0, -12.30), (12.0, 10.0), 2.18)]
if args.missing_rp2040:
    PARTS_COL = PARTS_COL[1:]
    for p_ in stage.Traverse():
        if p_.GetName().startswith("tn__RPI_RP2040"):
            UsdGeom.Imageable(p_).MakeInvisible()
for name, (cx, cy), (sx, sy), top in PARTS_COL:
    c = UsdGeom.Cube.Define(stage, f"/World/picow/collision/{name}")
    c.CreateSizeAttr(1.0)
    h = top - 0.48
    c.AddTranslateOp().Set(Gf.Vec3d(cx * 1e-3, cy * 1e-3, (0.48 + h / 2) * 1e-3))
    c.AddScaleOp().Set(Gf.Vec3f(sx * 1e-3, sy * 1e-3, h * 1e-3))
    c.CreatePurposeAttr().Set(UsdGeom.Tokens.guide)
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
for p in [stage.GetPrimAtPath("/World/picow/collision/board")] + [stage.GetPrimAtPath(f"/World/picow/collision/{n}") for n, *_ in PARTS_COL]:
    tiny_contact(p)

robot = world.scene.add(SingleArticulation("/World/scara", name="scara"))
board = SingleRigidPrim("/World/picow", name="picow")
tcp = SingleRigidPrim("/World/scara/suction_tcp", name="tcp")
tip_a = SingleRigidPrim("/World/scara/suction_tip_a", name="tip_a")
world.reset()
if args.gui:                                       # 집는 자리를 비스듬히 내려다보는 시점
    from isaacsim.core.utils.viewports import set_camera_view
    _px, _py = fk_xy(*PICK_Q)
    set_camera_view(eye=[_px + 0.30, _py - 0.35, 0.25], target=[_px, _py + 0.05, 0.03], camera_prim_path="/OmniverseKit_Persp")
gripper = VacuumGripper("/World/scara")
names = list(robot.dof_names)
print("[setup] 관절:", names)
J = {n: i for i, n in enumerate(names)}


def qvec(j1, j2, j3, j4):
    q = np.zeros(len(names))
    q[J["joint1"]], q[J["joint2"]], q[J["joint3"]], q[J["joint4"]] = j1, j2, j3, j4
    return q


ctrl = robot.get_articulation_controller()


def hold(q, sec, log=None):
    ctrl.apply_action(ArticulationAction(joint_positions=q))
    for _ in range(max(1, int(round(sec / DT)))):
        if args.gui and not app.is_running():       # 창을 닫으면 끝낸다
            sys.exit(0)
        world.step(render=args.gui)
        if GIF is not None:
            GIF.tick()
        if log is not None:
            log()


def move(q0, q1, sec, log=None):
    """5차 다항식 보간 (시작·끝 속도·가속 0)"""
    n = max(1, int(round(sec / DT)))
    for i in range(1, n + 1):
        t = i / n
        s = 10 * t ** 3 - 15 * t ** 4 + 6 * t ** 5
        ctrl.apply_action(ArticulationAction(joint_positions=q0 + (q1 - q0) * s))
        if args.gui and not app.is_running():       # 창을 닫으면 끝낸다
            sys.exit(0)
        world.step(render=args.gui)
        if GIF is not None:
            GIF.tick()
        if log is not None:
            log()


def yaw_of(q):          # isaacsim 쿼터니언은 (w, x, y, z)
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def board_in_tcp():
    """TCP 좌표에서 본 보드 중심 (m) 과 상대 yaw (rad)"""
    pt, qt = tcp.get_world_pose()
    pb, qb = board.get_world_pose()
    yt = yaw_of(qt)
    d = pb - pt
    c, s = math.cos(-yt), math.sin(-yt)
    return np.array([c * d[0] - s * d[1], s * d[0] + c * d[1], d[2]]), (yaw_of(qb) - yt + math.pi) % (2 * math.pi) - math.pi


def status():
    """("a:Closed b:Closed", 잡은 물체 목록)"""
    st_ = " ".join(f"{c}:{v}" for c, v in gripper.cup_status().items())
    objs_ = sorted({o for g in gripper.gripped().values() for o in g})
    return st_, objs_


class Gif:
    """고정 카메라로 일정 간격 프레임을 모아 GIF 로 (두 테이블이 다 보이는 시점)"""
    def __init__(self, every_s=1 / 15):
        import omni.replicator.core as rep
        self.rep, self.k, self.every, self.frames = rep, 0, max(1, int(round(every_s / DT))), []
        cam = rep.create.camera(position=(-0.52, -0.02, 0.20), look_at=(-0.20, 0.0, 0.03), focal_length=16.0, clipping_range=(0.005, 100.0))
        self.rp = rep.create.render_product(cam, (640, 480))
        self.ann = rep.AnnotatorRegistry.get_annotator("rgb")
        self.ann.attach([self.rp])

    def tick(self):
        self.k += 1
        if self.k % self.every:
            return
        self.rep.orchestrator.step(rt_subframes=4, pause_timeline=False, delta_time=0.0)
        self.frames.append(self.ann.get_data()[:, :, :3].copy())
        if not world.is_playing():
            world.play()

    def save(self, path):
        from PIL import Image
        if not self.frames:
            return
        ims = [Image.fromarray(f).quantize(colors=128) for f in self.frames]
        ims[0].save(path, save_all=True, append_images=ims[1:], duration=int(1000 * self.every * DT), loop=0)
        print(f"[gif] {path} ({len(ims)} 장)")


GIF = Gif() if args.gif else None


def shoot(name, target, offset=(0.16, -0.20, 0.10)):
    if not args.image:
        return
    import omni.replicator.core as rep
    cam = rep.create.camera(position=tuple(float(t + o) for t, o in zip(target, offset)), look_at=tuple(float(v) for v in target),
                             focal_length=18.0, clipping_range=(0.005, 100.0))   # 기본 근거리 클리핑 1 m 면 로봇이 잘린다
    rp = rep.create.render_product(cam, (1024, 768))
    ann = rep.AnnotatorRegistry.get_annotator("rgb")
    ann.attach([rp])
    for _ in range(12):
        rep.orchestrator.step(rt_subframes=8, pause_timeline=False, delta_time=0.0)   # 물리 시간은 그대로, 타임라인도 멈추지 않게
    img = ann.get_data()[:, :, :3]
    out = OUTD / f"{name}.png"
    try:
        from PIL import Image
        Image.fromarray(img).save(out)
    except ImportError:
        np.save(out.with_suffix(".npy"), img)
        out = out.with_suffix(".npy")
    ann.detach()
    rp.destroy()
    if not world.is_playing():
        world.play()
    print(f"[image] {out}")


report = {}

# ---- 1) 집는 자리 위에서 기다린 뒤, 그 TCP 자리에 보드를 놓는다
q_up = qvec(*PICK_Q, J3_UP, 0.0)
robot.set_joint_positions(q_up)
hold(q_up, 1.0)
gripper.off()
pt, qt = tcp.get_world_pose()
yb = yaw_of(qt) - math.pi / 2                       # 그리퍼 x = 보드 +y
c, s = math.cos(yb), math.sin(yb)
bx, by = pt[0] - (-s * MID_Y), pt[1] - (c * MID_Y)   # 보드 중심 = TCP - R(yb) (0, MID_Y)
bz = TABLE_TOP + 0.00048 + 0.0002
board.set_world_pose(np.array([bx, by, bz]), np.array([math.cos(yb / 2), 0, 0, math.sin(yb / 2)]))
hold(q_up, 0.5)
pb, _ = board.get_world_pose()
print(f"[pick] 보드 중심 {np.round(pb * 1000, 2)} mm, 보드 yaw {math.degrees(yb):.1f} deg")

# ---- 2) 내려가기: J3 처짐을 재서 보정 (컵 A 입술을 RP2040 윗면 GAP 위에 맞춘다)
chip_top = pb[2] + TCP_Z_ABOVE_BOARD
j3 = 0.124 - GP["tool_length_mm"] * 1e-3 - (chip_top + GAP)
q_dn = qvec(*PICK_Q, j3, 0.0)
move(q_up, q_dn, 0.4)
hold(q_dn, 0.3)
for _ in range(2):
    err = tip_a.get_world_pose()[0][2] - (chip_top + GAP)
    j3 += err
    q_dn = qvec(*PICK_Q, j3, 0.0)
    hold(q_dn, 0.3)
lip_gap = tip_a.get_world_pose()[0][2] - chip_top
print(f"[pick] J3 {j3 * 1000:.2f} mm, 컵 A 입술 - RP2040 윗면 = {lip_gap * 1000:.3f} mm")
report["lip_gap_mm"] = round(lip_gap * 1000, 3)

# ---- 3) 흡착
gripper.on()
hold(q_dn, 0.15)
st, objs = status()
print(f"[grip] 상태 {st}, 잡은 물체 {objs}")
report["grip_status"] = st
report["gripped"] = objs
report["grip_judge"] = gripper.judge("/World/picow")          # ok / partial(부품 누락 의심) / none
print(f"[grip] 컵별 판정 {report['grip_judge']}")
off0, yaw0 = board_in_tcp()

# ---- 4) 들어 올리기 -> 빠르게 옮기기 (J1, J2, J4 동시) -> 내려놓기
q_lift = qvec(*PICK_Q, J3_UP, 0.0)
move(q_dn, q_lift, 0.25)
hold(q_lift, 0.2)
off1, yaw1 = board_in_tcp()
print(f"[lift] 들었을 때 보드 위치 변화 {np.round((off1 - off0) * 1000, 3)} mm, yaw 변화 {math.degrees(yaw1 - yaw0):.3f} deg")
pt, _ = tcp.get_world_pose()
shoot("hold", pt + np.array([0, 0, -0.01]))

trace = {"pos": [], "dev": [], "dyaw": []}


def log_move():
    p, _ = tcp.get_world_pose()
    o, y = board_in_tcp()
    trace["pos"].append(p.copy())
    trace["dev"].append(np.linalg.norm(o - off0) * 1000)
    trace["dyaw"].append(abs(math.degrees(y - yaw0)))


q_place_up = qvec(*PLACE_Q, J3_UP, PLACE_J4)
move(q_lift, q_place_up, args.move_time, log_move)
hold(q_place_up, 0.3, log_move)
P = np.array(trace["pos"])
V = np.diff(P, axis=0) / DT
A = np.diff(V, axis=0) / DT
st_after, _ = status()
report.update(move_time_s=args.move_time, tcp_peak_speed_mps=round(float(np.linalg.norm(V, axis=1).max()), 3),
              tcp_peak_acc_g=round(float(np.linalg.norm(A[:, :2], axis=1).max() / 9.81), 2),
              board_max_slip_mm=round(float(max(trace["dev"])), 3), board_max_yaw_slip_deg=round(float(max(trace["dyaw"])), 3),
              status_after_move=st_after)
print(f"[move] {args.move_time} s, TCP 최고 속도 {report['tcp_peak_speed_mps']} m/s, 최고 수평 가속 {report['tcp_peak_acc_g']} g")
print(f"[move] 보드 미끄러짐 최대 {report['board_max_slip_mm']} mm, yaw {report['board_max_yaw_slip_deg']} deg, 상태 {st_after}")

pt, qt = tcp.get_world_pose()
# 놓는 높이: 보드 아랫면을 테이블 위 DROP 에 맞춘다. 처짐 때문에 눌러 넣으면 놓는 순간 접촉이 보드를 튕겨 낸다 -> 재서 보정
DROP = 0.0003
pb, _ = board.get_world_pose()
j3p = J3_UP + (pb[2] - 0.00048) - (TABLE_TOP + DROP)        # 지금(J3_UP) 보드 아랫면에서 목표까지 내려갈 거리 (J3 + 가 아래)
q_place = qvec(*PLACE_Q, j3p, PLACE_J4)
move(q_place_up, q_place, 0.4)
hold(q_place, 0.3)
for _ in range(2):
    err = (board.get_world_pose()[0][2] - 0.00048) - (TABLE_TOP + DROP)
    j3p += err
    q_place = qvec(*PLACE_Q, j3p, PLACE_J4)
    hold(q_place, 0.3)
drop = (board.get_world_pose()[0][2] - 0.00048) - TABLE_TOP
report["place_drop_mm"] = round(float(drop) * 1000, 3)
print(f"[place] 놓기 직전 보드 아랫면 - 테이블 = {drop * 1000:.3f} mm")
pt, qt = tcp.get_world_pose()
yb = yaw_of(qt) - math.pi / 2
c, s = math.cos(yb), math.sin(yb)
expect = np.array([pt[0] + s * MID_Y, pt[1] - c * MID_Y])

# ---- 5) 놓기 (진공 끊기) -> 올라가기
p_a = tcp.get_world_pose()[0]
hold(q_place, DT)                                    # 한 스텝 위치 차이로 속도를 잰다 (작은 링크의 속도값은 믿기 어렵다)
v_rel = float(np.linalg.norm(tcp.get_world_pose()[0] - p_a) / DT * 1000)
qd = robot.get_joint_velocities()
print(f"[place] 진공 끊는 순간 관절 속도 {np.round(qd, 4)}")
report["tcp_speed_at_release_mmps"] = round(v_rel, 3)
print(f"[place] 진공 끊는 순간 TCP 속도 {v_rel:.3f} mm/s")
gripper.off()
hold(q_place, 0.2)
st_rel, objs_rel = status()
move(q_place, q_place_up, 0.3)
hold(q_place_up, 0.5)
pb, qb = board.get_world_pose()
xy_err = np.linalg.norm(pb[:2] - expect) * 1000
yaw_err = math.degrees((yaw_of(qb) - yb + math.pi) % (2 * math.pi) - math.pi)
report.update(release_status=st_rel, released_objects=objs_rel, place_xy_err_mm=round(float(xy_err), 3),
              place_yaw_err_deg=round(yaw_err, 3), board_z_after_mm=round(float(pb[2]) * 1000, 3))
print(f"[place] 놓은 뒤 상태 {st_rel} {objs_rel}, 보드 위치 오차 {xy_err:.3f} mm, yaw 오차 {yaw_err:.3f} deg, 보드 z {pb[2] * 1000:.2f} mm")
shoot("place", np.array([pb[0], pb[1], pb[2] + 0.01]), offset=(-0.14, 0.20, 0.10))   # 반대편에서 (기본 위치는 로봇 베이스 안)

(OUTD / "report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
if GIF is not None:
    GIF.save(OUTD / ("fail.gif" if report.get("grip_judge") != "ok" or report.get("place_xy_err_mm", 99) > 0.2 else "success.gif"))
print("[done]", json.dumps(report, ensure_ascii=False))
if args.gui:                                       # 끝난 뒤에도 창을 열어 둔다 (닫으면 종료)
    print("[gui] 끝. 창을 닫으면 종료합니다")
    world.pause()
    while app.is_running():
        app.update()
app.close()
