"""robot/scara_dual_gripper.urdf (v4) -> USD (Isaac Sim 5.1 URDF Importer) + 관절 게인 + Surface Gripper 4 개 (모듈 A/B x 컵 a/b)

실행: ~/isaacsim/python.sh ~/scara_cell/tools/import_dual_gripper_robot.py
결과: ~/scara_cell/robot/scara_dual_gripper/scara_dual_gripper.usd
그리퍼 세션의 tools/import_gripper_robot.py 와 같은 방식 (그 파일과 scara_gripper.usd 는 건드리지 않는다).
  - 링크마다 강체 (그리퍼 세션 USD 와 같이 고정 관절로 이어진다). 그리퍼 관절: lift_a, lift_b (0 = 내림), mod_a_rot, mod_b_rot
  - Surface Gripper: SurfaceGripper_<모듈><컵>  (예: SurfaceGripper_Aa = 모듈 A 컵 a(RP2040))
"""
import json
import math
import os
import sys
from pathlib import Path

sys.stdout.reconfigure(line_buffering=True)
from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import omni.kit.commands  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension("isaacsim.asset.importer.urdf")
enable_extension("isaacsim.robot.surface_gripper")
app.update()

from isaacsim.asset.importer.urdf import _urdf  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade  # noqa: E402
from usd.schema.isaac import robot_schema  # noqa: E402

CELL = Path(__file__).resolve().parents[1]
GROOT = Path(os.environ.get("SCARA_DESC_DIR", CELL.parent / "scara_description"))
URDF = CELL / "robot" / "scara_dual_gripper.urdf"
DEST = CELL / "robot" / "scara_dual_gripper" / "scara_dual_gripper.usd"
GP = json.loads((GROOT / "gripper_params.json").read_text(encoding="utf-8"))
DP = json.loads((CELL / "robot" / "dual_gripper_params.json").read_text(encoding="utf-8"))
D = DP["design"]
DEG = 180.0 / math.pi
sys.path.insert(0, str(GROOT / "tools"))
import suction_configs as sc  # noqa: E402

VACUUM_KPA = 60.0
SG = dict(max_grip_distance=0.001, retry_interval=0.1, clearance_offset=0.0002)   # 그리퍼 세션 값과 같게
CUP_D = dict(D.get("cup_d_mm") or {n: c["diameter_mm"] for n, c in GP["cups"].items()})   # 2모듈 그리퍼 설계값 (컵 A Ø5)


def rot_gains(I, f_hz, zeta=1.0):          # 회전: USD 는 '도' 단위
    k = I * (2 * math.pi * f_hz) ** 2
    return k / DEG, 2 * zeta * math.sqrt(k * I) / DEG


def lin_gains(m, k):
    return k, 2 * math.sqrt(k * m)


# ---- 질량·관성 (근사) ----
m_mod = D["head_mass"] + D["rotor"]["mass"] + D["lift"]["mass"]          # 모듈 하나 (헤드 + 회전부 + 승강부)
m_tool = DP["mass_tool_kg"]
half = DP["pitch_m"] / 2
bx = DP["pitch_m"] + 2 * D["bracket"]["overhang"]
I_J4 = 2.29e-5 + D["bracket"]["mass"] * bx ** 2 / 12 + 2 * (D["guide"]["mass"] + m_mod) * half ** 2 + 2 * 6e-6
I_rot = D["head_inertia"][2] + D["rotor"]["mass"] * D["rotor"]["r"] ** 2 / 2 + 1.0e-6   # 헤드 + 회전부 + 든 보드 (근사)
m_lift = D["head_mass"] + D["rotor"]["mass"] + D["lift"]["mass"] + 0.005                # 승강하는 질량 (+ 보드)
GAINS = {   # 관절: (종류, 강성, 감쇠, 최대 힘/토크)
    "joint1": ("angular", *rot_gains(0.90 + m_tool * 0.35 ** 2, 8.0), 100.0),
    "joint2": ("angular", *rot_gains(0.075 + m_tool * 0.13 ** 2, 8.0), 60.0),
    "joint3": ("linear", *lin_gains(0.349 + m_tool, 20000.0), 200.0),
    "joint4": ("angular", *rot_gains(I_J4, 20.0), 10.0),
    "lift_a": ("linear", *lin_gains(m_lift, m_lift * (2 * math.pi * 20.0) ** 2), D["lift"]["effort"]),
    "lift_b": ("linear", *lin_gains(m_lift, m_lift * (2 * math.pi * 20.0) ** 2), D["lift"]["effort"]),
    "mod_a_rot": ("angular", *rot_gains(I_rot, 20.0), D["rot"]["effort"]),
    "mod_b_rot": ("angular", *rot_gains(I_rot, 20.0), D["rot"]["effort"]),
}

cfg = _urdf.ImportConfig()
cfg.set_merge_fixed_joints(True)
cfg.set_fix_base(True)
cfg.set_import_inertia_tensor(True)
cfg.set_self_collision(False)
cfg.set_convex_decomp(False)
cfg.set_collision_from_visuals(False)
cfg.set_replace_cylinders_with_capsules(False)
cfg.set_distance_scale(1.0)
cfg.set_density(0.0)
cfg.set_default_drive_type(1)
cfg.set_make_default_prim(True)
cfg.set_create_physics_scene(False)
cfg.set_parse_mimic(False)

DEST.parent.mkdir(parents=True, exist_ok=True)
ok, prim_path = omni.kit.commands.execute("URDFParseAndImportFile", urdf_path=str(URDF), import_config=cfg, dest_path=str(DEST))
print(f"[import] {ok} {prim_path} -> {DEST}")

st = Usd.Stage.Open(str(DEST))
st.SetEditTarget(st.GetRootLayer())
root = st.GetDefaultPrim()
rp = root.GetPath()

for name, (kind, k, c, fmax) in GAINS.items():
    j = st.GetPrimAtPath(rp.AppendPath(f"joints/{name}"))
    assert j, f"관절 {name} 이 없다"
    d = UsdPhysics.DriveAPI.Apply(j, kind)
    d.CreateTypeAttr().Set("force")
    d.CreateStiffnessAttr().Set(float(k))
    d.CreateDampingAttr().Set(float(c))
    d.CreateMaxForceAttr().Set(float(fmax))
    d.CreateTargetPositionAttr().Set(0.0)
    print(f"[drive] {name}: stiffness {k:.4g}, damping {c:.4g}, maxForce {fmax:g}")
UsdPhysics.PrismaticJoint(st.GetPrimAtPath(rp.AppendPath("joints/joint3"))).CreateUpperLimitAttr().Set(0.150)
print(f"[mass] 도구 전체 약 {m_tool:.3f} kg, J4 관성 약 {I_J4:.2e} kg m^2")


def find(name):
    for p in Usd.PrimRange(root):
        if p.GetName() == name:
            return p
    raise RuntimeError(f"{name} 프레임을 못 찾았다")


def rigid_ancestor(p):
    q = p
    while q and q != root:
        if q.HasAPI(UsdPhysics.RigidBodyAPI):
            return q
        q = q.GetParent()
    raise RuntimeError(f"{p.GetPath()} 위에 강체가 없다")


xc = UsdGeom.XformCache()
DOWN = Gf.Quatf(math.sqrt(0.5), 0.0, math.sqrt(0.5), 0.0)   # y 축 +90 deg: 관절 +x(흡착 방향) -> 몸체 -z
for mod in ("a", "b"):
    for cup in ("a", "b"):
        tp = find(f"mod_{mod}_tip_{cup}")
        body = rigid_ancestor(tp)
        rel = xc.GetLocalToWorldTransform(tp) * xc.GetLocalToWorldTransform(body).GetInverse()
        pos = rel.ExtractTranslation()
        jp = body.GetPath().AppendChild(f"attach_{mod}{cup}")
        j = UsdPhysics.Joint.Define(st, jp)
        robot_schema.ApplyAttachmentPointAPI(j.GetPrim())
        j.GetPrim().GetAttribute(robot_schema.Attributes.FORWARD_AXIS.name).Set(UsdPhysics.Tokens.x)
        j.GetPrim().GetAttribute(robot_schema.Attributes.CLEARANCE_OFFSET.name).Set(SG["clearance_offset"])
        # 그리퍼 세션 수정과 같게 (2026-12-04): 컵 a 는 흡착 방향만 잠근다. 두 컵 모두 6 방향이면 과잉 구속이라
        # 하중이 한 컵에 몰려 작은 컵 a 가 끊겼다 붙기를 반복하고, 그때 진공을 끄면 보드가 따라 올라갔다
        for dof in (("transX",) if cup == "a" else ("rotX", "rotY", "rotZ", "transX", "transY", "transZ")):
            lim = UsdPhysics.LimitAPI.Apply(j.GetPrim(), dof)
            lim.CreateLowAttr().Set(1.0)
            lim.CreateHighAttr().Set(-1.0)
        j.CreateBody0Rel().SetTargets([body.GetPath()])
        j.CreateLocalPos0Attr().Set(Gf.Vec3f(*pos))
        j.CreateLocalRot0Attr().Set(DOWN)
        j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
        j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        j.CreateExcludeFromArticulationAttr().Set(True)
        coax = sum(sc.cup_limits(VACUUM_KPA, d_, mode="total")[0] for d_ in CUP_D.values())   # 컵마다 두 컵 흡착력의 합 (그리퍼 세션 share=True 와 같음)
        shear = sum(sc.cup_limits(VACUUM_KPA, d_, mode="total")[1] for d_ in CUP_D.values())
        sg = robot_schema.CreateSurfaceGripper(st, str(rp.AppendPath(f"SurfaceGripper_{mod.upper()}{cup}")))
        sg.GetAttribute(robot_schema.Attributes.MAX_GRIP_DISTANCE.name).Set(SG["max_grip_distance"])
        sg.GetAttribute(robot_schema.Attributes.COAXIAL_FORCE_LIMIT.name).Set(float(coax))
        sg.GetAttribute(robot_schema.Attributes.SHEAR_FORCE_LIMIT.name).Set(float(shear))
        sg.GetAttribute(robot_schema.Attributes.RETRY_INTERVAL.name).Set(SG["retry_interval"])
        sg.GetRelationship(robot_schema.Relations.ATTACHMENT_POINTS.name).SetTargets([jp])
        print(f"[gripper] SurfaceGripper_{mod.upper()}{cup}: 부착점 {jp} (강체 {body.GetName()}), 위치 {tuple(round(v, 4) for v in pos)}, "
              f"컵 Ø{CUP_D[cup]:g}, 한계 {coax:.2f} N / {shear:.2f} N")

# ---- 색: 임포터가 흰 기본 재질을 넣어서 URDF 색이 안 나온다 -> 인스턴스를 풀고 재질을 덮어 씌운다 ----
STYLE = json.loads((GROOT / "gripper_style.json").read_text(encoding="utf-8"))
EXTRA = {"rotor_a": (0.20, 0.45, 0.65), "rotor_b": (0.65, 0.30, 0.20), "bracket": (0.30, 0.33, 0.36),
         "carriage": (0.85, 0.55, 0.15)}


def material(name, color, metallic=0.3, rough=0.5):
    mp = rp.AppendPath(f"Looks/{name}")
    mtl = UsdShade.Material.Define(st, mp)
    sh = UsdShade.Shader.Define(st, mp.AppendChild("shader"))
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(rough))
    mtl.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mtl


mats = {f"gripper_{g}": material(f"gripper_{g}", s["color"], s.get("metallic", 0.0), s.get("roughness", 0.5)) for g, s in STYLE.items()}
mats.update({k: material(k, c) for k, c in EXTRA.items()})
for p in list(Usd.PrimRange(root)):
    if p.GetName() == "visuals":
        p.SetInstanceable(False)
bound = []
HEAD_KEYS = {0: None, 1: "gripper_frame", 2: "gripper_compliance", 3: "gripper_compliance", 4: "gripper_compliance", 5: "gripper_frame", 6: "gripper_cups", 7: "gripper_cups"}
for p in Usd.PrimRange(root):
    if not p.IsA(UsdGeom.Gprim) or "visuals" not in str(p.GetPath()):
        continue
    path = str(p.GetPath())
    vis = next((x for x in path.split("/") if x.startswith("mesh_")), "mesh_0")
    k = int(vis.split("_")[1])
    if "dual_bracket" in path:
        key = "bracket" if k == 0 else "carriage"                 # 판 / 승강 안내 블록
    elif "mod_a_head" in path or "mod_b_head" in path:
        key = HEAD_KEYS.get(k) or ("rotor_a" if "mod_a_head" in path else "rotor_b")
    else:
        continue
    UsdShade.MaterialBindingAPI.Apply(p).Bind(mats[key], UsdShade.Tokens.strongerThanDescendants)
    bound.append((path.replace(str(rp), ""), key))
for b in bound:
    print("[style]", b)
st.GetRootLayer().Save()
print(f"[done] 저장: {DEST}")
app.close()
