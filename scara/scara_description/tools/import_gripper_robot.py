"""scara_gripper.urdf -> USD (Isaac Sim 5.1 URDF Importer) + 관절 게인 + Surface Gripper(부착점 2개).

실행: ~/isaacsim/python.sh ~/scara_description/tools/import_gripper_robot.py
결과: ~/scara_description/urdf/scara_gripper/scara_gripper.usd  (기존 scara_isaac 는 건드리지 않는다)

임포터 설정
- 고정 베이스 (URDF 의 world 링크 + 고정 관절도 그대로 둔다)
- 고정 관절 합치기 켬: tool_flange / vacuum_gripper 질량은 shaft 강체에 합쳐지고,
  suction_tip_a / suction_tip_b / suction_tcp 는 shaft 아래 Xform 프레임으로 남는다
- 드라이브: 위치(position). 강성·감쇠는 아래 GAINS 로 다시 쓴다
"""
import json
import math
from pathlib import Path

import sys
sys.stdout.reconfigure(line_buffering=True)   # app.close() 가 버퍼를 비우지 않고 끝내서 출력이 사라지는 것 방지
from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import omni.kit.commands  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension("isaacsim.asset.importer.urdf")
enable_extension("isaacsim.robot.surface_gripper")
app.update()

from isaacsim.asset.importer.urdf import _urdf  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdPhysics  # noqa: E402
from usd.schema.isaac import robot_schema  # noqa: E402

ROOT = Path("/home/rokey/scara_description")
URDF = ROOT / "urdf" / "scara_gripper.urdf"
DEST = ROOT / "urdf" / "scara_gripper" / "scara_gripper.usd"
GP = json.loads((ROOT / "gripper_params.json").read_text(encoding="utf-8"))
M_GRIP = GP["mass_kg"]
DEG = 180.0 / math.pi

# ---------------------------------------------------------------- Surface Gripper: 컵마다 하나 (SurfaceGripper_a, SurfaceGripper_b)
#   컵마다 따로 두면 컵별 흡착 상태를 읽을 수 있다 (부품 누락 판정). 힘 한계는 컵 크기별
#   흡착력 = 진공 60 kPa x 유효 면적 (지름 80 %), 전단 = 마찰 0.5 x 흡착력 (tools/suction_configs.cup_limits 와 같은 식)
sys.path.insert(0, str(ROOT / "tools"))
import suction_configs as sc  # noqa: E402

VACUUM_KPA = 60.0
SG = dict(max_grip_distance=0.001,   # m. 입술에서 이 거리 안에 물체가 있어야 붙는다. 칩 위 0.3 mm 로 내려가면 붙고,
                                     #    RP2040 이 빠진 자리(판 윗면, 입술에서 약 1.25 mm)는 안 붙는다 -> 누락 감지
          retry_interval=0.1,        # s. 닫기 명령 뒤 붙을 때까지 다시 시도하는 시간
          clearance_offset=0.0002)   # m. 광선 시작을 컵 입술보다 조금 앞으로 (자기 몸체를 맞히지 않게)
CUP_D = {n: c["diameter_mm"] for n, c in GP["cups"].items()}
AXIAL_ONLY = {"a"}                   # 흡착 방향만 잠그는 컵 (아래 부착점 설명 참고)


# ---------------------------------------------------------------- 관절 게인 (set_drives.py 와 같은 방식: 고유진동수 f, 임계 감쇠)
def rot_gains(I, f_hz, zeta=1.0):           # 회전: USD 는 '도' 단위
    k = I * (2 * math.pi * f_hz) ** 2
    return k / DEG, 2 * zeta * math.sqrt(k * I) / DEG


def lin_gains(m, k):                        # 직선: N/m, N·s/m
    return k, 2 * math.sqrt(k * m)


I_J4 = 2.29e-5 + GP["inertia_at_com_kgm2"]["izz"]          # 샤프트 + 그리퍼 (근사)
GAINS = {   # 관절: (종류, 강성, 감쇠, 최대 힘/토크)
    "joint1": ("angular", *rot_gains(0.90 + M_GRIP * 0.35 ** 2, 8.0), 100.0),
    "joint2": ("angular", *rot_gains(0.075 + M_GRIP * 0.13 ** 2, 8.0), 60.0),
    "joint3": ("linear", *lin_gains(0.349 + M_GRIP, 20000.0), 200.0),  # 5000 이면 중력 처짐 0.8 mm -> 1 mm 보드에 너무 크다 (20000: 약 0.2 mm)
    "joint4": ("angular", *rot_gains(I_J4, 20.0), 10.0),     # 보드 각도를 맞추는 축이라 더 단단하게
}

# ---------------------------------------------------------------- 1) URDF 임포트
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
cfg.set_default_drive_type(1)                 # 1 = position
cfg.set_make_default_prim(True)
cfg.set_create_physics_scene(False)
cfg.set_parse_mimic(False)

DEST.parent.mkdir(parents=True, exist_ok=True)
ok, prim_path = omni.kit.commands.execute("URDFParseAndImportFile", urdf_path=str(URDF), import_config=cfg,
                                          dest_path=str(DEST))
print(f"[import] {ok} {prim_path} -> {DEST}")

# ---------------------------------------------------------------- 2) 게인 + Surface Gripper 를 루트 레이어에 기록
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


def find(name):
    for p in Usd.PrimRange(root):
        if p.GetName() == name:
            return p
    raise RuntimeError(f"{name} 프레임을 못 찾았다 (임포트 결과 트리를 확인)")


def rigid_ancestor(p):
    q = p
    while q and q != root:
        if q.HasAPI(UsdPhysics.RigidBodyAPI):
            return q
        q = q.GetParent()
    raise RuntimeError(f"{p.GetPath()} 위에 강체가 없다")


xc = UsdGeom.XformCache()
DOWN = Gf.Quatf(math.sqrt(0.5), 0.0, math.sqrt(0.5), 0.0)   # y 축 +90 deg: 관절 +x(흡착 방향) -> 몸체 -z
for tip in ("suction_tip_a", "suction_tip_b"):
    tp = find(tip)
    body = rigid_ancestor(tp)
    rel = xc.GetLocalToWorldTransform(tp) * xc.GetLocalToWorldTransform(body).GetInverse()
    pos = rel.ExtractTranslation()
    jp = body.GetPath().AppendChild(f"attach_{tip[-1]}")
    j = UsdPhysics.Joint.Define(st, jp)                       # D6 (일반 관절). body1 은 Surface Gripper 가 잡을 때 채운다
    robot_schema.ApplyAttachmentPointAPI(j.GetPrim())
    j.GetPrim().GetAttribute(robot_schema.Attributes.FORWARD_AXIS.name).Set(UsdPhysics.Tokens.x)
    j.GetPrim().GetAttribute(robot_schema.Attributes.CLEARANCE_OFFSET.name).Set(SG["clearance_offset"])
    # 컵 B: 6 자유도 모두 잠금 (보드 자세를 잡는다). 컵 A: 흡착 방향(관절 x)만 잠금.
    #   둘 다 6 방향을 잠그면 과잉 구속이라 두 부착이 서로 버티고, 다시 붙을 때 보드를 입술 쪽으로 끌어당겨 더 어긋난다.
    #   그래서 작은 컵 A 가 들고 있는 중 끊겼다 붙기를 반복했고, 놓기와 겹치면 보드가 따라 올라갔다 (2026-12-04 셀에서 확인).
    #   컵 A 를 축방향만 잠그니 1·2 배속 60 s 에서 끊김 0 (experiments/20261204_082715_cell_release_fix)
    dofs = ("transX",) if tip[-1] in AXIAL_ONLY else ("rotX", "rotY", "rotZ", "transX", "transY", "transZ")
    for dof in dofs:                                                        # low > high = 잠금
        lim = UsdPhysics.LimitAPI.Apply(j.GetPrim(), dof)
        lim.CreateLowAttr().Set(1.0)
        lim.CreateHighAttr().Set(-1.0)
    j.CreateBody0Rel().SetTargets([body.GetPath()])
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*pos))
    j.CreateLocalRot0Attr().Set(DOWN)
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
    j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    j.CreateExcludeFromArticulationAttr().Set(True)
    cup = tip[-1]
    # 컵마다 한계 = 두 컵 흡착력의 합 (VacuumGripper.set_vacuum(share=True) 와 같음). 강체 부착점은 하중을 고르게
    # 나누지 못해서, 컵별 한계로 두면 작은 컵이 들고 있는 중에 끊겼다 다시 붙고 놓기와 겹치면 보드가 따라 올라간다
    coax = sum(sc.cup_limits(VACUUM_KPA, d_, mode="total")[0] for d_ in CUP_D.values())
    shear = sum(sc.cup_limits(VACUUM_KPA, d_, mode="total")[1] for d_ in CUP_D.values())
    sg = robot_schema.CreateSurfaceGripper(st, str(rp.AppendPath(f"SurfaceGripper_{cup}")))
    sg.GetAttribute(robot_schema.Attributes.MAX_GRIP_DISTANCE.name).Set(SG["max_grip_distance"])
    sg.GetAttribute(robot_schema.Attributes.COAXIAL_FORCE_LIMIT.name).Set(float(coax))
    sg.GetAttribute(robot_schema.Attributes.SHEAR_FORCE_LIMIT.name).Set(float(shear))
    sg.GetAttribute(robot_schema.Attributes.RETRY_INTERVAL.name).Set(SG["retry_interval"])
    sg.GetRelationship(robot_schema.Relations.ATTACHMENT_POINTS.name).SetTargets([jp])
    print(f"[gripper] SurfaceGripper_{cup}: 부착점 {jp} (강체 {body.GetName()}, 잠금 {'축방향만' if cup in AXIAL_ONLY else '6방향'}), 컵 Ø{CUP_D[cup]:g}, "
          f"한계 {coax:.2f} N / {shear:.2f} N ({VACUUM_KPA:g} kPa)")

# 그리퍼 색: gripper_style.json -> UsdPreviewSurface. 임포터가 메시를 인스턴스로 묶고 흰 기본 재질을 넣어서
#   URDF 의 색이 안 나온다 -> 인스턴스를 풀고 묶음(frame / compliance / cups)마다 재질을 덮어 씌운다
from pxr import Sdf, UsdShade  # noqa: E402

STYLE = json.loads((ROOT / "gripper_style.json").read_text(encoding="utf-8"))
vis = st.GetPrimAtPath(rp.AppendPath("vacuum_gripper/visuals"))
vis.SetInstanceable(False)
for g, sty in STYLE.items():
    mp = rp.AppendPath(f"Looks/gripper_{g}")
    mtl = UsdShade.Material.Define(st, mp)
    sh = UsdShade.Shader.Define(st, mp.AppendChild("shader"))
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*sty["color"]))
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(sty.get("metallic", 0.0)))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(sty.get("roughness", 0.5)))
    mtl.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    target = vis.GetChild(f"gripper_{g}")
    if not target:
        print(f"[style] {g}: 메시가 없다 (건너뜀)")
        continue
    for p_ in Usd.PrimRange(target):                  # 메시마다 직접 묶는다 (안쪽 기본 재질보다 우선)
        if p_.IsA(UsdGeom.Mesh):
            UsdShade.MaterialBindingAPI.Apply(p_).Bind(mtl, UsdShade.Tokens.strongerThanDescendants)
    print(f"[style] {g}: 색 {sty['color']}")

# 확인용: 그리퍼 강체 질량 (URDF 근사값이 들어갔는지)
vg = find("vacuum_gripper")
m_attr = vg.GetAttribute("physics:mass")
print(f"[mass] vacuum_gripper 강체 질량 {m_attr.Get() if m_attr else '없음'} kg (URDF 근사값 {M_GRIP})")
st.GetRootLayer().Save()
print(f"[done] 저장: {DEST}")
app.close()
