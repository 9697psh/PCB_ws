"""[Pico W 셀] 에셋 만들기 (처음 한 번, 또는 에셋을 바꿨을 때만 실행)

만드는 것 (모두 이 폴더의 assets/ 아래):
    1) picow_tray/picow_tray.usd      트레이 (STEP -> USD, m 단위, 강체 + 상자 충돌 + 포켓 좌표 10개)
    2) picow/picow.usd                Pico W 보드 (기존 변환본 복사, 강체 + 상자 충돌)
    3) m0609/m0609.usd                M0609 팔만 (URDF -> USD, 그리퍼 없음)
    4) m0609_suction/m0609_suction.usd  M0609 + UR10 흡착 그리퍼 (SurfaceGripper 포함)
       m0609_suction/m0609_suction.urdf Lula IK 용 URDF (흡착 끝 프레임 suction_tcp 추가)
       m0609_suction/m0609_suction_description.yaml  Lula IK 용 로봇 설명

실행 (새 터미널, ros_set 하지 말 것):
    cd ~/pcb_ws/isaac/picow_cell
    isaac_python build_assets.py

다음 단계: isaac_python build_scene.py  (씬 조립)
"""

import asyncio
import math
import shutil
import os
import sys
from pathlib import Path

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저). 파일만 만들므로 화면 없이
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True})

from isaacsim.core.utils.extensions import enable_extension

enable_extension("omni.kit.converter.hoops_core")      # STEP 을 읽는 CAD 변환기
enable_extension("isaacsim.asset.importer.urdf")       # URDF 임포터
simulation_app.update()

import omni.kit.commands
import omni.usd
from isaacsim.storage.native import get_assets_root_path
from omni.kit.converter.hoops_core import HoopsOptions, get_instance
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

# ------------------------------------------------------------
# 경로
# ------------------------------------------------------------
CELL_DIR = Path(__file__).resolve().parent                              # ~/pcb_ws/isaac/picow_cell
ASSETS = CELL_DIR / "assets"
# 수업에서 쓰던 M0609 폴더 (로봇 URDF / 메시, Pico W 원본). 프로젝트로 옮기지 않고 원래 자리를 쓴다
M0609_DIR = Path(os.environ.get("M0609_DIR", Path.home() / "cobot3_ws/isaacpjt/M0609"))

TRAY_STEP = Path.home() / "cobotD1_ws/src/basic/yonghyeon/assets/picoW_tray.step"
PICOW_SRC_USD = M0609_DIR / "props/picow/picow.usd"                     # convert_picow_step.py 가 만든 파일 (mm)
M0609_URDF = M0609_DIR / "robot/m0609/urdf/m0609.urdf"

TRAY_RAW_USD = ASSETS / "picow_tray/picow_tray_raw.usd"                 # 변환기 출력 그대로 (mm)
TRAY_USD = ASSETS / "picow_tray/picow_tray.usd"                         # 씬에서 쓰는 파일 (m)
PICOW_RAW_USD = ASSETS / "picow/picow_raw.usd"
PICOW_USD = ASSETS / "picow/picow.usd"
M0609_USD = ASSETS / "m0609/m0609.usd"
M0609_CLEAN_URDF = ASSETS / "m0609/m0609_nocable.urdf"                  # 받침 케이블/커넥터를 뺀 URDF (build_m0609 가 만든다)
ROBOT_USD = ASSETS / "m0609_suction/m0609_suction.usd"
ROBOT_URDF = ASSETS / "m0609_suction/m0609_suction.urdf"
ROBOT_DESCRIPTION = ASSETS / "m0609_suction/m0609_suction_description.yaml"

ISAAC_ASSETS = get_assets_root_path()                                   # Isaac Sim 기본 에셋 서버 주소
GRIPPER_USD = ISAAC_ASSETS + "/Isaac/Robots/UniversalRobots/ur10/grippers/short_gripper.usd"

# ------------------------------------------------------------
# 트레이 치수 (picoW_tray.step 에서 읽은 값, m)
#   144 x 120 x 5 mm 판에 24 x 54 mm, 깊이 1.5 mm 포켓이 5 열 x 2 행
# ------------------------------------------------------------
TRAY_SIZE = (0.144, 0.120, 0.005)
TRAY_FLOOR_T = 0.0035                    # 포켓 바닥 두께 (포켓 바닥면 높이)
TRAY_RIB = 0.004                         # 포켓 사이 벽 / 테두리 폭
POCKET_SIZE = (0.024, 0.054)             # 포켓 [x, y]
POCKET_COLS, POCKET_ROWS = 5, 2
TRAY_MASS = 0.08                         # kg (플라스틱 67 cm^3 정도)

# ------------------------------------------------------------
# Pico W 치수 (pick_place_picow.py 와 같은 값)
# ------------------------------------------------------------
BOARD_SIZE = (0.021, 0.051, 0.00097)     # PCB 판 [x, y, 두께] (m)
BOARD_MASS = 0.01                        # kg. 실제는 약 4 g 인데 너무 가벼우면 튀어서 10 g

# ------------------------------------------------------------
# 로봇 관절 구동 값 (위치 제어). USD 의 각도 단위는 deg 라서 N*m/rad 값에 pi/180 을 곱해 넣는다
# ------------------------------------------------------------
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
DRIVE_STIFFNESS = [40000.0, 40000.0, 40000.0, 8000.0, 8000.0, 8000.0]   # N*m/rad
DRIVE_DAMPING = [1600.0, 1600.0, 1600.0, 160.0, 160.0, 160.0]           # N*m*s/rad
SUCTION_TIP_OFFSET = 0.161               # 플랜지(link_6 원점)에서 흡착 컵 끝면까지 (m). short_gripper.usd 의 길이
#   (흡착 조인트는 0.1585 에 있다. 컵 끝면보다 2.5 mm 안쪽 -> 물체는 컵 끝면에 닿은 채로 붙는다)


def log(msg):
    print(f"[build_assets] {msg}", flush=True)


def new_stage(path):
    """m 단위, Z 가 위인 새 USD 파일"""
    path.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    return stage


def add_box_collider(stage, path, size, center, contact_offset=0.001):
    """보이지 않는 상자 충돌체 하나"""
    box = UsdGeom.Cube.Define(stage, path)
    box.CreateSizeAttr(1.0)
    box.AddTranslateOp().Set(Gf.Vec3d(*center))
    box.AddScaleOp().Set(Gf.Vec3f(*size))
    box.CreatePurposeAttr(UsdGeom.Tokens.guide)                  # 화면/카메라/라이다에 안 보임 (충돌은 그대로)
    UsdPhysics.CollisionAPI.Apply(box.GetPrim())
    col = PhysxSchema.PhysxCollisionAPI.Apply(box.GetPrim())
    col.CreateContactOffsetAttr(contact_offset)                  # 얇은 물체라 접촉 감지 거리를 작게
    col.CreateRestOffsetAttr(0.0)
    return box


def add_physics_material(stage, path, friction):
    mat = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr(friction)
    api.CreateDynamicFrictionAttr(friction)
    api.CreateRestitutionAttr(0.0)
    return mat


def add_color_material(stage, path, color, roughness=0.6):
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def world_range(stage, prim):
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    return Gf.Vec3d(r.GetMin()), Gf.Vec3d(r.GetMax())


# ============================================================
# 2. 트레이: STEP -> USD (mm) -> 씬용 USD (m, 강체, 충돌)
# ============================================================
def build_tray():
    if not TRAY_STEP.is_file():
        log(f"STEP 파일이 없습니다: {TRAY_STEP}")
        return False
    TRAY_RAW_USD.parent.mkdir(parents=True, exist_ok=True)
    options = {k: (str(v).lower() if isinstance(v, bool) else str(v)) for k, v in HoopsOptions().toArgs().items()}

    async def convert():
        _, status = await get_instance().create_converter_task(str(TRAY_STEP), str(TRAY_RAW_USD), options)
        return status

    status = asyncio.get_event_loop().run_until_complete(convert())
    if status.error_code != 0:
        log(f"트레이 변환 실패: {status.error_code} {status.error_msg}")
        return False

    raw = Usd.Stage.Open(str(TRAY_RAW_USD))
    mpu = UsdGeom.GetStageMetersPerUnit(raw)
    lo, hi = world_range(raw, raw.GetPseudoRoot())
    log(f"트레이 원본: 단위 {mpu} m, 크기 {[round((b - a) * mpu * 1000, 2) for a, b in zip(lo, hi)]} mm")

    stage = new_stage(TRAY_USD)
    root = UsdGeom.Xform.Define(stage, "/picow_tray")
    stage.SetDefaultPrim(root.GetPrim())
    Usd.ModelAPI(root.GetPrim()).SetKind("component")

    # 보이는 모델: 원점이 트레이 바닥면 가운데가 되도록 옮기고 m 로 줄인다
    visual = UsdGeom.Xform.Define(stage, "/picow_tray/visual")
    visual.GetPrim().GetReferences().AddReference("./" + TRAY_RAW_USD.name)
    cx, cy = (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2
    visual.AddTranslateOp().Set(Gf.Vec3d(-cx * mpu, -cy * mpu, -lo[2] * mpu))
    visual.AddScaleOp().Set(Gf.Vec3f(mpu, mpu, mpu))
    color = add_color_material(stage, "/picow_tray/Looks/tray_black", (0.03, 0.03, 0.035), roughness=0.45)
    UsdShade.MaterialBindingAPI.Apply(visual.GetPrim()).Bind(
        color, bindingStrength=UsdShade.Tokens.strongerThanDescendants
    )

    # 충돌: 바닥판 1개 + 포켓 벽(리브) 9개. 포켓 모양 그대로라 보드가 포켓 안에 들어간다
    sx, sy, sz = TRAY_SIZE
    rib_h = sz - TRAY_FLOOR_T
    rib_z = TRAY_FLOOR_T + rib_h / 2
    UsdGeom.Scope.Define(stage, "/picow_tray/collision")
    add_box_collider(stage, "/picow_tray/collision/floor", (sx, sy, TRAY_FLOOR_T), (0, 0, TRAY_FLOOR_T / 2))
    pitch_x = POCKET_SIZE[0] + TRAY_RIB
    pitch_y = POCKET_SIZE[1] + TRAY_RIB
    for i in range(POCKET_COLS + 1):                             # y 방향으로 긴 벽 6개
        x = -sx / 2 + TRAY_RIB / 2 + i * pitch_x
        add_box_collider(stage, f"/picow_tray/collision/rib_x{i}", (TRAY_RIB, sy, rib_h), (x, 0, rib_z))
    for j in range(POCKET_ROWS + 1):                             # x 방향으로 긴 벽 3개
        y = -sy / 2 + TRAY_RIB / 2 + j * pitch_y
        add_box_collider(stage, f"/picow_tray/collision/rib_y{j}", (sx, TRAY_RIB, rib_h), (0, y, rib_z))
    friction = add_physics_material(stage, "/picow_tray/Looks/tray_friction", 0.8)
    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath("/picow_tray/collision")).Bind(
        friction, materialPurpose="physics"
    )

    # 포켓 좌표: 포켓 바닥면 가운데 (보드를 놓을 자리). 이름 pocket_<행>_<열>
    UsdGeom.Xform.Define(stage, "/picow_tray/pockets")
    for j in range(POCKET_ROWS):
        for i in range(POCKET_COLS):
            x = -sx / 2 + TRAY_RIB + POCKET_SIZE[0] / 2 + i * pitch_x
            y = -sy / 2 + TRAY_RIB + POCKET_SIZE[1] / 2 + j * pitch_y
            UsdGeom.Xform.Define(stage, f"/picow_tray/pockets/pocket_{j}_{i}").AddTranslateOp().Set(
                Gf.Vec3d(x, y, TRAY_FLOOR_T)
            )

    # 강체 (탈부착: 씬에서 FixedJoint 로 AMR 에 잠그고, 조인트를 끄면 자유 물체)
    UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(TRAY_MASS)
    stage.Save()
    lo2, hi2 = world_range(stage, root.GetPrim())
    log(f"트레이 완료: {TRAY_USD}  범위 {[round(v, 4) for v in lo2]} ~ {[round(v, 4) for v in hi2]} m")
    return True


# ============================================================
# 3. Pico W: 기존 변환본(mm)을 복사해서 씬용 USD (m, 강체, 상자 충돌)
# ============================================================
def build_picow():
    if not PICOW_SRC_USD.is_file():
        log(f"Pico W USD 가 없습니다 (convert_picow_step.py 를 먼저 실행): {PICOW_SRC_USD}")
        return False
    PICOW_RAW_USD.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(PICOW_SRC_USD, PICOW_RAW_USD)

    stage = new_stage(PICOW_USD)
    root = UsdGeom.Xform.Define(stage, "/picow")
    stage.SetDefaultPrim(root.GetPrim())
    Usd.ModelAPI(root.GetPrim()).SetKind("component")

    # 원점 = PCB 판 가운데. PCB 판(이름 "Shapes") 범위로 배율과 위치를 맞춘다
    visual = UsdGeom.Xform.Define(stage, "/picow/visual")
    model = UsdGeom.Xform.Define(stage, "/picow/visual/model")
    model.GetPrim().GetReferences().AddReference("./" + PICOW_RAW_USD.name)
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    board = next((p for p in Usd.PrimRange(model.GetPrim()) if p.GetName() == "Shapes"), model.GetPrim())
    r = cache.ComputeRelativeBound(board, visual.GetPrim()).ComputeAlignedRange()
    lo, hi = Gf.Vec3d(r.GetMin()), Gf.Vec3d(r.GetMax())
    scale = BOARD_SIZE[0] / (hi[0] - lo[0])                      # mm 모델이면 0.001
    center = (lo + hi) / 2
    visual.AddTranslateOp().Set(Gf.Vec3d(*(-center * scale)))
    visual.AddScaleOp().Set(Gf.Vec3f(scale, scale, scale))

    UsdGeom.Scope.Define(stage, "/picow/collision")
    add_box_collider(stage, "/picow/collision/board", BOARD_SIZE, (0, 0, 0))
    friction = add_physics_material(stage, "/picow/Looks/board_friction", 1.0)
    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath("/picow/collision")).Bind(
        friction, materialPurpose="physics"
    )
    UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(BOARD_MASS)
    stage.Save()
    lo2, hi2 = world_range(stage, root.GetPrim())
    log(f"Pico W 완료: {PICOW_USD}  배율 {scale:g}, 크기 {[round((b - a) * 1000, 2) for a, b in zip(lo2, hi2)]} mm")
    return True


# ============================================================
# 4. M0609 팔: URDF -> USD (그리퍼 없음, 바닥 고정)
# ============================================================
def strip_base_cable(src, dst):
    """받침(MF0609_0_0.dae)에서 케이블+커넥터 덩어리를 지운 메시를 dst 에 쓴다.

    원본 메시는 받침 본체(삼각형 ~10k)와 케이블+커넥터(~650)가 서로 떨어진 두 덩어리다.
    정점을 이어 붙여 연결 성분을 나누고, 가장 큰 덩어리(본체)의 삼각형만 남긴다.
    """
    import re
    import numpy as np

    text = Path(src).read_text()
    pos = np.array(re.search(r'positions-array" count="\d+">([^<]*)<', text).group(1).split(), float).reshape(-1, 3)
    tri_m = re.search(r'(<triangles[^>]*count=")(\d+)("[^>]*>.*?<p>)([^<]*)(</p>)', text, re.S)
    idx = np.array(tri_m.group(4).split(), int)
    stride = len(re.findall(r'<input[^>]*offset=', tri_m.group(0)))
    corners = idx.reshape(-1, 3, stride)
    _, weld = np.unique(np.round(pos, 6), axis=0, return_inverse=True)
    tri = weld.ravel()[corners[:, :, 0]]

    parent = np.arange(tri.max() + 1)

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    for a, b, c in tri:
        for x, y in ((a, b), (b, c)):
            rx, ry = find(x), find(y)
            if rx != ry:
                parent[rx] = ry
    label = np.array([find(v) for v in tri[:, 0]])
    keep = label == np.bincount(label).argmax()
    new_p = " ".join(map(str, corners[keep].ravel()))
    text = text[: tri_m.start()] + tri_m.group(1) + str(int(keep.sum())) + tri_m.group(3) + new_p + tri_m.group(5) + text[tri_m.end():]
    Path(dst).write_text(text)
    return int((~keep).sum())


def make_clean_urdf():
    """m0609.urdf 의 받침 메시(시각/충돌)만 케이블 없는 사본으로 바꾼 URDF 를 만든다."""
    urdf = M0609_URDF.read_text(encoding="utf-8")
    mesh_dir = M0609_CLEAN_URDF.parent / "meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)
    for kind in ("m0609_white", "m0609_collision"):
        src = M0609_URDF.parent.parent / "meshes" / kind / "MF0609_0_0.dae"
        dst = mesh_dir / f"MF0609_0_0_{kind.split('_')[1]}.dae"
        removed = strip_base_cable(src, dst)
        log(f"받침 케이블 제거 ({kind}): 삼각형 {removed} 개 삭제 -> {dst.name}")
        urdf = urdf.replace(str(src), str(dst))
    M0609_CLEAN_URDF.write_text(urdf, encoding="utf-8")


def build_m0609():
    M0609_USD.parent.mkdir(parents=True, exist_ok=True)
    make_clean_urdf()
    _, cfg = omni.kit.commands.execute("URDFCreateImportConfig")
    cfg.merge_fixed_joints = False       # base, tool0 같은 빈 프레임도 남긴다
    cfg.fix_base = True                  # 바닥(받침대)에 고정
    cfg.import_inertia_tensor = True     # URDF 의 관성 값 사용
    cfg.convex_decomp = False
    cfg.self_collision = False
    cfg.distance_scale = 1.0             # 메시는 이미 m 단위 (convert_mesh_units.py)
    cfg.make_default_prim = True
    cfg.create_physics_scene = False
    omni.kit.commands.execute(
        "URDFParseAndImportFile", urdf_path=str(M0609_CLEAN_URDF), import_config=cfg, dest_path=str(M0609_USD)
    )
    stage = Usd.Stage.Open(str(M0609_USD))
    joints = [p.GetName() for p in stage.Traverse() if p.IsA(UsdPhysics.RevoluteJoint)]
    log(f"M0609 완료: {M0609_USD}  기본 prim {stage.GetDefaultPrim().GetPath()}, 회전 관절 {joints}")
    return joints == ARM_JOINTS


# ============================================================
# 5. M0609 + UR10 흡착 그리퍼
#   /m0609_suction                  M0609 (참조) - 관절 구동 값만 덮어쓴다
#   ├── suction_gripper             UR10 short_gripper.usd (참조). 강체 1개 + SurfaceGripper + 카메라
#   │   ├── SurfaceGripper          흡착 on/off (isaacsim.robot.surface_gripper)
#   │   └── suction_tcp             흡착 컵 끝 프레임 (z 가 흡착 방향)
#   └── joints/suction_gripper_joint  link_6 <-> suction_gripper 고정
# ============================================================
def build_robot():
    stage = new_stage(ROBOT_USD)
    root = UsdGeom.Xform.Define(stage, "/m0609_suction")
    stage.SetDefaultPrim(root.GetPrim())
    root.GetPrim().GetReferences().AddReference("../m0609/" + M0609_USD.name)

    # 관절 구동 값 (위치 제어)
    for name, k, d in zip(ARM_JOINTS, DRIVE_STIFFNESS, DRIVE_DAMPING):
        joint = stage.GetPrimAtPath(f"/m0609_suction/joints/{name}")
        drive = UsdPhysics.DriveAPI.Apply(joint, "angular")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(k * math.pi / 180.0)
        drive.CreateDampingAttr(d * math.pi / 180.0)

    # 그리퍼 위치: link_6 원점(플랜지)에, 그리퍼의 +X(흡착 방향)가 link_6 의 +Z 를 보도록
    link6 = stage.GetPrimAtPath("/m0609_suction/link_6")
    link6_world = UsdGeom.Xformable(link6).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    mount_rot = Gf.Rotation(Gf.Vec3d(0, 1, 0), -90.0)            # y 축으로 -90 deg: x -> z
    mount_mat = Gf.Matrix4d().SetRotate(mount_rot)
    gripper_world = mount_mat * link6_world                      # (USD 는 행 벡터: 왼쪽이 먼저 적용)

    gripper = UsdGeom.Xform.Define(stage, "/m0609_suction/suction_gripper")
    gripper.GetPrim().GetReferences().AddReference(GRIPPER_USD)
    gripper.ClearXformOpOrder()
    gripper.AddTranslateOp().Set(gripper_world.ExtractTranslation())
    gripper.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(gripper_world.ExtractRotationQuat())
    gripper.GetPrim().AddAppliedSchema("IsaacLinkAPI")

    q = mount_rot.GetQuat()
    joint = UsdPhysics.FixedJoint.Define(stage, "/m0609_suction/joints/suction_gripper_joint")
    joint.CreateBody0Rel().SetTargets([link6.GetPath()])
    joint.CreateBody1Rel().SetTargets([gripper.GetPath()])
    joint.CreateLocalPos0Attr(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalRot0Attr(Gf.Quatf(float(q.GetReal()), Gf.Vec3f(*q.GetImaginary())))
    joint.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))

    # 흡착 컵 끝 프레임 (그리퍼 좌표의 +X 끝). z 축이 흡착 방향이 되게 y 축으로 +90 deg
    tcp = UsdGeom.Xform.Define(stage, "/m0609_suction/suction_gripper/suction_tcp")
    tcp.AddTranslateOp().Set(Gf.Vec3d(SUCTION_TIP_OFFSET, 0, 0))
    tcp.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Rotation(Gf.Vec3d(0, 1, 0), 90.0).GetQuat())

    # 그리퍼에 달린 손전등(DiskLight)은 끈다 (창고 조명으로 충분, 카메라 영상에 영향)
    light = stage.GetPrimAtPath("/m0609_suction/suction_gripper/Lights")
    if light:
        UsdGeom.Imageable(light).CreateVisibilityAttr(UsdGeom.Tokens.invisible)
    stage.Save()

    # Lula IK 용 URDF: m0609.urdf 끝에 suction_tcp 링크를 붙인다 (link_6 의 +Z 로 SUCTION_TIP_OFFSET)
    urdf = M0609_URDF.read_text(encoding="utf-8").replace('<robot name="m0609"', '<robot name="m0609_suction"')
    tcp_xml = f"""		<link name="suction_tcp"/>
		<joint name="link_6-suction_tcp" type="fixed">
			<origin rpy="0 0 0" xyz="0 0 {SUCTION_TIP_OFFSET}"/>
			<parent link="link_6"/>
			<child link="suction_tcp"/>
		</joint>

</robot>"""
    head, _, _ = urdf.rpartition("</robot>")
    ROBOT_URDF.write_text(head.rstrip() + "\n" + tcp_xml + "\n", encoding="utf-8")

    # Lula 로봇 설명: 어떤 관절을 움직일지 (충돌 구는 넣지 않았다 -> IK 만 쓴다)
    ROBOT_DESCRIPTION.write_text(
        "# Lula(IK) 용 로봇 설명: m0609_suction.urdf 의 어떤 관절을 움직일지\n"
        "# (build_assets.py 가 만드는 파일. 충돌 구는 넣지 않았다 -> IK 만 쓴다)\n\n"
        "api_version: 1.0\n\n"
        "cspace:\n" + "".join(f"    - {name}\n" for name in ARM_JOINTS) +
        "default_q: [0.0, 0.0, 1.5708, 0.0, 1.5708, 0.0]\n\n"
        "acceleration_limits: [10, 10, 10, 10, 10, 10]\n\n"
        "jerk_limits: [10000, 10000, 10000, 10000, 10000, 10000]\n\n"
        "cspace_to_urdf_rules: []\n\n"
        "collision_spheres: []\n",
        encoding="utf-8",
    )

    check = Usd.Stage.Open(str(ROBOT_USD))
    sg = check.GetPrimAtPath("/m0609_suction/suction_gripper/SurfaceGripper")
    tip = UsdGeom.Xformable(check.GetPrimAtPath("/m0609_suction/suction_gripper/suction_tcp"))
    tip_pos = tip.ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
    flange = link6_world.ExtractTranslation()
    log(f"로봇 완료: {ROBOT_USD}")
    log(f"  SurfaceGripper: {sg.GetTypeName() if sg else '없음!'}")
    log(f"  플랜지 {[round(v, 4) for v in flange]}, 흡착 끝 {[round(v, 4) for v in tip_pos]} (관절 0 자세)")
    return bool(sg)


results = {}
for name, fn in [("tray", build_tray), ("picow", build_picow), ("m0609", build_m0609), ("robot", build_robot)]:
    try:
        results[name] = bool(fn())
    except Exception as e:                                       # 하나가 실패해도 나머지 결과는 보여 준다
        import traceback

        traceback.print_exc()
        results[name] = False
log(f"결과: {results}")
simulation_app.close()
sys.exit(0 if all(results.values()) else 1)
