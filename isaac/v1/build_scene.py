"""[Pico W 셀] 씬 조립 -> scenes/picow_cell.usd

iw_hub nav2 예제 씬(창고 + iw_hub + ROS 그래프)을 그대로 깔고, 그 위에 셀을 얹는다.
예제 씬은 sublayer 로 불러오므로 prim 경로(/World/iw_hub_ROS 등)와 ROS 토픽이 예제와 똑같다.

    /World/iw_hub_ROS            (예제) AMR. /cmd_vel, /chassis/odom, /tf, 라이다 2개, /clock
      └── lift/tray_mount        트레이 거치대 (리프트에 붙음)
    /World/Tray, TrayMissing, TrayAssembleError, TrayBreak   정상 / 부품 누락 / 조립 불량 / 부품 파손 트레이 (강체).
                                 AMR 리프트 위 거치대 4 개에 앞에서 뒤로 한 줄 (cell_config.TRAYS)
    /World/Tray...Lock           트레이 잠금 (FixedJoint). physics:jointEnabled 를 끄면 분리 / 켜면 부착
    /World/M0609                 M0609 + UR10 흡착 그리퍼 (받침대 위)
    /World/Conveyor              일자 벨트 컨베이어 (Belt 에 표면 속도 = 물건이 실려 간다)
    /World/Parts/picow_XX        벨트 위 Pico W 보드
    /World/Cell                  받침대, 스토퍼, 검사 박스(InspectionBox: 상자 + Camera + 조명), AMR 정차 표시, 전체 보기 카메라

실행 (새 터미널, ros_set 하지 말 것. build_assets.py 를 먼저 한 번 실행):
    cd ~/pcb_ws/isaac/picow_cell
    isaac_python build_scene.py

배치 값은 cell_config.py 에 있다. 고친 뒤 이 파일을 다시 실행하면 씬이 새로 만들어진다.
"""

import os
import shutil
import sys
from pathlib import Path

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저). 파일만 만들므로 화면 없이
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True})

from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

import cell_config as cfg

ISAAC_ASSETS = get_assets_root_path()
SCENARIO_USD = ISAAC_ASSETS + cfg.SCENARIO_ASSET
CONVEYOR_USD = ISAAC_ASSETS + cfg.CONVEYOR_ASSET
ASSETS = cfg.CELL_DIR / "assets"
NAV_SRC_MAP = Path.home() / "IsaacSim-ros_workspaces/jazzy_ws/src/navigation/iw_hub_navigation/maps"


def log(msg):
    print(f"[build_scene] {msg}", flush=True)


for needed in [ASSETS / "picow_tray/picow_tray.usd", ASSETS / "picow/picow.usd",
               ASSETS / "m0609_suction/m0609_suction.usd"]:
    if not needed.is_file():
        log(f"에셋이 없습니다 (build_assets.py 를 먼저 실행): {needed}")
        simulation_app.close()
        sys.exit(1)


# ------------------------------------------------------------
# 작은 도우미 함수
# ------------------------------------------------------------
def color_material(stage, name, color, roughness=0.5, metallic=0.0):
    path = f"{cfg.CELL_PRIM}/Looks/{name}"
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def add_box(stage, path, size, center, material=None, collide=True):
    """상자 하나 (한 변 1 짜리 Cube 를 늘린다). collide=True 면 충돌체"""
    box = UsdGeom.Cube.Define(stage, path)
    box.CreateSizeAttr(1.0)
    box.AddTranslateOp().Set(Gf.Vec3d(*center))
    box.AddScaleOp().Set(Gf.Vec3f(*size))
    if collide:
        UsdPhysics.CollisionAPI.Apply(box.GetPrim())
    if material:
        UsdShade.MaterialBindingAPI.Apply(box.GetPrim()).Bind(material)
    return box


def set_pose(xformable, position, yaw_deg=0.0, scale=None):
    """위치 / yaw / 배율을 넣는다. 참조한 에셋에 이미 같은 이름의 속성이 있으면 그 자료형(float/double)에 맞춘다"""
    prim = xformable.GetPrim()

    def precision(name, default):
        attr = prim.GetAttribute(f"xformOp:{name}")
        if not attr:
            return default
        is_double = attr.GetTypeName() in (Sdf.ValueTypeNames.Double3, Sdf.ValueTypeNames.Quatd)
        return UsdGeom.XformOp.PrecisionDouble if is_double else UsdGeom.XformOp.PrecisionFloat

    double, single = UsdGeom.XformOp.PrecisionDouble, UsdGeom.XformOp.PrecisionFloat
    xformable.ClearXformOpOrder()
    xformable.AddTranslateOp(precision("translate", double)).Set(Gf.Vec3d(*position))
    quat = Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw_deg).GetQuat()
    if precision("orient", double) == double:
        xformable.AddOrientOp(double).Set(quat)
    else:
        xformable.AddOrientOp(single).Set(Gf.Quatf(quat))
    if scale is not None:
        if precision("scale", single) == double:
            xformable.AddScaleOp(double).Set(Gf.Vec3d(scale, scale, scale))
        else:
            xformable.AddScaleOp(single).Set(Gf.Vec3f(scale, scale, scale))


def world_matrix(stage, path):
    return UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())


def pose_matrix(position, yaw_deg=0.0):
    m = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw_deg))
    m.SetTranslateOnly(Gf.Vec3d(*position))
    return m


def world_range(stage, path):
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    r = cache.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
    return [round(v, 3) for v in r.GetMin()], [round(v, 3) for v in r.GetMax()]


# ============================================================
# 2. 새 씬: 예제 씬을 sublayer 로 깐다
# ============================================================
cfg.SCENE_USD.parent.mkdir(parents=True, exist_ok=True)
if cfg.SCENE_USD.exists():
    cfg.SCENE_USD.unlink()
stage = Usd.Stage.CreateNew(str(cfg.SCENE_USD))
root_layer = stage.GetRootLayer()
root_layer.subLayerPaths.append(SCENARIO_USD)

# 스테이지 설정(단위, 재생 시간, 물리/렌더 설정)은 root layer 것만 읽히므로 예제에서 그대로 가져온다
src_layer = Sdf.Layer.FindOrOpen(SCENARIO_USD)
if src_layer is None:
    log(f"예제 씬을 열 수 없습니다 (네트워크 확인): {SCENARIO_USD}")
    simulation_app.close()
    sys.exit(1)
root_layer.customLayerData = src_layer.customLayerData
for key in ["timeCodesPerSecond", "startTimeCode", "endTimeCode"]:
    if src_layer.pseudoRoot.HasInfo(key):
        root_layer.pseudoRoot.SetInfo(key, src_layer.pseudoRoot.GetInfo(key))
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))

# 창고 대신 우리 환경(walls.usd: 바닥 + 벽)을 쓴다. 창고는 지우지 않고 끄기만 한다 (예제 파일은 그대로)
if cfg.ENVIRONMENT_USD:
    if not Path(cfg.ENVIRONMENT_USD).is_file():
        log(f"환경 파일이 없습니다: {cfg.ENVIRONMENT_USD}")
        simulation_app.close()
        sys.exit(1)
    rel = os.path.relpath(cfg.ENVIRONMENT_USD, cfg.SCENE_USD.parent)
    root_layer.subLayerPaths.append(rel if rel.startswith(".") else "./" + rel)
    stage.OverridePrim(cfg.WAREHOUSE_PRIM).SetActive(False)
    log(f"환경: {rel} (창고 {cfg.WAREHOUSE_PRIM} 는 끔)")
for path in cfg.EXAMPLE_PRIMS_OFF:
    stage.OverridePrim(path).SetActive(False)
    log(f"예제 물건 끔: {path}")

if not stage.GetPrimAtPath(cfg.AMR_LIFT_PRIM):
    log(f"예제 씬에 {cfg.AMR_LIFT_PRIM} 가 없습니다. Isaac Sim 버전을 확인하세요")
    simulation_app.close()
    sys.exit(1)

# 예제 씬의 AMR 위치가 cell_config.AMR_START 와 같은지 확인 (다르면 트레이가 엉뚱한 곳에 놓인다)
base_world = world_matrix(stage, cfg.AMR_BASE_LINK_PRIM)
base_pos = base_world.ExtractTranslation()
log(f"AMR base_link 위치: {[round(v, 3) for v in base_pos]}  (cell_config.AMR_START = {cfg.AMR_START})")
assert abs(base_pos[0] - cfg.AMR_START[0]) < 0.01 and abs(base_pos[1] - cfg.AMR_START[1]) < 0.01

UsdGeom.Xform.Define(stage, cfg.CELL_PRIM)
gray = color_material(stage, "frame_gray", (0.55, 0.57, 0.6), roughness=0.4, metallic=0.6)
dark = color_material(stage, "frame_dark", (0.12, 0.12, 0.13), roughness=0.5, metallic=0.3)
orange = color_material(stage, "guide_orange", (0.95, 0.45, 0.05), roughness=0.5)
yellow = color_material(stage, "floor_yellow", (0.95, 0.8, 0.05), roughness=0.8)
white = color_material(stage, "box_white", (0.82, 0.83, 0.85), roughness=0.9)

# ============================================================
# 3. 트레이 거치대 (AMR 리프트에 붙는다) + 트레이 + 잠금. 정상 / 불량 2 벌 (cfg.TRAYS)
# ============================================================
lift_world = world_matrix(stage, cfg.AMR_LIFT_PRIM)
h = cfg.TRAY_MOUNT_HEIGHT
tx, ty, _ = cfg.TRAY_SIZE
PLATE_T, GAP, LIP_T, LIP_H, LIP_LEN = 0.008, 0.001, 0.003, 0.004, 0.06
lip_colors = {kind: color_material(stage, f"lip_{kind}", color, roughness=0.5)                  # 트레이마다 턱 색
              for kind, color in cfg.TRAY_LIP_COLORS.items()}

for kind, (tray_prim, mount_prim, lock_prim, _) in cfg.TRAYS.items():
    seat_pos, seat_yaw = cfg.tray_seat_world(cfg.AMR_START, kind)  # 트레이 바닥 가운데 (월드)
    seat_in_lift = pose_matrix(seat_pos, seat_yaw) * lift_world.GetInverse()   # 리프트 기준 (USD 는 행 벡터: 왼쪽이 먼저)

    # 거치대: 원점 = 트레이 바닥 가운데. 리프트(강체)의 자식이라 리프트와 한 몸으로 움직인다
    mount = UsdGeom.Xform.Define(stage, mount_prim)
    mount.AddTransformOp().Set(seat_in_lift)
    add_box(stage, mount_prim + "/foot", (0.12, 0.12, 0.006), (0, 0, -h + 0.003), dark)
    add_box(stage, mount_prim + "/post", (0.06, 0.06, h - PLATE_T - 0.006),
            (0, 0, -PLATE_T - (h - PLATE_T - 0.006) / 2), gray)
    add_box(stage, mount_prim + "/plate", (tx + 0.02, ty + 0.02, PLATE_T), (0, 0, -PLATE_T / 2), gray)
    # 위치 잡는 턱 4개 (트레이 둘레, 높이 4 mm, 틈 1 mm): 잠금을 풀어도 주행 중에 트레이가 밀리지 않는다
    lip_x = tx / 2 + GAP + LIP_T / 2
    lip_y = ty / 2 + GAP + LIP_T / 2
    lip = lip_colors[kind]
    add_box(stage, mount_prim + "/lip_xp", (LIP_T, LIP_LEN, LIP_H), (lip_x, 0, LIP_H / 2), lip)
    add_box(stage, mount_prim + "/lip_xn", (LIP_T, LIP_LEN, LIP_H), (-lip_x, 0, LIP_H / 2), lip)
    add_box(stage, mount_prim + "/lip_yp", (LIP_LEN, LIP_T, LIP_H), (0, lip_y, LIP_H / 2), lip)
    add_box(stage, mount_prim + "/lip_yn", (LIP_LEN, LIP_T, LIP_H), (0, -lip_y, LIP_H / 2), lip)

    # 트레이
    tray = UsdGeom.Xform.Define(stage, tray_prim)
    tray.GetPrim().GetReferences().AddReference("../assets/picow_tray/picow_tray.usd")
    set_pose(tray, seat_pos, seat_yaw)

    # 잠금: 리프트 <-> 트레이 고정 조인트. AMR 의 관절(articulation)에는 넣지 않는다 (트레이는 별도 물체)
    #   부착: physics:jointEnabled = True  (트레이가 거치대 자리에 고정)
    #   분리: physics:jointEnabled = False (트레이는 자유 물체. 턱 안에 얹혀 있고, 들어 올릴 수 있다)
    lock = UsdPhysics.FixedJoint.Define(stage, lock_prim)
    lock.CreateBody0Rel().SetTargets([Sdf.Path(cfg.AMR_LIFT_PRIM)])
    lock.CreateBody1Rel().SetTargets([Sdf.Path(tray_prim)])
    seat_rot = seat_in_lift.GetOrthonormalized().ExtractRotationQuat()
    lock.CreateLocalPos0Attr(Gf.Vec3f(seat_in_lift.ExtractTranslation()))
    lock.CreateLocalRot0Attr(Gf.Quatf(float(seat_rot.GetReal()), Gf.Vec3f(seat_rot.GetImaginary())))
    lock.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    lock.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    lock.CreateExcludeFromArticulationAttr(True)
    lock.CreateJointEnabledAttr(True)
    log(f"{kind} 트레이 자리 (AMR 시작 위치 기준): {[round(v, 3) for v in seat_pos]}")
log(f"  리프트 행렬 스케일 확인: {[round(lift_world.GetRow3(i).GetLength(), 4) for i in range(3)]}")

# ============================================================
# 4. 컨베이어 (일자, 축소) + 표면 속도 + 끝 스토퍼
# ============================================================
conveyor = UsdGeom.Xform.Define(stage, cfg.CONVEYOR_PRIM)
conveyor.GetPrim().GetReferences().AddReference(CONVEYOR_USD)
set_pose(conveyor, cfg.CONVEYOR_ORIGIN, 0.0, scale=cfg.CONVEYOR_SCALE)

# 벨트는 실제로 움직이지 않는다. 표면 속도만 줘서 위에 놓인 물체를 밀어 준다 (kinematic 강체에만 가능)
belt = stage.GetPrimAtPath(cfg.BELT_PRIM)
surface = PhysxSchema.PhysxSurfaceVelocityAPI.Apply(belt)
surface.CreateSurfaceVelocityEnabledAttr(True)
surface.CreateSurfaceVelocityLocalSpaceAttr(True)
#   벨트 기준 +x = 로봇 쪽 끝으로. 컨베이어를 줄였으므로(scale) 실제 속도가 BELT_SPEED 가 되게 나눠서 넣는다
surface.CreateSurfaceVelocityAttr(Gf.Vec3f(cfg.BELT_SPEED / cfg.CONVEYOR_SCALE, 0, 0))

# 컨베이어 옆면(모터 쪽)의 투명 아크릴 덮개를 불투명한 회색 판으로 바꾼다
#   투명 재질(Acrylic_Clear_Glossy_A)이 프레임 메시에 섞여 있으면, 벨트를 위에서 수직에 가깝게(약 40 deg 안)
#   내려다보는 카메라에 벨트와 그 위 물체가 새까맣게 찍힌다 (RTX 굴절 처리 문제). 검사 박스 카메라가 딱 그 경우다
plate = stage.GetPrimAtPath(cfg.CONVEYOR_PRIM + "/SM_ConveyorBelt_A09_02/M_ConveyorBelt_A01_Plate01_01")
if plate:
    UsdShade.MaterialBindingAPI.Apply(plate).Bind(color_material(stage, "cover_gray", (0.6, 0.65, 0.7), roughness=0.5))
else:
    log("주의: 컨베이어의 아크릴 덮개(Plate01)를 찾지 못했습니다. 검사 카메라 사진이 검게 나올 수 있습니다")

SUNK = 0.004                                                     # 벨트 속으로 묻힌 깊이 (보드가 밑으로 끼지 않게)
add_box(stage, cfg.CELL_PRIM + "/BeltStopper",
        (cfg.STOPPER_THICKNESS, 2 * cfg.BELT_HALF_WIDTH - 0.01, cfg.STOPPER_HEIGHT + SUNK),
        (cfg.STOPPER_X, cfg.CONVEYOR_ORIGIN[1], cfg.BELT_TOP_Z + (cfg.STOPPER_HEIGHT - SUNK) / 2), orange)
log(f"컨베이어 범위: {world_range(stage, cfg.CONVEYOR_PRIM)}  벨트: {world_range(stage, cfg.BELT_PRIM)}")

# ------------------------------------------------------------
# 검사 박스: 벨트를 덮는 상자. 보드는 입구 틈으로 들어와 가운데에서 찍히고 출구 틈으로 나간다
#   원점 = 박스 한가운데 아래의 벨트 윗면 (INSPECT_POINT). 아래 좌표는 모두 이 원점 기준
#   옆판은 벨트 양옆 난간 위에 얹힌다. 안은 어두우므로 천장에 바 조명 2 개를 단다
# ------------------------------------------------------------
BOX = cfg.INSPECT_BOX_PRIM
box_l, box_w, box_h = cfg.INSPECT_BOX_SIZE
T, SLOT = cfg.INSPECT_BOX_WALL, cfg.INSPECT_BOX_SLOT
set_pose(UsdGeom.Xform.Define(stage, BOX), cfg.INSPECT_POINT, 0.0)
rail = cfg.RAIL_TOP_Z - cfg.BELT_TOP_Z + 0.001                   # 옆판 아래 끝 (난간 윗면 바로 위)
side_y = box_w / 2 - T / 2
add_box(stage, BOX + "/wall_robot_side", (box_l, T, box_h - rail), (0, side_y, (box_h + rail) / 2), white)
add_box(stage, BOX + "/wall_far_side", (box_l, T, box_h - rail), (0, -side_y, (box_h + rail) / 2), white)
end_x = box_l / 2 - T / 2
add_box(stage, BOX + "/wall_entry", (T, box_w - 2 * T, box_h - SLOT), (-end_x, 0, (box_h + SLOT) / 2), white)
add_box(stage, BOX + "/wall_exit", (T, box_w - 2 * T, box_h - SLOT), (end_x, 0, (box_h + SLOT) / 2), white)
add_box(stage, BOX + "/top", (box_l, box_w, T), (0, 0, box_h + T / 2), white)

# 카메라: 천장 가운데에서 똑바로 아래를 본다 (USD 카메라는 -z 를 보므로 회전 없이 두면 된다)
#   사진 오른쪽 = +x (보드가 가는 쪽), 사진 위 = +y (로봇 쪽)
cam_h = cfg.INSPECT_CAMERA_HEIGHT
add_box(stage, BOX + "/camera_body", (0.05, 0.05, box_h - cam_h - 0.002),
        (0, 0, (box_h + cam_h + 0.002) / 2), dark, collide=False)
box_camera = UsdGeom.Camera.Define(stage, cfg.INSPECT_CAMERA_PRIM)
box_camera.AddTranslateOp().Set(Gf.Vec3d(0, 0, cam_h))
res_w, res_h = cfg.INSPECT_CAMERA_RESOLUTION
box_camera.CreateFocalLengthAttr(cfg.INSPECT_CAMERA_FOCAL)
box_camera.CreateHorizontalApertureAttr(cfg.INSPECT_CAMERA_APERTURE)
box_camera.CreateVerticalApertureAttr(cfg.INSPECT_CAMERA_APERTURE * res_h / res_w)
box_camera.CreateClippingRangeAttr(Gf.Vec2f(0.01, 5.0))

# 바 조명 2 개: 입구 쪽 / 출구 쪽 천장. 카메라 바로 옆이 아니라 양 끝에 둬야 보드에 조명이 비쳐 번들거리지 않는다
for name, x in [("light_entry", -(box_l / 2 - 0.035)), ("light_exit", box_l / 2 - 0.035)]:
    bar = UsdLux.RectLight.Define(stage, f"{BOX}/{name}")        # RectLight 는 -z (아래) 로 빛을 낸다
    bar.AddTranslateOp().Set(Gf.Vec3d(x, 0, box_h - 0.003))
    bar.CreateWidthAttr(0.03)
    bar.CreateHeightAttr(box_w - 0.08)
    bar.CreateIntensityAttr(cfg.INSPECT_LIGHT_INTENSITY)
log(f"검사 박스: 촬영 위치 {[round(v, 4) for v in cfg.INSPECT_POINT]}, "
    f"카메라가 보는 범위 {cfg.INSPECT_VIEW_WIDTH * 1000:.0f} x {cfg.INSPECT_VIEW_WIDTH * res_h / res_w * 1000:.0f} mm")

# ============================================================
# 5. M0609 받침대 + 로봇
# ============================================================
rx, ry = cfg.ROBOT_XY
UsdGeom.Xform.Define(stage, cfg.CELL_PRIM + "/Pedestal")
TOP_T = 0.015
add_box(stage, cfg.CELL_PRIM + "/Pedestal/column",
        (cfg.PEDESTAL_WIDTH, cfg.PEDESTAL_WIDTH, cfg.PEDESTAL_HEIGHT - TOP_T),
        (rx, ry, (cfg.PEDESTAL_HEIGHT - TOP_T) / 2), dark)
add_box(stage, cfg.CELL_PRIM + "/Pedestal/top_plate", (0.22, 0.22, TOP_T),
        (rx, ry, cfg.PEDESTAL_HEIGHT - TOP_T / 2), gray)

robot = UsdGeom.Xform.Define(stage, cfg.ROBOT_PRIM)
robot.GetPrim().GetReferences().AddReference("../assets/m0609_suction/m0609_suction.usd")
set_pose(robot, (rx, ry, cfg.PEDESTAL_HEIGHT), 0.0)

# ============================================================
# 6. 벨트 위 Pico W 보드
# ============================================================
if cfg.PART_COUNT > 0:
    UsdGeom.Xform.Define(stage, cfg.PARTS_PRIM)
for i in range(cfg.PART_COUNT):
    part = UsdGeom.Xform.Define(stage, f"{cfg.PARTS_PRIM}/picow_{i:02d}")
    part.GetPrim().GetReferences().AddReference("../assets/picow/picow.usd")
    x = cfg.INSPECT_POINT[0] - cfg.INSPECT_BOX_SIZE[0] / 2 - cfg.PART_FIRST_BEFORE_BOX - i * cfg.PART_SPACING
    assert x > cfg.CONVEYOR_ORIGIN[0] - cfg.BELT_LENGTH + 0.03, "보드가 벨트 밖입니다. PART_COUNT / PART_SPACING 을 줄이세요"
    set_pose(part, (x, cfg.CONVEYOR_ORIGIN[1], cfg.BELT_TOP_Z + cfg.BOARD_SIZE[2] / 2 + 0.001), 0.0)
    # 보드가 "잠들지" 않게 한다. 검사 박스에서 벨트가 서 있는 동안 보드가 잠들면(PhysX sleep),
    # 벨트를 다시 돌려도(표면 속도 변경) 깨어나지 않아서 그 자리에 계속 서 있다
    PhysxSchema.PhysxRigidBodyAPI.Apply(part.GetPrim()).CreateSleepThresholdAttr(0.0)

# ============================================================
# 7. AMR 정차 위치 표시 (바닥의 노란 테두리. 충돌 없음) + 전체 보기 카메라
# ============================================================
dock = UsdGeom.Xform.Define(stage, cfg.CELL_PRIM + "/AMR_Dock")          # 원점 = 정차했을 때의 base_link
set_pose(dock, (cfg.AMR_DOCK[0], cfg.AMR_DOCK[1], 0.0), cfg.AMR_DOCK[2])
x0, x1, w, LINE = -1.07, 0.44, cfg.AMR_HALF_WIDTH + 0.04, 0.03           # iw_hub 는 base_link 뒤로 1.03, 앞으로 0.40
for name, size, center in [
    ("line_left", (x1 - x0, LINE, 0.002), ((x0 + x1) / 2, w, 0.002)),
    ("line_right", (x1 - x0, LINE, 0.002), ((x0 + x1) / 2, -w, 0.002)),
    ("line_front", (LINE, 2 * w, 0.002), (x1, 0, 0.002)),
    ("line_back", (LINE, 2 * w, 0.002), (x0, 0, 0.002)),
]:
    add_box(stage, f"{cfg.CELL_PRIM}/AMR_Dock/{name}", size, center, yellow, collide=False)

camera = UsdGeom.Camera.Define(stage, cfg.OVERVIEW_CAMERA_PRIM)
eye = Gf.Vec3d(rx + 1.9, ry + 2.3, 2.1)
target = Gf.Vec3d(rx - 0.35, ry + 0.05, 0.6)
camera.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse())
camera.CreateFocalLengthAttr(18.0)
camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 200.0))

stage.Save()
log(f"씬 저장: {cfg.SCENE_USD}")

# ============================================================
# 8. 확인 출력
# ============================================================
check = Usd.Stage.Open(str(cfg.SCENE_USD))
for path in [cfg.AMR_PRIM, *[p for tray in cfg.TRAYS.values() for p in tray[:3]], cfg.ROBOT_PRIM,
             cfg.SURFACE_GRIPPER_PRIM, cfg.SUCTION_TCP_PRIM, cfg.BELT_PRIM, f"{cfg.PARTS_PRIM}/picow_00",
             cfg.INSPECT_BOX_PRIM, cfg.INSPECT_CAMERA_PRIM]:
    prim = check.GetPrimAtPath(path)
    log(f"  {'OK ' if prim and prim.IsActive() else '없음'} {path} [{prim.GetTypeName() if prim else ''}]")
for name in ["Lidar_Front", "Lidar_Rear"]:
    p = world_matrix(check, f"{cfg.AMR_PRIM}/chassis/{name}").ExtractTranslation()
    log(f"  {name} 높이 {p[2]:.3f} m (거치대는 {cfg.AMR_LIFT_TOP_Z} m 위부터라 라이다에 안 걸려야 한다)")
if cfg.ENVIRONMENT_USD:
    warehouse = check.GetPrimAtPath(cfg.WAREHOUSE_PRIM)
    log(f"  창고 {cfg.WAREHOUSE_PRIM}: {'꺼짐' if warehouse and not warehouse.IsActive() else '켜져 있음 (확인 필요)'}")
    if check.GetPrimAtPath("/World/walls"):
        log(f"  벽 /World/walls: {world_range(check, '/World/walls')}")
for kind, tray in cfg.TRAYS.items():
    log(f"  {cfg.TRAY_NAMES_KO[kind]} 트레이: {world_range(check, tray[0])}")
log(f"  로봇:   {world_range(check, cfg.ROBOT_PRIM)}")
log(f"  검사 박스: {world_range(check, cfg.INSPECT_BOX_PRIM)}")
if cfg.PART_COUNT > 0:
    log(f"  보드 x: {[world_range(check, str(p.GetPath()))[0][0] for p in check.GetPrimAtPath(cfg.PARTS_PRIM).GetChildren()]}")
log(f"  흡착 위치(PICK_POINT): {[round(v, 4) for v in cfg.PICK_POINT]}")
log(f"  AMR 정차 위치(AMR_DOCK): {cfg.AMR_DOCK}")

# ============================================================
# 9. Nav2 지도: 예제 지도에 셀(컨베이어, 받침대) 자리를 장애물로 칠한 사본을 만든다
#    (예제 지도에는 셀이 없어서, 전역 경로가 컨베이어 밑을 지나가게 잡힐 수 있다)
# ============================================================
try:
    import yaml
    from PIL import Image, ImageDraw

    if cfg.ENVIRONMENT_USD:
        # 우리 환경: 벽 둘레(+ 여유 0.5 m)만큼 빈 바닥 지도를 새로 만들고, 벽과 예제의 팔레트를 장애물로 칠한다
        (wx0, wy0, _), (wx1, wy1, _) = world_range(check, cfg.WALLS_PRIM)
        res, margin = 0.05, 0.5
        ox, oy = round(wx0 - margin, 3), round(wy0 - margin, 3)
        img = Image.new("L", (round((wx1 - wx0 + 2 * margin) / res), round((wy1 - wy0 + 2 * margin) / res)), 254)
        info = {"image": "", "resolution": res, "origin": [ox, oy, 0.0], "negate": 0,
                "occupied_thresh": 0.65, "free_thresh": 0.196}
        # 바닥 근처(2 m 아래)에서 시작하는 것만 장애물이다. 지붕(Roof)은 빼야 지도 전체가 까맣게 되지 않는다
        obstacles = [p for p in check.GetPrimAtPath(cfg.WALLS_PRIM).GetChildren()
                     if world_range(check, str(p.GetPath()))[0][2] < 2.0]
        obstacles += [p for p in check.GetPrimAtPath("/World").GetChildren()
                      if p.GetName().startswith("o3dyn_pallet") and p.IsActive()]
        BLACK = 0
    else:
        src_yaml = NAV_SRC_MAP / "iw_hub_warehouse_navigation.yaml"
        info = yaml.safe_load(src_yaml.read_text())
        img = Image.open(NAV_SRC_MAP / info["image"]).convert("RGBA")
        res, (ox, oy, _) = info["resolution"], info["origin"]
        obstacles = []
        BLACK = (0, 0, 0, 255)

    def paint(x_min, y_min, x_max, y_max):
        """월드 좌표 사각형을 검은색(장애물)으로"""
        h_px = img.size[1]
        box = [int((x_min - ox) / res), h_px - 1 - int((y_max - oy) / res),
               int((x_max - ox) / res), h_px - 1 - int((y_min - oy) / res)]
        ImageDraw.Draw(img).rectangle(box, fill=BLACK)

    for prim in obstacles:
        (x_min, y_min, _), (x_max, y_max, _) = world_range(check, str(prim.GetPath()))
        paint(x_min, y_min, x_max, y_max)

    s, (cx, cy, _) = cfg.CONVEYOR_SCALE, cfg.CONVEYOR_ORIGIN
    paint(cx - 4.003 * s, cy - 0.601 * s, cx, cy + 0.575 * s)                    # 컨베이어 전체 자리
    half = cfg.PEDESTAL_WIDTH / 2
    paint(rx - half, ry - half, rx + half, ry + half)                            # 받침대
    cfg.NAV_MAP_YAML.parent.mkdir(parents=True, exist_ok=True)
    png = cfg.NAV_MAP_YAML.with_suffix(".png")
    img.save(png)
    info["image"] = png.name
    cfg.NAV_MAP_YAML.write_text(yaml.safe_dump(info, sort_keys=False))
    log(f"Nav2 지도: {cfg.NAV_MAP_YAML}")
except Exception as e:
    log(f"Nav2 지도는 건너뜀 ({type(e).__name__}: {e})")

simulation_app.close()
