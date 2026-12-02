"""[PCB 공장 v4] 씬 조립: v4 공장 건물 + 미니 SMT 셀 (v5 배치) + AMR 과 트레이 블록 -> scenes/pcb_factory_v4.usd

(2026-12-01 에 다시 썼다. 그 전에는 build_scene.py 를 v4 값으로 돌리는 껍데기였다: backup/v4_line_20261201/)

먼저 만들어 둘 것:
    isaac_python build_factory_env_v4.py     공장 건물 + 하역 구역 -> scenes/pcb_factory_v4_env.usd
    isaac_python build_smt_assets.py         SMT 에셋 STEP -> assets/smt/<이름>/<이름>.usd (충돌 상자 포함)
실행 (새 터미널, ros_set 하지 말 것. Isaac Sim 이 켜져 있으면 끄고):
    cd ~/pcb_ws/isaac/picow_cell
    isaac_python build_scene_v4.py

씬 구조:
    (sublayer) iw_hub nav2 예제 씬     AMR + ROS 그래프 (창고는 끈다)
    (sublayer) pcb_factory_v4_env.usd  공장 건물, 하역 구역 3 개, 통로 선
    /World/SMT                         셀의 고정 설비. 원점 = 셀 원점 (cfg.SMT_ORIGIN). 자식 이름 = cad/smt_layout.PLACEMENTS 의 이름
        lane_aoi, lane_cut             레일. belt_L / belt_R 이 표면 속도를 주는 kinematic 강체다
        aoi_stopper, shuttle_carriage, pick_nest, pick_clamp_in, pick_clamp_out   움직이는 부품 (kinematic 강체. 실행 중에 위치를 바꾼다)
        aoi_hood/Camera                AOI 카메라
        assembly_hood/Camera           조립 검사 카메라 (prim 만. 렌더 제품을 연결하지 않는다)
        table_center, ok_buffer, tripler_nest_tray, tripler_0, tripler_1 ...
    /World/SMT_Joints                  Tripler 를 네스트 트레이에 고정하는 FixedJoint
    /World/SMT_Robots                  로봇 받침대 2 개
    /World/M0609, /World/M0609_B       로봇 A (흡착), 로봇 B (RG2. 그리퍼 에셋을 붙이기 전에는 흡착 에셋이 자리 표시)
    /World/AMRTray                     Block (트레이 블록, 거치판 8 개가 자식), Tray_r?c? (트레이 8 개), BlockLock / Lock_r?c? (잠금 FixedJoint)
    /World/iw_hub_ROS                  AMR. 처음부터 정차 자리(cfg.AMR_DOCK)에 있다
끝에 배치를 검사하고 (v5 좌표 표와 0.1 mm), Nav2 지도 (nav/pcb_factory_v4_map.*) 를 만든다.
"""

import json
import os
import sys

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True})

import omni.usd
from isaacsim.core.utils.stage import is_stage_loading
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

import cell_config_v4 as cfg

smt, smt_d = cfg.smt, cfg.smt_d
SCENARIO_USD = get_assets_root_path() + cfg.SCENARIO_ASSET
MM = 0.001
FRAMES = json.loads(cfg.SMT_FRAMES_JSON.read_text())


def log(msg):
    print(f"[build_scene_v4] {msg}", flush=True)


def stop(msg):
    log(msg)
    simulation_app.close()
    sys.exit(1)


if not cfg.ENVIRONMENT_USD.is_file():
    stop(f"공장 파일이 없습니다 (build_factory_env_v4.py 를 먼저 실행): {cfg.ENVIRONMENT_USD}")
needed_assets = sorted({a for a, *_ in smt.PLACEMENTS.values() if not a.endswith("_placeholder")} | {"tripler", "panel_2x3", "picow_header"})
for asset in needed_assets:
    if not (cfg.SMT_ASSET_DIR / asset / f"{asset}.usd").is_file():
        stop(f"에셋이 없습니다 (build_smt_assets.py 를 먼저 실행): assets/smt/{asset}/{asset}.usd")
if not (cfg.CELL_DIR / "assets/m0609_suction/m0609_suction.usd").is_file():
    stop("로봇 에셋이 없습니다 (build_assets.py 를 먼저 실행): assets/m0609_suction/m0609_suction.usd")


# ------------------------------------------------------------
# 작은 도우미 함수 (build_scene.py 와 같은 방식)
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
    box = UsdGeom.Cube.Define(stage, path)
    box.CreateSizeAttr(1.0)
    box.AddTranslateOp().Set(Gf.Vec3d(*center))
    box.AddScaleOp().Set(Gf.Vec3f(*size))
    if collide:
        UsdPhysics.CollisionAPI.Apply(box.GetPrim())
    if material:
        UsdShade.MaterialBindingAPI.Apply(box.GetPrim()).Bind(material)
    return box


def place_reference(stage, path, url, position, yaw_deg=0.0):
    """참조 에셋을 놓는다. 에셋 쪽 xformOp 는 지우고 위치 / 방향 두 개로 둔다 (실행 중에 위치만 바꾸기 쉽다)"""
    x = UsdGeom.Xform.Define(stage, path)
    x.GetPrim().GetReferences().AddReference(url)
    x.ClearXformOpOrder()
    x.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*position))
    x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw_deg).GetQuat())
    return x


def set_pose(xformable, position, yaw_deg=0.0):
    """위치 / yaw. 참조한 에셋에 이미 같은 이름의 속성이 있으면 그 자료형(float/double)에 맞춘다 (로봇 에셋용)"""
    prim = xformable.GetPrim()

    def precision(name, default):
        attr = prim.GetAttribute(f"xformOp:{name}")
        if not attr:
            return default
        is_double = attr.GetTypeName() in (Sdf.ValueTypeNames.Double3, Sdf.ValueTypeNames.Quatd)
        return UsdGeom.XformOp.PrecisionDouble if is_double else UsdGeom.XformOp.PrecisionFloat

    double = UsdGeom.XformOp.PrecisionDouble
    xformable.ClearXformOpOrder()
    xformable.AddTranslateOp(precision("translate", double)).Set(Gf.Vec3d(*position))
    quat = Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw_deg).GetQuat()
    if precision("orient", double) == double:
        xformable.AddOrientOp(double).Set(quat)
    else:
        xformable.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(Gf.Quatf(quat))


def world_matrix(stage, path):
    return UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())


def world_range(stage, path):
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    r = cache.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
    return [round(v, 4) for v in r.GetMin()], [round(v, 4) for v in r.GetMax()]


def wait_loading():
    simulation_app.update()
    while is_stage_loading():
        simulation_app.update()


def asset_url(asset):
    return f"../assets/smt/{asset}/{asset}.usd"


def make_kinematic(prim):
    """실행 중에 스크립트가 위치를 바꾸는 강체 (중력 / 충돌에 밀리지 않는다)"""
    UsdPhysics.RigidBodyAPI.Apply(prim).CreateKinematicEnabledAttr(True)


def make_dynamic(prim, mass):
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(mass)
    PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateSleepThresholdAttr(0.0)      # 잠들지 않게 (기존 셀에서 확인한 문제)


def add_surface_velocity(prim):
    """벨트: 실제로 움직이지 않고 표면 속도만 줘서 위에 놓인 패널을 민다. 속도는 실행 중에 넣는다 (처음에는 0)"""
    surface = PhysxSchema.PhysxSurfaceVelocityAPI.Apply(prim)
    surface.CreateSurfaceVelocityEnabledAttr(True)
    surface.CreateSurfaceVelocityLocalSpaceAttr(True)
    surface.CreateSurfaceVelocityAttr(Gf.Vec3f(0, 0, 0))


def fixed_joint(stage, path, body0, body1, enabled=True):
    """body1 을 지금 놓인 자리 그대로 body0 에 고정한다. body0 가 None 이면 월드에 고정"""
    joint = UsdPhysics.FixedJoint.Define(stage, path)
    m1 = world_matrix(stage, body1)
    if body0:
        joint.CreateBody0Rel().SetTargets([Sdf.Path(body0)])
        rel = m1 * world_matrix(stage, body0).GetInverse()       # body1 의 자세를 body0 좌표로
    else:
        rel = m1
    joint.CreateBody1Rel().SetTargets([Sdf.Path(body1)])
    rot = rel.GetOrthonormalized().ExtractRotationQuat()
    joint.CreateLocalPos0Attr(Gf.Vec3f(rel.ExtractTranslation()))
    joint.CreateLocalRot0Attr(Gf.Quatf(float(rot.GetReal()), Gf.Vec3f(rot.GetImaginary())))
    joint.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    joint.CreateExcludeFromArticulationAttr(True)
    joint.CreateJointEnabledAttr(enabled)
    return joint


# ============================================================
# 1. 새 씬: 예제 씬 + 공장을 sublayer 로 깐다
# ============================================================
cfg.SCENE_USD.parent.mkdir(parents=True, exist_ok=True)
if cfg.SCENE_USD.exists():
    cfg.SCENE_USD.unlink()
layer = Sdf.Layer.CreateNew(str(cfg.SCENE_USD))
src_layer = Sdf.Layer.FindOrOpen(SCENARIO_USD)
if src_layer is None:
    stop(f"예제 씬을 열 수 없습니다 (네트워크 확인): {SCENARIO_USD}")
env_rel = os.path.relpath(cfg.ENVIRONMENT_USD, cfg.SCENE_USD.parent)
layer.subLayerPaths.append(SCENARIO_USD)
layer.subLayerPaths.append(env_rel if env_rel.startswith(".") else "./" + env_rel)
custom = dict(src_layer.customLayerData)                         # 스테이지 설정은 root layer 것만 읽히므로 예제에서 가져온다
custom.pop("renderSettings", None)                               # 렌더 설정은 뺀다 (화면 없이 열 때 GPU 가 멈추는 것을 막는다)
layer.customLayerData = custom
for key in ["timeCodesPerSecond", "startTimeCode", "endTimeCode"]:
    if src_layer.pseudoRoot.HasInfo(key):
        layer.pseudoRoot.SetInfo(key, src_layer.pseudoRoot.GetInfo(key))
layer.Save()

omni.usd.get_context().open_stage(str(cfg.SCENE_USD))
wait_loading()
stage = omni.usd.get_context().get_stage()
stage.SetEditTarget(stage.GetRootLayer())
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
stage.OverridePrim(cfg.WAREHOUSE_PRIM).SetActive(False)
for path in cfg.EXAMPLE_PRIMS_OFF:
    stage.OverridePrim(path).SetActive(False)
log(f"깔개: 예제 씬 (창고 {cfg.WAREHOUSE_PRIM} 끔) + {env_rel}")
if not stage.GetPrimAtPath(cfg.AMR_LIFT_PRIM):
    stop(f"예제 씬에 {cfg.AMR_LIFT_PRIM} 가 없습니다. Isaac Sim 버전을 확인하세요")

# AMR 을 정차 자리로: base_link 가 그 자리에 오게 루트 prim 을 평행 이동 (방향은 예제 그대로 0 deg = 동쪽)
base_now = world_matrix(stage, cfg.AMR_BASE_LINK_PRIM).ExtractTranslation()
translate_attr = stage.GetPrimAtPath(cfg.AMR_PRIM).GetAttribute("xformOp:translate")
if not translate_attr:
    stop(f"{cfg.AMR_PRIM} 에 xformOp:translate 가 없습니다")
root_t = translate_attr.Get()
translate_attr.Set(type(root_t)(root_t[0] + cfg.AMR_START[0] - base_now[0], root_t[1] + cfg.AMR_START[1] - base_now[1], root_t[2]))
base_pos = world_matrix(stage, cfg.AMR_BASE_LINK_PRIM).ExtractTranslation()
assert abs(base_pos[0] - cfg.AMR_START[0]) < 0.005 and abs(base_pos[1] - cfg.AMR_START[1]) < 0.005
log(f"AMR base_link -> ({base_pos[0]:.3f}, {base_pos[1]:.3f}) (정차 자리 {cfg.AMR_START})")

UsdGeom.Xform.Define(stage, cfg.CELL_PRIM)
gray = color_material(stage, "frame_gray", (0.55, 0.57, 0.6), roughness=0.4, metallic=0.6)
dark = color_material(stage, "frame_dark", (0.12, 0.12, 0.13), roughness=0.5, metallic=0.3)
yellow = color_material(stage, "floor_yellow", (0.95, 0.8, 0.05), roughness=0.8)

# ============================================================
# 2. 셀의 고정 설비: cad/smt_layout.PLACEMENTS 대로 (셀 좌표 mm -> /World/SMT 아래 m)
# ============================================================
cell = UsdGeom.Xform.Define(stage, cfg.SMT_PRIM)
cell.AddTranslateOp().Set(Gf.Vec3d(*cfg.SMT_ORIGIN))
ON_AMR = ("amr_tray_mount_", "amr_ng_tray_", "amr_repair_tray_", "product_tray_")   # AMR 위의 것은 4 절에서 따로 놓는다
KINEMATIC = ("aoi_stopper", "shuttle_carriage", "pick_nest", "pick_clamp_in", "pick_clamp_out")
BELT_LANES = ("lane_aoi", "lane_cut")
placed = {}
for key, (asset, x, y, z, yaw) in smt.PLACEMENTS.items():
    if asset.endswith("_placeholder") or key == "amr_tray" or key.startswith(ON_AMR):
        continue
    place_reference(stage, f"{cfg.SMT_PRIM}/{key}", asset_url(asset), (x * MM, y * MM, z * MM), yaw)
    placed[key] = asset
wait_loading()
for key in KINEMATIC:
    make_kinematic(stage.GetPrimAtPath(f"{cfg.SMT_PRIM}/{key}"))
add_surface_velocity(stage.GetPrimAtPath(f"{cfg.SMT_PRIM}/shuttle_carriage"))           # 캐리어는 통째로 한 강체: 벨트 속도도 여기에
for key in BELT_LANES:
    for belt in ("belt_L", "belt_R"):
        prim = stage.GetPrimAtPath(f"{cfg.SMT_PRIM}/{key}/{belt}")
        if not prim:
            stop(f"{key} 에 {belt} 가 없습니다 (build_smt_assets.py 를 다시 실행)")
        make_kinematic(prim)
        add_surface_velocity(prim)
log(f"고정 설비 {len(placed)} 개를 {cfg.SMT_PRIM} 아래에 (셀 원점 {cfg.SMT_ORIGIN}). 움직이는 부품 {len(KINEMATIC)} 개, 벨트 {2 * len(BELT_LANES)} 줄 + 셔틀")

# Tripler 2 장: 네스트 트레이의 핀에 꽂힌 자리. 조립하는 동안 FixedJoint 로 고정해 둔다 (완성품을 들기 직전에 푼다)
UsdGeom.Xform.Define(stage, cfg.SMT_PRIM + "_Joints")
for key, spec in smt.DEMO_OBJECTS.items():
    if spec[0] != "tripler":
        continue
    _, tray_key, pocket = spec
    _, tx, ty, tz, _ = smt.PLACEMENTS[tray_key]
    sx, sy, sz = FRAMES[smt.PLACEMENTS[tray_key][0]]["tripler_seats"][pocket]
    place_reference(stage, f"{cfg.SMT_PRIM}/{key}", asset_url("tripler"), ((tx + sx) * MM, (ty + sy) * MM, (tz + sz) * MM), 0.0)
    placed[key] = "tripler"
wait_loading()
for key in [k for k, a in placed.items() if a == "tripler"]:
    make_dynamic(stage.GetPrimAtPath(f"{cfg.SMT_PRIM}/{key}"), cfg.SMT_MASS["tripler"])
    fixed_joint(stage, f"{cfg.SMT_PRIM}_Joints/{key}_lock", None, f"{cfg.SMT_PRIM}/{key}")

# 카메라: AOI (패스 라인 위 0.26 m 에서 수직으로. 사진의 가로 = 이송 방향), 조립 검사 (prim 만)
aperture = cfg.INSPECT_CAMERA_APERTURE
for cam_path in (cfg.AOI_CAMERA_PRIM,):                             # 조립 후 재검사 박스는 2026-12-01 에 없앴다
    cam = UsdGeom.Camera.Define(stage, cam_path)                 # USD 카메라는 -z 를 보고 +y 가 위: 돌리지 않으면 아래를 본다
    cam.AddTranslateOp().Set(Gf.Vec3d(0, 0, cfg.AOI_CAMERA_HEIGHT))
    cam.CreateFocalLengthAttr(cfg.AOI_CAMERA_FOCAL)
    cam.CreateHorizontalApertureAttr(aperture)
    cam.CreateVerticalApertureAttr(aperture * cfg.AOI_CAMERA_RESOLUTION[1] / cfg.AOI_CAMERA_RESOLUTION[0])
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 10.0))
# 검사 박스 안 조명: 박스가 공장 조명을 막아 조명이 없으면 사진이 검게 찍힌다 (2026-12-01 확인). 천장 양 끝의 바 조명 2 개 (아래를 비춘다)
for hood, (box_l, box_w, box_h) in (("aoi_hood", smt_d.AOI_HOOD),):
    for name, x in (("light_entry", -(box_l / 2 - 35.0) * MM), ("light_exit", (box_l / 2 - 35.0) * MM)):
        bar = UsdLux.RectLight.Define(stage, f"{cfg.SMT_PRIM}/{hood}/{name}")
        bar.AddTranslateOp().Set(Gf.Vec3d(x, 0, (box_h - 6.0) * MM))
        bar.CreateWidthAttr(0.03)
        bar.CreateHeightAttr((box_w - 80.0) * MM)
        bar.CreateIntensityAttr(cfg.SMT_HOOD_LIGHT_INTENSITY)
# AOI 박스 바닥판: 레일 사이가 뚫려 있어 사진에 공장 바닥과 레일 다리가 찍힌다 -> 레일 사이를 검은 무광 판으로 막는다 (예전 컨베이어 벨트처럼 검은 배경)
#   윗면 = 패스 라인 아래 30 mm (헤더 핀 끝 -8.5 mm, 내려간 스토퍼 핀 끝 -17 mm 보다 낮다). 보이기만 하고 충돌은 없다
#   길이 = 박스 + 앞뒤 40 mm (카메라가 비스듬히 보는 끝까지), 폭 = 벨트 안쪽 끝보다 2.5 mm 씩 넓게 (레일 몸통 속으로 들어가 틈이 안 보인다)
aoi_black = color_material(stage, "aoi_floor_black", (0.015, 0.015, 0.015), roughness=0.95)
add_box(stage, f"{cfg.SMT_PRIM}/aoi_hood/floor", ((smt_d.AOI_HOOD[0] + 80.0) * MM, (smt_d.RL_BELT_IN + 2.5) * 2 * MM, 2.0 * MM),
        (0.0, 0.0, -31.0 * MM), aoi_black, collide=False)

# ============================================================
# 3. 로봇 받침대 + M0609 두 대
# ============================================================
UsdGeom.Xform.Define(stage, "/World/SMT_Robots")
TOP_T = 0.015
for name, prim_path in (("A", cfg.ROBOT_A_PRIM), ("B", cfg.ROBOT_B_PRIM)):
    rx, ry = cfg.ROBOT_XY[name]
    ped = f"/World/SMT_Robots/Pedestal_{name}"
    UsdGeom.Xform.Define(stage, ped)
    add_box(stage, ped + "/column", (cfg.PEDESTAL_WIDTH, cfg.PEDESTAL_WIDTH, cfg.PEDESTAL_HEIGHT - TOP_T),
            (rx, ry, (cfg.PEDESTAL_HEIGHT - TOP_T) / 2), dark)
    add_box(stage, ped + "/top_plate", (0.22, 0.22, TOP_T), (rx, ry, cfg.PEDESTAL_HEIGHT - TOP_T / 2), gray)
    foot = smt.PEDESTAL_FOOT * MM                                # 발판 200: 로봇을 AMR 쪽으로 40 mm 옮기면서 260 에서 줄였다 (AMR 차체와 54 mm)
    add_box(stage, ped + "/foot", (foot, foot, 0.012), (rx, ry, 0.006), gray)
    robot = UsdGeom.Xform.Define(stage, prim_path)
    robot.GetPrim().GetReferences().AddReference("../assets/m0609_suction/m0609_suction.usd" if name == "A"
                                                 else "../assets/m0609_rg2/" + cfg.ROBOT_B_USD.name)
    set_pose(robot, (rx, ry, cfg.PEDESTAL_HEIGHT), 0.0)
wait_loading()
for robot_path in cfg.ROBOT_PRIMS:                               # 관절을 대기 자세로
    for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_path)):
        if prim.GetName() in cfg.ARM_JOINTS and prim.IsA(UsdPhysics.RevoluteJoint):
            deg = cfg.HOME_DEG_OF[robot_path][cfg.ARM_JOINTS.index(prim.GetName())]
            UsdPhysics.DriveAPI.Apply(prim, "angular").CreateTargetPositionAttr(deg)
            PhysxSchema.JointStateAPI.Apply(prim, "angular").CreatePositionAttr(deg)
if not cfg.ROBOT_B_USD.is_file():
    stop(f"로봇 B 에셋이 없습니다: {cfg.ROBOT_B_USD}  (isaac_python build_rg2_robot.py 를 먼저 실행)")
log(f"로봇 A {tuple(round(v, 3) for v in cfg.ROBOT_XY['A'])} / 로봇 B {tuple(round(v, 3) for v in cfg.ROBOT_XY['B'])}, 받침대 {cfg.PEDESTAL_HEIGHT} m")

# ============================================================
# 4. AMR 위 트레이 블록 + 거치판 8 + 트레이 8 + 잠금
#    바꿔 끼울 수 있게 블록 / 거치판 / 트레이를 따로 둔다. 자리는 smt_layout 의 줄·열 표에서 읽는다
# ============================================================
UsdGeom.Xform.Define(stage, cfg.SMT_AMR_PRIM)
block_path = f"{cfg.SMT_AMR_PRIM}/Block"
_, bx, by, bz, _ = smt.PLACEMENTS["amr_tray"]
block_world = cfg.smt_world(bx, by, bz)
place_reference(stage, block_path, asset_url("amr_tray"), block_world, 0.0)
for slot, r, c, kind, x, y in smt.amr_slots():
    _, mx, my, mz, _ = smt.PLACEMENTS[f"amr_tray_mount_{slot}"]
    place_reference(stage, f"{block_path}/Mount_{slot}", asset_url("amr_tray_mount"), ((mx - bx) * MM, (my - by) * MM, (mz - bz) * MM), 0.0)
    _, tx, ty, tz, _ = smt.PLACEMENTS[f"{kind}_{slot}"]
    tray = place_reference(stage, f"{cfg.SMT_AMR_PRIM}/Tray_{slot}", asset_url(kind), cfg.smt_world(tx, ty, tz), 0.0)
    tray.GetPrim().SetCustomDataByKey("smt_kind", smt.AMR_KIND_NAME[kind])
    tray.GetPrim().SetCustomDataByKey("smt_reachable", slot not in smt.AMR_UNREACHABLE)
wait_loading()
make_dynamic(stage.GetPrimAtPath(block_path), cfg.SMT_MASS["amr_block"])
fixed_joint(stage, f"{cfg.SMT_AMR_PRIM}/BlockLock", cfg.AMR_LIFT_PRIM, block_path)
for slot, r, c, kind, x, y in smt.amr_slots():
    tray_path = f"{cfg.SMT_AMR_PRIM}/Tray_{slot}"
    make_dynamic(stage.GetPrimAtPath(tray_path), cfg.SMT_MASS["product_tray" if kind == "product_tray" else "tray"])
    fixed_joint(stage, f"{cfg.SMT_AMR_PRIM}/Lock_{slot}", block_path, tray_path)
lift_top = world_range(stage, cfg.AMR_LIFT_PRIM)[1][2]
log(f"AMR 트레이 블록 {tuple(round(v, 4) for v in block_world)} (리프트 윗면 z {lift_top:.3f}), 거치판 8, 트레이 8, 잠금 9")

# AMR 정차 자리 표시 (바닥 노란 테두리. 원점 = 정차했을 때의 base_link)
dock = UsdGeom.Xform.Define(stage, cfg.CELL_PRIM + "/AMR_Dock")
set_pose(dock, (cfg.AMR_DOCK[0], cfg.AMR_DOCK[1], 0.0), cfg.AMR_DOCK[2])
x0, x1, w, LINE_W = -1.16, 0.44, cfg.AMR_HALF_WIDTH + 0.02, 0.02
for name, size, center in [("line_left", (x1 - x0, LINE_W, 0.002), ((x0 + x1) / 2, w, 0.002)),
                           ("line_right", (x1 - x0, LINE_W, 0.002), ((x0 + x1) / 2, -w, 0.002)),
                           ("line_front", (LINE_W, 2 * w, 0.002), (x1, 0, 0.002)),
                           ("line_back", (LINE_W, 2 * w, 0.002), (x0, 0, 0.002))]:
    add_box(stage, f"{cfg.CELL_PRIM}/AMR_Dock/{name}", size, center, yellow, collide=False)

# 전체 보기 카메라 (셀을 남동쪽 위에서)
camera = UsdGeom.Camera.Define(stage, cfg.OVERVIEW_CAMERA_PRIM)
cx, cy, _ = cfg.smt_world(1500, -700)
camera.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(cx + 2.6, cy - 3.2, 2.9), Gf.Vec3d(cx, cy, 0.7), Gf.Vec3d(0, 0, 1)).GetInverse())
camera.CreateFocalLengthAttr(18.0)
camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 200.0))

stage.GetRootLayer().Save()
log(f"씬 저장: {cfg.SCENE_USD}")

# ============================================================
# 5. 배치 검사: 씬에 놓인 자리가 v5 좌표 표(cad/smt_layout.PLACEMENTS)와 같은가
# ============================================================
results = []


def check(name, ok, detail):
    results.append(ok)
    log(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}")


def origin_mm(path):
    """prim 원점의 셀 좌표 (mm)"""
    t = world_matrix(stage, path).ExtractTranslation()
    return [(t[i] - cfg.SMT_ORIGIN[i]) * 1000.0 for i in range(3)]


worst, worst_key = 0.0, ""
scene_path = {key: f"{cfg.SMT_PRIM}/{key}" for key in placed}
scene_path["amr_tray"] = block_path
for slot, r, c, kind, x, y in smt.amr_slots():
    scene_path[f"amr_tray_mount_{slot}"] = f"{block_path}/Mount_{slot}"
    scene_path[f"{kind}_{slot}"] = f"{cfg.SMT_AMR_PRIM}/Tray_{slot}"
for key, path in scene_path.items():
    if key in smt.PLACEMENTS:
        want = smt.PLACEMENTS[key][1:4]
    else:                                                        # Tripler: 네스트 트레이 자리 + 포켓
        _, tray_key, pocket = smt.DEMO_OBJECTS[key]
        seat = FRAMES[smt.PLACEMENTS[tray_key][0]]["tripler_seats"][pocket]
        want = [a + b for a, b in zip(smt.PLACEMENTS[tray_key][1:4], seat)]
    err = max(abs(a - b) for a, b in zip(origin_mm(path), want))
    if err > worst:
        worst, worst_key = err, key
check(f"씬에 놓인 물체 {len(scene_path)} 개의 원점이 v5 좌표와 같다", worst < 0.1, f"가장 큰 차이 {worst:.4f} mm ({worst_key}), 기준 0.1 mm")
gone = [n for n in ("hold_tray", "table_assy", "tripler_jig", "ng_tray", "repair_buffer", "table_sort", "amr_tray_fixture")
        if stage.GetPrimAtPath(f"{cfg.SMT_PRIM}/{n}")]
stretchers = [str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath(cfg.SMT_PRIM)) if p.GetName().startswith("stretcher")]
check("없앤 것이 씬에 없다 (보류 트레이, 조립 테이블 / 지그, 테이블 위 NG 트레이, 가로대)", not gone and not stretchers,
      "없음" if not gone and not stretchers else f"남아 있음 {gone + stretchers}")
robot_err = max(abs(world_matrix(stage, p).ExtractTranslation()[i] - (*cfg.ROBOT_XY[n], cfg.PEDESTAL_HEIGHT)[i])
                for n, p in (("A", cfg.ROBOT_A_PRIM), ("B", cfg.ROBOT_B_PRIM)) for i in range(3))
check("로봇 A / B 가 받침대 위 자리에 있다", robot_err < 1e-4, f"오차 {robot_err * 1000:.3f} mm")
block_bottom = world_range(stage, block_path)[0][2]
check("트레이 블록 바닥이 AMR 리프트 윗면에 있다", abs(block_bottom - lift_top) < 0.003,
      f"블록 바닥 z {block_bottom:.4f}, 리프트 윗면 z {lift_top:.4f} (차이 {(block_bottom - lift_top) * 1000:+.1f} mm)")
# AMR 차체(실제 iw_hub) 와 주변 설비 사이 틈. CAD 의 자리 표시(1160 x 660)보다 실제 차체가 길다
amr_lo, amr_hi = world_range(stage, cfg.AMR_PRIM + "/chassis")
gaps = []


def gap_to(path, label):
    lo, hi = world_range(stage, path)
    gaps.append((max(lo[0] - amr_hi[0], amr_lo[0] - hi[0], lo[1] - amr_hi[1], amr_lo[1] - hi[1], 0.0), label))


for key in ("table_center", "scrap_bin", "lane_cut", "cutting_box"):
    gap_to(f"{cfg.SMT_PRIM}/{key}", key)
for name in ("A", "B"):
    gap_to(f"/World/SMT_Robots/Pedestal_{name}", f"받침대 {name}")
gap, near = min(gaps)
check("AMR 차체와 가장 가까운 설비 사이 틈", gap > 0.03,
      f"{gap * 1000:.0f} mm ({near}). 차체 범위 x {amr_lo[0]:.3f} ~ {amr_hi[0]:.3f}, y {amr_lo[1]:.3f} ~ {amr_hi[1]:.3f}. "
      + ", ".join(f"{label} {g * 1000:.0f}" for g, label in sorted(gaps)[:4]))
check("조립 후 재검사 박스가 씬에 없다", not stage.GetPrimAtPath(cfg.SMT_PRIM + "/assembly_hood") and not stage.GetPrimAtPath(cfg.SMT_PRIM + "/table_check"), "없음")
log(f"배치 검사: {sum(results)}/{len(results)} PASS")

# ============================================================
# 6. Nav2 지도: 공장 칸 안 = 빈 곳, 벽 + 바닥에 닿는 물건 = 장애물
# ============================================================
try:
    import yaml
    from PIL import Image, ImageDraw

    res, margin = 0.05, 1.0
    gx0, gy0 = cfg.FACTORY_X0 - margin, cfg.FACTORY_Y0 - margin
    cols = max(c for c, _ in cfg.FACTORY_CELLS) + 1
    rows = max(r for _, r in cfg.FACTORY_CELLS) + 1
    W, H = round((cols * cfg.FACTORY_CELL + 2 * margin) / res), round((rows * cfg.FACTORY_CELL + 2 * margin) / res)
    img = Image.new("L", (W, H), 0)
    draw = ImageDraw.Draw(img)

    def rect(x_min, y_min, x_max, y_max, value):
        draw.rectangle([int((x_min - gx0) / res), H - 1 - int((y_max - gy0) / res),
                        int((x_max - gx0) / res), H - 1 - int((y_min - gy0) / res)], fill=value)

    BAND = 0.10                                                  # 칸 가장자리에서 벽면까지 (AMR 라이다로 잰 값)
    for (c, r) in cfg.FACTORY_CELLS:
        x0_, y0_ = cfg.FACTORY_X0 + c * cfg.FACTORY_CELL, cfg.FACTORY_Y0 + r * cfg.FACTORY_CELL
        rect(x0_, y0_, x0_ + cfg.FACTORY_CELL, y0_ + cfg.FACTORY_CELL, 254)
    for (c, r) in cfg.FACTORY_CELLS:                             # 이웃 칸이 없는 쪽 = 벽
        x0_, y0_ = cfg.FACTORY_X0 + c * cfg.FACTORY_CELL, cfg.FACTORY_Y0 + r * cfg.FACTORY_CELL
        x1_, y1_ = x0_ + cfg.FACTORY_CELL, y0_ + cfg.FACTORY_CELL
        if (c - 1, r) not in cfg.FACTORY_CELLS:
            rect(x0_, y0_, x0_ + BAND, y1_, 0)
        if (c + 1, r) not in cfg.FACTORY_CELLS:
            rect(x1_ - BAND, y0_, x1_, y1_, 0)
        if (c, r - 1) not in cfg.FACTORY_CELLS:
            rect(x0_, y0_, x1_, y0_ + BAND, 0)
        if (c, r + 1) not in cfg.FACTORY_CELLS:
            rect(x0_, y1_ - BAND, x1_, y1_, 0)
    obstacles = [f"{cfg.SMT_PRIM}/{key}" for key in placed] + ["/World/SMT_Robots/Pedestal_A", "/World/SMT_Robots/Pedestal_B"]
    props = stage.GetPrimAtPath("/World/FactoryProps")
    for group in props.GetChildren() if props else []:
        if group.GetName() == "AMRAisle":
            continue
        for p in group.GetChildren():
            if p.GetName() == "sign":                            # 구역 표지판: 바닥에 닿는 것은 기둥뿐이다
                obstacles.append(str(p.GetPath()) + "/post")
            elif "zone" not in p.GetName():
                obstacles.append(str(p.GetPath()))
    n_obstacles = 0
    for path in obstacles:
        (ox0, oy0, oz0), (ox1, oy1, _) = world_range(stage, path)
        if oz0 < 0.3:                                            # 바닥 가까이까지 내려오는 것만 (AMR 이 부딪힌다)
            rect(ox0, oy0, ox1, oy1, 0)
            n_obstacles += 1
    cfg.NAV_MAP_YAML.parent.mkdir(parents=True, exist_ok=True)
    png = cfg.NAV_MAP_YAML.with_suffix(".png")
    img.save(png)
    cfg.NAV_MAP_YAML.write_text(yaml.safe_dump(
        {"image": png.name, "resolution": res, "origin": [round(gx0, 3), round(gy0, 3), 0.0], "negate": 0,
         "occupied_thresh": 0.65, "free_thresh": 0.196}, sort_keys=False))
    log(f"Nav2 지도: {cfg.NAV_MAP_YAML} ({W} x {H}), 바닥 물건 {n_obstacles} 개. 통로 지도는 python3 nav/build_lane_mask.py 로 다시 만든다")
except Exception as e:
    log(f"Nav2 지도는 건너뜀 ({type(e).__name__}: {e})")

simulation_app.close()
sys.exit(0 if all(results) else 1)
