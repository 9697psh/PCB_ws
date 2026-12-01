"""[PCB 공장] 씬 조립 -> scenes/pcb_factory.usd

밑에 두 장을 깔고(sublayer) 그 위에 라인 3 개를 얹는다.
    1) iw_hub nav2 예제 씬 (AMR + ROS 그래프. 예제의 창고는 끈다) -> prim 경로와 ROS 토픽이 예제와 같다
    2) scenes/pcb_factory_env.usd (build_factory_env.py: 공장 건물 + 꾸밈 프롭)

    /World/Lines/Line1 ~ 3       라인 (모두 같은 모양, 물건은 +x 로 간다. 라인 1 = Pico W)
      ├── Infeed                 투입 장비 (앞 공정 기계 모양 상자. 보드는 앞면 틈으로 나온다)
      ├── Conveyor/infeed, inspect, divert, pick, ramp   컨베이어 조각 (벨트마다 구간 MAIN / PICK / BRANCH)
      ├── InspectionBox          검사 박스 (상자 + Camera + 조명)
      ├── Diverter               분기 문 (kinematic 강체. 열면 정상 PCB 를 BRANCH 로 민다)
      ├── ScrapBin               폐기 상자 (분기 경사 벨트 끝의 상자. 폐기 PCB 가 떨어져 쌓인다)
      ├── EndGuard               라인 끝 안전 막음 (벨트 끝에만, 밖으로 안 튀어나온다)
      ├── BeltStopper            정지점 스토퍼 (벨트를 가로지르는 낮은 막대. 보드가 닿아 멈추며 반듯해진다)
      ├── Pedestal               로봇 받침대
      └── AMR_Dock               AMR 자리 (바닥 노란 테두리)
    /World/M0609, M0609_Line2, M0609_Line3   M0609 + UR10 흡착 그리퍼 (라인 북쪽)
    /World/iw_hub_ROS            (예제) AMR 1 대. 라인 1 자리로 옮겨 둔다. 리프트 위에 트레이 4 개
    /World/Tray, TrayBreak, TrayMissing, TrayAssembleError (+ ...Lock)   AMR 트레이 (강체) + 잠금 (FixedJoint)
    /World/Parts/picow_XX        라인 1 벨트 위 Pico W 보드

실행 (새 터미널, ros_set 하지 말 것. build_assets.py, build_factory_env.py 를 먼저 한 번 실행):
    cd ~/pcb_ws/isaac/picow_cell
    isaac_python build_scene.py

배치 값은 cell_config.py 에 있다. 고친 뒤 이 파일을 다시 실행하면 씬이 새로 만들어진다.
"""

import math
import os
import sys
from pathlib import Path

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저). 파일만 만들므로 화면 없이
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True})

import omni.usd
from isaacsim.core.utils.stage import is_stage_loading
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

import cell_config as cfg

ISAAC_ASSETS = get_assets_root_path()
SCENARIO_USD = ISAAC_ASSETS + cfg.SCENARIO_ASSET
CONVEYOR_URL = ISAAC_ASSETS + cfg.CONVEYOR_DIR
ASSETS = cfg.CELL_DIR / "assets"
S = cfg.CONVEYOR_SCALE


def log(msg):
    print(f"[build_scene] {msg}", flush=True)


def stop(msg):
    log(msg)
    simulation_app.close()
    sys.exit(1)


for needed in [ASSETS / "picow_tray/picow_tray.usd", ASSETS / "picow/picow.usd",
               ASSETS / "m0609_suction/m0609_suction.usd"]:
    if not needed.is_file():
        stop(f"에셋이 없습니다 (build_assets.py 를 먼저 실행): {needed}")
if not cfg.ENVIRONMENT_USD.is_file():
    stop(f"공장 파일이 없습니다 (build_factory_env.py 를 먼저 실행): {cfg.ENVIRONMENT_USD}")


# ------------------------------------------------------------
# 작은 도우미 함수
# ------------------------------------------------------------
def color_material(stage, name, color, roughness=0.5, metallic=0.0, emissive=None):
    path = f"{cfg.CELL_PRIM}/Looks/{name}"
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    if emissive:
        shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*emissive))
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def add_box(stage, path, size, center, material=None, collide=True, yaw=0.0):
    """상자 하나 (한 변 1 짜리 Cube 를 늘린다). collide=True 면 충돌체"""
    box = UsdGeom.Cube.Define(stage, path)
    box.CreateSizeAttr(1.0)
    box.AddTranslateOp().Set(Gf.Vec3d(*center))
    if yaw:
        box.AddRotateZOp().Set(yaw)
    box.AddScaleOp().Set(Gf.Vec3f(*size))
    if collide:
        UsdPhysics.CollisionAPI.Apply(box.GetPrim())
    if material:
        UsdShade.MaterialBindingAPI.Apply(box.GetPrim()).Bind(material)
    return box


def pose_matrix(position, yaw_deg=0.0, scale=1.0):
    """배율 -> yaw -> 위치 순서의 행렬 (USD 는 행 벡터: 왼쪽이 먼저)"""
    m = Gf.Matrix4d().SetScale(Gf.Vec3d(scale, scale, scale))
    m = m * Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw_deg))
    return m * Gf.Matrix4d().SetTranslate(Gf.Vec3d(*position))


def place_reference(stage, path, url, position, yaw_deg=0.0, scale=1.0):
    """참조 에셋을 놓는다. 에셋 쪽 xformOp 는 지우고 행렬 하나(xformOp:transform)로 둔다 (자료형 충돌 없음)"""
    x = UsdGeom.Xform.Define(stage, path)
    x.GetPrim().GetReferences().AddReference(url)
    x.ClearXformOpOrder()
    x.AddTransformOp().Set(pose_matrix(position, yaw_deg, scale))
    return x


def set_pose(xformable, position, yaw_deg=0.0):
    """위치 / yaw. 참조한 에셋에 이미 같은 이름의 속성이 있으면 그 자료형(float/double)에 맞춘다"""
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
    return [round(v, 3) for v in r.GetMin()], [round(v, 3) for v in r.GetMax()]


def wait_loading():
    simulation_app.update()
    while is_stage_loading():
        simulation_app.update()


# ============================================================
# 2. 새 씬: 예제 씬 + 공장을 sublayer 로 깐다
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
# 스테이지 설정(단위, 재생 시간, 물리 설정)은 root layer 것만 읽히므로 예제에서 가져온다.
#   렌더 설정(renderSettings)은 빼야 한다 -> GUI 에서 저장한 rtx:useViewLightingMode 등이 있으면 화면 없이 열 때 GPU 가 멈춘다
custom = dict(src_layer.customLayerData)
custom.pop("renderSettings", None)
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

# ------------------------------------------------------------
# AMR 을 라인 1 자리(AMR_START)로 옮긴다: 루트 prim 을 base_link 가 그 자리에 오게 평행 이동 (방향은 예제 그대로 0 deg)
# ------------------------------------------------------------
amr_root = UsdGeom.Xformable(stage.GetPrimAtPath(cfg.AMR_PRIM))
base_now = world_matrix(stage, cfg.AMR_BASE_LINK_PRIM).ExtractTranslation()
translate_attr = stage.GetPrimAtPath(cfg.AMR_PRIM).GetAttribute("xformOp:translate")
if not translate_attr:
    stop(f"{cfg.AMR_PRIM} 에 xformOp:translate 가 없습니다")
root_t = translate_attr.Get()
new_t = type(root_t)(root_t[0] + cfg.AMR_START[0] - base_now[0], root_t[1] + cfg.AMR_START[1] - base_now[1], root_t[2])
translate_attr.Set(new_t)
base_pos = world_matrix(stage, cfg.AMR_BASE_LINK_PRIM).ExtractTranslation()
log(f"AMR base_link: {[round(v, 3) for v in base_now]} -> {[round(v, 3) for v in base_pos]} (AMR_START {cfg.AMR_START})")
assert abs(base_pos[0] - cfg.AMR_START[0]) < 0.005 and abs(base_pos[1] - cfg.AMR_START[1]) < 0.005

UsdGeom.Xform.Define(stage, cfg.CELL_PRIM)
gray = color_material(stage, "frame_gray", (0.55, 0.57, 0.6), roughness=0.4, metallic=0.6)
dark = color_material(stage, "frame_dark", (0.12, 0.12, 0.13), roughness=0.5, metallic=0.3)
orange = color_material(stage, "guide_orange", (0.95, 0.45, 0.05), roughness=0.5)
yellow = color_material(stage, "floor_yellow", (0.95, 0.8, 0.05), roughness=0.8)
green_floor = color_material(stage, "floor_green", (0.15, 0.65, 0.25), roughness=0.8)
white = color_material(stage, "box_white", (0.82, 0.83, 0.85), roughness=0.9)
belt_black = color_material(stage, "belt_black", (0.05, 0.05, 0.055), roughness=0.8)
frame_blue = color_material(stage, "frame_blue", (0.12, 0.3, 0.7), roughness=0.4, metallic=0.4)
frame_dark = color_material(stage, "frame_dark_blue", (0.05, 0.08, 0.2), roughness=0.5, metallic=0.4)
bin_red = color_material(stage, "bin_red", (0.6, 0.12, 0.1), roughness=0.6)            # 폐기 상자
machine = color_material(stage, "machine_body", (0.78, 0.8, 0.82), roughness=0.45, metallic=0.2)
machine_blue = color_material(stage, "machine_blue", (0.1, 0.3, 0.65), roughness=0.5)
lamp_colors = {name: color_material(stage, f"lamp_{name}", rgb, 0.3, emissive=tuple(v * 2.0 for v in rgb))
               for name, rgb in [("red", (0.9, 0.1, 0.08)), ("yellow", (0.95, 0.75, 0.05)), ("green", (0.1, 0.8, 0.2))]}
gate_friction = UsdShade.Material.Define(stage, f"{cfg.CELL_PRIM}/Looks/gate_friction")
gate_phys = UsdPhysics.MaterialAPI.Apply(gate_friction.GetPrim())
gate_phys.CreateStaticFrictionAttr(0.05)
gate_phys.CreateDynamicFrictionAttr(0.05)
PhysxSchema.PhysxMaterialAPI.Apply(gate_friction.GetPrim()).CreateFrictionCombineModeAttr("min")

# ============================================================
# 3. 트레이 거치대 (AMR 리프트에 붙는다) + 트레이 + 잠금. 4 벌 (cfg.TRAYS)
# ============================================================
lift_world = world_matrix(stage, cfg.AMR_LIFT_PRIM)
h = cfg.TRAY_MOUNT_HEIGHT
tx, ty, _ = cfg.TRAY_SIZE
PLATE_T, GAP, LIP_T, LIP_H, LIP_LEN = 0.008, 0.001, 0.003, 0.004, 0.06
lip_colors = {kind: color_material(stage, f"lip_{kind}", color, roughness=0.5)
              for kind, color in cfg.TRAY_LIP_COLORS.items()}
for kind, (tray_prim, mount_prim, lock_prim, _) in cfg.TRAYS.items():
    seat_pos, seat_yaw = cfg.tray_seat_world(cfg.AMR_START, kind)
    seat_in_lift = pose_matrix(seat_pos, seat_yaw) * lift_world.GetInverse()
    mount = UsdGeom.Xform.Define(stage, mount_prim)
    mount.AddTransformOp().Set(seat_in_lift)
    add_box(stage, mount_prim + "/foot", (0.12, 0.12, 0.006), (0, 0, -h + 0.003), dark)
    add_box(stage, mount_prim + "/post", (0.06, 0.06, h - PLATE_T - 0.006),
            (0, 0, -PLATE_T - (h - PLATE_T - 0.006) / 2), gray)
    add_box(stage, mount_prim + "/plate", (tx + 0.02, ty + 0.02, PLATE_T), (0, 0, -PLATE_T / 2), gray)
    lip_x, lip_y, lip = tx / 2 + GAP + LIP_T / 2, ty / 2 + GAP + LIP_T / 2, lip_colors[kind]
    add_box(stage, mount_prim + "/lip_xp", (LIP_T, LIP_LEN, LIP_H), (lip_x, 0, LIP_H / 2), lip)
    add_box(stage, mount_prim + "/lip_xn", (LIP_T, LIP_LEN, LIP_H), (-lip_x, 0, LIP_H / 2), lip)
    add_box(stage, mount_prim + "/lip_yp", (LIP_LEN, LIP_T, LIP_H), (0, lip_y, LIP_H / 2), lip)
    add_box(stage, mount_prim + "/lip_yn", (LIP_LEN, LIP_T, LIP_H), (0, -lip_y, LIP_H / 2), lip)
    tray = UsdGeom.Xform.Define(stage, tray_prim)
    tray.GetPrim().GetReferences().AddReference("../assets/picow_tray/picow_tray.usd")
    set_pose(tray, seat_pos, seat_yaw)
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
log(f"트레이 4 개를 AMR 리프트 위에 (라인 1 자리 {cfg.AMR_START[:2]})")


# ============================================================
# 4. 라인 3 개
# ============================================================
def set_belt_velocity(prim, direction, div):
    """벨트는 실제로 움직이지 않는다. 표면 속도만 줘서 위에 놓인 물체를 민다 (kinematic 강체). 배율(div)만큼 나눠 넣는다"""
    surface = PhysxSchema.PhysxSurfaceVelocityAPI.Apply(prim)
    surface.CreateSurfaceVelocityEnabledAttr(True)
    surface.CreateSurfaceVelocityLocalSpaceAttr(True)
    v = cfg.BELT_SPEED / div
    surface.CreateSurfaceVelocityAttr(Gf.Vec3f(direction[0] * v, direction[1] * v, 0))


def gray_cover(prim):
    """컨베이어 옆면의 투명 아크릴 덮개를 불투명한 회색으로 (투명 재질이 있으면 위에서 내려다보는 검사 카메라에
    벨트와 그 위 물체가 새까맣게 찍힌다: RTX 굴절 처리 문제)"""
    n = 0
    for p in Usd.PrimRange(prim):
        if "Plate01" in p.GetName():
            UsdShade.MaterialBindingAPI.Apply(p).Bind(cover_gray, UsdShade.Tokens.strongerThanDescendants)
            n += 1
    return n


cover_gray = color_material(stage, "cover_gray", (0.6, 0.65, 0.7), roughness=0.5)
UsdGeom.Xform.Define(stage, "/World/Lines")
for i, line in enumerate(cfg.LINES):
    prims = cfg.line_prims(i)
    root, y = prims["root"], line["y"]
    UsdGeom.Xform.Define(stage, root)
    UsdGeom.Xform.Define(stage, prims["conveyor"])

    # 4-1. 컨베이어 조각 (본 라인: 투입 -> 검사 -> 분기 -> 정지)
    for piece, (asset, dx, yaw, _) in cfg.LINE_PIECES.items():
        place_reference(stage, f"{prims['conveyor']}/{piece}", CONVEYOR_URL + asset + ".usd",
                        (cfg.line_x(dx), y, 0.0), yaw, S)
    # 내려가는 벨트 (BRANCH): 곧은 경사판 하나. ramp/belt = kinematic 강체 (배율 없음, 로컬 +x = 내려가는 쪽) + 표면 속도
    ex, ey = line["branch_exit"]
    lx, ly = line["ramp_low"]
    drop = cfg.BELT_TOP_Z - cfg.RAMP_LOW_Z
    slope_len = math.hypot(cfg.RAMP_RUN, drop)
    pitch = math.degrees(math.atan2(drop, cfg.RAMP_RUN))
    ramp = f"{prims['conveyor']}/ramp"
    UsdGeom.Xform.Define(stage, ramp)
    rbelt = UsdGeom.Xform.Define(stage, ramp + "/belt")
    rbelt.AddTranslateOp().Set(Gf.Vec3d((ex + lx) / 2, (ey + ly) / 2, (cfg.BELT_TOP_Z + cfg.RAMP_LOW_Z) / 2))
    rbelt.AddRotateZOp().Set(cfg.BRANCH_HEADING)
    rbelt.AddRotateYOp().Set(pitch)                              # +y 축으로 돌리면 +x 쪽이 내려간다
    UsdPhysics.RigidBodyAPI.Apply(rbelt.GetPrim()).CreateKinematicEnabledAttr(True)
    add_box(stage, ramp + "/belt/surface", (slope_len, cfg.RAMP_WIDTH, 0.02), (0, 0, -0.01), belt_black)
    for side, sy in [("rail_s", -1), ("rail_n", 1)]:             # 옆 난간 (보드가 옆으로 안 떨어지게. 미끄러운 재질)
        rail = add_box(stage, f"{ramp}/belt/{side}", (slope_len, 0.012, 0.035),
                       (0, sy * (cfg.RAMP_WIDTH / 2 + 0.006), 0.0075), frame_blue)
        UsdShade.MaterialBindingAPI.Apply(rail.GetPrim()).Bind(gate_friction, UsdShade.Tokens.weakerThanDescendants, "physics")
    h = math.radians(cfg.BRANCH_HEADING)
    for k, frac in enumerate([0.22, 0.72]):                      # 다리 (보이기만, 충돌 없음)
        px_, py_ = ex + frac * cfg.RAMP_RUN * math.cos(h), ey + frac * cfg.RAMP_RUN * math.sin(h)
        top = cfg.BELT_TOP_Z - frac * drop - 0.03
        for sy in (-1, 1):
            ox, oy = -sy * (cfg.RAMP_WIDTH / 2 + 0.01) * math.sin(h), sy * (cfg.RAMP_WIDTH / 2 + 0.01) * math.cos(h)
            add_box(stage, f"{ramp}/legs/leg_{k}_{'n' if sy > 0 else 's'}", (0.035, 0.035, top),
                    (px_ + ox, py_ + oy, top / 2), frame_dark, collide=False)
    # 이음판: 조각 이음매의 V 자 홈을 덮는 얇은 판 (kinematic 강체 + 표면 속도). 강체는 배율 없이 두고 판 모양은 자식 Cube 로
    bridges = []
    for name, (dx, _) in cfg.BRIDGES.items():
        bridges.append((name, (cfg.line_x(dx), y), 0.0, (cfg.BRIDGE_LENGTH, 2 * cfg.BELT_HALF_WIDTH - 0.004)))
    ex0, ex1 = cfg.BRANCH_ENTRY                                  # 분기 가지 입구: 본 벨트 남쪽 가장자리를 따라
    bridges.append(("branch_entry", ((cfg.line_x(ex0) + cfg.line_x(ex1)) / 2, y - cfg.BELT_HALF_WIDTH), 0.0,
                    (cfg.line_x(ex1) - cfg.line_x(ex0), 0.06)))
    bx, by = line["branch_exit"]                                 # 분기 가지 끝 -> 경사 벨트 높은 끝
    bridges.append(("branch_exit", (bx, by), cfg.BRANCH_HEADING, (cfg.BRIDGE_LENGTH, 2 * cfg.BELT_HALF_WIDTH - 0.004)))
    for name, (cx, cy), yaw, (length, width) in bridges:
        path = f"{prims['conveyor']}/bridges/{name}"
        plate = UsdGeom.Xform.Define(stage, path)
        plate.AddTranslateOp().Set(Gf.Vec3d(cx, cy, cfg.BELT_TOP_Z - cfg.BRIDGE_TOP_DROP))
        plate.AddRotateZOp().Set(yaw)
        UsdPhysics.RigidBodyAPI.Apply(plate.GetPrim()).CreateKinematicEnabledAttr(True)
        add_box(stage, path + "/plate", (length, width, 0.006), (0, 0, -0.003), gray)
    wait_loading()
    for zone, belts in prims["zone_belts"].items():
        for belt_path, part, (fx, fy), div in belts:
            belt = stage.GetPrimAtPath(belt_path)
            if not belt:
                stop(f"벨트 prim 이 없습니다: {belt_path}")
            set_belt_velocity(belt, (fx, fy), div)
    covers = gray_cover(stage.GetPrimAtPath(prims["conveyor"]))

    # 4-2. 투입 장비: 속이 빈 상자 (뒤 / 옆 / 지붕 / 앞판). 벨트는 앞판 아래 틈으로 나온다. 위에 경광등
    bx0, bx1, bw, bh = cfg.INFEED_BOX
    T = 0.03
    feed = f"{root}/Infeed"
    UsdGeom.Xform.Define(stage, feed)
    add_box(stage, feed + "/back", (T, bw, bh), (bx0 + T / 2, y, bh / 2), machine)
    add_box(stage, feed + "/side_s", (bx1 - bx0, T, bh), ((bx0 + bx1) / 2, y - bw / 2 + T / 2, bh / 2), machine)
    add_box(stage, feed + "/side_n", (bx1 - bx0, T, bh), ((bx0 + bx1) / 2, y + bw / 2 - T / 2, bh / 2), machine)
    add_box(stage, feed + "/roof", (bx1 - bx0, bw, T), ((bx0 + bx1) / 2, y, bh - T / 2), machine)
    slot_top, slot_half = cfg.RAIL_TOP_Z + 0.06, 0.31                 # 틈: 벨트 + 난간 + 기둥이 지나간다
    add_box(stage, feed + "/front_top", (T, bw, bh - slot_top), (bx1 - T / 2, y, (bh + slot_top) / 2), machine)
    for side, sy in [("s", -1), ("n", 1)]:
        w = bw / 2 - slot_half
        add_box(stage, f"{feed}/front_{side}", (T, w, slot_top), (bx1 - T / 2, y + sy * (slot_half + w / 2), slot_top / 2), machine)
    add_box(stage, feed + "/stripe", (0.004, bw, 0.08), (bx1 + 0.002, y, bh - 0.18), machine_blue, collide=False)
    for k, name in enumerate(["green", "yellow", "red"]):            # 경광등 (켜진 색은 나중에 상태로)
        lamp = UsdGeom.Cylinder.Define(stage, f"{feed}/stack_light/{name}")
        lamp.CreateRadiusAttr(0.04)
        lamp.CreateHeightAttr(0.07)
        lamp.AddTranslateOp().Set(Gf.Vec3d(bx1 - 0.15, y + bw / 2 - 0.15, bh + 0.08 + 0.075 * k))
        UsdShade.MaterialBindingAPI.Apply(lamp.GetPrim()).Bind(lamp_colors[name])

    # 4-3. 검사 박스 (검사 조각의 두 기둥 사이). 원점 = 박스 한가운데 아래의 벨트 윗면 (INSPECT_POINT)
    BOX = prims["inspect_box"]
    box_l, box_w, box_h = cfg.INSPECT_BOX_SIZE
    T, SLOT = cfg.INSPECT_BOX_WALL, cfg.INSPECT_BOX_SLOT
    set_pose(UsdGeom.Xform.Define(stage, BOX), line["inspect_point"], 0.0)
    rail = cfg.RAIL_TOP_Z - cfg.BELT_TOP_Z + 0.001
    side_y = box_w / 2 - T / 2
    add_box(stage, BOX + "/wall_robot_side", (box_l, T, box_h - rail), (0, side_y, (box_h + rail) / 2), white)
    add_box(stage, BOX + "/wall_far_side", (box_l, T, box_h - rail), (0, -side_y, (box_h + rail) / 2), white)
    end_x = box_l / 2 - T / 2
    add_box(stage, BOX + "/wall_entry", (T, box_w - 2 * T, box_h - SLOT), (-end_x, 0, (box_h + SLOT) / 2), white)
    add_box(stage, BOX + "/wall_exit", (T, box_w - 2 * T, box_h - SLOT), (end_x, 0, (box_h + SLOT) / 2), white)
    add_box(stage, BOX + "/top", (box_l, box_w, T), (0, 0, box_h + T / 2), white)
    cam_h = cfg.INSPECT_CAMERA_HEIGHT
    add_box(stage, BOX + "/camera_body", (0.05, 0.05, box_h - cam_h - 0.002),
            (0, 0, (box_h + cam_h + 0.002) / 2), dark, collide=False)
    box_camera = UsdGeom.Camera.Define(stage, prims["inspect_camera"])
    box_camera.AddTranslateOp().Set(Gf.Vec3d(0, 0, cam_h))
    res_w, res_h = cfg.INSPECT_CAMERA_RESOLUTION
    box_camera.CreateFocalLengthAttr(cfg.INSPECT_CAMERA_FOCAL)
    box_camera.CreateHorizontalApertureAttr(cfg.INSPECT_CAMERA_APERTURE)
    box_camera.CreateVerticalApertureAttr(cfg.INSPECT_CAMERA_APERTURE * res_h / res_w)
    box_camera.CreateClippingRangeAttr(Gf.Vec2f(0.01, 5.0))
    for name, x in [("light_entry", -(box_l / 2 - 0.035)), ("light_exit", box_l / 2 - 0.035)]:
        bar = UsdLux.RectLight.Define(stage, f"{BOX}/{name}")
        bar.AddTranslateOp().Set(Gf.Vec3d(x, 0, box_h - 0.003))
        bar.CreateWidthAttr(0.03)
        bar.CreateHeightAttr(box_w - 0.08)
        bar.CreateIntensityAttr(cfg.INSPECT_LIGHT_INTENSITY)

    # 4-4. 분기 문: kinematic 강체. 원점 = 회전축 (벨트 북쪽 가장자리, 벨트 윗면 높이). 로컬 +x 로 뻗은 얇은 판
    #   닫힘 yaw 0: 난간 위에 붙어 있다 / 열림 yaw -45: 벨트를 가로질러 정상 PCB 를 남쪽 가지(BRANCH)로 민다
    gate = UsdGeom.Xform.Define(stage, prims["diverter"])
    px, py = line["diverter_pivot"]
    set_pose(gate, (px, py, cfg.BELT_TOP_Z), cfg.DIVERTER_CLOSED_YAW)
    UsdPhysics.RigidBodyAPI.Apply(gate.GetPrim()).CreateKinematicEnabledAttr(True)
    blade = add_box(stage, prims["diverter"] + "/blade", (cfg.DIVERTER_LENGTH, 0.004, 0.028),
                    (cfg.DIVERTER_LENGTH / 2, 0.0, 0.011), orange)
    UsdShade.MaterialBindingAPI.Apply(blade.GetPrim()).Bind(gate_friction, UsdShade.Tokens.weakerThanDescendants, "physics")
    add_box(stage, prims["diverter"] + "/hub", (0.03, 0.03, 0.06), (0.0, 0.0, 0.02), dark, collide=False)

    # 4-5. 폐기 상자: 경사 벨트 낮은 끝 아래로 앞쪽이 조금 들어가게 놓은 넓은 상자 (바닥 + 벽 4 개). 폐기 PCB 가 떨어져 쌓인다
    bin_x, bin_y = line["scrap_bin"]
    tl, tw, th = cfg.SCRAP_BIN_SIZE
    tray_box = UsdGeom.Xform.Define(stage, prims["scrap_bin"])
    tray_box.AddTranslateOp().Set(Gf.Vec3d(bin_x, bin_y, 0.0))
    tray_box.AddRotateZOp().Set(cfg.BRANCH_HEADING)
    WT = 0.01
    add_box(stage, prims["scrap_bin"] + "/floor", (tl, tw, 0.04), (0, 0, WT - 0.02), bin_red)   # 두껍게 (떨어지는 보드가 뚫지 않게)
    add_box(stage, prims["scrap_bin"] + "/wall_in", (WT, tw, th), (-tl / 2 + WT / 2, 0, th / 2), bin_red)
    add_box(stage, prims["scrap_bin"] + "/wall_out", (WT, tw, th), (tl / 2 - WT / 2, 0, th / 2), bin_red)
    add_box(stage, prims["scrap_bin"] + "/wall_l", (tl, WT, th), (0, tw / 2 - WT / 2, th / 2), bin_red)
    add_box(stage, prims["scrap_bin"] + "/wall_r", (tl, WT, th), (0, -tw / 2 + WT / 2, th / 2), bin_red)

    # 4-6. 라인 끝 안전 막음: 벨트 끝 바로 앞, 벨트 폭 안쪽, 벨트 위로 8 mm (평소에는 PICK 정지점에서 서므로 닿지 않는다)
    add_box(stage, f"{root}/EndGuard", (0.006, 2 * cfg.BELT_HALF_WIDTH - 0.01, 0.012),
            (cfg.END_GUARD_X, y, cfg.BELT_TOP_Z + 0.002), orange)

    # 4-6b. 정지점 스토퍼: 벨트를 가로지르는 낮은 막대 (벨트 위로 2 mm, 4 mm 는 벨트 속에 묻는다 -> 보드가 밑으로 끼지 않는다)
    #   보드 앞변이 여기 닿아 멈추면서 반듯해진다. 미끄러운 재질이라 보드가 막대에 붙어 돌기 쉽다
    if cfg.PICK_STOPPER:
        SUNK = 0.004
        stopper = add_box(stage, f"{root}/BeltStopper",
                          (cfg.STOPPER_THICKNESS, 2 * cfg.BELT_HALF_WIDTH - 0.01, cfg.STOPPER_HEIGHT + SUNK),
                          (cfg.STOPPER_BAR_X, y, cfg.BELT_TOP_Z + (cfg.STOPPER_HEIGHT - SUNK) / 2), yellow)
        UsdShade.MaterialBindingAPI.Apply(stopper.GetPrim()).Bind(gate_friction, UsdShade.Tokens.weakerThanDescendants, "physics")

    # 4-7. 로봇 받침대 + 로봇 (라인 북쪽)
    rx, ry = line["robot"]
    ped = f"{root}/Pedestal"
    UsdGeom.Xform.Define(stage, ped)
    TOP_T = 0.015
    add_box(stage, ped + "/column", (cfg.PEDESTAL_WIDTH, cfg.PEDESTAL_WIDTH, cfg.PEDESTAL_HEIGHT - TOP_T),
            (rx, ry, (cfg.PEDESTAL_HEIGHT - TOP_T) / 2), dark)
    add_box(stage, ped + "/top_plate", (0.22, 0.22, TOP_T), (rx, ry, cfg.PEDESTAL_HEIGHT - TOP_T / 2), gray)
    add_box(stage, ped + "/foot", (0.3, 0.3, 0.012), (rx, ry, 0.006), gray)
    robot = UsdGeom.Xform.Define(stage, prims["robot"])
    robot.GetPrim().GetReferences().AddReference("../assets/m0609_suction/m0609_suction.usd")
    set_pose(robot, (rx, ry, cfg.PEDESTAL_HEIGHT), 0.0)

    # 4-8. AMR 자리 (바닥 노란 테두리. 원점 = 정차했을 때의 base_link)
    dx_, dy_, dyaw = line["amr_dock"]
    dock = UsdGeom.Xform.Define(stage, prims["dock_mark"])
    set_pose(dock, (dx_, dy_, 0.0), dyaw)
    x0, x1, w, LINE_W = -1.07, 0.44, cfg.AMR_HALF_WIDTH + 0.04, 0.03
    for name, size, center in [("line_left", (x1 - x0, LINE_W, 0.002), ((x0 + x1) / 2, w, 0.002)),
                               ("line_right", (x1 - x0, LINE_W, 0.002), ((x0 + x1) / 2, -w, 0.002)),
                               ("line_front", (LINE_W, 2 * w, 0.002), (x1, 0, 0.002)),
                               ("line_back", (LINE_W, 2 * w, 0.002), (x0, 0, 0.002))]:
        add_box(stage, f"{prims['dock_mark']}/{name}", size, center, yellow, collide=False)
    log(f"라인 {i + 1} (y {y}): 컨베이어 {cfg.LINE_START_X} ~ {cfg.LINE_END_X}, 분기 문 x {px:.2f}, "
        f"정지점 x {cfg.PICK_X:.2f}, 폐기 상자 ({bin_x:.2f}, {bin_y:.2f}), 로봇 ({rx:.2f}, {ry:.2f}), "
        f"AMR 자리 ({dx_:.2f}, {dy_:.2f}), 덮개 {covers} 개 회색")

# 로봇 관절을 대기 자세로 (라인 2, 3 로봇은 명령을 안 받으므로 이 자세로 서 있는다)
wait_loading()
for robot_path in cfg.ROBOT_PRIMS:
    for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_path)):
        if prim.GetName() in cfg.ARM_JOINTS and prim.IsA(UsdPhysics.RevoluteJoint):
            deg = cfg.HOME_DEG[cfg.ARM_JOINTS.index(prim.GetName())]
            UsdPhysics.DriveAPI.Apply(prim, "angular").CreateTargetPositionAttr(deg)
            PhysxSchema.JointStateAPI.Apply(prim, "angular").CreatePositionAttr(deg)

# ============================================================
# 5. 라인 1 벨트 위 Pico W 보드 (검사 박스 입구 앞부터 벨트 시작 쪽으로)
# ============================================================
if cfg.PART_COUNT > 0:
    UsdGeom.Xform.Define(stage, cfg.PARTS_PRIM)
for i in range(cfg.PART_COUNT):
    part = UsdGeom.Xform.Define(stage, f"{cfg.PARTS_PRIM}/picow_{i:02d}")
    part.GetPrim().GetReferences().AddReference("../assets/picow/picow.usd")
    x = cfg.INSPECT_POINT[0] - cfg.INSPECT_BOX_SIZE[0] / 2 - cfg.PART_FIRST_BEFORE_BOX - i * cfg.PART_SPACING
    assert x > cfg.FEED_SPAWN_X - 0.01, "보드가 투입 장비 안입니다. PART_COUNT / PART_SPACING 을 줄이세요"
    set_pose(part, (x, cfg.LINE_Y[0], cfg.BELT_TOP_Z + cfg.BOARD_SIZE[2] / 2 + 0.001), 0.0)
    # 보드가 "잠들지" 않게: 벨트가 서 있는 동안 잠들면(PhysX sleep) 벨트를 다시 돌려도 깨어나지 않는다
    PhysxSchema.PhysxRigidBodyAPI.Apply(part.GetPrim()).CreateSleepThresholdAttr(0.0)

# ============================================================
# 6. 전체 보기 카메라 (라인 1 로봇 셀)
# ============================================================
rx, ry = cfg.ROBOT_XY
camera = UsdGeom.Camera.Define(stage, cfg.OVERVIEW_CAMERA_PRIM)
eye = Gf.Vec3d(rx + 2.6, ry + 2.6, 2.4)
target = Gf.Vec3d(rx - 1.2, ry - 0.9, 0.6)
camera.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse())
camera.CreateFocalLengthAttr(18.0)
camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 200.0))

stage.GetRootLayer().Save()
log(f"씬 저장: {cfg.SCENE_USD}")

# ============================================================
# 7. 확인 출력
# ============================================================
check = stage
p1 = cfg.line_prims(0)
for path in [cfg.AMR_PRIM, *[p for tray in cfg.TRAYS.values() for p in tray[:3]], *cfg.ROBOT_PRIMS,
             cfg.SURFACE_GRIPPER_PRIM, cfg.SUCTION_TCP_PRIM, *[b[0] for z in p1["zone_belts"].values() for b in z],
             f"{cfg.PARTS_PRIM}/picow_00", cfg.INSPECT_BOX_PRIM, cfg.INSPECT_CAMERA_PRIM, cfg.DIVERTER_PRIM,
             cfg.SCRAP_BIN_PRIM]:
    prim = check.GetPrimAtPath(path)
    log(f"  {'OK ' if prim and prim.IsActive() else '없음'} {path} [{prim.GetTypeName() if prim else ''}]")
for name, path in [("라인 1 컨베이어", p1["conveyor"]), ("경사 벨트", p1["conveyor"] + "/ramp"),
                   ("폐기 상자", p1["scrap_bin"]), ("투입 장비", p1["root"] + "/Infeed"), ("로봇", cfg.ROBOT_PRIM),
                   ("AMR", cfg.AMR_PRIM)]:
    log(f"  {name}: {world_range(check, path)}")
for zone, belts in p1["zone_belts"].items():
    for b, part, _, _ in belts:
        log(f"  벨트 {zone:6s} {part:13s} {b.split('/')[-2]}/{b.split('/')[-1]}: {world_range(check, b)}")
log(f"  정지점(PICK_POINT): {[round(v, 4) for v in cfg.PICK_POINT]}  검사(INSPECT_POINT): {[round(v, 4) for v in cfg.INSPECT_POINT]}")
log(f"  AMR 3 자리: {[tuple(round(v, 3) for v in d) for d in cfg.AMR_DOCKS]}")

# ============================================================
# 8. Nav2 지도 (나중 기능용): 공장 칸 안 = 빈 곳, 벽 쪽 띠 + 바닥에 닿는 물건 = 장애물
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

    BAND = 0.10                                                  # 칸 가장자리에서 벽면까지. AMR 라이다(높이 8 cm)로 잰 값: 남 0.10, 서 0.11, 동 0.11, 북 0.10
    #   (0.35 로 두었더니 AMCL 이 벽에 맞추느라 위치를 0.2 ~ 0.25 m 틀리게 잡았다. 2026-11-30)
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
    obstacles = []
    for i in range(cfg.LINE_COUNT):
        root = cfg.line_prims(i)["root"]
        obstacles += [f"{root}/Conveyor/{p}" for p in [*cfg.LINE_PIECES, "ramp/legs"]]
        obstacles += [f"{root}/Infeed", f"{root}/Pedestal", f"{root}/ScrapBin"]
    props = check.GetPrimAtPath("/World/FactoryProps")
    for group in props.GetChildren() if props else []:
        if group.GetName() == "AMRAisle":
            continue
        for p in group.GetChildren():
            if p.GetName() == "sign":                            # 구역 표지판: 바닥에 닿는 것은 기둥뿐이다 (색 판은 1.9 m 높이)
                obstacles.append(str(p.GetPath()) + "/post")
            elif "zone" not in p.GetName():
                obstacles.append(str(p.GetPath()))
    for path in obstacles:
        (ox0, oy0, oz0), (ox1, oy1, _) = world_range(check, path)
        if oz0 < 0.3:                                            # 바닥 가까이까지 내려오는 것만 (AMR 이 부딪힌다)
            rect(ox0, oy0, ox1, oy1, 0)
    cfg.NAV_MAP_YAML.parent.mkdir(parents=True, exist_ok=True)
    png = cfg.NAV_MAP_YAML.with_suffix(".png")
    img.save(png)
    cfg.NAV_MAP_YAML.write_text(yaml.safe_dump(
        {"image": png.name, "resolution": res, "origin": [round(gx0, 3), round(gy0, 3), 0.0], "negate": 0,
         "occupied_thresh": 0.65, "free_thresh": 0.196}, sort_keys=False))
    log(f"Nav2 지도: {cfg.NAV_MAP_YAML} ({W} x {H})")
except Exception as e:
    log(f"Nav2 지도는 건너뜀 ({type(e).__name__}: {e})")

simulation_app.close()
