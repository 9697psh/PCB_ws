"""[PCB 공장 v4] 씬 조립: v4 공장 건물 + 미니 SMT 셀 (v5 배치) + AMR 과 트레이 블록 -> scenes/pcb_factory_v4.usd

(2026-12-01 에 다시 썼다. 그 전에는 build_scene.py 를 v4 값으로 돌리는 껍데기였다: backup/v4_line_20261201/)

먼저 만들어 둘 것:
    isaac_python build_factory_env_v4.py     공장 건물 + 하역 구역 -> scenes/pcb_factory_v4_env.usd
    isaac_python build_smt_assets.py         SMT 에셋 STEP -> assets/smt/<이름>/<이름>.usd (충돌 상자 포함)
실행 (새 터미널, ros_set 하지 말 것. Isaac Sim 이 켜져 있으면 끄고):
    cd ~/pcb_ws/isaac/v4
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
                                       v3: 점대칭 블록. r1 줄 트레이는 180 deg 돌려 얹는다 (cad/smt_layout.AMR_ROW_YAW)
    /World/iw_hub_ROS                  AMR. 처음부터 정차 자리(cfg.AMR_DOCK)에 있다
    /World/ZoneUnload/<구역>            v3 구역 하역: Table (하역대), Gantry (문형 갠트리: 다리 4, 레일 2, 움직이는 Bridge / Carriage / Column / Gripper),
                                       Tray_<ID> (빈 트레이, 하역대 위). 움직이는 부품은 smt_zone.py 가 옮긴다
끝에 배치를 검사하고 (v5 좌표 표와 0.1 mm), Nav2 지도 (nav/pcb_factory_v4_map.*) 를 만든다.
"""

import json
import math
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


def add_world_box(stage, path, size, center, pitch_deg=0.0, material=None):
    """월드 좌표 (중심, y 축으로 pitch_deg 기울인) 상자를 부모 prim 아래에 그림만 (충돌 없음). 부모의 크기 비율이 있어도 월드 크기 그대로"""
    parent = world_matrix(stage, str(Sdf.Path(path).GetParentPath()))
    m = (Gf.Matrix4d().SetScale(Gf.Vec3d(*size)) * Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 1, 0), pitch_deg))
         * Gf.Matrix4d().SetTranslate(Gf.Vec3d(*center)) * parent.GetInverse())
    box = UsdGeom.Cube.Define(stage, path)
    box.CreateSizeAttr(1.0)
    box.AddTransformOp().Set(m)
    if material:
        UsdShade.MaterialBindingAPI.Apply(box.GetPrim()).Bind(material)
    return box


def add_world_cylinder(stage, path, radius, height, center, axis="Z", material=None):
    parent = world_matrix(stage, str(Sdf.Path(path).GetParentPath()))
    m = Gf.Matrix4d().SetTranslate(Gf.Vec3d(*center)) * parent.GetInverse()
    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr(radius)
    cyl.CreateHeightAttr(height)
    cyl.CreateAxisAttr(axis)
    cyl.AddTransformOp().Set(m)
    if material:
        UsdShade.MaterialBindingAPI.Apply(cyl.GetPrim()).Bind(material)
    return cyl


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

# AMR 을 정차 자리로: base_link 가 그 자리에 오게 루트 prim 을 옮긴다 (amr1: 예제 그대로 0 deg = 동쪽이라 평행 이동만)
U1, U2 = cfg.AMR_UNITS["amr1"], cfg.AMR_UNITS["amr2"]
base_now = world_matrix(stage, U1["base_link"]).ExtractTranslation()
translate_attr = stage.GetPrimAtPath(U1["prim"]).GetAttribute("xformOp:translate")
if not translate_attr:
    stop(f"{U1['prim']} 에 xformOp:translate 가 없습니다")
root_t = translate_attr.Get()
translate_attr.Set(type(root_t)(root_t[0] + U1["dock"][0] - base_now[0], root_t[1] + U1["dock"][1] - base_now[1], root_t[2]))
base_pos = world_matrix(stage, U1["base_link"]).ExtractTranslation()
assert abs(base_pos[0] - U1["dock"][0]) < 0.005 and abs(base_pos[1] - U1["dock"][1]) < 0.005
log(f"AMR 1 base_link -> ({base_pos[0]:.3f}, {base_pos[1]:.3f}) (정차 자리 {U1['dock']})")

# 6 차 (2026-12-04 밤, 사용자 "amr 끼리 반경에 있거나 충돌 전 감속 및 정지"): AMR 은 cmd_vel 이 아니라 cmd_vel_safe 를 듣는다.
#   Nav2 / 순회 노드는 그대로 cmd_vel 로 내고, 셀 (smt_amr.Traffic) 이 두 차체 사이 거리로 줄여 cmd_vel_safe 로 보낸다.
#   AMR 1 에서 바꾸면 AMR 2 (내부 참조 복사본) 도 따라오고, 아래에서 /amr2/ 를 붙인다 -> /amr2/cmd_vel_safe
_twist_subs = []
for _p in Usd.PrimRange(stage.GetPrimAtPath(U1["prim"])):
    _t = _p.GetAttribute("node:type")
    if _t and _t.Get() and str(_t.Get()).split(".")[-1].startswith("ROS2SubscribeTwist"):
        _a = _p.GetAttribute("inputs:topicName") or _p.CreateAttribute("inputs:topicName", Sdf.ValueTypeNames.String)
        _a.Set(cfg.AMR_CMD_TOPIC)
        _twist_subs.append(str(_p.GetPath()))
if len(_twist_subs) != 1:
    stop(f"AMR 1 의 cmd_vel 구독 노드가 {len(_twist_subs)} 개입니다 (1 개여야 한다): {_twist_subs}")
log(f"AMR 1 속도 구독 {_twist_subs[0]} -> {cfg.AMR_CMD_TOPIC} (셀 근접 게이트를 거친 속도)")

# AMR 2 (v4, 2026-12-03 저녁): 예제 iw_hub 의 복사본 (내부 참조). 루트 prim 아래 모든 것 (ROS 그래프 포함) 이 같이 온다.
#   이 씬 (root layer) 에서 AMR 1 에 덧쓴 것 (리프트 개조: 구멍, 가위 고정 부분, 충돌 나누기) 도 참조로 같이 온다 -> AMR 2 는 자리와 ROS 토픽만 바꾼다
#   ROS 토픽: 그래프 노드의 inputs:topicName 앞에 /amr2/ 를 붙인다 (예: chassis/odom -> /amr2/chassis/odom, cmd_vel -> /amr2/cmd_vel, tf -> /amr2/tf)
amr2_prim = stage.DefinePrim(U2["prim"], "Xform")
amr2_prim.GetReferences().AddInternalReference(Sdf.Path(U1["prim"]))
wait_loading()
_m_root1 = world_matrix(stage, U1["prim"])
_m_base1 = world_matrix(stage, U1["base_link"])
_rel_base = _m_base1 * _m_root1.GetInverse()                     # 루트에서 본 base_link
_want_base = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), U2["dock"][2])) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(U2["dock"][0], U2["dock"][1], _m_base1.ExtractTranslation()[2]))
_yaw1 = math.degrees(math.atan2(_m_base1.ExtractRotationMatrix()[0][1], _m_base1.ExtractRotationMatrix()[0][0]))
_want_root = _rel_base.GetInverse() * Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), _yaw1)) * _want_base   # AMR 1 base_link 의 작은 기울기는 그대로
_x2 = UsdGeom.Xformable(amr2_prim)
_x2.ClearXformOpOrder()
_x2.AddTransformOp(UsdGeom.XformOp.PrecisionDouble).Set(_want_root)
wait_loading()
_b2 = world_matrix(stage, U2["base_link"])
_t2 = _b2.ExtractTranslation()
_yaw2 = math.degrees(math.atan2(_b2.ExtractRotationMatrix()[0][1], _b2.ExtractRotationMatrix()[0][0]))
if abs(_t2[0] - U2["dock"][0]) > 0.005 or abs(_t2[1] - U2["dock"][1]) > 0.005 or abs(((_yaw2 - U2["dock"][2]) + 180) % 360 - 180) > 0.5:
    stop(f"AMR 2 자리 맞추기 실패: base_link ({_t2[0]:.3f}, {_t2[1]:.3f}, {_yaw2:.1f}) / 원하는 자리 {U2['dock']}")
log(f"AMR 2 (복사본 {U2['prim']}) base_link -> ({_t2[0]:.3f}, {_t2[1]:.3f}, yaw {_yaw2:.1f}) (정차 자리 {U2['dock']})")
_ros_nodes, _topics = [], []
# 토픽을 적지 않은 노드는 노드 종류의 기본 토픽을 쓴다 (속성이 없거나 비어 있다) -> 종류별 기본값을 적어 넣는다
_DEFAULT_TOPIC = {"ROS2SubscribeTwist": "cmd_vel", "ROS2PublishTransformTree": "tf", "ROS2PublishRawTransformTree": "tf",
                  "ROS2PublishClock": "clock", "ROS2PublishOdometry": "odom", "ROS2PublishLaserScan": "scan", "ROS2PublishImu": "imu"}
for _p in Usd.PrimRange(amr2_prim):
    _t = _p.GetAttribute("node:type")
    _type = str(_t.Get()) if _t and _t.Get() else ""
    if "ros2" not in _type.lower() and not _p.GetAttribute("inputs:topicName"):
        continue
    _short = _type.split(".")[-1]
    _a = _p.GetAttribute("inputs:topicName")
    _v = _a.Get() if _a else None
    if not _v:
        _v = next((t for k, t in _DEFAULT_TOPIC.items() if _short.startswith(k)), None)
        if _v is None:
            if _type:
                _ros_nodes.append(f"{_p.GetName()} ({_short}, 토픽 없음)")
            continue
        if not _a:
            _a = _p.CreateAttribute("inputs:topicName", Sdf.ValueTypeNames.String)
    _new = "/" + U2["ns"] + "/" + str(_v).lstrip("/")
    _a.Set(_new)
    _topics.append(f"{_p.GetName()} ({_short}): {_v} -> {_new}")
log("AMR 2 의 토픽 없는 ROS 노드: " + "; ".join(_ros_nodes))
if not any(t.endswith("/" + cfg.AMR_CMD_TOPIC) for t in _topics):
    stop("AMR 2 의 cmd_vel 구독 노드를 찾지 못했습니다 (두 AMR 이 같은 /cmd_vel 을 듣게 된다). 위 노드 목록을 확인")
log(f"AMR 2 ROS 토픽 {len(_topics)} 개를 /{U2['ns']}/ 아래로:\n    " + "\n    ".join(_topics))
if not _topics:
    _outside = [str(p.GetPath()) for p in stage.Traverse() if p.GetAttribute("inputs:topicName") and not str(p.GetPath()).startswith(U1["prim"])]
    stop(f"AMR 2 복사본 안에 ROS 그래프 노드 (inputs:topicName) 가 없습니다. 루트 밖에 있는 ROS 노드: {_outside[:20]}")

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
KINEMATIC = ("aoi_stopper", "wait_stopper", "pick_nest", "pick_clamp_in", "pick_clamp_out", "ok_buffer")   # 4 차: 대기 스토퍼   # v4: 셔틀 없음 (일자 라인). 정상 트레이는 레인이 옮긴다 (8 번)
BELT_LANES = ("lane_aoi", "lane_cut")
placed = {}
for key, (asset, x, y, z, yaw) in smt.PLACEMENTS.items():
    if asset.endswith("_placeholder") or asset == "amr_tray" or key.startswith(ON_AMR):
        continue
    place_reference(stage, f"{cfg.SMT_PRIM}/{key}", asset_url(asset), (x * MM, y * MM, z * MM), yaw)
    placed[key] = asset
wait_loading()
for key in KINEMATIC:
    make_kinematic(stage.GetPrimAtPath(f"{cfg.SMT_PRIM}/{key}"))
for key in BELT_LANES:
    for belt in ("belt_L", "belt_R"):
        prim = stage.GetPrimAtPath(f"{cfg.SMT_PRIM}/{key}/{belt}")
        if not prim:
            stop(f"{key} 에 {belt} 가 없습니다 (build_smt_assets.py 를 다시 실행)")
        make_kinematic(prim)
        add_surface_velocity(prim)
log(f"고정 설비 {len(placed)} 개를 {cfg.SMT_PRIM} 아래에 (셀 원점 {cfg.SMT_ORIGIN}). 움직이는 부품 {len(KINEMATIC)} 개, 벨트 {2 * len(BELT_LANES)} 줄 (셔틀 없음)")

# v4 2 차 (9 번): 정상 트레이 공급대 (채우는 자리 북쪽) + 쌓인 빈 트레이. 맨 위 트레이 바닥 = 레인 윗면. smt_tray_lane.py 가 밀어 넣고 쌓인 것을 올린다
import smt_tray_lane  # noqa: E402

UsdGeom.Xform.Define(stage, cfg.TRAY_LANE_PRIM)
_fx, _fy, _fz = smt_tray_lane.spot_world("feeder")
_tz = smt_tray_lane.lane_z()
_tt = smt.T_PICO * MM
_n = smt_tray_lane.FEED_STACK
# 4 차 (2026-12-04, 사용자 "공중에서 공급되는데 설치물 만들어서 거기서 공급되게"): 바닥 캐비닛 + 승강판 (쌓인 트레이 맨 아래를 따라 오른다)
#   + 매거진 벽 3 면 (남쪽 벽은 맨 위 트레이 아래까지: 그 위로 밀려 나간다) + 레인 연결판 + 밀대 실린더 + 신호등
_stack_bot = _tz - _tt * _n                                      # 맨 아래 트레이 바닥 (처음)
_cab_top = _stack_bot - 0.03
_CX, _CY = 0.19, 0.15                                            # 캐비닛 (트레이 148 x 110 + 벽)
blue_f = color_material(stage, "feeder_blue", (0.16, 0.33, 0.62), roughness=0.5)
glass = color_material(stage, "feeder_glass", (0.70, 0.80, 0.85), roughness=0.1, metallic=0.1)
add_box(stage, f"{cfg.TRAY_LANE_PRIM}/Feeder/cabinet", (_CX, _CY, _cab_top), (_fx, _fy, _cab_top / 2), blue_f, collide=False)
add_box(stage, f"{cfg.TRAY_LANE_PRIM}/Feeder/cabinet_door", (_CX - 0.03, 0.002, _cab_top - 0.12), (_fx, _fy - _CY / 2 - 0.001, _cab_top / 2), gray, collide=False)
_lift = UsdGeom.Xform.Define(stage, f"{cfg.TRAY_LANE_PRIM}/Feeder/Lift")
_lift.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(_fx, _fy, _stack_bot - 0.005))
add_box(stage, f"{cfg.TRAY_LANE_PRIM}/Feeder/Lift/plate", (0.15, 0.11, 0.01), (0, 0, 0), dark, collide=False)   # Lift 기준 (smt_tray_lane 이 Lift 를 올린다)
add_world_cylinder(stage, f"{cfg.TRAY_LANE_PRIM}/Feeder/Lift/rod", 0.008, 0.12, (_fx, _fy, _stack_bot - 0.07), material=gray)
_wall_top = _tz + 0.02
for _nm, _sz, _c in (("wall_w", (0.003, _CY, _wall_top - _cab_top), (_fx - _CX / 2 + 0.0015, _fy, (_wall_top + _cab_top) / 2)),
                     ("wall_e", (0.003, _CY, _wall_top - _cab_top), (_fx + _CX / 2 - 0.0015, _fy, (_wall_top + _cab_top) / 2)),
                     ("wall_n", (_CX, 0.003, _wall_top - _cab_top), (_fx, _fy + _CY / 2 - 0.0015, (_wall_top + _cab_top) / 2)),
                     ("wall_s", (_CX, 0.003, (_tz - _tt - 0.002) - _cab_top), (_fx, _fy - _CY / 2 + 0.0015, (_tz - _tt - 0.002 + _cab_top) / 2))):
    add_box(stage, f"{cfg.TRAY_LANE_PRIM}/Feeder/{_nm}", _sz, _c, glass, collide=False)
for _k, (_sx, _sy) in enumerate([(sx, sy) for sx in (-1, 1) for sy in (-1, 1)]):   # 모서리 기둥 4
    add_box(stage, f"{cfg.TRAY_LANE_PRIM}/Feeder/post_{_k}", (0.012, 0.012, _wall_top - _cab_top + 0.01),
            (_fx + _sx * (_CX / 2 - 0.006), _fy + _sy * (_CY / 2 - 0.006), (_wall_top + _cab_top) / 2), gray, collide=False)
_lane_n = cfg.smt_world(0, smt.TRAY_LANE["y"][1])[1]               # 레인 북쪽 끝 (월드 y)
_br_y0, _br_y1 = _lane_n, _fy - _CY / 2
add_box(stage, f"{cfg.TRAY_LANE_PRIM}/Feeder/bridge", (0.16, abs(_br_y1 - _br_y0) + 0.004, 0.006), (_fx, (_br_y0 + _br_y1) / 2, _tz - _tt - 0.003), gray, collide=False)
add_box(stage, f"{cfg.TRAY_LANE_PRIM}/Feeder/pusher_cyl", (0.05, 0.10, 0.035), (_fx, _fy + _CY / 2 + 0.05, _tz - _tt / 2), blue_f, collide=False)
add_box(stage, f"{cfg.TRAY_LANE_PRIM}/Feeder/pusher", (0.12, 0.006, 0.012), (_fx, _fy + _CY / 2 - 0.006, _tz - _tt / 2), dark, collide=False)
add_world_cylinder(stage, f"{cfg.TRAY_LANE_PRIM}/Feeder/lamp_pole", 0.006, 0.12, (_fx + _CX / 2 + 0.012, _fy + _CY / 2 + 0.012, _wall_top + 0.06), material=gray)   # 매거진 바깥 모서리
for _k, _col in enumerate(((0.1, 0.8, 0.2), (0.95, 0.7, 0.1))):
    add_world_cylinder(stage, f"{cfg.TRAY_LANE_PRIM}/Feeder/lamp_{_k}", 0.014, 0.022, (_fx + _CX / 2 + 0.012, _fy + _CY / 2 + 0.012, _wall_top + 0.13 + 0.024 * _k),
                       material=color_material(stage, f"lamp_{_k}", _col, roughness=0.3))
for _k in range(_n):
    _tr = place_reference(stage, f"{cfg.TRAY_LANE_PRIM}/Tray_{_k + 1:02d}", asset_url("ok_buffer"), (_fx, _fy, _tz - _tt * _k), smt_tray_lane.TRAY_YAW)
    _tr.GetPrim().SetCustomDataByKey("tray_id", f"T-OK-{_k + 2:03d}")
wait_loading()
for _k in range(_n):
    make_kinematic(stage.GetPrimAtPath(f"{cfg.TRAY_LANE_PRIM}/Tray_{_k + 1:02d}"))
stage.GetPrimAtPath(f"{cfg.SMT_PRIM}/ok_buffer").SetCustomDataByKey("tray_id", "T-OK-001")
UsdGeom.Xform.Define(stage, cfg.TRAY_LANE_PRIM + "/Joints")
log(f"정상 트레이 공급대: ({_fx:.3f}, {_fy:.3f}), 빈 트레이 {_n} 장 (맨 위 바닥 z {_tz - _tt:.3f})")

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
# 3. 로봇 받침대 + M0609 (v4: 로봇 B 한 대. 로봇 A 는 스카라 A 로 바뀌어 다른 PC 가 만든다 -> 받침대만 /World/SMT/scara_a_pedestal)
# ============================================================
UsdGeom.Xform.Define(stage, "/World/SMT_Robots")
TOP_T = 0.015
ROBOTS = (("B", cfg.ROBOT_B_PRIM),)
for name, prim_path in ROBOTS:
    rx, ry = cfg.ROBOT_XY[name]
    ped = f"/World/SMT_Robots/Pedestal_{name}"
    UsdGeom.Xform.Define(stage, ped)
    add_box(stage, ped + "/column", (cfg.PEDESTAL_WIDTH, cfg.PEDESTAL_WIDTH, cfg.PEDESTAL_HEIGHT - TOP_T),
            (rx, ry, (cfg.PEDESTAL_HEIGHT - TOP_T) / 2), dark)
    add_box(stage, ped + "/top_plate", (0.22, 0.22, TOP_T), (rx, ry, cfg.PEDESTAL_HEIGHT - TOP_T / 2), gray)
    foot = smt.PEDESTAL_FOOT * MM                                # 발판 260 (v5 값. v3 에서 되돌렸다)
    add_box(stage, ped + "/foot", (foot, foot, 0.012), (rx, ry, 0.006), gray)
    robot = UsdGeom.Xform.Define(stage, prim_path)
    robot.GetPrim().GetReferences().AddReference("../assets/m0609_suction/m0609_suction.usd" if name == "A"
                                                 else "../assets/m0609_rg2/" + cfg.ROBOT_B_USD.name)
    set_pose(robot, (rx, ry, cfg.PEDESTAL_HEIGHT), 0.0)
wait_loading()
for robot_path in [p for _, p in ROBOTS]:                       # 관절을 대기 자세로
    for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_path)):
        if prim.GetName() in cfg.ARM_JOINTS and prim.IsA(UsdPhysics.RevoluteJoint):
            deg = cfg.HOME_DEG_OF[robot_path][cfg.ARM_JOINTS.index(prim.GetName())]
            UsdPhysics.DriveAPI.Apply(prim, "angular").CreateTargetPositionAttr(deg)
            PhysxSchema.JointStateAPI.Apply(prim, "angular").CreatePositionAttr(deg)
if not cfg.ROBOT_B_USD.is_file():
    stop(f"로봇 B 에셋이 없습니다: {cfg.ROBOT_B_USD}  (isaac_python build_rg2_robot.py 를 먼저 실행)")
log(f"로봇 B {tuple(round(v, 3) for v in cfg.ROBOT_XY['B'])}, 받침대 {cfg.PEDESTAL_HEIGHT} m (로봇 A 없음: 스카라 A 자리)")

# ============================================================
# 3-1. v4 3 차 (2026-12-03 밤): 스카라 A (x 레일 위, 5 번) / 스카라 B (테이블 위). 로봇은 스카라 번들의 scara_gripper.usd
#      흡착은 가상 (smt_scara.py 가 FixedJoint). 번들의 Surface Gripper 와 붙이기 조인트는 끈다. 링크에는 충돌이 없다
#      스카라 A: world_fixed (고정) 를 끄고 같은 자리에 레일 (x 직선 관절, 이름 rail) 을 넣는다 -> 관절 5 개짜리 로봇
# ============================================================
sys.path.insert(0, str(cfg.CELL_DIR))
import smt_scara  # noqa: E402

for name, prim_path, (sx, sy), bz, rail in (("A", cfg.SCARA_A_PRIM, smt.SCARA_A, smt.SCARA_A_BASE_Z, smt.SCARA_A_RAIL),
                                            ("B", cfg.SCARA_B_PRIM, smt.SCARA_B, smt.SCARA_B_BASE_Z, None)):
    w = cfg.smt_world(sx, sy, bz)
    rob = UsdGeom.Xform.Define(stage, prim_path)
    rob.GetPrim().GetReferences().AddReference(str(smt_scara.ROBOT_USD_DUAL))   # 4 차: B, 5 차: A 도 2 모듈 그리퍼
    set_pose(rob, w, 0.0)
    wait_loading()
    for sub in ("SurfaceGripper_a", "SurfaceGripper_b", "suction_tip_a/attach_a", "suction_tip_b/attach_b",
                *[f"SurfaceGripper_{m}{c}" for m in "AB" for c in "ab"]):
        sp = stage.GetPrimAtPath(f"{prim_path}/{sub}")
        if sp:
            sp.SetActive(False)
    # 4 차: Surface Gripper 의 붙이기 조인트 (attach_*, 몸체 하나가 비어 있어 월드에 묶인다) 를 이름과 상관없이 모두 끈다.
    #   2 모듈 그리퍼는 컵마다 attach_aa / ab / ba / bb 가 있는데 1 모듈 이름만 끄고 있어서 그리퍼가 월드 한 점에 묶여 팔이 발산했다 (2026-12-04 시험)
    _att = [_p for _p in Usd.PrimRange(stage.GetPrimAtPath(prim_path)) if _p.IsA(UsdPhysics.Joint) and _p.GetName().startswith("attach")]
    for _p in _att:
        _p.SetActive(False)
    log(f"스카라 {name}: 흡착 붙이기 조인트 {len(_att)} 개 끔 ({', '.join(_p.GetName() for _p in _att) or '없음'})")
    # 링크 충돌을 끈다 (가상 흡착이라 필요 없다. 켜 두면 팔이 커팅 박스 / 레일에 걸려 J1, J2 가 서는 것을 2026-12-03 밤 시험에서 확인).
    #   충돌은 인스턴스 안에 있어 먼저 인스턴스를 푼다
    _n_col = 0
    for _ in range(3):
        for _p in Usd.PrimRange(stage.GetPrimAtPath(prim_path), Usd.TraverseInstanceProxies()):
            if _p.IsInstance():
                _p.GetPrim().SetInstanceable(False) if hasattr(_p, "GetPrim") else _p.SetInstanceable(False)
    for _p in Usd.PrimRange(stage.GetPrimAtPath(prim_path)):
        if _p.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(_p).CreateCollisionEnabledAttr(False)
            _n_col += 1
    log(f"스카라 {name}: 링크 충돌 {_n_col} 개 끔")
    for n in smt_scara.NAMES:                                    # 물리 쪽 관절 속도 상한 (번들 cell_scene.build_robot 과 같다)
        j = stage.GetPrimAtPath(f"{prim_path}/joints/{n}")
        v = smt_scara.SC.J_VMAX[n] * smt_scara.SC.PHYSX_VMAX_MARGIN
        PhysxSchema.PhysxJointAPI.Apply(j).CreateMaxJointVelocityAttr().Set(float(v if n == "joint3" else math.degrees(v)))
    _j1 = stage.GetPrimAtPath(f"{prim_path}/joints/joint1")         # 대기 자세: 팔이 남쪽 (라인 / 커팅 박스 반대쪽)
    UsdPhysics.DriveAPI.Apply(_j1, "angular").CreateTargetPositionAttr(90.0)
    PhysxSchema.JointStateAPI.Apply(_j1, "angular").CreatePositionAttr(90.0)
    if rail:
        stage.GetPrimAtPath(f"{prim_path}/joints/world_fixed").SetActive(False)
        rj = UsdPhysics.PrismaticJoint.Define(stage, f"{prim_path}/joints/rail")
        rj.CreateAxisAttr("X")
        rj.CreateBody0Rel().SetTargets([Sdf.Path(f"{prim_path}/world")])
        rj.CreateBody1Rel().SetTargets([Sdf.Path(f"{prim_path}/base_link")])
        rj.CreateLocalPos0Attr(Gf.Vec3f(0, 0, smt_scara.ROBOT_RAISE))   # 5 차: 2 모듈 USD 는 world_fixed 에 받침 30 mm 가 들어 있다 (그것을 끄므로 레일에 넣는다)
        rj.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        rj.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
        rj.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        rj.CreateLowerLimitAttr(rail[0] * MM)
        rj.CreateUpperLimitAttr(rail[1] * MM)
        rd = UsdPhysics.DriveAPI.Apply(rj.GetPrim(), "linear")
        rd.CreateTypeAttr("force")
        rd.CreateStiffnessAttr(2.0e5)
        rd.CreateDampingAttr(2.0e4)
        rd.CreateMaxForceAttr(5.0e3)
        rd.CreateTargetPositionAttr(0.0)
        PhysxSchema.PhysxJointAPI.Apply(rj.GetPrim()).CreateMaxJointVelocityAttr().Set(1.0)
        # 레일 그림: 보 (x 방향) + 기둥 2 + 캐리지 판 (base_link 의 자식이라 같이 움직인다)
        x0, x1 = cfg.smt_world(sx + rail[0] - 110.0, sy)[0], cfg.smt_world(sx + rail[1] + 110.0, sy)[0]
        add_box(stage, f"/World/SMT_Robots/ScaraARail/beam", (x1 - x0, 0.12, 0.05), ((x0 + x1) / 2, w[1], w[2] - 0.065), gray)
        for k, px in enumerate((x0 + 0.04, x1 - 0.04)):
            add_box(stage, f"/World/SMT_Robots/ScaraARail/post_{k}", (0.06, 0.06, w[2] - 0.09), (px, w[1], (w[2] - 0.09) / 2), dark)
        add_box(stage, f"/World/SMT_Robots/ScaraARail/guide", (x1 - x0, 0.02, 0.015), ((x0 + x1) / 2, w[1], w[2] - 0.032), dark, collide=False)
        add_box(stage, f"{prim_path}/base_link/carriage", (0.22, 0.16, 0.025), (0, 0, -0.0125), dark, collide=False)
    log(f"스카라 {name}: {prim_path} 받침 ({w[0]:.3f}, {w[1]:.3f}, {w[2]:.3f})" + (f", 레일 x {rail[0]:.0f} ~ {rail[1]:+.0f} mm" if rail else ""))

# 정상 PCB 컨베이어: 통째로 kinematic + 표면 속도 (smt_scara.Conveyor 가 돌리고 세운다)
make_kinematic(stage.GetPrimAtPath(f"{cfg.SMT_PRIM}/conveyor"))
add_surface_velocity(stage.GetPrimAtPath(f"{cfg.SMT_PRIM}/conveyor"))
# 4 차 (2026-12-04): 하강 이송기 (보이지 않는 운반판) 를 없애고 내리막 (저마찰 판 + 옆벽 + 범퍼 핀 2) 으로. 스카라 A 가 정상 유닛을 위쪽에 내려놓으면
#   미끄러져 컨베이어에 무작위 자세로 떨어진다 (사용자: "공중에 떠서가 아니라 내리막에 놓여서 컨베이어에 떨어지는 것처럼")
from pxr import UsdShade as _US  # noqa: E402
_ch = smt.CHUTE
_x0, _x1 = cfg.smt_world(_ch["x"][0], 0)[0], cfg.smt_world(_ch["x"][1], 0)[0]
_yc = cfg.smt_world(0, (_ch["y"][0] + _ch["y"][1]) / 2)[1]
_z0, _z1 = cfg.smt_world(0, 0, _ch["z"][0])[2], cfg.smt_world(0, 0, _ch["z"][1])[2]
_len = math.hypot(_x1 - _x0, _z0 - _z1)
_pitch = math.degrees(math.atan2(_z0 - _z1, _x1 - _x0))
_wid = (_ch["y"][1] - _ch["y"][0]) * MM
_chute_mat = _US.Material.Define(stage, "/World/Looks/ChuteSlick")
_pm = UsdPhysics.MaterialAPI.Apply(_chute_mat.GetPrim())
_pm.CreateStaticFrictionAttr(cfg.CHUTE_FRICTION)
_pm.CreateDynamicFrictionAttr(cfg.CHUTE_FRICTION)
_pm.CreateRestitutionAttr(0.05)
_pxm = PhysxSchema.PhysxMaterialAPI.Apply(_chute_mat.GetPrim())   # 유닛 재질과 평균하면 (기본) 0.3 넘게 되어 7 deg 에서 서 버렸다 (2026-12-04 시험) -> 작은 쪽
_pxm.CreateFrictionCombineModeAttr("min")
_pxm.CreateRestitutionCombineModeAttr("min")
steel_c = color_material(stage, "chute_steel", (0.78, 0.80, 0.82), roughness=0.25, metallic=0.8)
UsdGeom.Xform.Define(stage, cfg.CHUTE_PRIM)
_T = 0.004
_cx, _cz = (_x0 + _x1) / 2, (_z0 + _z1) / 2 - _T / 2 / math.cos(math.radians(_pitch))
for _nm, _dy, _sz in (("plate", 0.0, (_len, _wid, _T)), ("wall_n", _wid / 2 + 0.002, (_len, 0.004, 0.03)), ("wall_s", -_wid / 2 - 0.002, (_len, 0.004, 0.03))):
    _b = add_world_box(stage, f"{cfg.CHUTE_PRIM}/{_nm}", _sz, (_cx, _yc + _dy, _cz + (0.013 if _nm != "plate" else 0.0)), pitch_deg=_pitch, material=steel_c)
    UsdPhysics.CollisionAPI.Apply(_b.GetPrim())
    _US.MaterialBindingAPI.Apply(_b.GetPrim()).Bind(_chute_mat, _US.Tokens.weakerThanDescendants, "physics")
# (범퍼 핀 2 개는 뺐다: 2026-12-04 시험에서 핀에 걸려 돈 보드가 옆벽에 끼고 뒤 보드가 그 위에 겹쳐 막혔다. 자세는 내려놓는 각도 / 자리로 흩는다)
for _k, _fx_ in enumerate((0.15, 0.85)):                                       # 다리 2
    _px = _x0 + (_x1 - _x0) * _fx_
    _pz = _z0 + (_z1 - _z0) * _fx_
    add_box(stage, f"{cfg.CHUTE_PRIM}/leg_{_k}", (0.012, 0.012, _pz - 0.01 - (cfg.smt_world(0, 0, smt_d.PASS_LINE_H)[2] - 0.12)), (_px, _yc, (_pz - 0.01 + cfg.smt_world(0, 0, smt_d.PASS_LINE_H)[2] - 0.12) / 2), dark, collide=False)
log(f"내리막: x {_x0:.3f} ~ {_x1:.3f}, z {_z0:.3f} -> {_z1:.3f} ({_pitch:.1f} deg), 폭 {_wid:.3f} m, 마찰 {cfg.CHUTE_FRICTION} (작은 쪽)")

# 4 차: 카메라 2 대 (기둥 + D455 몸체 + USD 카메라, 수직 하향). 스카라 A = 픽업 스테이션 (북쪽 기둥), 컨베이어 = 스카라 B 집는 구간 상류 (남쪽 기둥)
UsdGeom.Xform.Define(stage, "/World/SMT_Cams")
for _nm, _cam_mm, _pole_dy, _cs in (("Conveyor", smt.SB_CAMERA, smt.SB_CAMERA_POLE_DY, cfg.SB_CAM),):   # 5 차: 스카라 A 카메라는 뺐다 (사용자)
    _c = cfg.smt_world(*_cam_mm)
    _pole = cfg.smt_world(_cam_mm[0], _cam_mm[1] + _pole_dy)
    _ph = _c[2] + 0.06
    add_box(stage, f"/World/SMT_Cams/{_nm}/pole", (0.04, 0.04, _ph), (_pole[0], _pole[1], _ph / 2), gray, collide=False)
    add_box(stage, f"/World/SMT_Cams/{_nm}/foot", (0.20, 0.20, 0.012), (_pole[0], _pole[1], 0.006), dark, collide=False)
    _arm_len = abs(_pole[1] - _c[1]) + 0.04
    add_box(stage, f"/World/SMT_Cams/{_nm}/arm", (0.03, _arm_len, 0.03), (_c[0], (_pole[1] + _c[1]) / 2, _c[2] + 0.045), gray, collide=False)
    add_box(stage, f"/World/SMT_Cams/{_nm}/d455_body", (0.124, 0.029, 0.026), (_c[0], _c[1], _c[2] + 0.015), dark, collide=False)
    _cx_ = UsdGeom.Xform.Define(stage, f"/World/SMT_Cams/{_nm}")
    _cam = UsdGeom.Camera.Define(stage, f"/World/SMT_Cams/{_nm}/Camera")   # USD 카메라는 -z 를 본다 (그대로 아래). 사진 가로 = 월드 x
    _cam.AddTranslateOp().Set(Gf.Vec3d(*_c))
    _cam.CreateFocalLengthAttr(_cs["focal"])
    _cam.CreateHorizontalApertureAttr(cfg.CAM_APERTURE_MM)
    _cam.CreateVerticalApertureAttr(cfg.CAM_APERTURE_MM * _cs["res"][1] / _cs["res"][0])
    _cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 5.0))
log(f"카메라: 컨베이어 {cfg.smt_world(*smt.SB_CAMERA)} {cfg.SB_CAM}, 기둥 {smt.SB_CAMERA_POLE_DY:+.0f} mm (스카라 B 받침에서 {((smt.SB_CAMERA[0] - smt.SCARA_B[0]) ** 2 + (smt.SB_CAMERA[1] + smt.SB_CAMERA_POLE_DY - smt.SCARA_B[1]) ** 2) ** 0.5:.0f} mm)")

# ============================================================
# 4. AMR 위 트레이 블록 + 거치판 4 + 트레이 4 + 잠금 (AMR 마다. v4: 한 줄 블록 1 x 4)
#    바꿔 끼울 수 있게 블록 / 거치판 / 트레이를 따로 둔다. 자리는 smt_layout 의 AMRS / amr_slots 에서 읽는다
#    리프트 --LiftJoint(오르내림)--> Platform(윗판, 리프트 가운데) --BlockLock(고정)--> 블록 (리프트 가운데에서 로봇 쪽으로 120 mm)
# ============================================================
import smt_lift  # noqa: E402

TRAY_ID_USED = {k: [] for k in cfg.TRAY_ID_CODE}               # 트레이 ID: T-RP-001, T-PR-001 ... (AMR 위 먼저, 그다음 구역 하역대의 빈 트레이)
TRAY_ID = {}
for _slot, _r, _c, _kind, _x, _y in sorted(smt.amr_slots(), key=lambda t: (t[1], t[2])):
    TRAY_ID_USED[_kind].append(f"T-{cfg.TRAY_ID_CODE[_kind]}-{len(TRAY_ID_USED[_kind]) + 1:03d}")
    TRAY_ID[_slot] = TRAY_ID_USED[_kind][-1]
mat_frame = color_material(stage, "ScissorFrame", (0.72, 0.82, 0.70), roughness=0.6)
mat_dark = color_material(stage, "ScissorDark", (0.25, 0.27, 0.28), roughness=0.4, metallic=0.5)
L, W = cfg.SCISSOR_SIZE
LIFT_TOP = {}                                                    # AMR -> iw_hub 리프트 윗면 z (가장 낮은 자리 블록 바닥)


def _local_box(path, center, pitch, size, mat):
    b = UsdGeom.Cube.Define(stage, path)
    b.CreateSizeAttr(1.0)
    b.AddTranslateOp().Set(Gf.Vec3d(*center))
    b.AddRotateYOp().Set(float(pitch))
    b.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdShade.MaterialBindingAPI.Apply(b.GetPrim()).Bind(mat)


def _local_pin(path, center, length, mat):
    c = UsdGeom.Cylinder.Define(stage, path)
    c.CreateRadiusAttr(0.008)
    c.CreateHeightAttr(length)
    c.CreateAxisAttr("Y")
    c.AddTranslateOp().Set(Gf.Vec3d(*center))
    UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(mat)


def build_amr_trays(name):
    """AMR 한 대의 블록 / 거치판 / 트레이 / 잠금 / 윗판 / 리프트 조인트 / 움직이는 X 팔"""
    u = cfg.AMR_UNITS[name]
    root = u["tray_root"]
    UsdGeom.Xform.Define(stage, root)
    block_path = u["block"]
    _, bx, by, bz, byaw = smt.PLACEMENTS[f"{name}_tray"]
    block_world = cfg.smt_world(bx, by, bz)
    place_reference(stage, block_path, asset_url("amr_tray"), block_world, byaw)
    cb, sb = math.cos(math.radians(byaw)), math.sin(math.radians(byaw))
    for slot in u["slots"]:
        kind = u["kind"]
        _, mx, my, mz, myaw = smt.PLACEMENTS[f"amr_tray_mount_{slot}"]
        dx, dy = mx - bx, my - by
        place_reference(stage, f"{block_path}/Mount_{slot}", asset_url("amr_tray_mount"),
                        ((cb * dx + sb * dy) * MM, (-sb * dx + cb * dy) * MM, (mz - bz) * MM), myaw - byaw)
        _, tx, ty, tz, tyaw = smt.PLACEMENTS[f"{kind}_{slot}"]
        tray = place_reference(stage, f"{root}/Tray_{slot}", asset_url(kind), cfg.smt_world(tx, ty, tz), tyaw)
        tray.GetPrim().SetCustomDataByKey("tray_id", TRAY_ID[slot])
        tray.GetPrim().SetCustomDataByKey("smt_kind", smt.AMR_KIND_NAME[kind])
        tray.GetPrim().SetCustomDataByKey("smt_amr", name)
    wait_loading()
    make_dynamic(stage.GetPrimAtPath(block_path), cfg.SMT_MASS["amr_block"])
    # 윗판: 리프트 가운데, 작업 높이의 블록 바닥
    lx, ly, _ = cfg.smt_world(*smt.AMRS[name]["center"])
    top = block_world[2]
    platform = UsdGeom.Xform.Define(stage, u["platform"])
    platform.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(lx, ly, top))
    platform.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Rotation(Gf.Vec3d(0, 0, 1), u["yaw"]).GetQuat())
    _pp = platform.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(_pp)
    _pm = UsdPhysics.MassAPI.Apply(_pp)
    _pm.CreateMassAttr(2.0)
    _pm.CreateDiagonalInertiaAttr(Gf.Vec3f(0.05, 0.12, 0.16))
    _pm.CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, -0.03))
    PhysxSchema.PhysxRigidBodyAPI.Apply(_pp).CreateSleepThresholdAttr(0.0)
    lift_joint = UsdPhysics.PrismaticJoint.Define(stage, u["lift_joint"])
    lift_joint.CreateAxisAttr("Z")
    _rel = world_matrix(stage, u["platform"]) * world_matrix(stage, u["lift"]).GetInverse()
    _rot = _rel.GetOrthonormalized().ExtractRotationQuat()
    lift_joint.CreateBody0Rel().SetTargets([Sdf.Path(u["lift"])])
    lift_joint.CreateBody1Rel().SetTargets([Sdf.Path(u["platform"])])
    lift_joint.CreateLocalPos0Attr(Gf.Vec3f(_rel.ExtractTranslation()))
    lift_joint.CreateLocalRot0Attr(Gf.Quatf(float(_rot.GetReal()), Gf.Vec3f(_rot.GetImaginary())))
    lift_joint.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    lift_joint.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    lift_joint.CreateLowerLimitAttr(-u["lift_down"] - 0.005)          # 조인트 위치 0 = 작업 높이. 가장 낮은 자리 -lift_down, 가장 높은 자리 LIFT_RANGE - lift_down
    lift_joint.CreateUpperLimitAttr(cfg.LIFT_RANGE - u["lift_down"] + 0.005)
    lift_joint.CreateExcludeFromArticulationAttr(True)
    lift_joint.CreateJointEnabledAttr(True)
    _ld = UsdPhysics.DriveAPI.Apply(lift_joint.GetPrim(), "linear")
    _ld.CreateTypeAttr("force")
    _ld.CreateStiffnessAttr(cfg.LIFT_DRIVE[0])
    _ld.CreateDampingAttr(cfg.LIFT_DRIVE[1])
    _ld.CreateMaxForceAttr(cfg.LIFT_MAX_FORCE)
    _ld.CreateTargetPositionAttr(0.0)
    fixed_joint(stage, f"{root}/BlockLock", u["platform"], block_path)
    for slot in u["slots"]:
        tray_path = f"{root}/Tray_{slot}"
        make_dynamic(stage.GetPrimAtPath(tray_path), cfg.SMT_MASS["product_tray" if u["kind"] == "product_tray" else "tray"])
        fixed_joint(stage, f"{root}/Lock_{slot}", block_path, tray_path)
    # 움직이는 X 팔 (iw_hub 밖). 처음 자리 = 그 AMR 의 ScissorLift (AMR 2 는 참조로 따라온 것) 와 같은 좌표계
    _arms = UsdGeom.Xform.Define(stage, u["arms"])
    _arms.AddTransformOp().Set(world_matrix(stage, u["scissor"]))
    for pname, (center, pitch, size) in smt_lift.scissor_parts(u["lift_down"]).items():   # 처음 모양 = 작업 높이
        if size is None:
            _local_pin(f"{u['arms']}/{pname}", center, W - 0.04, mat_dark)
        else:
            _local_box(f"{u['arms']}/{pname}", center, pitch, size, mat_frame if pname.startswith("Arm") else mat_dark)
    _tp = add_world_box(stage, f"{u['platform']}/TopPlate", (L, W, 0.012), (0, 0, 0), material=mat_frame)
    _tp.GetPrim().GetAttribute("xformOp:transform").Set(Gf.Matrix4d().SetScale(Gf.Vec3d(L, W, 0.012)) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(0, 0, -0.030)))
    UsdPhysics.CollisionAPI.Apply(_tp.GetPrim())
    LIFT_TOP[name] = world_range(stage, u["lift"])[1][2]
    log(f"{u['label']}: 트레이 블록 {tuple(round(v, 4) for v in block_world)} yaw {byaw:.0f} (리프트 가운데 ({lx:.3f}, {ly:.3f}), 작업 높이 블록 바닥 {top:.3f} m, "
        f"가장 낮은 자리 {top - u['lift_down']:.3f} m), 트레이 {[TRAY_ID[s_] for s_ in u['slots']]}")
    return block_path


# 4-1. iw_hub 리프트 개조 (가위 리프트): AMR 1 에만 덧쓴다 -> AMR 2 는 내부 참조로 같은 것을 받는다
#   차체 상판 구멍 (holeIndices), 구멍 둘레 벽, 아래판, 차체 충돌 상자 나누기, iw_hub 리프트 덮개 그림 / 충돌 끄기
#   가위 가운데 = 리프트 가운데 (v4: 블록이 옆으로 120 mm 치우쳐 있어 블록 가운데가 아니다)
U = U1
for _p in Usd.PrimRange(stage.GetPrimAtPath(U["lift"])):
    if _p.HasAPI(UsdPhysics.CollisionAPI):
        UsdPhysics.CollisionAPI(_p).CreateCollisionEnabledAttr(False)
for p in Usd.PrimRange(stage.GetPrimAtPath(U["lift"])):
    if p.IsA(UsdGeom.Mesh):
        UsdGeom.Imageable(p).MakeInvisible()                  # iw_hub 리프트 덮개 그림을 숨긴다
cx, cy, _ = cfg.smt_world(*smt.AMRS["amr1"]["center"])
z0 = cfg.smt_d.AMR_BODY[2] * MM - cfg.LIFT_LOWEST_LOCAL       # 리프트 덮개 바닥 (0.061)
sc = UsdGeom.Xform.Define(stage, U["scissor"])                # 원점 (cx, cy, z0), 월드 방향 (amr1 은 yaw 0), 크기 비율 1 (리프트의 비율을 지운다)
sc.AddTransformOp().Set(Gf.Matrix4d().SetTranslate(Gf.Vec3d(cx, cy, z0)) * world_matrix(stage, U["lift"]).GetInverse())
import numpy as np  # noqa: E402

_body = UsdGeom.Mesh(stage.GetPrimAtPath(U["prim"] + "/chassis/Body/Body/Mesh"))
_pts = np.array(_body.GetPointsAttr().Get(), dtype=float)
_wm = np.array(world_matrix(stage, str(_body.GetPath())))
_w = _pts @ _wm[:3, :3] + _wm[3, :3]
_cnt = np.array(_body.GetFaceVertexCountsAttr().Get())
_idx = np.array(_body.GetFaceVertexIndicesAttr().Get())
_face = np.repeat(np.arange(len(_cnt)), _cnt)
_cen = np.zeros((len(_cnt), 3))
np.add.at(_cen, _face, _w[_idx])
_cen /= _cnt[:, None]
_hx, _hy = L / 2 + cfg.SCISSOR_PIT_MARGIN, W / 2 + cfg.SCISSOR_PIT_MARGIN
_hole = np.nonzero((np.abs(_cen[:, 0] - cx) < _hx) & (np.abs(_cen[:, 1] - cy) < _hy) & (_cen[:, 2] > z0 + smt_lift.BASE_T))[0]
_body.GetHoleIndicesAttr().Set([int(i) for i in _hole])
_deck_top = float(_w[:, 2].max())
log(f"차체 상판 구멍: 면 {len(_hole)} / {len(_cnt)} 개를 그리지 않는다 ({_hx * 2:.2f} x {_hy * 2:.2f} m, z {z0 + smt_lift.BASE_T:.3f} 위). 차체 윗면 z {_deck_top:.3f}")
_wall_h = _deck_top - z0
for _n, _c, _sz in (("PitWallN", (0, _hy, _wall_h / 2), (2 * _hx, 0.004, _wall_h)), ("PitWallS", (0, -_hy, _wall_h / 2), (2 * _hx, 0.004, _wall_h)),
                    ("PitWallE", (_hx, 0, _wall_h / 2), (0.004, 2 * _hy, _wall_h)), ("PitWallW", (-_hx, 0, _wall_h / 2), (0.004, 2 * _hy, _wall_h))):
    _local_box(f"{U['scissor']}/{_n}", _c, 0.0, _sz, mat_dark)
_local_box(f"{U['scissor']}/BasePlate", (0, 0, smt_lift.BASE_T / 2), 0.0, (L, W, smt_lift.BASE_T), mat_frame)
_pit_lo = np.array([cx - _hx, cy - _hy, z0])
_pit_hi = np.array([cx + _hx, cy + _hy, _deck_top + 0.05])
_split = []
_orig_cols = [p for p in Usd.PrimRange(stage.GetPrimAtPath(U["prim"] + "/chassis"))
              if p.HasAPI(UsdPhysics.CollisionAPI) and p.IsA(UsdGeom.Cube) and not p.GetName().startswith("PitCollision")]
for _p in _orig_cols:
    _m = np.array(world_matrix(stage, str(_p.GetPath())))
    _s = UsdGeom.Cube(_p).GetSizeAttr().Get() / 2.0
    _c = np.array([[x, y, z, 1.0] for x in (-_s, _s) for y in (-_s, _s) for z in (-_s, _s)]) @ _m
    _lo, _hi = _c[:, :3].min(0), _c[:, :3].max(0)
    if not (np.all(_lo[:2] < _pit_hi[:2]) and np.all(_hi[:2] > _pit_lo[:2]) and _hi[2] > z0):
        continue
    UsdPhysics.CollisionAPI(_p).CreateCollisionEnabledAttr(False)
    _zb = max(_lo[2], z0)
    _pieces = [
        ("Below", (_lo[0], _lo[1], _lo[2]), (_hi[0], _hi[1], min(_hi[2], z0))),
        ("North", (_lo[0], _pit_hi[1], _zb), (_hi[0], _hi[1], _hi[2])),
        ("South", (_lo[0], _lo[1], _zb), (_hi[0], _pit_lo[1], _hi[2])),
        ("East", (_pit_hi[0], _pit_lo[1], _zb), (_hi[0], _pit_hi[1], _hi[2])),
        ("West", (_lo[0], _pit_lo[1], _zb), (_pit_lo[0], _pit_hi[1], _hi[2])),
    ]
    for _n, _a, _b in _pieces:
        _a, _b = np.array(_a), np.array(_b)
        if np.any(_b - _a < 0.002):
            continue
        _box = add_world_box(stage, f"{U['prim']}/chassis/PitCollision_{_p.GetName()}_{_n}", tuple(_b - _a), tuple((_a + _b) / 2))
        UsdPhysics.CollisionAPI.Apply(_box.GetPrim())
        UsdGeom.Imageable(_box).MakeInvisible()
        _split.append(f"{_p.GetName()}_{_n} {np.round(_b - _a, 3).tolist()}")
log(f"차체 충돌 상자 나눈 것: {_split}")
for _p in Usd.PrimRange(stage.GetPrimAtPath(U["scissor"])):
    if _p.IsA(UsdGeom.Gprim):
        UsdPhysics.CollisionAPI.Apply(_p)
wait_loading()
BLOCKS = {n: build_amr_trays(n) for n in cfg.AMR_NAMES}
block_path = BLOCKS["amr1"]
lift_top = LIFT_TOP["amr1"]
log(f"리프트 개조: 가위 리프트 {L:.2f} x {W:.2f} m (X 팔 {smt_lift.arm_len():.3f} m x {cfg.SCISSOR_STAGES} 단, 가동 범위 {cfg.LIFT_RANGE * 1000:.0f} mm). "
    + ", ".join(f"{cfg.AMR_UNITS[n]['label']} 작업 높이 +{cfg.AMR_UNITS[n]['lift_down'] * 1000:.0f} mm" for n in cfg.AMR_NAMES))

# ============================================================
# 4-2. 구역 하역 (v3): 구역마다 하역대 + 빈 트레이 + 문형 갠트리
#      갠트리: 다리 4 (바닥, 충돌 있음 -> 지도에 들어간다), 레일 2 (보이기만), 움직이는 부품 (smt_zone.py 가 옮긴다)
#        Bridge  다리를 잇는 보 (x 로 움직인다)        Carriage  보 위 (x, y)
#        Column  z 축 기둥 (x, y, z)                   Gripper   트레이 그리퍼 (kinematic 강체, 충돌 없음. 트레이를 FixedJoint 로 붙잡는다)
# ============================================================
steel = color_material(stage, "gantry_steel", (0.35, 0.45, 0.6), roughness=0.4, metallic=0.5)
table_mat = color_material(stage, "unload_table", (0.75, 0.75, 0.73), roughness=0.6)
UsdGeom.Xform.Define(stage, cfg.ZONE_PRIM)
zone_trays = {}
for zone in cfg.UNLOAD_ZONES:
    Z = f"{cfg.ZONE_PRIM}/{zone}"
    UsdGeom.Xform.Define(stage, Z)
    # 5 차: 구역 좌표 (u = AMR 앞, v = 왼쪽) 로 만들고 월드로 돌린다 (조립 완료 구역은 남쪽을 본다)
    zyaw = cfg.zone_yaw(zone)
    rot = abs(abs(zyaw) - 90.0) < 1.0                            # 90 deg 돌았으면 상자 크기 x <-> y

    def W(u, v):
        return cfg.zone_to_world(zone, u, v)

    def SZ(a, b, c):
        return (b, a, c) if rot else (a, b, c)
    cu = cfg.AMR_LIFT_CENTER_X                                   # 블록 가운데 (앞뒤)
    tv = -cfg.UNLOAD_TABLE_SOUTH                                 # 하역대 가운데 (오른쪽)
    tx, ty = cfg.unload_table(zone)
    tw, td, th = cfg.UNLOAD_TABLE_SIZE
    UsdGeom.Xform.Define(stage, Z + "/Table")
    add_box(stage, Z + "/Table/top", SZ(tw, td, 0.03), (tx, ty, th - 0.015), table_mat)
    for k, (lx, ly) in enumerate([(-1, -1), (-1, 1), (1, -1), (1, 1)]):
        add_box(stage, Z + f"/Table/leg_{k}", (0.04, 0.04, th - 0.03), (*W(cu + lx * (tw / 2 - 0.04), tv + ly * (td / 2 - 0.04)), (th - 0.03) / 2), gray)
    # 빈 트레이: 앞쪽 칸부터 (뒤쪽 칸은 비워 찬 트레이를 받는다). 하역대 방향 = 구역 방향
    kind = cfg.ZONE_TRAY_ASSET[zone]
    spots = cfg.unload_table_spots(zone)
    n = cfg.UNLOAD_EMPTY_TRAYS[zone]
    t_tray = (smt.T_PRODUCT if kind == "product_tray" else smt.T_PICO) * MM
    zone_trays[zone] = []
    for k, (px, py) in enumerate(spots[len(spots) - n:]):
        tid = f"T-{cfg.TRAY_ID_CODE[kind]}-{len(TRAY_ID_USED[kind]) + 1:03d}"
        TRAY_ID_USED[kind].append(tid)
        path = f"{Z}/Tray_{tid.replace('-', '_')}"
        tray = place_reference(stage, path, asset_url(kind), (px, py, th + t_tray), zyaw)
        tray.GetPrim().SetCustomDataByKey("tray_id", tid)
        zone_trays[zone].append(path)
    # 갠트리 (레일은 AMR 앞뒤 방향, 브리지는 레일 사이)
    G = Z + "/Gantry"
    UsdGeom.Xform.Define(stage, G)
    vn, vs = cfg.GANTRY_RAIL_N, cfg.GANTRY_RAIL_S
    hx, bz, leg = cfg.GANTRY_HALF_X, cfg.GANTRY_BEAM_Z, cfg.GANTRY_LEG
    for k, (gu, gv) in enumerate([(cu - hx, vn), (cu + hx, vn), (cu - hx, vs), (cu + hx, vs)]):
        add_box(stage, G + f"/leg_{k}", (leg, leg, bz), (*W(gu, gv), bz / 2), steel)
    for name, gv in (("rail_n", vn), ("rail_s", vs)):
        add_box(stage, G + f"/{name}", SZ(2 * hx + leg, 0.06, 0.06), (*W(cu, gv), bz + 0.03), steel, collide=False)
    # 움직이는 부품: smt_zone.Gantry 가 Bridge 는 앞뒤 (u), Carriage / Column / Gripper 는 x y (z) 로 옮긴다
    home = W(cu + hx - 0.15, tv)                                 # 쉬는 자리: 하역대 위 앞쪽 (AMR 이 지나는 길 위에 z 축이 오지 않는다)
    for name, size, z, at in (("Bridge", SZ(0.08, vn - vs + 0.06, 0.07), bz + 0.095, W(cu + hx - 0.15, (vn + vs) / 2)),
                              ("Carriage", SZ(0.16, 0.14, 0.05), bz + 0.155, home)):
        part = UsdGeom.Xform.Define(stage, f"{G}/{name}")
        part.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(at[0], at[1], z))
        add_box(stage, f"{G}/{name}/body", size, (0, 0, 0), steel, collide=False)
    col = UsdGeom.Xform.Define(stage, f"{G}/Column")
    col.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(home[0], home[1], cfg.GANTRY_PARK_Z))
    add_box(stage, f"{G}/Column/body", (0.06, 0.06, 0.40), (0, 0, 0.20 + 0.03), steel, collide=False)
    grip = UsdGeom.Xform.Define(stage, f"{G}/Gripper")
    grip.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(home[0], home[1], cfg.GANTRY_PARK_Z))
    _h = math.radians(zyaw) / 2
    grip.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(math.cos(_h), 0, 0, math.sin(_h)))
    add_box(stage, f"{G}/Gripper/plate", (0.14, 0.06, 0.02), (0, 0, 0.02), dark, collide=False)
    for side in (-1, 1):                                         # 손가락: 트레이 짧은 변(그리퍼 x 쪽)을 잡는다. smt_zone.py 가 벌리고 닫는다
        finger = UsdGeom.Xform.Define(stage, f"{G}/Gripper/finger_{'w' if side < 0 else 'e'}")
        finger.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(side * cfg.GANTRY_FINGER_OPEN, 0, 0))
        add_box(stage, f"{G}/Gripper/finger_{'w' if side < 0 else 'e'}/body", (0.02, 0.08, 0.05), (0, 0, -0.005), dark, collide=False)
wait_loading()
for zone, paths in zone_trays.items():
    for path in paths:
        make_dynamic(stage.GetPrimAtPath(path), cfg.SMT_MASS["product_tray" if cfg.ZONE_TRAY_ASSET[zone] == "product_tray" else "tray"])
    make_kinematic(stage.GetPrimAtPath(f"{cfg.ZONE_PRIM}/{zone}/Gantry/Gripper"))
# v4 3 차 (10 번): 조립판 (빈 Tripler) 을 AMR 2 트레이와 조립 완료 구역의 빈 트레이 포켓마다 고정해 둔다. 트레이 customData "triplers" = {포켓: prim}
UsdGeom.Xform.Define(stage, cfg.TRIPLER_PRIM)
_tri_trays = [] if cfg.ASSEMBLY_ON_TABLE else [cfg.tray_root_of(s_) + f"/Tray_{s_}" for s_ in cfg.AMR_UNITS["amr2"]["slots"]] + list(zone_trays.get("shipping", []))   # 4 차: 조립은 테이블에서
_n_tri = 0
_tri_new = []
for _tray in _tri_trays:
    _m = world_matrix(stage, _tray)
    _r = _m.ExtractRotationMatrix()
    _ty = math.degrees(math.atan2(_r[0][1], _r[0][0]))
    _map = {}
    for _pk, _seat in sorted(FRAMES["product_tray"]["tripler_seats"].items()):
        _p = _m.Transform(Gf.Vec3d(*[v * MM for v in _seat]))
        _n_tri += 1
        _tp = f"{cfg.TRIPLER_PRIM}/Tripler_{_n_tri:03d}"
        place_reference(stage, _tp, asset_url("tripler"), (_p[0], _p[1], _p[2] + 0.0005), _ty)
        _map[_pk] = _tp
        _tri_new.append((_tray, _tp))
    stage.GetPrimAtPath(_tray).SetCustomDataByKey("triplers", _map)
wait_loading()
for _tray, _tp in _tri_new:
    make_dynamic(stage.GetPrimAtPath(_tp), cfg.SMT_MASS["tripler"])
    fixed_joint(stage, _tp + "_Hold", _tray, _tp)
log(f"조립판 (빈 Tripler) {_n_tri} 개: AMR 2 트레이 4 장 + 조립 완료 구역 빈 트레이 {len(zone_trays.get('shipping', []))} 장")
log("구역 하역: " + ", ".join(f"{z} 빈 트레이 {len(p)} 장" for z, p in zone_trays.items()) + f", 하역대 {cfg.UNLOAD_TABLE_SIZE}, 갠트리 레일 {cfg.GANTRY_RAIL_N:+.3f} / {cfg.GANTRY_RAIL_S:+.3f} m")

# AMR 정차 자리 표시 (바닥 노란 테두리. 원점 = 정차했을 때의 base_link). AMR 마다
x0, x1, LINE_W = -1.16, 0.44, 0.02
w = cfg.AMR_HALF_WIDTH + 0.02
for n in cfg.AMR_NAMES:
    D = cfg.CELL_PRIM + ("/AMR_Dock" if n == "amr1" else f"/AMR_Dock_{n}")
    dock = UsdGeom.Xform.Define(stage, D)
    set_pose(dock, (cfg.AMR_UNITS[n]["dock"][0], cfg.AMR_UNITS[n]["dock"][1], 0.0), cfg.AMR_UNITS[n]["dock"][2])
    for name, size, center in [("line_left", (x1 - x0, LINE_W, 0.002), ((x0 + x1) / 2, w, 0.002)),
                               ("line_right", (x1 - x0, LINE_W, 0.002), ((x0 + x1) / 2, -w, 0.002)),
                               ("line_front", (LINE_W, 2 * w, 0.002), (x1, 0, 0.002)),
                               ("line_back", (LINE_W, 2 * w, 0.002), (x0, 0, 0.002))]:
        add_box(stage, f"{D}/{name}", size, center, yellow, collide=False)

# 전체 보기 카메라 (셀을 남동쪽 위에서)
camera = UsdGeom.Camera.Define(stage, cfg.OVERVIEW_CAMERA_PRIM)
cx, cy, _ = cfg.smt_world(1900, -500)
camera.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(cx + 2.8, cy - 3.6, 3.2), Gf.Vec3d(cx, cy, 0.7), Gf.Vec3d(0, 0, 1)).GetInverse())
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
for n in cfg.AMR_NAMES:
    scene_path[f"{n}_tray"] = BLOCKS[n]
for slot, r, c, kind, x, y in smt.amr_slots():
    scene_path[f"amr_tray_mount_{slot}"] = f"{cfg.tray_root_of(slot)}/Block/Mount_{slot}"
    scene_path[f"{kind}_{slot}"] = f"{cfg.tray_root_of(slot)}/Tray_{slot}"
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
check(f"씬에 놓인 물체 {len(scene_path)} 개의 원점이 배치 좌표와 같다", worst < 0.1, f"가장 큰 차이 {worst:.4f} mm ({worst_key}), 기준 0.1 mm")
gone = [n for n in ("hold_tray", "tripler_jig", "ng_tray", "repair_buffer", "table_sort", "amr_tray_fixture", "shuttle_base", "shuttle_carriage", "table_center")
        if stage.GetPrimAtPath(f"{cfg.SMT_PRIM}/{n}")]
check("없앤 것이 씬에 없다 (셔틀, 중앙 테이블, 로봇 A, 보류 트레이 ...)", not gone and not stage.GetPrimAtPath(cfg.ROBOT_A_PRIM),
      "없음" if not gone and not stage.GetPrimAtPath(cfg.ROBOT_A_PRIM) else f"남아 있음 {gone} 로봇 A {bool(stage.GetPrimAtPath(cfg.ROBOT_A_PRIM))}")
robot_err = max(abs(world_matrix(stage, cfg.ROBOT_B_PRIM).ExtractTranslation()[i] - (*cfg.ROBOT_XY["B"], cfg.PEDESTAL_HEIGHT)[i]) for i in range(3))
check("로봇 B 가 받침대 위 자리에 있다", robot_err < 1e-4, f"오차 {robot_err * 1000:.3f} mm")
for n in cfg.AMR_NAMES:
    u = cfg.AMR_UNITS[n]
    bb = min(world_range(stage, str(c.GetPath()))[0][2] for c in stage.GetPrimAtPath(BLOCKS[n]).GetChildren() if c.IsA(UsdGeom.Imageable))
    check(f"{u['label']} 트레이 블록 바닥이 작업 높이 (iw_hub 리프트 윗면 + {u['lift_down']:.2f}) 에 있다", abs(bb - LIFT_TOP[n] - u["lift_down"]) < 0.004,     # iw_hub 리프트 윗면은 0.227 (설계 0.230): 늘 +3 mm
          f"블록 바닥 z {bb:.4f}, iw_hub 리프트 윗면 z {LIFT_TOP[n]:.4f} (차이 {(bb - LIFT_TOP[n] - u['lift_down']) * 1000:+.1f} mm)")
# AMR 차체(실제 iw_hub) 와 주변 설비 / 다른 AMR 사이 틈. CAD 의 자리 표시(1160 x 660)보다 실제 차체가 길다
AMR_BOX = {n: world_range(stage, cfg.AMR_UNITS[n]["prim"] + "/chassis") for n in cfg.AMR_NAMES}
for n in cfg.AMR_NAMES:
    amr_lo, amr_hi = AMR_BOX[n]
    gaps = []

    def gap_to(lo, hi, label):
        gaps.append((max(lo[0] - amr_hi[0], amr_lo[0] - hi[0], lo[1] - amr_hi[1], amr_lo[1] - hi[1], 0.0), label))

    for key in ("scrap_bin", "lane_cut", "cutting_box", "conveyor", "table_assy", "tray_lane"):
        gap_to(*world_range(stage, f"{cfg.SMT_PRIM}/{key}"), key)
    gap_to(*world_range(stage, "/World/SMT_Robots/Pedestal_B"), "받침대 B")
    gap_to(*world_range(stage, "/World/SMT_Robots/ScaraARail"), "스카라 A 레일")
    gap_to(*world_range(stage, f"{cfg.TRAY_LANE_PRIM}/Feeder"), "트레이 공급대")
    for o in cfg.AMR_NAMES:
        if o != n:
            gap_to(*AMR_BOX[o], cfg.AMR_UNITS[o]["label"])
    gap, near = min(gaps)
    check(f"{cfg.AMR_UNITS[n]['label']} 차체와 가장 가까운 설비 사이 틈", gap > 0.03,
          f"{gap * 1000:.0f} mm ({near}). 차체 범위 x {amr_lo[0]:.3f} ~ {amr_hi[0]:.3f}, y {amr_lo[1]:.3f} ~ {amr_hi[1]:.3f}. "
          + ", ".join(f"{label} {g * 1000:.0f}" for g, label in sorted(gaps)[:4]))
# AMR 1 이 동서 길로 나갈 때 서 있는 AMR 2 와의 틈 (AMR 1 차체가 y 그대로 x 로만 움직인다)
(a_lo, a_hi), (b_lo, b_hi) = AMR_BOX["amr1"], AMR_BOX["amr2"]
side_gap = max(b_lo[1] - a_hi[1], a_lo[1] - b_hi[1])
check("AMR 1 이 동서로 지나갈 때 서 있는 AMR 2 와 옆 틈", side_gap > 0.03, f"{side_gap * 1000:.0f} mm (AMR 1 y {a_lo[1]:.3f} ~ {a_hi[1]:.3f}, AMR 2 y {b_lo[1]:.3f} ~ {b_hi[1]:.3f})")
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
    obstacles = [f"{cfg.SMT_PRIM}/{key}" for key in placed] + ["/World/SMT_Robots/Pedestal_B", "/World/SMT_Robots/ScaraARail", f"{cfg.TRAY_LANE_PRIM}/Feeder"]
    for zone in cfg.UNLOAD_ZONES:                                # v3 구역 하역대, 갠트리 다리 (레일과 움직이는 부품은 위에 떠 있다)
        obstacles.append(f"{cfg.ZONE_PRIM}/{zone}/Table")
        obstacles += [f"{cfg.ZONE_PRIM}/{zone}/Gantry/leg_{k}" for k in range(4)]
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
