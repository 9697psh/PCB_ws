"""[PCB 공장] 공장 건물 + 꾸밈 프롭 -> scenes/pcb_factory_env.usd

GUI 로 붙여 만든 공장(backup/scene_v1_20261129/scenes/PCB_factory_gui_original.usd)을 같은 모양으로 다시 조립한다.
- Isaac 모듈 창고(Modular_Warehouse) 조각을 0.5 배로 줄여 5 m 격자에 딱 맞춰 놓는다 (조각끼리 틈 / 겹침 없음)
- 공장 바닥 윗면 = z 0 (AMR, 그라운드와 같은 높이). 천장 약 5 m
- 가장자리 칸은 벽이 붙은 조각(straight / corner_in)을 돌려서 쓰고, 안쪽 칸은 center 조각. 기둥은 모두 끈다 (바닥이 넓게 비게)
- 셀(컨베이어, 로봇, 트레이, AMR)은 build_scene.py 가 이 파일 위에 얹는다

위에서 본 칸 배치 (한 칸 5 m, 북쪽이 +y, 동쪽이 +x):

      y 21.5 +-----+-----+
             | c1  | c2  |  출하장 (동쪽 벽에 셔터 문)
      y 16.5 +--+--+     |
             |c0|        |
      y 11.5 +--+        |
       | c-1 |           |
       |투입 |  라인 3 개 (서 -> 동) / 로봇 / AMR 3 자리
      y -3.5 +-----------+
           x -14  -9  -4   1   6

실행 (새 터미널, ros_set 하지 말 것):
    cd ~/pcb_ws/isaac/picow_cell
    isaac_python build_factory_env.py      # 그다음 isaac_python build_scene.py
"""

import math
import sys

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True})

from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

import cell_config as cfg

ISAAC = get_assets_root_path() + "/Isaac/"
KIT = ISAAC + "Environments/Modular_Warehouse/Props/Source/"
WH_PROPS = ISAAC + "Environments/Simple_Warehouse/Props/"
S = cfg.FACTORY_PIECE_SCALE                      # 0.5: 원래 10 m 칸 -> 5 m 칸
CELL = cfg.FACTORY_CELL                          # 5.0


def log(msg):
    print(f"[build_factory_env] {msg}", flush=True)


out = cfg.ENVIRONMENT_USD
out.parent.mkdir(parents=True, exist_ok=True)
if out.exists():
    out.unlink()
stage = Usd.Stage.CreateNew(str(out))
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
world = UsdGeom.Xform.Define(stage, "/World")
stage.SetDefaultPrim(world.GetPrim())
# 주의: GUI 에서 저장하면 붙는 렌더 설정(rtx:useViewLightingMode)은 넣지 않는다. 화면 없이 열면 GPU 가 멈춘다


# ------------------------------------------------------------
# 도우미
# ------------------------------------------------------------
def material(name, color, roughness=0.6, metallic=0.0):
    path = f"/World/FactoryLooks/{name}"
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def box(path, size, center, mat=None, collide=True, yaw=0.0):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.AddTranslateOp().Set(Gf.Vec3d(*center))
    if yaw:
        cube.AddRotateZOp().Set(yaw)
    cube.AddScaleOp().Set(Gf.Vec3f(*size))
    if collide:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    if mat:
        UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(mat)
    return cube


def pose_matrix(pos, yaw=0.0, scale=1.0):
    """배율 -> yaw -> 위치 순서의 변환 행렬 (USD 는 행 벡터: 왼쪽이 먼저)"""
    m = Gf.Matrix4d().SetScale(Gf.Vec3d(scale, scale, scale))
    m = m * Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw))
    return m * Gf.Matrix4d().SetTranslate(Gf.Vec3d(*pos))


def prop(path, url, pos, yaw=0.0, scale=1.0):
    """참조 에셋 하나. 에셋 쪽 xformOp 를 지우고 행렬 하나(xformOp:transform)로 놓는다 (자료형 충돌 없음)"""
    x = UsdGeom.Xform.Define(stage, path)
    x.GetPrim().GetReferences().AddReference(url)
    x.ClearXformOpOrder()
    x.AddTransformOp().Set(pose_matrix(pos, yaw, scale))
    return x


def floor_line(path, x0, y0, x1, y1, mat, width=0.08):
    """바닥에 칠한 선 (두께 2 mm, 충돌 없음)"""
    length = math.hypot(x1 - x0, y1 - y0)
    yaw = math.degrees(math.atan2(y1 - y0, x1 - x0))
    box(path, (length, width, 0.002), ((x0 + x1) / 2, (y0 + y1) / 2, 0.001), mat, collide=False, yaw=yaw)


def floor_rect(path, x0, y0, x1, y1, mat, width=0.08):
    UsdGeom.Xform.Define(stage, path)
    floor_line(f"{path}/s", x0, y0, x1, y0, mat, width)
    floor_line(f"{path}/n", x0, y1, x1, y1, mat, width)
    floor_line(f"{path}/w", x0, y0, x0, y1, mat, width)
    floor_line(f"{path}/e", x1, y0, x1, y1, mat, width)


# ------------------------------------------------------------
# 1. 건물: 칸마다 조각 하나 (cfg.FACTORY_CELLS)
#    조각 원래 좌표: 칸 = x 0 ~ 10, y -10 ~ 0 (가운데 (5, -5)), straight 는 서쪽(x = 0) 벽, corner_in 은 서쪽 + 북쪽 벽
#    yaw 로 벽을 원하는 쪽으로 돌린다: W 0, S +90, E 180, N -90 (corner_in: NW 0, SW +90, SE 180, NE -90)
# ------------------------------------------------------------
PIECE_FILES = {
    "center": "sm_warehouse_a01_h10m_center_01.usd",
    "corner": "sm_warehouse_a01_h10m_cornerin_01.usd",
}
WALL_YAW = {"W": 0.0, "S": 90.0, "E": 180.0, "N": -90.0}
CORNER_YAW = {"NW": 0.0, "SW": 90.0, "SE": 180.0, "NE": -90.0}

UsdGeom.Xform.Define(stage, "/World/Factory")
for (col, row), (kind, side, variant) in cfg.FACTORY_CELLS.items():
    x0, y0 = cfg.FACTORY_X0 + col * CELL, cfg.FACTORY_Y0 + row * CELL
    cx, cy = x0 + CELL / 2, y0 + CELL / 2
    if kind == "center":
        file, yaw = PIECE_FILES["center"], 0.0
    elif kind == "corner":
        file, yaw = PIECE_FILES["corner"], CORNER_YAW[side]
    else:                                                        # straight: 벽 무늬 aXX
        file, yaw = f"sm_warehouse_{variant}_h10m_straight_01.usd", WALL_YAW[side]
    # 조각의 칸 가운데(5, -5) 를 (cx, cy) 에 오게: T = C - R(yaw) * (5, -5) * S
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    px, py = 5.0 * S, -5.0 * S
    tx, ty = cx - (c * px - s * py), cy - (s * px + c * py)
    name = f"cell_x{col}_y{row}"                                  # x0 = 투입 열 (x -14 ~ -9)
    piece = prop(f"/World/Factory/{name}", KIT + file, (tx, ty, 0.0), yaw, S)
    log(f"  {name}: {kind:6s} {side or '':2s} {file}  가운데 ({cx:.1f}, {cy:.1f})")

stage.Save()                                                     # 조각 안의 prim 을 끄려면 먼저 열려 있어야 한다
# 기둥 끄기 (칸 모서리마다 서 있어서 라인 / AMR 길을 막는다. GUI 원본도 기둥을 껐다)
from isaacsim.core.utils.stage import is_stage_loading  # noqa: E402
import omni.usd  # noqa: E402

omni.usd.get_context().open_stage(str(out))
simulation_app.update()
while is_stage_loading():
    simulation_app.update()
stage = omni.usd.get_context().get_stage()
off = 0
for piece in stage.GetPrimAtPath("/World/Factory").GetChildren():
    for child in piece.GetChildren():
        if child.GetName().startswith("sm_column_"):
            child.SetActive(False)
            off += 1
log(f"기둥 {off} 개 끔")

# 지붕 떼기 (cfg.FACTORY_ROOF = False): 위에서 내려다볼 때 시야를 가리는 것을 모두 없앤다
#   1) 통째로 끄기: 조각 안의 Mesh 중 바닥에서 FACTORY_ROOF_CUT_Z 보다 위에만 있는 것
#      (지붕 겉면, 천장 판, 트러스, 천장 배관 / 환기 덕트 / 배선, 등기구 모형). FACTORY_ROOF_KEEP_NAMES 는 남긴다
#   2) 면만 잘라 내기: 가장자리 칸은 벽과 천장이 한 메시라 통째로 끌 수 없다. 그 메시에서 CUT_Z 위에만 있는 면만 뺀다 (벽 면은 바닥부터라 남는다)
#   실제로 빛을 내는 천장 조명(CeilingLights)은 지붕에 붙은 것이 아니라 따로 있는 RectLight 라 그대로 비춘다
def cut_faces_above(mesh_prim, z_cut, xform_cache):
    """메시에서 모든 꼭짓점이 z_cut(월드) 보다 높은 면을 뺀다. 뺀 면의 수를 돌려준다"""
    import numpy as np

    mesh = UsdGeom.Mesh(mesh_prim)
    points, counts, indices = mesh.GetPointsAttr().Get(), mesh.GetFaceVertexCountsAttr().Get(), mesh.GetFaceVertexIndicesAttr().Get()
    if not points or not counts or not indices:
        return 0
    counts, indices = np.array(counts), np.array(indices)
    matrix = np.array(xform_cache.GetLocalToWorldTransform(mesh_prim))
    world_z = np.array(points, dtype=float) @ matrix[:3, 2] + matrix[3, 2]
    starts = np.concatenate([[0], np.cumsum(counts)[:-1]])
    keep = np.minimum.reduceat(world_z[indices], starts) <= z_cut       # 면마다: 가장 낮은 꼭짓점이 z_cut 이하면 남긴다
    if keep.all():
        return 0
    corner_keep = np.repeat(keep, counts)                              # 면의 꼭짓점마다 (faceVarying 값용)

    def filtered(values, mask):
        return type(values)([values[i] for i in np.nonzero(mask)[0].tolist()])

    def filter_attr(attr, interpolation):
        values = attr.Get()
        if values is None:
            return
        if interpolation == UsdGeom.Tokens.faceVarying and len(values) == len(corner_keep):
            attr.Set(filtered(values, corner_keep))
        elif interpolation == UsdGeom.Tokens.uniform and len(values) == len(keep):
            attr.Set(filtered(values, keep))

    filter_attr(mesh.GetNormalsAttr(), mesh.GetNormalsInterpolation())
    for primvar in UsdGeom.PrimvarsAPI(mesh_prim).GetPrimvars():
        if not primvar.HasValue():
            continue
        filter_attr(primvar.GetIndicesAttr() if primvar.IsIndexed() else primvar.GetAttr(), primvar.GetInterpolation())
    new_index = np.cumsum(keep) - 1                                    # 남은 면의 새 번호 (GeomSubset 용)
    for subset in UsdGeom.Subset.GetAllGeomSubsets(mesh):
        faces = subset.GetIndicesAttr().Get()
        if faces is not None and subset.GetElementTypeAttr().Get() == UsdGeom.Tokens.face:
            subset.GetIndicesAttr().Set([int(new_index[f]) for f in faces if keep[f]])
    mesh.GetFaceVertexCountsAttr().Set(filtered(mesh.GetFaceVertexCountsAttr().Get(), keep))
    mesh.GetFaceVertexIndicesAttr().Set(filtered(mesh.GetFaceVertexIndicesAttr().Get(), corner_keep))
    return int((~keep).sum())


if not cfg.FACTORY_ROOF:
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    xform_cache = UsdGeom.XformCache()
    roof_prims, cut_prims = [], []
    for piece in stage.GetPrimAtPath("/World/Factory").GetChildren():
        for prim in Usd.PrimRange(piece):
            if not prim.IsA(UsdGeom.Mesh):
                continue
            name = prim.GetName().lower()
            bound = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            if bound.IsEmpty() or bound.GetMax()[2] <= cfg.FACTORY_ROOF_CUT_Z:
                continue
            if any(key in name for key in cfg.FACTORY_ROOF_KEEP_NAMES):
                continue
            if bound.GetMin()[2] > cfg.FACTORY_ROOF_CUT_Z:
                roof_prims.append(prim)                                 # 통째로 위에 있다
            elif (prim.GetParent().GetName().lower().startswith(cfg.FACTORY_ROOF_FACE_CUT_PARENT)
                  and not any(key in name for key in cfg.FACTORY_ROOF_FACE_CUT_SKIP)):
                cut_prims.append(prim)                                  # 벽과 한 덩어리: 위쪽 면만 자른다
    cut_faces = sum(cut_faces_above(prim, cfg.FACTORY_ROOF_CUT_Z, xform_cache) for prim in cut_prims)
    for prim in roof_prims:
        prim.SetActive(False)
    log(f"지붕 / 천장 구조물 {len(roof_prims)} 개 끔: {sorted({p.GetName() for p in roof_prims})}")
    log(f"벽과 붙은 천장 면 {cut_faces} 개 잘라 냄 (메시 {len(cut_prims)} 개: {sorted({p.GetName() for p in cut_prims})})")

# 바닥 충돌: 모듈 조각 바닥에 충돌체가 없을 수 있어서 z = 0 에 보이지 않는 충돌 평면을 깐다
ground = UsdGeom.Plane.Define(stage, "/World/Factory/FloorCollision")
ground.CreateAxisAttr("Z")
ground.CreateWidthAttr(200.0)
ground.CreateLengthAttr(200.0)
ground.CreatePurposeAttr("guide")                                # 화면에는 안 보인다
UsdPhysics.CollisionAPI.Apply(ground.GetPrim())

# ------------------------------------------------------------
# 2. 조명: 모듈 조각의 천장 등 + 은은한 전체 조명
# ------------------------------------------------------------
dome = UsdLux.DomeLight.Define(stage, "/Environment/FillLight")
dome.CreateIntensityAttr(cfg.FACTORY_FILL_LIGHT)
for i, (col, row) in enumerate(cfg.FACTORY_CELLS):            # 칸마다 천장 사각 조명 하나 (아래로 비춘다)
    x, y = cfg.FACTORY_X0 + (col + 0.5) * CELL, cfg.FACTORY_Y0 + (row + 0.5) * CELL
    lamp = UsdLux.RectLight.Define(stage, f"/World/Factory/CeilingLights/lamp_{i:02d}")
    lamp.AddTranslateOp().Set(Gf.Vec3d(x, y, cfg.FACTORY_CEILING_LIGHT_Z))
    lamp.CreateWidthAttr(3.0)
    lamp.CreateHeightAttr(0.6)
    lamp.CreateIntensityAttr(cfg.FACTORY_CEILING_LIGHT_INTENSITY)

# ------------------------------------------------------------
# 3. 꾸밈 프롭 (공장 구역). 라인마다 달린 것(투입 장비, 로봇, 정상 트레이 ...)은 build_scene.py 가 만든다
# ------------------------------------------------------------
yellow = material("paint_yellow", (0.95, 0.78, 0.05), 0.7)
red = material("paint_red", (0.85, 0.12, 0.1), 0.7)
green = material("paint_green", (0.15, 0.65, 0.25), 0.7)
gray = material("steel_gray", (0.55, 0.57, 0.6), 0.4, 0.5)
UsdGeom.Xform.Define(stage, "/World/FactoryProps")
P = "/World/FactoryProps"

# 3-1. 출하장 (북동쪽, cfg.SHIPPING_AREA): 바닥 구역선, 팔레트 + 상자, 대차, 트레이 교체대
sx0, sy0, sx1, sy1 = cfg.SHIPPING_AREA
floor_rect(f"{P}/Shipping/zone", sx0, sy0, sx1, sy1, yellow, 0.1)
for i, (x, y) in enumerate([(sx1 - 0.7, 17.4), (sx1 - 0.7, 18.8), (sx1 - 0.7, 20.2)]):   # 셔터 문(y 14) 옆은 비운다
    prop(f"{P}/Shipping/pallet_{i}", ISAAC + "Props/Pallet/pallet.usd", (x, y, 0.0), 90.0)
    for j, (dx, dy) in enumerate([(-0.18, -0.26), (-0.18, 0.26), (0.18, -0.26), (0.18, 0.26)][: 4 - i]):
        prop(f"{P}/Shipping/pallet_{i}/box_{j}", WH_PROPS + "SM_CardBoxA_01.usd", (dx, dy, 0.143), 90.0, 0.5)
prop(f"{P}/Shipping/dolly", ISAAC + "Props/Dolly/dolly_physics.usd", (2.4, 17.6, 0.02), 90.0)
# 트레이 교체대: 탁자 + 빈 PCB 트레이 (AMR 이 가득 찬 트레이를 내려놓고 빈 트레이를 싣는 곳) + AMR 정차 구역
tx, ty = cfg.TRAY_EXCHANGE_XY
box(f"{P}/Shipping/tray_table/top", (1.2, 0.6, 0.03), (tx, ty, 0.72 - 0.015), gray)
for k, (lx, ly) in enumerate([(-0.55, -0.25), (-0.55, 0.25), (0.55, -0.25), (0.55, 0.25)]):
    box(f"{P}/Shipping/tray_table/leg_{k}", (0.04, 0.04, 0.705), (tx + lx, ty + ly, 0.3525), gray)
for k in range(4):
    for h in range(3):
        prop(f"{P}/Shipping/tray_table/tray_{k}_{h}", "../assets/picow_tray/picow_tray.usd",
             (tx - 0.42 + k * 0.28, ty, 0.72 + 0.0055 * h), 90.0)
floor_rect(f"{P}/Shipping/tray_exchange_zone", tx - 0.9, ty - 1.7, tx + 0.9, ty - 0.45, green, 0.06)

# 3-2. 포장대 + 부품 보관 (출하장 서쪽, 북쪽 벽 앞)
prop(f"{P}/Packing/packing_table", ISAAC + "Props/PackingTable/packing_table.usd", (-0.6, 20.8, 0.0), 0.0)
for i, y in enumerate([17.6, 19.0]):
    prop(f"{P}/Storage/pallet_{i}", ISAAC + "Props/Pallet/pallet.usd", (-3.2, y, 0.0), 90.0)
    for j in range(2):
        prop(f"{P}/Storage/pallet_{i}/crate_{j}", WH_PROPS + "SM_CratePlasticNote_A_01.usd",
             (0.0, 0.0, 0.143 + 0.435 * j), 90.0, 0.9)

# 3-3. 검사 장비 보정대 (남쪽 벽 앞): 작업대 + 부품 상자 + 카메라 보정판
qx, qy = cfg.QC_TABLE_XY
prop(f"{P}/QC/thor_table", ISAAC + "Props/Mounts/thor_table.usd", (qx, qy, 0.795), 90.0)
prop(f"{P}/QC/klt", ISAAC + "Props/KLT_Bin/small_KLT.usd", (qx, qy + 0.25, 0.795 + 0.073), 90.0)
prop(f"{P}/QC/checkerboard", ISAAC + "Props/Camera/checkerboard_6x10.usd", (qx + 1.0, qy - 0.15, 0.0), 90.0)

# 3-4. AMR 통로 (라인 앞 -> 출하장): 바닥 노란 선. cfg.AMR_AISLE = [(x0, y0, x1, y1), ...] 통로 가운데 선의 꺾은선
for i, ((x0, y0), (x1, y1)) in enumerate(zip(cfg.AMR_AISLE, cfg.AMR_AISLE[1:])):
    floor_line(f"{P}/AMRAisle/seg_{i}", x0, y0, x1, y1, yellow, 0.1)

# 3-5. 수리 구역 (동쪽 빈 바닥, cfg.REPAIR_AREA): 바닥 파란 구역선, 수리대 (탁자 + 빈 트레이 + 부품 상자), AMR 정차 구역 (초록)
#      AMR 이 수리 가능 트레이(2 누락, 3 조립 불량)를 여기로 싣고 온다. 갈림길에서 여기까지는 파란 통로 선
blue = material("paint_blue", (0.12, 0.35, 0.8), 0.7)
rx0, ry0, rx1, ry1 = cfg.REPAIR_AREA
floor_rect(f"{P}/Repair/zone", rx0, ry0, rx1, ry1, blue, 0.1)
bx, by = cfg.REPAIR_TABLE_XY
box(f"{P}/Repair/repair_table/top", (1.2, 0.6, 0.03), (bx, by, 0.72 - 0.015), gray)
for k, (lx, ly) in enumerate([(-0.55, -0.25), (-0.55, 0.25), (0.55, -0.25), (0.55, 0.25)]):
    box(f"{P}/Repair/repair_table/leg_{k}", (0.04, 0.04, 0.705), (bx + lx, by + ly, 0.3525), gray)
for k in range(2):                                                # 빈 트레이 두 더미 (누락용, 조립 불량용)
    for h in range(3):
        prop(f"{P}/Repair/repair_table/tray_{k}_{h}", "../assets/picow_tray/picow_tray.usd",
             (bx - 0.42 + k * 0.28, by, 0.72 + 0.0055 * h), 90.0)
prop(f"{P}/Repair/repair_table/parts_bin", ISAAC + "Props/KLT_Bin/small_KLT.usd", (bx + 0.35, by, 0.72 + 0.073), 90.0)
sx, sy = cfg.AMR_STOPS["repair"][:2]                              # AMR 정차 구역: base_link 기준 뒤 1.12 m, 앞 0.32 m
floor_rect(f"{P}/Repair/amr_stop_zone", sx - 1.25, sy - 0.45, sx + 0.45, sy + 0.45, green, 0.06)
for i, ((x0, y0), (x1, y1)) in enumerate(zip(cfg.AMR_AISLE_REPAIR, cfg.AMR_AISLE_REPAIR[1:])):
    floor_line(f"{P}/AMRAisle/repair_{i}", x0, y0, x1, y1, blue, 0.1)

stage.GetRootLayer().Save()
log(f"저장: {out}")

# 확인 출력
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
r = cache.ComputeWorldBound(stage.GetPrimAtPath("/World/Factory")).ComputeAlignedRange()
log(f"건물 범위: {[round(v, 2) for v in r.GetMin()]} ~ {[round(v, 2) for v in r.GetMax()]}")
simulation_app.close()
sys.exit(0)
