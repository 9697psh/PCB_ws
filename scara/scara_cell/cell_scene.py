"""SCARA 단위 시험 셀 씬 만들기 (Isaac Sim 안에서 호출). 값은 cell_config.py"""
import math

from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdLux, UsdPhysics

import cell_config as C

GRAY = (0.62, 0.63, 0.64)
DARK = (0.10, 0.10, 0.11)
STEEL = (0.35, 0.37, 0.40)
TRAY = (0.18, 0.19, 0.21)
GREEN = (0.10, 0.75, 0.30)
RED = (0.90, 0.15, 0.10)


def matte(stage, prim, color, rough=1.0, path=None):
    """반사 없는 무광 재질 (카메라에 조명이 비치지 않게)"""
    from pxr import UsdShade
    path = path or f"/World/Looks/matte_{len(list(stage.GetPrimAtPath('/World/Looks').GetChildren())) if stage.GetPrimAtPath('/World/Looks') else 0}"
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    sh.CreateInput("useSpecularWorkflow", Sdf.ValueTypeNames.Int).Set(1)
    sh.CreateInput("specularColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.0, 0.0, 0.0))
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)
    return mat


def small_contact(prim, offset=0.0005):
    api = PhysxSchema.PhysxCollisionAPI.Apply(prim)
    api.CreateContactOffsetAttr().Set(offset)
    api.CreateRestOffsetAttr().Set(0.0)


def box(stage, path, center, size, color, collide=True, offset=0.0005):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.AddTranslateOp().Set(Gf.Vec3d(*center))
    c.AddScaleOp().Set(Gf.Vec3f(*size))
    c.CreateDisplayColorAttr().Set([Gf.Vec3f(*color)])
    if collide:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
        small_contact(c.GetPrim(), offset)
    return c


def cylinder(stage, path, center, radius, height, color):
    c = UsdGeom.Cylinder.Define(stage, path)
    c.CreateRadiusAttr(radius)
    c.CreateHeightAttr(height)
    c.CreateAxisAttr("Z")
    c.AddTranslateOp().Set(Gf.Vec3d(*center))
    c.CreateDisplayColorAttr().Set([Gf.Vec3f(*color)])
    return c


def legs(stage, root, xr, yr, top_z, floor_z, w=0.04, inset=0.03, color=STEEL):
    h = top_z - floor_z
    for i, (x, y) in enumerate([(xr[0] + inset, yr[0] + inset), (xr[0] + inset, yr[1] - inset),
                                (xr[1] - inset, yr[0] + inset), (xr[1] - inset, yr[1] - inset)]):
        box(stage, f"{root}/leg_{i}", (x, y, floor_z + h / 2), (w, w, h), color, offset=0.002)


def build_tables(stage):
    xr, yr = C.TABLE_X, C.TABLE_Y
    top = C.TABLE_TOP_Z
    UsdGeom.Xform.Define(stage, "/World/RobotTable")
    box(stage, "/World/RobotTable/top", ((xr[0] + xr[1]) / 2, (yr[0] + yr[1]) / 2, top - C.TABLE_THICK / 2),
        (xr[1] - xr[0], yr[1] - yr[0], C.TABLE_THICK), GRAY, offset=0.002)
    legs(stage, "/World/RobotTable", xr, yr, top - C.TABLE_THICK, C.FLOOR_Z)

    # 투입 컨베이어: 스탠드 + 벨트 (벨트 윗면 BELT_TOP_Z)
    bx, by = C.BELT_X, C.BELT_Y
    cx, cy = (bx[0] + bx[1]) / 2, (by[0] + by[1]) / 2
    UsdGeom.Xform.Define(stage, "/World/Conveyor")
    frame_top = C.BELT_TOP_Z - 0.012
    box(stage, "/World/Conveyor/frame", (cx, cy, frame_top - 0.015), (bx[1] - bx[0] + 0.04, by[1] - by[0] + 0.03, 0.03), STEEL, offset=0.002)
    belt = box(stage, "/World/Conveyor/belt", (cx, cy, C.BELT_TOP_Z - 0.006), (bx[1] - bx[0], by[1] - by[0], 0.012), DARK)
    matte(stage, belt.GetPrim(), (0.05, 0.05, 0.055), path="/World/Looks/belt")
    # 컨베이어: kinematic 강체 + 표면 속도 (PhysX 가 접촉에 벨트 속도를 넣는다 -> 보드는 마찰로 따라간다)
    UsdPhysics.RigidBodyAPI.Apply(belt.GetPrim()).CreateKinematicEnabledAttr(True)
    sv = PhysxSchema.PhysxSurfaceVelocityAPI.Apply(belt.GetPrim())
    sv.CreateSurfaceVelocityEnabledAttr(True)
    sv.CreateSurfaceVelocityLocalSpaceAttr(False)
    sv.CreateSurfaceVelocityAttr(Gf.Vec3f(C.BELT_SPEED, 0.0, 0.0))
    legs(stage, "/World/Conveyor", (bx[0] - 0.02, bx[1] + 0.02), (by[0] - 0.015, by[1] + 0.015), frame_top - 0.03, C.FLOOR_Z, w=0.03, inset=0.02)
    mark_pick_window(stage)


def mark_pick_window(stage, window=None):
    """로봇이 집는 구역 표시 (그림만, 충돌 없음). 값은 C.PICK_WINDOW_X 를 그대로 쓴다
    (cell_config.py 를 고치거나 --pick-window 옵션을 주면 다음 실행에 그대로 반영된다)
    - 구역: 벨트 폭 전체에 어두운 노란 판 (비전의 초록 기판 판별과 겹치지 않는 색·밝기)
    - 상류 한계 = 노란 선 (보드가 넘으면 집기 시작), 하류 한계 = 빨간 선 (여기 전에 집기를 끝내야 함)
    - 로봇 팔이 닿는 최대 반경 (L1 + L2) 을 벨트 위에 점선으로"""
    x0, x1 = window or C.PICK_WINDOW_X
    by = C.BELT_Y
    cy, w = (by[0] + by[1]) / 2, by[1] - by[0]
    z = C.BELT_TOP_Z
    root = "/World/Conveyor/pick_zone"
    if stage.GetPrimAtPath(root):
        stage.RemovePrim(root)
    UsdGeom.Xform.Define(stage, root)
    area = box(stage, f"{root}/area", ((x0 + x1) / 2, cy, z + 0.00015), (x1 - x0, w, 0.0003), (0.30, 0.25, 0.06), collide=False)
    matte(stage, area.GetPrim(), (0.30, 0.25, 0.06), path="/World/Looks/pick_zone")
    box(stage, f"{root}/upstream", (x0, cy, z + 0.0004), (0.004, w, 0.0008), (0.95, 0.80, 0.10), collide=False)
    box(stage, f"{root}/downstream", (x1, cy, z + 0.0004), (0.004, w, 0.0008), RED, collide=False)
    R = C.L1 + C.L2                                  # 팔이 닿는 최대 반경 (로봇 베이스 = 원점)
    k = 0
    for y in [by[0] + i * 0.008 for i in range(int(w / 0.008) + 1)]:
        if abs(y) >= R:
            continue
        for x in (-math.sqrt(R * R - y * y), math.sqrt(R * R - y * y)):
            if C.BELT_X[0] <= x <= C.BELT_X[1]:
                box(stage, f"{root}/reach_{k}", (x, y, z + 0.0004), (0.003, 0.003, 0.0008), (0.30, 0.75, 0.95), collide=False)
                k += 1


def build_container(stage, path="/World/Container"):
    """kinematic 강체 하나: 판 + 트레이 6 개 (각 트레이 = 바닥 + 벽 4). 포켓 +y 끝에 초록 표시 (USB 쪽)"""
    x0, y0 = C.CONTAINER_CENTER
    root = UsdGeom.Xform.Define(stage, path)
    root.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0))
    root.AddOrientOp().Set(Gf.Quatf(1, 0, 0, 0))
    rb = UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    rb.CreateKinematicEnabledAttr(True)
    pz = C.TABLE_TOP_Z + C.PLATE_SIZE[2] / 2
    box(stage, f"{path}/plate", (x0, y0, pz), C.PLATE_SIZE, DARK)
    floor_top = C.TABLE_TOP_Z + C.PLATE_SIZE[2] + C.TRAY_FLOOR
    px, py = C.POCKET
    w, h = C.TRAY_WALL, C.TRAY_WALL_H
    slots = []
    i = 0
    for ty in C.TRAY_ROWS_Y:
        for tx in C.TRAY_COLS_X:
            t = f"{path}/tray_{i}"
            UsdGeom.Xform.Define(stage, t)
            ox, oy = px + 2 * w, py + 2 * w
            box(stage, f"{t}/floor", (tx, ty, floor_top - C.TRAY_FLOOR / 2), (ox, oy, C.TRAY_FLOOR), TRAY)
            wz = floor_top + h / 2
            box(stage, f"{t}/wall_xn", (tx - px / 2 - w / 2, ty, wz), (w, oy, h), TRAY)
            box(stage, f"{t}/wall_xp", (tx + px / 2 + w / 2, ty, wz), (w, oy, h), TRAY)
            box(stage, f"{t}/wall_yn", (tx, ty - py / 2 - w / 2, wz), (px, w, h), TRAY)
            box(stage, f"{t}/wall_yp", (tx, ty + py / 2 + w / 2, wz), (px, w, h), TRAY)
            yaw = math.radians(C.TRAY_YAW_DEG)
            mark = (tx - math.sin(yaw) * (py / 2 + w / 2), ty + math.cos(yaw) * (py / 2 + w / 2), floor_top + h + 0.0003)
            box(stage, f"{t}/usb_mark", mark, (0.010, 0.002, 0.0006), GREEN, collide=False)
            slots.append((tx, ty, floor_top, yaw))
            i += 1
    return slots


def build_robot(stage, path="/World/scara"):
    prim = stage.DefinePrim(path, "Xform")
    prim.GetReferences().AddReference(str(C.ROBOT_USD))
    # 물리 쪽 관절 속도 상한을 궤적 계획 값보다 조금 크게 (USD 기본 3 rad/s 는 너무 느리다)
    for n in ("joint1", "joint2", "joint3", "joint4"):
        j = stage.GetPrimAtPath(f"{path}/joints/{n}")
        v = C.J_VMAX[n] * C.PHYSX_VMAX_MARGIN
        PhysxSchema.PhysxJointAPI.Apply(j).CreateMaxJointVelocityAttr().Set(float(v if n == "joint3" else math.degrees(v)))
    # 흡착 그리퍼는 로봇 USD (scara_gripper.usd) 에 들어 있다 (예전 임시 도구 모양은 뺐다)
    return prim


def build_lights(stage):
    UsdLux.DomeLight.Define(stage, "/World/Lights/dome").CreateIntensityAttr(C.LIGHT_DOME)   # 그림자 쪽도 보이게 고르게
    d = UsdLux.DistantLight.Define(stage, "/World/Lights/sun")
    d.CreateIntensityAttr(C.LIGHT_SUN)
    d.CreateAngleAttr(2.0)
    UsdGeom.Xformable(d).AddRotateXYZOp().Set(Gf.Vec3f(-25, 15, 20))


def add_pcb(stage, path, pos, yaw):
    x = UsdGeom.Xform.Define(stage, path)
    x.GetPrim().GetReferences().AddReference(str(C.PCB_USD))
    x.ClearXformOpOrder()
    x.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*pos))
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw)).GetQuat()
    x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(q)
    board = stage.GetPrimAtPath(f"{path}/collision/board")
    if board:
        small_contact(board)
    # RP2040 / RF 실드 충돌 상자 (컵이 실제 부품 윗면에 붙게. 없으면 판 윗면까지 1 mm 넘게 떨어져 안 붙는다)
    for name, (cx, cy), (sx, sy), top in C.PCB_PARTS_COL:
        c = UsdGeom.Cube.Define(stage, f"{path}/collision/{name}")
        c.CreateSizeAttr(1.0)
        h = top - 0.48
        c.AddTranslateOp().Set(Gf.Vec3d(cx * 1e-3, cy * 1e-3, (0.48 + h / 2) * 1e-3))
        c.AddScaleOp().Set(Gf.Vec3f(sx * 1e-3, sy * 1e-3, h * 1e-3))
        c.CreatePurposeAttr().Set(UsdGeom.Tokens.guide)
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
        small_contact(c.GetPrim())
    return x.GetPrim()


def build_all(stage):
    UsdGeom.Scope.Define(stage, "/World/PCBs")
    build_lights(stage)
    build_tables(stage)
    slots = build_container(stage)
    build_robot(stage)
    import vision
    vision.build_camera(stage)
    return slots
