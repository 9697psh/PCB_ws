"""RG2 (공개 메시) + Pico 전용 핑거팁, 핑거 홈을 판 6 포켓 트레이. OCP 형상을 만든다"""
import sys, math
sys.path.insert(0, __file__.rsplit('/', 1)[0])
from gripper_cfg import *
from stl_util import read_stl
from OCP.gp import gp_Pnt, gp_Trsf, gp_Vec, gp_Ax1, gp_Dir
from OCP.BRepBuilderAPI import (BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace, BRepBuilderAPI_Sewing,
                                BRepBuilderAPI_MakeSolid, BRepBuilderAPI_Transform)
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse, BRepAlgoAPI_Common
from OCP.BRepLib import BRepLib
from OCP.TopoDS import TopoDS
from OCP.TopAbs import TopAbs_SHELL
from OCP.TopExp import TopExp_Explorer
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.BRepCheck import BRepCheck_Analyzer

RG2_MESH = "ext/onrobot/onrobot_rg_description/meshes/rg2/collision/"

def box(x0, x1, y0, y1, z0, z1):
    return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape()

def fuse(a, b):
    f = BRepAlgoAPI_Fuse(a, b); f.Build(); assert f.IsDone()
    u = ShapeUpgrade_UnifySameDomain(f.Shape(), True, True, False); u.Build(); return u.Shape()

def cut(a, b):
    c = BRepAlgoAPI_Cut(a, b); c.Build(); assert c.IsDone(); return c.Shape()

def T(dx=0, dy=0, dz=0):
    t = gp_Trsf(); t.SetTranslation(gp_Vec(dx, dy, dz)); return t

def R(axis, deg):
    t = gp_Trsf(); t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(*axis)), math.radians(deg)); return t

def mul(*ts):
    out = gp_Trsf()
    for t in ts: out = out.Multiplied(t)
    return out

def moved(shape, t):
    return BRepBuilderAPI_Transform(shape, t, True).Shape()

def stl_solid(path, scale=1000.0):
    sew = BRepBuilderAPI_Sewing(1e-3)
    for tri in read_stl(path) * scale:
        p = [gp_Pnt(*map(float, q)) for q in tri]
        if min(p[0].Distance(p[1]), p[1].Distance(p[2]), p[0].Distance(p[2])) < 1e-6: continue
        f = BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakePolygon(p[0], p[1], p[2], True).Wire(), True)
        if f.IsDone(): sew.Add(f.Face())
    sew.Perform()
    e = TopExp_Explorer(sew.SewedShape(), TopAbs_SHELL)
    so = BRepBuilderAPI_MakeSolid(TopoDS.Shell_s(e.Current())).Solid()
    BRepLib.OrientClosedSolid_s(so)
    assert BRepCheck_Analyzer(so).IsValid(), path
    return so

def fingertip():
    """전용 핑거팁 한 개 (RG2 핑거 좌표). 좌우가 같은 부품이다
       장착부: 기본 패드가 있던 자리 (y 14.5 ~ 18.95, z 23 ~ 52.8, 폭 20)
       몸통:   핑거 끝 아래로, 두께 = 죠 3 + 턱 2.5, 폭 30
       죠:     마지막 3.8 mm, 두께 3"""
    p = RG2_FINGER_PAD
    z_tip = p["z1"] + TIP_EXTENSION
    z_sh = z_tip - JAW_DROP
    mount = box(-MOUNT_HALF_X, MOUNT_HALF_X, p["y0"], p["y1"], p["z0"], p["z1"])
    body = box(-JAW_LENGTH / 2, JAW_LENGTH / 2, TIP_OUTER_Y, JAW_Y + SHOULDER_DEPTH, p["z1"], z_sh)
    jaw = box(-JAW_LENGTH / 2, JAW_LENGTH / 2, TIP_OUTER_Y, JAW_Y, z_sh, z_tip)
    return fuse(fuse(mount, body), jaw)

_RG2 = {}
def rg2_shapes():
    """RG2 링크 형상 (각 링크 좌표). 한 번만 만든다"""
    if not _RG2:
        p = RG2_FINGER_PAD
        _RG2["base"] = stl_solid(RG2_MESH + "base_link.stl")
        _RG2["outer_knuckle"] = stl_solid(RG2_MESH + "outer_knuckle.stl")
        _RG2["inner_knuckle"] = stl_solid(RG2_MESH + "inner_knuckle.stl")
        # 기본 패드를 떼어 낸 핑거
        _RG2["finger"] = cut(stl_solid(RG2_MESH + "inner_finger.stl"), box(-20, 20, p["y0"], p["y1"] + 5, p["z0"] - 11, p["z1"] + 5))
        _RG2["tip"] = fingertip()
    return _RG2

def rg2_links(theta):
    """finger_joint = theta 일 때의 부품 목록 [(이름, 형상(링크 좌표), 색, 그리퍼 좌표로 가는 변환)]
       그리퍼 좌표: 원점 = 플랜지, +z = 도구 방향, 닫는 방향 = y"""
    sh = rg2_shapes()
    deg = math.degrees(theta)
    oy, oz = RG2_OUTER_PIVOT; iy, iz = RG2_INNER_PIVOT; ay, az = RG2_ARM
    silver, black, blue = (0.75, 0.75, 0.77), (0.08, 0.08, 0.09), (0.10, 0.35, 0.75)
    parts = [("rg2_base", sh["base"], silver, gp_Trsf())]
    for side, pre in (("L", gp_Trsf()), ("R", R((0, 0, 1), 180))):       # 오른쪽 = 왼쪽을 z 축으로 180 deg
        t_ok = mul(pre, T(0, -oy, oz), R((1, 0, 0), -deg))
        t_fin = mul(t_ok, T(0, ay, az), R((1, 0, 0), deg))
        t_ik = mul(pre, T(0, -iy, iz), R((1, 0, 0), -deg))
        parts += [(f"rg2_outer_knuckle_{side}", sh["outer_knuckle"], silver, t_ok), (f"rg2_inner_knuckle_{side}", sh["inner_knuckle"], silver, t_ik),
                  (f"rg2_finger_{side}", sh["finger"], black, t_fin), (f"pico_fingertip_{side}", sh["tip"], blue, t_fin)]
    return parts

def notch_tool():
    """6 포켓 트레이에서 파낼 핑거 홈 (트레이 좌표)"""
    out = None
    for px in POCKET_X:
        for py in POCKET_Y:
            for s in (-1, 1):
                x0, x1 = sorted((px + s * (POCKET_HALF_W - NOTCH_INSIDE), px + s * (POCKET_HALF_W + NOTCH_WIDTH)))
                b = box(x0, x1, py - NOTCH_LENGTH / 2, py + NOTCH_LENGTH / 2, -NOTCH_DEPTH, 1.0)
                out = b if out is None else fuse(out, b)
    return out

def notched_tray(tray):
    c = cut(tray, notch_tool())
    u = ShapeUpgrade_UnifySameDomain(c, True, True, False); u.Build()
    e = TopExp_Explorer(u.Shape(), __import__("OCP.TopAbs", fromlist=["TopAbs_SOLID"]).TopAbs_SOLID)
    solids = []
    while e.More(): solids.append(e.Current()); e.Next()
    assert len(solids) == 1, len(solids)             # 트레이가 조각나지 않았는지
    return solids[0]
