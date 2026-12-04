"""그리퍼 STEP 내보내기 / 읽어 들이기 (FreeCAD 콘솔에서 돈다).

내보내기 (gripper_dims.py 치수 -> cad/gripper.step):
  GRIPPER_CAD_MODE=export freecad.cmd ~/scara_description/tools/gripper_cad.py
읽어 들이기 (고친 STEP -> meshes/gripper_*.stl + work/gripper_from_step.json):
  GRIPPER_CAD_MODE=import GRIPPER_STEP=~/scara_description/cad/gripper.step freecad.cmd ~/scara_description/tools/gripper_cad.py
보통은 tools/apply_gripper_step.sh 가 이 둘과 나머지 단계를 대신 돌린다.

STEP 구조 (FreeCAD 에서 열면 보이는 트리)
  gripper
  ├─ frame       (알루미늄)  hub, manifold
  ├─ compliance  (강)        comp_flange, comp_body, comp_rod, fitting_a_h, fitting_a_v, ...
  └─ cups                    adapter_a, stem_a, cup_a (고무), adapter_b, cup_b
규칙
- 부품 이름 앞부분으로 재질이 정해진다 (gripper_dims.MATERIAL_BY_PREFIX). 새 부품은 그 규칙대로 이름을 붙인다
- cup_a, cup_b 의 맨 아랫면 = 컵 입술 = 흡착점. 이 이름은 바꾸지 말 것
- 색은 STEP 이 아니라 ~/scara_description/gripper_style.json 에서 정한다 (콘솔 FreeCAD 는 STEP 색을 못 읽는다)
- 단위 mm, 좌표는 샤프트 프레임 (원점 = 샤프트 아랫면 중심, +z 위). 원점을 옮기면 로봇에 붙는 자리도 옮겨진다
"""
import json
import math
import os
import sys

import FreeCAD
import Import
import MeshPart
import Part

V = FreeCAD.Vector
ROOT = "/home/rokey/scara_description"
sys.path.insert(0, ROOT + "/tools")
import gripper_dims as D  # noqa: E402

MODE = os.environ.get("GRIPPER_CAD_MODE", "export")
STEP = os.path.expanduser(os.environ.get("GRIPPER_STEP", ROOT + "/cad/gripper.step"))


# ---------------------------------------------------------------- 도형
def cyl(d, z0, z1, x=0.0, y=0.0):
    return Part.makeCylinder(d / 2, z1 - z0, V(x, y, z0), V(0, 0, 1))


def hexa(af, z0, z1, x=0.0, y=0.0):
    r = af / math.sqrt(3)
    pts = [V(x + r * math.cos(math.pi / 6 + k * math.pi / 3), y + r * math.sin(math.pi / 6 + k * math.pi / 3), z0) for k in range(6)]
    return Part.Face(Part.makePolygon(pts + [pts[0]])).extrude(V(0, 0, z1 - z0))


def revolve_profile(rz, x=0.0):
    """(r, z) 점 (처음과 끝 r=0) 을 z 축으로 360 deg"""
    pts = [V(r, 0, z) for r, z in rz]
    if (pts[0] - pts[-1]).Length > 1e-9:
        pts.append(pts[0])
    sol = Part.Face(Part.makePolygon(pts)).revolve(V(0, 0, 0), V(0, 0, 1), 360)
    sol.translate(V(x, 0, 0))
    return Part.Solid(Part.Shell(sol.Faces)) if sol.ShapeType != "Solid" else sol


def build():
    parts = {"frame": [], "compliance": [], "cups": []}
    hub = cyl(D.HUB["od"], D.HUB["z0"], D.HUB["z1"]).cut(cyl(D.SHAFT_OD, 0.0, D.HUB["z1"] + 1))
    parts["frame"].append(("hub", hub))
    mx, my = D.MANI["x"] / 2, D.MANI["y"] / 2
    parts["frame"].append(("manifold", Part.makeBox(D.MANI["x"], D.MANI["y"], D.MANI["z"][1] - D.MANI["z"][0], V(-mx, -my, D.MANI["z"][0]))))
    parts["compliance"].append(("comp_flange", hexa(D.COMP["flange_af"], *D.COMP["flange_z"])))
    parts["compliance"].append(("comp_body", cyl(D.COMP["body_d"], *D.COMP["body_z"])))
    parts["compliance"].append(("comp_rod", cyl(D.COMP["rod_d"], *D.COMP["rod_z"])))
    fz, fd = D.FITTING["z"], D.FITTING["d"]
    for n, (x, d, _) in D.CUPS.items():
        parts["compliance"].append((f"fitting_{n}_h", Part.makeCylinder(fd / 2, D.FITTING["out"], V(x, my, fz), V(0, 1, 0))))
        parts["compliance"].append((f"fitting_{n}_v", cyl(fd, fz - fd / 2, fz + D.FITTING["up"], x, my + D.FITTING["out"] - fd / 2)))
    for n, (x, d, _) in D.CUPS.items():
        lip = D.LIP_Z[n]
        top = lip + D.BELLOWS_H_PER_D * d
        a0, a1 = D.ADAPTER["z"]
        parts["cups"].append((f"adapter_{n}", hexa(D.ADAPTER["af"], a0, a1, x)))
        if top < a0 - 1e-6:
            parts["cups"].append((f"stem_{n}", cyl(D.ADAPTER["stem_d"], top, a0, x)))
        else:
            top = a0
        h = top - lip
        parts["cups"].append((f"cup_{n}", revolve_profile([(d / 2 * r, top - h * t) for r, t in D.BELLOWS_PROFILE], x)))
    return parts


# ---------------------------------------------------------------- 내보내기
if MODE == "export":
    doc = FreeCAD.newDocument("gripper")
    top = doc.addObject("App::Part", "gripper")
    top.Label = "gripper"
    for g, items in build().items():
        grp = doc.addObject("App::Part", g)
        grp.Label = g
        top.addObject(grp)
        for name, shp in items:
            o = doc.addObject("Part::Feature", name)
            o.Label = name
            o.Shape = shp
            grp.addObject(o)
    doc.recompute()
    os.makedirs(os.path.dirname(STEP), exist_ok=True)
    Import.export([top], STEP)
    print(f"[cad] 내보냄: {STEP}")

# ---------------------------------------------------------------- 읽어 들이기
else:
    doc = FreeCAD.newDocument("imported")
    Import.insert(STEP, doc.Name)
    solids = []      # (이름, 묶음, 재질, Solid)
    for o in doc.Objects:
        if o.TypeId != "Part::Feature" or not hasattr(o, "Shape") or not o.Shape.Solids:
            continue
        parent = next((p.Label for p in o.InList if p.TypeId == "App::Part"), None)
        shp = o.Shape.copy()
        shp.Placement = o.getGlobalPlacement()          # App::Part 안에서 옮긴 것도 반영
        for s in shp.Solids:
            solids.append((o.Label, D.group_of(o.Label, parent), D.material_of(o.Label), s))
    assert solids, f"{STEP} 에 솔리드가 없다"
    assert any(n == "cup_a" for n, *_ in solids), "cup_a 라는 부품이 있어야 한다 (흡착점)"

    os.makedirs(ROOT + "/work", exist_ok=True)
    for g in D.GROUPS:                                  # 묶음별 STL (m)
        shp = [s for _, gg, _, s in solids if gg == g]
        mesh = MeshPart.meshFromShape(Shape=Part.makeCompound(shp) if shp else Part.makeBox(0.01, 0.01, 0.01),
                                      LinearDeflection=0.03, AngularDeflection=0.2, Relative=False)
        mat = FreeCAD.Matrix()
        mat.scale(0.001, 0.001, 0.001)
        mesh.transform(mat)
        mesh.write(f"{ROOT}/meshes/gripper_{g}.stl")

    # 질량 (부품별 부피 x 밀도, 겹친 부피는 두 번 센다 = 근사)
    M, C = 0.0, V()
    for _, _, mat_, s in solids:
        m = abs(s.Volume) * 1e-9 * D.RHO[mat_]
        M += m
        C += s.CenterOfMass * m
    C = C * (1.0 / M)
    I = [[0.0] * 3 for _ in range(3)]
    for _, _, mat_, s in solids:
        rho = D.RHO[mat_]
        m = abs(s.Volume) * 1e-9 * rho
        A = s.MatrixOfInertia.A                          # 단위 밀도, mm^5
        d = s.CenterOfMass - C
        dv = (d.x, d.y, d.z)
        for r in range(3):
            for k in range(3):
                I[r][k] += A[r * 4 + k] * rho * 1e-15 + m * 1e-6 * ((d.dot(d) if r == k else 0) - dv[r] * dv[k])

    cups = {}
    for name, _, _, s in solids:
        if name.startswith("cup_"):
            n = name[4:]
            bb = s.BoundBox
            cm = s.CenterOfMass                          # 축대칭 컵의 중심 (외곽 상자보다 정확)
            cups[n] = dict(x_mm=round(cm.x, 4), y_mm=round(cm.y, 4),
                           lip_z_mm=round(bb.ZMin, 4), top_z_mm=round(bb.ZMax, 4), diameter_mm=round(bb.XLength, 3))
    cols = []                                            # 충돌: frame / compliance 몸체의 외곽 상자 (피팅 제외)
    for name, g, _, s in solids:
        if g in ("frame", "compliance") and not name.startswith("fitting_"):
            bb = s.BoundBox
            cols.append(dict(type="box", center=[(bb.XMin + bb.XMax) / 2e3, (bb.YMin + bb.YMax) / 2e3, (bb.ZMin + bb.ZMax) / 2e3],
                             size=[bb.XLength / 1e3, bb.YLength / 1e3, bb.ZLength / 1e3], part=name))
    out = dict(step=STEP, mass_kg=round(M, 5), com_m=[C.x / 1e3, C.y / 1e3, C.z / 1e3], inertia_kgm2=I, cups=cups,
               collisions=cols, parts=[dict(name=n, group=g, material=m_, volume_mm3=round(s.Volume, 2)) for n, g, m_, s in solids])
    with open(ROOT + "/work/gripper_from_step.json", "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2, ensure_ascii=False)
    print(f"[cad] 읽음: {STEP}  부품 {len(solids)} 개, 질량 {M * 1000:.1f} g, 컵 {cups}")
