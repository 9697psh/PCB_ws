# GX4-A351 STEP -> 링크별 STL(m, Z-up) + 관성값. FreeCADCmd 로 실행.
import os, json, math
import FreeCAD, Part, Mesh, MeshPart, Import
V = FreeCAD.Vector
ROOT = "/home/rokey/scara_description"
doc = FreeCAD.newDocument("gx4")
Import.insert(ROOT + "/work/gx4.stp", doc.Name)
LINKS = {   # 링크: (부품 라벨, 밀도 kg/m^3)
    "base_link":     (["_A251S-b", "_Straight"], 2700.0),
    "link1":         (["_A351S_J1_ARM"], 2700.0),
    "link2":         (["_A251S-a"], 2700.0),
    "shaft":         (["_A251S"], 7850.0),
    "link1_conduit": (["_A351S_CONDUIT"], 1200.0),   # 배선 덕트: link1 에 시각용으로만 붙이기
}
P = {"base_link": (0, 0, 0), "link1": (0, 0, 128.0), "link2": (-220.0, 0, 166.0),
     "shaft": (-350.0, 0, 124.0), "link1_conduit": (0, 0, 128.0)}   # mm, Z-up
def gshape(o):
    s = Part.getShape(o, transform=False).copy()
    s.Placement = o.getGlobalPlacement().multiply(s.Placement)
    s.rotate(V(0, 0, 0), V(1, 0, 0), 90)          # 원본 Y-up -> Z-up
    return s
os.makedirs(ROOT + "/meshes", exist_ok=True)
out = {}
for link, (labels, rho) in LINKS.items():
    shapes = [gshape(doc.getObjectsByLabel(l)[0]) for l in labels]
    comp = Part.makeCompound(shapes)
    m = MeshPart.meshFromShape(Shape=comp, LinearDeflection=0.15, AngularDeflection=0.3, Relative=False)
    mat = FreeCAD.Matrix(); mat.scale(0.001, 0.001, 0.001); m.transform(mat)
    m.write(f"{ROOT}/meshes/{link}.stl")
    sols = comp.Solids
    ms = [abs(s.Volume) * 1e-9 * rho for s in sols]
    M = sum(ms)
    c = V()
    for s, mi in zip(sols, ms): c += s.CenterOfMass * mi
    c = c * (1.0 / M) * 0.001
    I = [[0.0] * 3 for _ in range(3)]
    for s, mi in zip(sols, ms):
        A = s.MatrixOfInertia.A; sg = 1.0 if s.Volume > 0 else -1.0
        d = s.CenterOfMass * 0.001 - c; dv = (d.x, d.y, d.z); dd = d.dot(d)
        for r in range(3):
            for k in range(3):
                I[r][k] += sg * A[r*4+k] * rho * 1e-15 + mi * ((dd if r == k else 0) - dv[r] * dv[k])
    f = [x * 0.001 for x in P[link]]
    bb = comp.BoundBox
    out[link] = dict(parts=labels, density=rho, mass=round(M, 4), triangles=m.CountFacets,
        frame_world_m=f, visual_origin_m=[-x for x in f],
        com_link_m=[round(c.x - f[0], 5), round(c.y - f[1], 5), round(c.z - f[2], 5)],
        inertia=dict(ixx=I[0][0], ixy=I[0][1], ixz=I[0][2], iyy=I[1][1], iyz=I[1][2], izz=I[2][2]),
        bbox_world_mm=[round(bb.XMin,1), round(bb.XMax,1), round(bb.YMin,1), round(bb.YMax,1), round(bb.ZMin,1), round(bb.ZMax,1)])
    print(link, out[link]["mass"], out[link]["triangles"], out[link]["bbox_world_mm"])
# 관절 축 자동 확인: 수직 원통면 중심
def axes(label, rmin, rmax):
    s = gshape(doc.getObjectsByLabel(label)[0]); res = set()
    for fc in s.Faces:
        g = fc.Surface
        if isinstance(g, Part.Cylinder) and abs(abs(g.Axis.z) - 1) < 1e-6 and rmin <= g.Radius <= rmax:
            res.add((round(g.Center.x, 1), round(g.Center.y, 1), round(g.Radius, 1)))
    return sorted(res, key=lambda t: -t[2])[:6]
out["_axis_check"] = {"arm1(J1,J2)": axes("_A351S_J1_ARM", 20, 70), "arm2(J2,J3)": axes("_A251S-a", 10, 70), "shaft": axes("_A251S", 5, 20)}
print(out["_axis_check"])
json.dump(out, open(ROOT + "/inertial.json", "w"), indent=2, ensure_ascii=False)
