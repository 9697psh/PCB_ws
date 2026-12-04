# ===== SCARA (Epson GX4-A351) STEP -> 링크별 STL + URDF =====
import os, math
import FreeCAD, FreeCADGui as Gui, Part, Mesh, MeshPart

OUT = "/home/rokey/scara_description"      # 결과 폴더 (snap 이라 홈 안이어야 함)
RHO = 2700.0                               # kg/m^3, mass 를 안 줄 때 쓰는 밀도
P = {                                      # 관절 축 위치 (mm, STEP 전체 좌표) - 측정값
    "joint1": (0.0, 0.0, 128.0),
    "joint2": (-220.0, 0.0, 166.0),
    "joint3": (-350.0, 0.0, 124.0),
}
TCP_Z = 124.0                              # 툴 끝(플랜지 아랫면) Z (mm). 재서 바꾸기
LIMITS = {                                 # (하한, 상한, effort, velocity) - 카탈로그로 확인
    "joint1": (-165.0, 165.0, 100, 3.0),   # deg
    "joint2": (-141.0, 141.0, 60, 3.0),    # deg
    "joint3": (0.0, 150.0, 200, 0.5),      # mm, 아래로 내려가는 방향이 +
    "joint4": (-360.0, 360.0, 10, 6.0),    # deg
}
FRAME = {"base_link": (0.0, 0.0, 0.0), "link1": P["joint1"], "link2": P["joint2"], "shaft": P["joint3"]}
DATA = {}


def _selected():
    shapes, names, seen = [], [], set()
    for sel in Gui.Selection.getSelectionEx('', 0):
        for sub in (sel.SubElementNames or ('',)):
            sub = sub[:sub.rfind('.') + 1] if sub else ''   # 면/모서리를 클릭해도 그 부품 전체
            key = (sel.Object.Name, sub)
            if key in seen:
                continue
            seen.add(key)
            if sub:
                shp = sel.Object.getSubObject(sub)              # 전체 좌표로 변환된 형상
                obj = sel.Object.getSubObject(sub, retType=1)
            else:
                shp = Part.getShape(sel.Object)
                obj = sel.Object
            if shp is None or shp.isNull():
                continue
            shapes.append(shp)
            names.append(obj.Label if obj else sub)
    return shapes, names


def export(link, mass=None, deflection=0.2):
    """트리/3D 화면에서 그 링크 부품을 모두 선택한 뒤 export("link1") 처럼 호출."""
    if link not in FRAME:
        print("링크 이름은", list(FRAME), "중 하나")
        return
    shapes, names = _selected()
    if not shapes:
        print("선택된 부품이 없습니다")
        return
    comp = Part.makeCompound(shapes)
    os.makedirs(OUT + "/meshes", exist_ok=True)
    m = MeshPart.meshFromShape(Shape=comp, LinearDeflection=deflection, AngularDeflection=0.35, Relative=False)
    mat = FreeCAD.Matrix()
    mat.scale(0.001, 0.001, 0.001)                              # mm -> m
    m.transform(mat)
    m.write(f"{OUT}/meshes/{link}.stl")
    sols = [s for s in comp.Solids if abs(s.Volume) > 1e-6]
    if sols:
        ms = [abs(s.Volume) * 1e-9 * RHO for s in sols]
        M = sum(ms)
        c = FreeCAD.Vector()
        for s, mi in zip(sols, ms):
            c += s.CenterOfMass * mi
        c = c * (1.0 / M) * 0.001                               # m
        I = [[0.0] * 3 for _ in range(3)]
        for s, mi in zip(sols, ms):
            A = s.MatrixOfInertia.A
            sg = 1.0 if s.Volume > 0 else -1.0
            d = s.CenterOfMass * 0.001 - c
            dv, dd = (d.x, d.y, d.z), d.dot(d)
            for r in range(3):
                for k in range(3):
                    I[r][k] += sg * A[r * 4 + k] * RHO * 1e-15 + mi * ((dd if r == k else 0.0) - dv[r] * dv[k])
    else:                                                       # 솔리드가 없으면 상자로 근사
        print("[경고] 솔리드 없음 -> 바운딩 박스로 관성 근사")
        bb = comp.BoundBox
        M = 1.0
        c = bb.Center * 0.001
        a, b, h = bb.XLength * 0.001, bb.YLength * 0.001, bb.ZLength * 0.001
        I = [[M / 12 * (b * b + h * h), 0, 0], [0, M / 12 * (a * a + h * h), 0], [0, 0, M / 12 * (a * a + b * b)]]
    if mass:                                                    # 실제 질량을 알면 비율로 맞춤
        k = mass / M
        I = [[v * k for v in row] for row in I]
        M = mass
    for r in range(3):
        I[r][r] = max(I[r][r], 1e-6)
    f = FRAME[link]
    com = (c.x - f[0] * 0.001, c.y - f[1] * 0.001, c.z - f[2] * 0.001)   # 링크 프레임 기준
    DATA[link] = dict(mass=M, com=com, I=I)
    print(f"[{link}] 부품 {len(names)}개: {names}")
    print(f"   삼각형 {m.CountFacets}, 질량 {M:.3f} kg, COM(링크기준) {tuple(round(v, 4) for v in com)}")


def _f(v):
    return " ".join(f"{x:.6g}" for x in v)


def _inertial(link):
    d = DATA.get(link) or dict(mass=1.0, com=(0, 0, 0), I=[[1e-3, 0, 0], [0, 1e-3, 0], [0, 0, 1e-3]])
    I = d["I"]
    return (f'    <inertial><origin xyz="{_f(d["com"])}" rpy="0 0 0"/><mass value="{d["mass"]:.6g}"/>\n'
            f'      <inertia ixx="{I[0][0]:.6g}" ixy="{I[0][1]:.6g}" ixz="{I[0][2]:.6g}" '
            f'iyy="{I[1][1]:.6g}" iyz="{I[1][2]:.6g}" izz="{I[2][2]:.6g}"/></inertial>\n')


def _link(link, prefix):
    path = f"{OUT}/meshes/{link}.stl"
    geo = ""
    if os.path.exists(path):
        o = _f([-x * 0.001 for x in FRAME[link]])                # visual origin = -P
        g = f'<geometry><mesh filename="{prefix}{path}"/></geometry>'
        geo = (f'    <visual><origin xyz="{o}" rpy="0 0 0"/>{g}</visual>\n'
               f'    <collision><origin xyz="{o}" rpy="0 0 0"/>{g}</collision>\n')
    return f'  <link name="{link}">\n{geo}{_inertial(link)}  </link>\n'


def _joint(name, typ, parent, child, xyz, axis=None, lim=None):
    s = (f'  <joint name="{name}" type="{typ}">\n    <parent link="{parent}"/><child link="{child}"/>\n'
         f'    <origin xyz="{_f(xyz)}" rpy="0 0 0"/>\n')
    if axis:
        s += f'    <axis xyz="{_f(axis)}"/>\n'
    if lim:
        s += f'    <limit lower="{lim[0]:.6g}" upper="{lim[1]:.6g}" effort="{lim[2]}" velocity="{lim[3]}"/>\n'
    return s + '  </joint>\n'


def write_urdf():
    for k in FRAME:
        if k not in DATA:
            print(f"[경고] {k} 를 아직 export 하지 않음 -> 메시 없음/임시 관성값")
    p1, p2, p3 = [[x * 0.001 for x in P[k]] for k in ("joint1", "joint2", "joint3")]
    sub = lambda a, b: [x - y for x, y in zip(a, b)]
    L = {}
    for k, v in LIMITS.items():
        lo, hi = (v[0] * 0.001, v[1] * 0.001) if k == "joint3" else (math.radians(v[0]), math.radians(v[1]))
        L[k] = (lo, hi, v[2], v[3])
    os.makedirs(OUT + "/urdf", exist_ok=True)
    for fname, prefix in (("scara.urdf", "file://"), ("scara_isaac.urdf", "")):
        x = '<?xml version="1.0"?>\n<robot name="scara">\n  <link name="world"/>\n'
        x += _joint("world_fixed", "fixed", "world", "base_link", (0, 0, 0))
        x += _link("base_link", prefix)
        x += _joint("joint1", "revolute", "base_link", "link1", p1, (0, 0, 1), L["joint1"])
        x += _link("link1", prefix)
        x += _joint("joint2", "revolute", "link1", "link2", sub(p2, p1), (0, 0, 1), L["joint2"])
        x += _link("link2", prefix)
        x += _joint("joint3", "prismatic", "link2", "shaft_lin", sub(p3, p2), (0, 0, -1), L["joint3"])
        x += ('  <link name="shaft_lin">\n    <inertial><mass value="0.01"/>'
              '<inertia ixx="1e-6" ixy="0" ixz="0" iyy="1e-6" iyz="0" izz="1e-6"/></inertial>\n  </link>\n')
        x += _joint("joint4", "revolute", "shaft_lin", "shaft", (0, 0, 0), (0, 0, 1), L["joint4"])
        x += _link("shaft", prefix)
        x += _joint("tcp_fixed", "fixed", "shaft", "tcp", (0, 0, (TCP_Z - P["joint3"][2]) * 0.001))
        x += '  <link name="tcp"/>\n</robot>\n'
        with open(f"{OUT}/urdf/{fname}", "w") as fp:
            fp.write(x)
    print(f"저장: {OUT}/urdf/scara.urdf (RViz용), scara_isaac.urdf (Isaac Sim용)")


print("준비 완료. 부품 선택 -> export('base_link'/'link1'/'link2'/'shaft') -> write_urdf()")
