"""URDF 도구 부분(샤프트 아래) 미리보기: matplotlib 3D (Isaac 없이 빠르게 모양 확인용)
실행: python3 tools/preview_urdf_tool.py robot/scara_dual_gripper.urdf 출력.png"""
import math, struct, sys, xml.etree.ElementTree as ET
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from matplotlib import font_manager as fm
F = "/usr/share/fonts/truetype/nanum/NanumGothic.ttf"; fm.fontManager.addfont(F)
plt.rcParams.update({"font.family": fm.FontProperties(fname=F).get_name(), "axes.unicode_minus": False, "font.size": 9})


def read_stl(path):
    b = open(path, "rb").read()
    if b[:5] == b"solid" and b"facet" in b[:400]:
        v = [list(map(float, l.split()[1:4])) for l in b.decode().splitlines() if l.strip().startswith("vertex")]
        return np.array(v).reshape(-1, 3, 3)
    n = struct.unpack("<I", b[80:84])[0]
    a = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return a["v"].reshape(-1, 3, 3).astype(float)


def box(sx, sy, sz):
    c = np.array([[x, y, z] for x in (-sx / 2, sx / 2) for y in (-sy / 2, sy / 2) for z in (-sz / 2, sz / 2)])
    F_ = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
    return [c[list(f)] for f in F_]


def cyl(r, h, n=24):
    t = np.linspace(0, 2 * np.pi, n + 1)
    top = np.c_[r * np.cos(t), r * np.sin(t), np.full_like(t, h / 2)]; bot = top.copy(); bot[:, 2] = -h / 2
    return [top, bot] + [np.array([bot[i], bot[i + 1], top[i + 1], top[i]]) for i in range(n)]


def Tm(xyz, rz=0.0):
    T = np.eye(4); c, s = math.cos(rz), math.sin(rz)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]; T[:3, 3] = xyz; return T


def tool_polys(urdf, q, root="shaft"):
    r = ET.parse(urdf).getroot()
    links = {l.get("name"): l for l in r.findall("link")}
    kids = {}
    for j in r.findall("joint"):
        kids.setdefault(j.find("parent").get("link"), []).append(j)
    out, frames = [], {}

    def walk(name, T):
        frames[name] = T
        for v in links[name].findall("visual"):
            o = v.find("origin"); xyz = [float(a) for a in o.get("xyz").split()] if o is not None else [0, 0, 0]
            vyaw = float(o.get("rpy", "0 0 0").split()[2]) if o is not None else 0.0
            g = v.find("geometry")[0]; col = v.find("material/color")
            rgba = [float(a) for a in col.get("rgba").split()] if col is not None else [0.7, 0.7, 0.7, 1]
            if g.tag == "mesh": polys = list(read_stl(g.get("filename")))
            elif g.tag == "box": polys = box(*[float(a) for a in g.get("size").split()])
            else: polys = cyl(float(g.get("radius")), float(g.get("length")))
            M = T @ Tm(xyz, vyaw)
            out.append(([(M[:3, :3] @ p.T).T + M[:3, 3] for p in polys], rgba))
        for j in kids.get(name, []):
            o = j.find("origin"); xyz = np.array([float(a) for a in o.get("xyz").split()]); jyaw = float(o.get("rpy", "0 0 0").split()[2])
            ax = j.find("axis"); ax = np.array([float(a) for a in ax.get("xyz").split()]) if ax is not None else np.zeros(3)
            v = q.get(j.get("name"), 0.0)
            J = Tm(xyz, jyaw) @ (Tm(ax * v) if j.get("type") == "prismatic" else Tm((0, 0, 0), v * ax[2] if j.get("type") == "revolute" else 0.0))
            walk(j.find("child").get("link"), T @ J)
    walk(root, np.eye(4))
    return out, frames


def board(cx, cy, z, yaw):
    """보드 21 x 52.4 mm 윤곽 (보드 원점 기준), 월드로"""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = np.array([[-0.0105, -0.0262], [0.0105, -0.0262], [0.0105, 0.0262], [-0.0105, 0.0262]])
    return [np.c_[cx + c * pts[:, 0] - s * pts[:, 1], cy + s * pts[:, 0] + c * pts[:, 1], np.full(4, z)]]


if __name__ == "__main__":
    urdf, png = sys.argv[1], sys.argv[2]
    cases = [("관절 모두 0: 간격 31 mm, 컵 줄 = 브래킷과 직각", dict()),
             ("A 들고 올림(15 mm) + 회전 -10°, B +8°", dict(lift_a=0.015, mod_a_rot=math.radians(-10), mod_b_rot=math.radians(8)))]
    fig = plt.figure(figsize=(11, 4.8))
    for k, (title, q) in enumerate(cases):
        ax = fig.add_subplot(1, 2, k + 1, projection="3d")
        polys, fr = tool_polys(urdf, q)
        for P, rgba in polys:
            ax.add_collection3d(Poly3DCollection(P, facecolor=rgba[:3], edgecolor=(0, 0, 0, 0.08), linewidths=0.2, alpha=0.95))
        for m in ("a", "b"):          # 집은 보드: 보드 yaw = TCP yaw - 90, TCP = 보드 (0, -5.375 mm)
            T = fr[f"mod_{m}_tcp"]; yaw = math.atan2(T[1, 0], T[0, 0]) - math.pi / 2
            c, s = math.cos(yaw), math.sin(yaw); ox, oy = 0.0, 0.005375   # 보드 원점 = TCP - R*(0,-5.375mm)
            bx, by = T[0, 3] + (c * ox - s * oy), T[1, 3] + (s * ox + c * oy)
            ax.add_collection3d(Poly3DCollection(board(bx, by, T[2, 3] - 0.0035, yaw), facecolor="#2f8a5c", alpha=0.85))
            ax.text(T[0, 3], T[1, 3], T[2, 3] - 0.02, m.upper(), fontsize=11, fontweight="bold")
        ax.set_xlim(-0.07, 0.07); ax.set_ylim(-0.07, 0.07); ax.set_zlim(-0.13, 0.01)
        ax.set_box_aspect((0.14, 0.14, 0.14)); ax.view_init(elev=22, azim=-62)
        ax.set_xlabel("브래킷 x [m]"); ax.set_ylabel("y [m]"); ax.set_zlabel("z [m] (0 = 샤프트 아랫면)"); ax.set_title(title)
    fig.tight_layout(); fig.savefig(png, dpi=150)
    print("saved", png)
