"""GX4 샤프트 끝에 다는 2컵 흡착 그리퍼 (Schmalz 계열 벨로우즈 컵 모양을 본뜬 근사 모델).

만드는 것
- meshes/gripper_frame.stl       클램프 허브 + 매니폴드 블록 (알루미늄)
- meshes/gripper_compliance.stl  스프링 버퍼(레벨 보정) + 원터치 엘보 피팅 (강)
- meshes/gripper_cups.stl        벨로우즈 컵 2개 + 육각 어댑터 (도전성 고무 / 황동)
- urdf/scara_gripper.urdf        scara_isaac.urdf 의 tcp 를 그리퍼로 바꾼 것 (원본 파일은 건드리지 않는다)
- gripper_params.json            치수, 질량(근사), 보드 -> TCP 변환

실행: python3 ~/scara_description/tools/make_gripper.py   (numpy 만 필요)

좌표: 샤프트 프레임 (원점 = 샤프트 아랫면 중심 = J3 0 에서 base 위 124 mm, +z 위), 단위 mm 로 만들고 STL 은 m 로 쓴다.
그리퍼 x 축 = 컵 두 개를 잇는 방향 = Pico 긴 변(+y, USB 쪽)이 놓이는 방향.
"""
import json
import math
import re
import struct
import sys
from pathlib import Path

import numpy as np

ROOT = Path("/home/rokey/scara_description")
SRC_URDF = ROOT / "urdf" / "scara_isaac.urdf"
OUT_URDF = ROOT / "urdf" / "scara_gripper.urdf"

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gripper_dims import (ADAPTER, BELLOWS_H_PER_D, BELLOWS_PROFILE, COMP, COMP_STROKE, CUP_PITCH, CUPS, FITTING,  # noqa: E402
                          HUB, LIP_Z, LIP_Z_A, MANI, PICO_RP2040, PICO_SHIELD, RHO, SHAFT_OD, STEP_H)

FROM_STEP = "--from-step" in sys.argv          # STEP 에서 읽은 메시·질량·컵 위치 (tools/gripper_cad.py import) 를 쓴다
STEP_JSON = ROOT / "work" / "gripper_from_step.json"
STYLE = ROOT / "gripper_style.json"
DEFAULT_STYLE = {   # 묶음별 색 (0~1) 과 질감. 이 파일을 고치고 import_gripper_robot.py 를 다시 돌리면 USD 색이 바뀐다
    "frame":      {"color": [0.78, 0.79, 0.80], "metallic": 0.7, "roughness": 0.35},
    "compliance": {"color": [0.45, 0.47, 0.50], "metallic": 0.8, "roughness": 0.30},
    "cups":       {"color": [0.12, 0.12, 0.13], "metallic": 0.0, "roughness": 0.80},
}
if not STYLE.exists():
    STYLE.write_text(json.dumps(DEFAULT_STYLE, indent=2, ensure_ascii=False), encoding="utf-8")
STYLE_D = json.loads(STYLE.read_text(encoding="utf-8"))


# ================================================================ 메시 도구 (닫힌 삼각형 덩어리)
def revolve(profile, n=48, phase=0.0):
    """(r, z) 점 목록(위에서 아래로, 처음과 끝은 r=0)을 z 축으로 돌린 닫힌 면. n=6 이면 육각"""
    a = phase + np.arange(n) * 2 * math.pi / n
    c, s = np.cos(a), np.sin(a)
    tris = []
    for (r0, z0), (r1, z1) in zip(profile[:-1], profile[1:]):
        for i in range(n):
            j = (i + 1) % n
            p00 = (r0 * c[i], r0 * s[i], z0); p01 = (r0 * c[j], r0 * s[j], z0)
            p10 = (r1 * c[i], r1 * s[i], z1); p11 = (r1 * c[j], r1 * s[j], z1)
            if r0 > 1e-9:
                tris.append((p00, p10, p01))   # 바깥을 향하게 (위->아래 순서의 점 목록 기준)
            if r1 > 1e-9:
                tris.append((p01, p10, p11))
    return np.array(tris, dtype=float)


def cyl(d, z0, z1, n=48):
    r = d / 2
    return revolve([(0, z1), (r, z1), (r, z0), (0, z0)], n)


def hexa(af, z0, z1):
    r = af / math.sqrt(3)
    return revolve([(0, z1), (r, z1), (r, z0), (0, z0)], 6, phase=math.pi / 6)


def tube(od, idd, z0, z1, n=48):
    """속이 빈 원통 (허브의 샤프트 구멍)"""
    ro, ri = od / 2, idd / 2
    return revolve([(ri, z1), (ro, z1), (ro, z0), (ri, z0), (ri, z1)], n)


def box(x0, x1, y0, y1, z0, z1):
    v = np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                  [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]], float)
    f = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
         (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    return v[np.array(f)]


def move(t, dx=0.0, dy=0.0, dz=0.0):
    return t + np.array([dx, dy, dz])


def rot_x(t, deg):
    a = math.radians(deg)
    R = np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])
    return t @ R.T


def bellows(d, top_z, lip_z):
    """1.5 주름 벨로우즈 컵 (지름 d, 위 top_z -> 입술 lip_z). 비율은 카탈로그 사진을 보고 잡은 근사"""
    h = top_z - lip_z
    R = d / 2
    return revolve([(R * r, top_z - h * t) for r, t in BELLOWS_PROFILE])


def volume_props(t):
    """닫힌 삼각형 덩어리의 부피, 중심, 원점 기준 2차 모멘트 (단위 mm)"""
    a, b, c = t[:, 0], t[:, 1], t[:, 2]
    v6 = np.einsum("ij,ij->i", a, np.cross(b, c))
    vol = v6.sum() / 6.0
    cen = (v6[:, None] * (a + b + c)).sum(0) / 24.0 / vol
    # 사면체(원점, a, b, c)의 2차 모멘트 적분: ∫xi xj dV = v6/120 * (Σ xi xj + Σ xi * Σ xj)
    S = np.zeros((3, 3))
    for k in range(len(t)):
        P = np.stack([a[k], b[k], c[k]])
        s = P.sum(0)
        S += v6[k] / 120.0 * (P.T @ P + np.outer(s, s))
    return vol, cen, S


def write_stl(path, tris_mm):
    t = tris_mm * 0.001
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-20)
    with open(path, "wb") as f:
        f.write(b"gripper".ljust(80, b" "))
        f.write(struct.pack("<I", len(t)))
        for nn, tri in zip(n, t):
            f.write(struct.pack("<12fH", *nn, *tri.reshape(-1), 0))


mesh_dir = ROOT / "meshes"
if FROM_STEP:
    # ---- STEP 에서: 메시는 gripper_cad.py 가 이미 meshes/gripper_*.stl 로 썼다
    J = json.loads(STEP_JSON.read_text(encoding="utf-8"))
    M = J["mass_kg"]
    C_m = np.array(J["com_m"])
    I_c = np.array(J["inertia_kgm2"])
    CUPS = {n: (c["x_mm"], c["diameter_mm"], CUPS.get(n, (0, 0, "?"))[2], c["top_z_mm"]) for n, c in J["cups"].items()}
    CUP_Y = {n: c["y_mm"] for n, c in J["cups"].items()}
    LIP_Z = {n: c["lip_z_mm"] for n, c in J["cups"].items()}
    LIP_Z_A = LIP_Z["a"]
    COLLISIONS = J["collisions"]
    print(f"STEP 에서 읽음: {J['step']}")
else:
    CUP_Y = {n: 0.0 for n in CUPS}
    # ================================================================ 부품
    parts = []   # (그룹, 재질, 삼각형)

    # 클램프 허브: 샤프트를 무는 부분(구멍) + 아래 막힌 판
    parts.append(("frame", "al", tube(HUB["od"], SHAFT_OD, 0.0, HUB["z1"])))
    parts.append(("frame", "al", cyl(HUB["od"], HUB["z0"], 0.0)))
    # 매니폴드 블록
    mx, my = MANI["x"] / 2, MANI["y"] / 2
    parts.append(("frame", "al", box(-mx, mx, -my, my, *MANI["z"])))

    # 스프링 버퍼
    parts.append(("compliance", "steel", hexa(COMP["flange_af"], *COMP["flange_z"])))
    parts.append(("compliance", "steel", cyl(COMP["body_d"], *COMP["body_z"])))
    parts.append(("compliance", "steel", cyl(COMP["rod_d"], *COMP["rod_z"])))
    # 엘보 피팅 (컵마다 하나, 매니폴드 +y 면)
    for name, (x, d, _) in CUPS.items():
        fz, fd = FITTING["z"], FITTING["d"]
        horiz = rot_x(cyl(fd, 0.0, FITTING["out"]), -90.0)           # z 축 원통 -> +y 방향
        parts.append(("compliance", "steel", move(horiz, x, my, fz)))
        parts.append(("compliance", "steel", cyl(fd, fz - fd / 2, fz + FITTING["up"]) + np.array([x, my + FITTING["out"] - fd / 2, 0])))

    # 컵 + 어댑터
    for name, (x, d, _) in CUPS.items():
        lip = LIP_Z[name]
        bel_h = BELLOWS_H_PER_D * d                       # 벨로우즈 높이 ≈ 지름 (근사)
        top = lip + bel_h
        a0, a1 = ADAPTER["z"]
        parts.append(("cups", "brass", move(hexa(ADAPTER["af"], a0, a1), x)))
        if top < a0 - 1e-6:
            parts.append(("cups", "brass", move(cyl(ADAPTER["stem_d"], top, a0), x)))
        else:                                             # 벨로우즈가 어댑터 아래면까지 올라오면 높이를 줄인다
            top = a0
        parts.append(("cups", "rubber", move(bellows(d, top, lip), x)))
        CUPS[name] = (x, d, CUPS[name][2], top)

    # ================================================================ 질량 (근사: 부품을 따로 적분해 합친다. 겹친 부피는 두 번 센다)
    M, C, S = 0.0, np.zeros(3), np.zeros((3, 3))
    for _, mat, t in parts:
        vol, cen, s2 = volume_props(t)
        assert vol > 0, "면 방향이 뒤집힌 부품이 있다"
        m = vol * 1e-9 * RHO[mat]
        M += m
        C += m * cen
        S += s2 * 1e-9 * RHO[mat]        # kg·mm²
    C /= M
    I_o = np.trace(S) * np.eye(3) - S                       # 원점 기준 관성 (kg·mm²)
    I_c = I_o - M * (np.dot(C, C) * np.eye(3) - np.outer(C, C))
    I_c *= 1e-6                                             # kg·m²
    C_m = C * 1e-3

    # ================================================================ 파일 쓰기
    for g in ("frame", "compliance", "cups"):
        write_stl(mesh_dir / f"gripper_{g}.stl", np.concatenate([t for gg, _, t in parts if gg == g]))

    COLLISIONS = [   # 충돌: 단순 도형만. 컵·피팅은 넣지 않는다 (흡착 판정은 Surface Gripper 가 한다)
        dict(type="cylinder", center=[0, 0, (HUB["z0"] + HUB["z1"]) / 2e3], radius=HUB["od"] / 2e3, length=(HUB["z1"] - HUB["z0"]) / 1e3),
        dict(type="cylinder", center=[0, 0, (COMP["rod_z"][0] + COMP["flange_z"][1]) / 2e3], radius=COMP["body_d"] / 2e3,
             length=(COMP["flange_z"][1] - COMP["rod_z"][0]) / 1e3),
        dict(type="box", center=[0, 0, sum(MANI["z"]) / 2e3], size=[MANI["x"] / 1e3, MANI["y"] / 1e3, (MANI["z"][1] - MANI["z"][0]) / 1e3]),
    ]

tcp_z = LIP_Z_A * 1e-3
cup_xyz = {n: (v[0] * 1e-3, CUP_Y[n] * 1e-3, LIP_Z[n] * 1e-3) for n, v in CUPS.items()}
mid_y = (PICO_RP2040["center"][1] + PICO_SHIELD["center"][1]) / 2      # 두 흡착면 중점 (보드 y)

params = {
    "note": "모든 질량·관성은 근사 (부품별 부피 x 밀도, 겹친 부피 중복). 컵·버퍼 치수는 Schmalz 계열 모양을 본뜬 근사이며 실제 품번 치수는 카탈로그로 확인할 것",
    "source": "STEP: " + J["step"] if FROM_STEP else "tools/gripper_dims.py",
    "frame": "shaft (원점 = 샤프트 아랫면 중심, +z 위). 그리퍼 x = 컵 B -> 컵 A 방향 = 보드 +y(USB 쪽)",
    "cup_pitch_mm": round(CUP_PITCH, 3),
    "step_height_mm": round(STEP_H, 3),
    "cups": {n: {"x_mm": round(v[0], 3), "y_mm": round(CUP_Y[n], 3), "diameter_mm": v[1], "surface": v[2], "lip_z_mm": LIP_Z[n],
                 "bellows_top_z_mm": round(v[3], 3)} for n, v in CUPS.items()},
    "tcp_in_shaft_m": [0.0, 0.0, tcp_z],
    "tool_length_mm": -LIP_Z_A,
    "compliance_stroke_mm": COMP_STROKE,
    "mass_kg": round(M, 4),
    "com_in_shaft_m": [round(v, 5) for v in C_m],
    "inertia_at_com_kgm2": {"ixx": I_c[0, 0], "iyy": I_c[1, 1], "izz": I_c[2, 2],
                            "ixy": I_c[0, 1], "ixz": I_c[0, 2], "iyz": I_c[1, 2]},
    # 비전이 준 보드 자세(보드 중심 x, y, yaw: 보드 +y 가 yaw 방향)에서 TCP 목표를 구할 때 쓴다.
    #   TCP 위치 = 보드 중심 + R(yaw) @ (0, mid_y)  (보드 좌표),  TCP 높이 = 보드 중심면 + RP2040 윗면 높이
    #   그리퍼 x 가 보드 +y 와 같은 방향 -> 그리퍼 yaw = 보드 yaw + 90 deg (보드 yaw 를 보드 +x 기준으로 잴 때)
    "board_to_tcp": {"tcp_xy_in_board_mm": [0.0, round(mid_y, 3)], "tcp_z_above_board_center_mm": PICO_RP2040["top"],
                     "gripper_x_equals": "board +y"},
}
(ROOT / "gripper_params.json").write_text(json.dumps(params, indent=2, ensure_ascii=False), encoding="utf-8")


# ---------------------------------------------------------------- URDF
def inertial(m, xyz, I):
    return (f'<inertial><origin xyz="{xyz[0]:.5f} {xyz[1]:.5f} {xyz[2]:.5f}" rpy="0 0 0"/><mass value="{m:.4f}"/>\n'
            f'      <inertia ixx="{I["ixx"]:.4e}" ixy="{I["ixy"]:.4e}" ixz="{I["ixz"]:.4e}" '
            f'iyy="{I["iyy"]:.4e}" iyz="{I["iyz"]:.4e}" izz="{I["izz"]:.4e}"/></inertial>')


TINY = '<inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="0.001"/>\n      <inertia ixx="1e-8" ixy="0" ixz="0" iyy="1e-8" iyz="0" izz="1e-8"/></inertial>'
md = str(mesh_dir)
I = params["inertia_at_com_kgm2"]


def collision_xml(c):
    x, y, z = c["center"]
    geo = (f'<cylinder radius="{c["radius"]:.4f}" length="{c["length"]:.4f}"/>' if c["type"] == "cylinder"
           else '<box size="{:.4f} {:.4f} {:.4f}"/>'.format(*c["size"]))
    return f'<collision><origin xyz="{x:.4f} {y:.4f} {z:.4f}" rpy="0 0 0"/>\n      <geometry>{geo}</geometry></collision>'


def rgba(g):
    r, gg, b = STYLE_D[g]["color"]
    return f"{r:.3f} {gg:.3f} {b:.3f} 1"


def frame_link(name, comment, parent, xyz):
    return f"""
  <!-- {comment} -->
  <joint name="{name}_fixed" type="fixed">
    <parent link="{parent}"/><child link="{name}"/>
    <origin xyz="{xyz[0]:.6f} {xyz[1]:.6f} {xyz[2]:.6f}" rpy="0 0 0"/>
  </joint>
  <link name="{name}">
    {TINY}
  </link>"""


gripper_xml = f"""
  <!-- ===== 흡착 그리퍼 (tools/make_gripper.py 가 만든다. 치수: tools/gripper_dims.py 또는 cad/gripper.step) ===== -->
  <!-- 툴 플랜지: 샤프트 아랫면 중심. 예전 tcp 링크 자리 -->
  <joint name="tool_flange_fixed" type="fixed">
    <parent link="shaft"/><child link="tool_flange"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>
  <link name="tool_flange">
    {TINY}
  </link>

  <!-- 그리퍼 몸체: 허브 + 스프링 버퍼 + 매니폴드 + 컵 2개. 질량·관성은 근사 (부피 x 밀도) -->
  <joint name="vacuum_gripper_fixed" type="fixed">
    <parent link="tool_flange"/><child link="vacuum_gripper"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>
  <link name="vacuum_gripper">
    <visual><origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="{md}/gripper_frame.stl"/></geometry>
      <material name="gripper_frame"><color rgba="{rgba('frame')}"/></material></visual>
    <visual><origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="{md}/gripper_compliance.stl"/></geometry>
      <material name="gripper_compliance"><color rgba="{rgba('compliance')}"/></material></visual>
    <visual><origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="{md}/gripper_cups.stl"/></geometry>
      <material name="gripper_cups"><color rgba="{rgba('cups')}"/></material></visual>
    <!-- 충돌: 단순 도형만. 컵·피팅은 충돌을 넣지 않는다 (흡착 판정은 Surface Gripper 가 한다) -->
    {"""
    """.join(collision_xml(c) for c in COLLISIONS)}
    {inertial(M, C_m, I)}
  </link>
""" + frame_link("suction_tip_a", f"컵 A 입술 (Ø{CUPS['a'][1]:g}, RP2040 윗면). Surface Gripper 부착점", "vacuum_gripper", cup_xyz["a"]) \
    + frame_link("suction_tip_b", f"컵 B 입술 (Ø{CUPS['b'][1]:g}, RF 실드 윗면, A 보다 {STEP_H:.2f} mm 위)", "vacuum_gripper", cup_xyz["b"]) \
    + frame_link("suction_tcp", "IK 목표: 두 컵 사이, 컵 A 입술 높이", "vacuum_gripper", (0.0, 0.0, tcp_z)) + "\n"

src = SRC_URDF.read_text(encoding="utf-8")
pat = re.compile(r"\n\s*<joint name=\"tcp_fixed\".*?<link name=\"tcp\"/>\s*\n", re.S)
assert pat.search(src), "scara_isaac.urdf 에서 tcp 부분을 못 찾았다"
out = pat.sub(gripper_xml, src)
out = out.replace('<robot name="gx4_scara">', '<robot name="gx4_scara_gripper">\n  <!-- scara_isaac.urdf + 흡착 그리퍼. tools/make_gripper.py 가 만든 파일 (직접 고치지 말 것) -->', 1)
OUT_URDF.write_text(out, encoding="utf-8")

print(f"컵 피치 {CUP_PITCH:.2f} mm, 높이 차 {STEP_H:.2f} mm, 툴 길이 {-LIP_Z_A:.1f} mm")
for n, v in CUPS.items():
    print(f"  컵 {n}: x {v[0]:+.3f} mm, Ø{v[1]:g}, {v[2]}, 입술 z {LIP_Z[n]:.2f}, 벨로우즈 위 z {v[3]:.2f}")
print(f"질량 {M * 1000:.1f} g (근사), 무게중심 {np.round(np.array(C_m) * 1000, 2)} mm, izz {I_c[2, 2]:.3e} kg·m²")
print("쓴 파일:", OUT_URDF, ROOT / "gripper_params.json", *(mesh_dir / f"gripper_{g}.stl" for g in ("frame", "compliance", "cups")))
