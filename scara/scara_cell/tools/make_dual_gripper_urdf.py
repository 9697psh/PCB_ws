"""4단계: 2모듈 그리퍼 URDF 만들기 (v4: 옆 열 동시 집기. 간격 31 mm 고정 + 좁은 헤드 + 모듈별 승강·회전)

- 로봇 부분(world ~ tool_flange)은 ~/scara_description/urdf/scara_gripper.urdf 에서 그대로 복사 (그 파일은 고치지 않는다)
- 브래킷(샤프트에 고정, 샤프트가 가운데) 양 끝에 모듈 A(-x), B(+x). 간격 = 벨트 위 두 열 간격 (31 mm, 패널 배치 추정값) 고정
- 헤드: 그리퍼 세션 헤드(윗부분 28 x 28 mm)는 31 mm 간격에 두 개가 안 들어가서, 폭 18 mm 의 좁은 헤드를 단순 도형으로 새로 그렸다.
  컵 위치·지름·입술 높이(컵 A Ø6 / B Ø8, 13.85 mm 간격)는 그대로라 보드-TCP 관계와 흡착 판정이 같다. 헤드 몸체 치수는 가정 설계
- 헤드 방향: 회전 0 일 때 컵 줄(헤드 x)이 브래킷과 직각 = 벨트 진행 방향 (보드 긴 쪽이 진행 방향으로 온다)
- 모듈마다 승강축(lift_a, lift_b: 0 = 내림(작업 높이), +15 mm = 올림)과 회전축(mod_a_rot, mod_b_rot)
  집기는 차례로: A 가 집으면 A 를 올리고 B 가 다음 보드를 집는다 (든 보드가 벨트·다른 보드에 닿지 않게)
- 헤드는 지금 그리퍼(컵 A Ø6 + 컵 B Ø8)를 그대로 쓴다
이력: v1 = A 고정 + B 간격 가변 (샤프트가 한쪽으로 치우침), v2 = 대칭 간격 가변, v3 = 간격 75 mm 고정 + 승강,
      v4 = 옆 열 31 mm + 좁은 헤드 (사용자 결정 2026-12-03)
실행: python3 tools/make_dual_gripper_urdf.py  ->  robot/scara_dual_gripper.urdf, robot/dual_gripper_params.json"""
import json, os, re
from pathlib import Path

DESC = Path(os.environ.get("SCARA_DESC_DIR", Path(__file__).resolve().parents[2] / "scara_description"))
SRC = DESC / "urdf" / "scara_gripper.urdf"
OUT = Path(__file__).resolve().parents[1] / "robot"
MESH = str(DESC / "meshes")

# ---- 설계값 (m, kg). 구동부 치수·질량은 가정값: 실제 부품을 고르면 바꾼다 ----
P = dict(
    robot_raise=0.030,                                                   # 로봇 받침 높이 (도구가 길어서 J3 = 0 에서도 트레이 위로 30 mm 를 들려면 필요)
    pitch=0.031,                                                         # 모듈 간격 (고정) = 벨트 위 두 열 간격. 모듈 A x = -pitch/2, B x = +pitch/2
    bracket=dict(w=0.032, t=0.012, overhang=0.014, mass=0.06),           # 샤프트 아랫면에 붙는 판 (x 길이 = 간격 + 2 x overhang)
    guide=dict(lx=0.018, ly=0.028, t=0.008, mass=0.03),                  # 승강 안내 블록 (브래킷에 고정). 브래킷 방향 폭 18 mm
    lift=dict(lower=0.0, upper=0.015, effort=40.0, velocity=0.2, mass=0.02),   # 승강축: 0 = 내림(작업), 0.015 = 올림
    rotor=dict(r=0.009, h=0.016, mass=0.05),                             # 모듈 회전 구동부 (지름 18 mm 소형 전동 회전축 가정)
    rot=dict(lower=-3.1416, upper=3.1416, effort=1.0, velocity=12.0),
    head_hub_top=0.014,                                                  # 헤드 메시 원점 위로 허브가 튀어나온 높이
    head_mass=0.040, head_com=(0.0, 0.0, -0.015),                        # 좁은 헤드 (근사)
    head_inertia=(6.0e-06, 4.0e-06, 2.5e-06),
    head_yaw=1.5707963,                                                  # 회전 0 일 때 헤드 x(컵 B -> 컵 A) = 브래킷 +y
    # 좁은 헤드 도형 (헤드 원점 = 허브 위쪽 장착면 아래 14 mm. 그리퍼 세션 헤드와 같은 높이 기준): (z 중심, x 길이, y 폭, 높이)
    narrow=[(0.0040, 0.024, 0.018, 0.020), (-0.0090, 0.014, 0.014, 0.006), (-0.0180, 0.010, 0.010, 0.012), (-0.0270, 0.006, 0.006, 0.006), (-0.0340, 0.024, 0.010, 0.008)],
    cups=dict(a=(0.006925, 0.0, -0.048000), b=(-0.006925, 0.0, -0.047250)), tcp=(0.0, 0.0, -0.048),
    cup_d_mm=dict(a=5.0, b=7.995),                                       # 컵 지름. 컵 A Ø6 -> Ø5 (사용자 결정 2026-12-04: RP2040 7 mm 안 여유 ±0.5 -> ±1.0 mm)
)
br, gd, ro, lf = P["bracket"], P["guide"], P["rotor"], P["lift"]
HALF = P["pitch"] / 2
Z_LIFT = -br["t"] - gd["t"]                     # 승강 관절 원점 (내렸을 때 회전부 윗면) = 안내 블록 아랫면
HEAD_DZ = -(ro["h"] + P["head_hub_top"])        # 회전 관절 원점 -> 헤드 메시 원점


def box_I(m, x, y, z):
    return (m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12)


def cyl_I(m, r, h):
    return (m * (3 * r * r + h * h) / 12, m * (3 * r * r + h * h) / 12, m * r * r / 2)


def inertial(m, xyz, I):
    return (f'    <inertial><origin xyz="{xyz[0]:.5f} {xyz[1]:.5f} {xyz[2]:.5f}" rpy="0 0 0"/><mass value="{m}"/>\n'
            f'      <inertia ixx="{I[0]:.4e}" ixy="0" ixz="0" iyy="{I[1]:.4e}" iyz="0" izz="{I[2]:.4e}"/></inertial>')


def tiny(name):
    return (f'  <link name="{name}">\n    <inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="0.001"/>\n'
            f'      <inertia ixx="1e-8" ixy="0" ixz="0" iyy="1e-8" iyz="0" izz="1e-8"/></inertial>\n  </link>')


def fixed(name, parent, child, xyz, yaw=0.0):
    return (f'  <joint name="{name}" type="fixed">\n    <parent link="{parent}"/><child link="{child}"/>\n'
            f'    <origin xyz="{xyz[0]:.6f} {xyz[1]:.6f} {xyz[2]:.6f}" rpy="0 0 {yaw}"/>\n  </joint>')


def boxv(xyz, size, mat, rgba, collide=True):
    s = [f'    <visual><origin xyz="{xyz[0]:.4f} {xyz[1]:.4f} {xyz[2]:.4f}" rpy="0 0 0"/>\n      <geometry><box size="{size[0]:.4f} {size[1]:.4f} {size[2]:.4f}"/></geometry>\n'
         f'      <material name="{mat}"><color rgba="{rgba}"/></material></visual>']
    if collide:
        s.append(f'    <collision><origin xyz="{xyz[0]:.4f} {xyz[1]:.4f} {xyz[2]:.4f}" rpy="0 0 0"/>\n      <geometry><box size="{size[0]:.4f} {size[1]:.4f} {size[2]:.4f}"/></geometry></collision>')
    return s


def module(m, sign, color):
    """승강 관절 + 승강 링크 + 회전 관절 + 헤드(지금 그리퍼 메시 3개) + 컵 입술 2개 + TCP"""
    hx, hy, hz = P["head_inertia"]
    I_rot = cyl_I(ro["mass"], ro["r"], ro["h"])
    s = [f'  <!-- 모듈 {m.upper()} (브래킷 {"-" if sign < 0 else "+"}x 끝): 승강 -> 회전 -> 헤드 -->',
         f'  <joint name="lift_{m}" type="prismatic">\n    <parent link="dual_bracket"/><child link="mod_{m}_lift"/>\n'
         f'    <origin xyz="{sign * HALF:.4f} 0 {Z_LIFT:.4f}" rpy="0 0 0"/>\n    <axis xyz="0 0 1"/>\n'
         f'    <limit lower="{lf["lower"]}" upper="{lf["upper"]}" effort="{lf["effort"]}" velocity="{lf["velocity"]}"/>\n  </joint>',
         f'  <link name="mod_{m}_lift">', inertial(lf["mass"], (0, 0, 0), (2e-6, 2e-6, 2e-6)), '  </link>',
         f'  <joint name="mod_{m}_rot" type="revolute">\n    <parent link="mod_{m}_lift"/><child link="mod_{m}_head"/>\n'
         f'    <origin xyz="0 0 0" rpy="0 0 0"/>\n    <axis xyz="0 0 1"/>\n'
         f'    <limit lower="{P["rot"]["lower"]}" upper="{P["rot"]["upper"]}" effort="{P["rot"]["effort"]}" velocity="{P["rot"]["velocity"]}"/>\n  </joint>',
         f'  <link name="mod_{m}_head">',
         f'    <visual><origin xyz="0 0 {-ro["h"] / 2:.4f}" rpy="0 0 0"/>\n      <geometry><cylinder radius="{ro["r"]}" length="{ro["h"]}"/></geometry>\n'
         f'      <material name="rotor_{m}"><color rgba="{color}"/></material></visual>']
    for k, (z, sx, sy, sz) in enumerate(P["narrow"]):
        s.append(f'    <visual><origin xyz="0 0 {HEAD_DZ + z:.4f}" rpy="0 0 {P["head_yaw"]}"/>\n      <geometry><box size="{sx} {sy} {sz}"/></geometry>\n'
                 f'      <material name="head_{m}_{k}"><color rgba="{"0.780 0.790 0.800 1" if k in (0, 4) else "0.450 0.470 0.500 1"}"/></material></visual>')
    for c, (x, y, z) in P["cups"].items():                     # 컵 (주름관): 매니폴드 아래 ~ 입술
        r = P["cup_d_mm"][c] / 2000
        top = HEAD_DZ - 0.038
        ln = top - (HEAD_DZ + z)
        cx, cy = -y, x                                           # 헤드 yaw 90 deg 적용
        s.append(f'    <visual><origin xyz="{cx:.6f} {cy:.6f} {top - ln / 2:.5f}" rpy="0 0 0"/>\n      <geometry><cylinder radius="{r}" length="{ln:.5f}"/></geometry>\n'
                 f'      <material name="cup_{m}{c}"><color rgba="0.120 0.120 0.130 1"/></material></visual>')
    s.append(f'    <collision><origin xyz="0 0 {-ro["h"] / 2:.4f}" rpy="0 0 0"/>\n      <geometry><cylinder radius="{ro["r"]}" length="{ro["h"]}"/></geometry></collision>')
    for (z, sx, sy, sz) in P["narrow"]:
        s.append(f'    <collision><origin xyz="0 0 {HEAD_DZ + z:.4f}" rpy="0 0 {P["head_yaw"]}"/>\n      <geometry><box size="{sx} {sy} {sz}"/></geometry></collision>')
    m_tot = P["head_mass"] + ro["mass"]
    zh = HEAD_DZ + P["head_com"][2]
    cz = (P["head_mass"] * zh + ro["mass"] * (-ro["h"] / 2)) / m_tot
    s.append(inertial(round(m_tot, 4), (0, 0, cz), (hx + I_rot[0] + ro["mass"] * (cz + ro["h"] / 2) ** 2 + P["head_mass"] * (zh - cz) ** 2,
                                                   hy + I_rot[1] + ro["mass"] * (cz + ro["h"] / 2) ** 2 + P["head_mass"] * (zh - cz) ** 2,
                                                   hz + I_rot[2])))
    s.append('  </link>')
    for c, (x, y, z) in P["cups"].items():
        s += [fixed(f"mod_{m}_tip_{c}_fixed", f"mod_{m}_head", f"mod_{m}_tip_{c}", (-y, x, HEAD_DZ + z), P["head_yaw"]), tiny(f"mod_{m}_tip_{c}")]
    s += [fixed(f"mod_{m}_tcp_fixed", f"mod_{m}_head", f"mod_{m}_tcp", (-P["tcp"][1], P["tcp"][0], HEAD_DZ + P["tcp"][2]), P["head_yaw"]), tiny(f"mod_{m}_tcp")]
    return s


src = SRC.read_text(encoding="utf-8")
cut = src.index('  <!-- 그리퍼 몸체')
src = re.sub(r'filename="[^"]*/meshes/', f'filename="{MESH}/', src)   # 메시 경로는 이 PC 의 scara_description 기준으로
robot = src[:cut].replace('<robot name="gx4_scara_gripper">', '<robot name="gx4_scara_dual_gripper">')
robot, nsub = re.subn(r'(<joint name="world_fixed" type="fixed">\s*<parent link="world"/><child link="base_link"/>\s*<origin xyz=")0 0 0(")',
                      lambda mt: mt.group(1) + f'0 0 {P["robot_raise"]}' + mt.group(2), robot)
assert nsub == 1, "world_fixed 관절을 못 찾았다"

robot = re.sub(r"  <!-- scara_isaac.urdf \+ 흡착 그리퍼.*?-->",
               "  <!-- 4단계 2모듈 그리퍼 (v4: 옆 열 31 mm 동시 집기, 좁은 헤드, 승강 + 회전). ~/scara_cell/tools/make_dual_gripper_urdf.py 가 만든 파일: 고칠 때는 스크립트를 고쳐서 다시 만든다.\n"
               "       로봇 부분은 ~/scara_description/urdf/scara_gripper.urdf 에서 복사 -->", robot, flags=re.S)
bx = P["pitch"] + 2 * br["overhang"]
L = [robot.rstrip(), "",
     "  <!-- ===== 2모듈 그리퍼 (v4) =====",
     f"       브래킷 x 축 = 모듈 방향, 샤프트가 가운데. 모듈 A x = -{HALF}, B x = +{HALF} (간격 {P['pitch'] * 1000:.0f} mm 고정).",
     "       lift_a / lift_b: 0 = 내림(작업 높이), 0.015 = 올림. mod_a_rot / mod_b_rot: 회전 0 일 때 컵 줄(컵 B -> 컵 A) = 브래킷 +y (TCP 프레임 x 가 컵 B -> A).",
     "       구동부 치수·질량은 가정값 -->",
     fixed("dual_bracket_fixed", "tool_flange", "dual_bracket", (0, 0, 0)),
     '  <link name="dual_bracket">']
L += boxv((0, 0, -br["t"] / 2), (bx, br["w"], br["t"]), "bracket", "0.30 0.33 0.36 1")
for sign in (-1, 1):
    L += boxv((sign * HALF, 0, -br["t"] - gd["t"] / 2), (gd["lx"], gd["ly"], gd["t"]), f"guide_{'a' if sign < 0 else 'b'}", "0.85 0.55 0.15 1")
m_br = br["mass"] + 2 * gd["mass"]
I_br = box_I(br["mass"], bx, br["w"], br["t"])
I_g = box_I(gd["mass"], gd["lx"], gd["ly"], gd["t"])
L += [inertial(m_br, (0, 0, -br["t"] / 2), (I_br[0] + 2 * I_g[0], I_br[1] + 2 * (I_g[1] + gd["mass"] * HALF ** 2), I_br[2] + 2 * (I_g[2] + gd["mass"] * HALF ** 2))),
      '  </link>', ""]
L += module("a", -1, "0.20 0.45 0.65 1") + [""] + module("b", +1, "0.65 0.30 0.20 1")
L += ["</robot>", ""]
OUT.mkdir(exist_ok=True)
(OUT / "scara_dual_gripper.urdf").write_text("\n".join(L), encoding="utf-8")

tcp_z = Z_LIFT + HEAD_DZ + P["tcp"][2]
m_mod = P["head_mass"] + ro["mass"] + lf["mass"]
params = dict(note="4단계 2모듈 그리퍼 v4 (옆 열 31 mm, 좁은 헤드, 승강 + 회전). 헤드 몸체와 구동부 치수·질량은 가정값", frame="shaft (원점 = 샤프트 아랫면 중심, +z 위)",
              pitch_m=P["pitch"], module_xy_m=dict(a=[-HALF, 0.0], b=[HALF, 0.0]), lift_m=[lf["lower"], lf["upper"]],
              tcp_z_m=round(tcp_z, 4), tool_length_mm=round(-tcp_z * 1000, 1), robot_raise_m=P["robot_raise"],
              mass_tool_kg=round(m_br + 2 * m_mod, 4), mass_module_kg=round(m_mod, 4),
              joints=["lift_a", "lift_b", "mod_a_rot", "mod_b_rot"], head_yaw_rad=P["head_yaw"], head_width_mm=18.0, design=P)
(OUT / "dual_gripper_params.json").write_text(json.dumps(params, ensure_ascii=False, indent=1), encoding="utf-8")
print(json.dumps({k: params[k] for k in ("pitch_m", "tcp_z_m", "tool_length_mm", "mass_tool_kg")}))
