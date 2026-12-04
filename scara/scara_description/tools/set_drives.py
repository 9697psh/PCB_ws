"""로봇 USD(scara_isaac.usd) 루트 레이어에 관절 게인과 joint3 한도를 기록한다.
실행: ~/scara_description/tools/usdpy.sh ~/scara_description/tools/set_drives.py"""
import math
from pxr import Usd, UsdPhysics

USD = "/home/rokey/scara_description/urdf/scara_isaac/scara_isaac.usd"
DEG = 180.0 / math.pi

def rot_gains(I, f_hz=8.0, zeta=1.0):          # 회전 관절: USD 는 '도' 단위
    k = I * (2 * math.pi * f_hz) ** 2
    return k / DEG, 2 * zeta * math.sqrt(k * I) / DEG

def lin_gains(m, k):                            # 직선 관절: N/m, N·s/m (임계 감쇠)
    return k, 2 * math.sqrt(k * m)

GAINS = {
    "joint1": ("angular", *rot_gains(0.90)),    # link1+link2+shaft 를 J1 축 기준으로 본 관성
    "joint2": ("angular", *rot_gains(0.075)),   # link2+shaft 를 J2 축 기준으로 본 관성
    "joint3": ("linear", *lin_gains(0.349, 5000.0)),   # 샤프트 0.349 kg, 중력 처짐 약 0.7 mm
}
J3_LIMIT = (0.0, 0.150)                         # m, 아래로 내려가는 방향이 +

st = Usd.Stage.Open(USD)
st.SetEditTarget(st.GetRootLayer())
root = st.GetDefaultPrim().GetPath()
for n, (kind, k, c) in GAINS.items():
    p = st.GetPrimAtPath(root.AppendPath(f"joints/{n}"))
    d = UsdPhysics.DriveAPI.Apply(p, kind)
    d.CreateStiffnessAttr().Set(float(k))
    d.CreateDampingAttr().Set(float(c))
    d.CreateTargetPositionAttr().Set(0.0)
    print(f"{n}: stiffness {k:.4g}, damping {c:.4g}")
j3 = UsdPhysics.PrismaticJoint(st.GetPrimAtPath(root.AppendPath("joints/joint3")))
j3.CreateLowerLimitAttr().Set(J3_LIMIT[0])
j3.CreateUpperLimitAttr().Set(J3_LIMIT[1])
print(f"joint3 한도: {J3_LIMIT[0]} ~ {J3_LIMIT[1]} m")
st.GetRootLayer().Save()
print("저장:", USD)
