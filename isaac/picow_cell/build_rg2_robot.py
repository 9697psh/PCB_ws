"""[미니 SMT 셀] 로봇 B 에셋: M0609 + OnRobot RG2 + Pico 전용 핑거팁 (처음 한 번, 또는 그리퍼 형상 / 도구 길이를 바꿨을 때만 실행)

만드는 것 (assets/m0609_rg2/):
    m0609_rg2.usd                 M0609 (assets/m0609 참조) + link_6 아래에 그리퍼 모델과 죠 끝 프레임
    m0609_rg2.urdf                Lula IK 용 URDF (죠 끝 프레임 grip_tcp 추가)
    m0609_rg2_description.yaml    Lula IK 용 로봇 설명

    /m0609_rg2                    M0609 (참조). 관절 구동 값은 흡착 로봇과 같다
      link_6/rg2_gripper          그리퍼 모델 (assets/smt/rg2_pico_gripper: 원점 = 플랜지, +z = 도구 방향, 닫는 방향 = y. 파지 폭 21 mm 자세)
      link_6/grip_tcp             죠 끝 프레임 (플랜지에서 +z 로 도구 길이 247.5 mm). 축 방향은 link_6 과 같다: y = 닫는 방향

그리퍼는 **보이기만 한다** (충돌 없음, 핑거가 움직이지 않는다). 잡기는 smt_robot.GripperArm 이 조건을 보고 FixedJoint 로 처리한다
    (docs/smt_reference/robot_b_gripper_note.md 7 절: 두께 1 mm 기판 옆면을 마찰로 잡는 것은 PhysX 에서 불안정하다)

먼저: isaac_python build_smt_assets.py rg2     (그리퍼 STEP -> USD)
실행: cd ~/pcb_ws/isaac/picow_cell && isaac_python build_rg2_robot.py
다음: isaac_python build_scene_v4.py
"""

import math
import sys

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True})

from pxr import Gf, Usd, UsdGeom, UsdPhysics

import cell_config_v4 as cfg

ARM_JOINTS = cfg.ARM_JOINTS
DRIVE_STIFFNESS = [40000.0, 40000.0, 40000.0, 8000.0, 8000.0, 8000.0]   # N*m/rad (build_assets.py 의 흡착 로봇과 같은 값)
DRIVE_DAMPING = [1600.0, 1600.0, 1600.0, 160.0, 160.0, 160.0]           # N*m*s/rad
GRIPPER_USD = cfg.SMT_ASSET_DIR / "rg2_pico_gripper" / "rg2_pico_gripper.usd"
ROOT = "/m0609_rg2"


def log(msg):
    print(f"[build_rg2_robot] {msg}", flush=True)


def main():
    if not GRIPPER_USD.is_file():
        log(f"그리퍼 USD 가 없습니다: {GRIPPER_USD}  (isaac_python build_smt_assets.py rg2 를 먼저 실행)")
        return False
    out = cfg.ROBOT_B_USD
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.exists():
        out.unlink()
    stage = Usd.Stage.CreateNew(str(out))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    root = UsdGeom.Xform.Define(stage, ROOT)
    stage.SetDefaultPrim(root.GetPrim())
    root.GetPrim().GetReferences().AddReference("../m0609/m0609.usd")

    for name, k, d in zip(ARM_JOINTS, DRIVE_STIFFNESS, DRIVE_DAMPING):
        joint = stage.GetPrimAtPath(f"{ROOT}/joints/{name}")
        if not joint:
            log(f"관절이 없습니다: {name}")
            return False
        drive = UsdPhysics.DriveAPI.Apply(joint, "angular")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(k * math.pi / 180.0)           # USD 의 각도 단위는 deg
        drive.CreateDampingAttr(d * math.pi / 180.0)

    link6 = stage.GetPrimAtPath(f"{ROOT}/link_6")
    if not link6:
        log("link_6 이 없습니다")
        return False
    gripper = UsdGeom.Xform.Define(stage, f"{ROOT}/link_6/rg2_gripper")          # link_6 의 자식: 플랜지에 그대로 붙어 같이 움직인다
    gripper.GetPrim().GetReferences().AddReference("../smt/rg2_pico_gripper/" + GRIPPER_USD.name)
    tcp = UsdGeom.Xform.Define(stage, f"{ROOT}/link_6/grip_tcp")
    tcp.AddTranslateOp().Set(Gf.Vec3d(0, 0, cfg.GRIP_TOOL_LENGTH))
    stage.Save()

    # Lula IK 용 URDF: 흡착 로봇의 URDF 에서 끝 프레임만 바꾼다 (팔은 같은 M0609)
    urdf = cfg.ROBOT_URDF.read_text(encoding="utf-8")
    head = urdf[:urdf.index('<link name="suction_tcp"/>')].rstrip()
    head = head.replace('<robot name="m0609_suction"', '<robot name="m0609_rg2"')
    cfg.ROBOT_B_URDF.write_text(head + f"""
		<link name="grip_tcp"/>
		<joint name="link_6-grip_tcp" type="fixed">
			<origin rpy="0 0 0" xyz="0 0 {cfg.GRIP_TOOL_LENGTH:.5f}"/>
			<parent link="link_6"/>
			<child link="grip_tcp"/>
		</joint>

</robot>
""", encoding="utf-8")
    cfg.ROBOT_B_DESCRIPTION.write_text(
        "# Lula(IK) 용 로봇 설명: m0609_rg2.urdf 의 어떤 관절을 움직일지 (build_rg2_robot.py 가 만든다)\n\n"
        "api_version: 1.0\n\n"
        "cspace:\n" + "".join(f"    - {name}\n" for name in ARM_JOINTS) +
        "default_q: [0.0, 0.0, 1.5708, 0.0, 1.5708, 0.0]\n\n"
        "acceleration_limits: [10, 10, 10, 10, 10, 10]\n\n"
        "jerk_limits: [10000, 10000, 10000, 10000, 10000, 10000]\n\n"
        "cspace_to_urdf_rules: []\n\n"
        "collision_spheres: []\n", encoding="utf-8")

    check = Usd.Stage.Open(str(out))
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    flange = UsdGeom.Xformable(check.GetPrimAtPath(f"{ROOT}/link_6")).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    tip = UsdGeom.Xformable(check.GetPrimAtPath(f"{ROOT}/link_6/grip_tcp")).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    dist = (tip.ExtractTranslation() - flange.ExtractTranslation()).GetLength()
    box = cache.ComputeLocalBound(check.GetPrimAtPath(f"{ROOT}/link_6/rg2_gripper")).ComputeAlignedRange()   # link_6 좌표에서 본 그리퍼
    lo, hi = box.GetMin(), box.GetMax()
    log(f"로봇 B: {out}")
    log(f"  플랜지 -> 죠 끝 {dist * 1000:.2f} mm (설정 {cfg.GRIP_TOOL_LENGTH * 1000:.2f})")
    log(f"  그리퍼 모델 범위 (link_6 좌표, mm): x {lo[0] * 1000:.1f} ~ {hi[0] * 1000:.1f}, y {lo[1] * 1000:.1f} ~ {hi[1] * 1000:.1f}, z {lo[2] * 1000:.1f} ~ {hi[2] * 1000:.1f}")
    ok = abs(dist - cfg.GRIP_TOOL_LENGTH) < 1e-5 and not box.IsEmpty() and abs(hi[2] - cfg.GRIP_TOOL_LENGTH) < 0.003 and abs(lo[2]) < 0.003
    log(f"  확인 (도구 길이 = 모델의 끝, 모델의 시작 = 플랜지): {'PASS' if ok else 'FAIL'}")
    return ok


try:
    result = main()
except Exception:
    import traceback

    traceback.print_exc()
    result = False
simulation_app.close()
sys.exit(0 if result else 1)
