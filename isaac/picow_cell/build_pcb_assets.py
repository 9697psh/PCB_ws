"""[Pico W 셀] 정상 / 불량 PCB 의 STEP 파일 -> 씬용 USD (처음 한 번, 또는 STEP 을 바꿨을 때만 실행)

입력: assets/PicoW_asset/
          PicoW_normal.step                       정상
          PicoW_Break/PicoW_Break1~5, BreakMinor1~5.step         파손
          PicoW_missing/PicoW_missing1~6.step     부품 누락
          PicoW_AssebleError/PicoW_AssembleError1~3, AssembleErrorMinor1~7.step, incline/*.step   조립 불량 (하위 폴더 포함)
출력: assets/pcb/<종류>/<STEP 이름>_raw.usd     변환기 출력 그대로 (mm)
      assets/pcb/<종류>/<STEP 이름>.usd         씬에서 쓰는 파일 (m, 강체, 상자 충돌, 원점 = PCB 판 한가운데)
      <종류> = normal / break / missing / assemble_error  (cell_config.PCB_KINDS)

실행 (새 터미널, ros_set 하지 말 것):
    cd ~/pcb_ws/isaac/picow_cell
    isaac_python build_pcb_assets.py              # 전부 (35 개. 몇 분 걸린다)
    isaac_python build_pcb_assets.py break        # 한 종류만
    isaac_python build_pcb_assets.py --new        # 새로 넣은 STEP 만 (이미 변환한 것은 건너뛴다)

다음 단계: isaac_python run_normal.py / run_break.py / run_missing.py / run_assemble_error.py
"""

import asyncio
import sys

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저). 파일만 만들므로 화면 없이
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True})

from isaacsim.core.utils.extensions import enable_extension

enable_extension("omni.kit.converter.hoops_core")      # STEP 을 읽는 CAD 변환기
simulation_app.update()

from omni.kit.converter.hoops_core import HoopsOptions, get_instance
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics, UsdShade

import cell_config as cfg

BOARD_MASS = 0.01                        # kg. 실제는 약 4 g 인데 너무 가벼우면 튀어서 10 g (build_assets.py 와 같은 값)


def log(msg):
    print(f"[build_pcb_assets] {msg}", flush=True)


def model_range_mm(stage):
    """USD 안 모델 전체의 범위 (mm)"""
    mpu = UsdGeom.GetStageMetersPerUnit(stage)
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    r = cache.ComputeWorldBound(stage.GetPseudoRoot()).ComputeAlignedRange()
    return [round(v * mpu * 1000, 2) for v in r.GetMin()], [round(v * mpu * 1000, 2) for v in r.GetMax()]


# ============================================================
# 2. STEP 하나 -> USD 두 개 (변환기 출력 + 씬용)
# ============================================================
def convert(kind, step_file):
    usd = cfg.pcb_usd_file(kind, step_file)
    raw_usd = usd.with_name(usd.stem + "_raw.usd")
    usd.parent.mkdir(parents=True, exist_ok=True)

    # (가) CAD 변환기 (GUI 의 File > Import 와 같은 변환, 기본 옵션)
    options = {k: (str(v).lower() if isinstance(v, bool) else str(v)) for k, v in HoopsOptions().toArgs().items()}

    async def run_converter():
        _, status = await get_instance().create_converter_task(str(step_file), str(raw_usd), options)
        return status

    status = asyncio.get_event_loop().run_until_complete(run_converter())
    if status.error_code != 0:
        log(f"변환 실패 {step_file.name}: {status.error_code} {status.error_msg}")
        return False

    raw = Usd.Stage.Open(str(raw_usd))
    mpu = UsdGeom.GetStageMetersPerUnit(raw)                     # 변환기는 mm 로 내보낸다 (0.001)
    lo, hi = model_range_mm(raw)
    if kind == "normal":
        # 정상 보드는 x 0 ~ 21, y 0 ~ 52.35 (USB 가 1.35 튀어나옴), z -0.96 ~ 2.75 mm 여야 한다
        expected_lo, expected_hi = (0.0, 0.0, -0.96), (21.0, 52.35, 2.75)
        off = max(abs(a - b) for a, b in zip(lo + hi, expected_lo + expected_hi))
        if off > 0.5:
            log(f"주의: 변환 결과의 좌표가 예상과 다릅니다 (범위 {lo} ~ {hi} mm). "
                f"보드가 누워 있지 않거나 원점이 어긋나면 cell_config.PCB_STEP_ORIGIN_MM 을 확인하세요")

    # (나) 씬용 USD: m 단위, 원점 = PCB 판 한가운데, 강체 + 상자 충돌 (assets/picow/picow.usd 와 같은 구조)
    if usd.exists():
        usd.unlink()
    stage = Usd.Stage.CreateNew(str(usd))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    root = UsdGeom.Xform.Define(stage, "/picow")
    stage.SetDefaultPrim(root.GetPrim())
    Usd.ModelAPI(root.GetPrim()).SetKind("component")

    # 보이는 모델: PCB 판 한가운데(STEP 좌표의 고정된 점)를 원점으로 옮기고 m 로 줄인다
    #   보드마다 범위를 재서 맞추면 안 된다: 불량 보드는 부품이 빠지거나 조각이 옆에 떨어져 있어서 범위가 다르다
    visual = UsdGeom.Xform.Define(stage, "/picow/visual")
    origin = Gf.Vec3d(*cfg.PCB_STEP_ORIGIN_MM) * 0.001
    visual.AddTranslateOp().Set(-origin)
    visual.AddScaleOp().Set(Gf.Vec3f(mpu, mpu, mpu))
    model = UsdGeom.Xform.Define(stage, "/picow/visual/model")
    model.GetPrim().GetReferences().AddReference("./" + raw_usd.name)

    # 충돌: PCB 판 크기의 상자 하나 (보이지 않음). 부품 모양까지 충돌로 넣으면 얇은 판이 벨트 위에서 튄다
    UsdGeom.Scope.Define(stage, "/picow/collision")
    box = UsdGeom.Cube.Define(stage, "/picow/collision/board")
    box.CreateSizeAttr(1.0)
    box.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0))
    box.AddScaleOp().Set(Gf.Vec3f(*cfg.BOARD_SIZE))
    box.CreatePurposeAttr(UsdGeom.Tokens.guide)                  # 화면 / 카메라에 안 보임 (충돌은 그대로)
    UsdPhysics.CollisionAPI.Apply(box.GetPrim())
    col = PhysxSchema.PhysxCollisionAPI.Apply(box.GetPrim())
    col.CreateContactOffsetAttr(0.001)                           # 얇은 물체라 접촉 감지 거리를 작게
    col.CreateRestOffsetAttr(0.0)
    friction = UsdShade.Material.Define(stage, "/picow/Looks/board_friction")
    api = UsdPhysics.MaterialAPI.Apply(friction.GetPrim())
    api.CreateStaticFrictionAttr(1.0)
    api.CreateDynamicFrictionAttr(1.0)
    api.CreateRestitutionAttr(0.0)
    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath("/picow/collision")).Bind(friction, materialPurpose="physics")

    # 강체. 잠들지 않게 한다 (벨트가 섰다가 다시 갈 때 잠든 보드는 안 따라간다)
    UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(BOARD_MASS)
    PhysxSchema.PhysxRigidBodyAPI.Apply(root.GetPrim()).CreateSleepThresholdAttr(0.0)
    stage.Save()
    log(f"완료 {kind}/{usd.name}  (STEP 범위 {lo} ~ {hi} mm)")
    return True


# ============================================================
# 3. 고른 종류(인자가 없으면 전부)를 차례로 변환
# ============================================================
NEW_ONLY = "--new" in sys.argv[1:]
kinds = [a for a in sys.argv[1:] if not a.startswith("-")] or list(cfg.PCB_KINDS)
unknown = [k for k in kinds if k not in cfg.PCB_KINDS]
if unknown:
    log(f"모르는 종류 {unknown}. 쓸 수 있는 종류: {list(cfg.PCB_KINDS)}")
    simulation_app.close()
    sys.exit(1)

results, all_ok = {}, True
for kind in kinds:
    files = cfg.pcb_step_files(kind)
    if not files:
        log(f"STEP 파일이 없습니다: {cfg.PCB_STEP_DIR / cfg.PCB_KINDS[kind]}")
        results[kind], all_ok = "STEP 없음", False
        continue
    done = 0
    for step_file in files:
        usd_file = cfg.pcb_usd_file(kind, step_file)
        if NEW_ONLY and usd_file.is_file() and usd_file.stat().st_mtime >= step_file.stat().st_mtime:
            done += 1                                            # --new: 이미 변환한 것은 건너뛴다 (STEP 이 더 새것이면 다시 한다)
            continue
        try:
            done += bool(convert(kind, step_file))
        except Exception:                                        # 하나가 실패해도 나머지는 계속한다
            import traceback

            traceback.print_exc()
    results[kind] = f"{done}/{len(files)}"
    all_ok = all_ok and done == len(files)
log(f"결과: {results}")
simulation_app.close()
sys.exit(0 if all_ok else 1)
