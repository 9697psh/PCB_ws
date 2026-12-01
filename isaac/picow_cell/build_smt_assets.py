"""[미니 SMT 셀] SMT 에셋의 STEP -> 씬용 USD (처음 한 번, 또는 STEP / 치수를 바꿨을 때만 실행)

입력: assets/SMT_asset/<이름>.step            cad/make_smt_steps.py 가 만든 STEP (사람이 고친 형상 edited/ 이 이미 반영돼 있다)
      assets/SMT_asset/gripper/rg2_pico_gripper.step   로봇 B 그리퍼 (RG2 + 전용 핑거팁)
출력: assets/smt/<이름>/<이름>_raw.usd        변환기 출력 그대로 (mm, 부품 이름과 색 유지)
      assets/smt/<이름>/<이름>.usd            씬에서 쓰는 파일 (m, 원점 = STEP 과 같음, 상자 충돌)
      assets/smt/build_report.json            에셋마다 크기(mm), 부품 이름, 충돌 상자 수

씬용 USD 의 구조 (강체 / 관절은 넣지 않는다. build_smt_scene.py 가 놓으면서 정한다):
    /<이름>                 Xform (defaultPrim)
      visual/model          보이는 모델 (변환기 출력을 m 로 줄여 참조)
      collision/<상자>      몸통 충돌 상자 (보이지 않음)
      belt_L, belt_R        (레일) 벨트 충돌. 따로 떼어 표면 속도를 주는 강체로 쓴다
      collision_solid       (패널) 이송 중: 판 한 장
      collision_frame       (패널) 유닛을 떼어 낸 뒤: 프레임 띠. 처음에는 꺼져 있다
충돌 상자 치수: smt_collision.py (cad/smt_dims.py 에서 계산)

실행 (새 터미널, ros_set 하지 말 것. Isaac Sim 이 켜져 있으면 끄고):
    cd ~/pcb_ws/isaac/picow_cell
    isaac_python build_smt_assets.py              # 전부 (26 개)
    isaac_python build_smt_assets.py tray rail    # 이름에 이 글자가 든 것만
    isaac_python build_smt_assets.py --new        # 새로 바뀐 STEP 만
    isaac_python build_smt_assets.py --collision  # STEP 은 다시 변환하지 않고 충돌 상자만 다시 넣는다 (치수만 바꿨을 때)
"""

import asyncio
import json
import sys

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True})

from isaacsim.core.utils.extensions import enable_extension

enable_extension("omni.kit.converter.hoops_core")      # STEP 을 읽는 CAD 변환기
simulation_app.update()

from omni.kit.converter.hoops_core import HoopsOptions, get_instance
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics, UsdShade

import cell_config as cfg
import smt_collision as col

STEP_DIR = cfg.CELL_DIR / "assets" / "SMT_asset"
OUT_DIR = cfg.CELL_DIR / "assets" / "smt"
EXTRA = {"rg2_pico_gripper": STEP_DIR / "gripper" / "rg2_pico_gripper.step"}      # 충돌 없이 변환만 (로봇 B 에셋은 따로 조립한다)
MM = 0.001


def log(msg):
    print(f"[build_smt_assets] {msg}", flush=True)


def usd_path(name):
    return OUT_DIR / name / f"{name}.usd"


def convert_step(step_file, raw_usd):
    """CAD 변환기 (GUI 의 File > Import 와 같은 변환, 기본 옵션). 성공하면 True"""
    options = {k: (str(v).lower() if isinstance(v, bool) else str(v)) for k, v in HoopsOptions().toArgs().items()}

    async def run_converter():
        _, status = await get_instance().create_converter_task(str(step_file), str(raw_usd), options)
        return status

    status = asyncio.get_event_loop().run_until_complete(run_converter())
    if status.error_code != 0:
        log(f"변환 실패 {step_file.name}: {status.error_code} {status.error_msg}")
        return False
    return True


def inspect_raw(raw_usd):
    """변환기 출력의 단위, 범위(mm), 부품 이름"""
    raw = Usd.Stage.Open(str(raw_usd))
    mpu = UsdGeom.GetStageMetersPerUnit(raw)
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    r = cache.ComputeWorldBound(raw.GetPseudoRoot()).ComputeAlignedRange()
    lo = [round(v * mpu * 1000, 2) for v in r.GetMin()]
    hi = [round(v * mpu * 1000, 2) for v in r.GetMax()]
    names = sorted({p.GetName() for p in raw.Traverse() if p.IsA(UsdGeom.Xform)})
    up = UsdGeom.GetStageUpAxis(raw)
    return mpu, lo, hi, names, up


def add_box(stage, path, extent_mm, friction=None):
    x0, x1, y0, y1, z0, z1 = extent_mm
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.AddTranslateOp().Set(Gf.Vec3d((x0 + x1) / 2 * MM, (y0 + y1) / 2 * MM, (z0 + z1) / 2 * MM))
    cube.AddScaleOp().Set(Gf.Vec3f((x1 - x0) * MM, (y1 - y0) * MM, (z1 - z0) * MM))
    cube.CreatePurposeAttr(UsdGeom.Tokens.guide)                 # 화면 / 카메라에 안 보인다 (충돌은 그대로)
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    api = PhysxSchema.PhysxCollisionAPI.Apply(cube.GetPrim())
    api.CreateContactOffsetAttr(0.001)                           # 얇은 물체가 닿는 곳이라 접촉 감지 거리를 작게
    api.CreateRestOffsetAttr(0.0)
    if friction is not None:
        UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(friction, materialPurpose="physics")
    return cube


def build_scene_usd(name, raw_usd, mpu):
    """씬용 USD: m 단위, 원점 = STEP 과 같음, 상자 충돌"""
    usd = usd_path(name)
    if usd.exists():
        usd.unlink()
    stage = Usd.Stage.CreateNew(str(usd))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    root = UsdGeom.Xform.Define(stage, f"/{name}")
    stage.SetDefaultPrim(root.GetPrim())
    Usd.ModelAPI(root.GetPrim()).SetKind("component")
    visual = UsdGeom.Xform.Define(stage, f"/{name}/visual")
    visual.AddScaleOp().Set(Gf.Vec3f(mpu, mpu, mpu))             # 변환기 출력(mm) -> m
    model = UsdGeom.Xform.Define(stage, f"/{name}/visual/model")
    model.GetPrim().GetReferences().AddReference("./" + raw_usd.name)

    friction = UsdShade.Material.Define(stage, f"/{name}/Looks/contact")
    mat = UsdPhysics.MaterialAPI.Apply(friction.GetPrim())
    mat.CreateStaticFrictionAttr(1.0)
    mat.CreateDynamicFrictionAttr(1.0)
    mat.CreateRestitutionAttr(0.0)

    boxes = col.boxes(name)
    parents = {"body": "collision", "belt_L": "belt_L", "belt_R": "belt_R", "solid": "collision_solid", "frame": "collision_frame"}
    made = set()
    for box_name, group, extent in boxes:
        parent = f"/{name}/{parents[group]}"
        if parent not in made:
            (UsdGeom.Xform if group.startswith("belt") else UsdGeom.Scope).Define(stage, parent)
            made.add(parent)
        cube = add_box(stage, f"{parent}/{box_name}", extent, friction)
        if group == "frame":                                     # 유닛을 떼어 낼 때 켠다 (그때 solid 는 끈다)
            UsdPhysics.CollisionAPI(cube.GetPrim()).CreateCollisionEnabledAttr(False)
    stage.Save()
    return len(boxes)


# ============================================================
# 고른 에셋(인자가 없으면 전부)을 차례로 변환
# ============================================================
argv = sys.argv[1:]
NEW_ONLY, COLLISION_ONLY = "--new" in argv, "--collision" in argv
filters = [a for a in argv if not a.startswith("-")]
sources = {name: STEP_DIR / f"{name}.step" for name in col.ASSETS}
sources.update(EXTRA)
if filters:
    sources = {n: p for n, p in sources.items() if any(f in n for f in filters)}

report_file = OUT_DIR / "build_report.json"
report = json.loads(report_file.read_text()) if report_file.is_file() else {}
ok_count, failed = 0, []
for name, step_file in sources.items():
    if not step_file.is_file():
        log(f"STEP 이 없습니다: {step_file}")
        failed.append(name)
        continue
    usd = usd_path(name)
    raw_usd = usd.with_name(f"{name}_raw.usd")
    usd.parent.mkdir(parents=True, exist_ok=True)
    try:
        fresh = raw_usd.is_file() and raw_usd.stat().st_mtime >= step_file.stat().st_mtime
        if not (COLLISION_ONLY and raw_usd.is_file()) and not (NEW_ONLY and fresh and usd.is_file()):
            if not convert_step(step_file, raw_usd):
                failed.append(name)
                continue
        mpu, lo, hi, names, up = inspect_raw(raw_usd)
        n_boxes = build_scene_usd(name, raw_usd, mpu)
        report[name] = {"step": str(step_file.relative_to(cfg.CELL_DIR)), "meters_per_unit": mpu, "up_axis": str(up),
                        "range_mm": [lo, hi], "collision_boxes": n_boxes, "parts": names}
        log(f"완료 {name}: 범위 {lo} ~ {hi} mm, 부품 이름 {len(names)} 개, 충돌 상자 {n_boxes} 개")
        ok_count += 1
    except Exception:                                            # 하나가 실패해도 나머지는 계속한다
        import traceback

        traceback.print_exc()
        failed.append(name)
report_file.write_text(json.dumps(report, ensure_ascii=False, indent=1))
log(f"결과: {ok_count}/{len(sources)} 완료" + (f", 실패 {failed}" if failed else "") + f"  -> {OUT_DIR}")
simulation_app.close()
sys.exit(0 if not failed else 1)
