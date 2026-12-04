# ============================================================
# TODO: 실제 환경 확정 후 수정할 항목
# 1. Isaac Sim 전체 USD 파일 경로
# 2. 정상 / 누락 / 조립불량 / 파손 모델의 Prim 경로
# 3. 부품별 Prim 경로 및 클래스
# 4. PCB 회전 중심과 촬영 위치 확인
# 5. 불량별 실제 변형 정도 및 Ground Truth 정보
# 6. 조명 무작위화 범위 설정
# 7. RGB, Depth, Instance ID 정렬 상태 검증
# 8. 팀 씬 파일(picow_cell/scenes/picow_cell.usd) 생성 필요
#    (2026-11-30 확인: scenes 폴더 없음 → build_scene.py 실행 필요)
# 9. variants JSON 작성 시 config/picow_assets.yaml의 정답 사용
#    (use: false 변형 제외, rgb_visible 전달)
# 10. 카메라 초점 거리는 세션 레이어에만 config 값으로 적용됨
#    (팀 USD 원본의 24 mm 설정은 변경되지 않음)
# ============================================================

import argparse
import json
from pathlib import Path
from datetime import datetime

import config

parser = argparse.ArgumentParser()
parser.add_argument("--usd", required=True)
parser.add_argument("--variants", required=True)
parser.add_argument("--count", type=int, default=None)
parser.add_argument("--defect", nargs="+",
                    choices=list(config.REPLICATOR_COUNTS))
parser.add_argument("--headless", action="store_true")
args = parser.parse_args()

if args.count is not None and args.count < 1:
    raise ValueError("촬영 수량은 1 이상이어야 합니다.")

usd_path = Path(args.usd).expanduser().resolve()
if not usd_path.is_file():
    raise FileNotFoundError(usd_path)

# Isaac 모듈보다 SimulationApp을 먼저 실행
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.headless})

import numpy as np
from PIL import Image

import omni.usd
import omni.timeline
import omni.replicator.core as rep

from pxr import UsdGeom, Usd, Gf

PCB_TYPE = "pico_w"
CFG = config.get_pcb_config(PCB_TYPE)
RNG = np.random.default_rng(config.REPLICATOR_SEED)

# 초기 데이터 생성 범위
POSITION_X_MM = (-1.5, 1.5)
ROTATION_Z_DEG = (-1.0, 1.0)
RT_SUBFRAMES = 8


# ============================================================
# 1. JSON 저장
# ============================================================

def json_default(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(f"JSON 변환 불가: {type(value)}")


def save_json(path, data):
    path.write_text(
        json.dumps(data, indent=2, ensure_ascii=False,
                   default=json_default),
        encoding="utf-8",
    )


# ============================================================
# 2. PCB 모델 정보 불러오기
# ============================================================

def load_variants():
    with open(args.variants, encoding="utf-8") as f:
        manifest = json.load(f)

    # 정상과 형상 차이가 없는 변형(use: false)은 촬영하지 않음
    skipped = [
        v["variant_id"] for v in manifest["variants"]
        if v.get("use", True) is False
    ]

    if skipped:
        print(f"[제외] 형상 차이 없는 변형: {skipped}")

    variants = [
        v for v in manifest["variants"]
        if v.get("use", True) is not False
    ]
    by_id = {v["variant_id"]: v for v in variants}

    if len(by_id) != len(variants):
        raise ValueError("variant_id가 중복되었습니다.")

    for variant in variants:
        if variant["defect_type"] not in config.REPLICATOR_COUNTS:
            raise ValueError("등록되지 않은 불량 종류")

        if variant["defect_type"] == "missing":
            ref = by_id.get(variant.get("reference_id"))

            if ref is None or ref["defect_type"] != "normal":
                raise ValueError("누락 모델에는 정상 기준 모델이 필요합니다.")

    return manifest, variants, by_id


# ============================================================
# 3. USD 환경 불러오기
# ============================================================

def load_stage():
    context = omni.usd.get_context()
    context.open_stage(str(usd_path))

    while context.is_stage_loading():
        simulation_app.update()

    stage = context.get_stage()

    if stage is None:
        raise RuntimeError("USD Stage 로드 실패")

    # 원본 USD 파일을 변경하지 않고 세션에만 적용
    stage.SetEditTarget(Usd.EditTarget(stage.GetSessionLayer()))

    timeline = omni.timeline.get_timeline_interface()
    timeline.pause()

    return stage


def get_prim(stage, path):
    prim = stage.GetPrimAtPath(path)

    if not prim.IsValid():
        raise ValueError(f"Prim을 찾을 수 없습니다: {path}")

    return prim


# ============================================================
# 4. 카메라 설정
# ============================================================

def setup_camera(stage):
    prim = get_prim(stage, CFG["camera_prim"])

    if not prim.IsA(UsdGeom.Camera):
        raise ValueError("지정된 Prim이 카메라가 아닙니다.")

    camera = UsdGeom.Camera(prim)
    width, height = config.CAMERA_RESOLUTION

    camera.GetFocalLengthAttr().Set(config.CAMERA_FOCAL_MM)
    camera.GetHorizontalApertureAttr().Set(
        config.CAMERA_APERTURE_MM
    )
    camera.GetVerticalApertureAttr().Set(
        config.CAMERA_APERTURE_MM * height / width
    )

    render_product = rep.create.render_product(
        CFG["camera_prim"],
        config.CAMERA_RESOLUTION,
    )

    annotators = {}

    for name in (
        "rgb",
        "distance_to_image_plane",
        "instance_id_segmentation",
        "camera_params",
    ):
        kwargs = {}

        if name == "instance_id_segmentation":
            kwargs["init_params"] = {"colorize": False}

        annotator = rep.AnnotatorRegistry.get_annotator(
            name, **kwargs
        )
        annotator.attach(render_product)
        annotators[name] = annotator

    return render_product, annotators


# ============================================================
# 5. PCB 모델 선택 및 자세 변경
# ============================================================

def select_variant(stage, variants, selected):
    for variant in variants:
        prim = get_prim(stage, variant["prim"])
        imageable = UsdGeom.Imageable(prim)

        if variant["variant_id"] == selected["variant_id"]:
            imageable.MakeVisible()
        else:
            imageable.MakeInvisible()


def setup_pose(stage, manifest):
    # 모든 PCB 모델을 포함하는 공통 Xform
    # 원점은 PCB 중심, 부모 좌표계는 World 축과 일치해야 함
    prim = get_prim(stage, manifest["pose_prim"])
    xform = UsdGeom.Xformable(prim)

    if UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
        raise ValueError("현재 코드는 Z-up 환경을 기준으로 합니다.")

    translate = xform.AddTranslateOp(opSuffix="dataset")
    rotate = xform.AddRotateZOp(opSuffix="dataset")

    return translate, rotate


def apply_pose(stage, translate, rotate, x_mm, angle):
    meters_per_unit = UsdGeom.GetStageMetersPerUnit(stage)
    x_stage = x_mm / 1000.0 / meters_per_unit

    translate.Set(Gf.Vec3d(float(x_stage), 0.0, 0.0))
    rotate.Set(float(angle))


# ============================================================
# 6. RGB / Depth / Instance ID 촬영
# ============================================================

def capture(annotators, output_dir):
    rep.orchestrator.step(
        rt_subframes=RT_SUBFRAMES,
        delta_time=0.0,
        pause_timeline=True,
    )

    rgb = np.asarray(
        annotators["rgb"].get_data()
    ).copy()

    depth = np.asarray(
        annotators["distance_to_image_plane"].get_data()
    ).squeeze().astype(np.float32)

    instance = annotators["instance_id_segmentation"].get_data()

    instance_ids = np.asarray(
        instance["data"]
    ).squeeze().copy()

    instance_info = instance["info"]

    camera_params = annotators["camera_params"].get_data()

    width, height = config.CAMERA_RESOLUTION

    if rgb.shape[:2] != (height, width):
        raise RuntimeError("RGB 해상도 오류")

    if depth.shape != (height, width):
        raise RuntimeError("Depth 해상도 오류")

    if instance_ids.shape != (height, width):
        raise RuntimeError("Instance ID 해상도 오류")

    if not np.issubdtype(instance_ids.dtype, np.integer):
        raise RuntimeError("Instance ID 형식 오류")

    if not np.any(np.isfinite(depth) & (depth > 0)):
        raise RuntimeError("유효한 Depth 데이터 없음")

    if not instance_info.get("idToLabels"):
        raise RuntimeError("Instance ID와 Prim 매핑 정보 없음")

    output_dir.mkdir(parents=True, exist_ok=False)

    Image.fromarray(rgb[:, :, :3]).save(
        output_dir / "rgb.png"
    )

    np.save(output_dir / "depth.npy", depth)
    np.save(output_dir / "instance_id.npy", instance_ids)

    save_json(output_dir / "instance_info.json", instance_info)
    save_json(output_dir / "camera_params.json", camera_params)


# ============================================================
# 7. 데이터셋 생성
# ============================================================

def generate(stage, manifest, variants, by_id, annotators):
    session = datetime.now().strftime("%Y%m%d_%H%M%S")
    save_dir = CFG["raw_dir"] / session
    save_dir.mkdir(parents=True, exist_ok=False)

    translate, rotate = setup_pose(stage, manifest)

    defect_types = args.defect or list(config.REPLICATOR_COUNTS)

    for defect_type in defect_types:
        candidates = [
            v for v in variants
            if v["defect_type"] == defect_type
        ]

        if not candidates:
            raise ValueError(f"{defect_type} 모델이 없습니다.")

        count = (
            args.count if args.count is not None
            else config.REPLICATOR_COUNTS[defect_type]
        )

        for i in range(count):
            variant = candidates[i % len(candidates)]

            x_mm = float(RNG.uniform(*POSITION_X_MM))
            angle = float(RNG.uniform(*ROTATION_Z_DEG))

            select_variant(stage, variants, variant)
            apply_pose(stage, translate, rotate, x_mm, angle)

            sample_id = f"{defect_type}_{i:05d}"
            sample_dir = save_dir / defect_type / sample_id

            capture(annotators, sample_dir / "capture")

            gt = {
                "sample_id": sample_id,
                "pcb_type": PCB_TYPE,
                "board_type": CFG["board_type"],
                "variant_id": variant["variant_id"],
                "group_id": variant.get(
                    "group_id", variant["variant_id"]
                ),
                "defect_type": defect_type,
                "components": variant["components"],
                "defects": variant.get("defects", []),
                # false: 색 사진만으로 구분 불가 (깊이 필요)
                "rgb_visible": variant.get("rgb_visible", True),
                "position_x_mm": x_mm,
                "rotation_z_deg": angle,
                "reference_id": variant.get("reference_id"),
            }

            # 누락 부품은 같은 자세의 정상 보드를 추가 촬영
            if defect_type == "missing":
                reference = by_id[variant["reference_id"]]

                select_variant(stage, variants, reference)

                capture(
                    annotators,
                    sample_dir / "normal_reference"
                )

                gt["reference_components"] = reference["components"]

            save_json(sample_dir / "ground_truth.json", gt)

            print(f"[{defect_type}] {i + 1}/{count} 촬영 완료")

    save_json(save_dir / "variants.json", manifest)
    print(f"\n데이터 생성 완료: {save_dir}")


# ============================================================
# 8. 메인 실행
# ============================================================

def main():
    manifest, variants, by_id = load_variants()
    stage = load_stage()

    pose_path = manifest["pose_prim"]

    for variant in variants:
        get_prim(stage, variant["prim"])

        if not variant["prim"].startswith(pose_path + "/"):
            raise ValueError("PCB 모델은 공통 Pose Prim 아래에 있어야 합니다.")

        for component in variant["components"].values():
            get_prim(stage, component["prim"])

    rep.orchestrator.set_capture_on_play(False)

    render_product, annotators = setup_camera(stage)

    try:
        generate(stage, manifest, variants, by_id, annotators)
        rep.orchestrator.wait_until_complete()

    finally:
        for annotator in annotators.values():
            annotator.detach(render_product)

        render_product.destroy()


if __name__ == "__main__":
    try:
        main()
    finally:
        simulation_app.close()