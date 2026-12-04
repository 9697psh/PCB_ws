# ============================================================
# TODO: 실제 USD 환경 확인 후 수정할 항목
# 1. 정상 Pico W의 USD 및 Prim 경로
# 2. PCB 기준 좌표계와 원점 확인
# 3. 기판 윗면 높이 또는 기판 Prim 경로 확인
# 4. 부품별 회전축 및 대칭성 확인
# 5. USD 부품별 실제 크기와 추출 결과 비교
# 6. manifest의 rotation_period_deg 입력 (slots.py에서 사용)
#    0: 회전 대칭(원형), 90: 정사각형, 180: 직사각형, null: 측정 불가
# 7. pxr 필요: Isaac Sim Python(~/isaacsim/python.sh) 또는 usd-core로 실행
# ============================================================

import argparse
import json
from pathlib import Path
from itertools import product

import numpy as np
from pxr import Usd, UsdGeom, Gf

import config

CFG = config.get_pcb_config("pico_w")


# ============================================================
# 1. USD Prim 및 좌표 변환
# ============================================================

def get_prim(stage, path):
    prim = stage.GetPrimAtPath(path)

    if not prim.IsValid():
        raise ValueError(f"Prim을 찾을 수 없습니다: {path}")

    return prim


def get_relative_transform(prim, frame, xform_cache):
    prim_world = xform_cache.GetLocalToWorldTransform(prim)
    frame_world = xform_cache.GetLocalToWorldTransform(frame)

    return prim_world * frame_world.GetInverse()


def get_bbox_points(prim, frame, bbox_cache, xform_cache):
    bbox = bbox_cache.ComputeUntransformedBound(prim)
    bounds = bbox.ComputeAlignedRange()

    if bounds.IsEmpty():
        raise ValueError(f"부품 크기 추출 실패: {prim.GetPath()}")

    minimum = bounds.GetMin()
    maximum = bounds.GetMax()

    transform = get_relative_transform(
        prim, frame, xform_cache
    )

    points = []

    for x, y, z in product(
        (minimum[0], maximum[0]),
        (minimum[1], maximum[1]),
        (minimum[2], maximum[2]),
    ):
        point = transform.Transform(Gf.Vec3d(x, y, z))
        points.append(list(point))

    return np.asarray(points, dtype=np.float64)


# ============================================================
# 2. 부품 회전 각도
# ============================================================

def get_rotation(prim, frame, component, xform_cache,
                 trust_local_axis):

    # CAD 담당자가 확인한 회전각 우선 사용
    if component.get("angle_deg") is not None:
        return float(component["angle_deg"]), "manifest"

    # Prim 로컬 X축이 실제 부품 방향과 일치할 때만 사용
    if not trust_local_axis:
        return None, "unverified"

    transform = get_relative_transform(
        prim, frame, xform_cache
    )

    origin = np.asarray(
        transform.Transform(Gf.Vec3d(0, 0, 0))
    )

    x_axis = np.asarray(
        transform.Transform(Gf.Vec3d(1, 0, 0))
    ) - origin

    if np.linalg.norm(x_axis[:2]) < 1e-10:
        return None, "unverified"

    angle = np.degrees(
        np.arctan2(x_axis[1], x_axis[0])
    )

    return float(angle), "local_x_axis"


# ============================================================
# 3. 부품별 기준 정보 생성
# ============================================================

def extract_slot(stage, frame, slot_id, component,
                 bbox_cache, xform_cache, mm_scale,
                 surface_z, trust_local_axis):

    prim = get_prim(stage, component["prim"])
    class_name = component["class"]

    if class_name not in config.YOLO_COMPONENT_CLASSES.values():
        raise ValueError(f"등록되지 않은 부품 클래스: {class_name}")

    points = get_bbox_points(
        prim, frame, bbox_cache, xform_cache
    ) * mm_scale

    minimum = points.min(axis=0)
    maximum = points.max(axis=0)
    center = (minimum + maximum) / 2

    angle, angle_source = get_rotation(
        prim, frame, component,
        xform_cache, trust_local_axis
    )

    # 회전각을 기준으로 부품 크기 계산
    if angle is not None:
        rad = np.radians(angle)

        axis_x = np.array([np.cos(rad), np.sin(rad)])
        axis_y = np.array([-np.sin(rad), np.cos(rad)])

        projected_x = points[:, :2] @ axis_x
        projected_y = points[:, :2] @ axis_y

        size = np.array([
            np.ptp(projected_x),
            np.ptp(projected_y),
            maximum[2] - minimum[2],
        ])

        size_frame = "component_angle"

    else:
        size = maximum - minimum
        size_frame = "board_axes"

    if np.any(size <= 0):
        raise ValueError(f"부품 크기 오류: {slot_id}")

    return {
        "slot_id": slot_id,
        "class": class_name,
        "prim": component["prim"],
        "center_mm": center.round(6).tolist(),
        "size_mm": size.round(6).tolist(),
        "size_frame": size_frame,
        "angle_deg": angle,
        "angle_source": angle_source,
        "top_height_mm": round(
            float(maximum[2] - surface_z), 6
        ),
        "bottom_height_mm": round(
            float(minimum[2] - surface_z), 6
        ),
        "rotation_period_deg": component.get(
            "rotation_period_deg"
        ),
        "measurement_method": "usd_bounding_box",
    }


# ============================================================
# 4. Slot Table 생성
# ============================================================

def main():
    parser = argparse.ArgumentParser()

    parser.add_argument("--usd", required=True)
    parser.add_argument("--variants", required=True)
    parser.add_argument("--normal-id", default=None)
    parser.add_argument("--board-frame", default=None)
    parser.add_argument("--output", default=str(CFG["slot_table"]))
    parser.add_argument("--trust-local-axis", action="store_true")
    parser.add_argument("--overwrite", action="store_true")

    surface = parser.add_mutually_exclusive_group()
    surface.add_argument("--surface-z-mm", type=float)
    surface.add_argument("--substrate-prim")

    args = parser.parse_args()

    usd_path = Path(args.usd).expanduser().resolve()
    output = Path(args.output).expanduser()

    if output.exists() and not args.overwrite:
        raise FileExistsError(f"기존 파일 존재: {output}")

    with open(args.variants, encoding="utf-8") as f:
        manifest = json.load(f)

    normals = [
        v for v in manifest["variants"]
        if v["defect_type"] == "normal"
    ]

    if args.normal_id:
        normals = [
            v for v in normals
            if v["variant_id"] == args.normal_id
        ]

    if len(normals) != 1:
        raise ValueError("--normal-id로 정상 모델 하나를 지정하세요.")

    normal = normals[0]

    stage = Usd.Stage.Open(str(usd_path))

    if stage is None:
        raise RuntimeError("USD 파일 로드 실패")

    if UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
        raise ValueError("Z-up USD 환경이 필요합니다.")

    frame_path = args.board_frame or manifest["pose_prim"]
    frame = get_prim(stage, frame_path)

    mm_scale = UsdGeom.GetStageMetersPerUnit(stage) * 1000

    bbox_cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
        ignoreVisibility=True,
    )

    xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())

    # 기준 좌표계에 스케일이 있으면 거리 계산 오류 가능
    matrix = xform_cache.GetLocalToWorldTransform(frame)

    axes = np.asarray([
        list(matrix.TransformDir(Gf.Vec3d(1, 0, 0))),
        list(matrix.TransformDir(Gf.Vec3d(0, 1, 0))),
        list(matrix.TransformDir(Gf.Vec3d(0, 0, 1))),
    ])

    if not np.allclose(axes @ axes.T, np.eye(3), atol=1e-5):
        raise ValueError("PCB 기준 좌표계의 Scale을 확인하세요.")

    # 기판 윗면 높이 결정
    if args.substrate_prim:
        substrate = get_prim(stage, args.substrate_prim)

        points = get_bbox_points(
            substrate, frame, bbox_cache, xform_cache
        ) * mm_scale

        surface_z = float(points[:, 2].max())

    elif args.surface_z_mm is not None:
        surface_z = args.surface_z_mm

    else:
        surface_z = normal.get("board_surface_z_mm")

        if surface_z is None:
            raise ValueError(
                "--surface-z-mm 또는 --substrate-prim 필요"
            )

    slots = {}

    for slot_id, component in normal["components"].items():
        if not component["prim"].startswith(normal["prim"] + "/"):
            raise ValueError(f"정상 모델 외부 부품: {slot_id}")

        slots[slot_id] = extract_slot(
            stage, frame, slot_id, component,
            bbox_cache, xform_cache, mm_scale,
            surface_z, args.trust_local_axis
        )

        info = slots[slot_id]

        print(
            f"{slot_id:10s} "
            f"{info['class']:18s} "
            f"center={info['center_mm']} "
            f"height={info['top_height_mm']:.3f} mm"
        )

    if not slots:
        raise ValueError("등록된 부품이 없습니다.")

    table = {
        "pcb_type": "pico_w",
        "board_type": CFG["board_type"],
        "board_size_mm": list(CFG["board_size_mm"]),
        "normal_variant_id": normal["variant_id"],
        "coordinate_frame": frame_path,
        "board_surface_z_mm": surface_z,
        "source_usd": str(usd_path),
        "slot_count": len(slots),
        "slots": slots,
    }

    output.parent.mkdir(parents=True, exist_ok=True)

    mode = "w" if args.overwrite else "x"

    with open(output, mode, encoding="utf-8") as f:
        json.dump(table, f, indent=2, ensure_ascii=False,
                  allow_nan=False)

    print("=" * 60)
    print("Slot Table 생성 완료")
    print(f"부품 수: {len(slots)}")
    print(f"저장 경로: {output}")


if __name__ == "__main__":
    main()