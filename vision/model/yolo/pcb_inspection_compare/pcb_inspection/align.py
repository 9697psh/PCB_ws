# ============================================================
# TODO: 실제 환경 확정 후 확인할 항목
# 1. Pico W 색상 마스크 임계값
# 2. 카메라의 실제 mm/px 값
# 3. PCB 중심과 Slot Table 원점 일치 여부
# 4. USB 단자 방향을 이용한 180도 회전 검증
# 5. ECC 정렬 정확도 및 허용 오차
# 6. RGB / Depth / Instance ID 좌표 일치 여부
# 7. ECC 정렬 영역(긴 변 가장자리 띠)에 부품이 걸리지 않는지 확인
# ============================================================

import argparse
import json
import shutil
import tempfile
from pathlib import Path

import cv2
import numpy as np

import config
from prepare_dataset import (
    read_json,
    load_instance_data,
    component_labels,
    get_mask,
    mask_to_labels,
    save_yolo,
    write_yaml,
    COMPONENT_IDS,
    DEFECT_MAP,
)

CFG = config.get_pcb_config("pico_w")

# 정렬 영상의 기준 공간 해상도
TARGET_MM_PER_PIXEL = 0.06
MARGIN_MM = 2.0

BOARD_WIDTH_MM, BOARD_LENGTH_MM, _ = CFG["board_size_mm"]

OUTPUT_SIZE = (
    round((BOARD_WIDTH_MM + 2 * MARGIN_MM) / TARGET_MM_PER_PIXEL),
    round((BOARD_LENGTH_MM + 2 * MARGIN_MM) / TARGET_MM_PER_PIXEL),
)

SIZE_TOLERANCE = 0.20
MAX_BOARD_ROTATION_DEG = 15.0
ECC_MAX_ROTATION_DEG = 2.0
ECC_MAX_SHIFT_MM = 1.0
ECC_MIN_CORRELATION = 0.5

# ECC는 PCB 긴 변 가장자리(캐스털레이션 패드 영역)만 사용한다.
# 보드 전체를 사용하면 위치가 틀어진 부품까지 맞추려고
# 보드가 함께 이동하여 실제 조립불량이 일부 보정될 수 있다.
ECC_EDGE_BAND_MM = 1.5


# ============================================================
# 1. PCB 영역 검출
# ============================================================

def detect_board(image):
    if image.ndim != 3 or image.shape[2] != 3:
        raise ValueError("BGR 이미지가 필요합니다.")

    b, g, r = [
        channel.astype(np.int16)
        for channel in cv2.split(image)
    ]

    mask = (
        (g > 50)
        & (g > r + 12)
        & (g > b + 12)
    ).astype(np.uint8) * 255

    kernel = np.ones((9, 9), dtype=np.uint8)

    mask = cv2.morphologyEx(
        mask, cv2.MORPH_CLOSE, kernel
    )

    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )

    if not contours:
        raise RuntimeError("PCB 영역을 찾지 못했습니다.")

    contour = max(contours, key=cv2.contourArea)

    if cv2.contourArea(contour) < 100:
        raise RuntimeError("검출된 PCB 영역이 너무 작습니다.")

    rect = cv2.minAreaRect(contour)
    center, size, _ = rect
    box = cv2.boxPoints(rect)

    # 가장 긴 변을 PCB의 세로축으로 사용
    edges = np.roll(box, -1, axis=0) - box
    direction = edges[np.argmax(
        np.linalg.norm(edges, axis=1)
    )]

    # 사진 위쪽 방향으로 통일
    if direction[1] > 0:
        direction = -direction

    angle = np.degrees(
        np.arctan2(direction[1], direction[0])
    ) + 90.0

    return {
        "center": center,
        "size_px": sorted(size),
        "angle_deg": float(angle),
        "mask": mask,
    }


# ============================================================
# 2. PCB 전체 위치 및 회전 보정
# ============================================================

def get_initial_transform(image):
    board = detect_board(image)

    width_px, length_px = board["size_px"]

    width_mm = width_px * config.MM_PER_PIXEL
    length_mm = length_px * config.MM_PER_PIXEL

    width_error = abs(
        width_mm / BOARD_WIDTH_MM - 1
    )
    length_error = abs(
        length_mm / BOARD_LENGTH_MM - 1
    )

    if max(width_error, length_error) > SIZE_TOLERANCE:
        raise RuntimeError(
            "PCB 검출 크기가 기준 크기와 다릅니다."
        )

    angle = board["angle_deg"]

    if abs(angle) > MAX_BOARD_ROTATION_DEG:
        raise RuntimeError("PCB 회전 범위 초과")

    cx, cy = board["center"]
    out_w, out_h = OUTPUT_SIZE

    # 보드 크기에 맞춰 강제로 늘리지 않고
    # 카메라의 기준 공간 해상도를 사용한다.
    scale = config.MM_PER_PIXEL / TARGET_MM_PER_PIXEL

    matrix = cv2.getRotationMatrix2D(
        (cx, cy), angle, scale
    )

    matrix[0, 2] += (out_w - 1) / 2 - cx
    matrix[1, 2] += (out_h - 1) / 2 - cy

    return matrix, board


def compose(first, second):
    # first 적용 후 second 적용
    a = np.vstack([first, [0, 0, 1]])
    b = np.vstack([second, [0, 0, 1]])

    return (b @ a)[:2]


def warp(image, matrix, interpolation=cv2.INTER_LINEAR,
         border_value=0):

    return cv2.warpAffine(
        image,
        matrix,
        OUTPUT_SIZE,
        flags=interpolation,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=border_value,
    )


# ============================================================
# 3. 정상 이미지 기준 방향 확인
# ============================================================

def image_correlation(a, b):
    a = cv2.cvtColor(a, cv2.COLOR_BGR2GRAY)
    b = cv2.cvtColor(b, cv2.COLOR_BGR2GRAY)

    margin = round(MARGIN_MM / TARGET_MM_PER_PIXEL)

    a = a[margin:-margin, margin:-margin].astype(np.float64)
    b = b[margin:-margin, margin:-margin].astype(np.float64)

    a -= a.mean()
    b -= b.mean()

    denominator = np.linalg.norm(a) * np.linalg.norm(b)

    if denominator < 1e-10:
        return -1.0

    return float(np.sum(a * b) / denominator)


# ============================================================
# 4. ECC 미세 정렬
# ============================================================

def edge_band_mask():
    out_w, out_h = OUTPUT_SIZE
    xs = (np.arange(out_w) - (out_w - 1) / 2) * TARGET_MM_PER_PIXEL

    # 긴 변 가장자리 안쪽 / 바깥쪽 띠
    distance = np.abs(np.abs(xs) - BOARD_WIDTH_MM / 2)
    columns = distance <= ECC_EDGE_BAND_MM

    mask = np.zeros((out_h, out_w), dtype=np.uint8)
    mask[:, columns] = 255

    # 짧은 변(USB 커넥터 등)은 제외
    ys = (np.arange(out_h) - (out_h - 1) / 2) * TARGET_MM_PER_PIXEL
    mask[np.abs(ys) > BOARD_LENGTH_MM / 2 - ECC_EDGE_BAND_MM] = 0

    return mask


ECC_MASK = edge_band_mask()


def refine_ecc(image, reference):
    gray = cv2.cvtColor(
        image, cv2.COLOR_BGR2GRAY
    ).astype(np.float32) / 255.0

    ref_gray = cv2.cvtColor(
        reference, cv2.COLOR_BGR2GRAY
    ).astype(np.float32) / 255.0

    matrix = np.eye(2, 3, dtype=np.float32)

    criteria = (
        cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT,
        100,
        1e-6,
    )

    try:
        correlation, matrix = cv2.findTransformECC(
            ref_gray,
            gray,
            matrix,
            cv2.MOTION_EUCLIDEAN,
            criteria,
            ECC_MASK,
            5,
        )

    except cv2.error:
        return None, None

    if not np.isfinite(correlation):
        return None, None

    angle = np.degrees(
        np.arctan2(matrix[1, 0], matrix[0, 0])
    )

    center = np.array([
        (OUTPUT_SIZE[0] - 1) / 2,
        (OUTPUT_SIZE[1] - 1) / 2,
    ])

    moved_center = matrix[:, :2] @ center + matrix[:, 2]

    shift_mm = (
        np.linalg.norm(moved_center - center)
        * TARGET_MM_PER_PIXEL
    )

    if (
        correlation < ECC_MIN_CORRELATION
        or abs(angle) > ECC_MAX_ROTATION_DEG
        or shift_mm > ECC_MAX_SHIFT_MM
    ):
        return None, float(correlation)

    return (
        cv2.invertAffineTransform(matrix),
        float(correlation),
    )


# ============================================================
# 5. RGB / Depth / Instance ID 통합 정렬
# ============================================================

def align_board(image, depth=None, instance_ids=None,
                reference=None):

    expected = (
        config.CAMERA_RESOLUTION[1],
        config.CAMERA_RESOLUTION[0],
    )

    if image.shape[:2] != expected:
        raise ValueError("카메라 해상도가 config.py와 다릅니다.")

    matrix, board = get_initial_transform(image)
    aligned = warp(image, matrix)

    warnings = []
    ecc_score = None
    orientation = "assumed_usb_up"
    ecc_applied = False

    if reference is not None:
        if reference.shape != aligned.shape:
            raise ValueError("기준 이미지 크기 불일치")

        score_normal = image_correlation(
            aligned, reference
        )

        score_flipped = image_correlation(
            cv2.rotate(aligned, cv2.ROTATE_180),
            reference,
        )

        if score_flipped > score_normal + 0.08:
            out_w, out_h = OUTPUT_SIZE

            flip = np.array([
                [-1, 0, out_w - 1],
                [0, -1, out_h - 1],
            ], dtype=np.float64)

            matrix = compose(matrix, flip)
            aligned = warp(image, matrix)
            orientation = "corrected_180"

        elif abs(score_normal - score_flipped) < 0.03:
            orientation = "uncertain"
            warnings.append("orientation_uncertain")

        else:
            orientation = "reference_matched"

        refinement, ecc_score = refine_ecc(
            aligned, reference
        )

        if refinement is not None:
            matrix = compose(matrix, refinement)
            ecc_applied = True
        else:
            warnings.append("ecc_failed")

    # 최종 RGB 영상은 원본에서 한 번만 변환
    result = {
        "rgb": warp(image, matrix),
        "depth": None,
        "instance_ids": None,
        "metadata": {
            "matrix": matrix.tolist(),
            "inverse_matrix": (
                cv2.invertAffineTransform(matrix).tolist()
            ),
            "mm_per_pixel": TARGET_MM_PER_PIXEL,
            "output_size": list(OUTPUT_SIZE),
            "board_center_px": list(board["center"]),
            "board_rotation_deg": board["angle_deg"],
            "orientation": orientation,
            "ecc_applied": ecc_applied,
            "ecc_score": ecc_score,
            "ecc_region": "long_edge_band",
            "warnings": warnings,
        },
    }

    if depth is not None:
        if depth.shape != expected:
            raise ValueError("Depth 해상도 오류")

        result["depth"] = warp(
            depth.astype(np.float32),
            matrix,
            cv2.INTER_NEAREST,
            float("nan"),
        )

    if instance_ids is not None:
        if instance_ids.shape != expected:
            raise ValueError("Instance ID 해상도 오류")

        # OpenCV가 일부 정수형 배열을 지원하지 않으므로
        # float64로 변환 후 최근접 보간
        ids = warp(
            instance_ids.astype(np.float64),
            matrix,
            cv2.INTER_NEAREST,
        )

        result["instance_ids"] = ids.astype(
            instance_ids.dtype
        )

    return result


# ============================================================
# 6. 정렬 데이터 저장
# ============================================================

def save_image(path, image):
    path.parent.mkdir(parents=True, exist_ok=True)

    if not cv2.imwrite(str(path), image):
        raise RuntimeError(f"이미지 저장 실패: {path}")


def save_json(path, data):
    path.write_text(
        json.dumps(
            data, indent=2,
            ensure_ascii=False, allow_nan=False
        ),
        encoding="utf-8",
    )


def read_sample(folder):
    capture = folder / "capture"

    image = cv2.imread(str(capture / "rgb.png"))

    if image is None:
        raise RuntimeError(f"이미지 로드 실패: {capture}")

    depth = np.load(
        capture / "depth.npy", allow_pickle=False
    )

    ids, mapping = load_instance_data(capture)
    gt = read_json(folder / "ground_truth.json")

    return image, depth, ids, mapping, gt


# ============================================================
# 7. 정렬된 Component Segmentation 라벨 생성
# ============================================================

def make_component_labels(gt, ids, mapping, allow_lossy):
    instance_data = (ids, mapping)

    labels = component_labels(
        gt, instance_data, allow_lossy
    )

    # 파손 영역도 별도 클래스로 추가
    for defect in gt.get("defects", []):
        if DEFECT_MAP[defect["type"]] != "broken":
            continue

        prim = defect["damage_prim"]
        name = defect.get("damage_class", defect["type"])

        mask = get_mask(instance_data, prim)

        _, polygon = mask_to_labels(
            mask, COMPONENT_IDS[name], allow_lossy
        )

        labels.append(polygon)

    return labels


# ============================================================
# 8. 학습용 정렬 데이터셋 생성
# ============================================================

def build_aligned_dataset(root, manifest, reference,
                          allow_lossy):

    for split in ("train", "val", "test"):
        for entry in manifest[split]:
            sid = entry["sample_id"]

            source = CFG["rgbd_dataset_dir"] / split / sid

            image, depth, ids, mapping, gt = read_sample(
                source
            )

            result = align_board(
                image, depth, ids, reference
            )

            output = root / "alignment" / split / sid
            output.mkdir(parents=True, exist_ok=False)

            rgb_path = output / "rgb.png"

            save_image(rgb_path, result["rgb"])

            np.save(output / "depth.npy", result["depth"])
            np.save(
                output / "instance_id.npy",
                result["instance_ids"],
            )

            save_json(
                output / "transform.json",
                result["metadata"],
            )

            # 원본 카메라 정보와 ID 매핑 보존
            for filename in (
                "camera_params.json",
                "instance_info.json",
            ):
                shutil.copy2(
                    source / "capture" / filename,
                    output / filename,
                )

            shutil.copy2(
                source / "ground_truth.json",
                output / "ground_truth.json",
            )

            labels = make_component_labels(
                gt, result["instance_ids"],
                mapping, allow_lossy
            )

            save_yolo(
                root / "component_segment",
                split, sid, rgb_path, labels
            )

            normal = gt["defect_type"] == "normal"

            if split == "train" and normal:
                target = (
                    root / "patchcore_aligned/train/good"
                    / f"{sid}.png"
                )

                save_image(target, result["rgb"])

            elif split == "val":
                category = "good" if normal else "defect"

                target = (
                    root / "patchcore_aligned/val"
                    / category / f"{sid}.png"
                )

                save_image(target, result["rgb"])

            print(
                f"[{split}] {sid} | "
                f"{result['metadata']['warnings']}"
            )

    write_yaml(
        root / "component_segment",
        CFG["data_dir"] / "component_segment",
        config.YOLO_COMPONENT_CLASSES,
    )


# ============================================================
# 9. 실행
# ============================================================

def main():
    parser = argparse.ArgumentParser()

    parser.add_argument("--reference-id", default=None)
    parser.add_argument(
        "--allow-lossy-masks", action="store_true"
    )

    args = parser.parse_args()

    manifest = read_json(CFG["split_manifest"])

    # 기준 이미지는 반드시 정상 학습 데이터에서 선택
    candidates = [
        entry for entry in manifest["train"]
        if entry["defect_type"] == "normal"
    ]

    if args.reference_id:
        candidates = [
            entry for entry in candidates
            if entry["sample_id"] == args.reference_id
        ]

    if not candidates:
        raise RuntimeError("정상 기준 이미지가 없습니다.")

    ref_id = candidates[0]["sample_id"]

    ref_folder = (
        CFG["rgbd_dataset_dir"] / "train" / ref_id
    )

    image, depth, _, _, _ = read_sample(ref_folder)

    golden = align_board(image, depth=depth)

    data_dir = CFG["data_dir"]

    output_names = (
        "alignment",
        "component_segment",
        "patchcore_aligned",
    )

    ref_path = CFG["reference_image"]
    ref_depth = ref_path.parent / "normal_depth.npy"
    ref_meta = ref_path.parent / "alignment_reference.json"

    targets = [
        data_dir / name for name in output_names
    ] + [ref_path, ref_depth, ref_meta]

    for target in targets:
        if target.exists():
            raise FileExistsError(
                f"기존 데이터 보호를 위해 중단: {target}"
            )

    # 변환 완료 후 최종 폴더로 이동
    with tempfile.TemporaryDirectory(
        dir=data_dir.parent
    ) as temp:

        root = Path(temp)

        build_aligned_dataset(
            root,
            manifest,
            golden["rgb"],
            args.allow_lossy_masks,
        )

        for name in output_names:
            (root / name).mkdir(exist_ok=True)
            (root / name).rename(data_dir / name)

    save_image(ref_path, golden["rgb"])
    np.save(ref_depth, golden["depth"])

    save_json(ref_meta, {
        "reference_id": ref_id,
        **golden["metadata"],
    })

    print("=" * 60)
    print("정렬 데이터셋 생성 완료")
    print("기준 이미지:", ref_id)
    print("정렬 해상도:", OUTPUT_SIZE)
    print("mm/px:", TARGET_MM_PER_PIXEL)
    print("저장 경로:", data_dir)
    print("=" * 60)


if __name__ == "__main__":
    main()