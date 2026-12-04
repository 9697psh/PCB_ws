# ============================================================
# TODO: 실제 환경 확정 후 확인할 항목
# 1. Slot Table과 정상 이미지의 부품 위치 일치 여부
# 2. 부품별 매칭 거리 및 IoU 기준
# 3. 부품별 회전 대칭성
# 4. 작은 부품의 Segmentation 검출 정확도
# 5. 부품별 PatchCore 크롭 범위 및 성능
# 6. Depth를 이용한 누락 및 들뜸 교차 검증
# 7. Slot Table rotation_period_deg 값 확정 (CAD 담당)
#    0: 회전 대칭(원형) → 회전 측정 불필요
#    90: 정사각형 / 180: 직사각형 / 360 또는 null: 마스크로 측정 불가
# ============================================================

import json
import tempfile
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment

import config
from align import warp, OUTPUT_SIZE, TARGET_MM_PER_PIXEL
from prepare_dataset import read_json, load_instance_data, get_mask

CFG = config.get_pcb_config("pico_w")

MIN_CONF = config.YOLO_CONF
MIN_IOU = 0.3
DISTANCE_WEIGHT = 1.0
MIN_MATCH_DISTANCE_MM = 1.0
MIN_ASPECT_RATIO = 1.2

DAMAGE_CLASSES = {"crack", "chip_break"}


# ============================================================
# 1. 마스크 정보 계산
# ============================================================

def mask_info(mask):
    mask = (np.asarray(mask) > 0).astype(np.uint8)

    if mask.ndim != 2 or not np.any(mask):
        raise ValueError("유효하지 않은 마스크")

    ys, xs = np.where(mask > 0)

    points = np.column_stack([xs, ys]).astype(np.float32)
    rect = cv2.minAreaRect(points)
    box = cv2.boxPoints(rect)

    edges = np.roll(box, -1, axis=0) - box
    lengths = np.linalg.norm(edges, axis=1)

    aspect = lengths.max() / max(lengths.min(), 1e-8)

    angle = None

    if lengths.min() > 0 and aspect >= MIN_ASPECT_RATIO:
        edge = edges[np.argmax(lengths)]

        angle = float(
            np.degrees(np.arctan2(-edge[1], edge[0])) % 180
        )

    # 정사각형 부품은 긴 변을 정할 수 없으므로 90도 주기 각도 사용
    rect_angle = float(
        np.degrees(np.arctan2(-edges[0][1], edges[0][0])) % 90
    )

    return {
        "center_px": np.array([xs.mean(), ys.mean()]),
        "area_px": int(len(xs)),
        "bbox": cv2.boundingRect(mask),
        "angle_deg": angle,
        "rect_angle_deg": rect_angle,
        "aspect_ratio": float(aspect),
    }


def mask_iou(a, b):
    a = np.asarray(a) > 0
    b = np.asarray(b) > 0

    intersection = np.count_nonzero(a & b)
    union = np.count_nonzero(a | b)

    return intersection / union if union else 0.0


def angle_difference(a, b, period=180):
    if a is None or b is None:
        return None

    return float(
        abs((a - b + period / 2) % period - period / 2)
    )


# ============================================================
# 2. 정상 기준 부품 마스크 불러오기
# ============================================================

def load_reference_slots():
    table = read_json(CFG["slot_table"])

    reference = read_json(
        CFG["reference_dir"] / "alignment_reference.json"
    )

    ref_id = reference["reference_id"]

    folder = CFG["rgbd_dataset_dir"] / "train" / ref_id

    gt = read_json(folder / "ground_truth.json")
    ids, mapping = load_instance_data(folder / "capture")

    if gt["defect_type"] != "normal":
        raise ValueError("기준 PCB는 정상 모델이어야 합니다.")

    if gt["variant_id"] != table["normal_variant_id"]:
        raise ValueError("Slot Table과 정상 기준 모델 불일치")

    matrix = np.asarray(reference["matrix"], dtype=np.float64)

    # 정상 기준 이미지와 동일한 좌표계 사용
    aligned_ids = warp(
        ids.astype(np.float64),
        matrix,
        cv2.INTER_NEAREST,
    ).astype(ids.dtype)

    if set(table["slots"]) != set(gt["components"]):
        raise ValueError("Slot Table과 부품 ID 불일치")

    slots = {}

    for slot_id, slot in table["slots"].items():
        component = gt["components"][slot_id]

        if slot["class"] != component["class"]:
            raise ValueError(f"부품 클래스 불일치: {slot_id}")

        mask = get_mask(
            (aligned_ids, mapping),
            component["prim"]
        )

        slots[slot_id] = {
            **slot,
            "mask": mask,
            **mask_info(mask),
        }

    return slots


# ============================================================
# 3. 정상 부품과 검출 부품의 매칭 비용
# ============================================================

def matching_cost(slot, detection):
    if slot["class"] != detection["class"]:
        return np.inf

    distance_mm = (
        np.linalg.norm(
            slot["center_px"] - detection["center_px"]
        ) * TARGET_MM_PER_PIXEL
    )

    _, _, w, h = slot["bbox"]

    diagonal_mm = np.hypot(w, h) * TARGET_MM_PER_PIXEL

    max_distance = max(
        MIN_MATCH_DISTANCE_MM,
        diagonal_mm * 0.75
    )

    if distance_mm > max_distance:
        return np.inf

    iou = mask_iou(slot["mask"], detection["mask"])

    return (
        (1 - iou)
        + DISTANCE_WEIGHT * distance_mm / max_distance
    )


# ============================================================
# 4. 부품별 불량 측정
# ============================================================

def measure_slot(slot, detection):
    delta = (
        detection["center_px"] - slot["center_px"]
    ) * TARGET_MM_PER_PIXEL

    iou = mask_iou(slot["mask"], detection["mask"])

    area_ratio = (
        detection["area_px"] / slot["area_px"]
    )

    axis_rotation = angle_difference(
        detection["angle_deg"],
        slot["angle_deg"],
    )

    period = slot.get("rotation_period_deg")

    # 마스크만으로 360도 방향을 구별할 수 없으므로
    # 확인된 대칭성에 대해서만 회전값을 제공
    rotation = None
    rotation_status = "unmeasurable"

    if period == 0:
        # 원형 등 회전 대칭 부품: 회전 측정이 필요 없음
        rotation_status = "not_applicable"

    elif period == 90:
        rotation = angle_difference(
            detection["rect_angle_deg"],
            slot["rect_angle_deg"],
            90,
        )

    elif period == 180:
        rotation = angle_difference(
            detection["angle_deg"],
            slot["angle_deg"],
            180,
        )

    if rotation is not None:
        rotation_status = "measured"

    # 같은 클래스 + 거리 조건으로 매칭되었으므로 부품은 존재한다.
    # 위치가 크게 틀어진 부품은 IoU가 낮으므로 IoU로 존재 여부를
    # 판단하면 실제 조립불량이 재검사로 빠진다.
    return {
        "slot_id": slot["slot_id"],
        "class": slot["class"],
        "status": "matched",
        "present": True,
        "low_iou": bool(iou < MIN_IOU),
        "confidence": float(detection["conf"]),
        "offset_x_mm": float(delta[0]),
        "offset_y_mm": float(-delta[1]),
        "displacement_mm": float(np.linalg.norm(delta)),
        "rotation_deg": rotation,
        "rotation_status": rotation_status,
        "axis_rotation_deg": axis_rotation,
        "projected_area_ratio": float(area_ratio),
        "projected_area_change_pct": float(
            abs(1 - area_ratio) * 100
        ),
        "mask_iou": float(iou),
        "mask": detection["mask"],
    }


# ============================================================
# 5. Hungarian Matching
# ============================================================

def match_slots(reference_slots, detections):
    candidates = []
    damage = []
    low_confidence = []

    expected_shape = (OUTPUT_SIZE[1], OUTPUT_SIZE[0])

    for detection in detections:
        mask = (
            np.asarray(detection["mask"]) > 0
        ).astype(np.uint8)

        if mask.shape != expected_shape:
            raise ValueError("검출 마스크의 해상도 불일치")

        if detection["conf"] < MIN_CONF:
            if np.any(mask):
                low_confidence.append({
                    **detection,
                    "mask": mask,
                    **mask_info(mask),
                })
            continue

        if detection["class"] in DAMAGE_CLASSES:
            damage.append({**detection, "mask": mask})
            continue

        candidates.append({
            **detection,
            "mask": mask,
            **mask_info(mask),
        })

    slots = list(reference_slots.values())
    n, m = len(slots), len(candidates)

    # 실제 검출 부품이 매칭되지 않는 경우를 허용
    cost = np.full((n, m + n), 1e6)

    for i, slot in enumerate(slots):
        cost[i, m + i] = 2.1

        for j, detection in enumerate(candidates):
            value = matching_cost(slot, detection)

            if np.isfinite(value):
                cost[i, j] = value

    rows, cols = linear_sum_assignment(cost)

    results = {}
    used = set()

    for i, j in zip(rows, cols):
        slot = slots[i]
        slot_id = slot["slot_id"]

        if j < m and cost[i, j] < 2.1:
            results[slot_id] = measure_slot(
                slot, candidates[j]
            )
            used.add(j)

        else:
            # 같은 위치의 낮은 신뢰도 검출이 있으면
            # "부품 누락"이 아니라 "YOLO 미검출" 가능성이 있음
            weak = [
                d["conf"] for d in low_confidence
                if np.isfinite(matching_cost(slot, d))
            ]

            results[slot_id] = {
                "slot_id": slot_id,
                "class": slot["class"],
                "status": "missing_candidate",
                "present": None,
                "low_confidence_match": bool(weak),
                "low_confidence_max": (
                    float(max(weak)) if weak else None
                ),
                "confidence": None,
                "displacement_mm": None,
                "rotation_deg": None,
                "projected_area_change_pct": None,
                "mask_iou": None,
                "mask": None,
            }

    unmatched = [
        d for j, d in enumerate(candidates)
        if j not in used
    ]

    return {
        "slots": results,
        "unmatched_detections": unmatched,
        "low_confidence_detections": low_confidence,
        "damage_detections": damage,
    }


# ============================================================
# 6. 부품별 PatchCore 입력 이미지 생성
# ============================================================

def crop_slot(image, slot):
    _, _, w, h = slot["bbox"]
    cx, cy = slot["center_px"]

    scale = config.PC_SLOT_CROP_SCALE

    half_w = max(2, w * scale / 2)
    half_h = max(2, h * scale / 2)

    x1 = int(np.floor(cx - half_w))
    y1 = int(np.floor(cy - half_h))
    x2 = int(np.ceil(cx + half_w))
    y2 = int(np.ceil(cy + half_h))

    height, width = image.shape[:2]

    if not (0 <= x1 < x2 <= width
            and 0 <= y1 < y2 <= height):
        raise ValueError(
            f"부품 크롭 범위 오류: {slot['slot_id']}"
        )

    return image[y1:y2, x1:x2].copy()


# ============================================================
# 7. 부품별 PatchCore 학습 데이터셋 생성
# ============================================================

def build_slot_dataset(root, slots):
    manifest = read_json(CFG["split_manifest"])
    records = []

    for split in ("train", "val"):
        for entry in manifest[split]:
            sid = entry["sample_id"]

            folder = CFG["data_dir"] / "alignment" / split / sid

            image = cv2.imread(str(folder / "rgb.png"))
            gt = read_json(folder / "ground_truth.json")

            if image is None:
                raise RuntimeError(f"이미지 없음: {folder}")

            normal = gt["defect_type"] == "normal"

            if split == "train" and not normal:
                continue

            defect_slots = {
                d["slot"] for d in gt.get("defects", [])
                if d.get("slot") in slots
            }

            for slot_id, slot in slots.items():
                if normal:
                    category = "good"

                elif slot_id in defect_slots:
                    category = "defect"

                else:
                    # 불량 PCB 내 다른 부품을 임의로
                    # 정상 데이터로 지정하지 않는다.
                    continue

                crop = crop_slot(image, slot)

                destination = (
                    root / split / slot["class"]
                    / category / f"{sid}_{slot_id}.png"
                )

                destination.parent.mkdir(
                    parents=True, exist_ok=True
                )

                if not cv2.imwrite(str(destination), crop):
                    raise RuntimeError("크롭 이미지 저장 실패")

                records.append({
                    "sample_id": sid,
                    "slot_id": slot_id,
                    "class": slot["class"],
                    "split": split,
                    "category": category,
                })

    if not records:
        raise RuntimeError("생성된 부품 이미지가 없습니다.")

    with open(root / "manifest.json", "w", encoding="utf-8") as f:
        json.dump(records, f, indent=2, ensure_ascii=False)

    print(f"부품 이미지 {len(records)}장 생성")


# ============================================================
# 8. 실행
# ============================================================

def main():
    slots = load_reference_slots()

    print(f"정상 기준 부품 수: {len(slots)}")

    destination = CFG["data_dir"] / "patchcore_slots"

    if destination.exists():
        raise FileExistsError(
            f"기존 데이터 보호를 위해 중단: {destination}"
        )

    with tempfile.TemporaryDirectory(
        dir=destination.parent
    ) as temp:

        root = Path(temp) / "patchcore_slots"
        root.mkdir()

        build_slot_dataset(root, slots)
        root.rename(destination)

    print("부품별 데이터셋 생성 완료")
    print("저장 경로:", destination)


if __name__ == "__main__":
    main()