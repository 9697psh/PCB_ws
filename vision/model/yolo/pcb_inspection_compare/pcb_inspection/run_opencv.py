# ============================================================
# TODO: 실제 환경 확정 후 확인할 항목
# 1. 부품별 ROI 및 탐색 범위
# 2. 이미지 차분 임계값
# 3. Template Matching 정확도
# 4. 누락 / 조립불량 / 파손 판정 기준
# 5. 작은 부품 및 균열 검출 한계
# 6. 정상 검증 데이터의 오검출률
#
# 아래 임계값은 검증 전 초기 실험 설정이다.
# ============================================================

import argparse
import json
from datetime import datetime
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

import config
from align import align_board, TARGET_MM_PER_PIXEL
from slots import load_reference_slots

CFG = config.get_pcb_config("pico_w")

# ============================================================
# 1. OpenCV 검사 설정
# ============================================================

DIFF_THRESHOLD = 30
MIN_DEFECT_AREA_PX = 8

SEARCH_MARGIN_MM = 1.0
POSITION_THRESHOLD_MM = 0.25

TEMPLATE_MAX_ERROR = 0.15
MIN_CHANGED_RATIO = 0.20
DAMAGE_CHANGED_RATIO = 0.35
EDGE_CHANGE_THRESHOLD = 0.30

MISSING_GREEN_RATIO = 0.65
MISSING_GREEN_INCREASE = 0.35

BOX_COLORS = {
    "normal": (0, 200, 0),
    "missing": (0, 0, 255),
    "misaligned": (0, 165, 255),
    "broken": (255, 0, 255),
    "unknown": (0, 255, 255),
}


# ============================================================
# 2. 이미지 차분 및 색상 분석
# ============================================================

def difference_mask(reference, image):
    diff = cv2.absdiff(reference, image)
    diff = np.max(diff, axis=2)

    return (diff >= DIFF_THRESHOLD).astype(np.uint8)


def green_mask(image):
    b, g, r = [
        c.astype(np.int16)
        for c in cv2.split(image)
    ]

    return (
        (g > 50)
        & (g > r + 12)
        & (g > b + 12)
    )


def edge_map(image):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    return cv2.Canny(gray, 50, 150) > 0


def edge_change(reference, image, mask):
    a = edge_map(reference) & mask
    b = edge_map(image) & mask

    union = np.count_nonzero(a | b)

    if union == 0:
        return 0.0

    return float(
        np.count_nonzero(a ^ b) / union
    )


# ============================================================
# 3. 부품 위치 탐색
# ============================================================

def find_component(image, reference, bbox):
    x, y, w, h = bbox

    template = reference[y:y+h, x:x+w]

    margin = round(
        SEARCH_MARGIN_MM / TARGET_MM_PER_PIXEL
    )

    height, width = image.shape[:2]

    x1 = max(0, x - margin)
    y1 = max(0, y - margin)
    x2 = min(width, x + w + margin)
    y2 = min(height, y + h + margin)

    search = image[y1:y2, x1:x2]

    response = cv2.matchTemplate(
        search, template, cv2.TM_SQDIFF
    )

    min_value, _, min_location, _ = cv2.minMaxLoc(
        response
    )

    bx = x1 + min_location[0]
    by = y1 + min_location[1]

    # 정규화된 RGB RMSE: 0에 가까울수록 유사
    error = np.sqrt(
        max(min_value, 0) / template.size
    ) / 255.0

    dx = (bx - x) * TARGET_MM_PER_PIXEL
    dy = (by - y) * TARGET_MM_PER_PIXEL

    return {
        "x": bx,
        "y": by,
        "offset_x_mm": float(dx),
        "offset_y_mm": float(-dy),
        "displacement_mm": float(np.hypot(dx, dy)),
        "template_error": float(error),
    }


# ============================================================
# 4. 부품별 불량 검사
# ============================================================

def inspect_slot(image, reference, slot):
    x, y, w, h = slot["bbox"]

    ref_crop = reference[y:y+h, x:x+w]
    cur_crop = image[y:y+h, x:x+w]

    mask = slot["mask"][y:y+h, x:x+w] > 0

    area = np.count_nonzero(mask)

    if area == 0:
        raise ValueError("부품 마스크가 비어 있습니다.")

    diff = difference_mask(ref_crop, cur_crop)

    changed = float(
        np.count_nonzero((diff > 0) & mask) / area
    )

    ref_green = float(
        np.count_nonzero(green_mask(ref_crop) & mask)
        / area
    )

    cur_green = float(
        np.count_nonzero(green_mask(cur_crop) & mask)
        / area
    )

    edges = edge_change(ref_crop, cur_crop, mask)

    location = find_component(
        image, reference, slot["bbox"]
    )

    template_found = (
        location["template_error"] <= TEMPLATE_MAX_ERROR
    )

    label = "normal"

    # 정상 위치에서 변화가 거의 없는 경우
    if changed < MIN_CHANGED_RATIO:
        label = "normal"

    # 유사한 부품이 다른 위치에서 발견된 경우
    elif (
        template_found
        and location["displacement_mm"]
        >= POSITION_THRESHOLD_MM
    ):
        label = "misaligned"

    # 기존 부품 위치에서 기판 표면이 노출된 경우
    elif (
        not template_found
        and cur_green >= MISSING_GREEN_RATIO
        and cur_green - ref_green >= MISSING_GREEN_INCREASE
    ):
        label = "missing"

    # 외형과 윤곽선 변화가 큰 경우
    elif (
        changed >= DAMAGE_CHANGED_RATIO
        and edges >= EDGE_CHANGE_THRESHOLD
        and template_found
    ):
        label = "broken"

    # 불량 원인을 구분할 수 없는 경우
    else:
        label = "unknown"

    return {
        "slot_id": slot["slot_id"],
        "component_class": slot["class"],
        "label": label,
        "bbox": [int(v) for v in slot["bbox"]],
        "changed_ratio": changed,
        "edge_change_ratio": edges,
        "reference_green_ratio": ref_green,
        "current_green_ratio": cur_green,
        **location,
    }


# ============================================================
# 5. 부품 외 영역의 이상 검출
# ============================================================

def inspect_remaining(image, reference, slots):
    diff = difference_mask(reference, image)

    excluded = np.zeros(diff.shape, dtype=np.uint8)

    margin = round(
        SEARCH_MARGIN_MM / TARGET_MM_PER_PIXEL
    )

    for slot in slots.values():
        x, y, w, h = slot["bbox"]

        x1 = max(0, x - margin)
        y1 = max(0, y - margin)
        x2 = min(diff.shape[1], x + w + margin)
        y2 = min(diff.shape[0], y + h + margin)

        excluded[y1:y2, x1:x2] = 1

    diff[excluded > 0] = 0

    # 기판 외부 배경 제외
    board = green_mask(reference).astype(np.uint8)

    board = cv2.morphologyEx(
        board,
        cv2.MORPH_CLOSE,
        np.ones((9, 9), dtype=np.uint8),
    )

    diff[board == 0] = 0

    count, _, stats, _ = cv2.connectedComponentsWithStats(
        diff, connectivity=8
    )

    regions = []

    for i in range(1, count):
        x, y, w, h, area = stats[i]

        if area < MIN_DEFECT_AREA_PX:
            continue

        regions.append({
            "label": "unknown",
            "bbox": [int(x), int(y), int(w), int(h)],
            "area_px": int(area),
            "projected_area_mm2": float(
                area * TARGET_MM_PER_PIXEL ** 2
            ),
        })

    return regions


# ============================================================
# 6. 검사 결과 시각화
# ============================================================

def draw_results(image, records, regions):
    output = image.copy()

    for item in records + regions:
        label = item["label"]

        if label == "normal":
            continue

        x, y, w, h = item["bbox"]
        color = BOX_COLORS[label]

        cv2.rectangle(
            output, (x, y), (x+w, y+h), color, 2
        )

        text = (
            f"{item.get('slot_id', '')} {label}"
        ).strip()

        cv2.putText(
            output, text,
            (x, max(12, y-5)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.4, color, 1,
        )

    return output


# ============================================================
# 7. OpenCV 검사 클래스
# ============================================================

class OpenCVInspector:

    def __init__(self):
        self.mode = "opencv_only"
        self.cfg = CFG

        self.reference = cv2.imread(
            str(CFG["reference_image"])
        )

        if self.reference is None:
            raise FileNotFoundError("정상 기준 이미지 없음")

        self.slots = load_reference_slots()

        print(f"[준비 완료] OpenCV | 부품 {len(self.slots)}개")

    def inspect(self, image, depth=None, K=None,
                verification=None):

        start = perf_counter()
        timings = {}

        try:
            # ① 이미지 정렬
            t = perf_counter()

            aligned = align_board(
                image, reference=self.reference
            )

            rgb = aligned["rgb"]

            timings["alignment_ms"] = (
                perf_counter() - t
            ) * 1000

            # ② 부품별 검사
            t = perf_counter()

            records = [
                inspect_slot(rgb, self.reference, slot)
                for slot in self.slots.values()
            ]

            timings["slot_inspection_ms"] = (
                perf_counter() - t
            ) * 1000

            # ③ 부품 외 영역 검사
            t = perf_counter()

            regions = inspect_remaining(
                rgb, self.reference, self.slots
            )

            timings["remaining_inspection_ms"] = (
                perf_counter() - t
            ) * 1000

            categories = sorted({
                item["label"] for item in records
                if item["label"] in (
                    "missing", "misaligned", "broken"
                )
            })

            unknown = (
                any(
                    item["label"] == "unknown"
                    for item in records
                )
                or bool(regions)
            )

            warnings = aligned["metadata"]["warnings"]

            if warnings or unknown:
                predicted = None
                team_label = None
                status = "recheck"

            elif categories:
                predicted = True
                status = "completed"

                team_label = (
                    config.TEAM_RESULT_CODES[categories[0]]
                    if len(categories) == 1 else None
                )

            else:
                predicted = False
                team_label = 0
                status = "completed"

            annotated = draw_results(
                rgb, records, regions
            )

            result = {
                "status": status,
                "predicted_defect": predicted,
                "defect_categories": categories,
                "team_label_candidate": team_label,
                "slot_results": records,
                "unknown_regions": regions,
                "alignment": aligned["metadata"],
                "yolo_executed": False,
                "requires_review": status == "recheck",
                "classification_requires_review": (
                    status == "recheck"
                ),
            }

        except Exception as error:
            result = {
                "status": "error",
                "predicted_defect": None,
                "defect_categories": [],
                "team_label_candidate": None,
                "requires_review": True,
                "classification_requires_review": True,
                "error": str(error),
            }

            annotated = (
                image.copy() if image is not None else None
            )

        total_ms = (perf_counter() - start) * 1000

        timings["total_ms"] = total_ms

        result.update({
            "mode": self.mode,
            "pcb_type": "pico_w",
            "timings": timings,
            "target_exceeded": (
                total_ms > config.INSPECTION_TARGET_SEC * 1000
            ),
            "deadline_exceeded": (
                total_ms > config.INSPECTION_DEADLINE_SEC * 1000
            ),
        })

        return result, annotated


# ============================================================
# 8. 검사 결과 저장 및 실행
# ============================================================

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", required=True)
    args = parser.parse_args()

    source = Path(args.source)

    if source.is_file():
        images = [source]

    else:
        # 일반 이미지 폴더 또는 RGB-D 샘플 폴더(capture/rgb.png)
        images = sorted(
            p for p in source.glob("*")
            if p.suffix.lower() in (
                ".png", ".jpg", ".jpeg", ".bmp"
            )
        ) + sorted(source.glob("*/capture/rgb.png"))

    if not images:
        raise RuntimeError("검사 이미지가 없습니다.")

    inspector = OpenCVInspector()

    timestamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    output = (
        CFG["result_dir"] / "opencv_only" / timestamp
    )

    output.mkdir(parents=True, exist_ok=False)

    for index, path in enumerate(images, start=1):
        image = cv2.imread(str(path))

        result, annotated = inspector.inspect(image)

        result["source"] = str(path)

        name = f"{index:05d}_{path.stem}"

        with open(
            output / f"{name}.json",
            "w", encoding="utf-8"
        ) as f:
            json.dump(
                result, f, indent=2,
                ensure_ascii=False,
                allow_nan=False,
            )

        if annotated is not None:
            cv2.imwrite(
                str(output / f"{name}_annotated.png"),
                annotated,
            )

        print(
            f"[{index}/{len(images)}] "
            f"{path.name} | "
            f"{result['status']} | "
            f"{result['defect_categories']} | "
            f"{result['timings']['total_ms']:.2f} ms"
        )

    print("검사 완료")
    print("저장 경로:", output)


if __name__ == "__main__":
    main()