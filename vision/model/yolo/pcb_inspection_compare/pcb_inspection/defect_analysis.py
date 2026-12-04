# ============================================================
# TODO: 실제 환경 확정 후 확인할 항목
# 1. 누락 부품의 RGB 및 Depth 교차 검증 정확도
# 2. 파손 마스크와 실제 파손 면적의 차이
# 3. 부품별 회전 및 높이 측정 신뢰도
# 4. PatchCore 이상 점수와 실제 불량의 관계
# 5. IPC 참고 불량 판정 기준 및 심각도 가중치
# 6. 측정 불가능한 항목의 재검사 기준
# 7. 낮은 신뢰도 YOLO 검출(YOLO_LOW_CONF) 기준 검증
# ============================================================

import cv2
import numpy as np

import config
from align import TARGET_MM_PER_PIXEL

CFG = config.get_pcb_config("pico_w")
BOARD_WIDTH, BOARD_LENGTH, _ = CFG["board_size_mm"]
BOARD_AREA_MM2 = BOARD_WIDTH * BOARD_LENGTH


# ============================================================
# 1. 측정값 유효성 확인
# ============================================================

def safe_float(value):
    if value is None:
        return None

    try:
        value = float(value)
        return value if np.isfinite(value) else None

    except (TypeError, ValueError):
        return None


def get_measurements(data, keys):
    return {
        key: safe_float(data.get(key))
        for key in keys
    }


# ============================================================
# 2. 부품 누락 분석
# ============================================================

def analyze_missing(slot, depth_check):
    depth_status = depth_check.get("status", "unknown")

    # 같은 위치에 낮은 신뢰도 검출이 있으면 YOLO 미검출 가능성
    weak_detection = slot.get("low_confidence_match") is True

    # YOLO 미검출 + Depth에서 기판 표면 확인
    supported = (
        depth_status == "supports_missing"
        and not weak_detection
    )

    return {
        "category": "missing",
        "type": "missing",
        "slot_id": slot["slot_id"],
        "component_class": slot["class"],
        "status": (
            "cross_checked" if supported else "uncertain"
        ),
        "confidence": None,
        "measurements": {
            "surface_ratio": safe_float(
                depth_check.get("surface_ratio")
            ),
            "depth_coverage": safe_float(
                depth_check.get("depth_coverage")
            ),
        },
        "evidence": {
            "yolo_not_detected": True,
            "yolo_low_confidence_match": weak_detection,
            "yolo_low_confidence_max": safe_float(
                slot.get("low_confidence_max")
            ),
            "depth_supports_missing": (
                depth_status == "supports_missing"
            ),
            "depth_status": depth_status,
        },
    }


# ============================================================
# 3. 부품 조립 상태 분석
# ============================================================

def analyze_assembly(slot, depth_result):
    measurements = get_measurements(slot, (
        "offset_x_mm",
        "offset_y_mm",
        "displacement_mm",
        "rotation_deg",
        "axis_rotation_deg",
        "projected_area_ratio",
        "projected_area_change_pct",
        "mask_iou",
    ))

    measurements.update(
        get_measurements(depth_result, (
            "measured_top_height_mm",
            "reference_top_height_mm",
            "height_change_mm",
            "tilt_deg",
            "plane_rmse_mm",
            "depth_coverage",
        ))
    )

    # 측정이 필요 없는 항목 (예: 원형 부품의 회전)
    not_applicable = []

    if slot.get("rotation_status") == "not_applicable":
        not_applicable.append("rotation_deg")

    return {
        "category": "misaligned",
        "type": "component_geometry",
        "slot_id": slot["slot_id"],
        "component_class": slot["class"],
        "status": (
            "measured"
            if slot["status"] == "matched"
            else "uncertain"
        ),
        "confidence": safe_float(slot.get("confidence")),
        "low_iou": slot.get("low_iou"),
        "rotation_status": slot.get("rotation_status"),
        "not_applicable": not_applicable,
        "measurements": measurements,
        "depth_status": depth_result.get(
            "status", "unavailable"
        ),
        "tilt_reference": depth_result.get("tilt_reference"),
    }


# ============================================================
# 4. 파손 영역 분석
# ============================================================

def analyze_damage(detections):
    results = []

    for detection in detections:
        mask = np.asarray(detection["mask"]) > 0
        area_px = int(np.count_nonzero(mask))

        # 기준 평면에서의 투영 면적 근사값
        area_mm2 = area_px * TARGET_MM_PER_PIXEL ** 2
        area_ratio = area_mm2 / BOARD_AREA_MM2

        # 균열 길이 근사값: 최소 외접 사각형의 긴 변
        # (휘어진 균열은 실제보다 짧게 측정됨 → 실험 검증 필요)
        crack_length = None

        if detection["class"] == "crack" and area_px > 0:
            ys, xs = np.nonzero(mask)
            points = np.column_stack([xs, ys]).astype(np.float32)
            (_, _), (w, h), _ = cv2.minAreaRect(points)
            crack_length = float(max(w, h) * TARGET_MM_PER_PIXEL)

        results.append({
            "category": "broken",
            "type": detection["class"],
            "slot_id": None,
            "status": "detected",
            "confidence": safe_float(detection.get("conf")),
            "measurements": {
                "damage_area_px": area_px,
                "projected_damage_area_mm2": float(area_mm2),
                "damage_ratio_pct": float(area_ratio * 100),
                "crack_length_mm": crack_length,
            },
            "crack_length_method": (
                "min_area_rect_long_side"
                if crack_length is not None else None
            ),
            # 영상만으로 내부 회로 및 패드 손상 확정 불가
            "board_damage": None,
            "pad_damage": None,
            "circuit_damage": None,
        })

    return results


# ============================================================
# 5. PCB 기판 휨 분석
# ============================================================

def analyze_board(depth_results):
    board = depth_results.get("board") or {}
    warp = board.get("warp")

    if warp is None:
        return {
            "category": "misaligned",
            "type": "board_warp",
            "status": "unavailable",
            "measurements": {},
        }

    return {
        "category": "misaligned",
        "type": "board_warp",
        "status": "measured",
        "measurements": get_measurements(warp, (
            "bow_width_mm",
            "bow_length_mm",
            "bow_width_pct",
            "bow_length_pct",
            "twist_pct",
        )),
        "method": warp.get("method"),
    }


# ============================================================
# 6. PatchCore 이상 탐지 결과 분석
# ============================================================

def analyze_anomaly(result, scope, slot_id=None):
    result = result or {}

    score = safe_float(result.get("score"))
    threshold = safe_float(result.get("threshold"))

    if score is None or threshold is None:
        status = "unavailable"
        anomaly = None

    else:
        anomaly = score >= threshold
        status = "anomaly" if anomaly else "normal"

    return {
        "category": "anomaly",
        "type": "patchcore",
        "scope": scope,
        "slot_id": slot_id,
        "status": status,
        "score": score,
        "threshold": threshold,
        "is_anomaly": anomaly,
        # 다른 검사 결과로 설명되는지는 이후 판단
        "unexplained": None,
    }


# ============================================================
# 7. 전체 검사 결과 통합
# ============================================================

def analyze_defects(
    slot_results,
    depth_results=None,
    patchcore_results=None,
    alignment_metadata=None,
):
    depth_results = depth_results or {}
    patchcore_results = patchcore_results or {}
    alignment_metadata = alignment_metadata or {}

    observations = []
    review_reasons = []

    depth_components = depth_results.get("components", {})
    missing_checks = depth_results.get("missing_checks", {})

    # 부품별 검사 결과
    for slot_id, slot in slot_results["slots"].items():

        if slot["status"] == "missing_candidate":
            result = analyze_missing(
                slot, missing_checks.get(slot_id, {})
            )

            if result["status"] == "uncertain":
                review_reasons.append(
                    f"{slot_id}: 누락 여부 미확정"
                )

        else:
            result = analyze_assembly(
                slot, depth_components.get(slot_id, {})
            )

            if result["status"] == "uncertain":
                review_reasons.append(
                    f"{slot_id}: 부품 매칭 불확실"
                )

        observations.append(result)

    # 파손 영역
    observations.extend(
        analyze_damage(
            slot_results.get("damage_detections", [])
        )
    )

    # 기판 휨
    board = analyze_board(depth_results)
    observations.append(board)

    if board["status"] == "unavailable":
        review_reasons.append("기판 휨 측정 불가")

    # PCB 전체 PatchCore
    global_anomaly = analyze_anomaly(
        patchcore_results.get("global"),
        scope="global",
    )

    # 부품별 PatchCore
    slot_anomalies = [
        analyze_anomaly(result, "slot", slot_id)
        for slot_id, result in
        patchcore_results.get("slots", {}).items()
    ]

    # 매칭되지 않은 부품은 이물 또는 위치 이탈 후보
    unmatched = slot_results.get("unmatched_detections", [])

    if unmatched:
        review_reasons.append("매칭되지 않은 부품 존재")

    if depth_results.get("status") != "measured":
        review_reasons.append("Depth 검사 불완전")

    if not alignment_metadata:
        review_reasons.append("정렬 검증 정보 없음")

    for warning in alignment_metadata.get("warnings", []):
        review_reasons.append(f"이미지 정렬: {warning}")

    if global_anomaly["status"] == "unavailable":
        review_reasons.append("전체 PatchCore 검사 정보 없음")

    return {
        "pcb_type": "pico_w",
        "observations": observations,
        "patchcore": {
            "global": global_anomaly,
            "slots": slot_anomalies,
        },
        "unmatched_count": len(unmatched),
        "review_reasons": review_reasons,
        "requires_review": bool(review_reasons),

        # 다음 판정 모듈에서 결정
        "severity_scores": None,
        "ipc_grade": None,
        "repairability": None,
        "final_code": None,
    }