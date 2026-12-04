# ============================================================
# TODO: 실제 실험 후 확인할 항목
# 1. IPC 제품 등급 및 부품별 허용 기준
# 2. 심각도 점수 및 등급 구간 검증
# 3. 부품별 중요도 검증
# 4. 파손 면적 및 균열 길이 측정 정확도
# 5. 측정 불가능한 항목의 재검사 조건
# 6. PatchCore 미지 이상 판단 기준
# 7. PatchCore 이상 영역과 확인된 불량 영역의 위치 비교
#    (현재는 PCB / 부품 단위로만 "설명된 이상" 여부를 판단)
#
# 주의: IPC 공식 인증 판정 프로그램이 아님
# ============================================================

from copy import deepcopy

import numpy as np
import yaml

import config


GRADE_CODES = config.IPC_ACCEPTABILITY_CODES

GRADE_ORDER = {
    "acceptable": 0,
    "process_indicator": 1,
    "defect": 2,
}

GEOMETRY_KEYS = (
    "displacement_mm",
    "rotation_deg",
    "height_change_mm",
    "tilt_deg",
    "projected_area_change_pct",
)

BOARD_KEYS = (
    "bow_length_pct",
    "bow_width_pct",
    "twist_pct",
)


# ============================================================
# 1. 판정 설정 불러오기
# ============================================================

def load_thresholds(path=None):
    path = path or config.THRESHOLDS_PATH

    with open(path, encoding="utf-8") as f:
        thresholds = yaml.safe_load(f)

    if thresholds["pcb_type"] != "pico_w":
        raise ValueError("PCB 설정 불일치")

    for name, rule in thresholds["measurements"].items():
        x_ok = rule.get("x_ok")
        x_ng = rule.get("x_ng")

        if x_ok is None and x_ng is None:
            continue

        if (
            x_ok is None
            or x_ng is None
            or not np.isfinite(x_ok)
            or not np.isfinite(x_ng)
            or x_ok < 0
            or x_ng <= x_ok
        ):
            raise ValueError(f"잘못된 판정 기준: {name}")

    return thresholds


# ============================================================
# 2. 심각도 점수 계산
# ============================================================

def calculate_score(value, rule):
    if value is None or rule is None:
        return None

    x_ok = rule.get("x_ok")
    x_ng = rule.get("x_ng")

    if x_ok is None or x_ng is None:
        return None

    value = float(value)

    if not np.isfinite(value):
        return None

    # 높이 감소 역시 형상 이상 후보이므로 절댓값 사용
    value = abs(value)

    score = (value - x_ok) / (x_ng - x_ok)

    return float(np.clip(score, 0, 1) * 100)


def score_to_grade(score, thresholds):
    if score is None:
        return "unknown"

    grading = thresholds["grading"]

    for grade in ("acceptable", "process_indicator", "defect"):
        rule = grading[grade]

        lower = rule["min_inclusive"]

        if "max_exclusive" in rule:
            if lower <= score < rule["max_exclusive"]:
                return grade

        elif lower <= score <= rule["max_inclusive"]:
            return grade

    return "unknown"


def measurement_scores(measurements, keys, thresholds,
                       not_applicable=()):
    scores = {}
    unavailable = []

    for key in keys:
        # 측정이 필요 없는 항목 (예: 원형 부품 회전)
        if key in not_applicable:
            continue

        rule = thresholds["measurements"].get(key)

        if rule is None:
            continue

        # 비활성화된 측정 기준은 제외
        if rule.get("x_ok") is None:
            continue

        score = calculate_score(
            measurements.get(key), rule
        )

        scores[key] = score

        if score is None:
            unavailable.append(key)

    return scores, unavailable


# ============================================================
# 3. 부품 누락 판정
# ============================================================

def grade_missing(observation, thresholds):
    confirmed = (
        observation["status"] == "cross_checked"
        and observation.get("evidence", {}).get(
            "depth_supports_missing"
        ) is True
    )

    importance = thresholds["component_importance"]

    weight = importance.get(
        observation["component_class"],
        importance["default"],
    )

    if not confirmed:
        return {
            "score": None,
            "grade": "unknown",
            "reason": "missing_not_confirmed",
            "requires_review": True,
        }

    score = float(np.clip(weight, 0, 100))
    grade = score_to_grade(score, thresholds)

    # 누락이 확인되면 중요도가 낮아도 정상 처리하지 않음
    if thresholds["scoring"]["missing"][
        "confirmed_missing_is_defect"
    ]:
        grade = "defect"

    return {
        "score": score,
        "grade": grade,
        "reason": "missing_cross_checked",
        "requires_review": False,
    }


# ============================================================
# 4. 부품 조립불량 및 기판 휨 판정
# ============================================================

def grade_geometry(observation, thresholds):
    measurements = observation.get("measurements", {})
    board_warp = observation["type"] == "board_warp"

    keys = BOARD_KEYS if board_warp else GEOMETRY_KEYS

    scores, unavailable = measurement_scores(
        measurements, keys, thresholds,
        observation.get("not_applicable", ()),
    )

    valid = [
        score for score in scores.values()
        if score is not None
    ]

    score = max(valid) if valid else None

    grade = score_to_grade(score, thresholds)

    confidence = observation.get("confidence")
    min_conf = thresholds["recheck"][
        "min_detection_confidence"
    ]

    reasons = []

    if observation["status"] != "measured":
        reasons.append("measurement_uncertain")

    if confidence is not None and confidence < min_conf:
        reasons.append("low_detection_confidence")

    # 측정 누락 사유: 점수 계산 방식이 max이므로
    # 이미 불량(defect)으로 확인된 경우 누락 항목이 결과를 바꾸지 못함
    missing_reasons = []

    if not board_warp:
        if observation.get("depth_status") != "measured":
            missing_reasons.append("component_depth_unavailable")

        coverage = measurements.get("depth_coverage")

        if (
            coverage is None
            or coverage < thresholds["recheck"][
                "min_depth_coverage"
            ]
        ):
            missing_reasons.append("insufficient_depth_coverage")

    if unavailable and thresholds["recheck"][
        "required_measurement_unavailable"
    ]:
        missing_reasons.extend(
            f"unavailable:{key}" for key in unavailable
        )

    if grade != "defect":
        reasons.extend(missing_reasons)

    # 신뢰도가 낮은 측정 결과는 확정 판정하지 않음
    if reasons:
        grade = "unknown"

    return {
        "score": score,
        "grade": grade,
        "measurement_scores": scores,
        "unavailable_measurements": unavailable,
        "incomplete_measurements": missing_reasons,
        "review_reasons": reasons,
        "requires_review": bool(reasons) or score is None,
    }


# ============================================================
# 5. 파손 판정
# ============================================================

def grade_damage(observation, thresholds):
    measurements = observation.get("measurements", {})

    weights = thresholds["scoring"]["broken"]["weights"]

    keys = ["damage_ratio_pct", "projected_area_change_pct"]

    if observation["type"] == "crack":
        keys.append("crack_length_mm")

    scores, unavailable = measurement_scores(
        measurements, keys, thresholds
    )

    total = 0.0
    weight_sum = 0.0

    for key, score in scores.items():
        if score is None:
            continue

        weight = weights.get(key, 0)

        total += score * weight
        weight_sum += weight

    score = total / weight_sum if weight_sum > 0 else None

    grade = score_to_grade(score, thresholds)
    reasons = []

    confidence = observation.get("confidence")

    if (
        confidence is None
        or confidence < thresholds["recheck"][
            "min_detection_confidence"
        ]
    ):
        reasons.append("low_damage_confidence")

    # 작은 파손이라도 면적만으로 정상 판정하지 않음
    if grade in ("acceptable", "process_indicator"):
        reasons.append("damage_requires_verification")
        reasons.extend(
            f"unavailable:{key}" for key in unavailable
        )

    if score is None:
        reasons.append("damage_score_unavailable")

    # 내부 회로, 패드 및 기판 손상 여부는 "불량인지"가 아니라
    # "수리 가능한지"에 필요한 정보이므로 repairability.py에서 확인
    repair_unverified = [
        key for key in (
            "board_damage", "pad_damage", "circuit_damage"
        )
        if observation.get(key) is None
    ]

    if reasons:
        grade = "unknown"

    return {
        "score": score,
        "grade": grade,
        "measurement_scores": scores,
        "unavailable_measurements": unavailable,
        "repair_unverified": repair_unverified,
        "review_reasons": reasons,
        "requires_review": bool(reasons) or score is None,
    }


# ============================================================
# 6. PatchCore 미지 이상 분석
# ============================================================

def check_anomalies(analysis, thresholds, graded=()):
    reasons = []

    patchcore = analysis.get("patchcore", {})

    results = [
        patchcore.get("global", {})
    ] + patchcore.get("slots", [])

    # 확인된 불량(defect)이 있는 PCB / 부품의 이상은
    # 그 불량으로 설명되는 것으로 본다.
    defect_items = [
        item for item in graded
        if item["evaluation"]["grade"] == "defect"
    ]

    defect_slots = {
        item.get("slot_id") for item in defect_items
    }

    for result in results:
        scope = result.get("scope", "global")
        slot_id = result.get("slot_id")
        name = slot_id or scope

        if result.get("is_anomaly") is True:
            explained = (
                slot_id in defect_slots
                if scope == "slot"
                else bool(defect_items)
            )

            result["unexplained"] = not explained

            if explained:
                continue

            if thresholds["scoring"]["anomaly"][
                "unexplained_anomaly_requires_review"
            ]:
                # 확인된 불량으로 설명되지 않는 이상
                reasons.append(f"{name}: unexplained_anomaly")

        elif result.get("is_anomaly") is None:
            reasons.append(f"{name}: patchcore_unavailable")

    return reasons


# ============================================================
# 7. 전체 불량 심각도 및 등급 산출
# ============================================================

def evaluate_acceptability(analysis, thresholds=None):
    thresholds = thresholds or load_thresholds()

    result = deepcopy(analysis)

    graded = []
    review_reasons = list(
        result.get("review_reasons", [])
    )

    category_scores = {
        "missing": [],
        "misaligned": [],
        "broken": [],
    }

    for observation in result["observations"]:
        category = observation["category"]

        if category == "missing":
            evaluation = grade_missing(
                observation, thresholds
            )

        elif category == "misaligned":
            evaluation = grade_geometry(
                observation, thresholds
            )

        elif category == "broken":
            evaluation = grade_damage(
                observation, thresholds
            )

        else:
            continue

        item = {
            **observation,
            "evaluation": evaluation,
        }

        graded.append(item)

        score = evaluation["score"]

        if score is not None:
            category_scores[category].append(score)

        if evaluation["requires_review"]:
            name = (
                observation.get("slot_id")
                or observation["type"]
            )

            reasons = evaluation.get("review_reasons")

            if not reasons:
                reasons = [
                    evaluation.get("reason", "unknown")
                ]

            review_reasons.extend(
                f"{name}: {reason}" for reason in reasons
            )

    # 누락은 부품 중요도 점수의 합산값 사용
    # 조립불량 및 파손은 가장 심각한 부품 기준
    severity_scores = {
        "missing": (
            min(100.0, sum(category_scores["missing"]))
            if category_scores["missing"] else None
        ),
        "misaligned": (
            max(category_scores["misaligned"])
            if category_scores["misaligned"] else None
        ),
        "broken": (
            max(category_scores["broken"])
            if category_scores["broken"] else None
        ),
    }

    known_grades = [
        item["evaluation"]["grade"]
        for item in graded
        if item["evaluation"]["grade"] in GRADE_ORDER
    ]

    provisional_grade = (
        max(known_grades, key=lambda g: GRADE_ORDER[g])
        if known_grades else "unknown"
    )

    review_reasons.extend(
        check_anomalies(result, thresholds, graded)
    )

    if any(
        item["evaluation"]["grade"] == "unknown"
        for item in graded
    ):
        review_reasons.append("unknown_observation_exists")

    # 검증되지 않은 프로젝트 기준으로 확정 판정하지 않음
    validated = thresholds.get("validated") is True

    if not validated:
        review_reasons.append("thresholds_not_validated")
        final_grade = "unknown"

    elif provisional_grade == "defect":
        # 확인된 불량은 유지하되 추가 검토 가능
        final_grade = "defect"

    elif review_reasons:
        final_grade = "unknown"

    else:
        final_grade = provisional_grade

    result.update({
        "graded_observations": graded,
        "severity_scores": severity_scores,
        "provisional_grade": provisional_grade,
        "ipc_grade": final_grade,
        "ipc_grade_code": GRADE_CODES[final_grade],
        "thresholds_validated": validated,
        "official_ipc_compliance": False,
        "reference_standard": thresholds["standards"][
            "acceptability"
        ],
        "product_class": thresholds["standards"][
            "product_class"
        ],
        "requires_review": bool(review_reasons),
        "review_reasons": list(dict.fromkeys(review_reasons)),
    })

    return result