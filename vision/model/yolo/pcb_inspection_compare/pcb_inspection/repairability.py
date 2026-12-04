# ============================================================
# TODO: 실제 환경 확정 후 확인할 항목
# 1. 부품별 교체 가능 여부
# 2. 패드 및 내부 회로 손상 확인 방법
# 3. PCB 기판 손상에 따른 수리 가능 조건
# 4. 수리 비용 및 경제성 판단 기준
# 5. 실제 실험을 통한 폐기 기준 검증
# 6. 최종 내부 판정과 ROS2 결과 코드 연결
#
# 주의: IPC-7711/7721D를 참고한 프로젝트 자체 판정
# ============================================================

from copy import deepcopy

import config
from ipc_acceptability import load_thresholds, score_to_grade


FINAL_CODES = config.FINAL_RESULT_CODES

GEOMETRY_TYPES = {
    "displacement_mm": "position_offset",
    "rotation_deg": "rotation",
    "height_change_mm": "component_lift",
    "tilt_deg": "component_tilt",
}


# ============================================================
# 1. 불량 종류 확인
# ============================================================

def get_defect_types(observation, thresholds):
    category = observation["category"]

    if category == "missing":
        return ["missing"]

    if category == "broken":
        return ["component_damage"]

    if observation["type"] == "board_warp":
        return ["board_warp"]

    types = []

    scores = observation.get(
        "evaluation", {}
    ).get("measurement_scores", {})

    for key, score in scores.items():
        if score_to_grade(score, thresholds) != "defect":
            continue

        defect_type = GEOMETRY_TYPES.get(key)

        if defect_type:
            # 높이 감소를 들뜸으로 해석하지 않음
            if key == "height_change_mm":
                change = observation["measurements"].get(key)

                if change is None or change <= 0:
                    types.append("unknown_geometry")
                    continue

            types.append(defect_type)

        else:
            types.append("unknown_geometry")

    return types or ["unknown_geometry"]


# ============================================================
# 2. 확인된 검사 증거 검증
# ============================================================

def verified_evidence(record):
    if not isinstance(record, dict):
        return {}

    if record.get("verified") is not True:
        return {}

    if not record.get("source"):
        return {}

    return record


# ============================================================
# 3. 수리 가능 조건 확인
# ============================================================

def check_repair_conditions(evidence, thresholds):
    evidence = verified_evidence(evidence)

    required = thresholds["repairability"][
        "required_verification"
    ]

    unknown = []
    failed = []

    for key, expected in required.items():
        actual = evidence.get(key)

        if actual is None:
            unknown.append(key)

        elif actual is not expected:
            failed.append(key)

    if failed:
        return False, [
            f"repair_condition_failed:{key}"
            for key in failed
        ]

    if unknown:
        return None, [
            f"repair_condition_unverified:{key}"
            for key in unknown
        ]

    return True, []


# ============================================================
# 4. 수리 불가능 조건 확인
# ============================================================

def check_non_repairable(analysis, verification, thresholds):
    rules = thresholds["repairability"]["non_repairable"]

    reasons = []

    evidence_records = [
        verified_evidence(verification.get("board"))
    ]

    evidence_records.extend(
        verified_evidence(record)
        for record in verification.get(
            "observations", {}
        ).values()
    )

    # 실제로 확인된 손상 정보만 사용
    for key, enabled in rules.items():

        if not key.startswith("confirmed_"):
            continue

        if enabled is True and any(
            record.get(key) is True
            for record in evidence_records
        ):
            reasons.append(key)

    # 숫자 기반 폐기 기준은 검증 이후에만 사용
    numeric_enabled = (
        rules.get("enable_numeric_scrap_rules") is True
        and thresholds.get("validated") is True
    )

    if numeric_enabled:
        observations = analysis.get(
            "graded_observations", []
        )

        missing_count = 0

        for observation in observations:
            evaluation = observation["evaluation"]

            if (
                evaluation["grade"] != "defect"
                or evaluation.get("requires_review")
            ):
                continue

            if (
                observation["category"] == "missing"
                and observation["status"] == "cross_checked"
            ):
                missing_count += 1

            if observation["type"] != "board_warp":
                continue

            measurements = observation["measurements"]

            for key in (
                "bow_length_pct",
                "bow_width_pct",
                "twist_pct",
            ):
                value = measurements.get(key)
                limit = rules.get(f"{key}_min")

                if (
                    value is not None
                    and limit is not None
                    and value >= limit
                ):
                    reasons.append(f"scrap_limit:{key}")

        limit = rules.get("missing_component_count_min")

        if limit is not None and missing_count >= limit:
            reasons.append("excessive_missing_components")

    return list(dict.fromkeys(reasons))


# ============================================================
# 5. 개별 불량의 수리 가능성 판정
# ============================================================

def evaluate_defect(observation, evidence, thresholds):
    defect_types = get_defect_types(
        observation, thresholds
    )

    allowed = thresholds["repairability"][
        "repairable_candidates"
    ]

    unsupported = [
        name for name in defect_types
        if name not in allowed
    ]

    if unsupported:
        return {
            "slot_id": observation.get("slot_id"),
            "defect_types": defect_types,
            "repairable": None,
            "reasons": [
                f"unsupported_repair_type:{name}"
                for name in unsupported
            ],
        }

    repairable, reasons = check_repair_conditions(
        evidence, thresholds
    )

    return {
        "slot_id": observation.get("slot_id"),
        "defect_types": defect_types,
        "repairable": repairable,
        "reasons": reasons,
    }


# ============================================================
# 6. 최종 PCB 분류
# ============================================================

def evaluate_repairability(
    analysis,
    verification=None,
    thresholds=None,
):
    thresholds = thresholds or load_thresholds()
    verification = verification or {}

    result = deepcopy(analysis)

    ipc_grade = result.get("ipc_grade", "unknown")

    provisional_grade = result.get(
        "provisional_grade", "unknown"
    )

    review_reasons = list(
        result.get("review_reasons", [])
    )

    observations = result.get("graded_observations", [])

    defect_results = []

    # 실제 불량으로 판정된 항목별 수리 조건 확인
    for index, observation in enumerate(observations):

        if observation["evaluation"]["grade"] != "defect":
            continue

        evidence = verification.get(
            "observations", {}
        ).get(str(index), {})

        evaluation = evaluate_defect(
            observation, evidence, thresholds
        )

        evaluation["observation_index"] = index

        defect_results.append(evaluation)

    # 프로젝트 자체 수리 불가 조건 확인
    scrap_reasons = check_non_repairable(
        result, verification, thresholds
    )

    # --------------------------------------------------------
    # 임시 수리 가능성 판단
    # --------------------------------------------------------

    if scrap_reasons:
        provisional = "non_repairable"

    elif provisional_grade == "acceptable":
        provisional = "normal"

    elif provisional_grade == "process_indicator":
        provisional = "recheck"
        review_reasons.append("process_indicator")

    elif provisional_grade == "defect":

        if defect_results and all(
            item["repairable"] is True
            for item in defect_results
        ):
            provisional = "repairable"

        else:
            provisional = "recheck"

            for item in defect_results:
                name = item["slot_id"] or "board"

                review_reasons.extend(
                    f"{name}: {reason}"
                    for reason in item["reasons"]
                )

            review_reasons.append(
                "repairability_not_confirmed"
            )

    else:
        provisional = "recheck"
        review_reasons.append("unknown_acceptability")

    # --------------------------------------------------------
    # 최종 확정 판정
    # --------------------------------------------------------

    validated = (
        thresholds.get("validated") is True
        and result.get("thresholds_validated") is True
    )

    if not validated:
        review_reasons.append("thresholds_not_validated")

    if ipc_grade == "unknown":
        review_reasons.append("acceptability_unknown")

    if provisional in ("repairable", "non_repairable"):
        if ipc_grade != "defect":
            review_reasons.append("defect_grade_not_confirmed")

    if provisional == "normal" and ipc_grade != "acceptable":
        review_reasons.append("acceptable_grade_not_confirmed")

    if review_reasons or result.get("requires_review"):
        final_status = "recheck"

    else:
        final_status = provisional

    result.update({
        "repairability": final_status,
        "provisional_repairability": provisional,
        "final_code": FINAL_CODES[final_status],
        "requires_review": final_status == "recheck",
        "review_reasons": list(dict.fromkeys(review_reasons)),
        "repair_details": defect_results,
        "scrap_reasons": scrap_reasons,
        "repair_reference_standard": thresholds[
            "standards"
        ]["repair"],
        "official_ipc_compliance": False,
    })

    return result