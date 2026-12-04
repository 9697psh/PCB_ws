"""[3]~[5] 심각도 점수 → 등급 → 처분 (ROS·모델 없는 순수 함수. 단위 시험: tests/test_scoring.py)

불량 하나 = dict
    type      : missing / offset / rotation / lift / wrong_part / assembly_unmeasured / warp /
                break / crack / anomaly
    category  : missing / break / assembly / anomaly          (type 에서 자동으로 정해진다)
    meas      : 측정값 dict (단위가 이름에 붙는다: _mm, _deg, _pct, _ratio)
    comp_class: A / B / C / None   (누락에만 쓰는 부품 중요도 등급)
    location  : through_edge / on_component / bare   (파손에만 쓰는 위치)
    conf      : 이 불량이 진짜일 신뢰도 0~1
    source    : yolo / depth / rgb_area / patchcore ...

설계 문서 6~8 장 그대로. 숫자는 모두 thresholds.yaml.
"""
from __future__ import annotations

CATEGORY_OF_TYPE = {
    "missing": "missing",
    "break": "break", "crack": "break",
    "offset": "assembly", "rotation": "assembly", "lift": "assembly", "wrong_part": "assembly",
    "assembly_unmeasured": "assembly", "warp": "assembly",
    "anomaly": "anomaly",
}
ACTION_OF_TYPE = {                     # 불량 → 수리 행동 (IPC-7711/7721: rework / repair 개념)
    "offset": "reflow", "rotation": "reflow", "lift": "reflow", "assembly_unmeasured": "reflow",
    "wrong_part": "replace_part",
    "break": "board_patch", "crack": "board_patch",
    "warp": None,                      # 펴는 절차 없음 → 거부권으로만 처리
    "anomaly": None,
}
PLACE_ACTION = {"A": "place_ic", "B": "place_part", "C": "place_passive"}


def ramp(x, ok_ng):
    """측정값 → 0~100 점. x_ok 이하 0, x_ng 이상 100, 사이는 직선"""
    x_ok, x_ng = ok_ng
    if x is None:
        return 0.0
    return 100.0 * min(1.0, max(0.0, (float(x) - x_ok) / (x_ng - x_ok)))


def score_defect(d, cfg):
    """불량 하나에 category, score(0~100), action 을 채운다"""
    t, m = d["type"], d.get("meas", {})
    meas = cfg["measure"]
    d["category"] = CATEGORY_OF_TYPE[t]
    if t == "missing":
        cls = d.get("comp_class") or "A"                       # 모르면 보수적으로 핵심 부품
        s = 100.0 * cfg["component_weight"][cls]
        d["action"] = PLACE_ACTION[cls]
    elif t in ("break", "crack"):
        if d.get("unmeasured"):                                # 검출은 됐지만 크기를 못 잼 (RGB 모드 균열 등)
            s = 100.0
        else:                                                  # 가중 평균이 아니라 max: 긴 균열이 작은 면적에 희석되지 않게
            s = max(ramp(m.get("damage_area_ratio"), meas["damage_area_ratio"]),
                    ramp(m.get("crack_length_mm"), meas["crack_length_mm"]),
                    ramp(m.get("board_area_loss"), meas["board_area_loss"]))
        s *= cfg["location_weight"][d.get("location", "bare")]
        d["action"] = ACTION_OF_TYPE[t]
    elif t == "offset":
        s = ramp(m.get("offset_mm"), meas["offset_mm"])
        d["action"] = ACTION_OF_TYPE[t]
    elif t == "rotation":
        s = ramp(m.get("rotation_deg"), meas["rotation_deg"])
        d["action"] = ACTION_OF_TYPE[t]
    elif t == "lift":
        s = max(ramp(m.get("lift_mm"), meas["lift_mm"]), ramp(m.get("tilt_deg"), meas["tilt_deg"]))
        d["action"] = ACTION_OF_TYPE[t]
    elif t == "warp":
        s = max(ramp(m.get("bow_len_pct"), meas["bow_pct"]), ramp(m.get("bow_wid_pct"), meas["bow_pct"]),
                ramp(m.get("twist_pct"), meas["twist_pct"]))
        d["action"] = None
    elif t in ("wrong_part", "assembly_unmeasured"):
        s = 100.0                                              # 검출 = 불량. 크기는 잴 수 없어 conf 로만 신뢰도 표시
        d["action"] = ACTION_OF_TYPE[t]
    elif t == "anomaly":
        s_rgb = m.get("s_rgb", 0.0)
        s = 100.0 * min(1.0, max(0.0, (s_rgb - 1.0) / (cfg["gate"]["s_rgb_ng"] - 1.0)))
        d["action"] = None
    else:
        raise ValueError(f"모르는 불량 종류: {t}")
    d["score"] = round(min(100.0, s), 1)
    return d


def category_scores(defects):
    out = {"missing": 0.0, "break": 0.0, "assembly": 0.0, "anomaly": 0.0}
    for d in defects:
        c = d["category"]
        if c == "missing":                                     # 누락은 합 (여러 개 빠지면 커진다)
            out[c] = min(100.0, out[c] + d["score"])
        else:
            out[c] = max(out[c], d["score"])
    return {k: round(v, 1) for k, v in out.items()}


def grade_of(scores, cfg):
    worst = max(scores["missing"], scores["break"], scores["assembly"])
    g = cfg["grade"]
    if worst > g["indicator_max"]:
        return "DEFECT"
    if worst > g["acceptable_max"] or scores["anomaly"] > g["acceptable_max"]:
        return "PROCESS_INDICATOR"                             # 미지 이상만 있어도 공정 로그는 남긴다
    return "ACCEPTABLE"


def vetoes(defects, cfg):
    """거부권: 걸린 이유 목록 (비어 있으면 거부권 없음)"""
    v, out = cfg["repair"]["veto"], []
    grade_floor = cfg["grade"]["indicator_max"]
    serious = [d for d in defects if d["score"] > grade_floor]  # 불량 수준인 것만 거부권 대상
    n_missing = sum(1 for d in defects if d["category"] == "missing")
    if n_missing >= v["missing_count"]:
        out.append(f"누락 {n_missing} 개 (≥ {v['missing_count']})")
    for d in serious:
        m = d.get("meas", {})
        if d["category"] == "break":
            if v["break_through_edge"] and d.get("location") == "through_edge":
                out.append("기판 손상이 가장자리 관통")
            elif v["break_on_component"] and d.get("location") == "on_component":
                out.append("기판 손상이 부품 영역에 걸림")
            if (m.get("board_area_loss") or 0) >= v["break_area_loss"]:
                out.append(f"보드 면적 손실 {m['board_area_loss'] * 100:.1f} % (≥ {v['break_area_loss'] * 100:.0f} %)")
        if d["type"] == "warp":
            worst = max(m.get("bow_len_pct") or 0, m.get("bow_wid_pct") or 0, m.get("twist_pct") or 0)
            if worst >= v["warp_pct"]:
                out.append(f"보드 휨·비틀림 {worst:.2f} % (≥ {v['warp_pct']} %)")
        if d["type"] == "wrong_part" and d.get("comp_class") == "A" and d.get("damaged"):
            out.append("핵심 IC 손상")
    return list(dict.fromkeys(out))


def repair_cost(defects, cfg):
    """E_repair = Σc + (1 − Πp) × V_board  (Trichy & Sandborn 재작업 비용 모델 개념)"""
    r = cfg["repair"]
    serious = [d for d in defects if d["score"] > cfg["grade"]["indicator_max"] and d.get("action")]
    seen, uniq = set(), []                       # 같은 부품(slot)의 같은 수리 행동은 한 번 (예: 이탈 + 들뜸 = 재납땜 1 회)
    for d in serious:
        key = (d.get("slot"), d["action"]) if d.get("slot") else id(d)
        if key not in seen:
            seen.add(key)
            uniq.append(d)
    serious = uniq
    cost, p_all = 0.0, 1.0
    for d in serious:
        a = r["actions"][d["action"]]
        cost += a["cost"]
        p_all *= a["p"]
    e = cost + (1.0 - p_all) * r["board_value"]
    return {"actions": [d["action"] for d in serious], "n_actions": len(serious),
            "cost": round(cost, 2), "p_success": round(p_all, 3), "E_repair": round(e, 2),
            "limit": round(r["alpha"] * r["board_value"], 2)}


def decide(defects, cfg, depth_missing=False):
    """불량 목록 → 등급 · 처분 · ⑦ 라벨. 입력 목록의 dict 에 score 등을 채운다"""
    for d in defects:
        score_defect(d, cfg)
    scores = category_scores(defects)
    grade = grade_of(scores, cfg)
    explained = [d for d in defects if d["category"] != "anomaly"]
    top = max(explained, key=lambda d: d["score"], default=None)
    reasons, disposition, repair = [], "NORMAL", None

    if grade == "DEFECT":
        veto = vetoes(defects, cfg)
        repair = repair_cost(defects, cfg)
        if veto:
            disposition, reasons = "SCRAP", veto
        elif repair["n_actions"] > cfg["repair"]["max_actions"]:
            disposition, reasons = "SCRAP", [f"수리 행동 {repair['n_actions']} 개 (> {cfg['repair']['max_actions']})"]
        elif any(d["score"] > cfg["grade"]["indicator_max"] and not d.get("action") and d["category"] != "anomaly"
                 for d in defects):
            disposition, reasons = "SCRAP", ["수리 절차가 없는 불량"]
        elif repair["E_repair"] > repair["limit"]:
            disposition, reasons = "SCRAP", [f"수리 기대 비용 {repair['E_repair']} > {repair['limit']}"]
        else:
            disposition, reasons = "REPAIRABLE", [f"수리: {', '.join(repair['actions'])}"]
        if top is not None and top.get("conf", 1.0) < cfg["recheck"]["min_conf"]:
            disposition, reasons = "RECHECK", reasons + [f"대표 불량 신뢰도 {top.get('conf', 0):.2f} 낮음"]
    elif scores["anomaly"] >= cfg["recheck"]["anomaly_only_min"]:
        disposition, reasons = "RECHECK", [f"설명되지 않는 이상 (미지 이상 {scores['anomaly']})"]

    lab = cfg["label"]
    worst_cat = max(("break", "missing", "assembly"), key=lambda c: scores[c])   # 같으면 파손 > 누락 > 조립 순
    if disposition == "NORMAL":
        label = lab["normal"]
    elif scores[worst_cat] > 0:
        label = lab[worst_cat]
    else:
        label = cfg["recheck_label"]
    return {"scores": scores, "grade": grade, "disposition": disposition, "reasons": reasons,
            "repair": repair, "label": label, "top": top, "depth_missing": depth_missing}
