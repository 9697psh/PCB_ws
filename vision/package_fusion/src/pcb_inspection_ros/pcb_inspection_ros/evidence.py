"""
evidence.py — 융합 판정의 '근거' 를 시스템 모니터 이력용으로 만든다 (2026-12-02)

    1) S6 /smt/vision/unit_results 유닛마다 덧붙일 칸 (약속 v2 의 칸은 그대로, 추가 칸은 smt.check 가 허용한다)
         reason        사람이 읽는 한 줄. 예: "RF 실드 기울기 4.9° (정상 ≤0.5° · 불량 ≥5°) → 조립 점수 98 ≥ 40 → 수리 가능 [근거: 깊이]"
         board_box_px  보드 자리 [x, y, w, h] (입력 사진 = ⑥ 사진 좌표). 시스템 모니터가 ⑲ 사진에서 이 칸으로 보드를 잘라 이력에 붙인다
         defects[]     기존 칸 cls / box_px / score 그대로 + 측정값과 기준:
                       type (shift / rotate / lift / sink / tilt / missing / break / warp / pressed_in / seg_*), category,
                       part, part_ko, value, unit, x_ok, x_ng, item_score (0 ~ 100), evidence ("S" 사진 / "D" 깊이 / "SD" 둘 다), text,
                       poly_px (불량 자리 다각형, ⑥ 사진 픽셀. 2026-12-02 시스템 모니터 3D 보기 요청. poly_field 참고)
    2) ⑲ /vision/annotated 패널 그림 (입력 사진 크기 그대로, 가로 1280 이하 약속은 노드가 줄여서 지킨다)
         수리 / 폐기 보드 위에 깊이 차이 dH (정상 골든 대비, 빨강 = 높음, 파랑 = 낮음) 를 겹쳐 칠하고
         문제 부품 자리(노랑), 깊이가 찾은 손상 자리(흰 윤곽), 세그 상자(분홍), 보드 테두리(초록 정상 / 주황 수리 / 빨강 폐기),
         보드마다 판정과 근거 한 줄을 적는다

쓰는 곳: inspection_node.judge_units_fusion (explain), inspection_node.judge_panel (draw_panel_evidence)
판정 규칙은 바꾸지 않는다: fusion_judge.FusionJudge.judge(..., evidence=리스트) 가 남긴 측정값을 읽어서 설명만 붙인다
"""
from pathlib import Path

import cv2
import numpy as np

RESULT_KO = {"NORMAL": "정상", "REPAIRABLE": "수리 가능", "SCRAP": "폐기"}
RESULT_EN = {"NORMAL": "OK", "REPAIRABLE": "REPAIR", "SCRAP": "NG"}
RESULT_BGR = {"NORMAL": (0, 200, 0), "REPAIRABLE": (0, 165, 255), "SCRAP": (0, 0, 255)}
CATEGORY_KO = {"missing": "누락", "assembly": "조립", "break": "파손", "warp": "휨"}
TYPE_KO = {"shift": "위치 이탈", "rotate": "회전", "lift": "들뜸", "sink": "가라앉음", "tilt": "기울기", "missing": "누락",
           "break": "파손", "warp": "휨", "pressed_in": "눌린 부품"}
PART_KO = {"rf_shield": "RF 실드", "mcu": "MCU", "usb": "USB 커넥터", "button": "버튼", "smps": "전원 IC", "xtal": "크리스털",
           "diode": "다이오드", "board": "보드"}


def part_ko(slot):
    """부품 이름 (깊이 골든의 슬롯 이름). 표에 없는 작은 슬롯은 slot_3 -> '부품 3'"""
    if slot in PART_KO:
        return PART_KO[slot]
    return f"부품 {slot.split('_')[-1]}" if slot.startswith("slot_") else slot


# 깊이 측정 칸 이름 (vision_depth.judge_board 의 defect dict) / 단위
TYPE_KEY = {"shift": ("offset", "mm"), "rotate": ("rotation", "°"), "lift": ("lift", "mm"), "sink": ("sink", "mm"), "tilt": ("tilt", "°")}
BOUND = 40.0                     # 범주 점수 경계 (vision_depth.CATEGORY_BOUND)
DH_RANGE_MM = 1.0                # 그림의 dH 색 범위 ±
DH_SHOW_MM = 0.12                # 이보다 작은 dH 는 칠하지 않는다 (정렬 잡음)
FONT_FILES = ["/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf", "/usr/share/fonts/truetype/nanum/NanumGothic.ttf",
              "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"]


# ─────────────────────────── 좌표: 깊이 격자(canvas) → 입력 사진 ───────────────────────────
def canvas_to_input(ev):
    """2 x 3 행렬. 격자 점 (x, y) → 입력 사진 점. FusionJudge: 모델 사진 = 입력 × f + (ox, oy), 격자 = M · 모델 사진"""
    f, ox, oy = ev["frame"]
    Minv = cv2.invertAffineTransform(ev["M"])                   # 격자 → 모델 사진
    A = Minv.copy()
    A[0, 2] -= ox
    A[1, 2] -= oy
    return (A / f).astype(np.float32)


def _pts(A, pts):
    pts = np.asarray(pts, np.float32).reshape(-1, 2)
    return pts @ A[:, :2].T + A[:, 2]


def mask_polygons(mask, A):
    """격자 마스크 → 입력 사진의 다각형 목록"""
    cnts, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return [_pts(A, c.reshape(-1, 2)) for c in cnts if len(c) >= 3]


def _xywh(polys, pad=1.0):
    if not polys:
        return None
    p = np.concatenate(polys)
    x0, y0 = p.min(0) - pad
    x1, y1 = p.max(0) + pad
    return [round(float(x0), 1), round(float(y0), 1), round(float(x1 - x0), 1), round(float(y1 - y0), 1)]


def poly_field(polys):
    """S6 defects[].poly_px: 불량 자리 다각형 (⑥ 패널 사진 픽셀, box_px 와 같은 좌표계, 정수).
    조각이 하나면 [[x, y], ...], 여러 개면 [[[x, y], ...], ...] (닫힌 다각형, 마지막 점 → 첫 점).
    부품 측정·누락 = 그 부품 자리(깊이 골든의 슬롯 마스크) 윤곽, 파손 = 깊이가 찾은 손상 자리 윤곽, 휨 = 보드 네 꼭짓점.
    사진(YOLO)만 찾은 불량(seg_*)에는 넣지 않는다 (box_px 를 쓴다)"""
    pp = [[[int(round(float(x))), int(round(float(y)))] for x, y in np.asarray(p).reshape(-1, 2)] for p in polys]
    return pp[0] if len(pp) == 1 else pp


def _num(v, nd=2):
    return None if v is None else round(float(v), nd)


# ─────────────────────────── 1) 설명: S6 유닛 칸 ───────────────────────────
def explain(r, ev, corners):
    """r: FusionJudge.judge 의 유닛 결과, ev: 같은 유닛의 evidence dict (깊이가 없으면 m 이 None), corners: 보드 자리 4 점 (입력 사진)
    돌려주는 것: dict(reason, reason_en, board_box_px, defects, regions)  (regions 는 그림용, S6 에 넣지 않는다)"""
    import vision_fusion as vf                                  # fusion/ (fusion_judge 가 sys.path 에 넣는다)

    c4 = np.asarray(corners, np.float32)
    board_box = [round(float(c4[:, 0].min()), 1), round(float(c4[:, 1].min()), 1),
                 round(float(np.ptp(c4[:, 0])), 1), round(float(np.ptp(c4[:, 1])), 1)]
    has_depth = ev is not None and ev.get("m") is not None
    A = canvas_to_input(ev) if has_depth else None
    slots = {sl["name"]: sl for sl in ev["gm"]["slots"]} if has_depth else {}
    seg = r.get("seg")
    out, regions = [], []
    for x in r["defects"]:
        typ, cat, slot = x["type"], x["category"], x.get("slot", "")
        e = ("S" if x["evidence"]["seg"] else "") + ("D" if x["evidence"]["depth"] else "")
        d = dict(cls=f"{cat}:{slot}:{typ}", box_px=board_box, score=round(float(x["conf"]), 3), type=typ, category=cat,
                 part=slot, part_ko=part_ko(slot), value=None, unit=None, x_ok=None, x_ng=None,
                 item_score=_num(x.get("score"), 1), evidence=e)
        polys = []
        if typ in TYPE_KEY and slot in slots:                   # 부품 측정 (이탈 / 회전 / 들뜸 / 가라앉음 / 기울기)
            key, unit = TYPE_KEY[typ]
            ok, ng = slots[slot]["x"][key]
            d.update(value=_num(x.get(key)), unit=unit, x_ok=_num(ok), x_ng=_num(ng))
            polys = mask_polygons(slots[slot]["mask"], A)
            d["text"] = f"{d['part_ko']} {TYPE_KO[typ]} {d['value']}{unit} (정상 ≤{d['x_ok']}{unit} · 불량 ≥{d['x_ng']}{unit})"
        elif typ == "missing" and slot in slots:
            d.update(value=_num(abs(x.get("drop_mm") or 0)), unit="mm", x_ng=_num(x.get("expected_mm")))
            polys = mask_polygons(slots[slot]["mask"], A)
            d["text"] = f"{d['part_ko']} 없음 (그 자리 높이 {d['value']}mm 낮아짐, 부품 높이 {d['x_ng']}mm)"
        elif typ in ("break", "pressed_in") and has_depth:
            ok, ng = ev["board_x"]["damage"]
            d.update(part="board", part_ko="보드", value=_num(x.get("area_ratio", 0) * 100, 2), unit="%",
                     x_ok=_num(ok * 100, 2), x_ng=_num(ng * 100, 2))
            polys = mask_polygons(ev["m"]["damage_mask"], A)
            area = _num(x.get("area_mm2"), 1)
            if typ == "break":
                d["text"] = f"보드 손상 {area}mm² (면적 {d['value']}% · 정상 ≤{d['x_ok']}% · 불량 ≥{d['x_ng']}%" \
                            + (", 가장자리/부품 위 ×1.5)" if (x.get("w_pos") or 1) > 1 else ")")
            else:
                d["text"] = f"부품 자리 손상 {area}mm² + 사진(YOLO) 조립 불량 → 눌린 부품"
        elif typ == "warp" and has_depth:
            ok, ng = ev["board_x"]["bow"]
            v = max(abs(x.get("bow_len_pct") or 0), abs(x.get("bow_wid_pct") or 0), abs(x.get("twist_pct") or 0))
            d.update(part="board", part_ko="보드", value=_num(v), unit="%", x_ok=_num(ok), x_ng=_num(ng))
            polys = [c4]
            d["text"] = f"보드 휨 {d['value']}% (정상 ≤{d['x_ok']}% · 불량 ≥{d['x_ng']}%)"
        elif typ.startswith("seg_"):                            # 사진(YOLO) 혼자 찾은 불량
            d.update(part="board", part_ko="보드", value=_num(x.get("seg_conf"), 3), unit="conf",
                     x_ok=_num(vf.SEG_CONF_OK), x_ng=_num(vf.SEG_CONF_NG))
            d["text"] = f"사진(YOLO)이 {CATEGORY_KO.get(cat, cat)} 불량으로 봄 (확신도 {d['value']}, 깊이에는 이 범주 불량 없음)"
        else:
            d["text"] = f"{d['part_ko']} {TYPE_KO.get(typ, typ)}"
        if "S" in e and seg and seg.get("box_px") and not polys:
            d["box_px"] = [float(v) for v in seg["box_px"]]
        elif polys:
            d["box_px"] = _xywh(polys)
            d["poly_px"] = poly_field(polys)                    # 시스템 모니터 3D 높이 보기용 (2026-12-02 요청)
        out.append(d)
        regions.append(dict(polys=polys, type=typ, evidence=e, category=cat))
    reason, reason_en = _reason(r, out)
    return dict(reason=reason, reason_en=reason_en, board_box_px=board_box, defects=out, regions=regions,
                seg_box=seg.get("box_px") if seg else None)


def _reason(r, defects):
    """판정을 정한 범주의 가장 큰 불량 하나로 한 줄. 나머지는 '외 N건'"""
    s, res = r["scores"], r["result"]
    if res == "NORMAL":
        top = max(("missing", "assembly", "break", "warp"), key=lambda k: s.get(k, 0))
        t = f"모든 범주 점수 40 미만 (가장 높은 {CATEGORY_KO[top]} {s.get(top, 0):.0f}) → 정상"
        return t + (" [깊이 없음]" if r.get("depth_missing") else ""), f"all scores < 40 (max {top} {s.get(top, 0):.0f}) -> OK"
    cats = ("break", "warp") if res == "SCRAP" else ("missing", "assembly")
    cat = max(cats, key=lambda k: s.get(k, 0))
    pool = [d for d in defects if d["category"] == cat] or defects
    main = max(pool, key=lambda d: (d["item_score"] or 0, d["score"])) if pool else None
    ev = {"S": "사진", "D": "깊이", "SD": "깊이+사진"}.get(main["evidence"], "-") if main else "-"
    more = len(defects) - 1
    head = main["text"] if main else f"{CATEGORY_KO[cat]} 점수"
    ko = (f"{head} → {CATEGORY_KO[cat]} 점수 {s.get(cat, 0):.0f} ≥ 40 → {RESULT_KO[res]} [근거: {ev}]"
          + (f" 외 {more}건" if more > 0 else "") + (" [깊이 없음: 사진만]" if r.get("depth_missing") else ""))
    en = (f"{main['part']} {main['type']} {main['value']}{main['unit'] or ''} -> {cat} {s.get(cat, 0):.0f} >= 40 -> "
          f"{RESULT_EN[res]} [{main['evidence']}]" if main else f"{cat} {s.get(cat, 0):.0f} -> {RESULT_EN[res]}")
    return ko, en


def s6_fields(exp):
    """S6 유닛 dict 에 넣을 칸 (regions 같은 그림용 값은 뺀다)"""
    return dict(reason=exp["reason"], board_box_px=exp["board_box_px"], defects=exp["defects"])


# ─────────────────────────── 2) ⑲ 근거 그림 ───────────────────────────
def _dh_input(ev, shape_hw, roi):
    """격자 dH → 입력 사진 좌표 (roi = x0, y0, x1, y1 안만). 돌려주는 것: (dH, 유효 마스크) roi 크기"""
    x0, y0, x1, y1 = roi
    A = canvas_to_input(ev)
    A[0, 2] -= x0
    A[1, 2] -= y0
    dH = ev["m"]["dH"]
    valid = np.isfinite(dH).astype(np.uint8)
    size = (x1 - x0, y1 - y0)
    d = cv2.warpAffine(np.nan_to_num(dH, nan=0.0).astype(np.float32), A, size, flags=cv2.INTER_NEAREST, borderValue=0)
    v = cv2.warpAffine(valid, A, size, flags=cv2.INTER_NEAREST, borderValue=0).astype(bool)
    return d, v


def _diverging(dH):
    """dH (mm) → BGR: 파랑(낮음) - 흰색 - 빨강(높음)"""
    t = np.clip(dH / DH_RANGE_MM, -1.0, 1.0)[..., None]
    white = np.array([255, 255, 255], np.float32)
    red, blue = np.array([40, 40, 220], np.float32), np.array([200, 90, 30], np.float32)
    return np.where(t >= 0, white + (red - white) * t, white + (blue - white) * (-t))


def _font(size):
    try:
        from PIL import ImageFont
        for f in FONT_FILES:
            if Path(f).is_file():
                return ImageFont.truetype(f, size)
    except Exception:
        pass
    return None


def draw_panel_evidence(rgb, pid, d, drawn):
    """패널 근거 그림 (BGR, 입력 사진 크기). d: S6 dict (units 에 result / reason 이 있어야 근거를 적는다),
    drawn: judge_units_fusion 의 그림용 목록 (corners, result, explain, ev)"""
    img = np.ascontiguousarray(rgb[:, :, ::-1]).astype(np.float32)
    H, W = img.shape[:2]
    k = max(1.0, W / 640.0)
    units = {u["unit_index"]: u for u in d["units"]}
    texts = []
    for item in drawn:
        idx, res = item["unit_index"], item.get("result")
        ev, exp = item.get("ev"), item.get("explain")
        if res in ("REPAIRABLE", "SCRAP") and ev is not None and ev.get("m") is not None:   # dH 를 보드 위에 겹쳐 칠한다
            c4 = np.asarray(item["corners"], np.float32)
            x0, y0 = max(int(c4[:, 0].min()) - 2, 0), max(int(c4[:, 1].min()) - 2, 0)
            x1, y1 = min(int(c4[:, 0].max()) + 3, W), min(int(c4[:, 1].max()) + 3, H)
            dH, valid = _dh_input(ev, (H, W), (x0, y0, x1, y1))
            inside = np.zeros((y1 - y0, x1 - x0), np.uint8)
            cv2.fillPoly(inside, [np.int32(np.round(c4 - [x0, y0]))], 1)
            show = valid & inside.astype(bool) & (np.abs(dH) > DH_SHOW_MM)
            alpha = (np.clip(np.abs(dH) / 0.5, 0.0, 1.0) * 0.7)[..., None] * show[..., None]
            roi = img[y0:y1, x0:x1]
            img[y0:y1, x0:x1] = roi * (1 - alpha) + _diverging(dH) * alpha
    img = np.clip(img, 0, 255).astype(np.uint8)
    for item in drawn:
        idx = item["unit_index"]
        u = units.get(idx, {})
        res = item.get("result") or u.get("result")
        color = RESULT_BGR.get(res, (160, 160, 160))
        c4 = np.int32(np.round(np.asarray(item["corners"], np.float32)))
        exp = item.get("explain")
        if exp and res in ("REPAIRABLE", "SCRAP"):
            cats = ("break", "warp") if res == "SCRAP" else ("missing", "assembly")
            for reg in [g for g in exp["regions"] if g["category"] in cats]:   # 판정을 정한 범주의 자리만: 부품 = 노랑, 손상 = 흰색
                c = (255, 255, 255) if reg["type"] in ("break", "pressed_in") else (0, 230, 255)
                for p in reg["polys"]:
                    cv2.polylines(img, [np.int32(np.round(p))], True, c, max(1, int(k)))
            if exp.get("seg_box") and any("S" in r["evidence"] for r in exp["regions"]):
                bx, by, bw, bh = exp["seg_box"]
                cv2.rectangle(img, (int(bx), int(by)), (int(bx + bw), int(by + bh)), (255, 0, 255), max(1, int(k)))
        cv2.polylines(img, [c4], True, color, max(2, int(2 * k)))
        x, y = int(c4[:, 0].min()), int(c4[:, 1].min())
        head = f"{idx} {RESULT_KO.get(res, '판정 못 함')}"
        line = exp["reason"].split(" → ")[0].split(" (")[0] if exp and res in ("REPAIRABLE", "SCRAP") else ""
        texts.append((x + 3, y + 3, head, line, color, exp["reason_en"] if exp else "", int(np.ptp(c4[:, 0])) - 6))
    n = {r: sum(1 for u in d["units"] if u.get("result") == r) for r in RESULT_KO}
    title = (f"패널 #{pid}   정상 {n['NORMAL']} · 수리 {n['REPAIRABLE']} · 폐기 {n['SCRAP']}",
             f"색칠 = 깊이 차이 dH (빨강 높음 · 파랑 낮음, ±{DH_RANGE_MM:g} mm)   노랑 = 문제 부품   흰 윤곽 = 손상   분홍 = 사진(YOLO)")
    return _put_texts(img, title, texts, k)


def _fit(dr, t, font, maxw):
    """글자를 maxw 픽셀 안에 들어가게 자른다 (넘치면 …)"""
    if not t or dr.textbbox((0, 0), t, font=font)[2] <= maxw:
        return t
    while len(t) > 1 and dr.textbbox((0, 0), t + "…", font=font)[2] > maxw:
        t = t[:-1]
    return t + "…"


def _wrap(dr, t, font, maxw, lines=2):
    """띄어쓰기 단위로 maxw 픽셀에 맞춰 최대 lines 줄로 나눈다 (마지막 줄은 넘치면 …)"""
    words, out, cur = t.split(" "), [], ""
    for w in words:
        nxt = (cur + " " + w).strip()
        if cur and dr.textbbox((0, 0), nxt, font=font)[2] > maxw and len(out) < lines - 1:
            out.append(cur)
            cur = w
        else:
            cur = nxt
    out.append(_fit(dr, cur, font, maxw))
    return [x for x in out if x]


def _put_texts(img, title, texts, k):
    fs, fb, ft = _font(int(10 * k)), _font(int(12 * k)), _font(int(9 * k))
    if fs is None:                                              # 한글 글꼴이 없으면 영어로 (cv2)
        cv2.rectangle(img, (0, 0), (img.shape[1], int(18 * k)), (0, 0, 0), -1)
        cv2.putText(img, title[0].encode("ascii", "ignore").decode() or "panel", (4, int(13 * k)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.4 * k, (255, 255, 255), max(1, int(k)))
        for x, y, head, line, color, en, _ in texts:
            cv2.putText(img, en[:40] or head.encode("ascii", "ignore").decode(), (x, y + int(12 * k)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.33 * k, color, max(1, int(k)))
        return img
    from PIL import Image, ImageDraw
    pil = Image.fromarray(img[:, :, ::-1])
    dr = ImageDraw.Draw(pil)
    bar = int(27 * k)
    dr.rectangle([0, 0, pil.width, bar], fill=(0, 0, 0))
    dr.text((4, int(2 * k)), _fit(dr, title[0], fb, pil.width - 8), font=fb, fill=(255, 255, 255))
    dr.text((4, int(15 * k)), _fit(dr, title[1], ft, pil.width - 8), font=ft, fill=(200, 200, 200))
    for x, y, head, line, color, _, maxw in texts:
        rgbc = tuple(int(c) for c in color[::-1])
        y = max(y, bar + 2)
        rows = [(_fit(dr, head, fb, max(maxw, 20)), fb)] + [(t, fs) for t in (_wrap(dr, line, fs, max(maxw, 20)) if line else [])]
        for j, (t, f) in enumerate(rows):
            if not t:
                continue
            ty = y + (int(15 * k) + (j - 1) * int(12 * k) if j else 0)
            box = dr.textbbox((x, ty), t, font=f)
            dr.rectangle([box[0] - 2, box[1] - 1, box[2] + 2, box[3] + 1], fill=(0, 0, 0))
            dr.text((x, ty), t, font=f, fill=rgbc if j == 0 else (255, 255, 255))
    return np.asarray(pil)[:, :, ::-1].copy()
