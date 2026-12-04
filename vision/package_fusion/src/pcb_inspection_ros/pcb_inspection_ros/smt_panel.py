"""
smt_panel.py — SMT 패널 사진(2 × 3 유닛)을 유닛 한 장씩 기존 단품 모델에 넣기 위한 기하 계산

SMT 인터페이스 v2 (smt_contract.py, PROMPT_VISION.md):
    ⑥ 패널 사진 + S5 panel_info (유닛 ROI 명목값, 피듀셜 3 개 명목 위치, mm_per_px, usb_up)
    → 피듀셜을 찾아 패널이 명목 위치에서 얼마나 밀렸는지(이동 + 회전)를 구하고
    → 유닛마다 "단품 검사 카메라로 찍은 것 같은 사진"(기준 사진과 같은 크기·배율·방향)을 만들어
      기존 PatchCore + YOLO 에 그대로 넣는다 (다시 학습하지 않음)

좌표: 모두 사진 픽셀 (x 오른쪽, y 아래). 2 × 3 행렬은 OpenCV warpAffine 형식.
"""
import math

import cv2
import numpy as np

PICO_LENGTH_MM = 51.0          # Pico W 긴 변 (기준 사진에서 단품 모델의 mm/px 를 구할 때 쓴다)
FIDUCIAL_RING_MM = 3.0         # 피듀셜 = 금색 점 1 mm + 검은 링 3 mm (cad/smt_dims.py PN_FIDUCIAL_D, PN_FIDUCIAL_CLEAR_D)
FIDUCIAL_SEARCH_MM = 4.0       # 명목 위치에서 이만큼까지 찾는다 (정지 오차 약 ±2 mm + 여유)


def affine_apply(m, pts):
    """2 × 3 행렬로 점들을 옮긴다. pts: (N, 2)"""
    pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
    return pts @ np.asarray(m, dtype=np.float64)[:, :2].T + np.asarray(m, dtype=np.float64)[:, 2]


# ─────────────────────────── 피듀셜 ───────────────────────────
def find_fiducial(gray, nominal, mm_per_px, search_mm=FIDUCIAL_SEARCH_MM):
    """명목 위치 둘레에서 피듀셜(검은 링 안의 금색 점, 지름 3 mm 의 어두운 원)을 찾는다.
    돌려주는 것: ((x, y) 또는 None, 설명 글)"""
    h, w = gray.shape
    r = int(round(search_mm / mm_per_px))
    cx, cy = nominal
    x1, y1 = max(0, int(cx - r)), max(0, int(cy - r))
    x2, y2 = min(w, int(cx + r) + 1), min(h, int(cy + r) + 1)
    if x2 - x1 < 5 or y2 - y1 < 5:
        return None, "사진 밖"
    win = gray[y1:y2, x1:x2]
    thr = min(60.0, 0.5 * float(np.percentile(win, 75)))           # 초록 기판보다 확실히 어두운 것
    dark = (win < thr).astype(np.uint8)
    dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    want = math.pi * (FIDUCIAL_RING_MM / 2 / mm_per_px) ** 2      # 링 바깥 원 넓이 (안의 금색 점까지 채운 넓이)
    best, best_d = None, None
    for c in contours:
        bx, by, bw, bh = cv2.boundingRect(c)
        if bx == 0 or by == 0 or bx + bw >= win.shape[1] or by + bh >= win.shape[0]:
            continue                                                # 창 테두리에 닿음 = 패널 밖 배경 등
        area = cv2.contourArea(c)
        if not (0.4 * want <= area <= 2.2 * want):
            continue
        per = cv2.arcLength(c, True)
        if per <= 0 or 4 * math.pi * area / per ** 2 < 0.6:          # 둥글지 않음
            continue
        mo = cv2.moments(c)
        px, py = x1 + mo["m10"] / mo["m00"], y1 + mo["m01"] / mo["m00"]
        d = math.hypot(px - cx, py - cy)
        if best_d is None or d < best_d:
            best, best_d = (px, py), d
    if best is None:
        return None, f"못 찾음 (창 {x2 - x1}x{y2 - y1}px, 어두움 기준 {thr:.0f})"
    return best, f"찾음 (명목에서 {best_d * mm_per_px:.2f} mm)"


def panel_offset(rgb, fiducials_nominal, mm_per_px):
    """피듀셜로 패널 어긋남을 구한다.
    돌려주는 것: (A, offset, notes)
        A      : 2 × 3, 명목 픽셀 → 실제 픽셀 (회전 + 이동, 배율 1)
        offset : {"dx_mm", "dy_mm", "dyaw_deg"} (피듀셜 2 개 이상 찾았을 때) 또는 None
                 dx, dy = 명목 피듀셜 무게중심이 사진에서 옮겨진 거리 (사진 축: x 오른쪽, y 아래)
        notes  : 피듀셜마다 찾은 결과 글"""
    gray = cv2.cvtColor(np.ascontiguousarray(rgb), cv2.COLOR_RGB2GRAY)
    nom, act, notes = [], [], []
    for p in fiducials_nominal:
        found, note = find_fiducial(gray, p, mm_per_px)
        notes.append(note)
        if found is not None:
            nom.append(p)
            act.append(found)
    identity = np.float64([[1, 0, 0], [0, 1, 0]])
    if len(act) < 2:
        return identity, None, notes
    nom, act = np.float64(nom), np.float64(act)
    # 회전 + 이동만 (배율은 카메라가 고정이라 1). 최소제곱 (Kabsch 2D)
    nc, ac = nom.mean(0), act.mean(0)
    hmat = (nom - nc).T @ (act - ac)
    theta = math.atan2(hmat[0, 1] - hmat[1, 0], hmat[0, 0] + hmat[1, 1])
    c, s = math.cos(theta), math.sin(theta)
    rot = np.float64([[c, -s], [s, c]])
    t = ac - rot @ nc
    A = np.hstack([rot, t[:, None]])
    resid = np.abs(affine_apply(A, nom) - act).max() * mm_per_px
    notes.append(f"맞춘 뒤 남은 차이 최대 {resid:.2f} mm")
    d = (ac - nc) * mm_per_px
    return A, {"dx_mm": round(float(d[0]), 3), "dy_mm": round(float(d[1]), 3),
               "dyaw_deg": round(math.degrees(theta), 3)}, notes


# ─────────────────────────── 유닛 → 단품 사진 ───────────────────────────
def model_scale_from_reference(tpl_box, margin=4):
    """기준 사진(단품)의 보드 사각형(board_box, 여유 margin 포함)에서 (mm/px, 보드 가운데 px, 세로로 서 있는지)"""
    x1, y1, x2, y2 = tpl_box
    bw, bh = (x2 - x1 - 2 * margin), (y2 - y1 - 2 * margin)
    vertical = bh >= bw
    return PICO_LENGTH_MM / max(bw, bh), ((x1 + x2) / 2.0, (y1 + y2) / 2.0), vertical


def unit_matrix(center_px, roi_wh, panel_theta, panel_mm_per_px, model_mm_per_px, model_center, usb_up,
                model_vertical=True):
    """패널 사진 픽셀 → 단품 모델 사진 픽셀 (2 × 3).
    유닛 가운데를 기준 사진의 보드 가운데로, 배율을 단품 모델 배율로, 패널 회전을 되돌리고,
    USB 방향을 기준 사진(USB 위)과 같게 돌린다."""
    s = panel_mm_per_px / model_mm_per_px
    phi = -panel_theta                                              # 패널 회전 되돌리기
    unit_vertical = roi_wh[1] >= roi_wh[0]
    if unit_vertical != model_vertical:
        phi += math.pi / 2                                          # 가로 유닛이면 세운다 (USB 쪽은 usb_up 로 판단 못 함)
    elif not usb_up:
        phi += math.pi                                              # USB 가 아래면 뒤집는다
    c, si = math.cos(phi), math.sin(phi)
    R = np.float64([[c, -si], [si, c]]) * s
    t = np.float64(model_center) - R @ np.float64(center_px)
    return np.hstack([R, t[:, None]])


def unit_crop_wh(roi_wh, mm_per_px, margin_mm=0.6):
    """유닛만 남길 칸 크기 (px). S5 ROI 가 크면 Pico W 크기 + 여유로 줄인다 (옆 유닛·프레임이 안 보이게)"""
    w, h = roi_wh
    short, long_ = (21.0 + 2 * margin_mm) / mm_per_px, (PICO_LENGTH_MM + 2 * margin_mm) / mm_per_px
    if h >= w:
        return min(w, short), min(h, long_)
    return min(w, long_), min(h, short)


def warp_to_model(panel_rgb, M, size_wh):
    """패널 사진을 M 으로 옮겨 단품 사진 크기(size_wh)로 만든다"""
    return cv2.warpAffine(np.ascontiguousarray(panel_rgb), M, tuple(int(v) for v in size_wh), flags=cv2.INTER_LINEAR,
                          borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0))


def keep_unit(warped, center, crop_wh_model, ref_rgb):
    """warped 에서 유닛 칸(center 가운데, crop_wh_model 크기)만 남기고 나머지는 기준 사진 배경"""
    cw, ch = crop_wh_model
    x1, y1 = int(round(center[0] - cw / 2)), int(round(center[1] - ch / 2))
    x2, y2 = int(round(center[0] + cw / 2)), int(round(center[1] + ch / 2))
    out = ref_rgb.copy()
    h, w = out.shape[:2]
    x1, y1, x2, y2 = max(0, x1), max(0, y1), min(w, x2), min(h, y2)
    out[y1:y2, x1:x2] = warped[y1:y2, x1:x2]
    return out


def box_to_panel(m_inv, xyxy):
    """단품 모델 사진의 상자 (x1, y1, x2, y2) → 패널 사진 [x, y, w, h] (돌린 상자를 감싸는 사각형)"""
    x1, y1, x2, y2 = xyxy
    pts = affine_apply(m_inv, [(x1, y1), (x2, y1), (x2, y2), (x1, y2)])
    lo, hi = pts.min(0), pts.max(0)
    return [round(float(lo[0]), 1), round(float(lo[1]), 1), round(float(hi[0] - lo[0]), 1), round(float(hi[1] - lo[1]), 1)]


def roi_corners(A, roi):
    """명목 ROI [x, y, w, h] 의 네 꼭짓점을 실제 위치로 (A 적용)"""
    x, y, w, h = roi
    return affine_apply(A, [(x, y), (x + w, y), (x + w, y + h), (x, y + h)])


def inside(pts, w, h, margin=0):
    pts = np.asarray(pts)
    return bool((pts[:, 0] >= -margin).all() and (pts[:, 0] <= w + margin).all()
                and (pts[:, 1] >= -margin).all() and (pts[:, 1] <= h + margin).all())
