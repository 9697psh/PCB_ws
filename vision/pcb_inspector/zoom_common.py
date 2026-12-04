"""zoom(RGB-D) 공통: 보드 정렬 → 보드 기준 좌표계 영상 B (설계 문서 [0])

입력: SDG 샘플 (rgb.png, depth.npy(m), gt.json 의 K) 또는 셀 ⑥ 사진 + 깊이.
출력: 보드 기준 좌표계로 편 RGB · 높이 H(mm, 보드 평면 기준) · (있으면) 인스턴스 id
      고정 0.06 mm/px, 보드 21 × 51 mm + 둘레 2 mm → 417 × 917 px. USB(+y, 사진 위)가 위쪽.

정렬 순서:
  1) 벨트 깊이(사진 가장자리 중앙값) 기준 높이 → 기판 윗면 높이 띠(0.5 ~ 1.5 mm) = 빈 기판 마스크
  2) 가장 큰 덩어리의 minAreaRect → 중심·각도 (부품·USB 돌출부는 높이 띠 밖이라 윤곽에 안 들어간다)
  3) 회전·축척·이동으로 B 에 편다. 정상 기준 영상(golden)이 있으면 템플릿 매칭으로 이동만 미세 보정
     (파손 보드는 윤곽이 바뀌어 minAreaRect 중심이 흔들리므로)
"""
from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np

import depth_geom

MM_PER_PX = 0.06
MARGIN_MM = 2.0
BOARD_MM = (21.0, 51.0)                                   # 폭(x), 길이(y)
B_W = int(round((BOARD_MM[0] + 2 * MARGIN_MM) / MM_PER_PX))   # 417
B_H = int(round((BOARD_MM[1] + 2 * MARGIN_MM) / MM_PER_PX))   # 917
CLASSES = ["pcb", "wireless_shield", "rp2040", "crystal", "button", "regulator", "diode", "led", "usb"]
COMP_CLASS = {"wireless_shield": "A", "rp2040": "A", "crystal": "A", "regulator": "A", "usb": "A",
              "button": "B", "led": "B", "diode": "B"}   # 누락 중요도 (설계 6-2. CAD 에 수동 소자는 없다)
BAND_MM = (0.5, 1.5)                                      # 기판 윗면 높이 띠 (기판 두께 0.97 mm)


def load_sample(d):
    d = Path(d)
    rgb = cv2.imread(str(d / "rgb.png"))[:, :, ::-1].copy()
    depth = np.load(d / "depth.npy").astype(np.float64)
    gt = json.loads((d / "gt.json").read_text())
    inst = cv2.imread(str(d / "inst.png"), cv2.IMREAD_UNCHANGED) if (d / "inst.png").exists() else None
    imap = json.loads((d / "inst_map.json").read_text()) if (d / "inst_map.json").exists() else None
    return rgb, depth, gt, inst, imap


def belt_height_map(depth):
    """벨트 기준 높이 (mm, 위가 +). 벨트 깊이 = 사진 테두리 중앙값"""
    edge = np.concatenate([depth[:8].ravel(), depth[-8:].ravel(), depth[:, :8].ravel(), depth[:, -8:].ravel()])
    belt = float(np.median(edge[np.isfinite(edge)]))
    return (belt - depth) * 1000.0


def board_pose(hb):
    """빈 기판 높이 띠의 가장 큰 덩어리 → (cx, cy, angle_deg, 띠 마스크). 긴 변이 세로가 되게 각도를 맞춘다"""
    band = ((hb > BAND_MM[0]) & (hb < BAND_MM[1])).astype(np.uint8)
    band = cv2.morphologyEx(band, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    cnts, _ = cv2.findContours(band, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cnts:
        raise ValueError("보드를 찾지 못했습니다 (기판 높이 띠가 없음)")
    c = max(cnts, key=cv2.contourArea)
    (cx, cy), (w, h), ang = cv2.minAreaRect(c)
    if w > h:                                             # 긴 변이 세로가 되도록
        ang -= 90.0
    while ang > 45:
        ang -= 90
    while ang < -45:
        ang += 90
    return cx, cy, ang, band.astype(bool)


def make_affine(cx, cy, ang, mm_per_px_img):
    s = mm_per_px_img / MM_PER_PX
    M = cv2.getRotationMatrix2D((cx, cy), ang, s)
    M[0, 2] += B_W / 2 - cx
    M[1, 2] += B_H / 2 - cy
    return M


def warp(img, M, nearest=False, fill=0):
    return cv2.warpAffine(img, M, (B_W, B_H), flags=cv2.INTER_NEAREST if nearest else cv2.INTER_LINEAR,
                          borderMode=cv2.BORDER_CONSTANT, borderValue=fill)


def refine_shift(gray_b, golden_gray, search=15):
    """정상 기준 영상과 템플릿 매칭 → 이동 (dx, dy) px, 일치도"""
    m = search
    tpl = golden_gray[m:-m, m:-m]
    res = cv2.matchTemplate(gray_b, tpl, cv2.TM_CCOEFF_NORMED)
    _, score, _, (lx, ly) = cv2.minMaxLoc(res)
    return lx - m, ly - m, float(score)


def align_sample(rgb, depth, K, golden_gray=None, inst=None):
    """→ dict(rgb_b, H_b(mm, 보드 평면 기준, 보드 밖 nan), inst_b, info)"""
    fx = K[0][0]
    hb = belt_height_map(depth)
    mmpx_img = float(np.nanmedian(depth[np.isfinite(depth)])) * 1000.0 / fx
    cx, cy, ang, band = board_pose(hb)
    full = (hb > 0.3) & np.isfinite(depth)
    full = cv2.morphologyEx(full.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)).astype(bool)
    H, plane = depth_geom.board_height(depth, K, full, bare_mask=band)
    M = make_affine(cx, cy, ang, mmpx_img)
    rgb_b = warp(rgb, M)
    info = {"cx": round(cx, 2), "cy": round(cy, 2), "angle_deg": round(ang, 3), "mm_per_px_img": round(mmpx_img, 5),
            "board_tilt_deg": plane["board_tilt_deg"], "refine": None}
    if golden_gray is not None:
        dx, dy, score = refine_shift(cv2.cvtColor(rgb_b, cv2.COLOR_RGB2GRAY), golden_gray)
        M[0, 2] -= dx
        M[1, 2] -= dy
        rgb_b = warp(rgb, M)
        info["refine"] = {"dx": dx, "dy": dy, "score": round(score, 3)}
    H_b = warp(np.nan_to_num(H, nan=-999.0).astype(np.float32), M, nearest=True, fill=-999.0)
    H_b[H_b < -900] = np.nan
    inst_b = warp(inst, M, nearest=True) if inst is not None else None
    return {"rgb_b": rgb_b, "H_b": H_b, "inst_b": inst_b, "M": M, "info": info}


def class_masks(inst_b, imap):
    """인스턴스 id → 클래스 마스크 dict (pcb = 부품이 아닌 보드 prim 전부)"""
    out = {c: np.zeros(inst_b.shape, bool) for c in CLASSES}
    for k, v in imap.items():
        c = v["class"]
        if c == "background":
            continue
        out[c if c in out else "pcb"] |= inst_b == int(k)
    return out
