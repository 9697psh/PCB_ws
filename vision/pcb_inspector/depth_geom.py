"""[0]·[2] 깊이 기하 (ROS·모델 없는 순수 numpy/cv2. 단위 시험: tests/test_depth_geom.py)

같은 카메라의 distance_to_image_plane 깊이(m, 32FC1) 를 받아:
  board_height()   빈 기판으로 RANSAC 평면 → 평면 기준 높이 H (mm, 위가 +)
  warp_metrics()   빈 기판 높이에 2 차 곡면 → bow_len %, bow_wid %, twist %
  delta_h_defects() ΔH = H − H_golden 의 덩어리를 읽어 누락 / 들뜸 / 위치 이탈 / 이물
  board_area_from_depth()  벨트보다 높은 영역 = 보드 (조각 떨어짐 면적)

규칙: 높이는 카메라 높이에서 빼지 않고 보드 평면 기준으로 잰다 (보드가 조금 기울어도 들뜸 기준이 무너지지 않게).
"""
from __future__ import annotations

import math

import cv2
import numpy as np


def depth_to_points(depth_m, K):
    """깊이(H×W, m) → 픽셀별 카메라 좌표 X, Y, Z (m)"""
    h, w = depth_m.shape
    fx, fy, cx, cy = K[0][0], K[1][1], K[0][2], K[1][2]
    u, v = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    z = depth_m.astype(np.float64)
    return (u - cx) * z / fx, (v - cy) * z / fy, z


def check_depth_units(depth_m, expected_m=(0.05, 2.0)):
    """mm 깊이를 m 로 잘못 넣으면 높이가 1000 배가 된다 → 범위로 막는다"""
    med = float(np.nanmedian(depth_m[np.isfinite(depth_m) & (depth_m > 0)]))
    if not expected_m[0] <= med <= expected_m[1]:
        raise ValueError(f"깊이 중앙값 {med:.3f} 가 m 단위 범위 {expected_m} 밖입니다 (mm 로 들어왔나요?)")
    return med


def fit_plane_ransac(x, y, z, iters=200, inlier_m=0.0001, seed=0):
    """z = a·x + b·y + c 를 RANSAC 으로 (수직 카메라라 z 로 맞춘다) → (a, b, c), inlier 비율"""
    n = len(z)
    if n < 3:
        raise ValueError("평면을 맞출 점이 3 개보다 적습니다")
    rng = np.random.default_rng(seed)
    A = np.column_stack([x, y, np.ones(n)])
    best, best_in = None, -1
    for _ in range(iters):
        idx = rng.choice(n, 3, replace=False)
        try:
            p = np.linalg.solve(A[idx], z[idx])
        except np.linalg.LinAlgError:
            continue
        inl = np.abs(A @ p - z) < inlier_m
        if inl.sum() > best_in:
            best, best_in = inl, inl.sum()
    p, *_ = np.linalg.lstsq(A[best], z[best], rcond=None)     # inlier 로 다시 최소제곱
    return p, best_in / n


def board_height(depth_m, K, board_mask, bare_mask=None):
    """보드 평면 기준 높이 지도 H (mm, 위가 +, 보드 밖 nan) + 평면 정보

    bare_mask: 빈 기판 픽셀 (없으면 보드 마스크 전체로 RANSAC: 부품은 바깥점으로 빠진다)
    """
    X, Y, Z = depth_to_points(depth_m, K)
    fit_mask = (bare_mask if bare_mask is not None else board_mask) & np.isfinite(Z)
    (a, b, c), inlier = fit_plane_ransac(X[fit_mask], Y[fit_mask], Z[fit_mask])
    plane_z = a * X + b * Y + c
    H = (plane_z - Z) / math.sqrt(1 + a * a + b * b) * 1000.0  # 카메라 쪽(위)이 +
    H[~board_mask] = np.nan
    tilt = math.degrees(math.atan(math.hypot(a, b)))
    return H, {"plane": (float(a), float(b), float(c)), "inlier_ratio": round(float(inlier), 3),
               "board_tilt_deg": round(tilt, 3)}


def warp_metrics(H_mm, bare_mask, mm_per_px, length_mm, width_mm):
    """빈 기판에 z = c0 + c1x + c2y + c3x² + c4y² + c5xy (x 가로 = 보드 폭, y 세로 = 보드 길이, mm)

    bow_len % = 긴 축 2 차 성분의 최대 편차 / 길이 × 100
    bow_wid % = 폭 2 차 성분의 최대 편차 / 폭 × 100
    twist %   = 세 모서리 평면에서 네 번째 모서리까지 거리 / 대각선 × 100  (= |c5|·W·L / 대각선)
    """
    ys, xs = np.nonzero(bare_mask & np.isfinite(H_mm))
    if len(xs) < 50:
        return None
    x = (xs - xs.mean()) * mm_per_px
    y = (ys - ys.mean()) * mm_per_px
    z = H_mm[ys, xs]
    A = np.column_stack([np.ones_like(x), x, y, x * x, y * y, x * y])
    c, *_ = np.linalg.lstsq(A, z, rcond=None)
    L, W = length_mm, width_mm
    bow_len = abs(c[4]) * (L / 2) ** 2 / L * 100
    bow_wid = abs(c[3]) * (W / 2) ** 2 / W * 100
    twist = abs(c[5]) * W * L / math.hypot(W, L) * 100
    return {"bow_len_pct": round(float(bow_len), 3), "bow_wid_pct": round(float(bow_wid), 3),
            "twist_pct": round(float(twist), 3)}


def _region_plane(H_mm, mask, mm_per_px):
    ys, xs = np.nonzero(mask & np.isfinite(H_mm))
    if len(xs) < 6:
        return None
    x, y, z = xs * mm_per_px, ys * mm_per_px, H_mm[ys, xs]
    A = np.column_stack([x, y, np.ones_like(x)])
    (a, b, _), *_ = np.linalg.lstsq(A, z, rcond=None)
    tilt = math.degrees(math.atan(math.hypot(a, b)))
    if abs(a) >= abs(b):
        direction = "+x" if a > 0 else "-x"                   # 높아지는 쪽 = 들린 쪽
    else:
        direction = "+y" if b > 0 else "-y"
    return tilt, direction


def robust_max(values, top=0.1):
    """상위 top 비율의 중앙값 (한 픽셀 잡음에 흔들리지 않는 최대값)"""
    v = np.sort(values[np.isfinite(values)])
    if len(v) == 0:
        return 0.0
    k = max(1, int(len(v) * top))
    return float(np.median(v[-k:]))


def match_shift(H_mm, H_golden, window, max_shift_px):
    """창(window = y1, y2, x1, x2) 안에서 H_golden 을 (dx, dy) 옮겨 H 와 가장 잘 맞는 이동 → (dx, dy, 잔차 감소율)"""
    y1, y2, x1, x2 = window
    s = max_shift_px
    hh, ww = H_mm.shape
    y1, x1, y2, x2 = max(s, y1), max(s, x1), min(hh - s, y2), min(ww - s, x2)
    if y2 <= y1 or x2 <= x1:
        return 0, 0, 0.0
    meas = np.nan_to_num(H_mm[y1:y2, x1:x2])
    base = float(np.abs(meas - np.nan_to_num(H_golden[y1:y2, x1:x2])).sum())
    best = (0, 0, base)
    for dy in range(-s, s + 1):
        for dx in range(-s, s + 1):
            g = np.nan_to_num(H_golden[y1 - dy:y2 - dy, x1 - dx:x2 - dx])
            r = float(np.abs(meas - g).sum())
            if r < best[2]:
                best = (dx, dy, r)
    return best[0], best[1], (1.0 - best[2] / base) if base > 0 else 0.0


def _bbox(mask):
    ys, xs = np.nonzero(mask)
    return ys.min(), ys.max() + 1, xs.min(), xs.max() + 1


def delta_h_defects(dH_mm, mm_per_px, tol_mm=0.05, min_area_mm2=0.3, tilt_ok_deg=0.5,
                    H_mm=None, H_golden=None, max_shift_mm=1.0, min_gain=0.7):
    """ΔH 덩어리 → 불량 목록 (슬롯 표 없이도 동작. 슬롯 표가 있으면 comp_class 를 채울 수 있다)

    음수 덩어리(부품 높이만큼 비어 있음)  → missing
    양수 덩어리, 기울어짐                  → lift (lift_mm, tilt_deg, dir)
    양수 덩어리, 평평                      → lift (떠 있음 / 더 높은 부품, tilt 0)
    가까운 음수 + 양수 짝 (면적 비슷)      → offset: 두 덩어리를 덮는 창에서 정상 높이 지도를 옮겨 맞춰 보고
                                             잔차가 min_gain 이상 줄면 위치 이탈 (offset_mm = 이동 거리).
                                             (부품이 옮겨지면 ± 덩어리는 부품 양쪽의 가는 띠라서 두 중심 거리는
                                              이동량이 아니라 부품 폭이다 → 직접 맞춰 본다. H_mm, H_golden 필요)
    """
    valid = np.isfinite(dH_mm)
    min_px = max(3, int(min_area_mm2 / (mm_per_px ** 2)))
    blobs = []
    for sign in (+1, -1):
        mask = (valid & (sign * np.nan_to_num(dH_mm) > tol_mm)).astype(np.uint8)
        n, lab, stats, cent = cv2.connectedComponentsWithStats(mask, connectivity=8)
        for i in range(1, n):
            if stats[i, cv2.CC_STAT_AREA] < min_px:
                continue
            reg = lab == i
            blobs.append({"sign": sign, "mask": reg, "area_mm2": float(reg.sum() * mm_per_px ** 2),
                          "centroid_px": (float(cent[i][0]), float(cent[i][1])),
                          "peak_mm": robust_max(sign * dH_mm[reg]) * sign})
    used, defects = set(), []
    neg = [i for i, b in enumerate(blobs) if b["sign"] < 0]
    pos = [i for i, b in enumerate(blobs) if b["sign"] > 0]
    shift_px = max(1, int(round(max_shift_mm / mm_per_px)))
    pad = shift_px + 2
    for i in neg:                                              # + / − 짝 = 위치 이탈 후보
        if H_mm is None or H_golden is None:
            break
        for j in sorted(pos, key=lambda j: math.dist(blobs[i]["centroid_px"], blobs[j]["centroid_px"])):
            if j in used or i in used:
                continue
            bi, bj = blobs[i], blobs[j]
            ratio = bi["area_mm2"] / bj["area_mm2"]
            if not 0.5 <= ratio <= 2.0:
                continue
            (ay1, ay2, ax1, ax2), (by1, by2, bx1, bx2) = _bbox(bi["mask"]), _bbox(bj["mask"])
            win = (min(ay1, by1) - pad, max(ay2, by2) + pad, min(ax1, bx1) - pad, max(ax2, bx2) + pad)
            dx, dy, gain = match_shift(H_mm, H_golden, win, shift_px)
            if gain >= min_gain and (dx or dy):
                used.update((i, j))
                cy, cx = (win[0] + win[1]) / 2, (win[2] + win[3]) / 2
                defects.append({"type": "offset", "source": "depth", "conf": round(min(0.95, gain), 2),
                                "meas": {"offset_mm": round(math.hypot(dx, dy) * mm_per_px, 3),
                                         "dx_mm": round(dx * mm_per_px, 3), "dy_mm": round(dy * mm_per_px, 3),
                                         "area_mm2": round(bj["area_mm2"], 2)},
                                "centroid_px": (cx, cy)})
                break
    for i, b in enumerate(blobs):
        if i in used:
            continue
        if b["sign"] < 0:
            defects.append({"type": "missing", "source": "depth", "conf": 0.9,
                            "meas": {"depth_drop_mm": round(-b["peak_mm"], 3), "area_mm2": round(b["area_mm2"], 2)},
                            "centroid_px": b["centroid_px"]})
        else:
            plane = _region_plane(dH_mm, b["mask"], mm_per_px)
            tilt, direction = plane if plane else (0.0, None)
            defects.append({"type": "lift", "source": "depth", "conf": 0.85,
                            "meas": {"lift_mm": round(b["peak_mm"], 3), "tilt_deg": round(tilt, 2),
                                     "dir": direction if tilt > tilt_ok_deg else None,
                                     "area_mm2": round(b["area_mm2"], 2)},
                            "centroid_px": b["centroid_px"]})
    return defects


def board_area_from_depth(H_mm, expected_mask, min_height_mm=0.3):
    """보드 윤곽(기준) 안에서 기판 높이가 안 나오는 비율 = 조각 떨어짐 (벨트 높이)"""
    present = np.isfinite(H_mm) & (H_mm > -min_height_mm)
    exp = expected_mask.sum()
    return float(1.0 - (present & expected_mask).sum() / exp) if exp else 0.0
