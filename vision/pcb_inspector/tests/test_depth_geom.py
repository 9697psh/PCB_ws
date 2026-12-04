"""깊이 기하 단위 시험 (인공 깊이). 실행: python tests/test_depth_geom.py

수직 카메라 0.26 m, 0.06 mm/px (zoom 프리셋), 보드 21 × 51 mm 가 사진 세로로 길게.
보드 전체를 0.5° 기울이고, 정상 높이 지도와 비교해 누락 / 들뜸 / 위치 이탈 / 휨을 정답과 맞춰 본다.
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import depth_geom as dg                          # noqa: E402

MMPX, CAM_M = 0.06, 0.26
W_PX, H_PX = int(21 / MMPX) + 40, int(51 / MMPX) + 40     # 보드 + 여유
FX = CAM_M * 1000 / MMPX                                   # mm/px = 높이 / fx
K = [[FX, 0, W_PX / 2], [0, FX, H_PX / 2], [0, 0, 1]]
board = np.zeros((H_PX, W_PX), bool)
board[20:-20, 20:-20] = True


def comp(h, x0, y0, w, l, height):
    """부품 하나 (mm 단위 위치·크기) 를 높이 지도 h 에 올린다"""
    h[int(y0 / MMPX) + 20:int((y0 + l) / MMPX) + 20, int(x0 / MMPX) + 20:int((x0 + w) / MMPX) + 20] = height


def render(H_mm, tilt_deg=0.5, noise_mm=0.0, seed=0):
    """높이 지도(mm) → 깊이(m). 보드 평면을 x 방향으로 tilt_deg 기울인다"""
    u = np.arange(W_PX)[None, :].repeat(H_PX, 0)
    plane = CAM_M - (u - W_PX / 2) * MMPX / 1000 * math.tan(math.radians(tilt_deg))
    d = plane - H_mm / 1000.0
    if noise_mm:
        d = d + np.random.default_rng(seed).normal(0, noise_mm / 1000, d.shape)
    d[~board] = CAM_M + 0.00097                            # 보드 밖 = 벨트 (보드 두께만큼 아래)
    return d


def golden():
    g = np.zeros((H_PX, W_PX))
    comp(g, 7, 20, 7, 7, 0.9)        # RP2040
    comp(g, 3, 40, 3, 3, 0.5)        # 작은 IC
    comp(g, 14, 5, 2, 1, 0.35)       # 수동 소자
    return g


def check(name, cond, detail=""):
    print(f"{'PASS' if cond else 'FAIL'}  {name}  {detail}")
    return 0 if cond else 1


def main():
    fails = 0
    g = golden()
    H0, info = dg.board_height(render(g), K, board)
    err = np.nanmax(np.abs(H0 - g)[board])
    fails += check("평면 기준 높이 복원 (기울기 0.5°)", err < 0.01, f"최대 오차 {err:.4f} mm, 보드 기울기 {info['board_tilt_deg']}°")

    # 누락: 수동 소자 빼기
    m = g.copy(); comp(m, 14, 5, 2, 1, 0.0)
    H, _ = dg.board_height(render(m), K, board)
    d = dg.delta_h_defects(H - g, MMPX)
    fails += check("누락 검출", [x["type"] for x in d] == ["missing"],
                   f"{[(x['type'], x['meas']) for x in d]}")

    # 들뜸: 작은 IC 한쪽 끝 0.4 mm (x 방향으로 0 → 0.4 쐐기)
    m = g.copy()
    y0, y1, x0, x1 = int(40 / MMPX) + 20, int(43 / MMPX) + 20, int(3 / MMPX) + 20, int(6 / MMPX) + 20
    m[y0:y1, x0:x1] = 0.5 + np.linspace(0, 0.4, x1 - x0)[None, :]
    H, _ = dg.board_height(render(m), K, board)
    d = dg.delta_h_defects(H - g, MMPX)
    lift = [x for x in d if x["type"] == "lift"]
    ok = len(lift) == 1 and abs(lift[0]["meas"]["lift_mm"] - 0.38) < 0.06 and lift[0]["meas"]["dir"] == "+x"
    fails += check("들뜸 검출 (정답 최대 0.4 mm, 들린 쪽 +x)", ok, f"{[(x['type'], x['meas']) for x in d]}")

    # 위치 이탈: RP2040 을 +x 로 0.5 mm
    m = g.copy(); comp(m, 7, 20, 7, 7, 0.0); comp(m, 7.5, 20, 7, 7, 0.9)
    H, _ = dg.board_height(render(m), K, board)
    d = dg.delta_h_defects(H - g, MMPX, H_mm=H, H_golden=g)
    off = [x for x in d if x["type"] == "offset"]
    ok = len(off) == 1 and abs(off[0]["meas"]["offset_mm"] - 0.5) < 0.1 and len(d) == 1
    fails += check("위치 이탈 검출 (정답 0.5 mm)", ok, f"{[(x['type'], x['meas']) for x in d]}")

    # 휨: 긴 축 bow 0.5 % (끝에서 0.255 mm)
    yy = (np.arange(H_PX)[:, None] - H_PX / 2) * MMPX
    k = 0.005 * 51 / (51 / 2) ** 2
    bow = np.where(board, k * yy ** 2, 0) * np.ones((1, W_PX))
    H, _ = dg.board_height(render(bow), K, board)
    w = dg.warp_metrics(H, board, MMPX, 51, 21)
    fails += check("휨 bow_len (정답 0.50 %)", abs(w["bow_len_pct"] - 0.5) < 0.05, f"{w}")

    # 잡음 0.02 mm 에서도 들뜸 0.4 mm 는 잡히는가 (강건 최대값)
    m = g.copy(); m[y0:y1, x0:x1] = 0.5 + np.linspace(0, 0.4, x1 - x0)[None, :]
    H, _ = dg.board_height(render(m, noise_mm=0.02), K, board)
    d = dg.delta_h_defects(H - g, MMPX, min_area_mm2=0.5)
    lift = [x for x in d if x["type"] == "lift" and x["meas"]["area_mm2"] > 1]
    fails += check("잡음 0.02 mm 에서 들뜸", len(lift) == 1 and abs(lift[0]["meas"]["lift_mm"] - 0.38) < 0.08,
                   f"{[(x['type'], x['meas']['lift_mm'] if 'lift_mm' in x['meas'] else '') for x in lift]}, 전체 덩어리 {len(d)}")

    # 단위 확인: mm 깊이를 넣으면 막는다
    try:
        dg.check_depth_units(render(g) * 1000)
        fails += check("mm 깊이 차단", False)
    except ValueError:
        fails += check("mm 깊이 차단", True)

    # 조각 떨어짐: 보드 모서리 3 × 3 mm 없음
    m = render(g)
    m[20:20 + int(3 / MMPX), 20:20 + int(3 / MMPX)] = CAM_M + 0.00097
    H, _ = dg.board_height(m, K, board)
    loss = dg.board_area_from_depth(H, board)
    true = (int(3 / MMPX) ** 2) / board.sum()
    fails += check("조각 떨어짐 면적", abs(loss - true) < 0.002, f"측정 {loss:.4f}, 정답 {true:.4f}")
    print(f"\n실패 {fails} 개")
    return fails


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
