"""깊이(depth) 기하 측정으로 PCB 불량 판정 (pcb_inspector_algorithm v0.4 기준)

PDF "PCB 불량 판정 알고리즘 v0.4" 의 [0] 깊이 -> 높이, [1] 측정, [2] 점수, [3] 판정 을 그대로 따른다.
학습(신경망) 없이, 정상 보드들로 만든 '정상 높이 지도(H_golden)' 와 비교해서 잰다.

    fit    학습 쪽 정상 보드 -> 보드마다 반듯하게 펴서(정규화) 높이 지도를 쌓고 중앙값 = H_golden
           H_golden 에서 부품이 솟은 덩어리 = 슬롯 표 (자동). PDF 4 장 표의 크기로 부품 이름을 붙인다
           남겨 둔 정상 보드로 측정 잡음(3 sigma)을 재서 x_ok 를 보정한다 (PDF: x_ok = 정상 샘플 측정 잡음의 3 sigma)
    judge  모든 보드: 측정 -> 범주 점수 5 개 (missing / assembly / break / warp / anomaly) -> 판정
           result: NORMAL / REPAIRABLE / SCRAP, 라벨: 0 normal, 1 break(+warp), 2 missing, 3 assembly (PDF 8 장)
           검증 쪽은 정답(보드 이름)과 비교해 정확도, 클래스별 precision / recall / F1, 혼동 행렬, 비용 가중 오류를 낸다

측정 (PDF 3 ~ 4 장)
    missing   슬롯 안 dH 중앙값이 부품 높이의 MISSING_DROP_FRAC 보다 더 내려감 (부품 높이만큼 비어 있음)
    assembly  슬롯마다 이탈(mm), 회전(도), 들뜸 dh(mm, 상위 10 % 평균), 가라앉음(mm, 슬롯 안쪽 dH 중앙값의 부호 반대),
              기울기(도, 부품 윗면 평면 피팅). 가라앉음은 칩이 눌려 들어간 경우: 위에서 본 모양은 같아 RGB(PatchCore)로는 못 잡는다
    break     정상이면 보드가 있어야 할 곳인데 보드가 없는 면적 / 보드 면적. 가장자리나 부품 위면 w_위치 1.5
    warp      빈 기판 높이를 2 차 곡면으로 피팅한 휨(bow, 길이 / 폭 방향) 과 비틀림(twist), %
    anomaly   슬롯 / 파손으로 설명되지 않는 dH 잔차 (판정에 안 넣고 플래그만)

입력: 촬영 폴더들 (run_scene_v4.py --save-images 또는 aoi_replicator.py): aoi_panel_*.png / .json / .npy(깊이, m)
실행 (이 폴더에서, ~/aoi_train_venv 의 python. numpy + opencv 만 쓴다):
    ~/aoi_train_venv/bin/python vision_depth.py              # STEPS 차례로 (fit -> judge)
    ~/aoi_train_venv/bin/python vision_depth.py judge        # 고른 단계만 (명령줄이 STEPS 보다 먼저)

결과 (SAVE_DIR):
    model/depth_model.npz, model/model.json   H_golden, 슬롯 표, 보정된 x_ok / x_ng
    labels/<촬영 폴더>/aoi_panel_*.json        보드별 판정 (PDF 8 장 형식: result, scores, defects)
    results.csv, summary.json                  보드별 측정 / 점수 / 판정, 지표
    images/                                    판정을 그린 패널 사진, 불량 보드의 dH 지도
"""

import csv
import json
import math
import random
import sys
import time
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent

# ============================================================
# 사용자 설정 (여기만 고치면 된다)
# ============================================================
DATA_ROOT = HERE / "out_pictur" / "20261201"
RAW_DIRS = [DATA_ROOT / "raw", DATA_ROOT / "raw_replicator"]   # 촬영 폴더들 (640 x 480). 해상도가 같은 폴더만 함께 넣을 수 있다
SAVE_DIR = DATA_ROOT / "vision_depth"                          # 모든 결과를 여기에
# 다른 데이터로 하려면:
#   RAW_DIRS = [DATA_ROOT / "raw_replicator"];       SAVE_DIR = DATA_ROOT / "vision_depth_640rep"   (640, 1920 과 같은 보드)
#   RAW_DIRS = [DATA_ROOT / "raw_replicator_1920"];  SAVE_DIR = DATA_ROOT / "vision_depth_1920"
#     1920 x 1440 (0.118 mm/px, aoi_replicator.py --resolution 1920x1440 --defect-rate 0.5 --seed 1).
#     같은 보드를 640 x 480 으로 찍은 것보다 검증 정확도 87.9 -> 89.6 %, 정상 오판 3 -> 0 (보드 한 장 판정 4 -> 29 ms)
STEPS = ["fit", "judge"]

VAL_RATIO = 0.2                  # 검증으로 뺄 패널 비율 (패널 단위로 나눈다)
SEED = 0
GOLDEN_CALIB_RATIO = 0.3         # 학습 쪽 정상 보드 가운데 x_ok 보정용으로 남기는 비율 (나머지로 H_golden)
GOLDEN_PER_UNIT = True           # 유닛 자리(0 ~ 5)마다 H_golden 을 따로 (카메라 시차: 높은 부품 윗면이 자리마다 ~1 px 다르게 보인다)

# 카메라 / 보드 (cell_config_v4: AOI 카메라 초점 24 mm, 센서 가로 20.955 mm, 640 px -> 733 px)
FOCAL_PX_AT_640 = 733.0          # 사진 가로 640 px 일 때 초점 거리(px). 다른 해상도면 비례해서 쓴다
BOARD_W_MM, BOARD_L_MM = 21.0, 51.0   # Pico W 판 크기
CANVAS_MARGIN_MM = 1.5           # 보드를 펼 때 둘레에 더 넣는 여유
YAW_SIGN = -1.0                  # json 의 패널 yaw(도)를 사진 회전으로 바꿀 때의 부호. -1 일 때 정상 보드끼리 높이 흩어짐이
                                 # 0.0052 -> 0.0004 mm 로 13 배 작았다 (2026-12-01, raw_replicator, fit 로그의 '흩어짐')
DEPTH_INTERP = "linear"          # 보드를 펼 때 깊이 보간: "linear" (소수점 위치 유지) 또는 "nearest"
DEPTH_NOISE_MM = 0.0             # 깊이에 일부러 넣는 잡음 (PDF 9 장 평가 조건 0 / 0.05 / 0.1 mm). 시뮬레이션 깊이는 잡음 0

# [0] 높이
BOARD_PRESENT_H_MM = -0.5        # 보드 윗면 기준 높이가 이보다 낮으면 '보드 없음' (빈 자리 / 구멍 / 깨진 곳. 아래 판은 -31 mm)
BARE_ABS_MM = 0.2                # 빈 기판(평면 피팅용)으로 보는 |H_golden| 범위
HOLE_H_MM = -0.5                 # 파손으로 보는 높이 (기판 윗면 기준 이보다 낮으면 '보드 없음').
                                 # -5 mm 로 깊게 잡아 보았지만(눌려 들어간 부품 AssembleError1 rf_shield -1.8, AssembleError3 usb -3.5 mm
                                 # 를 파손에서 빼려고) Break2 / Break5 의 깨진 조각이 떨어지지 않고 -0.5 ~ -5 mm 로 처져 있어 놓쳤다.
                                 # 정확도 640: 87.9 -> 84.6 %, 1920: 89.6 -> 88.3 % 로 나빠져 -0.5 로 되돌렸다 (2026-12-01)
FLOOR_CLIP_MM = -1.0            # dH 를 잴 때 이보다 낮은 높이(보드 없음)는 이 값으로 자른다 (구멍 가장자리 1 px 어긋남에 30 mm 가 튀지 않게)

# [1] 슬롯 표 (H_golden 에서 자동)
SLOT_MIN_H_MM = 0.25             # 이보다 솟은 곳을 부품으로 본다
# 크기 기준은 mm 로 적는다 (해상도가 바뀌어도 같은 뜻이 되게). 640 x 480 (0.353 mm/px) 에서 예전 픽셀 값과 같다
SLOT_MIN_AREA_MM2 = 0.75         # 이보다 작은 덩어리는 버린다 (640 에서 6 px)
SLOT_ROI_DILATE_MM = 0.7         # 부품이 밀렸을 때도 잡히게 슬롯 둘레를 넓혀 본다 (640 에서 2 px)
COMP_FRAC = 0.5                  # 슬롯 높이의 이 비율보다 솟은 픽셀 = 부품 (관측)
MISSING_DROP_FRAC = 0.6          # 슬롯 dH 중앙값이 -(높이 x 이 값) 보다 낮으면 누락
TOP_FRAC = 0.10                  # 들뜸 dh = 슬롯 안 dH 상위 10 % 평균 (PDF)
MIN_COMP_AREA_MM2 = 1.0          # 회전 / 기울기는 부품 면적이 이만큼은 있어야 잰다 (640 에서 8 px)

# PDF 4 장 표: 이름 -> (가로 mm, 세로 mm, 높이 mm 또는 None, 중요도 w(A 1.0 / B 0.6), 회전 3 sigma 도, 기울기 x_ok 도)
PART_TABLE = {
    "rf_shield": (9.93, 12.01, 1.68, 1.0, 0.9, 0.5),
    "mcu": (6.94, 6.94, 0.90, 1.0, 1.6, 0.5),
    "usb": (6.80, 6.49, 2.65, 1.0, 1.6, 0.5),
    "button": (5.30, 3.33, None, 0.6, 2.1, 0.7),
    "smps": (3.95, 4.06, None, 1.0, 2.7, 0.5),
    "xtal": (2.59, 3.61, 1.00, 1.0, 3.1, 0.7),
    "diode": (4.29, 1.75, None, 1.0, 2.6, 0.5),
}
ASSEMBLY_KEYS = ("offset", "rotation", "lift", "sink", "tilt")   # S_assembly = 이 측정 점수들의 최댓값
PART_MATCH_TOL = 0.6             # 슬롯 면적이 표의 면적과 이 비율 안으로 맞아야 그 이름을 붙인다. 아니면 slot_k (w 1.0)

# [2] 점수: s = 100 x clip((x - x_ok) / (x_ng - x_ok), 0, 1)  (PDF 5 장 표)
X_OFFSET = (0.10, 0.50)          # 위치 이탈 mm. x_ng 는 '부품 단변의 50 %' 가 더 작으면 그쪽
X_ROT_NG_MIN = 5.0               # 회전 x_ng = max(5.0, 2 x x_ok). x_ok 는 PART_TABLE
X_LIFT = (0.05, 0.50)            # 부품 들뜸 dh mm
X_SINK = (0.05, 0.50)            # 부품 가라앉음 mm (PDF 에는 없다. 들뜸과 같은 기준을 아래 방향으로. 2026-12-01 추가:
                                 #   AssembleErrorMinor3/5/6/7 의 칩이 0.2 ~ 0.5 mm 들어가 있었다)
X_TILT_NG = 5.0                  # 부품 기울기 x_ng 도. x_ok 는 PART_TABLE
X_BOW = (0.30, 0.75)             # 보드 휨 %
X_TWIST = (0.30, 0.75)           # 비틀림 %
WARP_TRIM_MM = 0.10              # 휨 피팅에서 곡면과 이보다 더 다른 픽셀은 국소 변형으로 보고 빼고 다시 맞춘다 (fit_warp)
WARP_TRIM_ITERS = 3              # 빼고 다시 맞추는 횟수
X_DAMAGE = (0.001, 0.02)         # 손상 면적비
X_ANOMALY = (0.10, 0.50)         # 설명 안 되는 dH 잔차 mm (플래그만)
W_POS_EDGE = 1.5                 # 손상이 가장자리 / 부품 위면
EDGE_BAND_MM = 1.0               # 가장자리로 보는 폭
DAMAGE_MIN_AREA_MM2 = 0.37       # 이보다 작은 손상 덩어리는 정렬 잡음으로 보고 버린다 (640 에서 3 px)
ANOMALY_MIN_MM, ANOMALY_MIN_AREA_MM2 = 0.2, 0.5   # 잔차로 보는 높이 차와 최소 면적 (640 에서 4 px)
EXPLAINED_DILATE_MM = 0.7        # 잔차를 볼 때 슬롯 / 손상 둘레를 이만큼 빼고 본다 (640 에서 2 px)
CALIBRATE_X_OK = True            # True: x_ok = max(PDF 값, 정상 보정 보드 측정의 평균 + CALIB_SIGMA x 표준편차)
CALIB_SIGMA = 3.0
NG_OVER_OK_MIN = 2.0             # 보정으로 x_ok 가 커지면 x_ng 를 최소 x_ok 의 이 배로

# [3] 판정 (PDF 6 장)
CATEGORY_BOUND = 40.0            # 범주 점수 경계
MISSING_IS_SCRAP = False         # True: A 부품 누락(S_missing >= 100)도 SCRAP (PDF 6 장 끝의 한 줄 규칙)
COST = {("SCRAP", "NORMAL"): 10, ("REPAIRABLE", "NORMAL"): 5}   # 비용 가중 오류 (정답, 판정). 나머지 오류는 1 (PDF 9 장)

# 출력
SAVE_PANEL_IMAGES = 12           # 판정을 그린 검증 패널 사진 수 (틀린 패널은 모두)
SAVE_DH_MAPS = 24                # 불량 / 틀린 보드의 dH 지도 몇 장

LABEL_NAMES = {0: "normal", 1: "break", 2: "missing", 3: "assemble_error"}    # 정답(촬영 json) 과 판정 라벨 번호가 같다
RESULT_OF_LABEL = {0: "NORMAL", 1: "SCRAP", 2: "REPAIRABLE", 3: "REPAIRABLE"}   # 정답 라벨 -> 정답 result


def log(msg):
    print(f"[depth] {msg}", flush=True)


# ============================================================
# 데이터 읽기 / 나누기
# ============================================================
def load_items():
    """촬영 폴더들의 패널 [(폴더, json 경로, info)]"""
    items = []
    for d in RAW_DIRS:
        for js in sorted(Path(d).glob("aoi_panel_*.json")):
            items.append((Path(d), js, json.loads(js.read_text())))
    if not items:
        sys.exit(f"촬영 결과가 없습니다: {RAW_DIRS}")
    sizes = Counter(tuple(info.get("image_size", [0, 0])) for _, _, info in items)
    if len(sizes) > 1:                                            # 해상도가 다르면 정상 높이 지도(H_golden) 크기가 달라 섞을 수 없다
        sys.exit(f"RAW_DIRS 에 해상도가 다른 사진이 섞여 있습니다: {dict(sizes)}. 같은 해상도 폴더만 넣으세요")
    return items


def split_of(items):
    """패널 단위로 학습 / 검증 (키 = '폴더/파일')"""
    keys = [f"{d.name}/{js.stem}" for d, js, _ in items]
    order = keys[:]
    random.Random(SEED).shuffle(order)
    val = set(order[:max(1, int(round(len(order) * VAL_RATIO)))])
    return {k: ("val" if k in val else "train") for k in keys}


def panel_yaw(info):
    """json 에 적힌 패널 회전(도). 벨트 촬영: panel.yaw_deg, Replicator: panel_yaw_deg"""
    if "panel_yaw_deg" in info:
        return float(info["panel_yaw_deg"])
    return float(info.get("panel", {}).get("yaw_deg", 0.0))


def mm_per_px(info, width):
    """픽셀 하나가 패널 윗면에서 몇 mm 인가 = 카메라~윗면 거리 / 초점(px)"""
    focal = info.get("camera", {}).get("focal_px") or FOCAL_PX_AT_640 * width / 640.0
    return float(info["camera"]["to_panel_top_m"]) * 1000.0 / float(focal)


def load_depth(folder, info, rng):
    """깊이(m). 무효 픽셀은 0 (PDF: 그냥 쓰면 260 mm 이물이 된다 -> 이후 nan 으로 바꾼다). DEPTH_NOISE_MM 만큼 잡음"""
    d = np.load(folder / info["depth"]).astype(np.float32)
    if DEPTH_NOISE_MM > 0:
        valid = d > 0
        d[valid] += rng.normal(0.0, DEPTH_NOISE_MM / 1000.0, valid.sum()).astype(np.float32)
    return d


# ============================================================
# [0] 보드 펴기 (정규화) + 깊이 -> 높이
# ============================================================
class Canvas:
    """보드 한 장을 반듯하게 편 격자. 크기 = 보드 + 여유, 눈금은 원래 사진과 같은 mm/px (늘리거나 줄이지 않는다)"""

    def __init__(self, s):
        self.s = s                                                # mm/px
        self.w = int(round((BOARD_W_MM + 2 * CANVAS_MARGIN_MM) / s))
        self.h = int(round((BOARD_L_MM + 2 * CANVAS_MARGIN_MM) / s))
        m = CANVAS_MARGIN_MM / s
        self.rect = (int(round(m)), int(round(m)), int(round(m + BOARD_W_MM / s)), int(round(m + BOARD_L_MM / s)))   # 보드 자리 (x0, y0, x1, y1)
        x0, y0, x1, y1 = self.rect
        self.board = np.zeros((self.h, self.w), bool)
        self.board[y0:y1, x0:x1] = True
        band = max(1, int(round(EDGE_BAND_MM / s)))
        self.edge = self.board & ~cv2.erode(self.board.astype(np.uint8), np.ones((2 * band + 1, 2 * band + 1), np.uint8)).astype(bool)
        ys, xs = np.mgrid[0:self.h, 0:self.w]
        self.xmm = (xs - self.w / 2) * s                          # 격자 가운데 기준 mm 좌표 (평면 피팅용)
        self.ymm = (ys - self.h / 2) * s

    def px(self, mm):
        """길이 mm -> 픽셀 (최소 1)"""
        return max(1, int(round(mm / self.s)))

    def px_area(self, mm2):
        """면적 mm2 -> 픽셀 수 (최소 1)"""
        return max(1, int(round(mm2 / self.s ** 2)))

    def matrix(self, center, yaw_deg):
        """사진 -> 격자 변환 (2 x 3). 보드 가운데를 격자 가운데로, 패널 회전을 되돌린다"""
        M = cv2.getRotationMatrix2D((float(center[0]), float(center[1])), YAW_SIGN * yaw_deg, 1.0)
        M[0, 2] += self.w / 2 - center[0]
        M[1, 2] += self.h / 2 - center[1]
        return M

    def warp(self, img, M, nearest):
        return cv2.warpAffine(img, M, (self.w, self.h), flags=cv2.INTER_NEAREST if nearest else cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=0)

    def warp_depth(self, depth, M):
        """깊이 펴기. DEPTH_INTERP = "linear" 이면 소수점 픽셀 위치를 살린다 (nearest 는 패널이 0.3 px 만 밀려도
        통째로 1 px 로 반올림돼 0.1 mm 정렬 잡음이 생겼다). 무효(0) 픽셀은 섞이지 않게 먼저 가장 먼 깊이로 채우고,
        무효 표시는 nearest 로 따로 옮겨 다시 0 으로 만든다"""
        if DEPTH_INTERP != "linear":
            return self.warp(depth, M, True)
        valid = depth > 0
        filled = np.where(valid, depth, depth[valid].max() if valid.any() else 0).astype(np.float32)
        out = self.warp(filled, M, False)
        vmask = self.warp(valid.astype(np.uint8), M, True).astype(bool)
        return np.where(vmask, out, 0).astype(np.float32)


def height_map(depth_c, cv):
    """격자 깊이(m) -> H(mm, 보드 윗면 = 0, 위로 +). 무효는 nan.
    기준 깊이 = 가장 넓은 평면(보드 윗면 / 패널 틀)의 깊이. 전체 중앙값은 보드가 크게 깨지면 밀리므로 최빈값으로 잡고 그 근처 중앙값으로 다듬는다 (PDF 2 장 2-pass 의 뜻)"""
    valid = depth_c > 0
    v = depth_c[valid]
    if v.size == 0:
        return np.full(depth_c.shape, np.nan, np.float32)
    bins = np.round(v * 1000.0 / 0.05).astype(np.int64)          # 0.05 mm 칸
    mode = np.bincount(bins - bins.min()).argmax() + bins.min()
    near = v[np.abs(v * 1000.0 - mode * 0.05) < 0.5]
    d_ref = float(np.median(near)) if near.size else float(np.median(v))
    H = np.where(valid, (d_ref - depth_c) * 1000.0, np.nan).astype(np.float32)
    return H


def fit_warp(H, mask, cv):
    """휨 / 비틀림용 2 차 곡면 피팅 (robust). 곡면에서 크게 벗어난 픽셀(국소적으로 꺼지거나 솟은 곳)을 빼고 다시 맞춘다.
    PDF 의 휨은 '보드 전체가 고르게 휜 것'. 그냥 맞추면 부품이 눌리며 그 둘레 기판만 내려간 것(AssembleError3 의 usb)도
    보드 전체 휨으로 계산돼 S_warp 100 -> SCRAP 이 됐다 (2026-12-01). 진짜 휜 보드는 곡면에 잘 맞아 거의 다 남는다.
    빼는 기준 = max(WARP_TRIM_MM, 3 x 잔차의 robust 표준편차) -> 깊이 잡음이 있어도 정상 픽셀을 빼지 않는다"""
    m = mask & np.isfinite(H)
    q = fit_plane(H, m, cv, quadratic=True)
    for _ in range(WARP_TRIM_ITERS):
        if q is None:
            return None
        res = H - (q[0] + q[1] * cv.xmm + q[2] * cv.ymm + q[3] * cv.xmm ** 2 + q[4] * cv.ymm ** 2 + q[5] * cv.xmm * cv.ymm)
        r = res[m]
        sigma = 1.4826 * float(np.median(np.abs(r - np.median(r))))
        keep = m & (np.abs(res) <= max(WARP_TRIM_MM, 3.0 * sigma))
        if keep.sum() < 0.5 * m.sum() or keep.sum() == m.sum():  # 너무 많이 빠지면(진짜 큰 휨) 멈춘다 / 더 뺄 게 없으면 끝
            break
        m = keep
        q = fit_plane(H, m, cv, quadratic=True)
    return q


def fit_plane(H, mask, cv, quadratic=False):
    """mask 픽셀의 높이를 평면 z = a + bx + cy (quadratic: + dx^2 + ey^2 + fxy) 로 최소제곱 피팅. 계수 / None"""
    m = mask & np.isfinite(H)
    if m.sum() < (60 if quadratic else 30):
        return None
    x, y, z = cv.xmm[m], cv.ymm[m], H[m]
    cols = [np.ones_like(x), x, y] + ([x * x, y * y, x * y] if quadratic else [])
    coef, *_ = np.linalg.lstsq(np.stack(cols, 1), z, rcond=None)
    return coef


def board_height(H, cv, bare):
    """보드 평면 기준 높이: 빈 기판 픽셀로 평면을 맞춰 빼낸다 (PDF: 벨트 기준으로 찾고, 보드 평면 기준으로 잰다)"""
    coef = fit_plane(H, bare, cv)
    if coef is None:
        return H.copy(), None
    return (H - (coef[0] + coef[1] * cv.xmm + coef[2] * cv.ymm)).astype(np.float32), coef


def rectify_panel(folder, info, rng, with_rgb=False):
    """패널 사진 하나 -> 보드마다 (unit, 격자 깊이, 격자 색, 변환 행렬, Canvas)"""
    depth = load_depth(folder, info, rng)
    h, w = depth.shape
    s = mm_per_px(info, w)
    cv = Canvas(s)
    yaw = panel_yaw(info)
    rgb = cv2.imread(str(folder / info["image"])) if with_rgb else None
    out = []
    for u in info["units"]:
        M = cv.matrix(u["center_px"], yaw)
        out.append((u, cv.warp_depth(depth, M), cv.warp(rgb, M, False) if with_rgb else None, M, cv))
    return out


# ============================================================
# [1] fit: H_golden, 슬롯 표, x_ok 보정
# ============================================================
def golden_key(unit):
    return int(unit) if GOLDEN_PER_UNIT else -1


def make_slots(Hg, P, cv):
    """H_golden 에서 솟은 덩어리 = 부품 슬롯. 면적으로 PDF 표의 이름을 붙인다"""
    comp = ((Hg > SLOT_MIN_H_MM) & (P > 0.5)).astype(np.uint8)
    comp = cv2.morphologyEx(comp, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
    n, lab, stats, cents = cv2.connectedComponentsWithStats(comp, connectivity=8)
    slots = []
    for k in range(1, n):
        if stats[k, cv2.CC_STAT_AREA] < cv.px_area(SLOT_MIN_AREA_MM2):
            continue
        mask = lab == k
        if np.median(Hg[mask]) < SLOT_MIN_H_MM:                   # 가장자리만 살짝 솟은 잡음 덩어리
            continue
        ys, xs = np.nonzero(mask)
        (cx, cy), (rw, rh), ang = cv2.minAreaRect(np.stack([xs, ys], 1).astype(np.float32))
        slots.append(dict(mask=mask, area_px=int(mask.sum()), area_mm2=float(mask.sum() * cv.s ** 2),
                          height_mm=float(np.median(Hg[mask])), center_px=[float(xs.mean()), float(ys.mean())],
                          size_mm=sorted([float(rw * cv.s), float(rh * cv.s)]), angle_deg=float(ang)))
    # 이름: 면적 + (표에 높이가 있으면) 높이가 비슷한 것부터 짝짓기 (같은 이름은 한 번만).
    #   이름은 중요도 w 와 회전 / 기울기 x_ok 를 고르는 데만 쓴다. 틀려도 측정 자체는 같다
    pairs = []
    for i, sl in enumerate(slots):
        for name, (pw, pl, ph, w, rot, tilt) in PART_TABLE.items():
            ratio = sl["area_mm2"] / (pw * pl)
            if abs(ratio - 1.0) <= PART_MATCH_TOL:
                cost = abs(math.log(ratio)) + (abs(sl["height_mm"] - ph) / max(ph, 0.5) if ph else 0.3)
                pairs.append((cost, i, name))
    used_s, used_n = set(), set()
    for _, i, name in sorted(pairs):
        if i in used_s or name in used_n:
            continue
        slots[i]["name"] = name
        used_s.add(i)
        used_n.add(name)
    for i, sl in enumerate(slots):
        sl.setdefault("name", f"slot_{i}")
        pw, pl, ph, w, rot, tilt = PART_TABLE.get(sl["name"], (None, None, None, 1.0, 3.0, 0.5))
        short = min(sl["size_mm"])
        sl["weight"] = w
        sl["x"] = dict(offset=[X_OFFSET[0], min(X_OFFSET[1], max(0.5 * short, X_OFFSET[0] * 2))],
                       rotation=[rot, max(X_ROT_NG_MIN, 2 * rot)], lift=list(X_LIFT), sink=list(X_SINK),
                       tilt=[tilt, X_TILT_NG])
    return slots


def score(x, ok_ng):
    """PDF 5 장: s = 100 x clip((x - x_ok) / (x_ng - x_ok), 0, 1). 잴 수 없으면(None) 0"""
    if x is None or not np.isfinite(x):
        return 0.0
    ok, ng = ok_ng
    return float(100.0 * np.clip((x - ok) / max(ng - ok, 1e-9), 0.0, 1.0))


def min_rect_angle(mask):
    ys, xs = np.nonzero(mask)
    if len(xs) < 3:
        return None
    return cv2.minAreaRect(np.stack([xs, ys], 1).astype(np.float32))[2]


def angle_diff(a, b):
    """minAreaRect 각도 차 (90 도 주기: 직사각형은 90 도 돌려도 같은 모양)"""
    d = abs(a - b) % 90.0
    return min(d, 90.0 - d)


def measure(depth_c, gm, cv):
    """보드 한 장 측정 -> dict (슬롯별 측정, 손상, 휨, 잔차). gm: 그 자리의 골든 (Hg, P, bare, slots, board_x)"""
    Hg, P, bare, slots = gm["Hg"], gm["P"], gm["bare"], gm["slots"]
    H = height_map(depth_c, cv)
    Hb, plane = board_height(H, cv, bare)
    # dH 는 '보드 없음' 높이를 FLOOR_CLIP_MM 에서 자르고 비교한다. 자르지 않으면 보드 가장자리에 걸친 부품(usb)이나
    # 구멍 둘레에서 1 px 만 어긋나도 구멍(-31 mm)과 부품(+2.4 mm)이 맞물려 dH 가 30 mm 넘게 튄다
    dH = np.maximum(Hb, FLOOR_CLIP_MM) - np.maximum(Hg, FLOOR_CLIP_MM)
    valid = np.isfinite(Hb)
    present_now = valid & (H > BOARD_PRESENT_H_MM)
    out = dict(slots=[], plane=None if plane is None else [float(c) for c in plane])

    # --- 슬롯 (누락 / 조립)
    kernel = np.ones((2 * cv.px(SLOT_ROI_DILATE_MM) + 1,) * 2, np.uint8)
    min_shape = cv.px_area(MIN_COMP_AREA_MM2)
    for si, sl in enumerate(slots):
        M, h = sl["mask"], sl["height_mm"]
        others = np.zeros_like(M)
        for sj, o in enumerate(slots):
            if sj != si:
                others |= o["mask"]
        others = cv2.dilate(others.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        roi = cv2.dilate(M.astype(np.uint8), kernel).astype(bool) & ~(others & ~M)   # 둘레를 넓히되 이웃 부품 자리는 뺀다
        r = dict(name=sl["name"], missing=False, offset=None, rotation=None, lift=None, sink=None, tilt=None)
        drop = np.nanmedian(dH[M]) if np.isfinite(dH[M]).any() else -h
        r["drop_mm"] = float(drop)
        if drop < -MISSING_DROP_FRAC * h:                         # 부품 높이만큼 비어 있다 = 누락
            r["missing"] = True
            out["slots"].append(r)
            continue
        obs = roi & valid & (Hb > COMP_FRAC * h)                  # 지금 보이는 부품
        ref = roi & (Hg > COMP_FRAC * h)                          # 정상이면 보일 부품
        if obs.sum() >= 3 and ref.sum() >= 3:
            oy, ox = np.nonzero(obs)
            ry, rx = np.nonzero(ref)
            r["offset"] = float(math.hypot(ox.mean() - rx.mean(), oy.mean() - ry.mean()) * cv.s)
        if obs.sum() >= min_shape:
            a, b = min_rect_angle(obs), min_rect_angle(ref)
            if a is not None and b is not None:
                r["rotation"] = angle_diff(a, b)
            core = cv2.erode(obs.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)   # 부품 옆면 픽셀 빼고 윗면만
            coef = fit_plane(Hb, core, cv) if core.sum() >= min_shape else None
            if coef is not None:
                r["tilt"] = float(math.degrees(math.atan(math.hypot(coef[1], coef[2]))))
        sel = (M | obs) & np.isfinite(dH)
        if sel.any():
            v = np.sort(dH[sel])[::-1]
            r["lift"] = float(v[:max(1, int(round(len(v) * TOP_FRAC)))].mean())
        # 가라앉음: 슬롯 안쪽(가장자리 1 px 뺌: 정렬이 조금만 어긋나도 부품 옆면에서 dH 가 크게 음수가 된다)의 dH 중앙값, 부호 반대.
        #   칩이 눌리면 윗면 전체가 고르게 내려간다 -> 중앙값. (하위 10 % 평균으로 했더니 usb 구멍 / smps 윗면 굴곡 때문에
        #   정상 보드도 1 ~ 2 mm 로 재져서 x_ok 가 부풀었다: 2026-12-01)
        core = cv2.erode(M.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        core = core if core.sum() >= 5 else M
        v = dH[core & np.isfinite(dH)]
        if v.size:
            r["sink"] = float(max(0.0, -np.median(v)))
        out["slots"].append(r)

    # --- 파손: 정상이면 보드가 있는 곳(P, 가장자리 1 px 안쪽)인데 지금 보드가 없다 (HOLE_H_MM 보다 낮거나 무효)
    #   한계: 깨진 조각이 처진 것(Break2/5)과 부품이 눌려 들어간 것(AssembleError1/3)이 같은 높이대라 깊이만으로는 못 가른다
    P_in = cv2.erode((P > 0.5).astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool) & cv.board
    hole_now = ~valid | (H < HOLE_H_MM)
    dmg = (P_in & hole_now).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(dmg, connectivity=8)
    keep = np.zeros_like(dmg, bool)
    for k in range(1, n):
        if stats[k, cv2.CC_STAT_AREA] >= cv.px_area(DAMAGE_MIN_AREA_MM2):
            keep |= lab == k
    slot_any = np.zeros_like(keep)
    for sl in slots:
        slot_any |= sl["mask"]
    out["damage_ratio"] = float(keep.sum() * cv.s ** 2 / (BOARD_W_MM * BOARD_L_MM))
    out["damage_area_mm2"] = float(keep.sum() * cv.s ** 2)
    out["damage_w_pos"] = W_POS_EDGE if (keep & (cv.edge | slot_any)).any() else 1.0
    out["damage_mask"] = keep

    # --- 휨 / 비틀림: 빈 기판 높이(H, 평면 빼기 전)를 2 차 곡면으로
    q = fit_warp(H, bare & present_now, cv)
    if q is not None:
        L, Wd = BOARD_L_MM, BOARD_W_MM
        out["bow_len_pct"] = float(abs(q[4]) * (L / 2) ** 2 / L * 100.0)     # 길이 방향 처짐(sagitta) / 길이
        out["bow_wid_pct"] = float(abs(q[3]) * (Wd / 2) ** 2 / Wd * 100.0)
        out["twist_pct"] = float(abs(q[5]) * (L / 2) * (Wd / 2) / math.hypot(L, Wd) * 100.0)
    else:
        out["bow_len_pct"] = out["bow_wid_pct"] = out["twist_pct"] = None

    # --- 잔차 (이물 등): 슬롯 둘레 / 손상 / 보드 밖을 뺀 곳의 |dH|
    explained = cv2.dilate((slot_any | keep).astype(np.uint8), np.ones((2 * cv.px(EXPLAINED_DILATE_MM) + 1,) * 2, np.uint8)).astype(bool)
    res = valid & P_in & present_now & ~explained & (np.abs(dH) > ANOMALY_MIN_MM)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(res.astype(np.uint8), connectivity=8)
    vals = [float(np.abs(dH[lab == k]).mean()) for k in range(1, n) if stats[k, cv2.CC_STAT_AREA] >= cv.px_area(ANOMALY_MIN_AREA_MM2)]
    out["residual_mm"] = max(vals) if vals else 0.0
    out["dH"] = dH
    return out


def build_golden(stack_H, stack_P, cv):
    """정상 보드 높이 지도들의 중앙값 = H_golden, 보드가 있는 비율 = P"""
    Hg = np.nanmedian(np.stack(stack_H), 0).astype(np.float32)
    P = np.mean(np.stack(stack_P), 0).astype(np.float32)
    Hg = np.where(np.isfinite(Hg), Hg, BOARD_PRESENT_H_MM - 30.0).astype(np.float32)
    bare = (P > 0.9) & (np.abs(Hg) < BARE_ABS_MM) & cv.board
    bare = cv2.erode(bare.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    return Hg, P, bare


def step_fit():
    items = load_items()
    split = split_of(items)
    rng = np.random.default_rng(SEED)
    normals = [(d, js, info, u) for d, js, info in items if split[f"{d.name}/{js.stem}"] == "train"
               for u in info["units"] if int(u["label"]) == 0]
    random.Random(SEED).shuffle(normals)
    n_cal = int(round(len(normals) * GOLDEN_CALIB_RATIO))
    calib, gold = normals[:n_cal], normals[n_cal:]
    log(f"학습 쪽 정상 보드 {len(normals)} 장: H_golden {len(gold)} 장, x_ok 보정 {len(calib)} 장")

    # 1) 1 차 높이 지도 (평면 피팅은 '거의 0 높이' 픽셀로) -> 자리별 중앙값
    def first_pass(rows):
        st = defaultdict(lambda: ([], []))
        cv = None
        by_panel = defaultdict(list)
        for d, js, info, u in rows:
            by_panel[(d, js)].append(int(u["unit"]))
        for (d, js), units in by_panel.items():
            info = json.loads(js.read_text())
            for u, dc, _, _, cv in rectify_panel(d, info, rng):
                if int(u["unit"]) not in units:
                    continue
                H = height_map(dc, cv)
                Hb, _ = board_height(H, cv, cv.board & (np.abs(H) < 0.3))
                k = golden_key(u["unit"])
                st[k][0].append(Hb)
                st[k][1].append((H > BOARD_PRESENT_H_MM).astype(np.float32))
        return st, cv

    st, cv = first_pass(gold)
    golden = {}
    for k, (hs, ps) in sorted(st.items()):
        Hg, P, bare = build_golden(hs, ps, cv)
        golden[k] = dict(Hg=Hg, P=P, bare=bare, n=len(hs))
    # 2) 2 차: 골든의 빈 기판으로 평면을 다시 맞춰 골든을 다시 만든다
    st2 = defaultdict(lambda: ([], []))
    by_panel = defaultdict(list)
    for d, js, info, u in gold:
        by_panel[(d, js)].append(int(u["unit"]))
    for (d, js), units in by_panel.items():
        info = json.loads(js.read_text())
        for u, dc, _, _, cv in rectify_panel(d, info, rng):
            if int(u["unit"]) not in units:
                continue
            k = golden_key(u["unit"])
            H = height_map(dc, cv)
            Hb, _ = board_height(H, cv, golden[k]["bare"])
            st2[k][0].append(Hb)
            st2[k][1].append((H > BOARD_PRESENT_H_MM).astype(np.float32))
    for k, (hs, ps) in sorted(st2.items()):
        Hg, P, bare = build_golden(hs, ps, cv)
        spread = float(np.nanmedian(np.nanstd(np.stack(hs), 0)[bare]))
        slots = make_slots(Hg, P, cv)
        golden[k] = dict(Hg=Hg, P=P, bare=bare, slots=slots, n=len(hs))
        log(f"골든 {'유닛 ' + str(k) if k >= 0 else '공통'}: 정상 {len(hs)} 장, 빈 기판 높이 흩어짐(중앙값) {spread:.4f} mm, 슬롯 {len(slots)} 개: "
            + ", ".join(f"{s['name']}({s['height_mm']:.2f} mm, {s['area_mm2']:.1f} mm2)" for s in slots))

    # 3) x_ok 보정: 남겨 둔 정상 보드를 재서 측정 잡음 3 sigma
    meas = defaultdict(list)                                      # (자리, 슬롯 이름, 측정) -> 값들
    board_meas = defaultdict(list)
    by_panel = defaultdict(list)
    for d, js, info, u in calib:
        by_panel[(d, js)].append(int(u["unit"]))
    for (d, js), units in by_panel.items():
        info = json.loads(js.read_text())
        for u, dc, _, _, cv in rectify_panel(d, info, rng):
            if int(u["unit"]) not in units:
                continue
            k = golden_key(u["unit"])
            m = measure(dc, golden[k], cv)
            for r in m["slots"]:
                for key in ASSEMBLY_KEYS:
                    if r[key] is not None:
                        meas[(k, r["name"], key)].append(abs(r[key]))
            for key in ("damage_ratio", "bow_len_pct", "bow_wid_pct", "twist_pct", "residual_mm"):
                if m.get(key) is not None:
                    board_meas[key].append(m[key])
    calib_info = {}
    board_x = dict(damage=list(X_DAMAGE), bow=list(X_BOW), twist=list(X_TWIST), anomaly=list(X_ANOMALY))
    if CALIBRATE_X_OK:
        for k, g in golden.items():
            for sl in g["slots"]:
                for key in ASSEMBLY_KEYS:
                    v = meas.get((k, sl["name"], key), [])
                    if len(v) >= 5:
                        noise = float(np.mean(v) + CALIB_SIGMA * np.std(v))
                        ok, ng = sl["x"][key]
                        new_ok = max(ok, noise)
                        sl["x"][key] = [new_ok, max(ng, new_ok * NG_OVER_OK_MIN)]
                        calib_info[f"{k}/{sl['name']}/{key}"] = dict(n=len(v), noise_3s=round(noise, 4), pdf=[ok, ng], x=sl["x"][key])
        for key, bkey in (("damage_ratio", "damage"), ("bow_len_pct", "bow"), ("twist_pct", "twist"), ("residual_mm", "anomaly")):
            v = board_meas.get(key, [])
            if len(v) >= 5:
                noise = float(np.mean(v) + CALIB_SIGMA * np.std(v))
                ok, ng = board_x[bkey]
                new_ok = max(ok, noise)
                board_x[bkey] = [new_ok, max(ng, new_ok * NG_OVER_OK_MIN)]
                calib_info[f"board/{bkey}"] = dict(n=len(v), noise_3s=round(noise, 5), pdf=[ok, ng], x=board_x[bkey])
    raised = {k: v for k, v in calib_info.items() if v["noise_3s"] > v["pdf"][0]}
    log(f"x_ok 보정: 측정 {len(calib_info)} 개 가운데 정상 잡음(3 sigma)이 PDF x_ok 보다 커서 올린 것 {len(raised)} 개")
    for k, v in list(raised.items())[:15]:
        log(f"  {k}: PDF {[round(a, 4) for a in v['pdf']]} -> 정상 잡음 {v['noise_3s']} -> x_ok/x_ng {[round(a, 4) for a in v['x']]}")

    # 4) 저장
    mdir = SAVE_DIR / "model"
    mdir.mkdir(parents=True, exist_ok=True)
    arrays = {}
    meta = dict(settings=settings_dict(), board_x=board_x, canvas=dict(w=cv.w, h=cv.h, mm_per_px=cv.s, rect=cv.rect),
                golden={}, calibration=calib_info)
    for k, g in golden.items():
        arrays[f"Hg_{k}"], arrays[f"P_{k}"], arrays[f"bare_{k}"] = g["Hg"], g["P"], g["bare"]
        for i, sl in enumerate(g["slots"]):
            arrays[f"slot_{k}_{i}"] = sl["mask"]
        meta["golden"][str(k)] = dict(n=g["n"], slots=[{kk: vv for kk, vv in sl.items() if kk != "mask"} for sl in g["slots"]])
    np.savez_compressed(mdir / "depth_model.npz", **arrays)
    (mdir / "model.json").write_text(json.dumps(meta, ensure_ascii=False, indent=1))
    save_golden_picture(golden, cv, mdir / "golden.png")
    log(f"모델 저장: {mdir}")


def settings_dict():
    """이 실행의 사용자 설정 (대문자 전역변수) 을 모델과 함께 남긴다"""
    keep = (int, float, str, bool, list, tuple, Path, type(None))
    return {k: json.loads(json.dumps(v, default=str)) for k, v in globals().items()
            if k.isupper() and k != "HERE" and isinstance(v, keep)}


def load_model():
    mdir = SAVE_DIR / "model"
    if not (mdir / "model.json").is_file():
        sys.exit(f"{mdir} 에 모델이 없습니다. fit 단계를 먼저 돌리세요")
    meta = json.loads((mdir / "model.json").read_text())
    arr = np.load(mdir / "depth_model.npz")
    golden = {}
    for k, g in meta["golden"].items():
        k = int(k)
        slots = []
        for i, sl in enumerate(g["slots"]):
            sl = dict(sl)
            sl["mask"] = arr[f"slot_{k}_{i}"]
            slots.append(sl)
        golden[k] = dict(Hg=arr[f"Hg_{k}"], P=arr[f"P_{k}"], bare=arr[f"bare_{k}"], slots=slots, n=g["n"])
    return golden, meta


# ============================================================
# [2] 점수, [3] 판정
# ============================================================
def judge_board(m, gm, board_x):
    """측정 -> 범주 점수 5 개 -> result / 라벨 + 불량 목록 (PDF 5 ~ 6 장, 8 장 출력 형식)"""
    defects = []
    s_missing, s_assembly = 0.0, 0.0
    slot_x = {sl["name"]: sl for sl in gm["slots"]}
    for r in m["slots"]:
        sl = slot_x[r["name"]]
        if r["missing"]:
            s_missing += sl["weight"] * 100.0                     # S_missing = min(100, sum w_부품 x 100)
            defects.append(dict(slot=r["name"], type="missing", drop_mm=round(r["drop_mm"], 3), expected_mm=round(sl["height_mm"], 3)))
            continue
        sc = {key: score(r[key], sl["x"][key]) for key in ASSEMBLY_KEYS}
        top = max(sc, key=sc.get)
        s_assembly = max(s_assembly, sc[top])                     # S_assembly = max(이탈, 회전, 들뜸, 가라앉음, 기울기)
        if sc[top] > 0:
            defects.append(dict(slot=r["name"], type={"offset": "shift", "rotation": "rotate", "lift": "lift", "sink": "sink", "tilt": "tilt"}[top],
                                **{k2: (None if r[k2] is None else round(r[k2], 3)) for k2 in ASSEMBLY_KEYS},
                                score=round(sc[top], 1)))
    s_missing = min(100.0, s_missing)
    s_break = min(100.0, score(m["damage_ratio"], board_x["damage"]) * m["damage_w_pos"])   # 면적비 x w_위치
    if s_break > 0:
        defects.append(dict(slot="board", type="break", area_mm2=round(m["damage_area_mm2"], 2), area_ratio=round(m["damage_ratio"], 4),
                            w_pos=m["damage_w_pos"], score=round(s_break, 1)))
    s_warp = max(score(m["bow_len_pct"], board_x["bow"]), score(m["bow_wid_pct"], board_x["bow"]), score(m["twist_pct"], board_x["twist"]))
    if s_warp > 0:
        defects.append(dict(slot="board", type="warp", bow_len_pct=m["bow_len_pct"], bow_wid_pct=m["bow_wid_pct"], twist_pct=m["twist_pct"],
                            score=round(s_warp, 1)))
    s_anomaly = score(m["residual_mm"], board_x["anomaly"])       # 판정에 안 넣는다 (플래그)
    scores = dict(missing=round(s_missing, 1), assembly=round(s_assembly, 1), **{"break": round(s_break, 1)},
                  warp=round(s_warp, 1), anomaly=round(s_anomaly, 1))
    # 판정: 범주마다 경계 40. 휨 / 파손 -> 폐기, 누락 / 조립 -> 수리 (PDF 6 장)
    if max(s_break, s_warp) >= CATEGORY_BOUND or (MISSING_IS_SCRAP and s_missing >= 100.0):
        result = "SCRAP"
    elif max(s_missing, s_assembly) >= CATEGORY_BOUND:
        result = "REPAIRABLE"
    else:
        result = "NORMAL"
    # 라벨 (PDF 8 장 ⑦): NORMAL -> 0, 그 외는 그 result 안에서 점수가 가장 높은 범주
    if result == "NORMAL":
        label = 0
    elif result == "SCRAP" and max(s_break, s_warp) >= CATEGORY_BOUND:
        label = 1
    else:
        label = 2 if s_missing >= s_assembly else 3
    return result, label, scores, defects


# ============================================================
# judge: 모든 보드 판정 + 검증 지표
# ============================================================
def prf(tp, fp, fn):
    p = tp / (tp + fp) if tp + fp else 0.0
    r = tp / (tp + fn) if tp + fn else 0.0
    return p, r, (2 * p * r / (p + r) if p + r else 0.0)


def metrics(rows, classes, tkey, pkey):
    per = {}
    for c in classes:
        tp = sum(r[tkey] == c and r[pkey] == c for r in rows)
        fp = sum(r[tkey] != c and r[pkey] == c for r in rows)
        fn = sum(r[tkey] == c and r[pkey] != c for r in rows)
        p, rc, f = prf(tp, fp, fn)
        per[c] = dict(precision=round(p, 4), recall=round(rc, 4), f1=round(f, 4), support=tp + fn)
    n = max(len(rows), 1)
    cm = {t: dict(Counter(r[pkey] for r in rows if r[tkey] == t)) for t in classes}
    return dict(accuracy=round(sum(r[tkey] == r[pkey] for r in rows) / n, 4), macro_f1=round(float(np.mean([per[c]["f1"] for c in classes])), 4),
                weighted_f1=round(float(sum(per[c]["f1"] * per[c]["support"] for c in classes) / n), 4), per_class=per, confusion=cm)


def print_metrics(title, m, classes):
    log(f"{title}: 정확도 {m['accuracy']:.3f}, macro F1 {m['macro_f1']:.3f}, weighted F1 {m['weighted_f1']:.3f}")
    log("  혼동 행렬 (행 = 정답, 열 = 판정)")
    log("  " + " " * 16 + "".join(f"{c[:10]:>11s}" for c in classes))
    for t in classes:
        log(f"  {t:16s}" + "".join(f"{m['confusion'][t].get(c, 0):>11d}" for c in classes))
    log(f"  {'':16s}{'precision':>11s}{'recall':>11s}{'F1':>11s}{'보드 수':>9s}")
    for c in classes:
        v = m["per_class"][c]
        log(f"  {c:16s}{v['precision']:>11.3f}{v['recall']:>11.3f}{v['f1']:>11.3f}{v['support']:>11d}")


def dh_color(dH, lo=-1.0, hi=1.0):
    """dH(mm) -> 색 (파랑 = 낮음, 빨강 = 높음)"""
    v = np.nan_to_num(np.clip((dH - lo) / (hi - lo), 0, 1), nan=0.5)
    return cv2.applyColorMap((v * 255).astype(np.uint8), cv2.COLORMAP_JET)


def save_golden_picture(golden, cv, path):
    tiles = []
    for k, g in sorted(golden.items()):
        t = dh_color(g["Hg"], -0.5, 3.0)
        for sl in g["slots"]:
            cnts, _ = cv2.findContours(sl["mask"].astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            cv2.drawContours(t, cnts, -1, (255, 255, 255), 1)
        t = cv2.resize(t, (t.shape[1] * 3, t.shape[0] * 3), interpolation=cv2.INTER_NEAREST)
        for sl in g["slots"]:
            cv2.putText(t, sl["name"][:6], (int(sl["center_px"][0] * 3) - 10, int(sl["center_px"][1] * 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.3, (255, 255, 255), 1)
        cv2.putText(t, f"unit {k}" if k >= 0 else "all", (3, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
        tiles.append(t)
    cv2.imwrite(str(path), np.hstack(tiles))


def step_judge():
    golden, meta = load_model()
    board_x = meta["board_x"]
    items = load_items()
    split = split_of(items)
    rng = np.random.default_rng(SEED + 1)
    rows, t0, n_boards = [], time.time(), 0
    (SAVE_DIR / "images" / "dh").mkdir(parents=True, exist_ok=True)
    (SAVE_DIR / "images" / "panels").mkdir(parents=True, exist_ok=True)
    panels_saved = dh_saved = 0
    colors = {"NORMAL": (0, 200, 0), "REPAIRABLE": (0, 190, 255), "SCRAP": (0, 0, 255)}
    for d, js, info in items:
        key = f"{d.name}/{js.stem}"
        sp = split[key]
        boards = rectify_panel(d, info, rng, with_rgb=True)
        out_units, wrong_panel = [], False
        img = cv2.imread(str(d / info["image"]))
        for u, dc, rgb_c, M, cv in boards:
            t1 = time.time()
            gm = golden[golden_key(u["unit"])]
            m = measure(dc, gm, cv)
            result, label, scores, defects = judge_board(m, gm, board_x)
            n_boards += 1
            gt = int(u["label"])
            row = dict(split=sp, folder=d.name, panel=js.stem, unit=u["unit"], board=u["board"],
                       truth=LABEL_NAMES[gt], pred=LABEL_NAMES[label], truth_result=RESULT_OF_LABEL[gt], pred_result=result,
                       ok=int(gt == label), **{f"S_{k}": v for k, v in scores.items()},
                       damage_ratio=round(m["damage_ratio"], 5), bow_len_pct=m["bow_len_pct"] and round(m["bow_len_pct"], 4),
                       residual_mm=round(m["residual_mm"], 3), ms=round((time.time() - t1) * 1000, 2),
                       defects="; ".join(f"{x['slot']}:{x['type']}" for x in defects))
            rows.append(row)
            out_units.append(dict(unit=u["unit"], board=u["board"], truth=LABEL_NAMES[gt], result=result, label=label,
                                  scores=scores, defects=defects, depth_missing=False))
            wrong_panel |= gt != label
            # 그림: 패널 위 보드 테두리 (격자의 보드 자리를 사진으로 되돌려 그린다)
            Minv = cv2.invertAffineTransform(M)
            x0, y0, x1, y1 = cv.rect
            pts = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], np.float32)
            pts = (pts @ Minv[:, :2].T + Minv[:, 2]).astype(np.int32)
            cv2.polylines(img, [pts], True, colors[result], 1)
            txt = f"{LABEL_NAMES[label][:6]}" + ("" if gt == label else f" (gt {LABEL_NAMES[gt][:6]})")
            cv2.putText(img, txt, (int(pts[:, 0].min()), int(pts[:, 1].min()) - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.28,
                        colors[result] if gt == label else (255, 0, 255), 1)
            if sp == "val" and dh_saved < SAVE_DH_MAPS and (gt != 0 or label != 0):
                tile = np.hstack([cv2.resize(rgb_c, None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST),
                                  cv2.resize(dh_color(m["dH"]), None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST)])
                cv2.putText(tile, f"{u['board']} -> {result}/{LABEL_NAMES[label]}", (3, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 255, 255), 1)
                cv2.imwrite(str(SAVE_DIR / "images" / "dh" / f"{d.name}_{js.stem}_u{u['unit']}.png"), tile)
                dh_saved += 1
        ldir = SAVE_DIR / "labels" / d.name
        ldir.mkdir(parents=True, exist_ok=True)
        (ldir / f"{js.stem}.json").write_text(json.dumps(dict(image=info["image"], split=sp, units=out_units), ensure_ascii=False, indent=1))
        if sp == "val" and (panels_saved < SAVE_PANEL_IMAGES or wrong_panel):
            cv2.imwrite(str(SAVE_DIR / "images" / "panels" / f"{d.name}_{js.stem}.png"), img)
            panels_saved += 1
    sec = time.time() - t0
    with open(SAVE_DIR / "results.csv", "w", newline="") as fp:
        wr = csv.DictWriter(fp, fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)

    classes = list(LABEL_NAMES.values())
    res_classes = ["NORMAL", "REPAIRABLE", "SCRAP"]
    summary = dict(boards=len(rows), seconds_per_board_ms=round(sec / max(n_boards, 1) * 1000, 2), depth_noise_mm=DEPTH_NOISE_MM)
    for sp in ("val", "train"):
        rs = [r for r in rows if r["split"] == sp]
        ml = metrics(rs, classes, "truth", "pred")
        mr = metrics(rs, res_classes, "truth_result", "pred_result")
        cost = sum(COST.get((r["truth_result"], r["pred_result"]), 1) for r in rs if r["truth_result"] != r["pred_result"])
        summary[sp] = dict(boards=len(rs), label=ml, result=mr, cost_weighted_errors=cost)
        if sp == "val":
            log(f"===== 검증 보드 {len(rs)} 개 (깊이 잡음 {DEPTH_NOISE_MM} mm) =====")
            print_metrics("라벨 4 종", ml, classes)
            print_metrics("result 3 종", mr, res_classes)
            log(f"  비용 가중 오류 {cost} (폐기 -> 정상 10, 수리 -> 정상 5, 그 외 1)")
            # 보드 종류별 (Minor / incline 등)
            g = defaultdict(Counter)
            for r in rs:
                if r["truth"] == "normal":
                    continue
                kind = r["board"].replace("PicoW_", "").rstrip("0123456789")
                kind = "incline6" if kind.startswith("incline6") else kind
                g[(r["truth"], kind)][r["pred"]] += 1
            log("  불량 보드 종류별 판정")
            for (t, kind), c in sorted(g.items()):
                log(f"    {t:15s} {kind:22s} " + ", ".join(f"{p} {n}" for p, n in c.most_common()))
    tr = summary["train"]
    log(f"(참고) 학습 쪽 보드 {tr['boards']} 개: 라벨 정확도 {tr['label']['accuracy']:.3f}, macro F1 {tr['label']['macro_f1']:.3f}")
    log(f"보드 한 장 판정 {summary['seconds_per_board_ms']} ms")
    (SAVE_DIR / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=1))
    log(f"결과: {SAVE_DIR}")


STEP_FUNCS = {"fit": step_fit, "judge": step_judge}

if __name__ == "__main__":
    steps = sys.argv[1:] or STEPS
    bad = [s for s in steps if s not in STEP_FUNCS]
    if bad:
        sys.exit(f"모르는 단계: {bad}. 쓸 수 있는 단계: {list(STEP_FUNCS)}")
    SAVE_DIR.mkdir(parents=True, exist_ok=True)
    log(f"촬영 폴더 {[str(d) for d in RAW_DIRS]}, 결과 폴더 {SAVE_DIR}, 단계 {steps}")
    for s in steps:
        t0 = time.time()
        log(f"===== {s} =====")
        STEP_FUNCS[s]()
        log(f"===== {s} 끝 ({time.time() - t0:.0f} 초) =====")
