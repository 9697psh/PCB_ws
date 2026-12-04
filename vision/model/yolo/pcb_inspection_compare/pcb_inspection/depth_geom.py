# ============================================================
# TODO: 실제 환경 확정 후 확인할 항목
# 1. Depth 단위 및 Camera Intrinsic Matrix(K)
# 2. RGB와 Depth의 픽셀 정렬 상태
# 3. 정상 부품별 실제 높이 및 표면 형상
# 4. RANSAC 평면 추정 허용 오차
# 5. 작은 부품의 유효 Depth 픽셀 수
# 6. 기판 휨 및 기울기 측정 정확도 검증
# 7. 실제 깊이 카메라 잡음(약 0.1 mm)을 넣은 시험
# ============================================================

import cv2
import numpy as np

import config
from align import OUTPUT_SIZE, TARGET_MM_PER_PIXEL
from slots import load_reference_slots

CFG = config.get_pcb_config("pico_w")

BOARD_WIDTH, BOARD_LENGTH, _ = CFG["board_size_mm"]

# 초기 알고리즘 설정값 (IPC 공식 기준 아님)
RANSAC_ITERATIONS = 120
RANSAC_THRESHOLD_MM = 0.10
MIN_BOARD_POINTS = 100
MIN_COMPONENT_POINTS = 12
MAX_PLANE_POINTS = 6000
MAX_COMPONENT_RMSE_MM = 0.05
SURFACE_TOLERANCE_MM = 0.10
MIN_DEPTH_COVERAGE = 0.70

# 정상 높이 지도와 비교한 기울기 계산의 이상점 제거 기준
RELATIVE_TILT_MAD = 3.0

# Depth 단위 확인용 (distance_to_image_plane, meter)
# 카메라~벨트 거리의 50~150% 범위를 벗어나면 단위 / 형식 오류로 본다
DEPTH_RANGE_RATIO = (0.5, 1.5)


# ============================================================
# 1. Depth → 3D 좌표 변환
# ============================================================

def depth_to_points(depth, K, inverse_matrix):
    depth = np.asarray(depth, dtype=np.float64)
    K = np.asarray(K, dtype=np.float64).reshape(3, 3)
    inverse = np.asarray(
        inverse_matrix, dtype=np.float64
    ).reshape(2, 3)

    if depth.ndim != 2:
        raise ValueError("Depth는 2차원 배열이어야 합니다.")

    if not np.isfinite(K).all() or K[0, 0] <= 0 or K[1, 1] <= 0:
        raise ValueError("잘못된 카메라 내부 파라미터")

    if not np.isfinite(inverse).all():
        raise ValueError("잘못된 좌표 변환 행렬")

    h, w = depth.shape
    v, u = np.indices((h, w), dtype=np.float64)

    # 정렬된 좌표를 원본 카메라 좌표로 복원
    original_u = (
        inverse[0, 0] * u
        + inverse[0, 1] * v
        + inverse[0, 2]
    )

    original_v = (
        inverse[1, 0] * u
        + inverse[1, 1] * v
        + inverse[1, 2]
    )

    pixels = np.stack([
        original_u,
        original_v,
        np.ones_like(u),
    ], axis=-1)

    rays = pixels @ np.linalg.inv(K).T

    # Depth 단위: meter → millimeter
    z = depth * 1000.0
    points = rays * z[..., None]

    valid = (
        np.isfinite(depth)
        & (depth > 0)
        & np.isfinite(points).all(axis=-1)
    )

    points[~valid] = np.nan

    return points, valid


# ============================================================
# 2. 평면 추정
# ============================================================

def fit_plane(points):
    points = np.asarray(points, dtype=np.float64)

    if len(points) < 3:
        raise ValueError("평면 추정 데이터 부족")

    center = points.mean(axis=0)

    _, singular, vh = np.linalg.svd(
        points - center,
        full_matrices=False,
    )

    if singular[1] < 1e-8:
        raise ValueError("평면을 구성할 수 없습니다.")

    normal = vh[-1]

    # 카메라를 바라보는 방향으로 법선 통일
    if normal[2] > 0:
        normal = -normal

    offset = -np.dot(normal, center)

    residual = points @ normal + offset
    rmse = np.sqrt(np.mean(residual ** 2))

    return normal, float(offset), float(rmse)


def signed_distance(points, normal, offset):
    return points @ normal + offset


def ransac_plane(points):
    if len(points) < MIN_BOARD_POINTS:
        raise ValueError("기판 평면 추정 데이터 부족")

    rng = np.random.default_rng(42)

    if len(points) > MAX_PLANE_POINTS:
        indices = rng.choice(
            len(points), MAX_PLANE_POINTS, replace=False
        )
        points = points[indices]

    best = None
    best_count = 0

    for _ in range(RANSAC_ITERATIONS):
        sample = points[
            rng.choice(len(points), 3, replace=False)
        ]

        normal = np.cross(
            sample[1] - sample[0],
            sample[2] - sample[0],
        )

        length = np.linalg.norm(normal)

        if length < 1e-10:
            continue

        normal /= length
        offset = -np.dot(normal, sample[0])

        distance = np.abs(points @ normal + offset)
        inliers = distance <= RANSAC_THRESHOLD_MM

        count = int(inliers.sum())

        if count > best_count:
            best_count = count
            best = inliers

    if best is None or best_count < MIN_BOARD_POINTS:
        raise RuntimeError("기판 기준 평면 추정 실패")

    normal, offset, rmse = fit_plane(points[best])

    return normal, offset, rmse, best_count / len(points)


# ============================================================
# 3. 기판 표면 마스크 생성
# ============================================================

def make_board_mask(image, reference_slots, matched_slots):
    b, g, r = [
        c.astype(np.int16)
        for c in cv2.split(image)
    ]

    # 초록색 기판 표면 후보
    board = (
        (g > 50)
        & (g > r + 12)
        & (g > b + 12)
    ).astype(np.uint8)

    excluded = np.zeros_like(board)

    # 정상 부품 위치 제외
    for slot in reference_slots.values():
        excluded |= slot["mask"].astype(np.uint8)

    # 실제 검출된 부품 위치 제외
    for slot in matched_slots.values():
        mask = slot.get("mask")

        if mask is not None:
            excluded |= mask.astype(np.uint8)

    excluded = cv2.dilate(
        excluded, np.ones((5, 5), dtype=np.uint8)
    )

    board[excluded > 0] = 0

    # 기판 외부 배경 제거
    h, w = board.shape
    ys, xs = np.indices((h, w))

    board_area = (
        (np.abs(xs - (w - 1) / 2) * TARGET_MM_PER_PIXEL
         < BOARD_WIDTH / 2 - 0.15)
        &
        (np.abs(ys - (h - 1) / 2) * TARGET_MM_PER_PIXEL
         < BOARD_LENGTH / 2 - 0.15)
    )

    board[~board_area] = 0

    return board.astype(bool)


# ============================================================
# 4. 정렬 영상의 기준 좌표
# ============================================================

def board_coordinates(shape):
    h, w = shape
    ys, xs = np.indices(shape, dtype=np.float64)

    x = (xs - (w - 1) / 2) * TARGET_MM_PER_PIXEL
    y = ((h - 1) / 2 - ys) * TARGET_MM_PER_PIXEL

    return x, y


# ============================================================
# 5. 기판 곡면 추정
# ============================================================

def curve_terms(x, y):
    # 수치 안정성을 위해 PCB 크기로 정규화
    x = x / (BOARD_WIDTH / 2)
    y = y / (BOARD_LENGTH / 2)

    return np.stack([
        np.ones_like(x), x, y,
        x ** 2, y ** 2, x * y,
    ], axis=-1)


def fit_board_curve(points, valid_mask, normal, offset):
    x, y = board_coordinates(valid_mask.shape)

    bx = x[valid_mask]
    by = y[valid_mask]

    height = signed_distance(
        points[valid_mask], normal, offset
    )

    if len(height) < MIN_BOARD_POINTS:
        raise ValueError("곡면 추정 데이터 부족")

    # 기판 일부에만 점이 집중되어 있으면 휨 측정 보류
    if (
        np.ptp(bx) < BOARD_WIDTH * 0.65
        or np.ptp(by) < BOARD_LENGTH * 0.65
    ):
        raise ValueError("기판 표면 측정 범위 부족")

    A = curve_terms(bx, by)

    keep = np.ones(len(height), dtype=bool)

    # 반복적인 이상점 제거
    for _ in range(3):
        coef, _, rank, _ = np.linalg.lstsq(
            A[keep], height[keep], rcond=None
        )

        if rank < 6:
            raise ValueError("기판 곡면 추정 불가")

        residual = height - A @ coef

        median = np.median(residual[keep])
        mad = np.median(
            np.abs(residual[keep] - median)
        )

        tolerance = max(0.05, 3 * 1.4826 * mad)

        new_keep = np.abs(
            residual - median
        ) <= tolerance

        if new_keep.sum() < MIN_BOARD_POINTS:
            break

        keep = new_keep

    coef, _, rank, _ = np.linalg.lstsq(
        A[keep], height[keep], rcond=None
    )

    if rank < 6:
        raise ValueError("기판 곡면 추정 불가")

    return coef


def surface_height(x, y, coef):
    return curve_terms(
        np.asarray(x, dtype=np.float64),
        np.asarray(y, dtype=np.float64),
    ) @ coef


# ============================================================
# 6. 기판 휨 및 비틀림 계산
# ============================================================

def measure_warp(coef):
    # 2차 곡면의 중심선과 양 끝점 연결선의 편차
    # 주의: IPC-TM-650 2.4.22의 측정 정의(지그 / 기준면)와 다른
    # 영상 기반 근사값이므로 실험 검증 전 확정 판정에 사용하지 않는다.
    bow_width_mm = abs(float(coef[3]))
    bow_length_mm = abs(float(coef[4]))

    diagonal_mm = np.hypot(
        BOARD_WIDTH, BOARD_LENGTH
    )

    # 네 모서리의 높이 차이에서 twist 근사
    twist_mm = abs(float(4 * coef[5]))

    return {
        "bow_width_mm": bow_width_mm,
        "bow_length_mm": bow_length_mm,
        "bow_width_pct":
            bow_width_mm / BOARD_WIDTH * 100,
        "bow_length_pct":
            bow_length_mm / BOARD_LENGTH * 100,
        "twist_pct":
            twist_mm / diagonal_mm * 100,
        "method": "quadratic_surface_approximation",
    }


# ============================================================
# 7. 부품 높이 및 기울기 측정
# ============================================================

def relative_tilt(height, reference_height, selected):
    # 정상 보드 높이 지도와의 차이 평면 기울기
    # 부품 윗면 모양(버튼, 커넥터 등)에 상관없이 기울어진 정도를 잰다
    ref = reference_height[selected]
    ok = np.isfinite(ref)

    if ok.sum() < MIN_COMPONENT_POINTS:
        return None

    x, y = board_coordinates(selected.shape)
    x, y = x[selected][ok], y[selected][ok]
    diff = height[ok] - ref[ok]

    A = np.column_stack([x, y, np.ones_like(x)])
    keep = np.ones(len(diff), dtype=bool)

    for _ in range(2):
        coef, *_ = np.linalg.lstsq(A[keep], diff[keep], rcond=None)
        residual = diff - A @ coef
        mad = np.median(np.abs(residual[keep] - np.median(residual[keep])))
        new_keep = np.abs(residual) <= max(
            0.02, RELATIVE_TILT_MAD * 1.4826 * mad
        )

        if new_keep.sum() < MIN_COMPONENT_POINTS:
            break

        keep = new_keep

    slope_x, slope_y, _ = coef

    return {
        "tilt_deg": float(np.degrees(np.arctan(np.hypot(slope_x, slope_y)))),
        # 낮아지는 방향 (보드 좌표: x 오른쪽, y 위쪽)
        "tilt_direction_deg": float(
            np.degrees(np.arctan2(-slope_y, -slope_x))
        ),
        "height_difference_mm": float(np.median(diff[keep])),
        "height_difference_range_mm": float(np.ptp(diff[keep])),
        "points": int(keep.sum()),
    }


def measure_component(points, valid, mask,
                      reference, normal, offset, coef,
                      reference_height=None):

    mask = np.asarray(mask) > 0
    selected = mask & valid

    if selected.sum() < MIN_COMPONENT_POINTS:
        return {"status": "insufficient_depth"}

    coverage = selected.sum() / max(mask.sum(), 1)

    if coverage < MIN_DEPTH_COVERAGE:
        return {"status": "insufficient_coverage"}

    # 부품 가장자리의 불안정한 Depth 제거
    inner = cv2.erode(
        mask.astype(np.uint8),
        np.ones((3, 3), dtype=np.uint8)
    ).astype(bool) & valid

    if inner.sum() >= MIN_COMPONENT_POINTS:
        selected = inner

    x, y = board_coordinates(valid.shape)

    component_points = points[selected]

    height = signed_distance(
        component_points, normal, offset
    )

    if coef is not None:
        height -= surface_height(
            x[selected], y[selected], coef
        )

    measured_top = float(np.percentile(height, 95))
    normal_top = reference.get("top_height_mm")

    height_change = (
        measured_top - normal_top
        if normal_top is not None else None
    )

    tilt = None
    rmse = None

    try:
        comp_normal, _, rmse = fit_plane(
            component_points
        )

        if rmse <= MAX_COMPONENT_RMSE_MM:
            cosine = np.clip(
                np.dot(comp_normal, normal), -1, 1
            )

            tilt = float(
                np.degrees(np.arccos(cosine))
            )

    except ValueError:
        pass

    tilt_reference = "global_board_plane"
    relative = None

    if reference_height is not None:
        relative = relative_tilt(height, reference_height, selected)

    # 정상 높이 지도와 비교할 수 있으면 그 값을 우선 사용
    if relative is not None:
        tilt = relative["tilt_deg"]
        tilt_reference = "normal_height_map_difference"

    return {
        "status": "measured",
        "valid_points": int(selected.sum()),
        "depth_coverage": float(coverage),
        "measured_top_height_mm": measured_top,
        "reference_top_height_mm": normal_top,
        "height_change_mm": height_change,
        "tilt_deg": tilt,
        "plane_rmse_mm": rmse,
        "tilt_reference": tilt_reference,
        "relative_to_normal": relative,
    }


# ============================================================
# 8. 누락 부품 Depth 교차 검증
# ============================================================

def check_missing(points, valid, reference,
                  normal, offset, coef):

    mask = reference["mask"].astype(bool)
    selected = mask & valid

    if selected.sum() < MIN_COMPONENT_POINTS:
        return {"status": "unknown"}

    coverage = selected.sum() / max(mask.sum(), 1)

    if coverage < MIN_DEPTH_COVERAGE:
        return {"status": "unknown"}

    height = signed_distance(
        points[selected], normal, offset
    )

    if coef is not None:
        x, y = board_coordinates(valid.shape)

        height -= surface_height(
            x[selected], y[selected], coef
        )

    # 정상 부품이 매우 낮다면 Depth만으로 구분하기 어려움
    normal_height = reference.get("top_height_mm")

    if (
        normal_height is None
        or normal_height <= 2 * SURFACE_TOLERANCE_MM
    ):
        return {"status": "unknown"}

    surface_ratio = float(np.mean(
        np.abs(height) <= SURFACE_TOLERANCE_MM
    ))

    return {
        "status": (
            "supports_missing"
            if surface_ratio >= 0.90
            else "not_confirmed"
        ),
        "surface_ratio": surface_ratio,
        "depth_coverage": float(coverage),
    }


# ============================================================
# 9. 전체 Depth 검사
# ============================================================

def analyze_depth(image, depth, K, inverse_matrix,
                  slot_results, reference_slots=None,
                  reference_height=None):

    if depth is None or K is None:
        return {
            "status": "unavailable",
            "board": None,
            "components": {},
            "missing_checks": {},
        }

    if reference_slots is None:
        reference_slots = load_reference_slots()

    expected = (OUTPUT_SIZE[1], OUTPUT_SIZE[0])

    if depth.shape != expected or image.shape[:2] != expected:
        raise ValueError("정렬된 RGB / Depth 크기 불일치")

    finite = depth[np.isfinite(depth) & (depth > 0)]

    if finite.size == 0:
        return {
            "status": "depth_invalid",
            "reason": "유효한 Depth 없음",
            "board": None,
            "components": {},
            "missing_checks": {},
        }

    median_m = float(np.median(finite))
    low, high = (
        r * config.CAMERA_HEIGHT_M for r in DEPTH_RANGE_RATIO
    )

    # mm 단위 Depth 또는 잘못된 형식을 meter로 오인하지 않도록 확인
    if not low <= median_m <= high:
        return {
            "status": "depth_invalid",
            "reason": f"Depth 중앙값 {median_m:.4f} m (단위 확인 필요)",
            "board": None,
            "components": {},
            "missing_checks": {},
        }

    points, valid = depth_to_points(
        depth, K, inverse_matrix
    )

    matched = slot_results["slots"]

    board_mask = make_board_mask(
        image, reference_slots, matched
    )

    board_valid = board_mask & valid

    try:
        normal, offset, rmse, inlier_ratio = ransac_plane(
            points[board_valid]
        )

    except (ValueError, RuntimeError) as error:
        return {
            "status": "board_plane_failed",
            "reason": str(error),
            "board": None,
            "components": {},
            "missing_checks": {},
        }

    coef = None
    warp = None
    warnings = []

    try:
        coef = fit_board_curve(
            points, board_valid, normal, offset
        )
        warp = measure_warp(coef)

    except ValueError as error:
        warnings.append(str(error))

    board = {
        "normal": normal.tolist(),
        "plane_offset_mm": offset,
        "plane_rmse_mm": rmse,
        "plane_inlier_ratio": inlier_ratio,
        "valid_points": int(board_valid.sum()),
        "warp": warp,
    }

    components = {}
    missing_checks = {}

    for slot_id, result in matched.items():
        reference = reference_slots[slot_id]

        if result.get("mask") is not None:
            components[slot_id] = measure_component(
                points, valid, result["mask"],
                reference, normal, offset, coef,
                reference_height,
            )

        elif result["status"] == "missing_candidate":
            missing_checks[slot_id] = check_missing(
                points, valid, reference,
                normal, offset, coef,
            )

    return {
        "status": "partial" if warnings else "measured",
        "height_map": height_map(points, valid, normal, offset, coef),
        "board": board,
        "components": components,
        "missing_checks": missing_checks,
        "warnings": warnings,
    }

# ============================================================
# 10. 정상 보드 높이 지도 (기울기 비교 기준)
# ============================================================

def height_map(points, valid, normal, offset, coef):
    # 기판 기준면에서의 높이 (mm), 측정 불가 픽셀은 NaN
    height = np.full(valid.shape, np.nan)
    height[valid] = signed_distance(points[valid], normal, offset)

    if coef is not None:
        x, y = board_coordinates(valid.shape)
        height[valid] -= surface_height(x[valid], y[valid], coef)

    return height


def reference_height_map(image, depth, K, inverse_matrix,
                         reference_slots):
    # 정상 기준 PCB(정렬 결과)를 검사 결과 없이 분석해 높이 지도 생성
    empty = {"slots": {}}

    result = analyze_depth(
        image, depth, K, inverse_matrix,
        empty, reference_slots,
    )

    if result.get("height_map") is None:
        raise RuntimeError(
            f"정상 높이 지도 생성 실패: {result.get('reason')}"
        )

    return result["height_map"]
