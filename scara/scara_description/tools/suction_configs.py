"""흡착 실험에 쓰는 컵 배치 정의 (순수 Python. Isaac Sim 없이도 import 된다).

보드 좌표: Pico W 중심 원점, 긴 변이 y (USB +y), 단위 mm. 부품 값은 PicoW_normal.usd 에서 잰 것.
배치를 바꾸거나 더하려면 CONFIGS 만 고치면 된다.
"""
import math

MID_Y = -5.375          # TCP 가 있는 보드 y (mm, gripper_params.json). 그리퍼 x = 보드 +y
TOOL_Z = -0.048         # vacuum_gripper 좌표에서 TCP(컵 A 입술) 높이 (m)
RP2040_TOP = 1.43       # TCP 를 맞추는 면 (mm, 보드 중심면 기준)

# 이름: (중심 x, 중심 y, 폭 x, 길이 y, 윗면 z)  mm
PARTS = {
    "rp2040":    (0.00, 1.55, 7.0, 7.0, 1.43),
    "rf_shield": (0.00, -12.30, 12.0, 10.0, 2.18),
    "usb":       (0.00, 23.82, 7.98, 6.06, 3.17),
    "crystal":   (-4.70, -4.91, 3.2, 2.5, 1.39),
    "pcb":       (0.00, 0.00, 21.0, 51.0, 0.48),      # 맨 PCB (실물에는 비아·실크가 있어 샐 수 있다)
}
PIN_ROWS_X = (-8.89, 8.89)   # 핀 열 (컵이 닿으면 안 됨)

# 컵: (이름, 올라가는 부품, 보드 x, 보드 y, 컵 지름 mm)
_A = ("a", "rp2040", 0.0, 1.55, 5.0)          # 2026-12-04 Ø6 -> Ø5 (밀봉 여유 ±1.0 mm). 이전 값은 two_cup_a6 로 비교
_B = ("b", "rf_shield", 0.0, -12.30, 8.0)
CONFIGS = {
    "two_cup":          dict(cups=[_A, _B], note="현재 설계: RP2040 (Ø5) + RF 실드 (Ø8)"),
    "two_cup_a6":       dict(cups=[("a", "rp2040", 0.0, 1.55, 6.0), _B], note="이전 설계: 컵 A Ø6 (밀봉 여유 ±0.5 mm)"),
    "rp2040_only":      dict(cups=[_A], note="무게중심 가까운 컵 1개"),
    "shield_only":      dict(cups=[_B], note="무게중심에서 12 mm 떨어진 컵 1개"),
    "usb_only":         dict(cups=[("u", "usb", 0.0, 23.82, 6.0)], note="가장 높은 부품, 무게중심에서 24 mm"),
    "bare_pcb_end":     dict(cups=[("p", "pcb", 0.0, -21.5, 8.0)], note="안테나 쪽 맨 PCB 1개"),
    "crystal_only":     dict(cups=[("x", "crystal", -4.70, -4.91, 6.0)], note="컵보다 작은 부품 (밀봉 불가 예)"),
    "two_cup_degraded": dict(cups=[_A, _B], disable=["b"], note="2컵인데 B 가 샌다 (B 를 켜지 않음)"),
    "missing_rp2040":   dict(cups=[_A, _B], board="missing_rp2040", note="RP2040 이 없는 보드"),
}
N_RING = 4              # 컵 하나 = 입술 원주 위 부착점 4개 (한 점이면 회전·모멘트를 무한히 버텨서)
RING_RATIO = 0.8        # 부착점 원 반지름 = 컵 반지름 x 0.8 (유효 지름 근사)


def board_to_gripper(bx, by, top_mm):
    """보드 점 (mm) -> vacuum_gripper 좌표 (m). 입술이 그 면 높이에 오도록 z 를 맞춘다"""
    return ((by - MID_Y) * 1e-3, -bx * 1e-3, TOOL_Z + (top_mm - RP2040_TOP) * 1e-3)


def ring_points(cup, n=N_RING):
    """컵의 부착점들 (보드 좌표 mm)"""
    _, _, bx, by, d = cup
    if n == 1:
        return [(bx, by)]
    r = d / 2 * RING_RATIO
    return [(bx + r * math.cos(2 * math.pi * k / n), by + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def seal_ok(cup, board="normal"):
    """컵 입술 원이 그 부품 윗면 안에 다 들어가고, 핀 열에 안 닿는가 (밀봉 가능성의 기하 검사)"""
    _, part, bx, by, d = cup
    if board == f"missing_{part}":
        return False
    px, py, w, l, _ = PARTS[part]
    r = d / 2
    inside = abs(bx - px) + r <= w / 2 and abs(by - py) + r <= l / 2
    pins = all(abs(bx - x) > r + 0.5 for x in PIN_ROWS_X)
    return inside and pins


def cup_limits(dp_kpa, d_mm, n=N_RING, mu=0.5, eff=0.8, mode="per_point"):
    """흡착 세기 -> (축방향, 전단) 힘 한계. per_point: 부착점 하나당, total: 그리퍼(컵) 전체"""
    f = dp_kpa * 1e3 * math.pi * (d_mm * eff / 2 * 1e-3) ** 2
    k = n if mode == "per_point" else 1
    return f / k, mu * f / k
