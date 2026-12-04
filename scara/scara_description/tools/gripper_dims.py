"""흡착 그리퍼 치수 (mm) — make_gripper.py(메시·URDF)와 gripper_cad.py(STEP)가 같이 쓴다. 순수 Python.

좌표: 샤프트 프레임 (원점 = 샤프트 아랫면 중심, +z 위). 그리퍼 x = 컵 B -> 컵 A 방향 = Pico 긴 변 +y(USB 쪽).
"""

# ---------------------------------------------------------------- Pico W 에서 잰 값 (assets/pcb/normal/PicoW_normal.usd, 보드 중심 원점, mm)
#   보드 중심면 z 0, 윗면 z 0.48. 긴 변이 y, USB 가 +y
PICO_RP2040 = dict(center=(0.0, 1.55), size=(7.0, 7.0), top=1.43)
PICO_SHIELD = dict(center=(0.0, -12.30), size=(12.0, 10.0), top=2.18)

# ---------------------------------------------------------------- 그리퍼 치수 (mm)
SHAFT_OD = 16.0          # STEP 에서 잰 샤프트 바깥지름 (안지름 11 = 진공 호스 통로)
HUB = dict(od=28.0, z0=-6.0, z1=14.0)                  # 분할 클램프 허브. 샤프트를 14 mm 문다
COMP = dict(flange_af=17.0, flange_z=(-12.0, -6.0),    # 스프링 버퍼 (회전 방지형 레벨 보정 유닛 근사)
            body_d=12.0, body_z=(-24.0, -12.0),
            rod_d=6.0, rod_z=(-30.0, -24.0))           # 막대가 보이는 길이 6 = 스트로크 (시뮬레이션에서는 고정)
COMP_STROKE = 6.0
MANI = dict(x=26.0, y=12.0, z=(-38.0, -30.0))          # 2구 매니폴드 블록. 컵마다 진공 통로 따로 (컵별 진공 스위치)
FITTING = dict(d=6.0, z=-34.0, out=5.0, up=7.0)        # 매니폴드 +y 면의 M5 엘보 피팅 (Ø4 호스)
ADAPTER = dict(af=7.0, z=(-40.0, -38.0), stem_d=4.0)   # M5 육각 어댑터 + 니플

CUP_PITCH = PICO_RP2040["center"][1] - PICO_SHIELD["center"][1]          # 13.85
STEP_H = PICO_SHIELD["top"] - PICO_RP2040["top"]                         # 0.75 (실드가 높다)
CUPS = {   # 이름: (그리퍼 x, 컵 지름, 흡착면)
    "a": (+CUP_PITCH / 2, 5.0, "RP2040"),     # USB 쪽. 2026-12-04 Ø6 -> Ø5: 밀봉 여유 ±0.5 -> ±1.0 mm (셀 위치 오차 0.5~1.2 mm). 이전 설계: versions/20261204_cupA6_before/
    "b": (-CUP_PITCH / 2, 8.0, "RF shield"),
}
LIP_Z_A = -48.0                                         # 컵 A 입술 = TCP 높이 (샤프트 끝에서 48 mm 아래)
LIP_Z = {"a": LIP_Z_A, "b": LIP_Z_A + STEP_H}          # 컵 B 는 실드가 높은 만큼 짧게 -> 두 컵이 동시에 닿는다

# 1.5 주름 벨로우즈 단면 (반지름 / 컵 반지름, 위에서부터 / 높이). 카탈로그 사진을 보고 잡은 근사
BELLOWS_PROFILE = [(0.0, 0.00), (0.40, 0.00), (0.40, 0.10), (0.92, 0.25), (0.62, 0.42),
                   (0.95, 0.58), (0.66, 0.74), (1.00, 0.97), (0.96, 1.00), (0.0, 1.00)]
BELLOWS_H_PER_D = 1.0                                   # 벨로우즈 높이 ≈ 지름

RHO = {"al": 2700.0, "steel": 7850.0, "brass": 8500.0, "rubber": 1200.0}

# STEP 부품 이름 -> 재질 (이름 앞부분으로 고른다). STEP 에서 부품을 더하면 이 규칙으로 재질이 정해진다
MATERIAL_BY_PREFIX = [("cup_", "rubber"), ("adapter_", "brass"), ("stem_", "brass"),
                      ("comp_", "steel"), ("fitting_", "steel"), ("hub", "al"), ("manifold", "al")]
GROUPS = ("frame", "compliance", "cups")               # 메시·색을 나누는 묶음 (STEP 의 App::Part 이름)
GROUP_BY_PREFIX = [("cup_", "cups"), ("adapter_", "cups"), ("stem_", "cups"),
                   ("comp_", "compliance"), ("fitting_", "compliance")]   # 그 밖은 frame


def material_of(label):
    for p, m in MATERIAL_BY_PREFIX:
        if label.startswith(p):
            return m
    return "al"


def group_of(label, parent=None):
    if parent in GROUPS:
        return parent
    for p, g in GROUP_BY_PREFIX:
        if label.startswith(p):
            return g
    return "frame"
