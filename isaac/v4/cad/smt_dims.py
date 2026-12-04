"""[미니 SMT 백엔드] 새 에셋 치수 모음 (단위 mm). make_smt_steps.py 와 check_smt_steps.py 가 같이 쓴다

치수를 바꾸려면 여기 숫자만 고치고 make_smt_steps.py 를 다시 실행한다.
CadQuery 와 무관한 순수 Python 이라 나중에 Isaac 쪽 코드(cell_config 등)에서 import 해도 된다.

좌표 약속 (모든 STEP 공통)
- 단위 mm, z 가 위. STEP 마다 원점이 다르다 (아래 각 절의 "원점" 참고)
- "패스 라인" = 에지 레일 벨트 윗면 = 패널 아랫면. 레일·셔틀·커팅 박스·매거진은 이 면이 z = 0
- Pico W 는 기존 STEP 좌표를 그대로 쓴다: 판 x 0 ~ 21, y 0 ~ 51 (USB 가 y 51 쪽으로 1.35 튀어나옴),
  윗면 z = 0, 아랫면 z = -0.96. 씬에서 쓰는 원점은 판 한가운데 (10.5, 25.5, -0.48) = cell_config.PCB_STEP_ORIGIN_MM
"""

# ============================================================
# Pico W (기존 STEP 에서 잰 값)
# ============================================================
PICO_W, PICO_L, PICO_T = 21.0, 51.0, 0.96
PICO_USB_OVERHANG = 1.35                 # USB 커넥터가 y 51 너머로 튀어나온 길이
PICO_TOP_MAX = 2.75                      # 윗면 위 가장 높은 부품 (USB 커넥터)
PICO_ORIGIN = (10.5, 25.5, -0.48)        # 판 한가운데 (cell_config.PCB_STEP_ORIGIN_MM 와 같다)
PIN_ROW_X = (1.61, 19.39)                # 핀 두 줄의 x (간격 17.78 = 0.7 인치)
PIN_PITCH = 2.54
PIN_COUNT = 20                           # 한 줄에 20 핀 (2 x 20 = 40 핀)
PIN_Y0 = 1.37                            # 첫 핀의 y. 핀 줄 가운데 = 판 가운데 (y 25.5)

# ------------------------------------------------------------
# 수 핀헤더 (Pico WH 처럼 아래로 꽂는 헤더). picow_header.step 은 Pico STEP 좌표로 만든다 -> 같은 원점에 겹치면 된다
# ------------------------------------------------------------
MH_SPACER_W = 2.54                       # 플라스틱 받침 폭
MH_SPACER_H = 2.5                        # 플라스틱 받침 높이 (판 아랫면 바로 아래)
MH_PIN = 0.64                            # 핀 한 변 (정사각)
MH_PIN_BELOW = 6.0                       # 받침 아래로 나온 핀 길이 = 소켓에 들어가는 깊이
MH_PIN_ABOVE = 0.8                       # 판 윗면 위로 나온 핀 끝 (납땜 자리)


def pico_pin_xy():
    """Pico STEP 좌표의 핀 40 개 (x, y)"""
    return [(x, PIN_Y0 + i * PIN_PITCH) for x in PIN_ROW_X for i in range(PIN_COUNT)]


PICO_BOTTOM_WITH_HEADER = -PICO_T - MH_SPACER_H - MH_PIN_BELOW   # 핀 끝 z (-9.46)

# ============================================================
# Tripler (Pico 세 장을 꽂는 캐리어 보드, 임시 모델. 사진 구성 참고: 슬롯 3 개, 슬롯마다 1 x 20 암 헤더 2 줄)
#   원점: 가운데 슬롯 중심, 보드 윗면 (z = 0). 보드는 z -1.6 ~ 0
#   슬롯은 x 방향으로 나란하고, 꽂힌 Pico 의 긴 쪽은 y, USB 는 +y 쪽
# ============================================================
TR_T = 1.6                               # 보드 두께
TR_SLOT_PITCH = 25.4                     # 슬롯 간격 (Pico 폭 21 + 틈 4.4)
TR_SLOT_COUNT = 3
TR_X = (-40.0, 48.0)                     # 보드 x 범위 (오른쪽 10 mm 는 핀 이름 칸)
TR_Y = (-31.0, 31.0)                     # 보드 y 범위
TR_HOLE_D = 2.6                          # 모서리 장착 구멍 (M2.5) 지름
TR_HOLE_RING_D = 5.0                     # 구멍 둘레 금색 링
TR_HOLE_INSET = 3.5                      # 보드 모서리에서 구멍 중심까지
TR_LABEL_X = (38.5, 46.5)                # 핀 이름 칸 (흰 실크 표시)

FH_W = 2.54                              # 암 헤더 폭
FH_H = 8.5                               # 암 헤더 높이 (보드 윗면 위)
FH_HOLE = 1.0                            # 핀 구멍 한 변 (수 핀 0.64 가 들어간다)
FH_HOLE_DEPTH = 7.5                      # 핀 구멍 깊이 (수 핀 6.0 + 여유)
FH_TAIL = 3.0                            # 보드 아래로 나온 납땜 꼬리
FH_LEN = PIN_COUNT * PIN_PITCH           # 50.8


def tr_slot_x(i):
    """슬롯 i (0, 1, 2) 의 중심 x (Tripler 좌표)"""
    return (i - (TR_SLOT_COUNT - 1) / 2) * TR_SLOT_PITCH


def tr_holes():
    """모서리 장착 구멍 4 개 (x, y). 0 번과 2 번(대각선)을 지그 위치 결정 핀에 쓴다"""
    x0, x1 = TR_X[0] + TR_HOLE_INSET, TR_X[1] - TR_HOLE_INSET
    y0, y1 = TR_Y[0] + TR_HOLE_INSET, TR_Y[1] - TR_HOLE_INSET
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


TR_LOCATE_HOLES = (0, 2)                 # 지그 핀이 들어가는 구멍 (0 = 둥근 핀, 2 = 다이아몬드 핀)

# 슬롯에 Pico 를 꽂았을 때 (Tripler 좌표)
#   수 헤더 받침 아랫면이 암 헤더 윗면에 닿으면 끝까지 꽂힌 것
TR_SEAT_PICO_TOP_Z = FH_H + MH_SPACER_H + PICO_T                 # Pico 판 윗면 z (11.96)
TR_SEAT_PICO_ORIGIN_Z = TR_SEAT_PICO_TOP_Z - PICO_T / 2          # Pico 원점(판 한가운데) z (11.48)
TR_INSERT_DEPTH = MH_PIN_BELOW                                   # 핀이 소켓에 들어가는 깊이 (6.0)
TR_APPROACH_CLEAR = 5.0                                          # 접근 자세: 핀 끝이 소켓 윗면보다 이만큼 위
TR_APPROACH_Z = TR_SEAT_PICO_ORIGIN_Z + TR_INSERT_DEPTH + TR_APPROACH_CLEAR   # 접근 자세의 Pico 원점 z
TR_TOL_XY = 0.35                         # 체결 허용: 슬롯 중심에서 xy 어긋남 (mm). 구멍 여유는 한쪽 (1.0 - 0.64) / 2 = 0.18 뿐이고,
#                                          그 바깥 0.35 까지는 소켓 입구 모따기가 핀을 끌어들이는 범위로 본다 (이 안이면 시뮬레이션에서 자리로 맞춘다)
TR_TOL_YAW = 1.0                         # 체결 허용: 방향 어긋남 (deg)
TR_TOL_SEAT_Z = 0.3                      # 체결 허용: 끝까지 안 들어간 높이 (mm)


def tr_slot_pico_origin(i):
    """슬롯 i 에 끝까지 꽂힌 Pico 의 원점 (Tripler 좌표). Pico 방향은 Tripler 와 같다 (yaw 0, USB +y)"""
    return (tr_slot_x(i), 0.0, TR_SEAT_PICO_ORIGIN_Z)


# ============================================================
# 2 x 3 패널 (Pico W 6 장 + 프레임 + 탭)
#   원점: 패널 한가운데, 윗면 z = 0 (Pico STEP 과 같은 높이 약속: 판 z -0.96 ~ 0)
#   x = 이송 방향 (3 열), y = 레일 사이 방향 (2 행). 유닛은 모두 같은 방향 (USB +y)
#   유닛 둘레는 라우팅 홈 2 mm. 행 사이에는 가운데 띠(스파인)가 있고, 탭이 유닛 짧은 변을 레일 여백 / 스파인에 잇는다
# ============================================================
PN_SLOT = 2.0                            # 라우팅 홈 폭 (USB 1.35 가 홈 위로 걸친다)
PN_SPINE = 4.0                           # 두 행 사이 가운데 띠
PN_RAIL = 6.0                            # 레일이 받치는 여백 (y 양 끝)
PN_END = 10.0                            # 이송 방향 양 끝 여백 (흡착으로 프레임을 집는 자리, 툴링홀)
PN_COLS, PN_ROWS = 3, 2
PN_COL_PITCH = PICO_W + PN_SLOT          # 23
PN_ROW_PITCH = PICO_L + 2 * PN_SLOT + PN_SPINE   # 59
PN_SIZE = (
    2 * PN_END + PN_COLS * PICO_W + (PN_COLS + 1) * PN_SLOT,              # x 91
    2 * PN_RAIL + PN_ROWS * PICO_L + 2 * PN_ROWS * PN_SLOT + PN_SPINE,    # y 126
)
PN_TAB_W = 2.0                           # 탭 폭 (마우스바이트)
PN_TAB_X = (-7.0, 7.0)                   # 유닛 중심에서 탭까지 (짧은 변 위)
PN_FIDUCIAL_D, PN_FIDUCIAL_CLEAR_D = 1.0, 3.0
PN_FIDUCIALS = [(-40.5, -60.0), (40.5, -60.0), (-40.5, 60.0)]          # 비대칭 3 개 (방향도 알 수 있다)
PN_TOOLING_D = 3.0
PN_TOOLING = [(-40.5, 0.0), (40.5, 0.0)]                              # 지지 지그의 핀이 들어가는 구멍
PN_LABEL = (0.0, -60.0, 14.0, 4.0)      # 패널 ID 라벨 자리 (x, y, 가로, 세로)
PN_FRAME_PICK = [(-40.5, -30.0), (40.5, 30.0)]                        # 빈 프레임을 흡착하는 자리 (양 끝 여백)


def pn_unit_index(r, c):
    """유닛 번호 = 행 * 3 + 열. 0 번 = (-x, -y) 쪽"""
    return r * PN_COLS + c


def pn_unit_center(r, c):
    """유닛 (행 r, 열 c) 의 Pico 원점 xy (패널 좌표). z 는 -0.48"""
    return ((c - (PN_COLS - 1) / 2) * PN_COL_PITCH, (r - (PN_ROWS - 1) / 2) * PN_ROW_PITCH)


def pn_tabs():
    """탭 목록 [(이름, 유닛 번호, x, y)]. 절단 순서 = 이 목록 순서 (스파인 쪽 먼저, 레일 쪽 나중).
    유닛의 마지막 탭이 잘리는 순간 그 유닛이 프레임에서 떨어진다 (지지 지그가 받친다)"""
    tabs = []
    for side in ("spine", "rail"):
        for r in range(PN_ROWS):
            for c in range(PN_COLS):
                x, y = pn_unit_center(r, c)
                toward_spine = -1 if y > 0 else 1                  # 스파인은 y = 0 쪽
                sy = toward_spine if side == "spine" else -toward_spine
                ty = y + sy * (PICO_L / 2 + PN_SLOT / 2)
                for k, dx in enumerate(PN_TAB_X):
                    tabs.append((f"tab_u{pn_unit_index(r, c)}_{side}{k}", pn_unit_index(r, c), x + dx, ty))
    return tabs


# 판정 3 종 (v5): 팀 라벨 -> 처분. 설정값이라 바꿀 수 있다 (기본: 파손 -> NG, 누락 / 조립 불량 -> REPAIR)
#   팀 라벨: 0 NORMAL, 1 DAMAGED, 2 MISSING, 3 MISASSEMBLED
DISPOSITION_OF_LABEL = {0: "OK", 1: "NG", 2: "REPAIR", 3: "REPAIR"}
DISPOSITIONS = ("OK", "REPAIR", "NG")
LABEL_OF_BOARD_PREFIX = {"PicoW_normal": 0, "PicoW_Break": 1, "PicoW_missing": 2, "PicoW_AssembleError": 3, "PicoW_incline": 3}


def demo_unit_label(i):
    """데모 패널 유닛 i 의 팀 라벨 (보드 이름에서)"""
    board = DEMO_UNITS[i]
    for prefix, label in LABEL_OF_BOARD_PREFIX.items():
        if board.startswith(prefix):
            return label
    raise KeyError(board)


# 데모 패널: 유닛 번호 -> 보드 (assets/PicoW_asset 의 STEP 이름). OK 4 장 (0, 2, 3, 5), REPAIR 1 장 (1 누락), NG 1 장 (4 파손)
DEMO_UNITS = {
    0: "PicoW_normal",
    1: "PicoW_missing2",
    2: "PicoW_normal",
    3: "PicoW_normal",
    4: "PicoW_Break3",
    5: "PicoW_normal",
}

# ============================================================
# 에지 레일 (컨베이어 모듈). 원점: 모듈 한가운데의 패스 라인 (z = 0 = 벨트 윗면 = 패널 아랫면)
#   x = 이송 방향. 벨트가 패널 가장자리(PN_RAIL 중 3.5 mm)를 받치고, 가이드가 옆으로 밀리지 않게 막는다
# ============================================================
PASS_LINE_H = 900.0                      # 바닥에서 패스 라인까지 (SMT 라인은 보통 900 ~ 950)
RL_BELT_IN = PN_SIZE[1] / 2 - 3.5        # 벨트 안쪽 끝 y (59.5)
RL_GUIDE_IN = PN_SIZE[1] / 2 + 1.0       # 가이드 안쪽 면 y (64.0). 패널 옆 틈 1 mm
RL_OUT = RL_GUIDE_IN + 20.0              # 레일 바깥 면 y (84)
RL_BELT_T = 1.5                          # 벨트 두께
RL_GUIDE_H = 6.0                         # 가이드가 패스 라인 위로 솟은 높이
RL_BODY_BOTTOM = -60.0                   # 레일 몸통 아랫면 z
RL_LEG = 40.0                            # 다리 한 변
RL_MODULES = {                           # 이름: 길이 (mm). 레이아웃이 정해지면 길이만 바꾼다
    "lane_aoi": 740.0,                   # 투입 -> AOI -> 절단 레인 (검사 박스가 이 위에 얹힌다). v4: 셔틀 자리까지 늘려 일자 (520 -> 740)
    "lane_cut": 700.0,                   # 커팅 박스 -> 대기 자리 -> 픽업 스테이션 (4 차: 620 -> 700)
}

# 셔틀: 짧은 레일(캐리어)이 옆(y)으로 움직여 AOI 레인에서 절단 레인(또는 보류 레인)으로 옮긴다
SH_CARRIAGE_LEN = 220.0
SH_TRAVEL = 260.0                        # 옆으로 움직이는 거리 (두 레인의 y 간격)
SH_RAIL_X = 70.0                         # 리니어 가이드 2 줄의 x (캐리어 중심에서)

# ============================================================
# 디패널 유닛 = 커팅 박스 (안은 비어 있다. 박스 안에서 탭을 숨긴다) + 출구 픽업 스테이션
# ============================================================
CB_SIZE = (320.0, 280.0, 300.0)          # 커팅 박스 [x 길이, y 폭, 패스 라인 위 높이]
CB_WALL = 3.0
CB_OPENING = (190.0, 85.0, -65.0)        # 입구 / 출구 [y 폭, 높이, 아랫변 z] (레일 몸통과 패널이 지나간다)

# 픽업 스테이션 지지 지그 (리프트가 올려 패널 아래를 받친다). 원점: 지그 윗면 한가운데 = 올라온 상태에서 패널 아랫면
NJ_SIZE = (88.0, 114.0, 15.0)            # [x, y, 두께]. y 는 레일 사이(119)보다 좁다
NJ_CHANNEL_W = 3.6                       # 헤더 받침 + 핀이 들어가는 홈 폭
NJ_CHANNEL_LEN = 52.0
NJ_CHANNEL_DEPTH = 11.0
NJ_PIN_D = 2.8                           # 툴링홀(3.0) 에 들어가는 위치 결정 핀
NJ_PIN_H = 2.5                           # 지그 윗면 위 핀 높이

CLAMP_JAW = (8.0, 50.0, 12.0)            # 끝면 클램프 [x 두께, y 길이, z 높이]. 패널 x 끝면을 민다
#   팝업형: 아래 실린더가 턱을 올린다. 입구 쪽 턱은 패널이 지나간 뒤 올라오고, 출구 쪽 턱은 스토퍼를 겸한다
CLAMP_DROP = 25.0                        # 내려간 상태에서 턱이 패스 라인 아래로 내려가는 거리 (헤더 핀 끝 -8.5 보다 낮게)
STOPPER = (6.0, 14.0)                    # 팝업 스토퍼 [핀 지름, 핀 높이]
LIFT_CYL = (40.0, 80.0, 12.0)            # 리프트 실린더 [몸통 지름, 몸통 길이, 로드 지름]

# ============================================================
# 트레이 / 버퍼 (원점: 윗면 한가운데). Pico 포켓은 헤더가 들어갈 홈이 있다
# ============================================================
NEST_CLEAR = 0.5                         # 포켓 여유 (한쪽)
NEST_TAPER = 0.3                         # 포켓 입구가 이만큼 더 넓다 (한쪽, 안내 경사)
NEST_LEDGE = 2.0                         # Pico 판 아랫면이 놓이는 깊이
NEST_CH_W = 4.0                          # 헤더 홈 폭
NEST_CH_DEPTH = 10.5                     # 판 아래 헤더 홈 깊이
#   v5: 6 포켓 트레이는 한 형상을 색만 바꿔 쓴다 (테이블 1 + AMR 4). 포켓 양옆에 로봇 B 핑거 홈이 있다 (gripper_cfg.NOTCH_*)
#   형상은 assets/SMT_asset/edited/pico_tray_notched.step 이 있으면 그것을 쓴다 (없으면 여기 치수로 홈 없이 만든다)
PICO_TRAYS = {                           # 이름: (열, 행, x 피치, y 피치, 두께, 색)
    "ok_buffer": (3, 2, 30.0, 64.0, 16.0, (0.010, 0.604, 0.051)),        # 초록 (정상 Pico W 버퍼, 중앙 테이블)
    "amr_ng_tray": (3, 2, 30.0, 64.0, 16.0, (0.604, 0.007, 0.005)),      # 빨강 (AMR 위, NG)
    "amr_repair_tray": (3, 2, 30.0, 64.0, 16.0, (0.888, 0.604, 0.004)),  # 노랑 (AMR 위, REPAIR)
}
PICO_TRAY_EDITED = "pico_tray_notched"   # edited/ 의 형상 파일 이름 (세 트레이가 함께 쓴다)
TRAY_MARGIN = 10.0

TR_POCKET_CLEAR = 0.8                    # Tripler 포켓 여유 (한쪽)
TR_TAIL_CAVITY = 4.0                     # Tripler 아래 납땜 꼬리가 들어가는 깊이
#   v5: 조립 지그와 보류 트레이는 없다. Tripler 는 네스트 트레이의 핀에 꽂힌 채 조립한다.
#       완제품 트레이도 같은 2 포켓 형상이다 (AMR 위, 짙은 초록)
TRIPLER_TRAYS = {                        # 이름: (포켓 수, y 피치, 포켓 깊이, 두께, 색)
    "tripler_nest_tray": (2, 75.0, 2.0, 10.0, (0.027, 0.033, 0.047)),  # 빈 Tripler 2 장 + 위치 결정 핀 (형상은 edited/ 의 파일)
    "product_tray": (2, 75.0, 2.0, 10.0, (0.010, 0.171, 0.033)),       # AMR 위 완제품 트레이 (조립체 2 개)
}
# 네스트 트레이의 위치 결정 핀 (포켓마다 2 개). 포켓 중심(= 놓인 Tripler 보드 한가운데) 기준 xy, 턱 위 높이
NEST_PINS = {"round_pin": (-40.5, -27.5), "diamond_pin": (40.5, 27.5)}
NEST_PIN_D = 2.4                         # Tripler 구멍(2.6) 에 들어간다
NEST_PIN_ABOVE_LEDGE = 3.2

# Tripler 조립 지그. 원점: 지그 윗면 한가운데가 아니라 "놓인 Tripler 의 원점"이 (0, 0, JIG_SEAT_Z) 가 되게 만든다
JIG_MARGIN = 12.0
JIG_T = 20.0
JIG_POCKET_DEPTH = 1.0                   # 보드가 1 mm 잠긴다 (옆 안내)
JIG_SEAT_Z = TR_T - JIG_POCKET_DEPTH     # 놓인 Tripler 윗면 z (0.6)
JIG_PIN_D = 2.4                          # 장착 구멍(2.6) 에 들어가는 핀
JIG_PIN_TOP = JIG_SEAT_Z + 1.6           # 핀 끝 z (보드 위로 1.6 나온다)

SCRAP_BIN = (205.0, 120.0, 750.0, 3.0)   # 5 차 (사용자: 폐기 판이 잘 안 들어감 -> 크게, 아래로): 190 x 110 x 840 -> 205 x 120 x 750 (동쪽은 절단 레인 다리 발판 x 1350 까지). 윗면이 레일 몸통 (840) / 모터 (845) 아래라 그 밑으로 들어간다. 4 차   # 4 차: 픽업 옆 좁은 폐기함 (라인 레일 -344 과 스카라 A 받침 -460 사이). 예전 (160, 190, 785)   # v4: STEP (12-03) 의 높이 785 (예전 110)   # [x, y, 높이, 판 두께]. 원점: 바닥 한가운데

# ============================================================
# 검사 박스 (카메라가 천장에 달린 박스. 기존 AOI 박스와 같은 방식: 벨트 위 0.26 m, 24 mm 렌즈 -> 227 x 170 mm)
# ============================================================
CAM_HEIGHT = 260.0                       # 보는 면(패스 라인 / 작업대 윗면)에서 렌즈까지
AOI_HOOD = (280.0, 168.0, 300.0)         # AOI 박스 [x 길이, y 폭, 패스 라인 위 높이]. 옆벽이 레일 가이드 위에 얹힌다 (폭 = 레일 바깥 면)
AOI_PASSAGE_Z = 25.0                     # 입구 / 출구: 패스 라인 위 이 높이까지 열려 있다 (패널 + USB 3.7, 레일 가이드 6)
ASSY_HOOD = (220.0, 220.0, 300.0)        # 조립 검사 박스 [x, y, 작업대 위 높이]. -x 면(로봇 B 쪽)이 열려 있다

# ============================================================
# 환경 STEP 에만 쓰는 자리 표시 (로봇 / AMR 은 씬에서 기존 에셋을 쓴다)
# ============================================================
ROBOT_PEDESTAL = (160.0, 650.0)          # 받침대 [한 변, 높이] (기존 셀과 같다)
AMR_BODY = (1160.0, 660.0, 230.0)        # iw_hub 차체 [길이, 폭, 리프트 윗면 높이] (cell_config: 반폭 0.33, 리프트 0.23)
AMR_TRAY_SEAT_Z = 400.0                  # AMR 거치대 판 윗면 = 완제품 트레이 바닥 (기존 셀과 같은 높이)

# ============================================================
# 완제품 트레이 (AMR 위, 조립체 4 개). 실제 ESD 트레이처럼: 둘레 턱 + 아래 발(쌓기), 방향 모따기, 밑면 위치 결정 구멍, ID 코드
#   원점: 몸체 윗면 한가운데 (z = 0). 몸체 z -26 ~ 0, 둘레 턱 z 0 ~ 8
#   쌓기: 아래 발(z -26 ~ -20)이 밑 트레이의 턱 안쪽에 들어가고, 몸체 어깨(z -20)가 턱 위(z +8)에 얹힌다 -> 쌓는 간격 28
#   조립체(Tripler + Pico 3)는 보드 아랫면이 z -15 -> 맨 위(USB)가 +1.3. 위에 쌓은 트레이 밑면(+2)에 안 닿는다
# ============================================================
PRODUCT_TRAY = dict(
    size=(300.0, 200.0),                 # 바깥 [x, y]
    body_h=26.0,                         # 몸체 높이 (윗면 아래)
    rim_h=8.0, rim_w=8.0,                # 둘레 턱 [높이, 폭]
    foot_h=6.0, foot_clear=0.5,          # 아래 발 [높이, 턱 안쪽과의 여유 (한쪽)]
    key_chamfer=15.0,                    # 방향 모따기 (-x, +y 모서리). 거치대의 키 블록과 맞는다
    pockets=(2, 2), pitch=(110.0, 76.0), # 포켓 [열 x, 행 y], 피치
    pocket_clear=0.6, pocket_taper=0.4,  # 포켓 여유 / 입구 경사 (한쪽)
    board_depth=15.0,                    # Tripler 보드 아랫면 깊이
    notch_d=20.0,                        # 포켓 바깥 끝 손가락 홈 지름
    locate_holes=((-120.0, -70.0), (120.0, 70.0)),   # 밑면 위치 결정 구멍 [둥근 구멍, 장공]
    hole_d=8.2, slot_len=12.0, hole_depth=8.0,
    fiducials=((-146.0, -60.0), (146.0, 60.0)),      # 턱 위 피듀셜 (카메라로 트레이 자세 확인)
    code_xy=(125.0, 0.0), code_size=20.0,            # 윗면 DataMatrix (트레이 ID) 자리
    color=(0.07, 0.07, 0.08),            # ESD 검정
)
PRODUCT_STACK_PITCH = PRODUCT_TRAY["rim_h"] + PRODUCT_TRAY["body_h"] - PRODUCT_TRAY["foot_h"]   # 28
AMR_TRAY_TOP_Z = AMR_TRAY_SEAT_Z + PRODUCT_TRAY["body_h"]   # 완제품 트레이 원점 높이 (426)

# AMR 트레이 거치대 (iw_hub 리프트 위). 원점: 거치대 판 윗면 한가운데 = 트레이 밑면 (발 아랫면)
TRAY_FIXTURE = dict(
    plate=(360.0, 280.0, 12.0),          # 판 [x, y, 두께]
    post=40.0, post_xy=(130.0, 100.0),   # 리프트에서 판까지 기둥 4 개 (한 변, 위치 ±x, ±y)
    pin_d=7.8, pin_h=6.0,                # 위치 결정 핀 (트레이 구멍 8.2 -> 한쪽 0.2 여유). 둘째 핀은 다이아몬드
    guide_clear=1.0,                     # 코너 가이드와 트레이 사이 (한쪽)
    guide=(8.0, 16.0, 40.0, 5.0),        # 코너 가이드 [두께, 높이, 길이, 입구 모따기]
    clamp_y=122.0,                       # 스윙 클램프 기둥 위치 (±y, x = 0)
    clamp_reach=6.0,                     # 클램프 팔이 턱 안쪽 끝을 넘어 들어가는 길이
    sensor_gap=6.0,                      # 트레이 감지 센서와 트레이 옆면 사이
    present_tol=2.0,                     # 트레이가 제자리에 있다고 볼 거리 (mm)
)

# ============================================================
# 기타 (장식 / 받침)
# ============================================================
MAGAZINE = dict(slots=10, slot_pitch=20.0, pass_slot=3, filled=(0, 1, 2, 4, 5, 6))
#   칸 간격 20 mm: Pico + 헤더를 얹은 패널은 높이가 약 13 mm (핀 끝 -9.46 ~ USB 위 +3.71)
#   원점: 매거진 출구 면 한가운데의 패스 라인. pass_slot 번째 칸이 패스 라인 높이에 있다
TABLE_STRETCHER = False                  # v5: 테이블 밑 가로대는 없다 (윗판 + 다리 4 + 발 4)
TABLES = {                               # 작업대: (가로 x, 세로 y, 윗면 높이). 원점: 윗면 한가운데
    "table_600x400": (600.0, 400.0, 850.0),
    "table_400x300": (400.0, 300.0, 850.0),
    "table_1200x400": (1200.0, 400.0, 970.0),   # v4 테이블 (STEP table_assy)
    "table_900x400": (900.0, 400.0, 970.0),     # 5 차: v4 테이블 서쪽 끝 300 mm 를 줄인 것 (컨베이어 카메라 기둥 자리)
}


# ============================================================
# AMR 트레이 블록 (v5). 블록 형상은 사람이 Fusion 으로 만든 것 (edited/amr_tray.step, 원점 = 블록 바닥 한가운데)
#   블록 바닥 = 가위 리프트 작업 높이 (360). 포켓 8 개 (2 줄 x 4 열) 의 바닥에 거치판을 놓고 그 위에 트레이를 놓는다
#   2026-12-03: iw_hub 리프트를 가위 리프트로 바꾸고 작업 높이를 iw_hub 리프트 윗면 (230) 보다 130 mm 올렸다
#     (로봇 쪽 줄 포켓에 두 로봇이 닿는 기준 (한계의 92 %) 안에서 가장 높은 값. 책상 높이 (트레이 윗면 850) 는 r0c1 / r0c2 가 안 닿아 못 올린다)
#     반출 주행 때는 230 (가장 낮은 자리) 으로 내린다 (cell_config_v4.LIFT_DOWN)
# ============================================================
AMR_LIFT_WORK_RISE = 130.0               # 작업 높이 - iw_hub 리프트 윗면 (mm)
AMR_BLOCK_Z = AMR_BODY[2] + AMR_LIFT_WORK_RISE   # 블록 바닥 높이 (360)
AMR_BLOCK_SIZE_2ROW = (980.0, 530.0, 212.0)   # 사람이 만든 두 줄 블록 (edited/amr_tray.step)
AMR_BLOCK_ROW_DY = 120.0                 # 두 줄 블록에서 남기는 줄 (r0, 로봇 쪽) 의 y
AMR_BLOCK_SIZE = (980.0, 280.0, 212.0)   # v4: 한 줄 블록 (STEP 12-03 AMR_tray 280 x 980). 원점 = 남긴 줄 가운데의 바닥   # 블록 [x, y, 높이] (v5 STEP 에서 잰 값)
AMR2_LIFT_WORK_RISE = 500.0              # v4 AMR 2 (완제품): 블록 바닥 730 (STEP 12-03 AMR_tray)
AMR2_BLOCK_Z = AMR_BODY[2] + AMR2_LIFT_WORK_RISE   # 730
AMR_POCKET_FLOOR_DZ = 162.0              # 블록 바닥 -> 포켓 바닥
AMR_POCKET_FLOOR_Z = AMR_BLOCK_Z + AMR_POCKET_FLOOR_DZ  # 포켓 바닥 높이 (셀 좌표, 블록 바닥 + 162 = 522)
AMR_TRAY_MOUNT = (120.0, 170.0, 35.0)    # 거치판 [x, y, 두께]. 원점 = 윗면 한가운데
AMR_MOUNT_TOP_Z = AMR_POCKET_FLOOR_Z + AMR_TRAY_MOUNT[2]   # 거치판 윗면 = 트레이 바닥 (557)
AMR_TRAY_PRESENT_TOL = 2.0               # 트레이가 제자리에 있다고 볼 거리 (mm)
