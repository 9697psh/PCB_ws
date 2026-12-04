"""로봇 B 그리퍼 (OnRobot RG2 + Pico 전용 핑거팁) 과 6 포켓 트레이 핑거 홈의 치수. 단위 mm"""
import math

# ---- RG2 기구학: 공개 URDF (onrobot_rg_description/urdf/onrobot_rg2_model_macro.xacro) 의 값
RG2_OUTER_PIVOT = (17.178, 125.797)          # 바깥 너클 축 (y 는 좌우 대칭, z 는 플랜지에서)
RG2_INNER_PIVOT = (7.678, 142.297)           # 안쪽 너클 축
RG2_ARM = (-39.592, 38.177)                  # 바깥 너클 축 -> 핑거 축 (핑거 좌표 y, z). 길이 55.0
RG2_FINGER_PAD = dict(y0=14.5, y1=18.95, z0=23.0, z1=52.8, x=10.0)   # 기본 핑거팁(패드)이 붙은 자리 (핑거 좌표, 메시에서 잰 값)

# ---- 전용 핑거팁 (핑거 좌표: +y 가 안쪽, +z 가 끝 쪽)
TIP_OUTER_Y = 14.5        # 핑거팁 바깥면 = RG2 핑거 팔의 안쪽 면
FINGER_THICKNESS = 3.0    # 죠 두께 (닫는 방향). Tripler 위 이웃 Pico 사이 틈 4.4
JAW_Y = TIP_OUTER_Y + FINGER_THICKNESS       # 죠 면 (기판 옆면에 닿는 면)
SHOULDER_DEPTH = 2.5      # 턱이 죠 면에서 안쪽으로 나온 길이 (핀 열 위를 누른다)
JAW_DROP = 3.3            # 턱 면에서 죠 끝까지 (핀 끝 0.8 + 기판 0.96 + 스페이서 쪽 1.54). 다 꽂았을 때 죠 끝이 소켓 윗면보다 0.96 위
JAW_LENGTH = 30.0         # 기판 긴 변 방향 길이
TIP_EXTENSION = 15.0      # RG2 핑거 끝에서 죠 끝까지 더 내려온 길이
MOUNT_HALF_X = 10.0       # 장착부 폭의 절반 (RG2 핑거 폭 20)

# ---- 파지 폭
GRIP_WIDTH_PICO = 21.0
GRIP_WIDTH_SOCKET = 20.32
OPEN_WIDTH_WIDE = 24.0    # 트레이에서
OPEN_WIDTH_TIGHT = 22.2   # Tripler 위에서 (이웃 Pico)
OPEN_WIDTH_SOCKET = 22.32 # Tripler 소켓 쌍을 잡을 때

# ---- 6 포켓 트레이 핑거 홈 (트레이 좌표: 원점 = 윗면 한가운데, 포켓은 x -30/0/30, y +-32, 보드 긴 변이 y)
POCKET_X = (-30.0, 0.0, 30.0)
POCKET_Y = (-32.0, 32.0)
POCKET_HALF_W = 11.0      # 포켓 폭 22 의 절반
NOTCH_LENGTH = 34.0       # 죠 30 + 앞뒤 2
NOTCH_WIDTH = 6.0         # 포켓 벽에서 바깥으로. 포켓 사이 벽(8)은 양쪽에서 파여 뚫린다
NOTCH_INSIDE = 1.0        # 포켓 벽에서 안쪽으로. 헤더 홈(가장자리 10.89)과 포켓 벽(11) 사이에 남는 0.11 mm 턱을 없앤다
NOTCH_DEPTH = 6.0         # 트레이 윗면에서

# ---- Pico / Tripler (v3 STEP 에서 잰 값)
PICO_T = 0.96             # 기판 두께
PICO_PIN_TOP = 1.76       # 기판 아랫면에서 핀 끝(납땜 쪽)까지
PICO_SPACER = 2.5         # 헤더 스페이서 높이
PICO_PIN_BELOW = 8.5      # 기판 아랫면에서 핀 끝(아래)까지
TRAY_LEDGE = -2.0         # 트레이 윗면에서 기판이 앉는 턱까지
TRIPLER_T = 1.6
SOCKET_H = 8.5
SLOT_X = (-29.4, -4.0, 21.4)                 # Tripler 중심에서 슬롯 중심까지

def finger_angle(half_width):
    """죠 면 사이 거리의 절반 -> finger_joint 각도 (rad)"""
    c = half_width - RG2_OUTER_PIVOT[0] + JAW_Y            # = -(a cos t + b sin t), a = RG2_ARM[0], b = RG2_ARM[1]
    a, b = RG2_ARM
    r = math.hypot(a, b); alpha = math.atan2(-a, b)        # a cos t + b sin t = r sin(t - alpha)
    return alpha + math.asin(-c / r)

def finger_pivot(theta):
    """왼쪽 핑거 축의 위치 (그리퍼 좌표 y, z)"""
    a, b = RG2_ARM
    return (-RG2_OUTER_PIVOT[0] + a * math.cos(theta) + b * math.sin(theta), RG2_OUTER_PIVOT[1] - a * math.sin(theta) + b * math.cos(theta))

def tool_length(half_width):
    """플랜지에서 죠 끝까지"""
    return finger_pivot(finger_angle(half_width))[1] + RG2_FINGER_PAD["z1"] + TIP_EXTENSION
