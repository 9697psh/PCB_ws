"""SCARA 단위 시험 셀 배치·속도 값 (단위: m, s, deg 는 이름에 _DEG)

좌표: 월드 원점 = SCARA 받침 바닥 중심 = 로봇 테이블 윗면. +z 위.
로봇 팔은 관절값 0 에서 -x 로 뻗는다 (J1 축 = 원점). 작업 반경은 약 0.15 ~ 0.34 m.

  +y
   ^      [트레이 컨테이너 2x3]          로봇 테이블
   |
   o----> +x   (원점 = SCARA 받침)
   |
      [투입 컨베이어: -x 끝에서 PCB 스폰 -> +x 로 이동 -> 집는 자리에서 정지]   별도 스탠드
"""
from pathlib import Path
import json
import os

CELL_DIR = Path(__file__).resolve().parent
DESC_DIR = Path(os.environ.get("SCARA_DESC_DIR", CELL_DIR.parent / "scara_description"))   # 로봇·그리퍼 폴더 (scara_cell 옆). 다른 곳이면 환경변수로
ROBOT_USD = DESC_DIR / "urdf" / "scara_gripper" / "scara_gripper.usd"   # SCARA + 흡착 그리퍼 (컵 A/B Surface Gripper)
ROBOT_USD_BARE = DESC_DIR / "urdf" / "scara_isaac" / "scara_isaac.usd"  # 그리퍼 없는 SCARA (예전)
GRIPPER_TOOLS = DESC_DIR / "tools"                              # vacuum_gripper.py (흡착 제어)
PCB_USD = CELL_DIR / "assets" / "picow" / "PicoW_normal.usd"                         # 강체 10 g + 판 충돌 상자
GRIPPER_PARAMS = DESC_DIR / "gripper_params.json"           # 개발 중인 흡착 그리퍼 설계값

# ---------------- 조명 ----------------
LIGHT_DOME, LIGHT_SUN = 450.0, 200.0   # 너무 밝으면 카메라 영상에서 초록 기판 색이 날아간다

# ---------------- 물리 ----------------
PHYSICS_DT = 1.0 / 120.0
RENDER_DT = 1.0 / 60.0

# ---------------- SCARA (GX4-A351) ----------------
L1, L2 = 0.220, 0.130            # 팔 길이
SHAFT_Z0 = 0.124                 # J3 = 0 일 때 샤프트 아랫면 높이
J_LIMIT = {                      # (하한, 상한): rad / m.  URDF 와 같은 값
    "joint1": (-2.88, 2.88),
    "joint2": (-2.46, 2.46),
    "joint3": (0.0, 0.150),      # 아래로 내려가는 방향이 +
    "joint4": (-6.28, 6.28),
}
# 궤적 계획에 쓰는 최대 속도 / 가속도 (가정값. Epson GX4 카탈로그로 바꿀 것)
J4_SOFT_MARGIN = 0.6           # J4 는 한계(±6.28 rad)에서 이만큼 안쪽만 쓴다. 한 방향으로 감기다 한계에서 360° 뒤집혀 보드를 떨어뜨린 버그 (2026-12-03)
J_VMAX = {"joint1": 5.0, "joint2": 6.0, "joint3": 1.0, "joint4": 20.0}       # rad/s, m/s
J_AMAX = {"joint1": 40.0, "joint2": 60.0, "joint3": 8.0, "joint4": 150.0}    # rad/s^2, m/s^2
PHYSX_VMAX_MARGIN = 1.3          # 물리 쪽 관절 속도 상한 = 계획 최대 속도 x 이 값 (USD 의 3 rad/s 를 덮어쓴다)

# ---------------- 그리퍼 (개발 중인 흡착 그리퍼의 설계값을 따른다) ----------------
_gp = json.loads(GRIPPER_PARAMS.read_text(encoding="utf-8")) if GRIPPER_PARAMS.exists() else {}
TOOL_LENGTH = -(_gp.get("tcp_in_shaft_m", [0, 0, -0.048])[2])                  # 샤프트 아랫면 -> TCP
TCP_IN_BOARD = tuple(v * 1e-3 for v in _gp.get("board_to_tcp", {}).get("tcp_xy_in_board_mm", [0.0, -5.375]))
TCP_Z_ABOVE_BOARD = _gp.get("board_to_tcp", {}).get("tcp_z_above_board_center_mm", 1.43) * 1e-3
TOOL_YAW_TO_BOARD_DEG = -90.0    # 보드 yaw = 도구 yaw + 이 값 (그리퍼 x = 보드 +y)
GRIP_TOL_XY, GRIP_TOL_Z = 0.003, 0.003   # 가상 흡착: 이 안에 들어와야 붙는다
GRIPPER_MODE = "vacuum"          # vacuum: Surface Gripper (컵 A/B) | virtual: 예전 가상 흡착 (비교용)
VACUUM_KPA = 60.0                # 진공 세기 -> 컵별 힘 한계 (vacuum_gripper.set_vacuum)
PICK_GAP = 0.0003                # 집을 때 컵 A 입술 - RP2040 윗면 (눌러 붙이지 않는다)
# J3 처짐 보정: (샤프트 0.339 + 빈 링크 0.010 + 그리퍼 0.065 kg) x g / J3 강성 20000 N/m. 명령 높이를 이만큼 올린다
J3_SAG_COMP = (0.339 + 0.010 + 0.0649) * 9.81 / 20000.0
# 밀봉 검사 (Surface Gripper 는 광선이 칩에 닿기만 하면 붙어서 실제보다 관대하다): 컵 중심이 칩 안에 들어와 컵 둘레가 칩을 벗어나지 않는가
#   (보드 좌표 칩 중심 mm, 칩 반폭 mm (x, y), 컵 반지름 mm, 그리퍼 x 방향 컵 위치 mm)
_cups = _gp.get("cups", {})                                     # 컵 지름은 그리퍼 설계값을 따른다 (2026-12-04 컵 A Ø6 -> Ø5)
CUP_SEAL = {"a": ((0.0, 1.55), (3.5, 3.5), _cups.get("a", {}).get("diameter_mm", 6.0) / 2, +6.925),   # 컵 A -> RP2040 7x7: Ø5 여유 ±1.0 mm (Ø6 이면 ±0.5)
            "b": ((0.0, -12.30), (6.0, 5.0), _cups.get("b", {}).get("diameter_mm", 8.0) / 2, -6.925)}  # 컵 B Ø8 -> RF 실드 12x10: 여유 x ±2.0, y ±1.0 mm
PCB_PARTS_COL = [("rp2040", (0.0, 1.55), (7.0, 7.0), 1.43), ("rf_shield", (0.0, -12.30), (12.0, 10.0), 2.18)]   # 이름, 중심 mm, 크기 mm, 윗면 mm

# ---------------- 로봇 테이블 ----------------
TABLE_TOP_Z = 0.0
TABLE_X, TABLE_Y = (-0.90, 0.30), (-0.12, 0.32)
TABLE_THICK, TABLE_HEIGHT = 0.03, 0.75
FLOOR_Z = TABLE_TOP_Z - TABLE_HEIGHT

# ---------------- 투입 컨베이어 (별도 스탠드, 멈추지 않고 계속 돈다) ----------------
BELT_X, BELT_Y = (-0.80, 0.12), (-0.275, -0.155)
BELT_TOP_Z = 0.005
BELT_SPEED = 0.08                # m/s
SPAWN_X = -0.76                  # PCB 가 생기는 x (카메라 시야 바로 앞)
SPAWN_INTERVAL = (1.6, 2.6)      # 다음 PCB 까지 시간 (무작위, s)
SPAWN_MIN_GAP = 0.075            # 앞 PCB 가 이만큼 떠나야 다음을 낸다 (겹침 방지)
SPAWN_JITTER_Y = 0.025           # 폭 방향 흐트러짐 (+-)
SPAWN_YAW_BASES_DEG = (0.0, 90.0, 180.0, 270.0)  # 정자세 / 90 / 180 / 270 도 돌아서 나온다
SPAWN_YAW_JITTER_DEG = 15.0      # 그 위에 조금 틀어짐 (+-)
BELT_END_MARGIN = 0.03           # 벨트 끝에서 이만큼 전까지 못 집으면 놓친 것 (치운다)
PICK_WINDOW_X = (-0.24, -0.03)   # 로봇이 벨트 위 PCB 를 집을 수 있는 x 범위 (반경 0.34 m 이내)

# ---------------- 비전 카메라: RealSense D455 (Isaac Sim 에셋, 벨트 상류에 고정, 로봇 작업 범위 밖) ----------------
# 컬러 OV9782 1280 x 800, 수평 화각 약 90 deg. 깊이 최소 거리 (약 0.4 m) 를 지키려고 벨트 위 0.40 m 에 단다
#   -> 시야 약 0.81 (벨트 폭 방향) x 0.51 m (벨트 방향), 약 0.63 mm/화소
RS_D455_URL = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1/Isaac/Sensors/Intel/RealSense/rsd455.usd"
RS_COLOR_CAMERA = "Camera_OmniVision_OV9782_Color"
CAM_MOUNT_POS = (-0.58, -0.215 + 0.0115, BELT_TOP_Z + 0.40)   # 에셋 원점 (= 렌즈 면). 컬러 카메라가 벨트 중심 위에 오게 y 를 맞춤
CAM_MOUNT_PITCH_DEG = 90.0       # 수직 하향
CAM_RES = (1280, 800)
CAM_CALIB = CELL_DIR / "cam_calib.json"    # 씬을 만들 때 카메라 자세/내부값을 여기에 쓴다
VISION_CAM_PRIM = "/World/D455/RSD455/" + RS_COLOR_CAMERA
VIS_ROI_X = (-0.82, -0.36)       # 이 x 범위의 검출만 쓴다 (벨트 시작 전, 로봇이 들어오는 쪽 제외)
VIS_ROI_Y = (BELT_Y[0] - 0.005, BELT_Y[1] + 0.005)   # 벨트 폭 안만 (D455 는 화각이 넓어 교체 중인 컨테이너의 보드까지 보인다)
CAM_PERIOD = 0.10                # 촬영 주기 (s, 시뮬레이션 시간)
VIS_HUE = (55, 85)               # OpenCV HSV (H 0~179): 초록 기판 (렌더링에서 H 약 70, 벨트는 H 120)
VIS_SAT_MIN, VIS_VAL_MIN = 10, 120   # 기판 초록이 옅다 (S 중앙값 약 20)
VIS_SILVER_SAT_MAX, VIS_SILVER_VAL_MIN = 8, 200    # RF 실드 (은색/흰색: 채도가 거의 0)
VIS_SHIELD_MIN_MM2 = 50.0       # RF 실드로 볼 은색 덩어리 최소 넓이 (실드 = 약 120 mm2)
VIS_USB_PROBE_MM = 4.0          # 보드 끝 바깥 이 깊이 안에서 USB 커넥터 (흰 화소) 를 찾는다
VIS_USB_MIN_MM2 = 6.0           # 양 끝 흰 화소 넓이 차이가 이보다 커야 USB 단서로 방향을 정한다
VIS_AREA_MIN_MM2 = 500.0         # 이보다 작은 초록 덩어리는 무시 (보드 = 약 1100 mm2)
VIS_CENTER_TO_ORIGIN = (0.0, 0.0)   # 초록 영역 중심에서 본 에셋 원점 (보드 좌표, m). 보정 시험으로 정한다
TRACK_MATCH_DIST = 0.012         # 새 검출을 기존 추적과 같은 보드로 볼 거리
# ---------------- Epson 컨베이어 트래킹 에뮬레이터 (ros/epson_cnv_node.py) ----------------
CNV_QUE_REJECT = 0.015           # Cnv_QueAdd: 큐에 이미 있는 부품과 이 거리 안이면 같은 부품으로 보고 거부 (평균하지 않는다)
CNV_UPSTREAM, CNV_DOWNSTREAM = -0.24, -0.03   # 집는 구역 상류/하류 한계 (월드 x, m). 큐 위치는 '래치 엔코더' 기준

# ---------------- 트레이 컨테이너 (로봇 테이블 위) ----------------
CONTAINER_CENTER = (-0.237, 0.1225)   # 컨테이너 판 중심 xy
TRAY_COLS_X = (-0.195, -0.237, -0.279)   # 트레이 중심 x (3 열)
TRAY_ROWS_Y = (0.085, 0.160)              # 트레이 중심 y (2 줄)
TRAY_YAW_DEG = 0.0               # 놓인 보드의 올바른 방향 (보드 +y = USB 쪽이 월드 +y)
PLATE_SIZE = (0.155, 0.175, 0.010)        # 컨테이너 판 (x, y, 두께)
POCKET = (0.025, 0.057)          # 포켓 안쪽 (보드 21 x 52.4 mm + 여유)
TRAY_WALL, TRAY_WALL_H, TRAY_FLOOR = 0.004, 0.005, 0.002
EXCHANGE_DX = -0.50              # 6 개가 차면 컨테이너가 이만큼 -x 로 빠졌다가 빈 컨테이너가 들어온다
EXCHANGE_SPEED = 1.00            # m/s

# ---------------- 동작 ----------------
TRAVEL_CLEAR = 0.030             # 옮길 때 TCP 를 목표보다 이만큼 위로
PLACE_GAP = 0.0003               # 놓을 때 보드 아랫면 - 포켓 바닥. 눌러 넣은 채 진공을 끊으면 보드가 튕겨 나간다 (그리퍼 세션 사례 T2)
SETTLE_TOL_XY, SETTLE_TOL_Z, SETTLE_TOL_YAW_DEG = 0.0005, 0.0015, 0.5
SETTLE_TIMEOUT = 0.6
GRIP_DWELL, RELEASE_DWELL = 0.05, 0.05   # 흡착 / 해제 대기 (가상 흡착이라 짧게. 실제 그리퍼 값으로 바꿀 것)
CHECK_DELAY = 0.30               # 놓고 나서 이만큼 뒤에 보드 자세를 잰다

PCB_BOTTOM_BELOW_ORIGIN = 0.0005  # PicoW 에셋 원점은 보드 아랫면보다 0.5 mm 위
