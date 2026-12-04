"""[Pico W 셀] 배치 값 모음 (build_scene.py 와 run_scene.py 가 같이 쓴다)

배치를 바꾸고 싶으면 여기 숫자만 고치고 build_scene.py 를 다시 실행한다.
좌표는 모두 월드 기준 m, 각도는 deg. (AMR = iw_hub nav2 예제 씬 그대로, 창고 대신 scenes/walls.usd 의 방)

위에서 본 배치 (북쪽이 +y):

      y =  0.0   AMR 시작 (-6.0, 0.0)  --->  nav2 예제의 initial_pose 와 같다
        ...
      y = -6.5   AMR 정차 위치 (-4.0, -6.5)   [AMR, 앞이 +x]
      y = -6.65        트레이 (AMR 리프트 위 거치대, 팔 쪽으로 0.15 m 치우침)
      y = -7.25        M0609 받침대
      y = -7.75  ===== 컨베이어 (x: -5.707 ~ -3.707, 물건은 +x 방향으로 이동) =====
                  보드 3개 -> [검사 박스(-5.067)]  기둥(-4.757)  |스토퍼(-4.237)  기둥(-3.757)

컨베이어에는 벨트 위로 솟은 기둥이 양옆에 있다 (끝에서 0.05 m, 1.05 m 지점).
팔이 기둥에 걸리지 않게, 로봇과 스토퍼(집는 자리)는 두 기둥 사이 한가운데에 둔다.
검사 박스는 가운데 기둥 바로 뒤(상류)의 빈 구간에 얹는다. 보드는 박스 -> 스토퍼 순서로 지나간다.
"""

from pathlib import Path

# ------------------------------------------------------------
# 파일 경로
# ------------------------------------------------------------
CELL_DIR = Path(__file__).resolve().parent
SCENE_USD = CELL_DIR / "scenes" / "picow_cell.usd"
ROBOT_URDF = CELL_DIR / "assets" / "m0609_suction" / "m0609_suction.urdf"
ROBOT_DESCRIPTION = CELL_DIR / "assets" / "m0609_suction" / "m0609_suction_description.yaml"
NAV_MAP_YAML = CELL_DIR / "nav" / "picow_cell_map.yaml"

# Isaac Sim 기본 에셋 (에셋 서버 주소 뒤에 붙는 경로)
SCENARIO_ASSET = "/Isaac/Samples/ROS2/Scenario/iw_hub_warehouse_navigation.usd"   # iw_hub nav2 예제 씬
CONVEYOR_ASSET = "/Isaac/Props/Conveyors/ConveyorBelt_A09.usd"                   # 일자 벨트 컨베이어 (원본 4 m)

# 환경 (바닥 + 벽). 예제 씬의 창고(/Warehouse)는 끄고 이 파일을 sublayer 로 깐다.
#   sublayer 라서 Isaac Sim 에서 walls.usd 를 고쳐 저장하면 build_scene.py 를 다시 돌리지 않아도 씬에 반영된다.
#   None 으로 두면 예전처럼 예제의 창고를 그대로 쓴다.
ENVIRONMENT_USD = CELL_DIR / "scenes" / "walls.usd"
WAREHOUSE_PRIM = "/Warehouse"                                                    # 예제 씬의 창고 (바닥 포함)
EXAMPLE_PRIMS_OFF = ["/World/o3dyn_pallet", "/World/o3dyn_pallet_01"]            # 예제 씬에 딸려 온 팔레트 2 개. 셀에 필요 없어서 끈다
WALLS_PRIM = "/World/walls"                    # walls.usd 의 벽 + 지붕(Roof). 방 안쪽 x -12 ~ 4, y -10 ~ 6 (두께 0.2, 높이 6.5)
#   천장 조명은 walls.usd 의 /World/CeilingLights (사각 조명 3 x 3, 3.0 x 0.5 m, 밝기 15000)
#   Nav2 지도는 이 벽 + 셀 자리로 새로 만든다 (벽을 옮기면 build_scene.py 를 다시 실행)

# ------------------------------------------------------------
# prim 경로
# ------------------------------------------------------------
AMR_PRIM = "/World/iw_hub_ROS"                     # 예제 씬에 들어 있는 iw_hub (ROS 그래프 포함)
AMR_LIFT_PRIM = AMR_PRIM + "/lift"                 # 리프트 판 (강체)
AMR_BASE_LINK_PRIM = AMR_PRIM + "/chassis/base_link"
TRAY_MOUNT_PRIM = AMR_LIFT_PRIM + "/tray_mount"    # 정상 트레이 거치대 (리프트에 붙음)
TRAY_PRIM = "/World/Tray"                          # 정상 트레이. 불량 트레이 3 개는 아래 TRAYS 에
TRAY_LOCK_PRIM = "/World/TrayLock"                 # 트레이 잠금 (FixedJoint). 끄면 분리, 켜면 부착
ROBOT_PRIM = "/World/M0609"
GRIPPER_PRIM = ROBOT_PRIM + "/suction_gripper"
SURFACE_GRIPPER_PRIM = GRIPPER_PRIM + "/SurfaceGripper"
SUCTION_TCP_PRIM = GRIPPER_PRIM + "/suction_tcp"
GRIPPER_CAMERA_PRIM = GRIPPER_PRIM + "/Camera"
CONVEYOR_PRIM = "/World/Conveyor"
BELT_PRIM = CONVEYOR_PRIM + "/Belt"                # 벨트 (kinematic 강체 + 표면 속도)
CELL_PRIM = "/World/Cell"                          # 받침대, 스토퍼, 검사 박스, 정차 표시, 카메라
INSPECT_BOX_PRIM = CELL_PRIM + "/InspectionBox"    # 검사 박스. 원점 = 박스 한가운데 아래의 벨트 윗면 (촬영 위치)
INSPECT_CAMERA_PRIM = INSPECT_BOX_PRIM + "/Camera" # 박스 천장에서 벨트를 내려다보는 카메라
PARTS_PRIM = "/World/Parts"                        # 컨베이어 위 Pico W 보드들
OVERVIEW_CAMERA_PRIM = CELL_PRIM + "/OverviewCamera"

# ------------------------------------------------------------
# AMR (iw_hub)
# ------------------------------------------------------------
AMR_START = (-6.0, 0.0, 0.0)             # (x, y, yaw). 예제 씬의 시작 위치 = nav2 params 의 initial_pose
AMR_DOCK = (-4.0, -6.5, 0.0)             # 셀 앞 정차 위치 (base_link 기준). Nav2 목표로 쓰는 값
AMR_HALF_WIDTH = 0.33                    # iw_hub 폭의 절반
AMR_LIFT_TOP_Z = 0.23                    # 리프트 윗면 높이 (리프트 내린 상태)
AMR_LIFT_CENTER_X = -0.257               # base_link 에서 리프트 가운데까지 (뒤쪽)

# ------------------------------------------------------------
# 트레이 거치대 (리프트 위)
# ------------------------------------------------------------
TRAY_SEAT_IN_BASE = (AMR_LIFT_CENTER_X, -0.15)   # base_link 기준 트레이 중심 [x, y]. y -0.15 = 오른쪽(팔 쪽)으로 치우침
TRAY_MOUNT_HEIGHT = 0.17                 # 리프트 윗면에서 트레이 바닥까지 높이
TRAY_SEAT_Z = AMR_LIFT_TOP_Z + TRAY_MOUNT_HEIGHT   # 트레이 바닥 높이 (0.40)
TRAY_SIZE = (0.144, 0.120, 0.005)        # 트레이 [x, y, 두께]
TRAY_POCKET_FLOOR = 0.0035               # 트레이 바닥에서 포켓 바닥면까지
TRAY_POCKET_NAMES = [f"pocket_{j}_{i}" for j in range(2) for i in range(5)]   # 포켓 10개 (행_열)

# 트레이 4 개 (종류별): 리프트 위에 AMR 앞(+x)에서 뒤(-x)로 한 줄. TRAY_SEAT_IN_BASE 는 줄의 가운데다
#   로봇 축에서 가운데 두 개는 약 0.61 m, 바깥 두 개는 약 0.66 m (팔이 닿는다)
#   거치대 판(0.164 m)끼리 틈 0.016 m. 리프트는 base_link 기준 x -0.768 ~ +0.255 라 4 개가 들어간다 (-0.609 ~ +0.095)
#   이름은 PCB_KINDS 와 같다 (normal / missing / assemble_error / break)
#   순서 = 팀 규약의 트레이 번호 (pcb_interfaces 라벨): 0 정상, 1 파손, 2 누락, 3 조립 불량. 0 번이 맨 앞
TRAYS = {                                # 이름: (트레이, 거치대, 잠금, 가운데에서 x 방향으로 떨어진 거리)
    "normal": (TRAY_PRIM, TRAY_MOUNT_PRIM, TRAY_LOCK_PRIM, +0.27),
    "break": ("/World/TrayBreak", AMR_LIFT_PRIM + "/tray_mount_break", "/World/TrayBreakLock", +0.09),
    "missing": ("/World/TrayMissing", AMR_LIFT_PRIM + "/tray_mount_missing", "/World/TrayMissingLock", -0.09),
    "assemble_error": ("/World/TrayAssembleError", AMR_LIFT_PRIM + "/tray_mount_assemble_error",
                       "/World/TrayAssembleErrorLock", -0.27),
}
TRAY_NAMES_KO = {"normal": "정상", "missing": "부품 누락", "assemble_error": "조립 불량", "break": "부품 파손"}
LABEL_SHORT_KO = {"normal": "정상", "break": "파손", "missing": "누락", "assemble_error": "조립불량"}   # 팀 문장에 쓰는 짧은 이름
TRAY_LIP_COLORS = {                      # 거치대 턱 색 (어느 트레이인지 눈으로 구분)
    "normal": (0.1, 0.75, 0.2),          # 초록
    "missing": (0.95, 0.8, 0.05),        # 노랑
    "assemble_error": (0.1, 0.35, 0.9),  # 파랑
    "break": (0.85, 0.1, 0.08),          # 빨강
}

# ------------------------------------------------------------
# 팀 규약 (pcb_interfaces, ~/pcb_ws/src/pcb_interfaces) 중 Isaac 이 맡는 것. run_scene.py 의 TeamLink
# ------------------------------------------------------------
SRV_SPAWN = "/sim/spawn_one"                       # ③ srv SpawnPcb       cell_manager -> Isaac: 벨트 시작 쪽에 PCB 한 장
TOPIC_CONVEYOR_RUN = "/conveyor/run"               # ④ std_msgs/Bool      cell_manager -> Isaac: 벨트 켜기 / 끄기
TOPIC_CAMERA_STREAM = "/inspection/camera/image_raw"   # ⑤ sensor_msgs/Image  Isaac -> 웹 / 모니터: 검사 카메라 영상
CAMERA_STREAM_SKIP = 5                             #    60 Hz 중 5 프레임씩 건너뛴다 -> 약 10 Hz
TOPIC_SNAPSHOT = "/inspection/snapshot"            # ⑥ PcbImage           Isaac -> 비전 PC: 검사 박스에서 찍은 사진 한 장
TOPIC_AT_WORK = "/conveyor/at_work"                # ⑧ std_msgs/Int32     Isaac -> cell_manager: 스토퍼(팔이 집는 자리)에 온 pcb_id
ACTION_SORT = "/robot/sort"                        # ⑨ action SortPcb     cell_manager <-> Isaac 팔: 집어서 라벨 트레이에
TOPIC_GROUND_TRUTH = "/sim/ground_truth"           # ⑭ PcbResult          Isaac -> cell_manager: 소환한 PCB 의 정답 라벨
TOPIC_VISION_RESULT = "/vision/result"             # ⑦ PcbResult          비전 PC -> (cell_manager). --vision 모드에서는 Isaac 이 직접 받아 분류
IMAGE_FRAME_ID = "inspection_camera"               # 사진 / 영상의 header.frame_id
TEAM_AUTO_EMPTY_TRAY = True                        # 트레이 포켓 10 개가 다 찬 뒤 또 담으라고 하면 그 트레이를 비우고 담는다 (시뮬레이션 편의)
#   Isaac 내장 Python 3.11 용으로 빌드한 pcb_interfaces (bash ~/pcb_ws/isaac/build_interfaces_isaac.sh)
PCB_INTERFACES_PY = Path.home() / "pcb_ws/install_isaac/pcb_interfaces/lib/python3.11/site-packages"

LABEL_TO_TRAY = {                        # 라벨(= 트레이 번호) -> 트레이. 팀 규약 (PcbResult 상수와 같다)
    0: "normal",                         # NORMAL         정상
    1: "break",                          # BROKEN         부품 파손
    2: "missing",                        # MISSING        부품 누락
    3: "assemble_error",                 # ASSEMBLY_ERROR 조립 불량
}
TRAY_TO_LABEL = {kind: label for label, kind in LABEL_TO_TRAY.items()}

# ------------------------------------------------------------
# M0609 + 흡착 그리퍼
# ------------------------------------------------------------
ROBOT_TO_TRAY = 0.60                     # 로봇 축에서 (정차한 AMR 의) 트레이 중심까지 수평 거리
PEDESTAL_HEIGHT = 0.65                   # 받침대 높이 = 로봇 base_link 높이
PEDESTAL_WIDTH = 0.16                    # 받침대 기둥 한 변
ROBOT_XY = (
    AMR_DOCK[0] + TRAY_SEAT_IN_BASE[0],                          # -4.257
    AMR_DOCK[1] + TRAY_SEAT_IN_BASE[1] - ROBOT_TO_TRAY,          # -7.25
)
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
HOME_DEG = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]      # 대기 자세: 팔꿈치 90 deg, 흡착 컵이 아래를 본다
BOARD_SIZE = (0.021, 0.051, 0.00097)     # Pico W PCB 판 [x, y, 두께]

# ------------------------------------------------------------
# 컨베이어 (원본을 CONVEYOR_SCALE 배로 줄여서 쓴다)
#   원본 A09: 길이 4.0 m, 벨트 폭 0.90 m, 벨트 윗면 높이 1.781 m  -> M0609 가 닿지 않는 높이
#   0.5 배:   길이 2.0 m, 벨트 폭 0.45 m, 벨트 윗면 높이 0.8905 m
# ------------------------------------------------------------
CONVEYOR_SCALE = 0.5
CONVEYOR_TO_ROBOT = 0.50                 # 로봇 축에서 벨트 중심선까지 수평 거리
CONVEYOR_END_AHEAD = 0.55                # 벨트 끝이 로봇 축보다 +x 로 이만큼 앞 (= 로봇이 두 기둥 사이 가운데)
CONVEYOR_POLES_FROM_END = (0.05, 1.05)   # 벨트 위로 솟은 기둥 위치 (벨트 끝에서 잰 거리, 양옆 모두. 높이 1.155 m)
STOPPER_FROM_END = 0.53                  # 스토퍼 위치 (벨트 끝에서 잰 거리). 보드가 로봇 바로 옆에서 멈춘다
BELT_SPEED = 0.10                        # 벨트 속도 (m/s). +x 방향 (로봇 쪽으로 물건이 온다)
#   주의: USD 에 넣는 표면 속도는 벨트 prim 기준 값이라 배율만큼 줄어든다 -> BELT_SPEED / CONVEYOR_SCALE 를 넣는다
BELT_TOP_Z = 1.781 * CONVEYOR_SCALE      # 벨트 윗면 높이 (0.8905)
BELT_HALF_WIDTH = 0.45 * CONVEYOR_SCALE
BELT_LENGTH = 3.967 * CONVEYOR_SCALE
RAIL_TOP_Z = 1.803 * CONVEYOR_SCALE      # 벨트 양옆 난간 윗면 높이 (벨트보다 11 mm 높다)
CONVEYOR_ORIGIN = (
    ROBOT_XY[0] + CONVEYOR_END_AHEAD,                            # 원본의 원점이 벨트 끝 (-4.157)
    ROBOT_XY[1] - CONVEYOR_TO_ROBOT,                             # -7.75
    0.0,
)
STOPPER_THICKNESS = 0.006
STOPPER_HEIGHT = 0.002                   # 스토퍼가 벨트 위로 나온 높이. 낮아야 한다:
#   흡착 컵(지름 약 4 cm)이 보드(폭 21 mm)보다 넓어서, 스토퍼가 높으면 컵이 스토퍼 위에 걸려 못 내려간다
STOPPER_X = CONVEYOR_ORIGIN[0] - STOPPER_FROM_END                 # 스토퍼 판 중심 x
PICK_POINT = (                           # 스토퍼에 닿아 멈춘 첫 번째 보드의 윗면 가운데 (흡착할 자리)
    STOPPER_X - STOPPER_THICKNESS / 2 - BOARD_SIZE[0] / 2,
    CONVEYOR_ORIGIN[1],
    BELT_TOP_Z + BOARD_SIZE[2],
)

# ------------------------------------------------------------
# 검사 박스 (벨트를 덮는 상자 + 천장 카메라 + 바 조명 2개)
#   보드가 박스 한가운데(INSPECT_POINT)에 오면 벨트를 세우고 카메라로 찍는다 -> 검출 -> 벨트 다시 출발
#   자리: 벨트 끝에서 1.205 ~ 1.80 m 구간만 난간 위가 비어 있다 (그 앞은 가운데 기둥 받침, 뒤는 끝 구조물)
# ------------------------------------------------------------
INSPECT_BOX_FROM_END = 1.36              # 박스 중심 위치 (벨트 끝에서 잰 거리)
INSPECT_BOX_SIZE = (0.28, 0.50, 0.30)    # [벨트 방향 길이, 바깥 폭, 벨트 윗면에서 천장 안쪽까지 높이]
INSPECT_BOX_WALL = 0.01                  # 판 두께
INSPECT_BOX_SLOT = 0.04                  # 입구 / 출구 높이 (벨트 윗면에서. 보드가 지나가는 틈)
INSPECT_POINT = (                        # 촬영 위치 = 박스 한가운데 아래의 벨트 윗면
    CONVEYOR_ORIGIN[0] - INSPECT_BOX_FROM_END,                   # -5.067
    CONVEYOR_ORIGIN[1],
    BELT_TOP_Z,
)
INSPECT_CAMERA_HEIGHT = 0.26             # 벨트 윗면에서 카메라까지 (카메라는 똑바로 아래를 본다)
INSPECT_CAMERA_RESOLUTION = (640, 480)   # [가로, 세로] 픽셀
INSPECT_CAMERA_FOCAL = 24.0              # 초점 거리 (mm). 가로 센서 폭은 20.955 mm
INSPECT_CAMERA_APERTURE = 20.955
#   카메라에 찍히는 벨트 범위 (가로 = 벨트 방향 x). 사진 오른쪽 = +x (보드가 가는 쪽), 사진 위 = +y (로봇 쪽)
INSPECT_VIEW_WIDTH = INSPECT_CAMERA_HEIGHT * INSPECT_CAMERA_APERTURE / INSPECT_CAMERA_FOCAL      # 0.227 m
INSPECT_M_PER_PIXEL = INSPECT_VIEW_WIDTH / INSPECT_CAMERA_RESOLUTION[0]                          # 0.355 mm
INSPECT_LIGHT_INTENSITY = 8000.0         # 바 조명 밝기
INSPECT_SETTLE = 0.5                     # 벨트를 세운 뒤 찍기까지 기다리는 시간 (초)

# ------------------------------------------------------------
# 컨베이어 위에 미리 올려 둘 Pico W 보드 (0 이면 안 만든다)
#   검사 박스 입구 바로 앞(상류)부터 벨트 시작 쪽으로 늘어놓는다. 박스 뒤로 벨트가 0.48 m 뿐이라 3 개까지 들어간다
# ------------------------------------------------------------
PART_COUNT = 3
PART_FIRST_BEFORE_BOX = 0.08             # 첫 보드가 박스 입구에서 떨어진 거리
PART_SPACING = 0.17                      # 보드 사이 간격 (카메라에 한 장씩만 찍히려면 0.13 이상)

# ------------------------------------------------------------
# 보드 계속 공급 (run_scene.py --feed). 벨트 시작 쪽에 새 보드를 하나씩 놓는다
#   벨트가 돌고 있고, 벨트 위 보드가 FEED_MAX_ON_BELT 개보다 적고, 놓을 자리(PART_SPACING)가 비어 있을 때만 놓는다
#   -> 팔이 집어 가지 않으면 벨트 위에 3 개가 쌓인 채로 멈춘다
# ------------------------------------------------------------
FEED_SPAWN_X = CONVEYOR_ORIGIN[0] - BELT_LENGTH + 0.05            # 새 보드를 놓는 자리 x (벨트 시작점에서 0.05 m, -5.64)
#   팀 규약 / 비전 시험(한 장씩)에서 PCB 를 놓는 자리: 검사 박스 입구 바로 앞 (촬영 위치에서 0.2 m 앞, -5.267)
#   벨트 시작점(FEED_SPAWN_X)보다 0.37 m 가까워서 소환 -> 촬영이 약 5.7 초에서 2 초로 준다
TEAM_SPAWN_X = INSPECT_POINT[0] - 0.20
FEED_MAX_ON_BELT = 3
FEED_NORMAL_RATIO = 0.5                  # --pcb mixed 에서 정상 보드가 나올 확률. 나머지는 불량 14 종 중 하나 (고르게)

# ------------------------------------------------------------
# 정상 / 불량 PCB (YOLO 촬영용). STEP 은 assets/PicoW_asset 에, 변환한 USD 는 assets/pcb/<종류>/ 에 둔다
#   변환: isaac_python build_pcb_assets.py      실행: run_normal.py / run_break.py / run_missing.py / run_assemble_error.py
# ------------------------------------------------------------
PCB_STEP_DIR = CELL_DIR / "assets" / "PicoW_asset"
PCB_USD_DIR = CELL_DIR / "assets" / "pcb"
PCB_KINDS = {                            # 종류 이름: PicoW_asset 안의 STEP 파일 또는 폴더
    "normal": "PicoW_normal.step",                 # 정상 1 개
    "break": "PicoW_Break",                        # 파손 (Break1 ~ 5)
    "missing": "PicoW_missing",                    # 부품 누락 (missing1 ~ 6)
    "assemble_error": "PicoW_AssebleError",        # 조립 불량 (AssembleError1 ~ 3). 폴더 이름의 철자가 원래 이렇다
}
#   STEP 파일은 모두 mm 단위, 같은 좌표계다: PCB 판이 x 0 ~ 21, y 0 ~ 51, z -0.96 ~ 0 (윗면이 z = 0)
#   -> 어느 보드든 "PCB 판 한가운데"가 이 점이다. 불량 보드도 이 점을 원점으로 맞춘다 (부품이 빠져도 원점이 안 흔들린다)
PCB_STEP_ORIGIN_MM = (10.5, 25.5, -0.48)


def pcb_step_files(kind):
    """종류(kind)에 속한 STEP 파일 목록 (번호 순)"""
    source = PCB_STEP_DIR / PCB_KINDS[kind]
    return [source] if source.is_file() else sorted(source.glob("*.step"))


def pcb_usd_file(kind, step_file):
    """STEP 파일을 변환해 둔 씬용 USD 경로 (예: assets/pcb/break/PicoW_Break1.usd)"""
    return PCB_USD_DIR / kind / (Path(step_file).stem + ".usd")


def tray_seat_world(amr_pose, tray="normal"):
    """AMR (x, y, yaw deg) 가 주어졌을 때 트레이(TRAYS 의 이름) 바닥 가운데의 월드 좌표 (x, y, z) 와 yaw"""
    import math

    x, y, yaw = amr_pose
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    sx, sy = TRAY_SEAT_IN_BASE[0] + TRAYS[tray][3], TRAY_SEAT_IN_BASE[1]
    return (x + c * sx - s * sy, y + s * sx + c * sy, TRAY_SEAT_Z), yaw
