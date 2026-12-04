"""[PCB 공장] 배치 값 모음 (build_factory_env.py, build_scene.py, run_scene.py 가 같이 쓴다)

배치를 바꾸고 싶으면 여기 숫자만 고치고 build_scene.py 를 다시 실행한다 (건물을 바꿨으면 build_factory_env.py 먼저).
좌표는 모두 월드 기준 m, 각도는 deg. 공장 바닥 윗면 = z 0. 북쪽이 +y, 동쪽이 +x.

위에서 본 배치 (라인 3 개는 모두 같은 모양, 물건은 서 -> 동 (+x) 으로 간다):

    x -14 (서쪽 벽)                                                  x -6.6
     |[투입 장비]==MAIN==[검사 박스]==MAIN==[분기]====PICK====[정지점]==| 라인 끝
     |                                     \\        [M0609]   ← 로봇 (라인 북쪽 0.5 m)
     |                                      \\ BRANCH (내려가는 벨트)   [AMR 자리] ← 로봇 북쪽, 트레이 4 개
     |                                       [폐기 상자]
    라인 1 y 0.0 (Pico W, 왼쪽 = 투입 장비를 볼 때 왼쪽) / 라인 2 y 5.0 / 라인 3 y 10.0

벨트 구간 (팀 규약 v0.3, ④ ConveyorRun.zone): 1 MAIN (투입 -> 검사 박스 -> 분기), 2 PICK (분기 -> 로봇팔 앞 정지점),
3 BRANCH (분기 -> 폐기 상자). 구간마다 따로 켜고 끈다. 분기 문(diverter)이 폐기 PCB 를 BRANCH 로 민다.

처리 규칙 (v3, ROUTE_OF_LABEL): 정상(0) / 수리 가능(2 누락, 3 조립 불량) 은 직진해 로봇팔 앞에 서고 팔이 AMR 트레이에 담는다.
폐기(1) 는 분기 벨트로 흘러 폐기 상자에 떨어진다. (v2 까지는 반대였다: 정상이 분기 -> 상자, 불량을 팔이 담았다)
"""

import math
from pathlib import Path

# ------------------------------------------------------------
# 파일 경로
# ------------------------------------------------------------
CELL_DIR = Path(__file__).resolve().parent
SCENE_USD = CELL_DIR / "scenes" / "pcb_factory.usd"             # build_scene.py 가 만드는 최종 씬
ENVIRONMENT_USD = CELL_DIR / "scenes" / "pcb_factory_env.usd"   # build_factory_env.py 가 만드는 공장 건물 + 꾸밈
ROBOT_URDF = CELL_DIR / "assets" / "m0609_suction" / "m0609_suction.urdf"
ROBOT_DESCRIPTION = CELL_DIR / "assets" / "m0609_suction" / "m0609_suction_description.yaml"
NAV_MAP_YAML = CELL_DIR / "nav" / "pcb_factory_map.yaml"

# Isaac Sim 기본 에셋 (에셋 서버 주소 뒤에 붙는 경로)
SCENARIO_ASSET = "/Isaac/Samples/ROS2/Scenario/iw_hub_warehouse_navigation.usd"   # iw_hub nav2 예제 씬 (AMR + ROS 그래프)
CONVEYOR_DIR = "/Isaac/Props/Conveyors/"
WAREHOUSE_PRIM = "/Warehouse"                                                    # 예제 씬의 창고. 끄고 우리 공장을 쓴다
EXAMPLE_PRIMS_OFF = ["/World/o3dyn_pallet", "/World/o3dyn_pallet_01"]            # 예제 씬에 딸려 온 팔레트 2 개

# ------------------------------------------------------------
# 공장 건물 (build_factory_env.py). Isaac 모듈 창고 조각(10 m 칸)을 0.5 배 -> 5 m 칸, 천장 약 5 m
#   칸 (열, 행): 열 0 = x -14 ~ -9 (투입 열), 1 = -9 ~ -4, 2 = -4 ~ 1, 3 = 1 ~ 6 / 행 0 = y -3.5 ~ 1.5 ... 4 = 16.5 ~ 21.5
#   값: (종류, 벽 방향, 벽 무늬). center = 벽 없음, straight = 벽 하나 (W/S/E/N), corner = 벽 둘 (NW/SW/SE/NE)
#   벽 무늬 (straight): a01 전기함, a05 민무늬, a09 셔터 문 + 출입문, a10 양문, a12 창문
# ------------------------------------------------------------
FACTORY_PIECE_SCALE = 0.5
FACTORY_CELL = 5.0
FACTORY_X0, FACTORY_Y0 = -14.0, -3.5
FACTORY_CELLS = {
    (0, 0): ("corner", "SW", None), (0, 1): ("straight", "W", "a05"), (0, 2): ("corner", "NW", None),
    (1, 0): ("straight", "S", "a12"), (1, 1): ("center", None, None), (1, 2): ("center", None, None),
    (1, 3): ("corner", "NW", None),
    (2, 0): ("straight", "S", "a10"), (2, 1): ("center", None, None), (2, 2): ("center", None, None),
    (2, 3): ("center", None, None), (2, 4): ("corner", "NW", None),
    (3, 0): ("corner", "SE", None), (3, 1): ("straight", "E", "a12"), (3, 2): ("straight", "E", "a01"),
    (3, 3): ("straight", "E", "a09"), (3, 4): ("corner", "NE", None),
}
FACTORY_FILL_LIGHT = 300.0               # 은은한 전체 조명 (DomeLight)
FACTORY_CEILING_LIGHT_Z = 4.2            # 칸마다 하나씩 다는 천장 사각 조명 높이
FACTORY_ROOF = False                     # False: 지붕과, 위에서 내려다볼 때 시야를 가리는 천장 쪽 구조물을 모두 뗀다. 빛을 내는 조명(CeilingLights)은 그대로 남는다
FACTORY_ROOF_CUT_Z = 4.0                 # 바닥에서 이 높이보다 위에만 있는 것을 뗀다 (지붕, 천장 판, 트러스, 배관, 환기 덕트, 배선, 등기구 모형). 벽은 바닥부터라 남는다
FACTORY_ROOF_KEEP_NAMES = ("fusebox", "exteriorborder")   # 그 높이에 있어도 남기는 것: 벽에 붙은 전기함, 바깥벽 위 테두리 (시야를 안 가린다)
FACTORY_ROOF_FACE_CUT_PARENT = "sm_wall_"                 # 벽과 지붕이 한 덩어리인 조각(가장자리 칸): 이 이름 아래 메시는 CUT_Z 위에만 있는 면만 잘라 낸다
FACTORY_ROOF_FACE_CUT_SKIP = ("exteriorwall", "roof01", "frame", "window")   # 면을 자르지 않는 것 (바깥벽과 그 윗면, 벽 쪽 기둥 틀, 창틀)
FACTORY_CEILING_LIGHT_INTENSITY = 6000.0

# 구역 (꾸밈 프롭 / 바닥 선)
SHIPPING_AREA = (1.4, 12.0, 5.6, 21.1)   # 출하장 [x0, y0, x1, y1]. 동쪽 벽 셔터 문(y 14 쯤)으로 나간다
TRAY_EXCHANGE_XY = (3.2, 20.7)           # 출하장의 트레이 교체대 (빈 트레이). AMR 은 그 앞(남쪽) 초록 구역에 선다
QC_TABLE_XY = (-0.5, -2.9)               # 검사 장비 보정대 (남쪽 벽 앞)
AMR_AISLE = [(-6.0, 3.0), (-2.8, 3.0), (-2.8, 13.0), (1.4, 13.0)]   # AMR 통로 가운데 선 (라인 앞 -> 출하장), 바닥 노란 선
# 수리 구역 (동쪽 빈 바닥. 통로의 갈림길 (-2.8, 3) 에서 북쪽 = 출하장, 직진 = 수리 구역)
#   AMR 은 동쪽을 보고 선다 -> 트레이가 오른쪽(남쪽) = 수리대 쪽. 라인 자리에서 팔과 마주 서는 것과 같은 배치다
REPAIR_AREA = (1.9, 0.9, 4.8, 3.6)       # 수리 구역 [x0, y0, x1, y1] 바닥 파란 선
REPAIR_TABLE_XY = (3.24, 1.6)            # 수리대 (탁자 + 빈 트레이). 나중에 수리 팔은 수리대와 AMR 사이 (3.24, 2.25) 에
AMR_AISLE_REPAIR = [(-2.8, 3.0), (2.2, 3.0)]   # 갈림길 -> 수리 구역, 바닥 파란 선

# ------------------------------------------------------------
# 라인 3 개 (모두 같은 모양). LINES[0] = 라인 1 = Pico W (지금 쓰는 라인)
#   컨베이어 조각 (Isaac Props/Conveyors, CONVEYOR_SCALE 배):
#     투입  A09 (시작, 2 m) -> 검사 A06 (1 m) -> 분기 A21 (Y 자, 2 m, 180 deg 돌림) -> 정지 A09 (끝, 2 m, 180 deg 돌림)
#     분기 가지 -> 곧은 경사 벨트 (직접 만든 판, 1.6 m 가며 0.89 -> 0.30 m) -> 폐기 상자 (넓은 상자, 바닥)
#   A09 / A06 / A21 의 벨트 위로 솟은 기둥: 조각의 연결 끝에서 0.05 m, 1.05 m (양옆). 팔과 검사 박스는 그 사이에 둔다
# ------------------------------------------------------------
LINE_COUNT = 3
LINE_Y = [0.0, 5.0, 10.0]                # 라인 중심선 y. 라인 1 = 남쪽 (투입 장비 쪽을 보면 왼쪽)
LINE_BOARD = ["picow", None, None]       # 라인마다 올리는 보드 (None = 아직 안 씀. 나중에 다른 보드)
LINE_START_X = -13.6                     # 투입 조각(A09)의 시작 끝 (투입 장비 안)
CONVEYOR_SCALE = 0.5
BELT_TOP_Z = 1.781 * CONVEYOR_SCALE      # 벨트 윗면 높이 (0.8905)
BELT_HALF_WIDTH = 0.45 * CONVEYOR_SCALE  # 벨트 폭의 절반 (0.225)
RAIL_TOP_Z = 1.803 * CONVEYOR_SCALE      # 벨트 양옆 난간 윗면 높이 (벨트보다 11 mm 높다)
BELT_SPEED = 0.20                        # 벨트 속도 (m/s)
#   주의: USD 에 넣는 표면 속도는 벨트 prim 기준 값이라 배율만큼 줄어든다 -> BELT_SPEED / CONVEYOR_SCALE 를 넣는다

ZONES = {"main": 1, "pick": 2, "branch": 3}      # 구간 이름 -> 번호 (팀 규약 ④ zone. 0 = 전체)

# 조각 배치: 이름 -> (에셋, 조각 원점의 x (LINE_START_X 기준), yaw, 구간별 벨트 prim {벨트 이름: (구간, 흐르는 방향 부호)})
#   흐르는 방향 부호: 벨트 prim 의 로컬 +x 로 흐르면 +1, -x 면 -1 (180 deg 돌린 조각, 분기 가지, 거꾸로 쓰는 경사)
LINE_PIECES = {
    "infeed": ("ConveyorBelt_A09", 2.0, 0.0, {"Belt": ("main", +1)}),
    "inspect": ("ConveyorBelt_A06", 2.0, 0.0, {"Belt": ("main", +1)}),
    "divert": ("ConveyorBelt_A21", 5.0, 180.0, {"Belt": ("main", -1), "Belt_01": ("branch", -1)}),
    "pick": ("ConveyorBelt_A09", 5.0, 180.0, {"Belt": ("pick", -1)}),
}
DIVERT_ANCHOR = (0.717, 1.852)           # A21 가지 끝(Anchorpoint_01)의 원래 좌표 (배율 전)
BRANCH_HEADING = -45.0                   # 분기 가지가 나가는 방향 (월드 yaw). 라인 남쪽으로 빠진다
# 내려가는 벨트 (BRANCH): 굽은 데 없는 곧은 경사판 하나 (직접 만든다). Isaac 경사 컨베이어(A37)는 꺾이는 곳마다 홈이 있어
#   작은 PCB 가 걸린다. 가지 끝(벨트 높이)에서 시작해 RAMP_RUN 만큼 가며 RAMP_LOW_Z 까지 내려간다
RAMP_RUN = 1.6                           # 수평 길이
RAMP_LOW_Z = 0.30                        # 낮은 끝의 벨트 윗면 높이 (폐기 상자 벽보다 높다)
RAMP_WIDTH = 0.44
# 폐기 상자: 경사 벨트 낮은 끝 아래로 일부가 들어가게 놓은 넓은 상자 (보드가 끝에서 떨어지면 그 안에 쌓인다)
SCRAP_BIN_SIZE = (0.45, 0.56, 0.10)      # 폐기 상자 [흐르는 방향, 폭, 높이]
NORMAL_TRAY_FROM_END = 0.10              # 상자 가운데가 경사 끝에서 흐르는 방향으로 이만큼 (상자 앞 0.125 m 는 경사 밑)


def line_x(offset):
    """LINE_START_X 기준 거리 -> 월드 x"""
    return LINE_START_X + offset


LINE_END_X = line_x(7.0)                 # 라인 끝 (정지 조각의 끝 막음, -6.6)
INSPECT_X = line_x(2.45)                 # 검사 박스 가운데 = 촬영 위치 (검사 조각 위, 기둥 사이)
DIVERTER_PIVOT_DX = 3.25                 # 분기 문 회전축 x (LINE_START_X 기준). 벨트 북쪽 가장자리
DIVERTER_LENGTH = 0.66                   # 분기 문 길이 (벨트 폭을 45 deg 로 가로지른다)
DIVERTER_OPEN_YAW = -45.0                # 열림 (정상 -> BRANCH 로 민다)
DIVERTER_CLOSED_YAW = 0.0                # 닫힘 (난간 위에 붙어 있다. 보드는 PICK 으로 곧장 간다)
DIVERTER_SWING_TIME = 0.3                # 열고 닫는 데 걸리는 시간 (초)
DIVERTER_DECIDE_X = line_x(2.80)        # 보드가 여기(검사 조각 끝 앞)에 오기 전에 경로(BRANCH / PICK)가 정해져 있어야 한다
#   경로가 없으면 MAIN 앞쪽(투입 + 검사)을 세우고 기다린다 (팀 규약 ⑧ place = DIVERTER). 분기 조각에 올라가기 전에 서야 문에 안 걸린다
DIVERTER_CLEAR_X = line_x(4.2)           # 보드가 여기를 지나면 분기를 다 지난 것 (문을 다음 보드용으로 바꿔도 된다)
PICK_X = line_x(5.55)                    # 로봇팔 앞 정지점 (정지 조각의 두 기둥 사이 가운데, -8.05)
PICK_STOP_LEAD = 0.006                   # (스토퍼를 안 쓸 때) 보드 가운데가 PICK_X - 이 값을 넘으면 PICK 구간을 세운다 (서면서 몇 mm 더 간다)

# 정지점 스토퍼: 벨트를 가로지르는 낮은 막대. 보드가 여기 닿아 멈추면서 앞변이 막대에 붙어 반듯해진다
#   (2026-11-30 에 보드가 벨트에서 돌아가던 원인은 따로 찾아 고쳤다: run_scene.prim_position 의 설명 참고.
#    스토퍼는 그와 상관없이, 보드가 조금 비스듬히 오더라도 반듯하게 세워 주는 장치로 둔다)
PICK_STOPPER = True                      # False 면 스토퍼 없이 PICK_STOP_LEAD 규칙으로 벨트만 세운다 (v2 까지의 방식)
STOPPER_THICKNESS = 0.006
STOPPER_HEIGHT = 0.002                   # 벨트 위로 나온 높이. 낮아야 한다: 흡착 컵(지름 약 4 cm)이 보드(폭 21 mm)보다 넓어서 높으면 컵이 걸린다
#   막대 중심 x 는 아래 STOPPER_BAR_X (보드 크기가 정해진 뒤에 계산한다)
PICK_SETTLE_ZONE = 0.03                  # 보드 가운데가 PICK_X - 이 값 안에 들어오면 "스토퍼에 닿는 중"으로 본다
PICK_SETTLE_TIME = 0.25                  # 그 뒤 보드가 이 시간(초) 동안 거의 안 움직이면 PICK 구간을 세운다 (반듯해질 때까지 벨트가 밀어 준다)
PICK_SETTLE_TIMEOUT = 2.0                # 그래도 이 시간이 지나면 세운다
END_GUARD_X = LINE_END_X - 0.03          # 라인 끝 안전 막음 (벨트 끝. 평소에는 닿지 않는다)


def line_pose(i):
    """라인 i (0 부터) 의 주요 좌표 dict"""
    y = LINE_Y[i]
    # 분기 가지 끝 (A21 을 180 deg 돌려 x = line_x(5) 에 놓았을 때) -> 곧은 경사 벨트 -> 낮은 끝 -> 폐기 상자
    ax, ay = DIVERT_ANCHOR
    branch_exit = (line_x(5.0) - ax * CONVEYOR_SCALE, y - ay * CONVEYOR_SCALE)
    h = math.radians(BRANCH_HEADING)
    ramp_low = (branch_exit[0] + RAMP_RUN * math.cos(h), branch_exit[1] + RAMP_RUN * math.sin(h))
    bin_xy = (ramp_low[0] + NORMAL_TRAY_FROM_END * math.cos(h), ramp_low[1] + NORMAL_TRAY_FROM_END * math.sin(h))
    robot = (PICK_X, y + CONVEYOR_TO_ROBOT)
    dock = (robot[0] - TRAY_SEAT_IN_BASE[0], robot[1] + ROBOT_TO_TRAY - TRAY_SEAT_IN_BASE[1], 0.0)
    return {
        "y": y,
        "prim": f"/World/Lines/Line{i + 1}",
        "branch_exit": branch_exit,          # 경사 벨트의 높은 끝 (분기 가지 끝)
        "ramp_low": ramp_low,                # 경사 벨트의 낮은 끝
        "scrap_bin": bin_xy,                 # 폐기 상자 (KLT 상자) 가운데
        "robot": robot,
        "amr_dock": dock,                    # AMR 자리 (base_link x, y, yaw)
        "pick_point": (PICK_X, y, BELT_TOP_Z + BOARD_SIZE[2]),
        "inspect_point": (INSPECT_X, y, BELT_TOP_Z),
        "diverter_pivot": (line_x(DIVERTER_PIVOT_DX), y + BELT_HALF_WIDTH + 0.003),
    }


# ------------------------------------------------------------
# 라인 1 (Pico W) 의 prim 경로. 예전 이름을 그대로 두어 run_scene.py / 팀 패치가 그대로 쓰게 한다
# ------------------------------------------------------------
LINE1 = "/World/Lines/Line1"
AMR_PRIM = "/World/iw_hub_ROS"                     # 예제 씬에 들어 있는 iw_hub (ROS 그래프 포함). AMR 은 1 대
AMR_LIFT_PRIM = AMR_PRIM + "/lift"                 # 리프트 판 (강체)
AMR_BASE_LINK_PRIM = AMR_PRIM + "/chassis/base_link"
TRAY_MOUNT_PRIM = AMR_LIFT_PRIM + "/tray_mount"    # 정상 트레이 거치대 (리프트에 붙음)
TRAY_PRIM = "/World/Tray"                          # 정상 트레이. 불량 트레이 3 개는 아래 TRAYS 에
TRAY_LOCK_PRIM = "/World/TrayLock"                 # 트레이 잠금 (FixedJoint). 끄면 분리, 켜면 부착
ROBOT_PRIM = "/World/M0609"                        # 라인 1 로봇. 라인 2, 3 은 ROBOT_PRIMS
ROBOT_PRIMS = ["/World/M0609", "/World/M0609_Line2", "/World/M0609_Line3"]
GRIPPER_PRIM = ROBOT_PRIM + "/suction_gripper"
SURFACE_GRIPPER_PRIM = GRIPPER_PRIM + "/SurfaceGripper"
SUCTION_TCP_PRIM = GRIPPER_PRIM + "/suction_tcp"
GRIPPER_CAMERA_PRIM = GRIPPER_PRIM + "/Camera"
CONVEYOR_PRIM = LINE1 + "/Conveyor"                # 라인 1 컨베이어 조각들 (infeed / inspect / divert / pick / ramp)
BELT_PRIM = CONVEYOR_PRIM + "/pick/Belt"           # 로봇팔 앞 정지 구간 벨트 (예전 이름 호환)
CELL_PRIM = "/World/Cell"                          # 공용 재질, 전체 보기 카메라, 팀 규약 그래프
INSPECT_BOX_PRIM = LINE1 + "/InspectionBox"        # 검사 박스. 원점 = 박스 한가운데 아래의 벨트 윗면 (촬영 위치)
INSPECT_CAMERA_PRIM = INSPECT_BOX_PRIM + "/Camera" # 박스 천장에서 벨트를 내려다보는 카메라

DIVERTER_PRIM = LINE1 + "/Diverter"                # 분기 문 (kinematic 강체. 회전축 = prim 원점)
SCRAP_BIN_PRIM = LINE1 + "/ScrapBin"               # 폐기 상자 (분기 경사 벨트 끝의 상자. v2 까지는 정상 트레이 NormalTray 였다)
PARTS_PRIM = "/World/Parts"                        # 벨트 위 보드들
OVERVIEW_CAMERA_PRIM = CELL_PRIM + "/OverviewCamera"


# 이음판 (transfer plate): 컨베이어 조각 이음매마다 벨트 끝이 둥글게 말려 2 cm 쯤 V 자 홈이 생긴다 -> 작은 PCB 가 빠진다.
#   실제 라인처럼 얇은 판을 이음매에 깔고, 판에도 표면 속도를 줘서 보드를 다음 벨트로 넘긴다 (판 윗면 = 벨트 윗면 - 0.5 mm)
BRIDGE_LENGTH = 0.08                      # 흐르는 방향 길이
BRIDGE_TOP_DROP = 0.0005
BRIDGES = {                               # 이름: (LINE_START_X 기준 x, 벨트 부분)
    "seam_infeed_inspect": (2.0, "main_upstream"),
    "seam_inspect_divert": (3.0, "divert_main"),
    "seam_divert_pick": (5.0, "pick"),
}
BRANCH_ENTRY = (3.5, 4.8)                 # 분기 가지 입구 (LINE_START_X 기준 x 범위). 본 벨트 남쪽 가장자리를 따라 이음판


def line_prims(i):
    """라인 i 의 prim 경로 dict

    zone_belts: 구간 -> [(벨트 prim, 부분, (로컬 흐름 방향 dx, dy), 배율)]
      부분: main_upstream (투입 + 검사) / divert_main (분기 조각 본 벨트) / pick / branch
      표면 속도 = 방향 * 속도 / 배율 (컨베이어 조각은 CONVEYOR_SCALE 배로 줄여서 그만큼 나눈다. 이음판은 1)
    """
    root = f"/World/Lines/Line{i + 1}"
    zone_belts = {zone: [] for zone in ZONES}
    for piece, (_, _, _, belts) in LINE_PIECES.items():
        for belt, (zone, sign) in belts.items():
            part = "divert_main" if (zone == "main" and piece == "divert") else ("main_upstream" if zone == "main" else zone)
            zone_belts[zone].append((f"{root}/Conveyor/{piece}/{belt}", part, (sign, 0.0), CONVEYOR_SCALE))
    zone_belts["branch"].append((f"{root}/Conveyor/ramp/belt", "branch", (1.0, 0.0), 1.0))   # 경사판 로컬 +x = 내려가는 쪽
    for name, (_, part) in BRIDGES.items():
        zone = "main" if part in ("main_upstream", "divert_main") else part
        zone_belts[zone].append((f"{root}/Conveyor/bridges/{name}", part, (1.0, 0.0), 1.0))
    h = math.radians(BRANCH_HEADING)
    zone_belts["branch"].append((f"{root}/Conveyor/bridges/branch_entry", "branch", (math.cos(h), math.sin(h)), 1.0))
    zone_belts["branch"].append((f"{root}/Conveyor/bridges/branch_exit", "branch", (1.0, 0.0), 1.0))
    return {
        "root": root,
        "conveyor": f"{root}/Conveyor",
        "zone_belts": zone_belts,
        "inspect_box": f"{root}/InspectionBox",
        "inspect_camera": f"{root}/InspectionBox/Camera",

        "diverter": f"{root}/Diverter",
        "scrap_bin": f"{root}/ScrapBin",
        "robot": ROBOT_PRIMS[i],
        "dock_mark": f"{root}/AMR_Dock",
    }


# ------------------------------------------------------------
# AMR (iw_hub). 1 대뿐이라 라인 1 자리에 둔다. 라인 2, 3 자리는 바닥 표시만 (AMR_DOCKS)
#   나중 기능 (기억만): 트레이 가득 -> 출하장 TRAY_EXCHANGE_XY 앞으로 Nav2 이동 -> 빈 트레이 들고 복귀
# ------------------------------------------------------------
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
#   순서 = 팀 규약의 트레이 번호 (pcb_interfaces 라벨). 0 번이 맨 앞
#     0 정상 / 2 수리 (누락) / 3 수리 (조립 불량): 팔이 여기에 담는다
#     1 폐기: 평소에는 안 쓴다 (폐기는 분기 -> 폐기 상자). 판정이 늦어 폐기 보드가 팔 앞까지 왔을 때만 여기에 담는다 (예비)
TRAYS = {                                # 이름: (트레이, 거치대, 잠금, 가운데에서 x 방향으로 떨어진 거리)
    "normal": (TRAY_PRIM, TRAY_MOUNT_PRIM, TRAY_LOCK_PRIM, +0.27),
    "break": ("/World/TrayBreak", AMR_LIFT_PRIM + "/tray_mount_break", "/World/TrayBreakLock", +0.09),
    "missing": ("/World/TrayMissing", AMR_LIFT_PRIM + "/tray_mount_missing", "/World/TrayMissingLock", -0.09),
    "assemble_error": ("/World/TrayAssembleError", AMR_LIFT_PRIM + "/tray_mount_assemble_error",
                       "/World/TrayAssembleErrorLock", -0.27),
}
#   종류 이름(normal / break / missing / assemble_error)은 에셋 폴더와 맞춘 것이라 그대로 둔다. 화면에 찍는 이름만 바꾼다
TRAY_NAMES_KO = {"normal": "정상", "missing": "수리 (누락)", "assemble_error": "수리 (조립 불량)", "break": "폐기"}
LABEL_SHORT_KO = {"normal": "정상", "break": "폐기", "missing": "수리-누락", "assemble_error": "수리-조립불량"}   # 팀 문장에 쓰는 짧은 이름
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
TOPIC_CONVEYOR_RUN = "/conveyor/run"               # ④ ConveyorRun        cell_manager -> Isaac: 구간 켜기 / 끄기 (v0.3)
TOPIC_CAMERA_STREAM = "/inspection/camera/image_raw"   # ⑤ sensor_msgs/Image  Isaac -> 웹 / 모니터: 검사 카메라 영상
CAMERA_STREAM_SKIP = 5                             #    60 Hz 중 5 프레임씩 건너뛴다 -> 약 10 Hz

TOPIC_SNAPSHOT = "/inspection/snapshot"            # ⑥ PcbImage           Isaac -> 비전 PC: 검사 박스에서 찍은 사진 한 장 (depth 칸에 깊이도. --no-depth 면 비운다)
TOPIC_AT_WORK = "/conveyor/at_work"                # ⑧ (v0) std_msgs/Int32. v0.3 은 /conveyor/arrived PcbArrived
ACTION_SORT = "/robot/sort"                        # ⑨ action SortPcb     cell_manager <-> Isaac 팔: 집어서 라벨 트레이에
TOPIC_GROUND_TRUTH = "/sim/ground_truth"           # ⑭ PcbResult          Isaac -> cell_manager: 소환한 PCB 의 정답 라벨
TOPIC_VISION_RESULT = "/vision/result"             # ⑦ PcbResult          비전 PC -> (cell_manager). --vision 모드에서는 Isaac 이 직접 받아 분류
IMAGE_FRAME_ID = "inspection_camera"               # 사진 / 영상의 header.frame_id
TEAM_AUTO_EMPTY_TRAY = True                        # 트레이 포켓 10 개가 다 찬 뒤 또 담으라고 하면 그 트레이를 비우고 담는다 (시뮬레이션 편의)
#   Isaac 내장 Python 3.11 용으로 빌드한 pcb_interfaces (bash ~/pcb_ws/isaac/build_interfaces_isaac.sh)
PCB_INTERFACES_PY = Path.home() / "pcb_ws/install_isaac/pcb_interfaces/lib/python3.11/site-packages"

LABEL_TO_TRAY = {                        # 라벨(= 트레이 번호) -> 트레이. 팀 규약 (PcbResult 상수와 같다)
    0: "normal",                         # NORMAL         정상
    1: "break",                          # DAMAGED        폐기 (지금은 기판 파손. 나중에 "심한 누락" 등도 여기로)
    2: "missing",                        # MISSING        수리 가능: 부품 누락
    3: "assemble_error",                 # MISASSEMBLED   수리 가능: 조립 불량
}
TRAY_TO_LABEL = {kind: label for label, kind in LABEL_TO_TRAY.items()}

# 처리 규칙 (v3): 라벨 -> 분기에서 가는 길
#   "pick"   = 직진해서 로봇팔 앞 정지점에 선다 -> 팔이 그 라벨의 AMR 트레이에 담는다 (정상, 수리 가능)
#   "branch" = 분기 문이 열려 내려가는 벨트로 흐른다 -> 폐기 상자에 떨어진다 (폐기)
#   --team 에서는 시스템 모니터가 ⑮ 로 경로를 정한다 (시스템 모니터도 같은 규칙이어야 한다). 여기 값은 데모 / --vision 에서 쓴다
ROUTE_OF_LABEL = {0: "pick", 1: "branch", 2: "pick", 3: "pick"}


def route_of_kind(kind):
    """보드 종류 (normal / break / missing / assemble_error) -> 경로 ("pick" / "branch")"""
    return ROUTE_OF_LABEL[TRAY_TO_LABEL[kind]]

# ------------------------------------------------------------
# M0609 + 흡착 그리퍼 (라인마다 하나, 라인 북쪽)
# ------------------------------------------------------------
ROBOT_TO_TRAY = 0.60                     # 로봇 축에서 (정차한 AMR 의) 트레이 중심까지 수평 거리
CONVEYOR_TO_ROBOT = 0.50                 # 벨트 중심선에서 로봇 축까지 (북쪽)
PEDESTAL_HEIGHT = 0.65                   # 받침대 높이 = 로봇 base_link 높이
PEDESTAL_WIDTH = 0.16                    # 받침대 기둥 한 변
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
HOME_DEG = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]      # 대기 자세: 팔꿈치 90 deg, 흡착 컵이 아래를 본다
BOARD_SIZE = (0.021, 0.051, 0.00097)     # Pico W PCB 판 [x, y, 두께]

LINES = [line_pose(i) for i in range(LINE_COUNT)]
AMR_DOCKS = [line["amr_dock"] for line in LINES]  # AMR 3 자리 (base_link x, y, yaw). 나중 기능용 상수
AMR_DOCK = AMR_DOCKS[0]                  # 라인 1 자리 (팔이 트레이에 닿는 곳)
AMR_START = AMR_DOCK                     # 처음부터 라인 1 자리에 둔다 (build_scene.py 가 예제의 AMR 을 옮긴다)
# AMR 이 서는 자리 (base_link x, y, yaw deg. 지도 좌표 = 씬 좌표). 트레이는 AMR 오른쪽에 있으므로 받는 쪽이 오른쪽에 오게 선다
#   line1    라인 1 자리 (팔이 남쪽)
#   shipping 출하장 트레이 교체대 앞: 서쪽을 보고 선다 (교체대가 북쪽 = 오른쪽)
#   repair   수리 구역: 동쪽을 보고 선다 (수리대가 남쪽 = 오른쪽)
AMR_STOPS = {
    "line1": AMR_DOCK,
    "shipping": (TRAY_EXCHANGE_XY[0] + TRAY_SEAT_IN_BASE[0], TRAY_EXCHANGE_XY[1] - 1.1, 180.0),
    "repair": (3.5, 3.0, 0.0),
}
# 트레이 번호(= 라벨) 가 가는 곳. 1 번(폐기 예비)은 아직 정하지 않았다
TRAY_DESTINATION = {0: "shipping", 2: "repair", 3: "repair"}
ROBOT_XY = LINES[0]["robot"]
PICK_POINT = LINES[0]["pick_point"]      # 보드가 멈추는 자리의 윗면 가운데 (흡착할 자리)
INSPECT_POINT = LINES[0]["inspect_point"]

# 예전 이름 (BoardFeeder, 팀 패치가 쓴다): 라인 1 벨트 = x LINE_START_X ~ LINE_END_X, y LINE_Y[0]
CONVEYOR_ORIGIN = (LINE_END_X, LINE_Y[0], 0.0)
BELT_LENGTH = LINE_END_X - LINE_START_X
STOPPER_X = PICK_X                       # 정지점 x = 스토퍼에 닿아 선 보드의 가운데 (예전 이름. 막대 자체는 STOPPER_BAR_X)
STOPPER_BAR_X = PICK_X + BOARD_SIZE[0] / 2 + STOPPER_THICKNESS / 2   # 스토퍼 막대 중심 x (보드가 닿아 섰을 때 보드 가운데 = PICK_X)

# ------------------------------------------------------------
# 검사 박스 (벨트를 덮는 상자 + 천장 카메라 + 바 조명 2개). 검사 조각(A06) 의 기둥 사이에 얹는다
#   보드가 박스 한가운데(INSPECT_POINT)에 오면 MAIN 구간을 세우고 카메라로 찍는다 -> 검출 -> MAIN 다시 출발
# ------------------------------------------------------------
INSPECT_BOX_SIZE = (0.28, 0.50, 0.30)    # [벨트 방향 길이, 바깥 폭, 벨트 윗면에서 천장 안쪽까지 높이]
INSPECT_BOX_WALL = 0.01                  # 판 두께
INSPECT_BOX_SLOT = 0.04                  # 입구 / 출구 높이 (벨트 윗면에서. 보드가 지나가는 틈)
INSPECT_CAMERA_HEIGHT = 0.26             # 벨트 윗면에서 카메라까지 (카메라는 똑바로 아래를 본다)
INSPECT_CAMERA_RESOLUTION = (640, 480)   # [가로, 세로] 픽셀
INSPECT_CAMERA_FOCAL = 66.0              # 초점 거리 (mm). 가로 센서 폭은 20.955 mm
#   66 mm: 보드(21 x 51 mm, USB 포함 52.4)가 사진 세로(480 px)의 약 85 % 를 채운다. 2026-11-30 까지는 24 mm (보드가 사진의 30 %)
#   더 키우면 보드가 멈추는 자리의 오차(몇 mm)에 사진 밖으로 나간다. 사진 세로 여유는 위아래 약 5 mm 씩
INSPECT_CAMERA_APERTURE = 20.955
#   카메라에 찍히는 벨트 범위 (가로 = 벨트 방향 x). 사진 오른쪽 = +x (보드가 가는 쪽), 사진 위 = +y (로봇 쪽)
INSPECT_VIEW_WIDTH = INSPECT_CAMERA_HEIGHT * INSPECT_CAMERA_APERTURE / INSPECT_CAMERA_FOCAL      # 0.0826 m (세로 0.0619 m)
INSPECT_M_PER_PIXEL = INSPECT_VIEW_WIDTH / INSPECT_CAMERA_RESOLUTION[0]                          # 0.129 mm

INSPECT_DEPTH_PREVIEW_MM = 4.0           # 깊이 미리보기 사진(_depth.png)의 밝기 범위: 벨트 윗면 0 mm = 검정, 이 높이 이상 = 흰색
INSPECT_LIGHT_INTENSITY = 8000.0         # 바 조명 밝기
INSPECT_SETTLE = 0.5                     # 벨트를 세운 뒤 찍기까지 기다리는 시간 (초)

# 투입 장비 (앞 공정 기계 모양의 상자). 라인 시작 쪽 벨트를 덮고, 보드는 앞면 틈으로 나온다
INFEED_BOX = (-14.0, line_x(0.95), 1.0, 1.55)    # [x 시작 (벽), x 끝 (앞면), 폭, 높이]

# ------------------------------------------------------------
# 컨베이어 위에 미리 올려 둘 Pico W 보드 (라인 1, 0 이면 안 만든다)
#   검사 박스 입구 바로 앞(상류)부터 벨트 시작 쪽으로 늘어놓는다
# ------------------------------------------------------------
PART_COUNT = 3
PART_FIRST_BEFORE_BOX = 0.08             # 첫 보드가 박스 입구에서 떨어진 거리
PART_SPACING = 0.17                      # 보드 사이 간격 (카메라에 한 장씩만 찍히려면 0.13 이상)

# ------------------------------------------------------------
# 보드 계속 공급 (run_scene.py --feed). 투입 장비 앞면 바로 앞에 새 보드를 하나씩 놓는다
# ------------------------------------------------------------
FEED_SPAWN_X = INFEED_BOX[1] + 0.08      # 새 보드를 놓는 자리 x (투입 장비 앞면에서 0.08 m)
#   팀 규약 / 비전 시험(한 장씩)에서 PCB 를 놓는 자리: 검사 박스 입구 바로 앞 (촬영 위치에서 0.2 m 앞)
TEAM_SPAWN_X = INSPECT_POINT[0] - 0.20
FEED_MAX_ON_BELT = 3
FEED_NORMAL_RATIO = 0.5                  # --pcb mixed 에서 정상 보드가 나올 확률. 나머지는 불량 에셋(파손 / 누락 / 조립 불량 전부) 중 하나 (고르게)

# ------------------------------------------------------------
# 정상 / 불량 PCB (YOLO 촬영용). STEP 은 assets/PicoW_asset 에, 변환한 USD 는 assets/pcb/<종류>/ 에 둔다
#   변환: isaac_python build_pcb_assets.py      실행: run_normal.py / run_break.py / run_missing.py / run_assemble_error.py
# ------------------------------------------------------------
PCB_STEP_DIR = CELL_DIR / "assets" / "PicoW_asset"
PCB_USD_DIR = CELL_DIR / "assets" / "pcb"
PCB_KINDS = {                            # 종류 이름: PicoW_asset 안의 STEP 파일 또는 폴더
    "normal": "PicoW_normal.step",                 # 정상 1 개
    "break": "PicoW_Break",                        # 파손 (Break1 ~ 5, BreakMinor1 ~ 5. --variants 번호는 이 순서로 1 ~ 10)
    "missing": "PicoW_missing",                    # 부품 누락 (missing1 ~ 6)
    "assemble_error": "PicoW_AssebleError",        # 조립 불량 (AssembleError1 ~ 3, AssembleErrorMinor1 ~ 7 -> 번호 1 ~ 10, incline/ 의 기울어진 보드 8 개 -> 11 ~ 18). 폴더 이름의 철자가 원래 이렇다
}
#   STEP 파일은 모두 mm 단위, 같은 좌표계다: PCB 판이 x 0 ~ 21, y 0 ~ 51, z -0.96 ~ 0 (윗면이 z = 0)
#   -> 어느 보드든 "PCB 판 한가운데"가 이 점이다. 불량 보드도 이 점을 원점으로 맞춘다 (부품이 빠져도 원점이 안 흔들린다)
PCB_STEP_ORIGIN_MM = (10.5, 25.5, -0.48)


def pcb_step_files(kind):
    """종류(kind)에 속한 STEP 파일 목록 (번호 순). 폴더 바로 아래 파일이 먼저, 그다음 하위 폴더(예: incline)의 파일"""
    source = PCB_STEP_DIR / PCB_KINDS[kind]
    if source.is_file():
        return [source]
    return sorted(source.glob("*.step")) + sorted(f for f in source.rglob("*.step") if f.parent != source)


def pcb_usd_file(kind, step_file):
    """STEP 파일을 변환해 둔 씬용 USD 경로 (예: assets/pcb/break/PicoW_Break1.usd)"""
    return PCB_USD_DIR / kind / (Path(step_file).stem + ".usd")


def kind_of_label(name):
    """보드 이름표 (예: "PicoW_Break1") -> 종류 (normal / break / missing / assemble_error). 모르면 None"""
    if not name:
        return None
    low = name.lower()
    for kind, key in [("assemble_error", "assemble"), ("assemble_error", "incline"), ("break", "break"),
                      ("missing", "missing"), ("normal", "normal")]:
        if key in low:
            return kind
    return None


def tray_seat_world(amr_pose, tray="normal"):
    """AMR (x, y, yaw deg) 가 주어졌을 때 트레이(TRAYS 의 이름) 바닥 가운데의 월드 좌표 (x, y, z) 와 yaw"""
    x, y, yaw = amr_pose
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    sx, sy = TRAY_SEAT_IN_BASE[0] + TRAYS[tray][3], TRAY_SEAT_IN_BASE[1]
    return (x + c * sx - s * sy, y + s * sx + c * sy, TRAY_SEAT_Z), yaw
