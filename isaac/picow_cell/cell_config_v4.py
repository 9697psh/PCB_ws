"""[PCB 공장 v4] 배치 값: 직사각형 공장 + 미니 SMT 셀 (v5 배치) + AMR 하역 구역 3 개

기존 cell_config.py (컨베이어 라인 셀) 를 그대로 가져와(공장 건물, AMR, 로봇 공통 값) 바뀌는 것만 덮어쓴다.
build_factory_env_v4.py / build_scene_v4.py / run_scene_v4.py / nav/* 가 이 파일을 쓴다.

2026-12-01: 라인 1 (컨베이어 + 분기 + 팔 1 대) 을 미니 SMT 셀로 바꿨다.
    프로젝트: PicoW 기판 불량 검사 및 tripler 조립과 이력 관리 시스템
    흐름: 패널(Pico W 6 장) -> AOI -> 셔틀 -> 탭 절단 -> 로봇 A 분류 -> 로봇 B 가 Tripler 에 3 장 조립 -> AMR 반출
    셀 안의 배치는 cad/smt_layout.py (v5, 셀 좌표 mm) 가 정한다. 여기서는 그 셀을 공장 어디에 놓는지와 씬의 prim 이름만 정한다
    기준 문서: docs/smt_reference/ (scenario_prompt_v3.txt, smt_cell_layout_v5_notes.md)
    예전 v4 (라인 1 개) 는 backup/v4_line_20261201/ 에 있다

위에서 본 배치 (북쪽이 +y, 동쪽이 +x. 건물 x -14 ~ 6, y -3.5 ~ 11.5):

    x -14        -10       -9      -8      -7                   -1.5            x 1 ~ 5.3     x 6
     |                                                            |          [불량      (폐기)]   | y 7.6 ~ 10.8
     |   [매거진]=AOI=[셔틀]                                      |
     |              [셔틀]=절단=[픽업]                             |  남북 통로
     |        (스크랩) 로봇A [중앙 테이블] 로봇B [검사 박스]        |          [수리 가능 (수리)]   | y 3.3 ~ 6.6
     |                 [   AMR 자리   ] ---- 동서 통로 (y 5.25) ---+
     |                                                            |          [조립 완료 (출하)]   | y -2.9 ~ 0.7
"""

import sys

from cell_config import *  # noqa: F401,F403  (기존 값 전부)
from cell_config import CELL_DIR, line_pose, TRAY_SEAT_IN_BASE

# ------------------------------------------------------------
# 파일 경로 (v4 전용, 기존 씬과 따로)
# ------------------------------------------------------------
SCENE_USD = CELL_DIR / "scenes" / "pcb_factory_v4.usd"
ENVIRONMENT_USD = CELL_DIR / "scenes" / "pcb_factory_v4_env.usd"
NAV_MAP_YAML = CELL_DIR / "nav" / "pcb_factory_v4_map.yaml"

# ------------------------------------------------------------
# 건물: 직사각형 3 칸 x 2 칸 (한 칸 5 m) = 15 x 10 m. x -11.5 ~ 3.5, y 0.25 ~ 10.25
#   2026-12-01 에 20 x 15 m (4 x 3 칸) 에서 줄였다: 셀이 약 3.2 x 1.8 m 라 공장이 너무 넓었다.
#   셀과 AMR 정차 자리는 그대로 두고 벽과 구역만 당겼다. 남북 방향은 AMR 통로(y 5.25)가 한가운데다
#   값의 뜻은 cell_config.FACTORY_CELLS 와 같다. 벽 무늬 (straight): a01 전기함, a05 민무늬, a09 셔터 문 + 출입문, a10 양문, a12 창문
# ------------------------------------------------------------
FACTORY_X0, FACTORY_Y0 = -11.5, 0.25
FACTORY_CELLS = {
    (0, 0): ("corner", "SW", None), (0, 1): ("corner", "NW", None),
    (1, 0): ("straight", "S", "a10"), (1, 1): ("straight", "N", "a12"),
    (2, 0): ("corner", "SE", None), (2, 1): ("corner", "NE", None),
}

# ------------------------------------------------------------
# 미니 SMT 셀 (v5). 셀 안의 좌표는 cad/smt_layout.py 한 곳에서 정한다 (셀 좌표 mm, 원점 = 매거진 출구 면 한가운데의 바닥)
# ------------------------------------------------------------
sys.path.insert(0, str(CELL_DIR / "cad"))
import smt_dims as smt_d  # noqa: E402
import smt_layout as smt  # noqa: E402

SMT_ORIGIN = smt.CELL_ORIGIN_WORLD        # 셀 원점의 월드 좌표 (m). 셀 x = 월드 +x (동쪽), 셀 y = 월드 +y
SMT_ASSET_DIR = CELL_DIR / "assets" / "smt"                    # build_smt_assets.py 가 만든 씬용 USD
SMT_FRAMES_JSON = CELL_DIR / "assets" / "SMT_asset" / "smt_frames.json"   # 포켓 / 슬롯 / 탭 순서 / 피듀셜 (mm)


def smt_world(x_mm, y_mm, z_mm=0.0):
    """셀 좌표 (mm) -> 월드 좌표 (m)"""
    return (SMT_ORIGIN[0] + x_mm * 0.001, SMT_ORIGIN[1] + y_mm * 0.001, SMT_ORIGIN[2] + z_mm * 0.001)


# 씬의 prim 이름
SMT_PRIM = "/World/SMT"                   # 셀의 고정 설비 (레일, 박스, 테이블 ...). 이 prim 의 원점 = 셀 원점. 자식 이름 = smt.PLACEMENTS 의 이름
SMT_PANELS_PRIM = "/World/SMT_Panels"     # 실행 중에 생기는 패널과 떼어 낸 유닛
SMT_AMR_PRIM = "/World/AMRTray"           # AMR 위 트레이 블록 (Block), 거치판 (Block/Mount_r?c?), 트레이 (Tray_r?c?), 잠금 (BlockLock, Lock_r?c?)
ROBOT_A_PRIM = "/World/M0609"             # 로봇 A (흡착). 기존 셀과 같은 경로라 팔 제어 코드를 그대로 쓴다
ROBOT_B_PRIM = "/World/M0609_B"           # 로봇 B (RG2 + 전용 핑거팁). 그리퍼 에셋을 붙이기 전에는 흡착 에셋이 자리 표시로 서 있다
ROBOT_PRIMS = [ROBOT_A_PRIM, ROBOT_B_PRIM]
ROBOT_XY = {"A": smt_world(*smt.ROBOT_A)[:2], "B": smt_world(*smt.ROBOT_B)[:2]}
PEDESTAL_HEIGHT = smt.PEDESTAL_H * 0.001   # 0.65 (기존 셀과 같다)
# 로봇 B: M0609 + RG2 + Pico 전용 핑거팁 (build_rg2_robot.py 가 만든다). 치수는 cad/gripper_cfg.py
import gripper_cfg as grip  # noqa: E402
ROBOT_B_USD = CELL_DIR / "assets" / "m0609_rg2" / "m0609_rg2.usd"
ROBOT_B_URDF = CELL_DIR / "assets" / "m0609_rg2" / "m0609_rg2.urdf"
ROBOT_B_DESCRIPTION = CELL_DIR / "assets" / "m0609_rg2" / "m0609_rg2_description.yaml"
GRIP_TOOL_LENGTH = round(grip.tool_length(grip.GRIP_WIDTH_PICO / 2.0) * 0.001, 5)   # 플랜지 -> 죠 끝 0.24752 m (파지 폭 21 mm 자세)
# 대기 자세. 로봇 A 는 기존 셀과 같다 (동쪽 = 가운데 테이블 쪽을 본다. 일을 시작하면 픽업 스테이션 위에서 쉰다)
#   로봇 B 는 동쪽(조립 후 재검사 박스가 있던 빈 자리)을 보고 선다: 일이 없을 때 가운데 테이블 밖에 있어 로봇 A 와 떨어진다.
#   일할 때는 몸통을 시계 방향으로 돌려 (0 -> -180 deg, 어깨 하우징이 동 -> 남쪽을 지난다) 서쪽의 테이블로 간다.
#   반대 방향으로 돌면 하우징이 가운데 테이블(서쪽 0.2 m) 모서리에 걸린다 -> smt_robot.GripperArm 의 j1_center 가 -145 deg 다
#   도구가 길어서(죠 끝이 손목 아래 0.37 m) 팔뚝을 30 deg 들어 죠 끝을 z 1.01 에 둔다
HOME_DEG_OF = {ROBOT_A_PRIM: HOME_DEG, ROBOT_B_PRIM: [0.0, 0.0, 60.0, 0.0, 120.0, 0.0]}
AOI_CAMERA_PRIM = SMT_PRIM + "/aoi_hood/Camera"                # AOI 카메라 (패스 라인 위 0.26 m 에서 수직으로 본다)
AOI_CAMERA_HEIGHT = smt_d.CAM_HEIGHT * 0.001                   # 0.26
AOI_CAMERA_FOCAL = 30.3                   # mm. 가로 센서 폭 20.955 mm, 패널 윗면까지 0.259 m -> 1 픽셀 0.14 mm, 179 x 134 mm 가 보인다 (패널 91 x 126 mm 가 다 들어온다)
#   팀 약속(SMT 인터페이스 v1)의 1280 x 960 에 맞췄다. 약속의 0.129 mm/px 로는 패널 세로 126 mm (977 px) 가 안 들어와서 0.14 로 잡았다. 그 전에는 24.0 (640 x 480, 0.355 mm/px)
SMT_HOOD_LIGHT_INTENSITY = 20000.0        # 검사 박스 안 바 조명. 예전 셀은 8000. AOI 박스 바닥을 검은 판으로 막으면 바닥 반사광이 없어져 35 % 어두워진다 -> 13000 으로 올렸다. 사용자 요청으로 더 밝게 20000 (2026-12-01)
AOI_CAMERA_RESOLUTION = (1280, 960)

# 강체 질량 (kg). 얇고 가벼운 물체는 너무 가벼우면 튄다
SMT_MASS = {"panel": 0.08, "unit": 0.01, "tripler": 0.03, "tray": 0.15, "product_tray": 0.12, "amr_block": 3.0}

# ------------------------------------------------------------
# AMR (iw_hub 1 대). 정차 자리 = 트레이 블록이 두 로봇의 한가운데에 오는 자리
#   블록 가운데 = iw_hub 리프트 가운데 (base_link 에서 뒤로 0.257 m). 예전 라인 1 의 AMR 자리와 같은 좌표다 -> 통로, 하역 구역, 도킹 설정을 그대로 쓴다
# ------------------------------------------------------------
_block = smt_world(*smt.AMR_BLOCK)
AMR_DOCK = (round(_block[0] - AMR_LIFT_CENTER_X, 4), round(smt_world(*smt.AMR[:2])[1], 4), 0.0)   # base_link (x, y, yaw deg) = (-7.793, 5.25, 0)
AMR_DOCKS = [AMR_DOCK]
AMR_START = AMR_DOCK                      # 처음부터 정차 자리에 둔다 (패널이 들어오기 전에 도킹해 있어야 한다)
AMR_BLOCK_IN_LIFT = (0.0, round(_block[1] - AMR_DOCK[1], 4), 0.0)   # 리프트 가운데 -> 블록 가운데 (y 로 -5 mm)
LINE_COUNT = 0                            # 컨베이어 라인은 없다 (기존 build_scene.py / run_scene.py 는 이 배치에서 쓰지 않는다)
LINES = []

# ------------------------------------------------------------
# AMR 하역 구역 3 개 (동쪽 끝). AMR 은 동쪽을 보고 서서 오른쪽(남쪽)의 하역대에 트레이를 내린다
#   (라인 자리에서 팔과 마주 서는 것과 같은 배치: 트레이가 base_link 오른쪽 0.15 m 에 있다)
#   이름: (한국어 이름, 구역 [x0, y0, x1, y1], 바닥 선 색 RGB, 무엇을 내리나)
# ------------------------------------------------------------
UNLOAD_ZONES = {
    "scrap": ("불량", (-1.5, 6.85, 2.8, 9.65), (0.85, 0.12, 0.1), "폐기 트레이 (1)"),
    "repair": ("수리 가능", (-1.5, 3.85, 2.8, 6.65), (0.12, 0.35, 0.8), "수리 트레이 (2 누락, 3 조립 불량)"),
    "shipping": ("조립 완료", (-1.5, 0.85, 2.8, 3.65), (0.15, 0.65, 0.25), "정상 트레이 (0)"),
}
UNLOAD_STOP_X = 1.0                       # AMR 정차 자리 x (base_link). 동쪽 벽면(3.4)까지 차체 앞에서 약 2 m
# 구역 안에 하역대(탁자 + 빈 트레이), 팔레트, 수리 작업대를 놓을지.
#   2026-12-01 사용자 결정으로 뺐다: 트레이 교체는 안 하고 내려놓기만 하므로 빈 트레이가 필요 없고, 팔레트는 정차 자리 0.6 m 앞을 막아
#   AMR 이 조금만 지나쳐도 '앞에 충돌' 로 섰다. 구역에는 바닥 선, 표지판, AMR 정차 구역(흰 선)만 남는다
#   트레이를 어디에 어떻게 내려놓을지는 아직 정하지 않았다 (unload_table 은 그때 쓸 자리 값으로 남겨 둔다)
UNLOAD_PROPS = False
UNLOAD_STOP_FROM_Y0 = 1.4                 # 구역 남쪽 끝에서 AMR 정차 자리까지 (구역 폭 2.8 m 의 한가운데: 제자리 회전 반경 1.16 m 가 들어간다)
UNLOAD_TABLE_SOUTH = 1.4                  # AMR 정차 자리에서 하역대 가운데까지 (남쪽)


def unload_stop(zone):
    """구역의 AMR 정차 자리 (base_link x, y, yaw 0 = 동쪽을 본다)"""
    _, (x0, y0, x1, y1), _, _ = UNLOAD_ZONES[zone]
    return (UNLOAD_STOP_X, y0 + UNLOAD_STOP_FROM_Y0, 0.0)


def unload_table(zone):
    """구역의 하역대 가운데 (x, y). 트레이 줄의 가운데가 오게 base_link 에서 리프트 가운데만큼 뒤"""
    x, y, _ = unload_stop(zone)
    return (x + TRAY_SEAT_IN_BASE[0], y - UNLOAD_TABLE_SOUTH)


AMR_STOPS = {"line1": AMR_DOCK, **{zone: unload_stop(zone) for zone in UNLOAD_ZONES}}
TRAY_DESTINATION = {0: "shipping", 1: "scrap", 2: "repair", 3: "repair"}   # 트레이 번호(= 라벨) -> 구역 (나중 기능)

# AMR 통로 (바닥 노란 선): 라인 1 자리 -> 동쪽 -> 남북 통로 (x AMR_SPINE_X) -> 구역마다 동쪽으로
AMR_SPINE_X = -4.0                        # 남북 통로. 대기 자리(-5.293)의 회전 반경 바로 동쪽. 여기서 구역 정차 자리까지 직선 5 m
AMR_AISLE = [(-6.0, AMR_DOCK[1]), (AMR_SPINE_X, AMR_DOCK[1])]      # 대기 자리(도킹 전에 방향을 맞추는 곳) 앞에서 남북 통로까지
AMR_AISLE_SPINE = [(AMR_SPINE_X, unload_stop("shipping")[1]), (AMR_SPINE_X, unload_stop("scrap")[1])]

# 기존 env 빌더 이름 호환 (v4 빌더는 UNLOAD_ZONES 를 쓴다)
SHIPPING_AREA = UNLOAD_ZONES["shipping"][1]
REPAIR_AREA = UNLOAD_ZONES["repair"][1]
TRAY_EXCHANGE_XY = unload_table("shipping")
REPAIR_TABLE_XY = unload_table("repair")
QC_TABLE_XY = (-9.0, 0.9)                # 검사 장비 보정대 (남쪽 벽 앞, 셀의 남서쪽. AMR 통로에서 떨어진 곳)
