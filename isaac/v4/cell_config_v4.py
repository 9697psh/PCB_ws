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

import math
import sys

import numpy as np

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
HOME_DEG_OF = {ROBOT_A_PRIM: HOME_DEG, ROBOT_B_PRIM: [180.0, 0.0, 60.0, 0.0, 120.0, 0.0]}
#   v4 (2026-12-03 저녁): 로봇 B 가 (2930, -285) 로 옮겨 동쪽을 보면 팔이 AMR 2 트레이 블록 위를 덮는다 (시험: 블록을 내리자 블록이 팔에 걸려
#   AMR 2 차체가 8 cm 들리고 10 deg 돌았다). 대기 자세를 돌렸다 (j1 0 -> -90). 3 차 (로봇 B (2900, 130)): j1 -90 (북쪽) 에서도 AMR 2 가 12 mm / 1.1 deg 밀려
#   다시 시험해 보니 이 로봇의 j1 은 0 = 북, 90 = 서, 180 = 남, 270 = 동이었다 (-90 은 동쪽 AMR 2 를 밀고, +90 은 서쪽 트레이 레인을 눌러 팔이 무너졌다).
#   대기 자세 j1 = 180 (남쪽, 빈 바닥). 관절 1 을 0 ~ 360 deg 로 놓고 버티는지 본 시험: 0, 180, 225, 270, 315 버팀 / 45 ~ 135 걸림 (2026-12-03 밤)
ROBOT_B_J1_CENTER_DEG = 180.0             # 3 차: 로봇 B 몸통이 도는 범위 0 ~ 360 deg (대기 남쪽 +90, 레인 끝 서남서 약 198, AMR 2 동쪽).
#   예전 -145 (-325 ~ 35) 로는 대기 자세에서 레인으로 갈 때 동쪽 (AMR 2) 으로 돌다 걸렸다 (2026-12-03 밤 시험)
AOI_CAMERA_PRIM = SMT_PRIM + "/aoi_hood/Camera"                # AOI 카메라 (패스 라인 위 0.26 m 에서 수직으로 본다)
AOI_CAMERA_HEIGHT = smt_d.CAM_HEIGHT * 0.001                   # 0.26
AOI_CAMERA_FOCAL = 30.3                   # mm. 가로 센서 폭 20.955 mm, 패널 윗면까지 0.259 m -> 1 픽셀 0.14 mm, 179 x 134 mm 가 보인다 (패널 91 x 126 mm 가 다 들어온다)
#   팀 약속(SMT 인터페이스 v1)의 1280 x 960 에 맞췄다. 약속의 0.129 mm/px 로는 패널 세로 126 mm (977 px) 가 안 들어와서 0.14 로 잡았다. 그 전에는 24.0 (640 x 480, 0.355 mm/px)
SMT_HOOD_LIGHT_INTENSITY = 20000.0        # 검사 박스 안 바 조명. 예전 셀은 8000. AOI 박스 바닥을 검은 판으로 막으면 바닥 반사광이 없어져 35 % 어두워진다 -> 13000 으로 올렸다. 사용자 요청으로 더 밝게 20000 (2026-12-01)
AOI_CAMERA_RESOLUTION = (1280, 960)

# 강체 질량 (kg). 얇고 가벼운 물체는 너무 가벼우면 튄다
SMT_MASS = {"panel": 0.08, "unit": 0.01, "tripler": 0.03, "tray": 0.15, "product_tray": 0.12, "amr_block": 3.0}

# ------------------------------------------------------------
# AMR (iw_hub 2 대, v4 셀 2026-12-03). 자리는 cad/smt_layout.AMRS (리프트 가운데, 앞 방향, 블록 옆 자리)
#   base_link = 리프트 가운데에서 앞으로 0.257 m (AMR_LIFT_CENTER_X = -0.257 은 base_link 에서 본 리프트 가운데)
#   amr1: 예제 씬의 iw_hub (ROS 그래프 그대로, 토픽 이름공간 없음). 수리 가능 보드 트레이 4 장 -> 수리 가능 구역
#   amr2: 그 복사본 (내부 참조, ROS 노드 이름공간 amr2 -> /amr2/cmd_vel, /amr2/chassis/odom ...). 완제품 트레이 4 장 -> 조립 완료 구역
# ------------------------------------------------------------
def _amr_dock(name):
    a = smt.AMRS[name]
    lx, ly, _ = smt_world(*a["center"])
    c, s_ = np.cos(np.radians(a["yaw"])), np.sin(np.radians(a["yaw"]))
    return (round(lx - AMR_LIFT_CENTER_X * c, 4), round(ly - AMR_LIFT_CENTER_X * s_, 4), float(a["yaw"]))


AMR_UNITS = {
    "amr1": dict(prim=AMR_PRIM, ns="", topic="amr", tray_root="/World/AMRTray", zone_key="amr1_block", label="AMR 1 (수리)"),
    "amr2": dict(prim="/World/iw_hub_ROS_2", ns="amr2", topic="amr2", tray_root="/World/AMRTray2", zone_key="amr_block", label="AMR 2 (완제품)"),
}
for _n, _u in AMR_UNITS.items():
    _a = smt.AMRS[_n]
    _u.update(dock=_amr_dock(_n), lift=_u["prim"] + "/lift", base_link=_u["prim"] + "/chassis/base_link",
              platform=_u["tray_root"] + "/Platform", lift_joint=_u["tray_root"] + "/LiftJoint", block=_u["tray_root"] + "/Block",
              scissor=_u["prim"] + "/lift/ScissorLift", arms=_u["tray_root"] + "/ScissorArms",
              lift_down=round((_a["block_z"] - smt_d.AMR_BODY[2]) * 0.001, 4),          # 작업 높이 - 가장 낮은 자리 (m): amr1 0.13, amr2 0.50
              zone=_a["zone"], kind=_a["kind"], yaw=_a["yaw"],
              slots=[s for s, r, *_ in smt.amr_slots() if smt.AMR_NAMES[r] == _n])
AMR_NAMES = tuple(AMR_UNITS)
AMR_DOCK = AMR_UNITS["amr1"]["dock"]      # 예전 이름 (amr1). base_link (x, y, yaw deg)
AMR_DOCKS = [AMR_UNITS[n]["dock"] for n in AMR_NAMES]
AMR_START = AMR_DOCK                      # 처음부터 정차 자리에 둔다
LINE_COUNT = 0                            # 컨베이어 라인은 없다 (기존 build_scene.py / run_scene.py 는 이 배치에서 쓰지 않는다)
LINES = []


def amr_of_slot(slot):
    return smt.amr_of(slot)


def tray_root_of(slot):
    return AMR_UNITS[smt.amr_of(slot)]["tray_root"]


# ------------------------------------------------------------
# AMR 하역 구역 3 개 (동쪽 끝). AMR 은 동쪽을 보고 서서 오른쪽(남쪽)의 하역대에 트레이를 내린다
#   (라인 자리에서 팔과 마주 서는 것과 같은 배치: 트레이가 base_link 오른쪽 0.15 m 에 있다)
#   이름: (한국어 이름, 구역 [x0, y0, x1, y1], 바닥 선 색 RGB, 무엇을 내리나)
# ------------------------------------------------------------
# 5 차 (2026-12-04, 사용자 "AMR 경로는 꺾이지 말고 일자로, 정상이 왼쪽 수리 가능이 오른쪽"): 구역마다 정차 자리 + 방향 (AMR 이 보는 쪽)
#   수리 가능 = AMR 1 도킹 줄 (y 5.70) 그대로 동쪽 끝 (동쪽을 보고 선다)  -> AMR 1 은 동쪽으로 곧게 갔다가 후진으로 곧게 돌아온다
#   조립 완료 (정상) = AMR 2 남북 길 (x -6.27) 그대로 남쪽 (남쪽을 보고 선다) -> AMR 2 는 남쪽으로 곧게 갔다가 후진으로 돌아온다
#   하역대는 언제나 AMR 오른쪽 (진행 방향 기준). 구역 좌표 (u = 앞, v = 왼쪽) 로 정하고 월드로 돌린다 (zone_to_world)
ZONE_LOCAL_RECT = (-1.8, 1.8, -1.4, 1.4)  # 구역 바닥선 (u0, u1, v0, v1) m, 정차 자리 기준
ZONE_INFO = {
    "repair": ("수리 가능", (0.12, 0.35, 0.8), "수리 트레이 (2 누락, 3 조립 불량)"),
    "shipping": ("조립 완료", (0.15, 0.65, 0.25), "정상 트레이 (0)"),
}
SHIPPING_STOP_Y = 2.6                     # 조립 완료 구역 정차 자리 y (AMR 2 길 위, 남쪽. 구역은 y 0.8 ~ 4.4: AMR 1 길 (5.70) 과 1.3 m 떨어짐)
# 6 차 (2026-12-04 밤): 하역장 맞바꿈 / Nav2 주행을 해 보았다가 사용자 요청 ("다시 수정 전 오도메트리로", "하역장도 교체") 으로 5 차 자리로 되돌렸다
ZONE_STOP = {
    "repair": (-1.5, AMR_UNITS["amr1"]["dock"][1], 0.0),
    "shipping": (AMR_UNITS["amr2"]["dock"][0], SHIPPING_STOP_Y, -90.0),
}


def zone_to_world(zone, u, v):
    x, y, yaw = ZONE_STOP[zone]
    c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return (x + c * u - s_ * v, y + s_ * u + c * v)


def _zone_rect(zone):
    u0, u1, v0, v1 = ZONE_LOCAL_RECT
    pts = [zone_to_world(zone, u, v) for u in (u0, u1) for v in (v0, v1)]
    return (round(min(p[0] for p in pts), 4), round(min(p[1] for p in pts), 4), round(max(p[0] for p in pts), 4), round(max(p[1] for p in pts), 4))


UNLOAD_ZONES = {z: (ZONE_INFO[z][0], _zone_rect(z), ZONE_INFO[z][1], ZONE_INFO[z][2]) for z in ZONE_STOP}   # (이름, 월드 사각형, 색, 무엇)
#   v4 (2026-12-03 밤, 사용자 요청 "도착지점 간격 좁혀줘" -> 셀 쪽으로 당기고 두 구역 사이도 좁힘):
#     정차 자리 x 1.0 -> -1.5 (셀 쪽으로 2.5 m), 조립 완료 정차 y 2.25 -> 3.2 (수리 가능 5.25 와 간격 3.0 -> 2.05 m)
#     2.05 m: 조립 완료 갠트리 북쪽 다리 (y 3.746) 와 수리 가능 갠트리 남쪽 다리 (y 3.93) 가 0.1 m 떨어지는 간격. 더 좁히면 다리끼리 겹친다
#     x -1.5: 갠트리 서쪽 다리 (x -2.51) 가 남북 통로 (x -4.0) 에서 제자리 회전하는 AMR 1 (반지름 약 1.0 m) 에서 0.5 m
UNLOAD_STOP_X = -1.5                      # AMR 정차 자리 x (base_link)
# 구역 안 꾸밈(팔레트, 수리 작업대, 예전 하역대 탁자)을 놓을지. 2026-12-01 사용자 결정으로 뺐다 (팔레트가 정차 자리 0.6 m 앞을 막았다)
UNLOAD_PROPS = False
UNLOAD_STOP_FROM_Y0 = 1.4                 # 구역 남쪽 끝에서 AMR 정차 자리까지 (수리 가능 5.25, 조립 완료 3.2)
# 구역 하역 (v3, 2026-12-02 사용자 승인. 도면 docs/smt_v3_zone_swap_plan.png): 하역대 + 문형 갠트리가 그 구역 종류의 트레이를 블록에서 들어
#   하역대에 놓고, 하역대의 빈 트레이를 같은 자리에 꽂는다 (트레이째 교체). 씬은 build_scene_v4.py, 동작은 smt_zone.py
UNLOAD_TABLE_SOUTH = 1.0                  # AMR 정차 자리(base_link)에서 하역대 가운데까지 (남쪽)
UNLOAD_TABLE_SIZE = (1.10, 0.50, 0.43)    # 하역대 [x, y, 윗면 높이]. 윗면 = AMR 위 트레이 바닥 높이(0.427) 와 맞춤
UNLOAD_TABLE_GRID = (8, 2, 0.13, 0.19)    # 하역대 위 트레이 칸 [열, 행, x 간격, y 간격] = 16 칸
UNLOAD_EMPTY_TRAYS = {"repair": 12, "shipping": 12}   # 처음 하역대에 놓는 빈 트레이 수 (나머지 칸은 비워 찬 트레이를 받는다). 구역마다 한 번에 4 장씩 바꾼다
GANTRY_RAIL_N = 0.326 + 0.22              # 문형 갠트리 북쪽 레일: 정차 자리 + 이만큼 (차체 북쪽 면에서 0.22 m)
GANTRY_RAIL_S = -(UNLOAD_TABLE_SOUTH + UNLOAD_TABLE_SIZE[1] / 2 + 0.07)   # 남쪽 레일 (하역대 남쪽 끝 + 0.07 m)
GANTRY_HALF_X = 0.75                      # 레일 반 길이 (블록 가운데 x 기준)
GANTRY_BEAM_Z = 1.0                       # 다리 위 보(레일) 높이
GANTRY_LEG = 0.08                         # 다리 한 변
GANTRY_SPEED = (2.5, 2.5, 1.0)            # 축 속도 m/s (x, y, z). 정한 값 (실제 장비 값 아님). (0.5, 0.5, 0.2) -> (1.0, 1.0, 0.4) -> 5 차 (사용자 "갠트리가 너무 느려") (2.5, 2.5, 1.0)
GANTRY_ACCEL = (6.0, 6.0, 4.0)            # 5 차: 축 가감속 m/s^2 (예전에는 바로 최고 속도). 잡기 / 놓기 직전 25 mm 와 들어 올리기만 0.10 m/s (smt_zone.APPROACH / SLOW)
GANTRY_LIFT = 0.04                        # 트레이를 이만큼 들어 포켓 벽(트레이 바닥 위 15 mm)을 넘긴다 + 여유
GANTRY_PARK_Z = 0.62                      # 그리퍼가 쉬는 높이 / 옆으로 움직이는 높이 (그리퍼 바닥. AMR + 블록 윗면 0.443 위)
GANTRY_FINGER_OPEN, GANTRY_FINGER_CLOSE = 0.085, 0.066   # 손가락 가운데의 x (그리퍼 가운데에서). 닫으면 트레이 짧은 변(110 mm)에 닿는다
SCARA_A_PRIM = "/World/ScaraA"            # v4 3 차: 스카라 A (레일 위). 스카라 번들의 scara_gripper.usd
SCARA_B_PRIM = "/World/ScaraB"            # 스카라 B (테이블 위)
TRIPLER_PRIM = "/World/Triplers"          # AMR 2 / 조립 완료 구역 트레이 위 조립판 (빈 Tripler)
SA_CAMERA_PRIM = "/World/SMT_Cams/ScaraA/Camera"    # 4 차: 픽업 스테이션 카메라 (스카라 A 가 유닛 / 프레임 자리를 읽는다)
SB_CAMERA_PRIM = "/World/SMT_Cams/Conveyor/Camera"  # 4 차: 컨베이어 카메라 (D455 컬러 자리. 스카라 B 추적)
CAM_APERTURE_MM = 3.896                            # 가로 센서 (D455 컬러 OV9782 근처값)
SA_CAM = dict(res=(640, 480), focal=6.0)           # 픽업 스테이션 카메라: 수평 화각 36 deg, 패널 면에서 약 0.54 mm/화소
SB_CAM = dict(res=(640, 400), focal=1.93)          # 컨베이어 D455 컬러: 수평 화각 약 90 deg (번들 cam_calib 와 같다), 벨트 면에서 약 0.84 mm/화소. 1280 x 800 은 한 장 327 ms 라 낮췄다
CHUTE_PRIM = "/World/SMT/ok_chute"                 # 4 차: 정상 유닛 내리막 (저마찰)
CHUTE_FRICTION = 0.02
ASSEMBLY_ON_TABLE = True                           # 4 차: 로봇 B 는 테이블의 조립 지그에서 조립하고 완성품을 AMR 2 에 놓는다 (AMR 2 / 하역대 트레이에 조립판을 두지 않는다)
TRAY_LANE_PRIM = "/World/TrayLane"        # v4 2 차 (8, 9 번): 정상 트레이 공급대 + 쌓인 빈 트레이 (smt_tray_lane.py 가 옮긴다)
ZONE_PRIM = "/World/ZoneUnload"           # 구역 하역대 + 갠트리 + 빈 트레이 (build_scene_v4.py)
# iw_hub 리프트 개조 (2026-12-02 밤): 가위 리프트. 회전 원판은 2026-12-03 에 없앴다 (뒷줄은 시연 전에 AMR_PREFILL 로 미리 채운다)
SCISSOR_SIZE = (0.86, 0.46)               # 가위 리프트 아래판 / 윗판 (x, y m). iw_hub 리프트 덮개 1.02 x 0.66 안
LIFT_RANGE = 0.90                         # 가위 리프트 전체 가동 범위 (m): 가장 낮은 자리 (블록 바닥 0.23 m) ~ 그 위 0.90 m (1.13 m). 2026-12-02 밤 사용자 요청 (90 -> 900 mm)
LIFT_DOWN = 0.13                          # (amr1. AMR 마다 값은 AMR_UNITS[n]["lift_down"]: amr2 0.50) 작업 높이 (블록 바닥 0.36 m, 로봇이 일하는 높이) 에서 가장 낮은 자리 (블록 바닥 0.23 m, 반출 주행) 까지
#   2026-12-03: 가장 낮은 자리를 0.14 -> 0.23 m (iw_hub 원래 리프트 높이) 로. 더 내리면 블록 (0.98 x 0.53 m) 이 차체 윗면 (0.227 m) 을 뚫고 라이다 (0.14 ~ 0.18 m) 를 가린다
LIFT_SPEED = 0.20                         # 오르내리는 빠르기 (m/s). 천천히 출발 / 정지 (코사인). 0.10 -> 0.20 (2026-12-03 시연용 최대 속도)
LIFT_MIN_TIME = 0.7                       # 아무리 짧게 움직여도 이 시간 (초)
SCISSOR_PIT_MARGIN = 0.01                 # 차체 상판에 내는 구멍: 가위 아래판보다 이만큼 넓게 (m)
SCISSOR_STAGES = 2                        # 가위 단 수 (팔 0.76 m 한 단으로는 900 mm 를 못 낸다. 두 단: 가장 높이 올려도 팔이 37 deg)
LIFT_MAX_FORCE = 1000.0                   # 선형 구동 최대 힘 (N). 블록 + 트레이 + 윗판 약 7 kg (70 N) 의 14 배. 막히면 이 힘 이상으로 밀지 않는다 (정한 값)
LIFT_BLOCKED_TOL, LIFT_BLOCKED_TIME = 0.002, 1.0   # 다 움직인 뒤에도 목표에서 2 mm 넘게 떨어져 1 초 있으면 막힌 것으로 보고 그 자리에 선다
LIFT_DRIVE = (1.0e6, 2.0e4)               # 선형 구동 (강성 N/m, 감쇠 N·s/m). 블록 + 트레이 약 7 kg 이 0.1 mm 안으로 처진다
LIFT_LOWEST_LOCAL = 0.169                 # 가위 리프트 바닥 (리프트 덮개 바닥 z 0.061) 에서 가장 낮은 자리 블록 바닥 (0.23 m) 까지. 두 AMR 같다
LIFT_TOP_LOCAL = 0.299                    # (amr1) 가위 리프트 바닥 (iw_hub 리프트 덮개 바닥 z 0.061) 에서 작업 높이 블록 바닥 (0.36 m) 까지
LIFT_PLATFORM_PRIM = "/World/AMRTray/Platform"        # 윗판 (강체, 충돌 없음): 리프트에 오르내림 조인트, 블록에 회전 조인트
LIFT_JOINT_PRIM = "/World/AMRTray/LiftJoint"
SCISSOR_PRIM = "/World/iw_hub_ROS/lift/ScissorLift"   # 가위 리프트의 고정 부분 (아래판, 구멍 둘레 벽). 그림만, 리프트와 같이 움직인다. 실행 중에 고쳐 쓰지 않는다
SCISSOR_ARMS_PRIM = "/World/AMRTray/ScissorArms"     # 움직이는 부분 (X 팔, 핀, 실린더). iw_hub 밖에 두고 매 스텝 SCISSOR_PRIM 자리를 따라간다
#   2026-12-03: X 팔을 iw_hub 아래에 두고 매 스텝 고쳐 쓰면 ROS 를 켠 실행에서 Isaac 이 ROS 2 브리지 안에서 죽었다 (segfault)
AMR_PREFILL_V4 = {"amr1": 20, "amr2": 6}   # 3 차: 로봇이 채울 자리를 남긴다 (AMR 1 수리 4 칸, AMR 2 조립판 2 개 = 보드 6 장). 가득 (24, 8) 이면 바로 떠난다.  # v4: 시작할 때 미리 실어 둘 것 (amr1 수리 보드 장수 0 ~ 24, amr2 조립된 Tripler 개수 0 ~ 8). 가득이면 시작하자마자 떠난다 (1 차: 로봇이 아직 채우지 않는다)
AMR_PREFILL = (12, 4)                     # 시작할 때 AMR 뒷줄 (r1, 로봇이 안 닿는 줄) 에 미리 실어 둘 (수리 보드 장수, 조립된 Tripler 개수). 2026-12-03: 가득 (시연 전에 채워 둔다). run_scene_v4 --prefill 로 바꾼다
AMR_PREFILL_NEAR = (9, 3)                 # 앞줄 (r0) 에도 미리 실어 둘 (수리 보드, 조립된 Tripler). 로봇이 채울 자리: 수리 3 칸, 완제품 1 칸 (2026-12-03 사용자 요청). run_scene_v4 --prefill-near
TRIPLER_STOCK = 20                        # 셀 옆 빈 Tripler 재고 (가상 작업자가 네스트가 비면 꺼내 놓는다. 씬에는 그리지 않는다. 2026-12-02 사용자 결정)
ZONE_TRAY_ASSET = {"repair": "amr_repair_tray", "shipping": "product_tray"}   # 구역마다 바꾸는 트레이. 불량 구역은 2026-12-02 에 없앴다 (폐기 유닛은 프레임째 스크랩함)
TRAY_ID_CODE = {"amr_ng_tray": "NG", "amr_repair_tray": "RP", "product_tray": "PR"}   # 트레이 ID: T-NG-001 ...


def unload_stop(zone):
    """구역의 AMR 정차 자리 (base_link x, y, yaw deg). 5 차: 구역마다 방향이 있다"""
    return ZONE_STOP[zone]


def zone_yaw(zone):
    return ZONE_STOP[zone][2]


def unload_table(zone):
    """구역의 하역대 가운데 (x, y): AMR 오른쪽 UNLOAD_TABLE_SOUTH, 블록 가운데 (리프트 가운데) 와 같은 앞뒤 자리"""
    return zone_to_world(zone, AMR_LIFT_CENTER_X, -UNLOAD_TABLE_SOUTH)


def unload_table_spots(zone):
    """하역대 위 트레이 칸 [(x, y)] (월드 m). 구역 좌표: 뒤쪽 열부터, 한 열에 오른쪽 -> 왼쪽"""
    nx, ny, px, py = UNLOAD_TABLE_GRID
    return [zone_to_world(zone, AMR_LIFT_CENTER_X + (i - (nx - 1) / 2) * px, -UNLOAD_TABLE_SOUTH + (j - (ny - 1) / 2) * py)
            for i in range(nx) for j in range(ny)]


AMR_STOPS = {"line1": AMR_DOCK, **{n: AMR_UNITS[n]["dock"] for n in AMR_NAMES}, **{zone: unload_stop(zone) for zone in UNLOAD_ZONES}}
TRAY_DESTINATION = {0: "shipping", 1: None, 2: "repair", 3: "repair"}   # 라벨 -> 구역. 1 (폐기) 은 AMR 에 싣지 않는다 (프레임째 스크랩함)

# AMR 길 (바닥 노란 선). 5 차: 두 AMR 모두 도킹 자리에서 자기 구역까지 곧은 한 줄 (꺾이지 않는다)
AMR2_LANE_X = AMR_UNITS["amr2"]["dock"][0]
AMR_CROSSING = (AMR2_LANE_X, AMR_UNITS["amr1"]["dock"][1])   # 교차점 (x, y): AMR 2 남북 길 x AMR 1 동서 길
AMR_CROSSING_CLEAR = 1.7                  # 교차점 가운데에서 이만큼 (m, 두 축 다) 벗어나야 교차점을 비운 것으로 본다. 7 차: 1.25 -> 1.7 (base_link 는 차체 앞쪽이라 뒤로 1.12 m 나온다: 1.12 + 다른 길 반 폭 0.32 + 여유 0.26. 1.25 면 지나간 AMR 의 꼬리가 아직 다른 길 위에 있었다)
AMR_LANES = {"amr1": (AMR_UNITS["amr1"]["dock"][:2], ZONE_STOP["repair"][:2]), "amr2": (AMR_UNITS["amr2"]["dock"][:2], ZONE_STOP["shipping"][:2])}
# 근접 감속 / 정지 (Isaac 셀이 /cmd_vel -> cmd_vel_safe 로 줄여 보낸다. smt_amr.Traffic). 두 차체 (발자국 사각형) 사이 거리 기준
AMR_CMD_TOPIC = "cmd_vel_safe"            # Isaac AMR 이 듣는 속도 토픽 (amr2: /amr2/cmd_vel_safe). Nav2 / 순회 노드는 cmd_vel 로 낸다
AMR_SAFE_SLOW = 1.0                       # 이 거리 (m) 안에서 다른 AMR 쪽으로 다가가면 줄이기 시작
AMR_SAFE_STOP = 0.15                      # 이 거리 안에서 다가가면 선다 (멀어지는 쪽 / 나란히 지나가는 것은 그대로)
AMR_SAFE_MIN_SCALE = 0.2                  # 줄일 때 가장 낮은 비율 (멈추기 전까지 아주 느리게라도 간다)
AMR_SAFE_STOP_STILL = 0.05                # 7 차: 다른 AMR 이 서 있으면 감속하지 않고, 이 거리 (m) 안으로 들어갈 때만 선다 (AMR 1 길은 도킹한 AMR 2 앞면에서 0.21 m)
AMR_SAFE_LOOKAHEAD = 0.5                 # 7 차: 서 있는 AMR 쪽으로 이 시간 (초) 뒤 자리까지 본다
AMR_FOOTPRINT = (0.3225, -1.1175, 0.3205) # base_link 기준 차체 (앞 x, 뒤 x, 반 폭) m. nav2_params.yaml 의 footprint 와 같다
AMR_SPINE_X = ZONE_STOP["repair"][0] - 1.8   # (4 차까지의 남북 통로. 5 차에는 쓰지 않는다: 옛 스크립트 호환)
AMR_AISLE = list(AMR_LANES["amr1"])
AMR_AISLE_SPINE = list(AMR_LANES["amr2"])

# 기존 env 빌더 이름 호환 (v4 빌더는 UNLOAD_ZONES 를 쓴다)
SHIPPING_AREA = UNLOAD_ZONES["shipping"][1]
REPAIR_AREA = UNLOAD_ZONES["repair"][1]
TRAY_EXCHANGE_XY = unload_table("shipping")
REPAIR_TABLE_XY = unload_table("repair")
QC_TABLE_XY = (-9.0, 0.9)                # 검사 장비 보정대 (남쪽 벽 앞, 셀의 남서쪽. AMR 통로에서 떨어진 곳)
