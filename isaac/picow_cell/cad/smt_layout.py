"""[미니 SMT 백엔드] 셀 배치 v5 (단위 mm, 셀 좌표). make_smt_steps.py 가 이 값으로 smt_cell_layout.step 을 만든다

셀 좌표: 원점 = 매거진 출구 면 한가운데의 바닥 (z = 0 이 바닥). x = 패널이 흘러가는 방향, z 위.
씬(월드, m)에 놓을 때는 CELL_ORIGIN_WORLD 만큼 옮긴다. 씬 USD 를 만들 때도 이 파일을 그대로 쓴다.
기준: docs/smt_reference/smt_cell_layout_v5_notes.md 의 v5 배치에서 2026-12-01 에 아래 "v5 에서 바꾼 것" 을 고쳤다 (사용자 승인. 도면: docs/smt_layout_change_20261201.png)

위에서 본 배치 (y 가 위쪽):

  y =    0   [매거진]==AOI 레인 [AOI 박스]==[셔틀]
  y = -130                                  | 셔틀이 옆으로 260 mm
  y = -260                                [셔틀]==절단 레인 [커팅 박스]==[픽업]
  y = -760            (스크랩함)                         로봇 A  [OK 버퍼][네스트]  로봇 B   [조립 검사 박스]
  y = -1280                                          [NG][REPAIR] AMR [완제품][완제품]
           x: 0          330        630       970        1230      1730 1920     2230       2730

- 중앙 테이블(table_center)의 OK 버퍼는 두 로봇이 모두 닿는 공유 구역이다
- AMR 은 중앙 테이블의 -y 쪽, 두 로봇의 한가운데에 선다. 트레이 블록(포켓 8)의 로봇 A 쪽 두 열 = NG / REPAIR,
  로봇 B 쪽 두 열 = 완제품. 두 번째 공유 구역이다
- 로봇 A (흡착): 픽업 스테이션 / OK 버퍼 / AMR NG·REPAIR / 스크랩함.  로봇 B (RG2): OK 버퍼 / 네스트 트레이 / AMR 완제품 (/ 조립 검사 박스, 나중)
- 없앤 것 (v5): 테이블 위 NG 트레이, 조립 테이블과 조립 지그, 보류 트레이, AMR 거치대(amr_tray_fixture), 테이블 가로대

v5 에서 바꾼 것 (2026-12-01. 두 로봇 사이 안전 공간과 AMR 먼 줄 도달 범위):
  1. 조립 후 재검사 박스(assembly_hood)와 그 테이블(table_check)을 없앴다
  2. OK 버퍼 x 1750 -> 1720, 네스트 트레이 x 1920 -> 1970: 두 트레이 사이 틈 60 -> 140 mm (두 그리퍼가 가장 가까울 때 -1 -> 79 mm)
  3. 두 로봇 y -760 -> -800 (AMR 쪽으로 40 mm). 받침대 발판 260 -> 200 mm (AMR 차체와 54 mm)
  4. 트레이 블록을 AMR 리프트 위에서 +y 로 40 mm (블록 가운데 y -1285 -> -1245. AMR 차체 자리는 그대로)
  5. 블록 위 두 줄 간격 240 -> 200 mm (먼 줄 r1 을 +y 로 40 mm). 닿지 않는 포켓이 없어졌다: 가장 먼 포켓이 한계의 90 % (팔 길이 계산)
"""

import math

import layout_cfg as v5                  # v5 배치 값 (받은 파일 그대로. AMR 자리, 줄·열 표, 닿지 않는 포켓)
import smt_dims as d

PL = d.PASS_LINE_H                       # 패스 라인 높이 (900)
TABLE_H = d.TABLES["table_600x400"][2]   # 작업대 윗면 높이 (850)
assert TABLE_H == v5.TABLE_TOP_Z

# 셀 원점의 월드 좌표 (m). v4 공장(직사각형 20 x 15 m) 안: AMR 정차 자리가 예전 라인 1 의 AMR 자리 (-7.793, 5.25) 와 같아지게 잡았다
#   (AMR base_link = 블록 한가운데에서 +x 로 0.257 m: iw_hub 리프트 가운데가 블록 가운데에 온다)
CELL_ORIGIN_WORLD = (-9.780, 6.530, 0.0)

# 레인
Y_AOI = 0.0
Y_CUT = Y_AOI - d.SH_TRAVEL              # -260
X_AOI = 330.0                            # AOI 촬영 위치 (패널 한가운데가 서는 곳)
X_SPAWN = 6.0 + d.PN_SIZE[0] / 2 + 10.0  # 패널이 생기는 자리 (한가운데). 레일 끝판(6) 바로 뒤 + 10 mm. 매거진은 장식이라 패널을 내보내지 않는다
PANEL_SPAWN = (X_SPAWN, Y_AOI, d.PASS_LINE_H + d.PICO_T)   # (x, y, 패널 윗면 z) 셀 mm. 패널 원점 = 한가운데 윗면
X_SHUTTLE = d.RL_MODULES["lane_aoi"] + d.SH_CARRIAGE_LEN / 2          # 630
X_LANE_CUT = d.RL_MODULES["lane_aoi"] + d.SH_CARRIAGE_LEN + d.RL_MODULES["lane_cut"] / 2   # 1050
X_CUT_BOX = 970.0                        # 커팅 박스 한가운데 (절단 레인 첫 다리 발판과 받침이 안 닿게)
X_PICK = 1230.0                          # 픽업 스테이션 (패널 한가운데가 서는 곳)

# 로봇 (받침대 축). 받침대 높이 650 = 기존 셀과 같다
ROBOT_SHIFT_Y = -40.0                    # v5 에서 AMR 쪽으로 옮긴 거리
ROBOT_A = (v5.ROBOT_A[0], v5.ROBOT_A[1] + ROBOT_SHIFT_Y)   # (1230, -800) 흡착
ROBOT_B = (v5.ROBOT_B[0], v5.ROBOT_B[1] + ROBOT_SHIFT_Y)   # (2230, -800) RG2 + 전용 핑거팁
PEDESTAL_FOOT = 200.0                    # 받침대 발판 한 변 (v5 는 260)
PEDESTAL_H = 650.0
# M0609 치수 (mm): 어깨 높이, 위팔, 아래팔, 손목 ~ 플랜지. 도구 길이: A 흡착, B RG2 + 핑거팁
ARM = dict(shoulder=135.0, upper=411.0, fore=368.0, wrist=121.0)
TOOL_LEN = {"A": 161.0, "B": 247.5}
REACH_RATIO_OK = 0.92                    # 접근 높이(30 mm 위)에서 "가장 먼 포켓까지 거리 / 한계" 가 이 값 이하면 닿는 것으로 본다
APPROACH_UP = 30.0

# 작업대 (윗면 한가운데)
TABLE_CENTER = (1730.0, -760.0 + v5.TABLE_CENTER_SHIFT_Y)   # 600 x 400: OK 버퍼 + Tripler 네스트 트레이 (y -690)
OK_BUFFER = (v5.OK_BUFFER[0] - 30.0, v5.OK_BUFFER[1])    # (1720, -760) 두 로봇이 모두 닿는 자리
NEST_TRAY = (v5.NEST_TRAY[0] + 50.0, v5.NEST_TRAY[1])    # (1970, -760) 로봇 B 쪽. 테이블 동쪽 끝(2030)까지 5 mm

# AMR (iw_hub). 차체 한가운데 = 트레이 블록 한가운데 (y 로 -5)
AMR = (*v5.AMR_CENTER, 0.0)              # (x, y, yaw deg) = (1730, -1280, 0)
AMR_BLOCK_SHIFT_Y = 40.0                 # 블록을 리프트 위에서 로봇 쪽으로 당긴 거리 (차체 폭 652, 블록 폭 530: 한쪽 61 mm 중 40)
AMR_BLOCK = (v5.AMR_CENTER[0] + v5.AMR_TRAY_OFFSET[0], v5.AMR_CENTER[1] + v5.AMR_TRAY_OFFSET[1] + AMR_BLOCK_SHIFT_Y)   # (1730, -1245)
AMR_ROW_SHIFT_R1 = 40.0                  # 먼 줄을 가까운 줄 쪽으로 당긴 거리 (블록 형상의 먼 줄 포켓을 이만큼 옮겨 다시 판다)
AMR_ROWS = (v5.ROW_DY[0], v5.ROW_DY[1] + AMR_ROW_SHIFT_R1)   # 블록 가운데 -> 줄 y: r0 = 로봇 쪽 (+120), r1 = 먼 쪽 (-80)
AMR_COLS = v5.COL_DX                     # 블록 가운데 -> 열 x: c0, c1 = 로봇 A 쪽 / c2, c3 = 로봇 B 쪽
AMR_COL_KIND = v5.COL_KIND               # 열마다 놓는 트레이: amr_ng_tray, amr_repair_tray, product_tray, product_tray
AMR_UNREACHABLE = ()                     # 어느 로봇도 닿지 않는 포켓. v5 는 r1c1, r1c2 였다. 위 3 ~ 5 로 모두 닿는다
AMR_KIND_NAME = {"amr_ng_tray": "ng", "amr_repair_tray": "repair", "product_tray": "product"}
AMR_KIND_ROBOT = {"ng": "A", "repair": "A", "product": "B"}


def amr_slots():
    """AMR 트레이 자리 [(이름 r{줄}c{열}, 줄, 열, 트레이 종류, x, y)] 셀 mm. r0 줄 먼저"""
    return [(f"r{r}c{c}", r, c, AMR_COL_KIND[c], AMR_BLOCK[0] + dx, AMR_BLOCK[1] + dy)
            for r, dy in enumerate(AMR_ROWS) for c, dx in enumerate(AMR_COLS)]


def on_table(thickness):
    """윗면이 원점인 트레이를 작업대에 올렸을 때 원점 높이"""
    return TABLE_H + thickness


T_PICO = d.PICO_TRAYS["ok_buffer"][4]                    # 16
T_NEST = d.TRIPLER_TRAYS["tripler_nest_tray"][3]         # 10
T_PRODUCT = d.TRIPLER_TRAYS["product_tray"][3]           # 10

# 에셋 배치: 이름 -> (에셋, x, y, z, yaw deg). z 는 각 에셋 원점의 높이
PLACEMENTS = {
    "magazine_loader": ("magazine_loader", -6.0, Y_AOI, PL, 0.0),          # 레일 끝판(6 mm) 바로 앞
    "lane_aoi": ("edge_rail_lane_aoi", d.RL_MODULES["lane_aoi"] / 2, Y_AOI, PL, 0.0),
    "aoi_hood": ("aoi_hood", X_AOI, Y_AOI, PL, 0.0),
    "aoi_stopper": ("stopper", X_AOI + d.PN_SIZE[0] / 2 + d.STOPPER[0] / 2, Y_AOI, PL, 0.0),
    "shuttle_base": ("shuttle_base", X_SHUTTLE, (Y_AOI + Y_CUT) / 2, PL, 0.0),
    "shuttle_carriage": ("shuttle_carriage", X_SHUTTLE, Y_AOI, PL, 0.0),          # AOI 레인 쪽 끝
    "lane_cut": ("edge_rail_lane_cut", X_LANE_CUT, Y_CUT, PL, 0.0),
    "cutting_box": ("cutting_box", X_CUT_BOX, Y_CUT, PL, 0.0),
    "pick_nest": ("depanel_nest", X_PICK, Y_CUT, PL, 0.0),                      # 올라온 상태
    "pick_lift": ("lift_cylinder", X_PICK, Y_CUT, PL - d.NJ_SIZE[2], 0.0),
    "pick_clamp_in": ("clamp_jaw", X_PICK - d.PN_SIZE[0] / 2, Y_CUT, PL + d.PICO_T / 2, 0.0),
    "pick_clamp_out": ("clamp_jaw", X_PICK + d.PN_SIZE[0] / 2, Y_CUT, PL + d.PICO_T / 2, 180.0),  # 출구 쪽 = 스토퍼 겸용
    "scrap_bin": ("scrap_bin", 950.0, -820.0, 0.0, 0.0),
    "robot_a": ("robot_placeholder", *ROBOT_A, 0.0, 90.0),
    "robot_b": ("robot_placeholder", *ROBOT_B, 0.0, 90.0),
    "table_center": ("table_600x400", *TABLE_CENTER, TABLE_H, 0.0),
    "ok_buffer": ("ok_buffer", *OK_BUFFER, on_table(T_PICO), 0.0),             # 돌리지 않는다 (보드 긴 변이 y, USB 가 +y)
    "tripler_nest_tray": ("tripler_nest_tray", *NEST_TRAY, on_table(T_NEST), 0.0),
    "amr": ("amr_placeholder", AMR[0], AMR[1], 0.0, AMR[2]),
    "amr_tray": ("amr_tray", *AMR_BLOCK, d.AMR_BLOCK_Z, 0.0),                  # 원점 = 블록 바닥 한가운데 (= 리프트 윗면)
}
for _slot, _r, _c, _kind, _x, _y in amr_slots():
    PLACEMENTS[f"amr_tray_mount_{_slot}"] = ("amr_tray_mount", _x, _y, d.AMR_MOUNT_TOP_Z, 0.0)       # 원점 = 거치판 윗면
    PLACEMENTS[f"{_kind}_{_slot}"] = (_kind, _x, _y, d.AMR_MOUNT_TOP_Z + (T_PRODUCT if _kind == "product_tray" else T_PICO), 0.0)

# 시나리오 시작 상태로 같이 놓는 물건 (환경 STEP 에만. 씬에서는 실행 중에 생긴다)
DEMO_OBJECTS = {
    "panel_at_spawn": ("panel_demo", *PANEL_SPAWN, 0.0),                       # 시작: 레일 시작 부분에 생긴 패널
    "tripler_0": ("tripler", "tripler_nest_tray", "pocket_0"),                 # 네스트 트레이의 핀에 꽂힌 빈 Tripler
    "tripler_1": ("tripler", "tripler_nest_tray", "pocket_1"),
}


# ------------------------------------------------------------
# 도달 범위 (smt_cell_layout_v5_notes.md 의 방법): 받침대 위 M0609, 도구를 아래로 세운 자세
#   손목 중심이 닿는 수평 거리 한계 = sqrt((위팔 + 아래팔)^2 - (어깨 높이 - 손목 높이)^2)
# ------------------------------------------------------------
def reach_limit(robot, target_z):
    """목표 높이(셀 mm)에서 손목 중심의 수평 한계 거리 (mm)"""
    shoulder_z = PEDESTAL_H + ARM["shoulder"]
    wrist_z = target_z + TOOL_LEN[robot] + ARM["wrist"]
    return math.sqrt(max((ARM["upper"] + ARM["fore"]) ** 2 - (shoulder_z - wrist_z) ** 2, 0.0))


def reach_ratio(robot, x, y, z):
    """(가장 먼 점까지 수평 거리) / (그 높이의 한계). 1 을 넘으면 안 닿는다"""
    rx, ry = ROBOT_A if robot == "A" else ROBOT_B
    return math.hypot(x - rx, y - ry) / max(reach_limit(robot, z), 1e-6)


# 로봇이 닿아야 하는 곳: (로봇, 놓인 에셋 이름, 그 에셋 안 기준 이름 또는 None)
REACH_TARGETS = [
    ("A", "pick_nest", None), ("A", "ok_buffer", "pocket_*"), ("A", "scrap_bin", None),
    ("B", "ok_buffer", "pocket_*"), ("B", "tripler_nest_tray", "slot_*"),
]
REACH_TARGETS += [(AMR_KIND_ROBOT[AMR_KIND_NAME[k]], f"{k}_{s}", "pocket_*") for s, _, _, k, _, _ in amr_slots()]
