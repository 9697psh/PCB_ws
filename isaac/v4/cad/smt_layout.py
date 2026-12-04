"""[미니 SMT 백엔드] 셀 배치 (v4 셀 2026-12-03. 단위 mm, 셀 좌표). make_smt_steps.py 가 이 값으로 smt_cell_layout.step 을 만든다

셀 좌표: 원점 = 매거진 출구 면 한가운데의 바닥 (z = 0 이 바닥). x = 패널이 흘러가는 방향, z 위.
씬(월드, m)에 놓을 때는 CELL_ORIGIN_WORLD 만큼 옮긴다. 씬 USD 를 만들 때도 이 파일을 그대로 쓴다.
기준: docs/smt_reference/smt_cell_layout_v5_notes.md 의 v5 배치에서 2026-12-01 에 아래 "v5 에서 바꾼 것" 을 고쳤다 (사용자 승인. 도면: docs/smt_layout_change_20261201.png)

위에서 본 배치 (y 가 위쪽). v4 (2026-12-03): 아래 "v4 셀" 블록. 그 아래 v5 / v3 설명은 지난 기록
                                                     [스카라 B]  테이블 (윗면 970) [정상 트레이][승강 레인]
  y = -260  [매거진]==AOI 레인 [AOI]=====절단 레인 [커팅 박스]==[픽업]==컨베이어 (정상 PCB) ==>      로봇 B   |AMR 2|
  y = -560                                        (스크랩함)  스카라 A                                     |남쪽 |
  y = -1200                                       [수리 x4] AMR 1 (동쪽을 본다)
           x: 0          330        740    970    1230   1430                 2508         2930   3534

지난 기록 (v5 위에서 본 배치):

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

v5 에서 바꾼 것 (2026-12-01. 두 로봇 사이 안전 공간):
  1. 조립 후 재검사 박스(assembly_hood)와 그 테이블(table_check)을 없앴다
  2. OK 버퍼 x 1750 -> 1720, 네스트 트레이 x 1920 -> 1970: 두 트레이 사이 틈 60 -> 140 mm (두 그리퍼가 가장 가까울 때 -1 -> 79 mm)

v3 배치 (2026-12-02, 사용자 승인. 도면: docs/smt_v3_flip_plan.png). 12-01 의 3 ~ 5 (로봇 40 mm, 블록 40 mm, 두 줄 200 mm) 를 되돌렸다:
  AMR 과 로봇 팔 사이가 좁아서 (받침대 44 mm, 스크랩함 39 mm) 로봇 쪽 줄만 쓰고, 다 차면 AMR 이 통로에서 180 deg 돌아 반대 줄을 채운다
  3. 두 로봇 y -760 (v5 원래 값), 받침대 발판 260 mm
  4. AMR 을 셀 좌표에서 -y 로 70 mm (AMR_SHIFT_Y). 대신 셀 원점을 월드 +y 로 70 mm 옮겨 AMR 의 월드 자리(도킹, 통로, 구역)는 그대로다
  5. 트레이 블록을 리프트 한가운데에 (블록 가운데 = AMR 차체 가운데), 두 줄 간격 240 mm (v5 원래 블록 형상)
  6. 점대칭 블록: r1 줄은 r0 줄을 블록 가운데로 180 deg 돌린 배치다 (트레이도 180 deg 돌려 얹는다).
     자리 이름(r?c?)은 블록에 붙은 이름이라 AMR 이 돌아도 이름과 종류(c0 NG, c1 REPAIR, c2·c3 완제품)가 따라간다.
     AMR 이 동쪽을 볼 때(기본) 로봇 쪽 줄 = r0 (서쪽부터 c0 ~ c3), 먼 줄 = r1 (서쪽부터 c3 ~ c0). 먼 줄은 닿지 않는다 (한계의 124 ~ 147 %)
"""

import math

import layout_cfg as v5                  # v5 배치 값 (받은 파일 그대로. AMR 자리, 줄·열 표, 닿지 않는 포켓)
import smt_dims as d

PL = d.PASS_LINE_H                       # 패스 라인 높이 (900)

# 셀 원점의 월드 좌표 (m). v4 공장 안: AMR 정차 자리가 예전 라인 1 의 AMR 자리 (-7.793, 5.25) 와 같아지게 잡았다
#   (AMR base_link = 블록 한가운데에서 +x 로 0.257 m: iw_hub 리프트 가운데가 블록 가운데에 온다)
#   v3 (2026-12-02): 6.530 -> 6.600. 셀 설비를 월드 +y 로 70 mm, AMR 은 셀 좌표 -70 mm (AMR_SHIFT_Y) -> AMR 의 월드 자리는 그대로
#   v3.1 (2026-12-02 밤): 6.600 -> 6.675. 같은 방식으로 75 mm 더 (로봇과 AMR 을 떼어 놓는다)
CELL_ORIGIN_WORLD = (-9.780, 6.675, 0.0)

# ============================================================
# v4 셀 (2026-12-03, 1203 업데이트.pptx + smt_cell_layout.step 12-03, 사용자 승인. 도면: docs/smt_v4_layout_plan_20261203.png)
#   1. 셔틀을 없애고 라인을 일자로: 매거진 ~ 픽업까지 모두 y = -260 (STEP 의 절단 레인 줄). AOI 레인은 셔틀 자리까지 늘려 740 mm
#   2. 로봇 A (M0609) 를 없애고 스카라 A 받침대 (1430, -560), 스카라 B 는 테이블 위 (2120, 131). 스카라 둘은 다른 PC 가 만든다 (자리만)
#   3. 로봇 B (M0609) 는 (2930, -285). 정상 PCB 컨베이어 (x 1320 ~ 2515), 테이블 (1200 x 400, 윗면 970) 과 빈 트레이 승강 레인
#   4. AMR 2 대, 트레이 블록은 1 x 4 (한 줄, 280 x 980):
#        AMR 1 (수리 가능 보드, 노랑 4) 리프트 가운데 (1430, -1320) 동쪽을 본다. STEP 의 (1430, -1100) 에서 남쪽으로 0.2 m (사용자 결정)
#        AMR 2 (완제품, 조립판 4)     리프트 가운데 (3534, -228) 남쪽을 본다. 블록 바닥 730 (STEP 그대로, 리프트 +500)
#      블록은 리프트 가운데에서 로봇 쪽으로 120 mm (STEP 의 AMR 2 블록 자리. 예전 두 줄 블록의 로봇 쪽 줄 r0 만 남긴 꼴)
#   자리 이름 r{n}c{열}: n = AMR 번호 - 1 (r0 = AMR 1, r1 = AMR 2), 열 c0 ~ c3 은 블록 앞(+x) 쪽으로 (팀 계약의 8 자리 이름을 그대로 쓴다)
# ============================================================
Y_LINE = -260.0                          # 라인 한 줄 (STEP 의 절단 레인 y)
Y_AOI = Y_LINE
Y_CUT = Y_LINE
X_AOI = 330.0                            # AOI 촬영 위치 (패널 한가운데가 서는 곳)
X_SPAWN = 6.0 + d.PN_SIZE[0] / 2 + 10.0  # 패널이 생기는 자리 (한가운데). 레일 끝판(6) 바로 뒤 + 10 mm. 매거진은 장식이라 패널을 내보내지 않는다
PANEL_SPAWN = (X_SPAWN, Y_AOI, d.PASS_LINE_H + d.PICO_T)   # (x, y, 패널 윗면 z) 셀 mm. 패널 원점 = 한가운데 윗면
X_SHUTTLE = 630.0                        # 예전 셔틀 가운데 (v4: AOI 레인의 한 점. 라인 코드가 셔틀 단계를 없애기 전까지 참조)
X_LANE_CUT = d.RL_MODULES["lane_aoi"] + d.RL_MODULES["lane_cut"] / 2   # 1050
X_CUT_BOX = 970.0                        # 커팅 박스 한가운데 (절단 레인 첫 다리 발판과 받침이 안 닿게)
X_PICK = 1310.0                          # 픽업 스테이션 (패널 한가운데가 서는 곳). 4 차 (2026-12-04): 1230 -> 1310 (대기 자리를 넣으려고 절단 레인 700 mm)
X_WAIT = 1189.0                          # 4 차: 커팅 뒤 대기 자리 (다음 패널이 여기서 픽업 스테이션이 비기를 기다린다). 커팅 박스 출구 1130 과 입구 클램프 실린더 (x 1248 ~ 1273) 사이
X_WAIT_STOPPER = X_WAIT + 45.5 + 3.5     # 대기 스토퍼 핀 x (패널 앞 끝 + 핀 반지름)

# 로봇. 받침대 높이 650 (M0609). 스카라 받침대 790 (STEP)
# 3 차 (2026-12-03 밤, 스카라 번들 scara_bundle_20261203 을 넣으며): 스카라는 Epson GX4-A351 (팔 0.22 + 0.13 = 0.35 m, J3 0.15 m).
#   STEP 자리로는 닿지 않아 (A: 픽업 0.36 m / AMR 1 트레이 0.64 m, B: 컨베이어 0.40 m / 정상 트레이 0.47 m) 아래처럼 옮겼다 (사용자: 허락 없이 진행)
#   스카라 A: x 방향 레일 (5 번, 그림의 세로 방향) 위. 레일 y -540, 캐리지 x 1080 ~ 1800, 받침 높이 0.90 m
#   스카라 B: 테이블 위 (2250, -96), 받침 높이 0.975 m. 컨베이어 집는 자리 x 2130, 정상 트레이 채우는 자리 (2183, 88.5) 포켓까지 0.16 ~ 0.24 m
SCARA_A = (1310.0, -560.0)               # 스카라 A 레일 가운데 (캐리지 0 자리). 4 차: 픽업 스테이션 x 에 가운데를 맞춤 (1440, -540 -> 1310, -560: 폐기함을 픽업 옆에 둘 자리)
SCARA_A_RAIL = (-300.0, 300.0)           # 캐리지 이동 범위 (레일 가운데 기준 mm): x 1010 ~ 1610
SCARA_A_BASE_Z = 900.0                   # 스카라 A 받침 윗면 (J1 축 아래) 높이
SCARA_B = (1980.0, -90.0)                # 스카라 B J1 축. 4 차 (2026-12-04, 사용자 화살표): 테이블 서쪽으로 (2250 -> 1980). 로봇 B 와 0.93 m
#   이 스카라는 J2 한도 (+-141 deg) 때문에 0.145 m 보다 가까운 곳에 못 닿는다
SCARA_B_PICK_X = 2130.0                  # (3 차, 멈춰서 집던 자리. 4 차에는 쓰지 않는다)
SB_PICK_WINDOW_X = (1720.0, 2240.0)      # 4 차: 스카라 B 가 움직이는 벨트에서 집는 구간 (보드 가운데 x). 받침에서 가장 먼 곳 약 0.33 m. 1810 ~ 2150 (2.8 초) 이면 두 장을 놓고 오는 사이 세 번째 보드를 놓쳤다 -> 4.3 초
SB_CAMERA = (1560.0, -268.0, 1280.0)     # 컨베이어 카메라 (D455 컬러, 벨트 위 0.40 m, 수직 하향). 5 차: x 1640 -> 1560 (기둥이 스카라 B 받침에서 0.34 m 로 팔 (0.35 m) 에 걸려 0.42 m 로). 화각 90 deg 라 판독 구역 x 1500 ~ 1715 는 그대로 보인다
SB_CAMERA_POLE_DY = 210.0                # 5 차: 기둥이 카메라에서 +y (북쪽) 으로 이만큼 (4 차는 남쪽 -170)
SB_CAM_ROI_X = (1500.0, 1715.0)          # 이 x 안의 검출만 쓴다 (내리막에서 떨어지는 중인 보드 / 집는 구간의 팔 제외). 0.215 m = 1.8 초 = 촬영 17 번
SA_CAMERA = (1310.0, -260.0, 1430.0)     # (5 차에 뺐다. 씬에 없다) 4 차: 픽업 스테이션 카메라 (수직 하향, 북쪽 기둥). 스카라 A 가 이 사진으로 유닛 / 프레임 자리를 읽는다
SCARA_B_BASE_Z = 971.0                   # 4 차: 테이블 윗면 970 + 표시판 1 (2 모듈 그리퍼 손끝 범위 = 받침 -0.094 ~ +0.056 m)
SCARA_PEDESTAL = (200.0, 790.0)          # 스카라 A 받침대 [한 변, 높이] (STEP)
ROBOT_A = SCARA_A                        # v4: 로봇 A (M0609) 는 없다. 예전 로봇 A 코드가 참조하는 자리 (스카라 A 자리와 같게 둔다)
ROBOT_B = (2900.0, 130.0)                # M0609 + RG2. STEP (2930, -285) -> 3 차: AMR 2 를 북쪽으로 옮겨 따라 옮겼다 (AMR 2 트레이 4 장에 닿게)
PEDESTAL_FOOT = 260.0                    # 받침대 발판 한 변
PEDESTAL_H = 650.0
# M0609 치수 (mm): 어깨 높이, 위팔, 아래팔, 손목 ~ 플랜지. 도구 길이: A 흡착, B RG2 + 핑거팁
ARM = dict(shoulder=135.0, upper=411.0, fore=368.0, wrist=121.0)
TOOL_LEN = {"A": 161.0, "B": 247.5}
REACH_RATIO_OK = 0.92                    # 접근 높이(30 mm 위)에서 "가장 먼 포켓까지 거리 / 한계" 가 이 값 이하면 닿는 것으로 본다
APPROACH_UP = 30.0

# 정상 PCB 컨베이어 / 테이블 / 빈 트레이 승강 레인 (STEP 에서 잰 값)
CONVEYOR = dict(x=(1440.0, 2515.0), y=(-381.2, -154.1), top=880.0)   # 4 차: 벨트 윗면 918.5 -> 880 (패스 라인 900 보다 낮아 내리막으로 떨어진다), x 1440 부터 (절단 레인 끝)
#   880 인 까닭: 스카라 B (2 모듈 그리퍼, 테이블 위 0.971) 의 손끝 높이 범위 0.877 ~ 1.027 m 안에 벨트 (집기 0.881) 와 정상 트레이 위 (1.015) 가 같이 들어와야 한다
CONVEYOR_SPEED = 0.12                    # 멈추지 않고 도는 벨트 속도 (m/s). 4 차 0.12 -> 5 차 0.20 (사용자 선택) -> 7 차 0.12 (사용자: 스카라 B 가 정상 보드를 가끔 놓침)
# 4 차: 내리막 (정상 유닛이 밀대에 밀려 픽업 스테이션 동쪽 끝에서 떨어진 뒤 미끄러져 컨베이어에 무작위로 놓인다)
CHUTE = dict(x=(1368.0, 1490.0), y=(-318.0, -202.0), z=(898.0, 884.0))   # 출구 클램프 다음 (레일 사이) 부터 벨트 위 4 mm 까지. 약 7 deg, 마찰 0.02
CHUTE_DROP_X = 1392.0                    # 스카라 A 가 정상 유닛을 내리막에 내려놓는 x
TABLE_H = 970.0                          # 테이블 윗면 (STEP table_assy)
TABLE_CENTER = (2258.4, 88.5)            # 5 차: 900 x 400 (서쪽 끝 300 mm 줄여 x 1808 ~ 2708: 컨베이어 카메라 기둥 자리). 3 차 1200 x 400 가운데 2108.4
TRAY_LANE = dict(x=(2073.4, 2728.7), y=(-19.9, 207.2), z=(970.0, 976.0))   # 4 차: 바닥판 20 -> 6 mm (스카라 B 손끝 범위)
#  (3 차 값) z=(970.0, 990.0)   # 테이블 위 빈 트레이 공급 / 승강 레인 (8, 9 번). STEP z 958.5 ~ 978.5 (테이블에 묻힘) -> 테이블 위로
OK_TRAY = (2183.0, 88.5)                 # 정상 트레이 (6 칸) 채우는 자리. STEP (2583) 에서 테이블과 같이 서쪽으로 0.4 m
OK_BUFFER = OK_TRAY                      # 예전 이름 (로봇 코드가 참조). v4 에서는 정상 트레이
NEST_TRAY = (2900.0, -370.0)             # 4 차: 조립 지그 (Tripler 네스트 트레이) 를 로봇 B 남쪽 조립 테이블 위에 (사용자: AMR 위보다 테이블에서 조립)
ASSY_TABLE = (2900.0, -370.0)            # 조립 테이블 400 x 300 (윗면 850). -290 이면 북쪽 끝 (-140) 이 로봇 B 어깨 / 위팔 링크 (축에서 옆으로 약 0.3 m, 높이 0.69 m 부터) 에 걸려
                                         #   대기 자세에서 J1 이 180 -> 165 deg 로 밀렸다 (2026-12-04 시험). 북쪽 끝 -220 = 축에서 0.35 m

# AMR (iw_hub). 블록 1 x 4. 리프트 가운데 = 차체 가운데 (base_link 는 앞으로 0.257 m)
AMR_COLS = v5.COL_DX                     # 블록 가운데 -> 열 (블록 긴 축 = AMR 앞 방향): (-342.5, -110, 110, 342.5)
AMR_BLOCK_SIDE = 120.0                   # 블록 가운데: 리프트 가운데에서 로봇 쪽으로 (STEP AMR 2: 3534 -> 3414). AMR 마다 block_side 로 덮어쓴다
AMRS = {                                 # 이름: 리프트 가운데 (x, y), 앞 방향 yaw (deg), 블록이 붙는 옆 (+1 왼쪽 / -1 오른쪽), 트레이, 블록 바닥 z (작업 높이)
    # 3 차: AMR 1 을 북쪽으로 (-1320 -> -976. 트레이 줄 -820 이 스카라 A 레일에서 0.28 m), 블록 156 mm 치우침, 작업 높이 블록 바닥 0.66 (스카라 A 의 손이 닿는 높이)
    "amr1": dict(center=(1310.0, -976.0), yaw=0.0, side=+1, block_side=156.0, kind="amr_repair_tray", block_z=660.0, zone="repair"),
    # 3 차: AMR 2 를 북쪽으로 (3534, -228 -> 3410, 130), 블록 160 mm 치우침 (로봇 B 쪽). AMR 1 이 동쪽으로 나갈 때 남쪽 끝과 0.125 m (실제 iw_hub 범위)
    # 3 차 (시험 후): 작업 높이 블록 바닥 0.73 -> 0.40. 로봇 B (M0609) 의 어깨 / 위팔 링크가 축에서 0.28 m 옆, 높이 0.72 ~ 1.26 m 라
    #   블록 (0.73 ~ 0.94) 이 옆에 있으면 팔이 돌 때 AMR 2 를 밀었다 (0.18 m). 0.40 이면 블록 윗면 0.61, 조립체 윗면 약 0.63 으로 위팔 아래
    # 4 차 (2026-12-04, 사용자 "AMR B 도 리프트 띄워져 있으면"): 조립은 테이블에서 하고 완성품만 놓으므로 블록 바닥 0.40 -> 0.60,
    #   로봇 B 위팔 (축에서 0.28 m) 과 떨어지게 동쪽으로 0.1 m (3410 -> 3510, 블록 서쪽 끝이 로봇 B 축에서 0.31 m)
    "amr2": dict(center=(3510.0, 130.0), yaw=-90.0, side=-1, block_side=160.0, kind="product_tray", block_z=600.0, zone="shipping"),
}
AMR_NAMES = tuple(AMRS)                  # 줄 번호 r = 이 순서


def _rot(yaw, x, y):
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return c * x - s * y, s * x + c * y


def amr_block(name):
    """블록 가운데 (x, y) 셀 mm"""
    a = AMRS[name]
    dx, dy = _rot(a["yaw"], 0.0, a["side"] * a.get("block_side", AMR_BLOCK_SIDE))
    return a["center"][0] + dx, a["center"][1] + dy


AMR = (*AMRS["amr1"]["center"], AMRS["amr1"]["yaw"])   # 예전 이름 (AMR 1)
AMR_BLOCK = amr_block("amr1")
AMR_ROWS = (0.0,)                        # 한 줄
AMR_COL_KIND = tuple(AMRS["amr1"]["kind"] for _ in AMR_COLS)   # AMR 1 기준 (AMR 2 는 모두 product_tray)
AMR_ROW_YAW = tuple(AMRS[n]["yaw"] for n in AMR_NAMES)          # r0 = AMR 1, r1 = AMR 2 트레이 방향
AMR_UNREACHABLE = ()
AMR_REACH_ROW = 1                        # 도달 검사(REACH_TARGETS): 로봇 B 가 닿아야 하는 AMR 2. AMR 1 은 스카라 A (5 번 레일, 다른 PC)
AMR_KIND_NAME = {"amr_ng_tray": "ng", "amr_repair_tray": "repair", "product_tray": "product"}
AMR_KIND_ROBOT = {"ng": "A", "repair": "A", "product": "B"}


def amr_slots():
    """AMR 트레이 자리 [(이름 r{n}c{열}, n, 열, 트레이 종류, x, y)] 셀 mm. n = AMR 번호 - 1. 도킹한 자세 기준"""
    out = []
    for r, name in enumerate(AMR_NAMES):
        a = AMRS[name]
        bx, by = amr_block(name)
        for c, dx in enumerate(AMR_COLS):
            ox, oy = _rot(a["yaw"], dx, 0.0)
            out.append((f"r{r}c{c}", r, c, a["kind"], bx + ox, by + oy))
    return out


def amr_of(slot):
    """자리 이름 -> AMR 이름"""
    return AMR_NAMES[int(slot[1])]


def amr_slot_yaw(slot):
    """자리의 트레이 방향 (deg, 도킹한 자세)"""
    return AMRS[amr_of(slot)]["yaw"]


def amr_block_z(name):
    return AMRS[name]["block_z"]


def amr_mount_top_z(name):
    """거치판 윗면 = 트레이 바닥"""
    return amr_block_z(name) + d.AMR_POCKET_FLOOR_DZ + d.AMR_TRAY_MOUNT[2]


def on_table(thickness):
    """윗면이 원점인 트레이를 테이블에 올렸을 때 원점 높이"""
    return TABLE_H + thickness


T_PICO = d.PICO_TRAYS["ok_buffer"][4]                    # 16
T_NEST = d.TRIPLER_TRAYS["tripler_nest_tray"][3]         # 10
T_PRODUCT = d.TRIPLER_TRAYS["product_tray"][3]           # 10

# 에셋 배치: 이름 -> (에셋, x, y, z, yaw deg). z 는 각 에셋 원점의 높이
PLACEMENTS = {
    "magazine_loader": ("magazine_loader", -6.0, Y_LINE, PL, 0.0),         # 레일 끝판(6 mm) 바로 앞
    "lane_aoi": ("edge_rail_lane_aoi", d.RL_MODULES["lane_aoi"] / 2, Y_LINE, PL, 0.0),
    "aoi_hood": ("aoi_hood", X_AOI, Y_LINE, PL, 0.0),
    "aoi_stopper": ("stopper", X_AOI + d.PN_SIZE[0] / 2 + d.STOPPER[0] / 2, Y_LINE, PL, 0.0),
    "wait_stopper": ("stopper", X_WAIT_STOPPER, Y_LINE, PL, 0.0),             # 4 차: 커팅 뒤 대기 자리 스토퍼
    "lane_cut": ("edge_rail_lane_cut", X_LANE_CUT, Y_LINE, PL, 0.0),
    "cutting_box": ("cutting_box", X_CUT_BOX, Y_LINE, PL, 0.0),
    "pick_nest": ("depanel_nest", X_PICK, Y_LINE, PL, 0.0),                     # 올라온 상태
    "pick_lift": ("lift_cylinder", X_PICK, Y_LINE, PL - d.NJ_SIZE[2], 0.0),
    "pick_clamp_in": ("clamp_jaw", X_PICK - d.PN_SIZE[0] / 2, Y_LINE, PL + d.PICO_T / 2, 0.0),
    "pick_clamp_out": ("clamp_jaw", X_PICK + d.PN_SIZE[0] / 2, Y_LINE, PL + d.PICO_T / 2, 180.0),  # 출구 쪽 = 스토퍼 겸용
    "scrap_bin": ("scrap_bin", 1242.5, -396.0, 0.0, 0.0),   # 5 차: 205 x 120 (x 1140 ~ 1345, y -456 ~ -336). 커팅 박스 동쪽 끝 1134, 스카라 A 받침 북쪽 끝 -460   # 4 차: 픽업 스테이션 바로 남쪽 (라인과 스카라 A 받침 사이). 프레임을 0.15 m 만 옮긴다. 예전 (900, -510)   # 3 차: 레일 밑 (STEP 1225, -260) 은 위에서 넣을 수 없어 스카라 A 레일 서쪽 끝 옆으로                     # STEP x 1145 ~ 1305 는 절단 레인 다리 (x 1300 ~ 1340) 와 5 mm 겹쳐 서쪽으로 10 mm. 레일 밑 (윗면 785, 레일 바닥 840)
    "conveyor": ("conveyor_ok", (CONVEYOR["x"][0] + CONVEYOR["x"][1]) / 2, (CONVEYOR["y"][0] + CONVEYOR["y"][1]) / 2, 0.0, 0.0),
    "scara_b_mount": ("scara_mount", *SCARA_B, TABLE_H, 0.0),
    "robot_b": ("robot_placeholder", *ROBOT_B, 0.0, 90.0),
    "table_assy": ("table_900x400", *TABLE_CENTER, TABLE_H, 0.0),
    "tray_lane": ("tray_lane", (TRAY_LANE["x"][0] + TRAY_LANE["x"][1]) / 2, (TRAY_LANE["y"][0] + TRAY_LANE["y"][1]) / 2, 0.0, 0.0),
    "ok_buffer": ("ok_buffer", *OK_TRAY, TRAY_LANE["z"][1] + T_PICO, 90.0),
    "assy_table": ("table_400x300", *ASSY_TABLE, d.TABLES["table_400x300"][2], 0.0),
    "tripler_nest_tray": ("tripler_nest_tray", *NEST_TRAY, d.TABLES["table_400x300"][2] + T_NEST, 0.0),   # 정상 트레이. 긴 변 (148) 을 레인 방향 x 로 (STEP 12-03)       # 정상 트레이 (6 칸). 승강 레인 위
}
for _n, _a in AMRS.items():
    PLACEMENTS[_n] = ("amr_placeholder", *_a["center"], 0.0, _a["yaw"])
    PLACEMENTS[f"{_n}_tray"] = ("amr_tray", *amr_block(_n), _a["block_z"], _a["yaw"])   # 원점 = 블록 바닥 한가운데 (= 리프트 윗면)
for _slot, _r, _c, _kind, _x, _y in amr_slots():
    _z = amr_mount_top_z(AMR_NAMES[_r])
    PLACEMENTS[f"amr_tray_mount_{_slot}"] = ("amr_tray_mount", _x, _y, _z, AMR_ROW_YAW[_r])       # 원점 = 거치판 윗면
    PLACEMENTS[f"{_kind}_{_slot}"] = (_kind, _x, _y, _z + (T_PRODUCT if _kind == "product_tray" else T_PICO), AMR_ROW_YAW[_r])

# 시나리오 시작 상태로 같이 놓는 물건 (환경 STEP 에만. 씬에서는 실행 중에 생긴다)
DEMO_OBJECTS = {
    "panel_at_spawn": ("panel_demo", *PANEL_SPAWN, 0.0),                       # 시작: 레일 시작 부분에 생긴 패널
    "tripler_0": ("tripler", "tripler_nest_tray", "pocket_0"),                 # 4 차: 조립 지그의 핀에 꽂힌 빈 Tripler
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
REACH_TARGETS = [("B", "tripler_nest_tray", "slot_*")]   # 4 차: 로봇 B 조립 지그. # 3 차: 로봇 B 는 정상 트레이를 레인 동쪽 끝 (smt_tray_lane.SPOTS pick) 에서 집는다 (채우는 자리는 스카라 B). 스카라는 smt_scara 가 IK 로 본다
REACH_TARGETS += [(AMR_KIND_ROBOT[AMR_KIND_NAME[k]], f"{k}_{s}", "pocket_*") for s, r, _, k, _, _ in amr_slots() if r == AMR_REACH_ROW]   # AMR 2 (로봇 B)
