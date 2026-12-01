"""v5 배치 값 (셀 좌표 mm). build_v5.py / check_v5.py / build_gripper_v5.py 가 함께 읽는다"""
ROBOT_A = (1230.0, -760.0)
ROBOT_B = (2230.0, -760.0)
TABLE_TOP_Z = 850.0
TABLE_CENTER_SHIFT_Y = 70.0          # 중앙 테이블(예전 table_sort)을 +y 로. 아래쪽 가장자리가 로봇 받침대 발과 같은 선(-890)이 된다
OK_BUFFER = (1750.0, -760.0)         # 중앙 테이블 위. 두 로봇이 모두 닿는 자리
NEST_TRAY = (1920.0, -760.0)         # Tripler 를 꽂아 둔 채 조립하는 트레이 (로봇 B 쪽)
PICO_TRAY_H = 16.0
NEST_TRAY_H = 10.0
NEST_POCKET_Y = (-37.5, 37.5)
# AMR: 중앙 테이블의 -y 쪽, 두 로봇의 한가운데
AMR_CENTER = (1730.0, -1280.0)       # 차체 윗변 -950 = 받침대 발(-890)에서 60
AMR_OLD_CENTER = (2230.0, -100.0)
AMR_TRAY_OFFSET = (0.0, -5.0)        # 차체 중심 -> 트레이 블록 중심 (v2 형상 그대로)
POCKET_FLOOR_Z = 392.0
MOUNT = (120.0, 170.0, 35.0)
COL_DX = (-342.5, -110.0, 110.0, 342.5)      # 블록 중심 -> 포켓 중심
ROW_DY = (120.0, -120.0)                     # r0 = 로봇 쪽 줄, r1 = 먼 줄
COL_KIND = ("amr_ng_tray", "amr_repair_tray", "product_tray", "product_tray")   # c0, c1 = 로봇 A 쪽 / c2, c3 = 로봇 B 쪽
UNREACHABLE = ("r1c1", "r1c2")               # 먼 줄 안쪽 두 포켓은 어느 로봇도 닿지 않는다 (예비)
