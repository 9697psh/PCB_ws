"""트러블슈팅 사례: 이번 그리퍼 작업에서 실제로 겪은 문제를 '고치기 전 / 고친 후' 로 다시 돌린다.

suction_experiments.py --exp cases 가 읽는다. 순수 Python.
각 시행 설정 키 (없으면 기본값)
  config      suction_configs.CONFIGS 의 배치 또는 보정용 점 배치 (c_center_1pt 등)
  board       "normal" | "missing_rp2040"
  dp          흡착 세기 kPa (limits 를 주면 무시)
  limits      부착점당 (축방향 N, 전단 N) 를 직접
  motion      hang | move:T | spin:T
  lift_time   들어 올리는 시간 s (기본 0.25)
  j3_k        J3 강성 N/m (기본 USD 값 20000)
  correct_pick  내려갈 때 TCP 높이를 재서 보정 (기본 True). False 면 URDF 공칭 기구학만 쓴다
  drop_mm     놓을 때 보드 아랫면과 테이블 사이 (기본 +0.3, 음수면 눌러 넣는다)
  correct_place 놓을 높이를 재서 보정 (기본 True). False 면 공칭 기구학만 쓴다
  judge       "any" (어느 컵이든 붙으면 성공) | "all" (모든 컵이 붙어야 정상, 기본)
metric: 표와 그래프에 쓸 결과 열 이름
"""

CASES = [
    dict(id="M1", title="시뮬레이션 모델: 흡착점 하나가 회전에 무한히 버틴다",
         symptom="컵 1개를 부착점 1개로 두면 아주 약한 전단 한계(0.06 N)로도 빠른 회전에 미끄러지지 않는다 (비현실적)",
         cause="Surface Gripper 부착점은 6 방향을 모두 잠근다. 점 하나가 토크를 직접 버텨서 컵 개수·위치 차이가 시뮬레이션에 안 나타난다",
         fix="컵 하나를 '회전을 푼 원주 4점' 으로 모델링. 토크가 점들의 전단력으로 바뀌어 한계를 넘으면 미끄러진다",
         metric="max_yaw_slip_deg",
         before=dict(config="c_center_1pt", limits=(1000.0, 0.06), motion="spin:0.3", lift_time=1.0),
         after=dict(config="c_center_ring4", limits=(1000.0, 0.06), motion="spin:0.3", lift_time=1.0)),
    dict(id="T1", title="J3 처짐: 컵이 RP2040 을 파고든다",
         symptom="URDF 공칭 기구학대로 내려가면 컵 입술이 칩 윗면보다 아래로 들어간다 (실물이면 칩·컵 손상, 보드 눌림)",
         cause="J3 강성 5000 N/m 에서 샤프트+그리퍼 무게로 약 0.8 mm 처진다",
         fix="J3 강성 20000 N/m + 내려간 뒤 TCP 높이를 재서 보정 (입술을 칩 위 0.3 mm 에)",
         metric="lip_gap_mm",
         before=dict(config="two_cup", dp=60, motion="hang", j3_k=5000.0, correct_pick=False),
         after=dict(config="two_cup", dp=60, motion="hang")),
    dict(id="T2", title="놓는 순간 보드가 튕겨 나간다",
         symptom="놓은 뒤 보드가 1~2 mm, 몇 도 틀어져 있다 (더 깊이 눌렀을 때는 18 mm 까지 튕겨 나감)",
         cause="놓는 높이를 잘못 잡아 로봇이 보드를 테이블 쪽으로 밀어 넣은 채 진공을 끊었다 (작업 중 놓기 높이 식 실수로 실제로 겪음). "
               "눌려 있던 접촉이 풀리면서 보드를 밀어낸다 (시뮬레이션 컵은 휘지 않는다)",
         fix="놓을 높이를 재서 보드 아랫면을 테이블 위 0.3 mm 에 맞춘 뒤 진공을 끊는다",
         metric="place_err_mm",
         before=dict(config="two_cup", dp=60, motion="move:0.15", drop_mm=-1.5),
         after=dict(config="two_cup", dp=60, motion="move:0.15", drop_mm=0.3)),
    dict(id="T3", title="들어 올리는 순간 떨어진다",
         symptom="흡착이 약할 때 집자마자 위로 빠르게 올리면 바로 떨어진다",
         cause="빠른 상승의 위쪽 가속이 무게에 더해진다 (0.1 s 에 54 mm 상승: 무게의 수 배)",
         fix="상승을 천천히 (0.5 s). 또는 흡착 세기를 올린다",
         metric="outcome",
         before=dict(config="rp2040_only", dp=8, motion="hang", lift_time=0.1),
         after=dict(config="rp2040_only", dp=8, motion="hang", lift_time=0.5)),
    dict(id="T4", title="컵 1개로 빠르게 옮기다 떨어진다",
         symptom="RP2040 위 컵 1개(Ø5)는 운전 진공 60 kPa 에서도 빠른 이동(최대 약 4.4 g) 중에 떨어진다 (2컵은 버팀)",
         cause="이동 시작·끝의 관성력과 컵 중심을 도는 토크를 컵 1개가 다 받는다",
         fix="RF 실드 위에 컵을 하나 더 (13.85 mm 떨어진 2컵). 토크를 두 컵이 나눠 받는다",
         metric="outcome",
         before=dict(config="rp2040_only", dp=60, motion="move:0.15"),
         after=dict(config="two_cup", dp=60, motion="move:0.15")),
    dict(id="T5", title="흡착 위치가 무게중심에서 멀다",
         symptom="넓고 평평한 맨 PCB 끝을 빨면 흡착이 세도 옮기다 떨어진다",
         cause="무게중심에서 21.5 mm 떨어져, 수평 관성력 x 거리 만큼의 토크가 컵에 걸린다",
         fix="무게중심 가까운 RP2040 + RF 실드에 컵을 둔다",
         metric="outcome",
         before=dict(config="bare_pcb_end", dp=60, motion="move:0.15"),
         after=dict(config="two_cup", dp=60, motion="move:0.15")),
    dict(id="T6", title="부품이 빠진 보드를 정상으로 판정한다",
         symptom="RP2040 이 없는 보드도 잡아서 옮겨진다 -> '성공' 으로 처리",
         cause="그리퍼 전체 상태(어느 컵이든 붙으면 Closed)만 봤다",
         fix="컵마다 흡착 상태를 따로 본다 (컵마다 Surface Gripper / 진공 스위치). 한 컵이라도 안 붙으면 불량 의심으로 분류",
         metric="judgement",
         before=dict(config="two_cup", board="missing_rp2040", dp=60, motion="hang", judge="any"),
         after=dict(config="two_cup", board="missing_rp2040", dp=60, motion="hang", judge="all")),
]
