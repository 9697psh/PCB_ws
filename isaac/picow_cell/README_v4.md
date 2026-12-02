# PCB 공장 v4 — 미니 SMT 셀 (v5 배치) + AMR 하역 구역 3 개, 건물 15 x 10 m

![공장 위에서 (위 = 동쪽)](docs/smt_factory_top.png)
![셀](docs/smt_overview.png)

2026-12-01 에 v4 를 **미니 SMT 셀**로 바꿨다 (예전 v4 = 컨베이어 라인 1 개 + 팔 1 대. 그때 파일은 `backup/v4_line_20261201/`).
시나리오와 배치의 기준 문서: [docs/smt_reference/](docs/smt_reference/) (`scenario_prompt_v3.txt`, `smt_cell_layout_v5_notes.md`).
예전 공장(`cell_config.py`, `build_scene.py`, `run_scene.py`, `scenes/pcb_factory.usd`)은 그대로 있다.

| 파일 | 하는 일 |
| --- | --- |
| `cad/smt_dims.py`, `cad/smt_layout.py` | 설비 치수와 셀 안 좌표 (mm). 모든 스크립트가 여기서 읽는다. STEP 은 `cad/make_smt_steps.py` |
| `build_smt_assets.py`, `smt_collision.py` | SMT STEP -> 씬용 USD (`assets/smt/`), 상자 충돌 |
| `cell_config_v4.py` | 공장 좌표: 건물, 셀 원점, 하역 구역, AMR 자리와 통로 |
| `build_factory_env_v4.py` | 건물 + 하역 구역 -> `scenes/pcb_factory_v4_env.usd` |
| `build_scene_v4.py` | 셀 설비 + 로봇 2 대 + AMR + 트레이 블록 -> `scenes/pcb_factory_v4.usd`, `nav/pcb_factory_v4_map.*` |
| `smt_line.py`, `run_scene_v4.py` | 라인 제어 (투입 -> AOI -> 셔틀 -> 커팅 -> 픽업 스테이션) 와 실행 |
| `smt_robot.py` | 로봇 A (흡착) 의 분류 06 ~ 09, 로봇 B (RG2) 의 조립 10 ~ 13, 포켓 점유 (`PocketBook`), 공유 구역 잠금 (`Zones`) |
| `build_rg2_robot.py` | 로봇 B 에셋: M0609 + RG2 + Pico 전용 핑거팁 -> `assets/m0609_rg2/` |
| `smt_amr.py` | AMR 스테이션 (14): 출발 조건, 반출 요청, 복귀 확인. Nav2 쪽 짝은 `nav/amr_trip_test.py --serve` |

## 배치 (`cell_config_v4.py`)

| | 값 |
| --- | --- |
| 건물 | 직사각형 15 x 10 m: x -11.5 ~ 3.5, y 0.25 ~ 10.25 (창고 칸 3 x 2). 2026-12-01 에 20 x 15 m 에서 줄였다 (공정에 비해 건물이 커서) |
| SMT 셀 | 서쪽. 셀 원점 (-9.78, 6.53), 차지하는 범위 x -10.07 ~ -6.85, y 4.92 ~ 6.69 |
| 로봇 | A (-8.55, 5.73) 흡착. B (-7.55, 5.73) RG2 + 전용 핑거팁 (도구 길이 247.5 mm), 일이 없으면 동쪽을 보고 선다. 받침대 0.65 m, 발판 200 mm |
| AMR 자리 | (-7.793, 5.25), 동쪽을 봄. 트레이 블록(Pico 트레이 4 + 제품 트레이 4)을 리프트 위에 싣고 있다 |
| AMR 통로 | AMR 자리 -> 동쪽으로 (y 5.25) -> 남북 통로 (x -4.0, y 2.25 ~ 8.25) -> 구역마다 동쪽으로 정차 자리까지 5 m |

## v5 배치에서 바꾼 것 (2026-12-01, 사용자 승인)

![바꾸기 전 / 후](docs/smt_layout_change_20261201.png)

두 로봇 사이 안전 공간과 AMR 먼 줄의 도달 범위 때문에 CAD 기준 배치(v5 노트)에서 아래를 바꿨다. 값은 `cad/smt_layout.py` 머리말과 상수에 있다.

| # | 바꾼 것 | 효과 |
| --- | --- | --- |
| 1 | 조립 후 재검사 박스와 그 테이블을 없앰 | 로봇 B 동쪽이 비어 대기 자리로 쓴다 |
| 2 | OK 버퍼 x 1750 -> 1720, 네스트 트레이 x 1920 -> 1970 (셀 mm) | 두 트레이 사이 틈 60 -> 140 mm |
| 3 | 로봇 B 는 일이 없으면 동쪽 대기 자리로 물러난다 (로봇 A 는 픽업 스테이션 위) | 쉬는 팔이 가운데 테이블 밖에 있다 |
| 4 | 두 팔 사이 간격 감시 (`smt_robot.arms_clearance`): 50 mm 아래면 두 로봇을 멈추고 기록 | 구역 잠금으로 안 드러나는 접근을 잡는다 |
| 5 | 트레이 블록을 AMR 리프트 위에서 로봇 쪽으로 40 mm | AMR 차체 자리와 주행 설정은 그대로 |
| 6 | 두 로봇을 AMR 쪽으로 40 mm (y -760 -> -800), 받침대 발판 260 -> 200 mm | |
| 7 | 블록 위 두 줄 간격 240 -> 200 mm (먼 줄 포켓을 다시 팠다. 두 줄 사이 벽 50 -> 10 mm) | 닿지 않던 `r1c1`, `r1c2` 가 닿는다 |

확인 (화면 없이):
- AMR 8 자리의 모든 포켓 (Pico 포켓 48, 완제품 포켓 8) 이 IK 로 닿는다. 팔 길이 계산으로 가장 먼 포켓이 한계의 90 % (`r1c1`), 88 % (`r1c2`).
- 패널 한 장 사이클 (02 ~ 13) 이 그대로 된다: 시뮬레이션 101.3 초. 두 팔이 가장 가까웠던 거리 103 mm (로봇 A 가 OK 버퍼, 로봇 B 가 네스트 트레이에 있을 때. 뼈대 선분 - 팔 반지름 70 mm 로 잰 값).
- AMR 차체와 설비 사이 틈: 스크랩함 39 mm, 받침대 발판 44 mm, 가운데 테이블 64 mm.
- **AMR 은 늘 같은 방향(동쪽을 보고 후진)으로 들어와야 한다**: 트레이 종류가 좌우로 나뉘어 있고 블록이 앞뒤 비대칭이다. 반대로 들어오면 트레이가 제자리가 아니라서 로봇이 놓지 않는다.
- AMR 반출까지 (02 ~ 14) 도 그대로 된다: 시뮬레이션 214.4 초, 순회 113.2 초, 돌아온 자리 오차 3.2 mm / 0.03°.
  같은 시험을 한 번 더 돌렸을 때는 조립 완료 구역에서 후진하다 `Collision Ahead` 로 멈췄다 (빈 바닥의 가짜 장애물. 배치를 바꾼 곳과 먼 자리).
  -> `amr_trip_test.py` 의 `back` / `fwd` 가 멈추면 장애물 지도를 지우고 남은 거리를 다시 간다 (두 번까지). 고친 뒤 한 번 성공했고, 그때는 다시 가기가 필요 없었다.
- 아직 안 한 것: 먼 줄 자리에 실제로 놓아 보기 (첫 사이클은 가까운 줄만 쓴다), 화면을 켠 상태.

## AMR 하역 구역 (`cfg.UNLOAD_ZONES`, x -1.5 ~ 2.8)

| 구역 | y 범위 | 바닥 선 | AMR 정차 (`cfg.AMR_STOPS`) |
| --- | --- | --- | --- |
| 불량 (scrap) | 6.85 ~ 9.65 | 빨강 | (1.0, 8.25), 동쪽을 봄 |
| 수리 가능 (repair) | 3.85 ~ 6.65 | 파랑 | (1.0, 5.25), 동쪽을 봄 |
| 조립 완료 (shipping) | 0.85 ~ 3.65 | 초록 | (1.0, 2.25), 동쪽을 봄 |

구역 안에는 바닥 선, 표지판, 정차 구역(흰 선)만 있다 (`cfg.UNLOAD_PROPS = False`). 트레이를 어디에 어떻게 내려놓을지는 아직 정하지 않았다.

## 실행

```bash
cd ~/pcb_ws/isaac/picow_cell
isaac_python build_smt_assets.py         # SMT 에셋 (처음 한 번, 또는 STEP / 치수를 바꿨을 때)
isaac_python build_rg2_robot.py          # 로봇 B 에셋 (처음 한 번, 또는 그리퍼 / 도구 길이를 바꿨을 때)
isaac_python build_factory_env_v4.py     # 건물 + 구역 (cell_config_v4 의 건물 / 구역을 고칠 때)
isaac_python build_scene_v4.py           # 셀 + 로봇 + AMR (cell_config_v4, cad/smt_layout.py 를 고칠 때)
python3 nav/build_lane_mask.py           # AMR 통로 지도 (위 두 가지를 다시 만든 뒤)
isaac_python run_scene_v4.py --no-ros --panels 1      # 패널 한 장: 라인 -> 로봇 A 분류 -> 로봇 B 가 Tripler 에 세 장을 꽂아 AMR 에 싣는다 (화면 있음)
```

`run_scene_v4.py` 옵션: `--headless`, `--no-viewport`, `--no-ros`, `--no-aoi-camera`, `--panels N`, `--team`(= 패널 없이 씬만),
`--no-robot`(로봇을 움직이지 않고 유닛을 순간 이동으로 놓는다), `--no-robot-b`(로봇 B 는 세워 둔다), `--no-amr-depart`(AMR 반출을 요청하지 않는다),
`--save-images 폴더`(AOI 사진), `--quit-when-done`, `--report 파일.json`.

## 지금 되는 것 / 안 되는 것 (2026-12-01)

- **라인 (02 ~ 05)**: 패널 투입 -> AOI 정지 (오차 0.01 mm) / 사진 / 판정 -> 셔틀 -> 커팅 (탭 24 개) -> 픽업 스테이션 고정, 유닛 6 장 분리 -> 클램프 내림 -> 픽업 가능.
  AOI 박스와 조립 검사 박스 안에 조명이 있고, AOI 박스는 레일 사이를 검은 판으로 막았다 (사진 배경이 검다: [docs/smt_aoi.png](docs/smt_aoi.png)).
- **로봇 A (06 ~ 09)**: 첫 OK -> OK 버퍼, 첫 NG / 첫 REPAIR -> AMR 트레이, 나머지 -> 판정대로, 빈 프레임 -> 스크랩함. 아래 절.
- **AMR 순회 주행**: 라인 자리 -> 불량 -> 조립 완료 -> 수리 가능 구역 -> 후진으로 라인 자리. 화면 없이 한 바퀴 11 단계 성공 (시뮬레이션 114 초).
  실행법, 순서, 측정값: [docs/amr_nav.md](docs/amr_nav.md). AMR 차체와 설비 사이 틈이 39 ~ 64 mm 로 좁아 라인 자리에서는 Nav2 의 충돌 검사를 건너뛴다.
- **로봇 B (10 ~ 13)**: Tripler 확인 -> OK 버퍼에서 한 장씩 집어 슬롯 0, 1, 2 에 삽입 / 체결 -> 완성품을 AMR 완제품 트레이에. 아래 절.
- **기본 데모 한 사이클 (패널 1 장, 화면 없이)**: AMR 완제품 트레이에 조립체 1 개 (보드 3 장), OK 버퍼에 OK 1 장, AMR 에 NG 1 장 / REPAIR 1 장,
  스크랩함에 프레임 1 장, 네스트 트레이에 빈 Tripler 1 장. 시뮬레이션 101.5 초. 시나리오의 기대 결과와 같다.
- **AMR 반출 (14)**: 작업이 끝나거나 AMR 자리가 다 차면 셀이 반출을 요청하고, AMR 이 실은 것이 있는 구역만 돌고 후진 도킹으로 돌아온다. 아래 절.
  02 ~ 14 를 한 번에 돌린 결과 (패널 1 장, 화면 없이): 시뮬레이션 214.6 초 (조립까지 101.5 초 + 순회 113.1 초).
- **아직 없다**: 구역에서 트레이를 내리는 동작과 빈 트레이가 돌아오는 방법 (미정), 팀 규약 토픽 연동, 단계 재시도 / 실패 사례 시험. 조립 후 재검사 박스는 없앴다.

## 로봇 A 의 분류 (`smt_robot.py`)

화면 없이 패널 한 장 (2026-12-01): 유닛 6 장 모두 포켓 안착 (포켓 중심에서 수평 0.9 mm 이내, 높이 +0.01 mm), 프레임은 스크랩함 가운데에서 2 mm.
유닛 한 장에 평균 9.4 초, 패널 한 장을 라인 투입부터 로봇이 대기 자세로 돌아올 때까지 시뮬레이션 89 초 (그중 로봇 68 초).

- 순서: 유닛 0 (첫 OK) -> 4 (첫 NG) -> 1 (첫 REPAIR) -> 2, 3, 5. 놓을 자리가 준비되지 않은 유닛(AMR 이 없거나 잠금이 풀렸거나 빈 포켓이 없음)은 두고 다른 유닛부터 한다.
- AMR 트레이는 지금 놓여 있는 자리를 읽어서 놓는다 (AMR 정차 오차가 그대로 반영된다). 제자리에서 3 cm / 2° 넘게 벗어나 있으면 놓지 않는다.
- **자세 두 가지**: 픽업 스테이션과 OK 버퍼는 앞 자세, AMR 트레이와 스크랩함은 팔을 머리 위로 넘긴 뒤 자세로 닿는다. 몸통은 0 ~ 134° 안에서만 돈다.
  M0609 의 어깨 하우징이 몸통 축에서 옆으로 0.28 m 까지 나와 있고 테이블 윗면 높이와 겹쳐서, 앞 자세로 AMR 쪽(남동)으로 돌면 테이블 서쪽 모서리에 걸린다.
- 시험하면서 고친 것 (모두 `smt_robot.py`, `smt_line.py` 에 까닭을 적어 두었다):
  1. 유닛 위로 내려갈 때 손목 하우징이 커팅 박스 윗면에 걸림 -> 손목을 뒤집은 풀이를 쓴다.
  2. 가장자리 열 유닛을 집을 때 그리퍼 몸통이 클램프 턱(패스 라인 위 6 mm)에 걸려 컵이 보드에 8 mm 떠서 붙음 -> 절단이 끝나면 두 클램프를 내린 뒤 픽업 가능 신호를 낸다.
  3. IK 의 기본 허용 오차가 1 mm 라 포켓(한쪽 여유 0.5 mm)에 못 맞춤 -> 포켓 턱 위 1 mm 에서 유닛의 실제 자리를 보고 자코비안으로 0.05 mm 까지 맞춘 뒤 내린다.
- **아직 확인 안 한 것**: 화면을 켠 상태, 패널 여러 장 연속, AMR 이 자리에 없을 때 기다리는 동작, AMR 먼 줄(`r1c0`) 포켓.
  스크랩함은 바닥 충돌이 없어 프레임이 공장 바닥(z 0)에 놓인다 (벽 안쪽이긴 하다).

## 로봇 B 의 조립 (`smt_robot.py`, 값과 순서는 [docs/smt_reference/robot_b_gripper_note.md](docs/smt_reference/robot_b_gripper_note.md) 6, 7 절)

화면 없이 패널 한 장 (2026-12-01): 조립체 `ASSY-001` = 슬롯 0 / 1 / 2 에 보드 `1-0` / `1-2` / `1-3`, AMR `r0c2` `pocket_0` 에 놓임 (자리에서 x -0.11, y -0.38, z 0.00 mm).
체결 직전의 오차는 세 장 모두 xy 0.10 mm 이내, 깊이 -0.10 mm, 방향 0.02° (허용 0.3 mm / 0.2 mm / 0.5°). 끝난 뒤에도 보드가 슬롯에서 0.002 mm 이내.

- **그리퍼는 보이기만 한다**: 충돌이 없고 핑거가 움직이지 않는다 (파지 폭 21 mm 자세의 모델). 폭 값(24 / 22.2 / 21 mm)은 기록만 한다.
  잡기 = 죠 끝이 보드의 잡는 자리에 허용 범위(닫는 방향 ±1.8 mm, 높이 -0.3 ~ +0.8 mm, 방향 ±3°)로 와 있을 때 `link_6` 과 보드 사이에 FixedJoint.
  잡히면 보드가 죠 한가운데로 모이고 죠와 나란해진다. 죠가 4.4 mm 틈에 들어가는지, 트레이 홈에 닿는지는 **물리로 검증되지 않는다** (CAD 간섭 확인만 있다).
- **체결**: 슬롯 위 20 mm 에서 정렬 (실제 보드 자리를 보고 0.05 mm 까지) -> 핀 끝이 소켓 위 1 mm -> 물림 2 mm (3 mm/s) -> 누름 4 mm (5 mm/s)
  -> 허용치 안이면 Tripler 와 Pico 사이에 FixedJoint (설계 자리로 묶는다), 같은 스텝에 그리퍼 쪽 조인트를 지운다. 밖이면 묶지 않고 멈춘다.
  핀과 소켓의 충돌은 없다 (보이는 모델뿐): 삽입 힘, 걸림은 시뮬레이션하지 않는다.
- **새 조립을 시작하는 조건**: OK 버퍼 + 픽업 스테이션에 남은 OK 가 3 장 이상 (`ASSEMBLY_START_MIN_OK`). 한두 장만 꽂힌 조립체를 만들지 않는다. 조립 중에 OK 가 떨어지면 그 슬롯에서 기다린다.
- **이력**: 조립체 ID - 슬롯 - 보드 ID - 놓인 AMR 자리가 `--report` 파일의 `assemblies`, 슬롯마다의 체결 오차가 `robot_b` 의 `seat` 에 남는다.
- **공유 구역** (`Zones`): OK 버퍼와 AMR 트레이 블록은 한 번에 한 팔만. 로봇 A 는 구역 밖(픽업 스테이션 위)으로 나온 뒤에 내준다. 로봇 B 는 슬롯 0 (버퍼 바로 옆) 에 꽂을 때는
  꽂기를 마칠 때까지 OK 버퍼를 잡고 있다. 한 사이클에서 출입 10 회 (A 6, B 4), 겹침 0. 팔이 구역 안에서 오류로 멈추면 그 구역은 잠긴 채로 둔다.
- 로봇 B 는 몸통 0° (동쪽 대기) ~ -184° (서쪽 테이블) 를 시계 방향으로만 돈다. 까닭은 `cell_config_v4.HOME_DEG_OF` 에 있다. 기다릴 때마다 대기 자리로 물러난다.
- **아직 확인 안 한 것**: 화면을 켠 상태, 패널 여러 장 (두 번째 조립체, `r0c3` / `r1c3` 자리), 정렬이 틀렸을 때 체결되지 않는 경우, AMR 이 없을 때 기다리는 동작,
  두 팔 사이의 실제 간격 (잠금으로 구역만 나눴다. 로봇 B 의 그리퍼는 충돌이 없어 부딪혀도 드러나지 않는다).

## AMR 반출 (`smt_amr.py` + `nav/amr_trip_test.py --serve`)

```
셀 (Isaac, smt_amr.AmrStation)  --/amr/tour_request {"trip", "zones"}-->  순회 노드 (nav/amr_trip_test.py --serve)  --Nav2-->  AMR
                                <--/amr/tour_status {"state": accepted / step / done / failed}--
```

- **출발 조건** (`can_depart`): 도킹해 있다 (정차 자리에서 3 cm / 2° 안) + 블록과 쓰는 트레이 6 개가 제자리에 잠겨 있다 + 두 팔이 AMR 위에 없다 + 실은 것이 있다.
- **언제 요청하나** (`auto_depart`): 지난 순회 뒤에 새로 실은 것이 있고, 어느 종류(NG / REPAIR / 완제품)의 자리가 다 찼거나 작업이 끝났을 때.
- **구역**: 실은 것이 있는 구역만, 불량 -> 조립 완료 -> 수리 가능 순 (라인 자리 정면인 수리 가능이 마지막). 내리는 구역은 NG 트레이 = 불량, REPAIR 트레이 = 수리 가능, 완제품 트레이 = 조립 완료.
- AMR 이 없는 동안 셀이 `amr_block` 구역을 잡고 있어 로봇은 AMR 쪽에 들어오지 못한다. 로봇 A 는 NG / REPAIR 유닛을 픽업 스테이션에 둔 채 OK 부터 하고, 로봇 B 는 완성품을 든 채로 기다리지 않고 네스트 트레이에 둔 채 기다린다.
- **복귀는 AMR 의 실제 자리로 확인한다** (순회 노드의 "끝" 이 아니라): 정차 자리 범위 안에 1 초 서 있고 트레이가 제자리면 도킹으로 본다.
- 요청하고 20 초 동안 AMR 이 움직이지 않으면 순회 노드가 없는 것으로 보고 반출하지 않은 채 계속한다. `--no-ros` 면 요청하지 않는다.
- 팀 규약의 ⑬ `/amr/move_tray` (MoveTray 액션) 서버는 아직 누가 만들지 미정이다. 정해지면 순회 노드 자리에 그 서버가 들어가고 `smt_amr.py` 의 요청 부분만 바꾸면 된다.

화면 없이 한 번 (2026-12-01): 조립체 1 개 + NG 1 장 + REPAIR 1 장을 싣고 출발 -> 세 구역 정차 -> 복귀. 순회 113.1 초, 돌아온 자리 오차 5.1 mm / 0.03°.
다녀온 뒤에도 보드는 포켓 안에 그대로 (NG / REPAIR 수평 0.87 mm 이내, 조립체의 보드는 슬롯에서 0.004 mm 이내, 조립체는 자리에서 x -0.11, y -0.38 mm).
Nav2 를 `nav2_params.yaml` 로 새로 켜서 돌린 결과다 (도킹 충돌 검사 거리와 회전 가속도 값이 파일에서 그대로 적용됨을 확인).

실행 (터미널 4 개. 이 PC 안에서만 보이는 설정):

```bash
# 1) Isaac: 패널 1 장, ROS 켬
export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && unset FASTRTPS_DEFAULT_PROFILES_FILE
source ~/pcb_ws/isaac/isaac_env.sh
cd ~/pcb_ws/isaac/picow_cell && isaac_python run_scene_v4.py --panels 1

# 2) Nav2 (새 터미널. Isaac 로그에 "씬 실행" 이 나온 뒤)
bash ~/pcb_ws/isaac/picow_cell/nav/run_nav2.sh --local

# 3) 순회 노드 (새 터미널)
export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && unset FASTRTPS_DEFAULT_PROFILES_FILE
source /opt/ros/jazzy/setup.bash
python3 ~/pcb_ws/isaac/picow_cell/nav/amr_trip_test.py --serve
```

- 2), 3) 은 로봇이 일하는 동안 (약 100 초) 켜면 된다. 반출 요청이 나갈 때 순회 노드가 없으면 20 초 뒤 반출 없이 끝난다.
- **구역에서 트레이를 어떻게 내려놓는지, 빈 트레이가 어떻게 돌아오는지는 아직 정해지지 않았다.** 지금은 구역에 2 초 섰다가 실은 것을 그대로 싣고 돌아온다 (구역에 선 것은 `--report` 의 `amr_trips` 에 남는다).
  내리는 동작이 정해지면 `AmrStation.on_zone` 에 붙인다. 내리지 않으므로 자리가 다 찬 종류는 계속 차 있다: 같은 것을 싣고 두 번 나가지는 않는다 (새로 실은 것이 있을 때만 출발).
- **아직 확인 안 한 것**: 화면을 켠 상태, 자리가 다 차서 작업 중에 출발하는 경우 (로봇이 기다렸다가 이어서 하는지), 패널 여러 장.

## 팀 연동: SMT 인터페이스 v1 (`smt_ros/`, `run_scene_v4.py --ros`)

시스템 모니터 팀이 정한 약속 (`smt_ros/SMT_INTERFACE_PROMPT.md`, `smt_ros/smt_contract.py`: 고치지 않는다) 대로 상태와 사건을 내고 명령을 받는다.
Isaac 쪽 답변과 약속 변경 요청은 [docs/smt_interface_reply_20261201.md](docs/smt_interface_reply_20261201.md).

| 파일 | 하는 일 |
| --- | --- |
| `smt_ros/smt_ros_bridge.py` | 연결 층. S1 ~ S3 상태 (바뀔 때 + 1 초마다), S4 사건, S5 -> ⑥ -> S8 (촬영 때), S7 / ⑰ 구독, S11 / S12 서비스 |
| `smt_ros/smt_local_check.py` | 임시 검사기 (팀의 `smt_contract_check.py` 를 받기 전): S11 호출, S7 처분 보내기, S12, 긴급 정지를 흉내 내고 받은 JSON 을 약속대로인지 본다 |

```bash
# 이 PC 안에서만 (도메인 99). 팀 망(130)에서 시험하지 말 것
export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && unset FASTRTPS_DEFAULT_PROFILES_FILE
source ~/pcb_ws/isaac/isaac_env.sh
cd ~/pcb_ws/isaac/picow_cell && isaac_python run_scene_v4.py --ros --self-disposition     # 시스템 모니터 없이: 처분을 정답으로
# 다른 터미널 (같은 export 뒤)
source /opt/ros/jazzy/setup.bash && source ~/pcb_ws/install/setup.bash
python3 ~/pcb_ws/isaac/picow_cell/smt_ros/smt_local_check.py --spawn 1
```

- `--ros` 만 주면 (자체 처분 없이) 로봇 A 는 S7 이 올 때까지 `판정 기다림` 으로 기다린다. 패널은 S11 로만 들어온다 (`--panels N` 을 같이 주면 스스로도 흘린다).
- `--units demo | random | 0,2,0,0,1,0`: 패널의 유닛 구성. AOI 사진은 1280 x 960, 0.14 mm/px, 깊이 포함 (`--no-depth` 면 깊이를 비운다).
- AMR 반출(S12, 자리 가득)에는 Nav2 와 순회 노드 (`nav/amr_trip_test.py --serve`) 가 같이 켜져 있어야 한다. 순회 노드도 긴급 정지 ⑰ 을 듣고 선다.
- `--ros` 에서는 약속 v1 의 예비 자리 (`r1c1`, `r1c2`) 에 싣지 않는다. 약속 파일의 `AMR_RESERVED` 가 바뀌면 그대로 따라간다.
- 분류 순서는 약속대로 OK 를 모두 먼저 (그 전에는 첫 OK, 첫 NG, 첫 REPAIR, 나머지 순). `--ros` 가 아니어도 같다.
- 형식만 내는 사건: `amr_unloaded` (내리지 않는다), `tripler_supplied` (`nest: []`, 보충하지 않는다).

