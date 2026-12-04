# iw_hub 리프트 개조: 가위 리프트 + 회전 원판 (2026-12-02)

## 0. 2026-12-03 바뀐 것 (먼저 읽기)

| 항목 | 12-02 (아래 본문) | 12-03 지금 |
| --- | --- | --- |
| 회전 원판 | 로봇 쪽 줄이 차면 원판(블록)만 180° | **없앴다.** `BlockLock` = 고정 조인트 (Platform ↔ Block). `TurntableDisc`, `SlewRing`, `TURNTABLE_*`, `TURN_*` 설정, `smt_amr` 의 turning 상태를 뺐다 |
| 뒷줄 (r1) | 원판이 돌면 로봇 쪽으로 온다 | 시연 전에 **미리 채운다**: 수리 보드 12 + 조립된 Tripler 4 (`AMR_PREFILL = (12, 4)`, `smt_prefill.prefill_amr(row="r1")`). 보드 ID 는 이전 작업분 패널 1 ~ 4, 조립체 asm-1 ~ 4, 새 패널은 5 번부터 |
| 작업 높이 (블록 바닥) | 0.23 m | **0.36 m** (`cad/smt_dims.AMR_LIFT_WORK_RISE` 130 mm, `AMR_BLOCK_Z` 360, 포켓 바닥 522, 거치판 윗면 557). 앞줄 IK 32 / 32. STEP / `smt_frames.json` 을 다시 만들었다 (check 44 / 44) |
| 가장 낮은 자리 (반출 주행) | 0.14 m | **0.23 m** (iw_hub 원래 높이). `LIFT_DOWN` 0.13, `LIFT_TOP_LOCAL` 0.299, 가장 높은 자리 1.13 m (`LIFT_RANGE` 0.90) |
| 로봇이 AMR 위를 지나가는 높이 | 0.62 m | **0.70 m** (`Z_AMR_LOW`, `B_Z_AMR_LOW`). 0.75 면 B 가 r0c2 에 겨우 닿아서 0.70 |
| 움직이는 X 팔 / 핀 / 실린더 | `iw_hub_ROS/lift/ScissorLift` 아래 | **`/World/AMRTray/ScissorArms`** (iw_hub 밖). 매 스텝 `ScissorLift` 의 월드 자리를 따라간다. 아래판 / 구멍 둘레 벽은 그대로 iw_hub 아래 (실행 중 안 고친다) |

- 책상 높이 (트레이 윗면 0.85 m, 블록 +407 mm) 는 검토했지만 앞줄 r0c1 (로봇 A, 8 / 12) 과 r0c2 (로봇 B, 1 / 4) 가 IK 로 안 닿아 쓰지 않았다. 뒷줄은 어느 높이에서도 안 닿는다
- X 팔을 iw_hub 밖으로 옮긴 까닭: iw_hub 아래 prim 을 실행 중에 고쳐 쓰면 ROS 를 켠 실행에서 Isaac 이 `libisaacsim.ros2.bridge.plugin.so` 안에서 segfault (씬만 돌리면 괜찮고, X 팔 다시 그리기만 넣으면 재현)
- 이 대화 밖에서 들어온 변경 (12-02 밤, "충돌을 켜서 부딪히면 부딪히게"): 차체 충돌 상자를 구멍 둘레로 나눔 (`PitCollision_*`), 가위 아래판 / 벽판 / 윗판에 충돌. 그대로 두었다 (원판 부분만 뺐다)
- **시연 세팅과 출발 조건 (2026-12-03 사용자 결정)**: 앞줄 (r0) 도 로봇이 채울 자리만 남기고 미리 채운다 (`AMR_PREFILL_NEAR = (9, 3)`, `--prefill-near`: 남는 자리 수리 3 칸 = r0c1 의 마지막 3 칸, 완제품 1 칸 = r0c3 pocket_1). 뒷줄은 가득 (`AMR_PREFILL = (12, 4)`).
  AMR 은 **앞줄 트레이가 모두 (수리 + 완제품) 찼을 때만** 떠난다 (`smt_amr.auto_depart`). "작업 끝" 출발은 없앴다 (덜 차면 계속 기다린다. 손으로는 S12). 미리 채운 보드는 패널 1 ~ 7, 조립체 asm-1 ~ 7, 새 패널은 8 번, 새 조립체는 8 번부터
  - 시험 (Claude, 화면 없이, Isaac + Nav2 + 순회 노드, `--panels 1 --units 0,0,0,2,3,2`): 조립체 ASSY-008 이 r0c3 pocket_1 에 놓여 완제품 줄이 먼저 찼지만 떠나지 않았고, 수리 보드 3 장 (8-3, 8-4, 8-5) 이 r0c1 의 남은 3 칸에 놓여 앞줄이 다 찬 순간 "앞줄 트레이가 다 참 (수리 + 완제품)" 으로 반출 요청.
    리프트 내림 0.08 mm -> 두 구역에서 트레이 8 장 교체 (실패 0) -> 복귀 도킹 2.6 mm / 0.03° -> 리프트 올림 129.92 mm. 미리 실은 보드 21 / Tripler 7 은 끝까지 0.01 mm 안. 패널 투입부터 복귀까지 시뮬레이션 319.7 초
- 원판이 있던 동안의 문제 (참고): 원판을 한 번 돌린 뒤에는 리프트가 3 mm 만 내려가고 멈췄다 (원인은 찾지 않고 원판을 없앴다)
- **전체 과정 시험 (2026-12-03, Claude, 화면 없이, Isaac + Nav2 + 순회 노드, 도메인 99)**: `run_scene_v4.py --panels 1 --units 0,0,0,2,1,0 --seed 7 --wait-amr`, 뒷줄 미리 채움 (12 + 4)
  - 조립체 ASSY-005 -> 앞줄 r0c2 (x +0.19, y -0.18 mm). 작업 끝 -> 반출 요청
  - 리프트 내림: 목표 0 mm, 잰 높이 0.21 mm (블록 바닥 0.2302 m) -> 출발
  - 조립 완료 구역: 완제품 트레이 4 장 (앞줄 2 + 뒷줄 2) 을 빈 트레이로 바꿈 (58.1 초). 수리 가능 구역: 수리 트레이 4 장 바꿈 (57.1 초). 실패 0
  - 주행 단계 (out / aisle / enter / leave / dock) 모두 성공. 복귀 도킹 오차 0.7 mm, 0.02°. 반출 전체 247.1 초 (시뮬레이션)
  - 리프트 올림: 목표 130 mm, 잰 높이 129.91 mm (블록 바닥 0.3599 m) -> 로봇에게 열림
  - 미리 실은 보드 12 / Tripler 4 는 하역대로 옮겨진 트레이 안에서도 제자리 (0.01 mm 안). 패널 1 장 + 반출 전체 시뮬레이션 398.0 초 (실제 993 초)
  - Nav2 는 처음 한 번 150 초 안에 안 켜져 다시 켰다 (예전부터 가끔 있던 일)

Isaac Sim 5.1 셀 v3 (`scenes/pcb_factory_v4.usd`) 에서 iw_hub 의 리프트를 **2 단 가위(X 자) 리프트 + 회전 원판** 으로 바꾼 방법을 적는다.
목적은 두 가지다.

1. 로봇 쪽 줄이 다 차면 AMR 이 통로로 나가 180° 돌던 동작(31.5 초)을 없애고, **도킹한 채로 원판 위 트레이 블록만 180° 돌린다** (6.5 초).
2. 트레이 블록을 **오르내린다**. 반출 주행 때는 가장 낮게, 라인 자리에서는 로봇이 일하는 높이로. 손으로 0 ~ 900 mm 를 움직여 볼 수 있다.

## 1. 원칙: iw_hub 에셋 파일은 건드리지 않는다

iw_hub 는 Isaac 예제 씬(nav2 예제)에서 sublayer 로 들어온다. 그 에셋 파일은 고치지 않았다.
바꾼 것은 모두 **우리 씬 레이어에 덧쓴 값(override)과 새 prim** 이고, `build_scene_v4.py` 를 돌릴 때마다 처음부터 다시 만들어진다.

| iw_hub 의 원래 부분 | 바꾼 것 | 방법 |
| --- | --- | --- |
| `/World/iw_hub_ROS/lift` (리프트 판, 강체, 차체에 프리즘 조인트 `lift_joint`) | **그대로 둔다** (움직이지 않는다). 새 가위 리프트의 바닥 역할 | - |
| `lift/Lift/Lift/Mesh_012` (리프트 덮개 그림, z 0.061 ~ 0.23 m) | 숨김 | `MakeInvisible` |
| `lift/Collision` (리프트 충돌 상자) | 끔 | `physics:collisionEnabled = false` |
| `chassis/Body/Body/Mesh` (차체 메시 한 덩어리, 점 27.8 만, 윗면 z 0.227 m) | 가위 리프트 자리만큼 **윗면에 구멍** (면 320 / 273,290 개) | 메시의 `holeIndices` 에 그 면 번호를 넣는다 (면 구조는 그대로, 그리지만 않는다) |
| `chassis` 외 iw_hub 링크 9 개 | 트레이 블록과 **충돌을 거른다** | 블록에 `FilteredPairsAPI` (chassis, 바퀴 2, lift, 스위블 2, 캐스터 2, camera_mount) |
| iw_hub 의 `lift_joint`, 바퀴, 라이다, ROS 그래프 | 그대로 | - |

## 2. 새로 넣은 구조

```
/World/iw_hub_ROS/lift                     (iw_hub 원래 리프트 링크. 차체와 같이 움직인다)
 └─ ScissorLift                            (그림만. 원점 = 리프트 가운데, z 0.061 m, 월드 방향, 크기 비율 1)
     ├─ BasePlate                          아래판 0.86 x 0.46 x 0.012 m
     ├─ PitWallN / S / E / W               차체 구멍 둘레 벽판 4 장 (어두운 색, 아래판 ~ 차체 윗면)
     ├─ ArmL0a, ArmL0b, ArmR0a, ArmR0b     1 단 X 팔 (양쪽 두 쌍)
     ├─ ArmL1a, ArmL1b, ArmR1a, ArmR1b     2 단 X 팔
     ├─ PinMid0 / 1, PinW0~2, PinE0~2      핀
     └─ Cylinder                           유압 실린더 (그림)

/World/AMRTray
 ├─ LiftJoint     PrismaticJoint  body0 = iw_hub lift, body1 = Platform, 축 Z, 선형 구동 (강성 1e6 N/m, 감쇠 2e4 N·s/m)
 ├─ Platform      강체 (질량 2 kg, 충돌 없음). 원점 = 블록 바닥 한가운데
 │   ├─ TopPlate                           윗판 0.86 x 0.46 x 0.012 m (그림)
 │   └─ SlewRing                           베어링 링 (그림)
 ├─ BlockLock     RevoluteJoint   body0 = Platform, body1 = Block, 축 Z, 각도 구동 (강성 50 N·m/deg, 감쇠 5 N·m·s/deg)
 │                (이름은 예전 고정 조인트 그대로: 잠금 확인 코드가 이 이름을 본다)
 ├─ Block         트레이 블록 (강체 3 kg, 예전과 같다)
 │   └─ TurntableDisc                      원판 지름 0.45 m, 두께 15 mm (그림, 블록과 같이 돈다)
 ├─ Lock_r?c?     FixedJoint      Block ↔ 트레이 8 장 (예전과 같다)
 └─ Tray_r?c?     트레이 8 장
```

예전: `iw_hub lift ─FixedJoint(BlockLock)→ Block`.
지금: `iw_hub lift ─LiftJoint(오르내림)→ Platform ─BlockLock(회전)→ Block`.

### 높이 (가장 낮은 자리에서 잰 높이 h)

| h | 블록 바닥 z | 쓰임 | 조인트 위치 (`LiftJoint`) |
| --- | --- | --- | --- |
| 0 mm | 0.14 m | 가장 낮은 자리. 반출로 떠나기 전에 여기로 내린다 | -0.09 m |
| 90 mm | 0.23 m | **작업 높이** (예전 블록 높이와 같다). 도킹하면 여기로 올린다. 로봇 / 트레이 / 갠트리 좌표가 모두 이 높이 기준 | 0 |
| 900 mm | 1.04 m | 가장 높은 자리 (손으로 움직여 볼 때만) | +0.81 m |

조인트 한계는 -0.095 ~ +0.815 m (끝에 5 mm 여유). 작업 높이를 예전과 같게 둬서 로봇 동작 값, STEP, 포켓 좌표(`smt_frames.json`), 구역 갠트리는 바꾸지 않았다.

### X 팔 그리기

X 팔은 물리가 없는 그림이다. `smt_lift.scissor_parts(h)` 가 높이 h 에서 팔의 자세를 계산하고, 실행 중 `LiftTable.step()` 이 매 물리 스텝마다 **윗판의 실제 높이**로 다시 그린다.

- 팔 길이 0.76 m (아래판 길이 - 0.10 m), 단면 18 x 12 mm. 단 수 2 (`SCISSOR_STAGES`)
- 팔 위 끝 = 블록 바닥 - 42 mm, 아래 끝 = 아래판 위 18 mm. 한 단의 높이 = (위 끝 - 아래 끝) / 2, 팔 기울기 = asin(한 단 높이 / 팔 길이)
- 가장 낮은 자리에서 팔은 거의 눕고 (두 단이 차체 구멍 안에 겹쳐 들어간다), 가장 높은 자리에서 37°

### 원판 회전 각도

물리 엔진은 회전 조인트 각도를 -180° ~ +180° 로 센다. 목표를 정확히 180° 로 두었을 때 블록이 살짝 넘어가 -180° 로 읽히자 구동이 반대로 360° 를 돌리려 해 AMR 이 날아갔다 (사용자 화면 실행).
그래서 조인트 기준각을 90° 돌려 두었다 (`TURN_JOINT_OFFSET`): 블록 0° = 조인트 +90°, 블록 180° = 조인트 -90°. 도는 길이 조인트 0° 를 지나 ±180° 에 가지 않는다.

## 3. 실행 중 동작

| 파일 | 하는 일 |
| --- | --- |
| `smt_lift.py` `LiftTable` | `go_to(h)`: `LiftJoint` 구동 목표를 코사인 곡선으로 옮긴다 (0.1 m/s, 최소 1 초). `height()`: 윗판과 리프트의 실제 높이 차이로 잰 h. `step()`: 목표 갱신 + X 팔 다시 그리기 |
| `smt_amr.py` `AmrStation` | 상태 `lowering` (떠나기 전 가장 낮은 자리로 → 다 내리면 순회 노드에 요청), `raising` (도킹 자리에 1 초 서면 작업 높이로 → 트레이 제자리 확인 → 로봇에게 연다), `turning` (로봇 쪽 줄이 다 차면 원판 180°, 반출 주기마다 한 번) |
| `smt_amr.py` | 도킹해 있어야 할 때 AMR 이 2 cm / 1° 넘게 밀리면 로그 `AMR 이 도킹 자리에서 밀렸다` |
| `run_scene_v4.py --lift-manual` | 화면에 조작 창 (Lowest / Work (90) / Top (900) 버튼, 0 ~ 900 mm 슬라이더). 작업 높이가 아닐 때는 AMR 블록 구역을 잡아 로봇이 못 들어온다 |
| `smt_ros/smt_ros_bridge.py` | S2: `lowering` → departing, `raising` → arriving, `turning` → docked + message "원판 회전 중". S12 는 원판 회전 중 거절. `amr_turn_*` 사건은 약속(v2)에 없어 기록만 |

## 4. 설정 값 (`cell_config_v4.py`)

| 이름 | 값 | 뜻 |
| --- | --- | --- |
| `SCISSOR_SIZE` | (0.86, 0.46) m | 가위 아래판 / 윗판 |
| `SCISSOR_STAGES` | 2 | 가위 단 수 |
| `SCISSOR_PIT_MARGIN` | 0.01 m | 차체 윗면 구멍을 아래판보다 넓게 |
| `LIFT_RANGE` | 0.90 m | 전체 가동 범위 |
| `LIFT_DOWN` | 0.09 m | 작업 높이 - 가장 낮은 자리 |
| `LIFT_SPEED`, `LIFT_MIN_TIME` | 0.10 m/s, 1.0 s | 오르내리는 빠르기 |
| `LIFT_DRIVE` | (1e6, 2e4) | 선형 구동 강성 N/m, 감쇠 N·s/m |
| `LIFT_TOP_LOCAL` | 0.169 m | 가위 바닥 (z 0.061) → 작업 높이 블록 바닥 |
| `TURNTABLE_RADIUS` | 0.225 m | 원판 반지름 (블록 폭 0.53 m 안) |
| `TURNTABLE_TIME`, `TURNTABLE_SETTLE` | 6.0 s, 0.5 s | 180° 도는 시간, 다 돈 뒤 기다림 |
| `TURNTABLE_DRIVE` | (50, 5) | 각도 구동 강성 N·m/deg, 감쇠 N·m·s/deg |
| `TURN_JOINT_OFFSET` | 90° | 회전 조인트 기준각 |
| `LIFT_PLATFORM_PRIM`, `LIFT_JOINT_PRIM`, `SCISSOR_PRIM` | `/World/AMRTray/Platform`, `/World/AMRTray/LiftJoint`, `/World/iw_hub_ROS/lift/ScissorLift` | prim 경로 |

값을 바꾼 뒤에는 씬을 다시 만든다 (`SCISSOR_*`, `TURNTABLE_RADIUS`, `LIFT_DRIVE`, `TURNTABLE_DRIVE`, `TURN_JOINT_OFFSET`, `LIFT_RANGE` / `LIFT_DOWN` 의 조인트 한계). 속도 / 시간 값은 다시 만들지 않아도 된다.

```bash
source ~/pcb_ws/isaac/isaac_env.sh && cd ~/pcb_ws/isaac/v4 && isaac_python build_scene_v4.py && python3 nav/build_lane_mask.py
```

## 5. 잰 값

| 항목 | 값 | 어떻게 |
| --- | --- | --- |
| 블록이 돌며 쓸고 가는 반경 | 0.557 m | 씬 형상 외곽 상자 (화면 없이). 그 안의 설비는 가운데 테이블 상판 (0.535 m, 높이 0.82 m) 뿐이라 작업 높이의 블록 윗면 (0.44 m) 과 겹치지 않는다 |
| 원판 180° (0 → 180, 180 → 0) | 6.5 초, 블록 방향 ±180.00° / 0.00° | 화면 없이, 셀 코드 시험 |
| 높이 0 / 900 / 450 / 90 mm 로 보냄 | 잰 높이 -0.01 / 899.99 / 449.99 / 89.99 mm | 화면 없이 |
| 오르내리는 동안 미리 실은 보드 10 장 / Tripler 3 개 | 포켓 / 자리에서 0.01 mm 안 | 화면 없이 |
| 원판이 돈 뒤 로봇이 반대 줄에 놓기 | 수리 보드 `r1c0` 0.02 mm, 조립체 `r1c2` x -0.09 / y -0.44 mm, 패널 2 장 104.6 초 | 화면 없이 (`--seed 2046261782 --no-ros --panels 2`) |
| 차체 구멍, 가위가 구멍에서 펴져 올라옴 | 보임 (높이 729.5 mm / 목표 729 mm 화면) | 사용자 화면 |

확인하지 않은 것: 실제 반출 주행 (ROS + Nav2) 중의 내림 / 올림, 원판을 돈 상태로 구역에서 트레이를 바꾸는 것, 원판 회전 (0 → 180 → 0) 을 화면으로.

## 6. 물리 단순화 (바꾸지 않았다)

- X 팔은 그림뿐이다. 하중을 받는 것은 `LiftJoint` 의 선형 구동 하나 ("보이지 않는 직선 구동기") 이고, 최대 힘을 사실상 제한하지 않았다 (1e6 N).
- 윗판은 충돌이 없고, 블록과 iw_hub 링크 사이 충돌은 걸렀다 (내리면 차체 충돌 상자와 겹친다).
- 트레이는 블록에 고정 조인트로 묶여 있다 (예전과 같다). 트레이 위 보드와 Tripler 는 묶이지 않고 마찰 / 중력으로 얹혀 있다.
- 블록 3 kg, 트레이 0.12 ~ 0.15 kg, 윗판 2 kg 은 정한 값이다 (실측 아님). 높이 올렸을 때 AMR 이 기우는 효과는 작게 나온다.
- iw_hub 의 원래 `lift_joint` 는 쓰지 않는다 (원래 리프트 판은 제자리).

## 7. 시험하다 만난 문제와 고친 것

| 문제 | 까닭 | 고침 |
| --- | --- | --- |
| 90 mm 가운데 12.6 mm 만 내려감 | 블록이 iw_hub 차체 충돌 상자에 걸림 | 블록 ↔ 차체 충돌 거르기 → 73 mm 에서 또 걸림 → iw_hub 링크 9 개 모두와 거르기 |
| 원판이 다 돈 뒤 AMR 이 날아감 (사용자 화면) | 회전 조인트 목표 180° 가 ±180° 경계 | 조인트 기준각 90° (`TURN_JOINT_OFFSET`) |
| X 팔이 차체 윗면을 뚫고 나옴 (사용자 화면) | 차체가 메시 한 덩어리 (윗면 z 0.227) 인데 가위 바닥을 그 안 (z 0.061) 에 둠 | 차체 메시 `holeIndices` 로 그 자리만 구멍 + 둘레 벽판 |
| 뷰포트 이동 도구로 `lift` 를 끌었더니 X 팔만 올라가고 로봇 A 가 `Failed to get DOF position targets` 로 멈춤 (사용자 화면) | 이동 도구는 그림(USD)만 옮기고, 시뮬레이션 중 관절 로봇 prim 을 옮기면 물리 연결이 깨진다 | 조작 창 (`--lift-manual`) 으로 움직인다 |

## 8. 직접 움직여 보기

```bash
source ~/pcb_ws/isaac/isaac_env.sh && cd ~/pcb_ws/isaac/v4 && isaac_python run_scene_v4.py --no-ros --panels 0 --lift-manual
```

높이 올린 채로 원판을 돌리거나 로봇을 움직이지 않는다 (테이블 상판, 로봇 팔과 닿을 수 있다). 셀이 스스로 움직일 때는 작업 높이에서만 원판을 돌린다.
