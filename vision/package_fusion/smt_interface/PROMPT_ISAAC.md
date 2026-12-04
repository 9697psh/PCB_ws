# Isaac Sim PC 에 넘길 프롬프트: SMT 셀을 ROS 로 연결 (SMT 인터페이스 v2)

아래 "프롬프트" 부분을 그대로 붙여 넣는다. 그 전에 "넘기기 전에" 를 먼저 한다.
Isaac 쪽은 이미 `handoff_line_prompt_v3.md` (라인·AMR, 02 ~ 05, 14) 와 로봇 프롬프트(06 ~ 13)로 씬과 Python API 를 만들고 있다. 이 프롬프트는 그 위에 **ROS 연결만** 더한다. 씬, 배치, 로봇 동작은 바꾸지 않는다.

**v2 (2026-12-01 저녁, Isaac 답변 반영)**: 요청 A-1 대로 AMR 예비 자리를 없앴다 (`AMR_RESERVED = []`, `VERSION = 2`). Isaac 이 답한 유닛·포켓 번호, 사진 배율(약 0.14 mm/px), 하역·Tripler 보충 없음, 실행 파일 이름(`run_scene_v4.py`)을 약속 문서에 적었다. 지난번에 빠졌던 `smt_contract_check.py`, `smt_fake_isaac.py` 도 이번에 같이 보낸다.

## 넘기기 전에

1. **이 폴더를 통째로** (`smt_contract.py`, `SMT_INTERFACE_PROMPT.md`, `smt_contract_check.py`, `smt_fake_isaac.py`, `README.md`) Isaac 프로젝트 `isaac/picow_cell/smt_ros/` 에 복사한다 (`smt_contract.py` 는 고치지 않는다. v1 파일은 덮어쓴다).
2. 라인·AMR PC 와 로봇 PC 가 따로 작업 중이면 둘 다에 같은 파일을 준다. 아래 프롬프트의 "파일 나누기" 를 지킨다.

---

## 프롬프트

Isaac Sim 5.1 기반 "PicoW 기판 불량 검사 및 tripler 조립과 이력 관리 시스템" (SMT 셀, 시나리오 02 ~ 14) 을 팀의 ROS 2 시스템에 연결해 주세요.
지금까지 만든 씬(`scenes/pcb_factory_v4.usd`), 라인 제어(`smt_line.py`: `line.*`, `amr.*` API), 로봇 동작(06 ~ 13)은 그대로 두고, **팀 인터페이스 약속 "SMT v2" 대로 상태와 사건을 내보내고 명령을 받는 층**을 만듭니다.

### 먼저 읽을 것

- `smt_ros/SMT_INTERFACE_PROMPT.md`: 팀 약속 전체 (토픽, QoS, JSON 칸, 한 패널의 순서, 역할 표). **이 문서와 `smt_contract.py` 가 기준입니다.**
- `smt_ros/smt_contract.py`: 이름, QoS(`smt.qos()`), JSON 만들기(`smt.dumps`), 검사(`smt.check`), 예시(`smt.EXAMPLES`). 토픽 이름 글자를 코드에 다시 적지 말고 이 파일에서 가져다 쓰세요. **이 파일은 고치지 마세요.** 칸이 모자라면 약속에 없는 칸을 더하는 것은 괜찮습니다 (받는 쪽이 무시). 있는 칸을 바꿔야 하면 보고에 "약속 변경 요청" 으로 적어 주세요
- 기존 셀의 ROS 연결 방식: `run_scene.py`, `docs/team_interface.md` (⑥ 사진 발행, ⑰ 긴급 정지 구독, 서비스 제공을 Isaac 안에서 어떻게 했는지). 같은 방식(같은 rclpy, 같은 스레드 구조)을 따르세요
- `smt_line.py` 와 로봇 쪽 파일: 내부 API 이름과 상태 값

### 만들 것

**1. `smt_ros/smt_ros_bridge.py` (새 파일): 내부 상태 → ROS, ROS → 내부 API**

| # | 방향 | 무엇 | 내부에서 가져올 곳 (예) |
|---|---|---|---|
| S1 `/smt/line/state` | 발행 | 라인 상태 (바뀔 때 + 1 Hz) | `line.state`, 레일 위 패널들, 픽업 스테이션 (`pick_ready`, `mark_unit_picked`, `frame_removed`) |
| S2 `/smt/amr/state` | 발행 | AMR 상태 (바뀔 때 + 1 Hz) | `amr.is_docked()`, `tray_locked()`, `robots_clear`, `place_allowed(kind)`, `mark_placed` 기록, `slots()` |
| S3 `/smt/robot/state` | 발행 | 로봇 A·B, 공유 구역 점유, OK 버퍼, 네스트 (바뀔 때 + 1 Hz) | 로봇 작업 목록의 현재 작업, 상호 배제 잠금, OK 버퍼 점유 기록, 조립 기록 |
| S4 `/smt/event` | 발행 | 사건 (약속의 25 종 중 해당하는 것) | 각 동작이 끝나는 자리 |
| S5 `/smt/aoi/panel_info` | 발행 | AOI 촬영 직전, 유닛 ROI 와 피듀셜의 **명목** 픽셀 위치 | `smt_frames.json` + 카메라 내부값으로 계산 |
| ⑥ `/inspection/snapshot` | 발행 | 패널 사진 + 깊이. `pcb_id` = panel_id, `line_id` = 1, `board_type` = `"picow_panel"` | AOI 카메라 (기존 ⑥ 코드 재사용) |
| S8 `/smt/sim/ground_truth` | 발행 | 패널의 정답 label 과 에셋 이름 | `DEMO_UNITS` / 무작위 유닛 |
| S7 `/smt/panel/disposition` | 구독 | 시스템 모니터가 정한 처분 → `line.unit_result(i)` 의 `disposition` | |
| ⑰ `/cell/estop_state` | 구독 | true 면 레일, 셔틀, 리프트, 로봇 A·B, AMR 즉시 정지. false 면 이어서 | 기존 셀과 같은 방식 |
| S11 `/smt/spawn_panel` | 서비스 제공 | `line.spawn_panel()`. 성공 `message` = `{"panel_id": N}`, 거절 = 이유 | |
| S12 `/smt/amr/ship` | 서비스 제공 | 지금 반출 요청. 두 팔이 물러난 뒤 떠난다 (`amr.robots_clear` 확인은 그대로) | `amr.depart()` 흐름 |

- **bridge 는 얇게**: 판단은 기존 API 가 하고, bridge 는 읽어서 JSON 으로 바꾸고, 받은 명령을 API 로 넘기기만 합니다.
- 사건(S4)은 동작 코드에서 `bridge.emit(src, type, **칸)` 한 줄로 내게 해 주세요. `src` 별로 `seq` 를 1 부터 1 씩 올립니다. 같은 사건을 두 번 내지 않습니다.
- 상태(S1 ~ S3)는 같은 내용이어도 1 초마다 다시 냅니다 (시스템 모니터가 3 초 안 오면 끊김으로 봅니다). 바뀔 때는 바로 냅니다. 너무 잦으면 10 Hz 로 묶어도 됩니다.
- ROS 콜백 안에서 물리 스텝이나 USD 를 직접 만지지 마세요. 기존 셀처럼 명령을 큐에 넣고 시뮬레이션 루프에서 처리합니다.

**2. 처분(S7)을 쓰는 방법 바꾸기**

- 지금 `line.unit_result(i)` 는 `DEMO_UNITS` 정답으로 처분을 채웁니다. ROS 를 켜면 **S7 이 온 뒤에만** 처분이 정해지게 바꿔 주세요.
- 픽업 준비(05)가 끝났는데 S7 이 아직 없으면 로봇 A 는 그 패널을 집지 않고 기다립니다 (S3 `robots.A.state` = `wait`, `task` = `판정 기다림`). 정답으로 대신 채우지 마세요. 처분을 정하는 것은 시스템 모니터입니다.
- `--self-disposition` 옵션: 시스템 모니터 없이 시험할 때만, S7 대신 정답(`LABEL_TO_DISPOSITION`)을 씁니다.
- S7 의 panel_id 가 지금 셀에 없는 패널이면 버립니다 (늦게 켜서 받은 옛 판정).

**3. ⑥ 패널 사진**

- AOI 사진은 1280 × 960 rgb8 + 32FC1 깊이, 약 0.14 mm/px 입니다 (약속 "팀이 정해 줘야 하는 것" 3 번). 실제 배율은 S5 `image.mm_per_px` 에 그대로 넣습니다.
- 순서: S5 → ⑥ → S8 → S4 `aoi_captured`. 깊이는 기존처럼 기본으로 싣습니다 (`--no-depth` 면 비움).
- S5 의 `roi_px`, `fiducials_px` 는 패널이 AOI 정지 위치에 **정확히** 섰을 때의 값입니다. 실제 정지 오차를 반영한 값을 주지 마세요 (그 보정은 비전이 피듀셜로 합니다).
- S5 의 `units`: `unit_index = row * 3 + col`, row 0 (유닛 0, 1, 2) 이 사진 아래 줄, col 0 이 왼쪽. 사진에서 USB 쪽이 위면 `usb_up: true`.

**4. 실행 옵션** (`run_scene_v4.py`)
- `--ros`: bridge 를 켭니다 (끄면 지금처럼 ROS 없이 돈다)
- `--self-disposition`: 위 2 번
- `--units demo | random | 0,2,0,0,1,0`: 패널 유닛 구성 (기본 demo)
- 기존 `--no-robot`, `--headless` 와 같이 쓸 수 있어야 합니다. `--no-robot` 이면 S3 는 두 로봇을 `idle` 로 내고, 로봇 사건 대신 "치운 것으로" 처리한 결과를 `unit_placed` 등으로 내지 **않습니다** (가짜 사건을 만들지 않음)

### 파일 나누기 (두 PC 가 동시에 작업할 때)

| 라인·AMR PC | 로봇 PC |
| --- | --- |
| `smt_ros_bridge.py` 의 뼈대, S1 S2 S5 S8 ⑥, S4 의 line·amr 사건, S7 ⑰ 구독, S11 S12 | S3, S4 의 robot 사건 (`bridge.emit('robot', ...)` 을 로봇 코드에서 부름), ⑰ 에 로봇 정지 |
| bridge 에 `robot_state_provider` 같은 연결 지점을 두고 로봇 PC 가 채운다 | 그 연결 지점에 로봇 상태를 넘기는 함수 하나만 등록. bridge 파일 자체는 고치지 않는다 |

### 시험 (반드시 이 PC 안에서만)

```bash
export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST     # 팀 망 130 에서 시험하지 마세요 (다른 PC 의 로봇이 받습니다)
```
1. `python3 smt_ros/smt_contract.py` → `결과: PASS` (파일이 그대로인지)
2. Isaac 을 `--ros --self-disposition` 으로 켜고, 다른 터미널에서 `ros2 service call /smt/spawn_panel std_srvs/srv/Trigger` 를 패널 수만큼 부른 뒤
   `python3 smt_ros/smt_contract_check.py --duration 120 --expect S1,S2,S3,S4,S5,S8,S11,S12` → `결과: PASS`
   - 데모 패널 1 장이면 사건이 이 순서로 나와야 합니다: panel_spawned → aoi_captured → panel_handed → pick_ready → unit_picked / unit_placed × 6 (OK 4 장 먼저) → frame_scrapped → frame_removed → tripler_fixed → board_taken / insert_attempt × 3 → assembly_done (pass) → assembly_placed
   - 한 사이클 끝 상태(S2, S3): AMR 완제품 1 (`asm-1`), OK 버퍼 1, AMR NG 1, AMR REPAIR 1, `scrap_count` 1, 빈 Tripler 1
3. `--ros` 만 (자체 처분 없이) 켜고 S11 을 부르면: 로봇 A 가 `판정 기다림` 에서 멈춰 있는지. 이때 다른 터미널에서 `python3 smt_ros/smt_contract.py --example /smt/panel/disposition` 의 JSON 을 panel_id 만 바꿔 S7 로 보내면 (`ros2 topic pub --once --qos-durability transient_local /smt/panel/disposition std_msgs/msg/String "{data: '...'}"`) 그 처분대로 분류하는지 (예시는 유닛 3 이 REPAIR)
4. 긴급 정지: `ros2 topic pub --once --qos-durability transient_local --qos-reliability reliable /cell/estop_state std_msgs/msg/Bool "{data: true}"` → S11 이 `긴급 정지 중` 으로 거절, S3 두 로봇 `estop`, 3 초 동안 상태가 그대로. false 로 보내면 이어서 끝까지 돈다
5. S12: 트레이가 비어 있으면 거절 이유가 오고, 무언가 실려 있으면 두 팔이 물러난 뒤 `ship_requested(manual)` → `amr_departed` → ... → `amr_docked`
6. 예전 셀 `run_scene.py --headless --test` 가 여전히 PASS

`smt_ros/smt_fake_isaac.py` 는 같은 약속으로 만든 물리 없는 가짜 셀입니다. 사건 순서나 JSON 이 헷갈리면 이 파일이 내는 것과 비교하세요 (`python3 smt_fake_isaac.py --self-disposition --auto 1` + 검사기 `-v`).

### 지켜 주세요

- `pcb_interfaces` 와 `smt_contract.py` 는 고치지 않습니다.
- 씬, 배치, 로봇 동작 순서는 바꾸지 않습니다. 사건을 내기 위해 동작 코드에 `emit` 한 줄을 넣는 것은 괜찮습니다.
- 확인하지 못한 것은 "확인 안 함" 으로 따로 적어 주세요.

### 끝나면 보고할 것

- 만들거나 고친 파일 목록
- 실행 명령 (`--ros`, `--self-disposition` 포함)
- `smt_contract_check.py` 결과 전체 (토픽별 개수, 사건 목록, PASS / FAIL)
- 약속 "팀이 정해 줘야 하는 것" 1 ~ 4 번에 대한 답: 유닛 순서(사진에서 어느 쪽이 0 번인지), 포켓 번호 순서, AOI 사진 크기와 mm/px, Tripler 보충 방법
- 약속에 없어서 더한 칸, 약속 변경 요청
