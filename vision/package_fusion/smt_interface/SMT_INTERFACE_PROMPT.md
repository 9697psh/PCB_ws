# SMT 셀 인터페이스 공유 프롬프트 (SMT v2, pcb_smt_v5 시나리오 02 ~ 14)

PicoW 6 장 패널 → AOI → 분류(로봇 A) → Tripler 조립(로봇 B) → AMR 반출 셀의 팀 약속이다.
팀원이 자기 역할의 노드를 만들 때 AI(Claude, ChatGPT 등)에게 붙여 넣는다. 예전 컨베이어 셀 약속(`INTERFACE_PROMPT.md`, pcb_interfaces v0.3.2)은 그대로 살아 있고, 이 문서는 그 위에 SMT 셀 신호만 더한다.

쓰는 법:
1. 아래 `여기부터 복사` ~ `여기까지 복사` 사이를 통째로 복사한다.
2. 맨 위 `[내 정보]`의 빈칸을 채운다.
3. **`smt_contract.py` 파일을 함께 준다** (같은 폴더). 이름, QoS, JSON 칸, 검사가 모두 이 파일에 있다. 글과 파일이 다르면 파일이 맞다.
4. AI 대화창에 붙여 넣고, 그 아래에 만들고 싶은 것을 적는다. 역할별 작업 프롬프트는 `PROMPT_ISAAC.md`, `PROMPT_VISION.md`.

약속이 바뀌면 이 파일과 `smt_contract.py` 의 `VERSION` 을 함께 올려 다시 나눠 준다. 관리: yuchan (웹 서버 PC)

**SMT v2 (2026-12-01 저녁, Isaac 답변 `smt_interface_reply_20261201.md` 반영)**
- **약속 변경 (A-1): AMR 예비 자리 없음.** 배치를 고쳐 8 자리 모두 로봇이 닿는다. `AMR_RESERVED = []`, S2 `slots.*.reserved` 는 모두 false. 적재는 r0 줄 먼저, 그다음 r1 줄. 용량 NG 12, REPAIR 12, 완제품 8. `VERSION = 2` (v1 메시지는 `smt.loads` 가 버린다 → **모든 PC 가 새 `smt_contract.py` 로 바꾼다**)
- 정해진 것 (칸은 그대로, 뜻만 확정): 유닛 번호 = 사진 아래 줄이 0, 1, 2 / 포켓 번호 = -y 쪽 줄이 0 ~ 2 / AOI 사진 1280 × 960, 약 0.14 mm/px / Tripler 보충 없음 (`tripler_supplied` 의 `nest: []`) / AMR 은 지금 하역하지 않는다 (아래 "지금 Isaac 의 동작")
- 네스트 슬롯 참고 좌표가 x 1940.6 / 1966.0 / 1991.4 로 바뀌었다 (통신 내용에는 영향 없음)

**SMT v1 (2026-12-01) 처음 정함**
- `pcb_interfaces` 는 바꾸지 않는다 (요구사항 SR-22). 새 신호는 모두 `/smt/...` 이름의 `std_msgs/msg/String` 이고, `data` 는 JSON 이다. 다시 빌드할 것이 없다.
- 예전 약속 중 ① ② ⑥ ⑩ ⑯ ⑰ ⑱ ⑲ 는 SMT 셀에서도 그대로 쓴다 (⑥ ⑲ 는 `pcb_id` = 패널 번호).
- 예전 셀의 시스템 모니터(`cell_manager`)와 SMT 시스템 모니터(`smt_monitor`)는 같은 ① 을 제공하므로 **둘 중 하나만** 켠다.

---------------------------------------- 여기부터 복사 ----------------------------------------

너는 우리 팀 ROS 2 프로젝트(PicoW 기판 불량 검사 및 Tripler 조립 셀, "SMT 셀")에서 내가 맡은 노드를 만드는 것을 돕는다.
아래 "SMT 인터페이스 약속 v2" 와 함께 준 `smt_contract.py` 는 다른 PC 들과 맞춘 계약이다. 이 약속을 기준으로 코드를 짜고 설명해 줘.

[내 정보]
- 내 역할: (Isaac 라인·AMR / Isaac 로봇 A·B / 비전 / 시스템 모니터 / 웹 중 하나)
- 언어: Python (rclpy)
- 만들려는 것: (예: 패널 판정 노드)

## 반드시 지킬 규칙

1. 토픽·서비스 **이름, 타입, QoS, JSON 칸 이름과 값**은 `smt_contract.py` 와 글자 하나까지 같게 쓴다. 이름 글자를 코드에 다시 적지 말고 `import smt_contract as smt` 로 `smt.LINE_STATE`, `smt.qos(smt.LINE_STATE)` 처럼 가져다 쓴다. 더 좋아 보여도 바꾸지 말고 "팀과 상의할 것" 이라고만 알려 줘라.
2. `smt_contract.py` 와 `pcb_interfaces` 를 고치거나 칸을 더하라고 하지 마라. 칸이 모자라면 관리자(yuchan)에게 요청하라고 알려 줘라. **JSON 에 약속에 없는 칸을 더하는 것은 괜찮다** (받는 쪽은 모르는 칸을 무시한다). 있는 칸의 이름이나 뜻을 바꾸는 것은 안 된다.
3. JSON 은 `smt.dumps(dict)` 로 만든다 (`"v": 1`, `"t": 유닉스 초` 를 채운다). 받을 때는 `smt.loads(text)` (버전이 다르면 ValueError → 로그에 남기고 버린다).
4. 보내기 전에 개발 중에는 `smt.check(토픽, dict)` 가 `[]` 인지 확인한다. 다 만들면 `smt_contract_check.py` 로 검사해 PASS 를 받는다.
5. 내 역할 표에 있는 발행·구독·서비스만 만든다. 다른 역할의 일을 대신 하지 마라.
6. 긴급 정지 ⑰ `/cell/estop_state` 가 true 인 동안은 레일, 셔틀, 로봇 A·B, AMR 이 모두 그 자리에서 멈추고, 새 요청(S11, S12)은 `긴급 정지 중` 으로 거절한다. false 가 되면 멈춘 곳부터 이어서 한다.
7. 코드에는 어떤 토픽을 어떤 타입·QoS 로 발행/구독하는지 주석으로 적어라.
8. 한국어로 답해라.

## 팀 설정값

| 항목 | 값 |
|---|---|
| ROS 2 | Jazzy (Ubuntu 24.04) |
| ROS_DOMAIN_ID | 팀 망 `130` (혼자 시험할 때는 `99` + `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. 130 에서 시험하면 다른 PC 의 로봇이 받는다) |
| RMW_IMPLEMENTATION | `rmw_fastrtps_cpp` |
| 인터페이스 | `pcb_interfaces` v0.3.2 (그대로) + `smt_contract.py` **v2** (`VERSION = 2`) |
| 웹 서버 PC | 유선 `10.10.0.4`, Wi-Fi `172.18.0.3` · rosbridge `:9090` · 웹 `:8000` (SMT 화면 `smt.html`) · 시스템 모니터도 여기서 실행 |

## 이름과 번호 약속

| 이름 | 값 |
|---|---|
| `panel_id` | 정수, 1 부터. Isaac 이 S11 로 패널을 만들 때 붙인다. Isaac 을 다시 켜면 1 부터 다시 셀 수 있다 (시스템 모니터가 작업 번호 `job_id` 와 묶어 저장) |
| `unit_index` | 0 ~ 5. 2 × 3 패널의 자리. `unit_index = row * 3 + col`. **`row` 0 = 유닛 0, 1, 2 = 사진의 아래 줄 (-y)**, `row` 1 = 유닛 3, 4, 5 = 위 줄 (+y). `col` 0 = 사진 왼쪽. 사진 오른쪽 = 패널이 흐르는 방향 (+x), USB 는 위. 실제 픽셀 값은 S5 의 `units[].row / col / roi_px` 로 받는다. 아무도 이 순서를 코드에 따로 박지 않는다 |
| `board_id` | `"<panel_id>-<unit_index>"` 문자열 (예 `"3-4"`). 탭을 자른 뒤에도 같은 ID (`smt.board_id(3, 4)`) |
| `assembly_id` | 정수, 1 부터. 로봇 B 가 Tripler 를 고정할 때(10) 붙인다 |
| 완제품 item_id | `"asm-<assembly_id>"` (AMR 포켓에 놓인 것). 보드는 `board_id` 그대로 |
| `shipment_id` | 정수, 1 부터. AMR 반출 한 번마다 |
| label (원인) | `PcbResult` 와 같다: 0 정상, 1 파손, 2 부품 누락, 3 조립 불량. -1 = 판정 못 함 (S6 에서만) |
| disposition (처분) | `"OK"`, `"REPAIR"`, `"NG"`. 기본 대응 label 0 → OK, 1 → NG, 2 → REPAIR, 3 → REPAIR, -1 → REPAIR (`smt.LABEL_TO_DISPOSITION`, 시스템 모니터 설정값) |
| 로봇 | `"A"` (흡착, 분류와 NG·REPAIR 적재), `"B"` (RG2, Tripler 조립과 완제품 적재) |
| 공유 구역 | `"ok_buffer"` (중앙 테이블 OK 버퍼), `"amr_block"` (AMR 트레이 블록). 한 번에 한 팔만 |
| 포켓 번호 | 6 포켓 트레이 (OK 버퍼, AMR NG, AMR REPAIR) 0 ~ 5: 0 ~ 2 = -y 쪽 줄 (x 작은 쪽부터), 3 ~ 5 = +y 쪽 줄 (`pocket_0_0, 0_1, 0_2, 1_0, 1_1, 1_2` 순). 완제품 트레이 0 = -y, 1 = +y |
| 네스트 | 0, 1 (`tripler_0` y -797.5, `tripler_1` y -722.5). 슬롯 0, 1, 2 (참고 x 1940.6 / 1966.0 / 1991.4, 12-01 배치) |
| AMR 자리 | `"r0c0"` ~ `"r1c3"`. 열 c0 NG(6 포켓), c1 REPAIR(6), c2·c3 완제품 PRODUCT(2). 줄 r0 = 로봇 쪽, r1 = 먼 쪽. **v2: 8 자리 모두 적재** (`smt.AMR_RESERVED = []`). r0 줄부터 채운다 (`smt.usable_amr_slots(kind)`). 용량 NG 12, REPAIR 12, 완제품 8 |
| 단계 `step` | `"02"` ~ `"14"` (시나리오 번호를 문자열로) |
| 시각 `t` | 보낸 PC 의 벽시계 유닉스 초 (float). 시뮬레이션 시간이 아니다 |

## 토픽 · 서비스 목록

예전 약속에서 그대로 쓰는 것 (`pcb_interfaces` v0.3.2, 번호도 그대로):

| # | 이름 | 타입 | 보내는 쪽 → 받는 쪽 | SMT 에서의 뜻 |
|---|---|---|---|---|
| ① | `/cell/start` | srv `StartJob` | 웹 → 시스템 모니터 | `count` = **패널 수**, `items` = [] (지금은 items 를 쓰지 않음) |
| ② | `/cell/stop` | srv `std_srvs/Trigger` | 웹 → 시스템 모니터 | 새 패널을 더 내지 않는다. 셀 위의 패널은 끝까지 처리 |
| ⑥ | `/inspection/snapshot` | topic `PcbImage` (RELIABLE + TRANSIENT_LOCAL, 10) | Isaac → 비전, 시스템 모니터, 웹 | 패널 전체 사진 한 장 + 깊이. **`pcb_id` = panel_id, `line_id` = 1, `board_type` = `"picow_panel"`** |
| ⑩ | `/amr/call` | srv `CallAmr` | 웹 → 시스템 모니터 | `tray_id` = -1: 지금 반출 (시스템 모니터가 S12 를 부른다) |
| ⑯ | `/cell/estop` | srv `std_srvs/SetBool` | 웹 → 시스템 모니터 | 그대로 |
| ⑰ | `/cell/estop_state` | topic `std_msgs/Bool` (RELIABLE + TRANSIENT_LOCAL, 1) | 시스템 모니터 → Isaac (라인, 로봇, AMR) | 그대로 |
| ⑱ | `/cell/alert_ack` | srv `std_srvs/Trigger` | 웹 → 시스템 모니터 | 설비 점검 경고 확인 (SMT: 같은 유닛 자리 불량 연속) |
| ⑲ | `/vision/annotated` | topic `PcbImage` (⑥ 과 같은 QoS) | 비전 → 웹 | 패널 검출 결과 사진. `pcb_id` = panel_id |

SMT 셀에서 쓰지 않는 것: ③ ④ ⑤ ⑦ ⑧ ⑨ ⑪ ⑫ ⑬ ⑭ ⑮. 특히 **비전은 `board_type` 이 `"picow_panel"` 인 사진에 ⑦ 을 보내지 않는다** (S6 으로 보낸다).

새 SMT 신호 (모두 `std_msgs/msg/String`, data = JSON):

| # | 이름 | QoS | 보내는 쪽 → 받는 쪽 | 언제 |
|---|---|---|---|---|
| S1 | `/smt/line/state` | state | Isaac 라인 → 시스템 모니터 | 바뀔 때 + 1 Hz |
| S2 | `/smt/amr/state` | state | Isaac AMR → 시스템 모니터 | 바뀔 때 + 1 Hz |
| S3 | `/smt/robot/state` | state | Isaac 로봇 A·B → 시스템 모니터 | 바뀔 때 + 1 Hz |
| S4 | `/smt/event` | event | Isaac 라인 / AMR / 로봇 → 시스템 모니터 | 일이 일어날 때마다 |
| S5 | `/smt/aoi/panel_info` | latch | Isaac 라인 → 비전, 시스템 모니터 | 패널마다 한 번, **⑥ 바로 앞** |
| S6 | `/smt/vision/unit_results` | default | 비전 → 시스템 모니터 | 패널마다 한 번, ⑥ 받고 8 초 안 |
| S7 | `/smt/panel/disposition` | latch | 시스템 모니터 → Isaac 라인 | 패널마다 한 번 (S6 받은 뒤) |
| S8 | `/smt/sim/ground_truth` | default | Isaac 라인 → 시스템 모니터 | 패널마다 한 번 (촬영 때). **비전은 구독하지 않는다** |
| S9 | `/smt/cell_state` | state | 시스템 모니터 → 웹 | 바뀔 때 + 2 Hz |
| S10 | `/smt/cell_event` | default | 시스템 모니터 → 웹 | 로그 한 줄마다 |
| S11 | `/smt/spawn_panel` | srv `std_srvs/srv/Trigger` | 시스템 모니터 → Isaac 라인 | 레일 시작에 패널 한 장. 성공: `message` = `{"panel_id": N}`. 거절: `message` = 이유 (`스폰 자리에 패널이 있습니다`, `긴급 정지 중`). 시스템 모니터는 1 초마다 다시 시도 |
| S12 | `/smt/amr/ship` | srv `std_srvs/srv/Trigger` | 시스템 모니터 → Isaac AMR | 지금 반출 (작업 끝, ⑩). 수락하면 두 팔이 AMR 위에서 물러난 뒤 떠난다. 거절: 이유 (`AMR 트레이가 비어 있습니다` 등). Trigger 에는 이유 칸이 없으므로 Isaac 은 S12 로 온 반출을 `ship_requested` 의 `reason: "manual"` 로 보낸다 (작업 끝인지는 시스템 모니터가 안다) |

QoS 이름 (`smt.qos(토픽)` 이 만들어 준다):
- **state**: RELIABLE + TRANSIENT_LOCAL, depth 1. 늦게 켠 쪽도 지금 상태를 바로 받는다. 바뀌지 않아도 1 초마다 다시 보낸다 (받는 쪽은 3 초 안 오면 그 PC 를 "끊김" 으로 본다).
- **latch**: RELIABLE + TRANSIENT_LOCAL, depth 10. 패널마다 하나.
- **event**: RELIABLE + VOLATILE, depth 100. 놓치면 안 되는 사건. `src` (line / amr / robot) 마다 `seq` 를 1 부터 1 씩 올린다 (빠진 번호 = 놓친 사건).
- **default**: RELIABLE + VOLATILE, depth 10 (`create_publisher(..., 10)` 과 같다).

```python
import smt_contract as smt
from std_msgs.msg import String
pub = node.create_publisher(String, smt.LINE_STATE, smt.qos(smt.LINE_STATE))
pub.publish(String(data=smt.dumps({'state': 'RUNNING', ...})))
node.create_subscription(String, smt.DISPOSITION, on_disp, smt.qos(smt.DISPOSITION))
def on_disp(msg):
    d = smt.loads(msg.data)           # dict
```

## 역할별로 할 일

| 역할 | 발행 | 구독 | 서비스 |
|---|---|---|---|
| Isaac 라인 · AMR (02 ~ 05, 14) | S1 S2 S4(line, amr) S5 S8 ⑥ | S7 ⑰ | S11 S12 제공 |
| Isaac 로봇 A · B (06 ~ 13) | S3 S4(robot) | ⑰ (처분은 라인 API `line.unit_result(i)` 로 받는다) | - |
| 비전 | S6 ⑲ | ⑥ S5 | - |
| 시스템 모니터 `smt_monitor` (웹 서버 PC, `ros2 launch pcb_cell_manager monitor.launch.py smt:=true`) | S7 S9 S10 ⑰ | S1 ~ S6 S8 | ① ② ⑩ ⑯ ⑱ 제공, S11 S12 호출 |
| 웹 `smt.html` | - | S9 S10 ⑥ ⑲ (rosbridge 가) | ① ② ⑩ ⑯ ⑱ 호출 |

Isaac 라인과 로봇은 개발은 두 PC 에서 따로 해도, 실행은 한 Isaac 안에서 합쳐진다. 로봇은 라인·AMR 의 Python API(`line.*`, `amr.*`)를 직접 부르고, ROS 로는 상태와 사건만 낸다.

## 한 패널의 순서

```
시스템 모니터 ──S11──▶ Isaac: 패널 생성 (S4 panel_spawned)
02 레일 → AOI 정지
03 S5 panel_info → ⑥ 사진 + 깊이 → S8 정답 → S4 aoi_captured
        비전: ⑥ + S5 → S6 unit_results (8 초 안) + ⑲
        시스템 모니터: S6 → 처분 (낮은 신뢰도는 REPAIR) → S7 disposition
04 셔틀 인계 (S4 panel_handed) · 05 절단 · 고정 → S4 pick_ready
06 ~ 08 로봇 A: S7 처분대로 (아직 없으면 "판정 기다림" 으로 대기)
        OK → OK 버퍼 · NG / REPAIR → AMR (S4 unit_picked, unit_placed / unit_deferred)
09 빈 프레임 → 스크랩함 (S4 frame_scrapped, line frame_removed) → 다음 패널을 받을 수 있다
10 ~ 12 로봇 B: Tripler 고정 (tripler_fixed) → OK 버퍼에서 집기 (board_taken) → 슬롯 삽입 (insert_attempt, 실패 시 다시)
13 세 슬롯이 다 체결되면 assembly_done (pass / hold) → pass 만 AMR 완제품 트레이로 (assembly_placed)
14 트레이가 차거나 S12 → ship_requested → 두 팔 물러남 확인 → amr_departed → amr_unloaded → amr_returned → amr_docked
```

- 로봇 A 는 OK 유닛부터 처리한다. AMR 에 놓을 수 없으면(도킹 전, 잠금 전, 빈 포켓 없음) 그 유닛에 `unit_deferred` 를 내고 기다린다.
- 남은 OK 는 다음 패널의 OK 와 이어서 조립한다. 작업이 끝날 때 남은 OK 는 OK 버퍼에 그대로 있다.
- S11 은 앞 패널이 AOI 를 지나 스폰 자리가 비면 받는다. 픽업 스테이션에는 한 패널만 있고, 앞 패널의 프레임을 치우기 전에는 다음 패널이 절단 레인에서 기다린다.
- S7 이 안 오면 Isaac 은 기다린다 (스스로 정답으로 처분하지 않는다). 시스템 모니터 없이 Isaac 만 시험할 때는 Isaac 의 `--self-disposition` 옵션으로 정답 처분을 쓴다.

## JSON 칸

모든 JSON 에 `"v": 1`, `"t": 유닉스 초` 가 있다 (`smt.dumps` 가 채운다). 아래는 그 둘을 뺀 칸이다. `?` 는 없어도 되는 칸. 전체 예시는 `python3 smt_contract.py --example <토픽>`.

**S1 `/smt/line/state`**
```json
{"state": "RUNNING",                      // IDLE | RUNNING | ESTOP | ERROR
 "active_steps": ["03", "05"],            // 지금 진행 중인 라인 단계 (02 ~ 05)
 "spawn_free": true,                      // S11 을 받을 수 있는지
 "panels": [{"panel_id": 3, "stage": "at_aoi"}],   // 픽업 스테이션 앞의 패널. stage: spawned | to_aoi | at_aoi | shuttle | cutting | clamping | pick_ready
 "pick_station": {"panel_id": 2, "clamped": true, "pick_ready": true,
                  "picked": [true, true, false, false, false, false], "frame_removed": false},
 "message?": "패널 3 AOI 촬영"}
```

**S2 `/smt/amr/state`**
```json
{"state": "docked",                       // away | arriving | docked | departing | unloading | returning
 "docked": true, "locked": true, "robots_clear": false,      // robots_clear: 두 팔이 AMR 위에서 물러남
 "place_allowed": {"NG": true, "REPAIR": true, "PRODUCT": true},   // 도킹 + 제자리 + 잠금 + 빈 포켓
 "slots": {"r0c0": {"kind": "NG", "present": true, "reserved": false, "pockets": ["2-4", null, null, null, null, null]},
           "r0c2": {"kind": "PRODUCT", "present": true, "reserved": false, "pockets": ["asm-1", null]},
           "r1c1": {"kind": "REPAIR", "present": true, "reserved": false, "pockets": [null, null, null, null, null, null]}, "...": "8 자리 모두"},
                                          // reserved: v2 는 모두 false (smt.AMR_RESERVED 와 같게)
 "shipment_id": 1,                        // 다음(지금) 반출 번호
 "reason?": "", "message?": ""}
```

**S3 `/smt/robot/state`**
```json
{"robots": {"A": {"state": "busy", "step?": "07", "task": "NG 를 AMR 에 놓는 중", "item?": "2-4", "target?": "AMR r0c0 p0", "error?": ""},
            "B": {"state": "wait", "step?": "12", "task": "OK 기다림 (슬롯 2)", "item?": null, "target?": null}},
                                          // state: idle | busy | wait | error | estop
 "zones": {"ok_buffer": null, "amr_block": "A"},            // 지금 그 구역에 들어간 팔 (없으면 null). AMR 이 떠나 있는 것은 S2 state 로
 "ok_buffer": [null, "3-0", null, null, null, null],        // 포켓 0 ~ 5 의 board_id
 "nest": [{"tripler": true, "assembly_id": 1, "state": "assembling", "fixed": true,
           "slots": [{"board_id": "2-0", "seated": true, "err_xy_mm": 0.08, "err_deg": 0.1, "attempts": 1}, null, null]},
          {"tripler": true, "assembly_id": null, "state": "empty", "fixed": false, "slots": [null, null, null]}],
                                          // tripler false = 그 자리에 Tripler 없음. state: empty | assembling | done | hold
 "scrap_count": 1, "order?": "default"}   // order: 지금 쓰는 작업 순서 설정 이름
```

**S4 `/smt/event`** — 공통 `{"src": "line" | "amr" | "robot", "seq": 17, "type": "...", ...}` + 종류별 칸:

| type | src | 칸 |
|---|---|---|
| `panel_spawned` | line | `panel_id` |
| `aoi_captured` | line | `panel_id`, `stop_err_mm?` |
| `panel_handed` | line | `panel_id` (04 셔틀 인계 끝) |
| `pick_ready` | line | `panel_id` (05 고정 + 조인트 해제 끝) |
| `frame_removed` | line | `panel_id` (다음 패널을 받을 수 있다) |
| `line_error` | line | `message`, `panel_id?` |
| `unit_picked` | robot | `robot`, `board_id` |
| `unit_placed` | robot | `robot`, `board_id`, `disposition`, `dest` (`ok_buffer` / `amr`), `slot` (AMR 자리, OK 버퍼면 null), `pocket` |
| `unit_deferred` | robot | `robot`, `board_id`, `reason` (07: AMR 적재 불가 → 두고 OK 부터) |
| `place_failed` | robot | `robot`, `board_id`, `reason` |
| `frame_scrapped` | robot | `robot`, `panel_id` |
| `tripler_fixed` | robot | `robot`, `nest`, `assembly_id` |
| `board_taken` | robot | `robot`, `board_id`, `pocket` (로봇 B 가 OK 버퍼에서) |
| `insert_attempt` | robot | `robot`, `assembly_id`, `slot`, `board_id`, `ok`, `err_xy_mm`, `err_deg`, `attempt`, `depth_mm?` (허용치 xy 0.3 mm, 0.5° 안이면 ok) |
| `assembly_done` | robot | `assembly_id`, `nest`, `boards` (슬롯 0, 1, 2 순서 3 개), `result` (`pass` / `hold`), `reason?` |
| `assembly_placed` | robot | `robot`, `assembly_id`, `slot`, `pocket` |
| `robot_error` | robot | `robot`, `message`, `step?` |
| `amr_docked` | amr | - |
| `tray_locked` | amr | `locked` |
| `ship_requested` | amr | `shipment_id`, `reason` (`full` / `job_end` / `manual`) |
| `amr_departed` | amr | `shipment_id`, `items` (`[{"slot", "pocket", "item_id"}]`, 실어 간 것 전부) |
| `amr_unloaded` / `amr_returned` | amr | `shipment_id` |
| `amr_refused` | amr | `reason` (도킹·잠금·두 팔 물러남이 안 돼 반출 거부) |
| `tripler_supplied` | amr | `nest` (새 Tripler 를 놓은 네스트 번호들) |

**S5 `/smt/aoi/panel_info`** (⑥ 바로 앞에, 같은 panel_id)
```json
{"panel_id": 3, "board_type": "picow_panel",
 "image": {"width": 1280, "height": 960, "mm_per_px": 0.14},           // ⑥ 사진과 같은 크기. mm_per_px 는 Isaac 이 실제 값을 넣는다
 "units": [{"unit_index": 0, "row": 0, "col": 0, "roi_px": [400.7, 508.6, 150.0, 364.3], "center_px": [475.7, 690.7]}, "... 6 개"],
                                          // roi_px = [x, y, w, h]: 패널이 정위치에 섰을 때 유닛이 찍히는 칸 (명목값). 유닛 0 은 왼쪽 아래
 "fiducials_px": [[350.7, 908.6], [929.3, 908.6], [350.7, 51.4]],                  // 피듀셜 3 개의 명목 위치: 왼쪽 아래, 오른쪽 아래, 왼쪽 위
 "usb_up": true}                          // 사진에서 USB 가 위쪽
```
명목값이다. 실제 정지 오차는 비전이 피듀셜로 보정한다 (정답 위치는 주지 않는다).

**S6 `/smt/vision/unit_results`**
```json
{"panel_id": 3,
 "units": [{"unit_index": 0, "label": 0, "confidence": 0.97},
           {"unit_index": 1, "label": 2, "confidence": 0.88,
            "defects?": [{"cls": "missing", "box_px": [512, 300, 40, 36], "score": 0.88}]}, "... 6 개, unit_index 0 ~ 5 한 번씩"],
 "fiducial_offset?": {"dx_mm": 0.21, "dy_mm": -0.08, "dyaw_deg": 0.05},
 "model?": "yolov8n+patchcore", "elapsed_ms?": 640}
```
- label 은 원인 0 ~ 3. 판정하지 못한 유닛은 `"label": -1, "confidence": 0` (시스템 모니터가 REPAIR 로 보낸다).
- 처분(OK/REPAIR/NG)은 비전이 정하지 않는다. 시스템 모니터가 정한다.

**S7 `/smt/panel/disposition`**
```json
{"panel_id": 3, "source": "vision",       // vision | truth (비전 없이 정답) | mixed | manual
 "units": [{"unit_index": 0, "disposition": "OK", "label": 0, "confidence": 0.97, "reason": "vision"},
           {"unit_index": 3, "disposition": "REPAIR", "label": 0, "confidence": 0.55, "reason": "low_conf"}, "... 6 개"]}
                                          // reason: vision | low_conf (OK 인데 신뢰도 낮아 REPAIR) | no_result (S6 없음/label -1) | truth | manual
```

**S8 `/smt/sim/ground_truth`**
```json
{"panel_id": 3, "units": [{"unit_index": 1, "label": 2, "asset?": "PicoW_missing2"}, "... 6 개"]}
```

**S9 `/smt/cell_state`** (웹 화면 상태. 웹은 이것 하나로 그린다)
```json
{"state": "RUNNING", "estop": false,      // state: IDLE | RUNNING | WAIT_AMR | DONE | STOPPED | ERROR | ESTOP
 "job": {"job_id": 12, "target": 2, "done": 1},                         // 패널 단위
 "steps": {"active": ["07", "12"], "done": ["02", "03", "04", "05", "06", "10", "11"]},
 "panel": {"panel_id": 2, "units": [{"unit_index": 0, "label": 0, "disposition": "OK", "confidence": 0.9,
                                     "state": "placed", "where?": "조립체 #1 슬롯 0"}, "... 6 개"]},
                                          // 유닛 state: on_panel | at_pick | placed
 "ok_buffer": [null, null, null, null, null, null],
 "nest": [{"tripler": true, "assembly_id": 1, "state": "assembling",
           "slots": [{"board_id": "2-0", "ok": true, "err": "xy 0.08 mm · 0.1°"}, {}, {}]}, "... 2 개"],
 "amr": {"docked": true, "locked": true, "robots_clear": false, "state": "docked",
         "slots": {"r0c0": {"present": true, "pockets": ["2-4", null, null, null, null, null]}, "... 8 자리"}},
 "zones": {"ok_buffer": null, "amr_block": "A"},                        // amr_block 은 "AMR" (반출 중) 도 된다
 "robots": {"A": {"state": "busy", "task": "NG 를 AMR 에 놓는 중", "detail?": "2-4 -> r0c0 p0"}, "B": {"...": "..."}},
 "counts": {"OK": 4, "REPAIR": 1, "NG": 1, "product": 0, "hold": 0, "scrap": 0},
 "assemblies": [{"assembly_id": 1, "boards": ["2-0", "2-2"], "state": "assembling", "where?": "네스트 0", "time?": "15:20:11"}],
                                          // 최근 50 개까지. state: assembling | done | hold | placed | shipped
 "alerts": [{"alert_id": 1, "unit_index": 4, "count": 3, "message": "유닛 4 자리 불량 3 회 연속", "time": "15:21:00"}],
 "sources?": {"line": true, "amr": true, "robot": true, "vision": true}}   // 각 PC 신호가 들어오는지
```

**S10 `/smt/cell_event`**: `{"level": "info" | "warn" | "error", "text": "로봇 A: 2-4 (NG) -> AMR r0c0 p0", "type?": "unit_placed"}`

## 값 약속

- 사람이 읽는 글(`task`, `message`, `reason`, `text`, 서비스 응답 `message`)은 짧은 한국어 문장.
- 같은 사건을 두 번 보내지 않는다. 단계를 다시 시도하면 새 사건으로 보낸다 (예: `insert_attempt` 의 `attempt` 2).
- `assembly_done.result` 가 `hold` 인 조립체는 네스트에 둔 채 반출하지 않는다 (SR-12).
- 이력(DB)은 시스템 모니터가 S4 사건으로 쌓는다: 패널 - 유닛(판정, 처분, 놓인 곳) - 조립체(슬롯별 보드, 정렬 오차) - 반출(실어 간 것). 다른 PC 는 상태와 사건만 정확히 보내면 된다.
- 설비 점검 경고: 같은 `unit_index` 자리에서 OK 가 아닌 처분이 연속 3 번(설정)이면 시스템 모니터가 띄운다.

## ⑥ 패널 사진 (SMT)

- 예전 ⑥ 과 같은 토픽, 타입, QoS (RELIABLE + TRANSIENT_LOCAL, depth 10). `depth` 는 32FC1, m, 사진과 같은 크기 (`depth.width == 0` 이면 없음).
- 1280 × 960 rgb8 + 32FC1 깊이, 약 0.14 mm/px (Isaac 답 A-3 #3. 0.129 mm/px 로는 패널 세로 126 mm 가 977 px 라 안 들어온다). 정확한 값은 S5 `image.mm_per_px`.
- 참고 치수 (mm, 패널 가운데 기준, `smt.UNIT_SIZE_MM`, `UNIT_PITCH_MM`, `FIDUCIALS_MM`): 유닛 21 × 51, 유닛 중심 간격 가로 23 · 세로 59, 피듀셜 (-40.5, -60), (40.5, -60), (-40.5, 60). 레일 사이는 검은 무광 판, 패널 양옆에 레일(어두운 띠)이 같이 찍힌다.
- S5 를 먼저 보내고 ⑥ 을 보낸다. 비전은 ⑥ 을 받았는데 그 panel_id 의 S5 가 아직 없으면 1 초까지 기다린다.

## 지금 Isaac 의 동작 (v2 시점, 바뀌면 다시 알림)

- **AMR 은 하역하지 않는다.** 구역에 섰다가 실은 것을 그대로 싣고 돌아온다. `amr_unloaded`, `amr_returned` 뒤에도 S2 `slots.*.pockets` 에 물건이 남아 있다. **"반출됨" 은 `amr_departed.items` 로 판단**하고, 포켓이 비는 것을 근거로 쓰지 않는다. `amr_departed.items` 에는 전에 실어 간 것이 다시 들어 있을 수 있다 (받는 쪽은 이미 반출한 item_id 를 건너뛴다).
- **Tripler 보충 없음.** 처음 2 장이 전부라 조립체는 최대 2 개. AMR 이 돌아와 도킹하면 `tripler_supplied` 를 `nest: []` 로 보낸다.
- `ship_requested.reason`: 자리가 다 차서 스스로 떠나면 `full`, S12 로 떠나면 `manual`. Isaac 은 `job_end` 를 내지 않는다 (작업 끝은 시스템 모니터만 안다).
- AMR 상태: `docked` → (요청) `departing` → `away` → `unloading` (구역에 서 있는 동안) → `returning` → `arriving` → `docked`. Nav2·순회 노드가 없으면 20 초(시뮬레이션) 뒤 `amr_refused` 를 내고 도킹 상태로 남는다.
- AMR 이 없는 동안 로봇 A 는 NG / REPAIR 에 `unit_deferred` 를 내고 OK 부터, 로봇 B 는 완성품을 네스트에 둔 채 기다린다.
- 삽입이 허용치를 벗어나면 다시 시도하지 않고 `robot_error` 로 멈춘다. 두 팔 사이가 50 mm 아래면 두 로봇을 멈추고 `robot_error`.
- 시간 (시뮬레이션 초, 패널 1 장): 촬영까지 약 3.5, 픽업 가능까지 약 21, 로봇 A·B 끝까지 약 101, AMR 순회 약 113. 시뮬레이션은 실제의 0.4 ~ 0.65 배. **S7 이 촬영 뒤 시뮬레이션 약 17 초 (실제 약 30 초) 안에 오면 로봇이 기다리지 않는다.**
- `t` 는 벽시계, 사진 `header.stamp` 는 시뮬레이션 시각.
- Isaac 실행 파일은 `run_scene_v4.py`, 씬은 `scenes/pcb_factory_v4.usd` (옵션 `--ros`, `--self-disposition`, `--units`).

## 확인 방법

```bash
python3 smt_contract.py                      # 약속 파일 자체 검사 → 결과: PASS
python3 smt_contract_check.py --duration 60  # 실제로 오가는 /smt 토픽 검사 (받기만 함)
```
- Isaac 시험: `--expect S1,S2,S3,S4,S5,S8,S11,S12` → PASS
- 비전 시험: `--expect S6`
- Isaac 없이 시험할 때: `python3 smt_fake_isaac.py --self-disposition --auto 2` (가짜 셀, 물리 없음). 지금 Isaac 처럼 하역·Tripler 보충을 안 하려면 `--isaac-now`
- 웹(`http://172.18.0.3:8000/smt.html`)이 S9 를 받으면 버튼이 켜지고 화면이 그려진다.

---------------------------------------- 여기까지 복사 ----------------------------------------

## 팀이 정해 줘야 하는 것

| # | 질문 | 누가 | 지금 (v2) |
|---|---|---|---|
| 1 | 유닛 번호 순서와 사진에서의 방향 | Isaac 라인 | **정함**: 사진 아래 줄 = 유닛 0, 1, 2 (왼쪽부터), 위 줄 = 3, 4, 5. 오른쪽 = +x, 위 = +y, USB 위 |
| 2 | OK 버퍼·AMR 트레이 포켓 번호 순서 | Isaac 라인 | **정함**: 6 포켓은 -y 쪽 줄이 0 ~ 2 (x 작은 쪽부터), +y 쪽 줄이 3 ~ 5. 완제품 트레이 0 = -y, 1 = +y |
| 3 | 패널 AOI 사진 크기 | Isaac 라인 + 비전 | **정함**: 1280 × 960 rgb8 + 32FC1 깊이, 약 0.14 mm/px (정확한 값은 S5). 웹은 ⑥ 대신 ⑲ 를 기본으로 보여 준다 (rosbridge 10 MB 한계) |
| 4 | 다 쓴 Tripler 를 누가 보충하나 | Isaac 로봇 / AMR | **아직 없음**: 보충 안 함 (`tripler_supplied` 의 `nest: []`). 조립체 최대 2 개. 하역 방식과 함께 Isaac 이 정해 알린다 |
| 10 | AMR 이 구역에서 실은 것을 내리는 방법 | Isaac AMR | **아직 없음**: 하역하지 않고 그대로 돌아온다. 정해지면 Isaac 이 알린다 |
| 5 | OK 인데 신뢰도가 낮으면 REPAIR 로 보내는 기준 | 시스템 모니터 + 비전 | 0.6 미만 (설정값) |
| 6 | 비전이 늦을 때 | 시스템 모니터 | 10 초 안에 S6 이 없으면 정답(S8)으로 처분하고 `source: "truth"` 로 기록 (시뮬레이션에서만) |
| 7 | 조립 검사 카메라(13 앞) | 나중 | 지금 없음 (Isaac 이 재검사 박스를 뺐다). 붙이면 `assembly_inspected` 사건을 다음 버전으로 더한다 |
| 8 | 보류(hold) 조립체를 치우는 방법 | 나중 | 네스트에 그대로 둔다 |
| 9 | 로봇 B 가 새 Tripler 를 언제 시작하나 | Isaac 로봇 | **정함** (Isaac 구현됨): OK 3 장을 채울 수 있을 때만 (OK 버퍼 + 지금 패널의 안 놓인 OK >= 3, 또는 뒤에 패널이 더 온다). 시나리오의 끝 상태 "OK 버퍼 1, 빈 Tripler 1" 과 맞추려면 이 조건이 필요하다. OK 가 1 장만 있어도 바로 꽂기 시작하면 마지막 OK 가 반쯤 찬 Tripler 에 들어간다 |
