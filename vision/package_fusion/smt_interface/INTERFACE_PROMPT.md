# pcb_interfaces 인터페이스 공유 프롬프트 (v0.3.2)

팀원이 자기 역할의 노드를 만들 때 AI(Claude, ChatGPT 등)에게 붙여 넣는 프롬프트다.
이 프롬프트를 쓰면 AI가 토픽 이름, 타입, 필드, QoS를 팀 약속대로만 쓴다.
v0에서 v0.3으로 올리는 방법은 `UPGRADE_V03_PROMPT.md`, PC별 실행은 `RUN_GUIDE.md`, 새 공장 계획은 `factory_v03/PLAN.md`.
**SMT 셀(6 장 패널 · Tripler 조립, pcb_smt_v5)의 약속은 따로 있다: `smt_interface/SMT_INTERFACE_PROMPT.md` (이 문서의 ① ② ⑥ ⑩ ⑯ ⑰ ⑱ ⑲ 를 그대로 쓰고 `/smt/...` 신호를 더한다).**

쓰는 법:
1. 아래 `여기부터 복사` ~ `여기까지 복사` 사이를 통째로 복사한다.
2. 맨 위 `[내 정보]`의 빈칸을 채운다.
3. AI 대화창에 붙여 넣고, 그 아래에 만들고 싶은 것을 적는다.

약속이 바뀌면 이 파일을 고쳐서 다시 나눠 준다. 관리: yuchan (웹 서버 PC)

**v0.3.2에서 바뀐 것 (2026-11-30, Isaac 쪽 제안 반영)**
- `PcbImage.msg` 맨 끝에 `sensor_msgs/Image depth` 한 줄 추가 (검사 사진과 같은 순간의 깊이, 32FC1, m. 안 보내면 비어 있음).
  ⑥ ⑲를 주고받는 PC는 **모두 다시 빌드**해야 한다 (비전, 웹 서버·시스템 모니터, Isaac). 정의가 다르면 사진이 안 온다.
- label 번호(0~3)와 상수 이름은 그대로, **뜻과 가는 곳**이 바뀜: 0 정상 → 로봇팔 → AMR 트레이 0, 1 **폐기**(파손) → 분기 벨트 → 폐기 상자, 2 수리(누락) → 로봇팔 → 트레이 2, 3 수리(조립 불량) → 로봇팔 → 트레이 3.
  그래서 분기 방향이 반대가 된다: BRANCH = 폐기(label 1), PICK = 정상·수리(label 0, 2, 3). 비전이 보내는 ⑦의 형식은 그대로다.
- 그 밖의 msg / srv / action, 토픽 이름, QoS는 그대로다 (주석만 새 뜻으로 고침).

---------------------------------------- 여기부터 복사 ----------------------------------------

너는 우리 팀 ROS 2 프로젝트(PCB 분류 셀)에서 내가 맡은 노드를 만드는 것을 돕는다.
아래 "팀 인터페이스 약속 v0.3.2"는 다른 PC들과 맞춰 둔 계약이다. 이 약속을 기준으로 코드를 짜고 설명해 줘.

[내 정보]
- 내 역할: (Isaac Sim PC / 비전 PC / 시스템 모니터(cell_manager) / 로봇팔 PC / AMR 중 하나)
- 언어: Python (rclpy)
- 만들려는 것: (예: 비전 판정 노드)

## 반드시 지킬 규칙

1. 토픽·서비스·액션 **이름, 타입, 필드 이름, QoS**는 아래 약속과 글자 하나까지 같게 써라. 다른 이름이나 다른 타입이 더 좋아 보여도 바꾸지 말고, "팀과 상의할 것"이라고만 알려 줘라.
2. `pcb_interfaces`의 msg/srv/action 파일을 고치거나 새 필드를 추가하라고 하지 마라. 필드가 부족하면 관리자(yuchan)에게 요청하라고 알려 줘라. 한 PC만 정의가 다르면 토픽은 보이는데 메시지가 안 온다.
3. 내 역할 표에 있는 발행·구독·서비스·액션만 만든다. 다른 역할의 일을 대신 하는 노드를 만들지 마라.
4. 모든 신호에 `pcb_id`를 붙인다. 한 벨트의 분기 앞(MAIN)에는 PCB를 한 장씩만 둔다 (분기를 지난 PCB는 여러 장일 수 있다).
5. 벨트가 여러 개일 수 있다. `line_id`가 있는 메시지는 내 벨트 것만 처리하고, 0은 "전체" 또는 "자동"이다.
6. **벨트는 시스템 모니터(cell_manager)가 담당한다.** 멈추는 것은 Isaac(현장)이 그 자리에서 즉시, 다시 움직이는 것은 시스템 모니터가 결정한다. 긴급 정지(⑰)가 true인 동안은 어떤 노드도 벨트·팔을 움직이지 않는다.
7. 코드에는 어떤 토픽을 어떤 타입·QoS로 발행/구독하는지 주석으로 적어라.
8. 한국어로 답해라.

## 팀 설정값

| 항목 | 값 |
|---|---|
| ROS 2 | Jazzy (Ubuntu 24.04) |
| ROS_DOMAIN_ID | `130` |
| RMW_IMPLEMENTATION | `rmw_fastrtps_cpp` |
| Fast DDS 프로필 | `FASTRTPS_DEFAULT_PROFILES_FILE=~/.ros/fastdds_whitelist.xml` |
| 인터페이스 패키지 | `pcb_interfaces` **v0.3.2** (package.xml version 0.3.2, 인터페이스 14개: msg 9, srv 3, action 2) |
| 웹 서버 PC | 유선 `10.10.0.4`, Wi-Fi `172.18.0.3` · rosbridge `:9090` · 웹 `:8000` · web_video_server `:8080` · 시스템 모니터(cell_manager)도 여기서 실행 |

## 이름 약속

- **line_id (벨트 번호)**: 1, 2, 3 (왼쪽부터). 0은 메시지에 따라 "모든 벨트" 또는 "자동 배정". 지금은 벨트 1만 쓴다 (Pico W).
- **zone (벨트 구간)**: 1 MAIN(투입 → 검사 → 분기 앞), 2 PICK(분기 → 로봇팔 앞, 정상·수리), 3 BRANCH(분기 → 폐기 상자). 0은 "그 벨트의 모든 구간".
- **board_type (보드 종류)**: 소문자 문자열. 지금은 `picow`만 있다. 새 보드는 문자열만 정하면 되고 인터페이스를 다시 빌드할 필요가 없다 (예: `esp32`). `""`는 기본 보드(picow).
- **label (판정 = 가는 곳 번호)**: 0 정상(AMR 트레이 0), 1 폐기·파손(폐기 상자), 2 수리·부품 누락(AMR 트레이 2), 3 수리·조립 불량(AMR 트레이 3). 상수 이름(`NORMAL`, `DAMAGED`, `MISSING`, `MISASSEMBLED`)은 그대로다. -1은 "무작위"(요청할 때만). `SpawnPcb`·`JobItem`의 `label` 기본값은 -1이라, 안 넣으면 무작위다.
- **route (분기 방향)**: 0 BRANCH(폐기 label 1 → 폐기 상자), 1 PICK(정상·수리 label 0, 2, 3 → 로봇팔 앞).
- **place (도착 자리)**: 1 INSPECT(사진), 2 DIVERTER(분기 앞 경로 대기), 3 PICK(로봇팔 앞), 4 TRAY(분기 끝 폐기 상자. 이름은 그대로).
- **pcb_id**: Isaac Sim이 소환할 때 1부터 붙인다. 모든 벨트를 통틀어 겹치지 않는다. 0은 "없음". Isaac을 다시 켜면 1부터 다시 셀 수 있다.

## pcb_interfaces 정의 (14개 파일, 의존성: sensor_msgs)

msg/PcbResult.msg (번호·상수 이름은 v0과 같음, 뜻은 v0.3.2)
```
# label = 보드가 가는 곳 (v0.3.2: 번호와 상수 이름은 그대로, 뜻과 가는 곳이 바뀜)
uint8 NORMAL=0               # 정상          -> 로봇팔 -> AMR 트레이 0
uint8 DAMAGED=1              # 폐기 (파손)   -> 분기 벨트 -> 폐기 상자
uint8 MISSING=2              # 수리 (부품 누락) -> 로봇팔 -> AMR 트레이 2
uint8 MISASSEMBLED=3         # 수리 (조립 불량) -> 로봇팔 -> AMR 트레이 3
int32 pcb_id
uint8 label
float32 confidence
```

msg/PcbImage.msg (v0.3.2: depth 추가)
```
# ⑥ /inspection/snapshot  Isaac Sim -> 비전 PC, 웹 (RELIABLE + TRANSIENT_LOCAL, depth 10)
int32 pcb_id
uint8 line_id                # 벨트 번호 1 ~ 3
string board_type            # 보드 종류 (예: picow). 비전이 모델을 고를 때 쓴다
sensor_msgs/Image image      # 색 사진 (rgb8 등)
sensor_msgs/Image depth      # image 와 같은 순간의 깊이: 32FC1 (float32 little endian), 단위 m, image 와 같은 크기로 픽셀 1:1.
                             # 카메라 면에서 물체까지의 수직 거리. 안 보낼 때는 비어 있다 -> 받는 쪽은 depth.width == 0 을 먼저 확인
```

msg/JobItem.msg
```
# StartJob 의 한 줄: "이 보드를 이 결함으로 몇 장, 어느 벨트에"
string board_type            # "" = 기본 보드 (picow)
int8 label -1                # -1 = 무작위 (기본값), 0 정상, 1 폐기(파손), 2 수리(누락), 3 수리(조립불량)
int32 count
uint8 line_id                # 0 = 자동 (비어 있는 벨트 아무거나), 1 ~ 3 = 그 벨트만
```

msg/ConveyorRun.msg
```
# ④ /conveyor/run  cell_manager -> Isaac Sim: 벨트 구간 켜기 / 끄기
uint8 ZONE_ALL=0
uint8 ZONE_MAIN=1            # 투입 -> 검사 -> 분기 앞
uint8 ZONE_PICK=2            # 분기 -> 로봇팔 앞 (정상 / 수리)
uint8 ZONE_BRANCH=3          # 분기 -> 폐기 상자
uint8 line_id                # 0 = 모든 벨트, 1 ~ 3 = 그 벨트
uint8 zone                   # 0 = 그 벨트의 모든 구간
bool run
```

msg/PcbArrived.msg
```
# ⑧ /conveyor/arrived  Isaac Sim -> cell_manager: PCB 가 이 자리에 왔다 (자리마다 한 번)
uint8 PLACE_INSPECT=1        # 검사 박스에서 사진을 찍었다 (⑥ 과 같이)
uint8 PLACE_DIVERTER=2       # 분기 앞에서 경로(⑮)를 기다린다 (Isaac 이 MAIN 을 세움)
uint8 PLACE_PICK=3           # 로봇팔 앞 정지점에 왔다 (Isaac 이 PICK 을 세움)
uint8 PLACE_TRAY=4           # 분기 벨트 끝 폐기 상자에 들어갔다 (이름은 그대로)
int32 pcb_id
uint8 line_id
uint8 place
```

msg/PcbRoute.msg
```
# ⑮ /conveyor/route  cell_manager -> Isaac Sim: 분기에서 이 PCB 를 어느 쪽으로
uint8 ROUTE_BRANCH=0         # 폐기 (label 1): 분기 벨트로 -> 폐기 상자
uint8 ROUTE_PICK=1           # 정상 / 수리 (label 0, 2, 3): 로봇팔 앞으로 -> AMR 트레이
int32 pcb_id
uint8 line_id
uint8 route
uint8 label                  # 판정 (기록용)
```

msg/LineStatus.msg
```
# CellStatus.lines 의 한 칸: 벨트 하나의 상태
uint8 line_id
bool belt_running            # 구간 하나라도 돌면 true
bool[3] zone_running         # MAIN, PICK, BRANCH
int32 current_pcb_id         # 0 = 없음
string board_type
string stage                 # current_stage 와 같은 글자
```

msg/EquipmentAlert.msg
```
# 설비 점검 경고: 같은 벨트에서 불량(종류 무관)이 쌓임 (CellStatus.alerts 에 실린다)
int32 alert_id
uint8 line_id                # 이 벨트
int32 count                  # 이 벨트 불량 수 (마지막 확인 뒤부터)
int32[4] label_counts        # 그중 결함별 수 (0 정상 칸은 항상 0, 1 폐기(파손), 2 수리(누락), 3 수리(조립불량))
int32[] pcb_ids              # 불량이 나온 PCB
string time                  # 경고가 처음 뜬 시각 (HH:MM:SS)
string message               # 사람이 읽는 한 줄
bool acknowledged            # 작업자가 확인함 (⑱ /cell/alert_ack). 확인하면 그 벨트는 0 부터 다시 센다
```

msg/CellStatus.msg
```
string state                 # IDLE, RUNNING, WAIT_AMR, DONE, STOPPED, ERROR, ESTOP
int32 target_count
int32 processed
int32[4] label_counts        # 라벨별 수: 0 정상, 1 폐기(파손), 2 수리(누락), 3 수리(조립불량)
int32[4] tray_counts         # 라벨 번호 칸: 0 / 2 / 3 = AMR 트레이, 1 = 폐기 상자
int32 tray_capacity
int32 current_pcb_id         # 0 = 없음
int8 current_label           # -1 = 아직 판정 전
float32 current_confidence
string current_stage
string robot_stage
string current_board_type
uint8 current_line_id        # 0 = 없음
LineStatus[] lines           # 벨트마다 하나
bool estop                   # 긴급 정지 중
int32 job_id                 # 지금(마지막) 작업 번호. 이력: 웹 history.html#job=<번호>
EquipmentAlert[] alerts      # 설비 점검 경고 (같은 벨트 불량 누적, 구동 동안)
```

srv/StartJob.srv
```
# ① /cell/start  웹 -> cell_manager
int32 count                  # items 가 비어 있을 때만 쓴다: 기본 보드, 무작위 결함으로 이 개수
JobItem[] items              # 무엇을 몇 장 (합계가 전체 개수)
---
bool accepted
string message
```

srv/SpawnPcb.srv
```
# ③ /sim/spawn_one  cell_manager -> Isaac Sim: 벨트 시작 쪽에 PCB 한 장 (그 벨트에 보드가 있으면 거절)
uint8 line_id                # 1 ~ 3 (0 = 1)
string board_type            # "" = 기본 보드 (picow)
int8 label -1                # -1 = 무작위 (기본값), 0 ~ 3 = 그 라벨 (PcbResult 상수)
---
bool success
int32 pcb_id
string message
```

srv/CallAmr.srv (v0과 같음)
```
int32 tray_id   # -1 = 가득 찬 트레이 전부
---
bool accepted
string message
```

action/SortPcb.action
```
# ⑨ /robot/sort  cell_manager <-> 로봇팔 (Isaac Sim). 정상 / 수리 PCB (label 0, 2, 3) 만 보낸다 (폐기 label 1 은 분기로 빠진다)
int32 pcb_id
uint8 label
int32 tray_id
uint8 line_id                # 어느 벨트의 로봇팔 앞에서 집을지 (0 = pcb_id 로 찾기)
---
bool success
string message
---
bool picked                  # true: 팔이 PCB 를 벨트에서 들어 올렸다 (PICK 구간을 다시 움직여도 된다)
string stage
```

action/MoveTray.action (v0과 같음)
```
int32 tray_id
---
bool success
string message
---
string stage
```

Python import 예:
```python
from pcb_interfaces.msg import (PcbResult, PcbImage, CellStatus, LineStatus, JobItem,
                                ConveyorRun, PcbArrived, PcbRoute, EquipmentAlert)
from pcb_interfaces.srv import StartJob, SpawnPcb, CallAmr
from pcb_interfaces.action import SortPcb, MoveTray
from std_srvs.srv import SetBool, Trigger
from std_msgs.msg import Bool, String
```

## 토픽 · 서비스 · 액션 목록

| # | 이름 | 종류 / 타입 | 보내는 쪽 → 받는 쪽 | QoS |
|---|---|---|---|---|
| ① | `/cell/start` | srv `StartJob` | 웹 → 시스템 모니터 | - |
| ② | `/cell/stop` | srv `std_srvs/srv/Trigger` | 웹 → 시스템 모니터 (작업 정지) | - |
| ③ | `/sim/spawn_one` | srv `SpawnPcb` | 시스템 모니터 → Isaac Sim | - |
| ④ | `/conveyor/run` | topic `ConveyorRun` | 시스템 모니터 → Isaac Sim (구간 켜기 / 끄기) | 기본 (10) |
| ⑤ | `/inspection/camera/image_raw` (벨트 1) | topic `sensor_msgs/msg/Image` | Isaac Sim → 웹 영상 | 센서 (BEST_EFFORT 가능) |
| ⑥ | `/inspection/snapshot` | topic `PcbImage` (모든 벨트가 같은 토픽, 사진 + 깊이) | Isaac Sim → 비전 PC, 시스템 모니터, 웹 | **RELIABLE + TRANSIENT_LOCAL, depth 10** |
| ⑦ | `/vision/result` | topic `PcbResult` | 비전 PC → 시스템 모니터 | 기본 (10) |
| ⑧ | `/conveyor/arrived` | topic `PcbArrived` | Isaac Sim → 시스템 모니터 | 기본 (10) |
| ⑨ | `/robot/sort` | action `SortPcb` (정상·수리만) | 시스템 모니터 ↔ 로봇팔 | - |
| ⑩ | `/amr/call` | srv `CallAmr` | 웹 → 시스템 모니터 | - |
| ⑪ | `/cell/status` | topic `CellStatus` (2 Hz + 바뀔 때) | 시스템 모니터 → 웹 | 기본 (10) |
| ⑫ | `/cell/event` | topic `std_msgs/msg/String` | 시스템 모니터 → 웹 | 기본 (10) |
| ⑬ | `/amr/move_tray` | action `MoveTray` | 시스템 모니터 ↔ AMR | - |
| ⑭ | `/sim/ground_truth` | topic `PcbResult` | Isaac Sim → 시스템 모니터 | 기본 (10) |
| ⑮ | `/conveyor/route` | topic `PcbRoute` | 시스템 모니터 → Isaac Sim (분기 방향) | 기본 (10) |
| ⑯ | `/cell/estop` | srv `std_srvs/srv/SetBool` | 웹 → 시스템 모니터 (`data` true 긴급 정지, false 재개) | - |
| ⑰ | `/cell/estop_state` | topic `std_msgs/msg/Bool` | 시스템 모니터 → Isaac Sim (나중에 로봇팔·AMR) | **RELIABLE + TRANSIENT_LOCAL, depth 1** |
| ⑱ | `/cell/alert_ack` | srv `std_srvs/srv/Trigger` | 웹 → 시스템 모니터 (설비 점검 경고 "점검 완료") | - |
| ⑲ | `/vision/annotated` | topic `PcbImage` (⑥과 **같은 타입, 다른 토픽**) | 비전 PC → 웹 (검출 결과 사진: 박스 + 판정 글자) | **RELIABLE + TRANSIENT_LOCAL, depth 10** |

- "기본 (10)"은 `create_publisher(타입, 이름, 10)`처럼 depth만 주는 기본값(RELIABLE + VOLATILE)이다.
- 벨트 2, 3의 카메라 영상(⑤)은 `/inspection/camera_2/image_raw`, `/inspection/camera_3/image_raw`로 한다. ⑥ 사진은 벨트가 몇 개든 한 토픽이고 `line_id`로 구분한다.
- 웹은 토픽을 발행하지 않는다. 명령은 모두 서비스(① ② ⑩ ⑯ ⑱)로 보낸다.
- ⑲는 새 타입이 아니라 ⑥의 `PcbImage`를 그대로 쓴다. `depth`는 비워 보낸다. 받은 ⑥의 `pcb_id`, `line_id`, `board_type`을 그대로 넣고, 사진은 `bgr8`·`rgb8`처럼 웹이 그리는 형식으로, 가로 640 정도로 줄여 보낸다. **⑥과 같은 토픽 이름으로 보내면 안 된다** (비전이 자기 사진을 다시 검사하고, 시스템 모니터가 촬영을 또 한 것으로 본다). ⑲는 선택이라 안 보내도 셀은 돈다 (웹 "검출 결과"에 원본이 대신 뜬다).
- 45도 카메라 (참고, 번호 없음 · 팀 약속 아님): 검사 박스에 비스듬한 카메라가 하나 더 있다. ⑥에는 실리지 않는다. Isaac을 `--side-stream`으로 켰을 때만 `/inspection/side_camera/image_raw` (`sensor_msgs/msg/Image`, rgb8 640×480)로 나오고, 평소에는 `--save-images` 파일(`이름_side.png`)로만 남는다. 판정에 쓰기로 정하면 ⑥에 칸을 더할지 이 토픽에 번호를 붙일지 정해서 여기에 올린다.

## 역할별로 할 일

| 역할 | 발행 | 구독 | 서비스 / 액션 |
|---|---|---|---|
| 웹 서버 PC (웹) | - | ⑥ ⑪ ⑫ ⑲ (rosbridge가) | ① ② ⑩ ⑯ ⑱ 호출 (rosbridge가) |
| 시스템 모니터 cell_manager (웹 서버 PC에서 실행) | ④ ⑪ ⑫ ⑮ ⑰ | ⑥ ⑦ ⑧ ⑭ | ① ② ⑩ ⑯ ⑱ 제공, ③ 호출, ⑨ ⑬ 액션 클라이언트 |
| Isaac Sim PC | ⑤ ⑥ ⑧ ⑭ | ④ ⑮ ⑰ | ③ 제공, ⑨ 액션 서버 (지금은 Isaac 안의 팔이 분류) |
| 비전 PC | ⑦ ⑲ | ⑥ | - |
| 로봇팔 PC (실제 팔을 쓸 때) | - | ⑰ | ⑨ 액션 서버 (그때는 Isaac 의 ⑨ 를 끈다) |
| AMR | - | ⑰ | ⑬ 액션 서버 |

## 벨트 한 줄과 한 PCB의 순서

```
 투입 ──[검사 박스]──────────▶ 분기 ──── PICK (zone 2) ────▶ [로봇팔 앞 정지점] ── 팔이 집음 ──▶ AMR 트레이 0 (정상) / 2 · 3 (수리)
       MAIN (zone 1)             │
                                 └── BRANCH (zone 3) ──▶ 폐기 상자 (label 1, 쌓임)
```

벨트마다 따로 (시스템 모니터가 관리):
1. `PCB 소환`(③) → `카메라 촬영`(MAIN 이동) → Isaac이 검사 박스에서 잠깐 세우고 ⑥ 사진 + ⑧ INSPECT → `비전 판정`
2. ⑦ 판정 → 시스템 모니터가 ⑮ 경로 (label 1 → BRANCH, 0·2·3 → PICK). 폐기 상자는 개수 제한이 없다. 로봇팔 트레이(0·2·3)가 가득이면 그 PCB는 로봇팔 앞에서 기다린다(AMR 대기). 분기 없는 씬(`use_branch:=false`)에서는 label 1도 PICK으로 가서 팔이 트레이 1에 담는다.
3. 분기에 왔는데 경로가 없으면 Isaac이 MAIN을 세우고 ⑧ DIVERTER (`분기 대기`) → ⑮를 받으면 Isaac이 다시 출발.
4. 폐기(label 1): `폐기 라인 이동` → BRANCH 끝 폐기 상자 → ⑧ TRAY → 끝 (팔 안 씀).
5. 정상·수리(label 0, 2, 3): `작업 위치 이동` → 로봇팔 앞에서 Isaac이 PICK을 즉시 세우고 ⑧ PICK (`작업 위치 도착`) → ⑨ (`로봇 분류 중`) → 팔이 들어 올리면 피드백 `picked=true` → 시스템 모니터가 ④ PICK 재가동 → 적재 → ⑨ 결과 → 끝.
6. 다음 PCB: 앞 PCB의 분기 방향(⑮)이 정해지면 시스템 모니터가 바로 ③ 소환을 시도한다. Isaac은 앞 PCB가 분기를 지나기 전에는 `분기 앞 벨트에 보드가 있습니다`로 거절하고, 시스템 모니터는 1초마다 다시 시도한다. 그래서 앞 PCB가 로봇팔 / 폐기 상자로 가는 동안 다음 PCB가 검사·판정을 받는다. 팔이 하나라 ⑨는 한 번에 하나만 (로봇팔 앞에는 한 장씩 줄을 선다).

이 단계 글자들이 `CellStatus.current_stage`, `LineStatus.stage`에 그대로 들어간다.

## 긴급 정지 (⑯ ⑰)

- 사람이 웹의 **긴급 정지** 버튼 → ⑯ `SetBool(data=true)` → 시스템 모니터가 ⑰ true 발행 (TRANSIENT_LOCAL이라 늦게 켠 노드도 지금 상태를 받는다), `CellStatus.state = ESTOP`, `estop = true`.
- ⑰ true를 받은 노드: Isaac은 모든 벨트·구간 즉시 정지, 팔은 그 자리에서 멈춤, 소환·분류 새 요청은 거절(`message`에 `긴급 정지 중`). 로봇팔·AMR도 나중에 같은 규칙.
- **재개** 버튼 → ⑯ `SetBool(data=false)` → ⑰ false → Isaac은 멈추기 전 명령 상태로, 팔은 멈춘 곳부터 이어서. 시스템 모니터도 구간 명령을 한 번 더 보낸다.
- 긴급 정지 중에 시스템 모니터는 소환·경로·분류를 새로 시키지 않고, 시간 초과도 세지 않는다.
- ② 작업 정지는 긴급 정지와 다르다: 새 PCB를 안 놓고 벨트를 끈다(벨트 위 PCB는 다시 시작하면 이어서).

## 설비 점검 경고와 이력 (시스템 모니터가 하는 일, 다른 PC는 할 일 없음)

- **설비 점검 경고**: 같은 벨트에서 불량(종류 무관)이 구동 동안 3개(설정 `alert_threshold`) 쌓이면 `CellStatus.alerts`에 `EquipmentAlert`를 띄운다. 벨트는 시스템 모니터가 소환 때 정한 것이라 비전은 지금처럼 ⑦ 판정만 보내면 된다. 작업은 멈추지 않는다. 작업자가 점검 후 웹에서 "점검 완료"(⑱)를 누르면 그 벨트는 0부터 다시 센다.
- **이력 관리**: PCB마다 벨트, 보드, 요청 결함, 소환·촬영 시각, 판정·신뢰도·출처(비전 / 정답), 정답, 경로, 결과 트레이, 걸린 시간을 기록하고, 작업마다 `history/job_XXXX.json`, `.csv`(엑셀용)와 분석 리포트(불량률, 처리 속도, 비전 정확도와 혼동 행렬, 벨트별 집계, 경고)를 남긴다. 웹 `history.html`에서 본다. `CellStatus.job_id`가 지금 작업 번호.

## 값 약속

- `CellStatus.state`: `IDLE`, `RUNNING`, `WAIT_AMR`, `DONE`, `STOPPED`, `ERROR`, `ESTOP` 중 하나 (대문자 그대로).
- `EquipmentAlert.label_counts`: [0, 폐기(파손), 수리(누락), 수리(조립불량)] (0번 칸은 항상 0). `acknowledged`가 false인 경고만 웹 띠에 뜬다.
- `CellStatus.current_label`: 판정 전에는 -1. `current_confidence`는 0.0~1.0.
- `LineStatus.zone_running`: [MAIN, PICK, BRANCH]가 돌고 있는지. 긴급 정지 중에는 모두 false.
- `CellStatus.robot_stage`, ⑨ 피드백 `stage`, `/cell/event`, 서비스 응답 `message`: 사람이 읽는 짧은 한국어 문장 (예: `PCB #3 -> 트레이 3 (조립불량) 적재`).
- ⑨ 피드백 `picked`: 팔이 PCB를 벨트에서 들어 올린 순간부터 true. 시스템 모니터는 이걸 보고 PICK을 다시 켠다.
- `SortPcb.tray_id`: 0, 2, 3이면 그 트레이, 아니면 `label` 트레이. 보통 `label`과 같다 (label 1 폐기는 ⑨로 오지 않는다).
- `CellStatus.tray_counts`: 라벨 번호 칸. 0·2·3 = AMR 트레이, 1 = 폐기 상자.
- `PcbImage.image`: encoding은 `rgb8`, `bgr8`, `rgba8`, `bgra8`, `mono8` 중 하나 (웹이 이것만 그린다). 1280×720 이하 권장 (rosbridge 한 메시지 10MB 한계).
- `PcbImage.depth`: `image`와 같은 순간·같은 크기의 깊이. encoding `32FC1`(float32 little endian), 값은 카메라 면에서의 수직 거리(m, 벨트 윗면 약 0.2602). 안 보내면 비어 있다 → **받는 쪽은 `depth.width == 0`을 먼저 확인**. 깊이 포함 640×480이면 메시지 약 2.15MB.
  ```python
  if msg.depth.width > 0:
      depth = np.frombuffer(msg.depth.data, dtype="<f4").reshape(msg.depth.height, msg.depth.width)
  ```
- 서비스·액션을 거절할 때는 `message`에 이유를 적는다 (예: `벨트 2 는 이 씬에 없습니다`, `보드 종류 'esp32' 는 없습니다`, `긴급 정지 중`). 시스템 모니터는 이 글을 웹 로그에 그대로 보여 준다.
- ⑧은 자리마다 한 번만 보낸다. 시스템 모니터는 그 PCB 사진(⑥ 또는 ⑧ INSPECT)보다 먼저 온 ⑦ 판정은 버린다 (번호가 같은 예전 PCB의 판정일 수 있다).

## ⑥ 사진 QoS (중요)

```python
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
SNAPSHOT_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
pub = node.create_publisher(PcbImage, '/inspection/snapshot', SNAPSHOT_QOS)   # 보내는 쪽
sub = node.create_subscription(PcbImage, '/inspection/snapshot', cb, SNAPSHOT_QOS)   # 받는 쪽 (비전)
```

- 보내는 쪽이 VOLATILE이면 웹(TRANSIENT_LOCAL로 구독)과 연결되지 않는다.
- **depth는 10**: depth 1이면 벨트 여러 개에서 사진이 몰려 올 때 앞 사진이 뒤 사진에 덮여 비전이 못 받는다 (RELIABLE이어도 KEEP_LAST 1은 마지막 한 장만 보장). 받는 쪽도 depth 10.
- TRANSIENT_LOCAL이라 비전 노드를 늦게 켜면 지난 사진이 최대 10장 들어온다. 처리해도 시스템 모니터가 모르는 pcb_id의 판정은 버리므로 문제는 없다.
- ⑥을 보내는 노드는 **하나만** 켜 둔다 (둘이면 같은 사진을 두 번 받는다).

⑰ 긴급 정지 QoS (받는 쪽):
```python
ESTOP_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(Bool, '/cell/estop_state', on_estop, ESTOP_QOS)
```

## 확인 방법

```bash
ros2 interface list | grep pcb_interfaces | wc -l
```
→ 14. 8이면 v0, 12면 v0.2, 13이면 v0.3.0 빌드다 (v0.3.1 / v0.3.2도 14개라 아래로 구분).

```bash
ros2 interface show pcb_interfaces/msg/PcbImage | grep -c "^sensor_msgs/Image"
```
→ 2 (`image`, `depth`)면 v0.3.2. 1이면 v0.3.1 이하 빌드라 다시 빌드해야 한다.

```bash
ros2 interface show pcb_interfaces/msg/ConveyorRun
```
→ `zone` 필드와 `ZONE_MAIN=1` 같은 상수가 보여야 한다.

```bash
ros2 topic info /inspection/snapshot -v
```
→ Type `pcb_interfaces/msg/PcbImage`, 발행 노드 1개, Reliability `RELIABLE`, Durability `TRANSIENT_LOCAL`.

웹(`http://172.18.0.3:8000`) 맨 아래 "토픽 연결 상태" 표(①~⑲)에서 내 노드가 맞는 칸(발행/구독)에 보이면 연결된 것이다.

---------------------------------------- 여기까지 복사 ----------------------------------------
