# 비전 PC <-> Isaac 통합 시험 (cell_manager 없이)

```
Isaac (10.10.0.2)                                              비전 PC
 PCB 한 장 소환 (pcb_id 1, 2, 3 ...)
 검사 박스에서 촬영  ── ⑥ /inspection/snapshot  (PcbImage) ──>  판정 (YOLO 등)
                     <── ⑦ /vision/result      (PcbResult) ──
 스토퍼에 온 그 pcb_id 를 label 트레이에 pick & place -> 다음 PCB 소환
```

라벨 = 트레이 번호: **0 정상, 1 폐기 (지금은 파손), 2 수리 가능: 누락, 3 수리 가능: 조립 불량**. v3 규칙(2026-11-30): 판정 1 이면 분기 → 폐기 상자, 0 / 2 / 3 이면 로봇팔이 그 트레이에 담는다. 인터페이스는 팀 확정본 `pcb_interfaces` (INTERFACE_PROMPT.md).

⑥ 을 보내는 노드는 Isaac(`isaac_cell`) 하나만 켠다. 웹 서버 PC 의 `snapshot_relay` 가 켜져 있으면 끈다 (둘이면 비전이 같은 사진을 두 번 받는다).

## 1. 두 PC 공통 확인

| 항목 | 값 | 확인 |
| --- | --- | --- |
| ROS_DOMAIN_ID | 130 | `printenv ROS_DOMAIN_ID` |
| RMW_IMPLEMENTATION | rmw_fastrtps_cpp | `printenv RMW_IMPLEMENTATION` |
| Fast DDS 프로필 | `~/.ros/fastdds_whitelist.xml` 에 자기 유선 IP | `cat ~/.ros/fastdds_whitelist.xml` |
| pcb_interfaces | 팀 확정본 8 개 | `ros2 interface show pcb_interfaces/msg/PcbImage` 가 `int32 pcb_id` / `sensor_msgs/Image image` |

먼저 `ros2 run demo_nodes_cpp talker` / `listener` 로 두 PC 가 서로 보이는지 확인하면, 안 될 때 원인을 가르기 쉽다.

## 2. 비전 PC 가 할 일

- `/inspection/snapshot` (`pcb_interfaces/msg/PcbImage`) 구독. **`sensor_msgs/Image` 로 구독하면 연결되지 않는다** (타입이 다르다)
  - QoS: 팀 약속 `QoSProfile(depth=1, reliability=RELIABLE, durability=TRANSIENT_LOCAL)` 로 받으면 늦게 켜도 마지막 한 장을 받는다
    (RELIABLE + VOLATILE 로 받아도 연결은 된다)
  - `pcb_id`: Isaac 이 붙인 번호 (1 부터)
  - `depth`: `sensor_msgs/Image` (2026-11-30 추가). 같은 순간의 깊이. 기본으로 채워져 온다. Isaac 을 `--no-depth` 로 켰을 때만 비어 있다 (5 절)
  - `image`: `sensor_msgs/Image`, **rgb8**, 640 x 480. `image.header.stamp` = 찍은 시각(시뮬레이션), `frame_id` = `inspection_camera`
  - OpenCV: `cv_bridge` 의 `imgmsg_to_cv2(msg.image, desired_encoding="bgr8")`
  - **1 픽셀 = 0.129 mm** (2026-11-30 에 확대. 그 전에는 0.355 mm), 사진 오른쪽 = 보드가 가는 쪽.
    보드는 세로로 길게 약 164 x 398 px 로 사진 높이의 83 % 를 채운다 (전에는 약 60 x 144 px). 보이는 범위는 82.5 x 61.9 mm
  - 보드는 사진 가운데에서 오른쪽으로 2.6 ~ 4.9 mm (20 ~ 38 px) 치우쳐 선다 (벨트가 서는 위치 오차). 위아래 여백은 약 41 px 씩
  - **예전 크기의 사진으로 학습한 모델은 다시 맞춰야 한다** (보드가 약 2.75 배 크게 찍힌다). 예전 사진과 섞어 쓰지 말 것
- 사진 한 장마다 `/vision/result` (`pcb_interfaces/msg/PcbResult`) 를 **한 번** 발행
  - `pcb_id`: 받은 사진의 `pcb_id` 그대로 (Isaac 은 pcb_id 로 짝짓는다. 순서는 상관없다)
  - `label`: 0 ~ 3 (그 밖의 값은 Isaac 이 버린다)
  - `confidence`: 0.0 ~ 1.0
- 시간: 사진을 받은 뒤 **약 8 초 안에** 보내면 팔이 기다리지 않는다 (늦으면 팔이 스토퍼 앞에서 기다린다)
- PCB 는 한 장당 약 15 초에 하나씩 온다 (Isaac 은 팔이 앞 PCB 를 집어 올리는 순간 다음 PCB 를 놓는다)

## 3. Isaac PC 실행

```bash
source ~/pcb_ws/isaac/isaac_env.sh      # isaac_ros 대신. ros_set 은 하지 말 것
cd ~/pcb_ws/isaac/picow_cell
isaac_python run_scene.py --vision      # 화면으로 보면서. --headless 를 붙이면 화면 없이
```

Isaac 로그에서 볼 것:

| 로그 | 뜻 |
| --- | --- |
| `공급: pcb_id 3: PicoW_missing4 (정답 label 2 부품 누락)` | PCB 소환 (정답은 시험용으로만 로그에 남긴다) |
| `사진 보냄 #3: pcb_id 3 ...` | ⑥ 발행 |
| `비전 판정 받음: pcb_id 3 -> label 2 ...` | ⑦ 수신 |
| `pcb_id 3 판정을 기다리는 중 ...` (5 초마다) | 보드는 스토퍼에 왔는데 판정이 아직 안 옴 |
| `비전 분류 3: pcb_id 3 판정 2 ..., 정답 2 일치 -> 성공 ... [판정 일치 3/3]` | 판정대로 담았다. 끝의 숫자 = 비전 정확도 |

## 4. 안 될 때

| 증상 | 확인 |
| --- | --- |
| 비전 PC 에서 `ros2 topic list` 에 `/inspection/snapshot` 이 없다 | 두 PC 의 ROS_DOMAIN_ID / RMW / Fast DDS 프로필 IP, `ping` |
| 토픽은 보이는데 `ros2 topic echo /inspection/snapshot --field pcb_id` 에 아무것도 안 나온다 | 사진은 PCB 가 검사 박스를 지날 때만 나온다 (10 ~ 30 초에 한 번). 두 PC 의 `ros2 interface show pcb_interfaces/msg/PcbImage` 가 같은지 |
| Isaac 이 계속 "판정을 기다리는 중" | 비전 PC 에서 `ros2 topic echo /vision/result` 로 발행되는지, `pcb_id` 를 받은 값 그대로 넣었는지 |
| Isaac 로그에 "비전 판정 버림" | `label` 이 0 ~ 3 이 아니다 |

손으로 시험: 비전 노드 없이 판정을 보내 볼 수 있다 (사진의 pcb_id 를 보고)

```bash
ros2 topic echo /inspection/snapshot --field pcb_id
ros2 topic pub --once /vision/result pcb_interfaces/msg/PcbResult "{pcb_id: 1, label: 2, confidence: 0.9}"
```

## 5. 깊이 (기본으로 실려 온다. Isaac 을 `--no-depth` 로 켰을 때만 비어 있다)

검사 사진 ⑥ (`PcbImage`) 에 **`depth` 칸**을 추가했다 (2026-11-30). 사진과 같은 순간의 깊이가 한 메시지에 같이 온다.
`pcb_interfaces` 정의가 바뀌었으므로 **⑥ 을 주고받는 모든 PC 가 새 정의로 다시 빌드해야 한다** (전달 사항: [vision_team_notice.md](vision_team_notice.md)).

```bash
isaac_python run_scene.py --vision                  # 깊이 포함 (기본). 빼려면 --no-depth
```

```
# PcbImage.msg
int32 pcb_id
uint8 line_id
string board_type
sensor_msgs/Image image
sensor_msgs/Image depth      # 새로 추가
```

| 항목 | 값 |
| --- | --- |
| `depth.encoding` | **`32FC1`** (float32, little endian). `depth.step` = 가로 x 4 |
| 크기 | `image` 와 같다 (640 x 480). 픽셀이 1:1 로 겹친다 |
| 값 | 픽셀마다 카메라 면에서 물체까지의 수직 거리, 단위 **m** |
| `depth.header` | `image.header` 와 같다 (stamp, frame_id) |
| 깊이가 없을 때 | Isaac 을 `--no-depth` 로 켜면 `depth` 는 비어 있다: `depth.width == 0`. **받는 쪽은 먼저 이것을 확인한다** |
| 메시지 크기 | 색 사진 0.92 MB + 깊이 1.23 MB = 약 2.15 MB (깊이 없이 0.92 MB) |

높이로 바꾸기 (벨트 윗면 = 0):

```python
height_mm = (np.median(depth) - depth) * 1000.0     # 사진의 80 % 가 벨트라 가운데 값이 벨트까지의 거리 (약 0.2602 m)
```

- 기판 윗면은 약 0.98 mm, 가장 높은 부품(USB 커넥터)은 약 3.63 mm 로 나온다. 1 픽셀 = 0.129 mm
- 시뮬레이션의 깊이에는 오차가 없다. 실제 깊이 카메라는 이 거리에서 0.1 mm 단위의 잡음이 있으니, 실제 적용을 볼 때는 잡음을 넣어서 시험할 것
- 확인한 값 (2026-11-30): 정상 = 최고 3.627 mm, 1.3 mm 보다 높은 픽셀 15,313 개 / 누락(`PicoW_missing5`, USB 커넥터 없음) = 최고 3.465 mm, 12,739 개.
  파손(`PicoW_Break2`)은 부품 높이는 정상과 같고 기판 픽셀 수만 줄었다 (61,349 → 60,355)

받는 코드 예 (비전 노드의 ⑥ 콜백):

```python
import numpy as np

def on_snapshot(self, msg):                              # msg: pcb_interfaces/msg/PcbImage
    rgb = np.frombuffer(msg.image.data, dtype=np.uint8).reshape(msg.image.height, msg.image.width, 3)
    height_mm = None
    if msg.depth.width > 0:                              # 깊이가 실려 왔을 때만
        depth = np.frombuffer(msg.depth.data, dtype="<f4").reshape(msg.depth.height, msg.depth.width)
        height_mm = (np.median(depth) - depth) * 1000.0
    ...                                                  # rgb (+ height_mm) 로 판정 -> /vision/result (msg.pcb_id)
```

- `cv_bridge` 로 받으려면 `imgmsg_to_cv2(msg.depth, desired_encoding="passthrough")` (float32 배열이 나온다)
- 파일로 받으려면 Isaac 에서 `--save-images 폴더`: 색 사진과 같은 이름으로 `_depth.npy` (원본, m) 와 `_depth.png` (눈으로 보는 높이 사진. 벨트 = 검정, 4 mm 이상 = 흰색) 가 남는다.
  학습 데이터는 `.npy` 를 쓸 것 (`.png` 는 8 비트로 줄인 미리보기다)
- 확인: `ros2 topic echo /inspection/snapshot --field depth.encoding` 에 `32FC1` 이 나오면 깊이가 실려 오는 것이다 (빈 줄이면 `--no-depth` 로 켠 것)
