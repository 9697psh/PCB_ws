# 비전 PC <-> Isaac 통합 시험 (cell_manager 없이)

```
Isaac (10.10.0.2)                                              비전 PC
 PCB 한 장 소환 (pcb_id 1, 2, 3 ...)
 검사 박스에서 촬영  ── ⑥ /inspection/snapshot  (PcbImage) ──>  판정 (YOLO 등)
                     <── ⑦ /vision/result      (PcbResult) ──
 스토퍼에 온 그 pcb_id 를 label 트레이에 pick & place -> 다음 PCB 소환
```

라벨 = 트레이 번호: **0 정상, 1 파손, 2 누락, 3 조립 불량**. 인터페이스는 팀 확정본 `pcb_interfaces` (INTERFACE_PROMPT.md).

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
  - `image`: `sensor_msgs/Image`, **rgb8**, 640 x 480. `image.header.stamp` = 찍은 시각(시뮬레이션), `frame_id` = `inspection_camera`
  - OpenCV: `cv_bridge` 의 `imgmsg_to_cv2(msg.image, desired_encoding="bgr8")`
  - 1 픽셀 = 0.355 mm, 사진 오른쪽 = 보드가 가는 쪽. 보드는 세로로 길게 약 60 x 144 px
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
