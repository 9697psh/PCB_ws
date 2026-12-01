# 깊이(depth) 통신 규약: Isaac → 비전

Isaac Sim 의 검사 카메라가 찍은 깊이를 비전 PC 로 보내는 형식이다.
깊이는 따로 토픽을 두지 않고, 검사 사진 ⑥ 과 **같은 메시지의 `depth` 칸**에 실려 간다.

- 보내는 코드: `run_scene.py` 의 `TeamLink.on_inspected`
- 메시지 정의: `~/pcb_ws/src/pcb_interfaces/msg/PcbImage.msg`
- 관련 문서: [vision_test.md](vision_test.md) (연동 시험 방법), [vision_team_notice.md](vision_team_notice.md) (비전 팀 전달 사항)

## 1. 토픽

| 항목 | 값 |
| --- | --- |
| 토픽 | `/inspection/snapshot` (팀 규약 ⑥) |
| 타입 | `pcb_interfaces/msg/PcbImage` |
| 방향 | Isaac Sim → 비전 PC, 웹 |
| QoS | RELIABLE + TRANSIENT_LOCAL, depth 10 |
| 보내는 때 | 보드가 검사 박스 가운데에 서서 사진을 찍을 때마다 한 번 (보드 한 장에 메시지 하나) |
| ROS 설정 | ROS_DOMAIN_ID 130, `rmw_fastrtps_cpp` |

`sensor_msgs/Image` 로 구독하면 연결되지 않는다. 반드시 `PcbImage` 로 구독한다.

## 2. 메시지 구조

```
# pcb_interfaces/msg/PcbImage
int32 pcb_id                 # Isaac 이 붙인 보드 번호 (1 부터)
uint8 line_id                # 벨트 번호 1 ~ 3
string board_type            # 보드 종류 (예: picow)
sensor_msgs/Image image      # 색 사진 (rgb8, 640 x 480)
sensor_msgs/Image depth      # 깊이 (아래 3 절). 2026-11-30 추가
```

`depth` 칸은 2026-11-30 에 추가했다. **⑥ 을 주고받는 모든 PC 가 이 정의로 `pcb_interfaces` 를 다시 빌드해야 한다.**
정의가 서로 다른 PC 사이에서는 ⑥ 이 전달된다고 보장할 수 없다.

## 3. `depth` 칸의 형식 (`sensor_msgs/Image`)

| 필드 | 값 | 설명 |
| --- | --- | --- |
| `header.stamp` | `image.header.stamp` 와 같다 | 찍은 시각 (시뮬레이션 시간) |
| `header.frame_id` | `inspection_camera` | `image.header.frame_id` 와 같다 |
| `height` | 480 | `image` 와 같다 |
| `width` | 640 | `image` 와 같다 |
| `encoding` | **`32FC1`** | 32 비트 실수(float32), 채널 1 개 |
| `is_bigendian` | 0 | little endian |
| `step` | 2560 | 한 줄의 바이트 수 = `width` x 4 |
| `data` | 1,228,800 바이트 | `height` x `step`. 위 줄부터, 줄 안에서는 왼쪽부터 |

값의 뜻:

| 항목 | 내용 |
| --- | --- |
| 단위 | **m** (미터) |
| 한 픽셀의 값 | 카메라 면에서 그 픽셀에 보이는 물체까지의 **수직 거리** (광선 길이가 아니다) |
| 색 사진과의 관계 | 같은 순간, 같은 카메라, 같은 크기. `depth[v][u]` 와 `image[v][u]` 가 같은 곳이다 |
| 측정할 수 없는 픽셀 | 0.0 (NaN, 무한대는 0 으로 바꿔 보낸다) |
| 잡음 | 없다 (시뮬레이션 값). 실제 깊이 카메라는 이 거리에서 0.1 mm 단위의 잡음이 있다 |

## 4. 깊이를 안 보낼 때

Isaac 을 `--no-depth` 로 켜면 `depth` 칸은 **빈 채로** 간다. `image` 는 그대로 온다.

| 필드 | 값 |
| --- | --- |
| `depth.width`, `depth.height` | 0 |
| `depth.encoding` | 빈 문자열 |
| `depth.data` | 길이 0 |

받는 쪽은 **`depth.width > 0` 인지 먼저 확인**한 뒤 쓴다.

## 5. 카메라와 눈금

| 항목 | 값 |
| --- | --- |
| 카메라 | 검사 박스 안, 벨트 위 0.26 m 에서 똑바로 아래를 본다 |
| 보이는 범위 | 82.5 x 61.9 mm |
| 1 픽셀 | 0.129 mm |
| 벨트 윗면까지의 깊이 | 약 0.2602 m (사진의 약 80 % 가 벨트) |
| 보드 | 약 164 x 398 px, 사진 가운데에서 오른쪽으로 20 ~ 38 px 치우쳐 선다 |

## 6. 높이로 바꾸기

깊이는 "카메라에서의 거리"라, 벨트 윗면을 0 으로 하는 높이로 바꿔 쓴다.

```python
height_mm = (np.median(depth) - depth) * 1000.0
```

사진의 대부분이 벨트라서 깊이의 가운데 값(median)이 벨트까지의 거리다. 그보다 가까운 만큼이 높이다.

확인한 값 (2026-11-30, 정상 보드):

| 부위 | 높이 |
| --- | --- |
| 벨트 윗면 | 0 mm |
| 기판 윗면 | 약 0.98 mm |
| 실드 캔 | 약 2.66 mm |
| USB 커넥터 (가장 높은 부품) | 약 3.63 mm |

## 7. 받는 코드 예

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

`cv_bridge` 를 쓰면 `imgmsg_to_cv2(msg.depth, desired_encoding="passthrough")` 로 float32 배열을 받는다.

## 8. 크기와 확인 방법

| 항목 | 값 |
| --- | --- |
| 색 사진 | 0.92 MB (640 x 480 x 3) |
| 깊이 | 1.23 MB (640 x 480 x 4) |
| 메시지 전체 | 약 2.15 MB (깊이 없이 0.92 MB) |

```bash
ros2 interface show pcb_interfaces/msg/PcbImage          # depth 칸이 보이면 새 정의로 빌드된 것
ros2 topic echo /inspection/snapshot --field depth.encoding   # 32FC1 이면 깊이가 실려 오는 것 (빈 줄이면 --no-depth)
```

## 9. 확인된 범위

- 이 PC 안에서(격리 도메인) 보내고 받는 것은 확인했다: 깊이를 켰을 때 3 장 모두 `depth` 가 32FC1, 640 x 480, `image` 와 같은 header 로 왔고, `--no-depth` 일 때는 `depth` 가 비어 왔다.
- 실제 비전 PC 와 PC 사이로 주고받는 것은 아직 확인하지 않았다.
