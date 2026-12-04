# Isaac 셀이 맡는 팀 규약 (③④⑤⑥⑧⑨⑭)

인터페이스 정의: `~/pcb_ws/src/pcb_interfaces` (팀 확정본. 기준 문서: INTERFACE_PROMPT.md, 관리 yuchan). 라벨 = 트레이 번호: **0 정상, 1 파손, 2 누락, 3 조립 불량**.
코드: `run_scene.py` 의 `TeamLink`. 토픽 이름은 `cell_config.py` 에 모여 있다.

## 실행

```bash
# Isaac (새 터미널, ros_set 하지 말 것)
source ~/pcb_ws/isaac/isaac_env.sh          # isaac_ros 대신: ROS2 bridge + pcb_interfaces(Python 3.11)
cd ~/pcb_ws/isaac/picow_cell
isaac_python run_scene.py --team            # 보드 0 개, 벨트 멈춤으로 시작. --belt-on 이면 벨트 켠 채로
```

`pcb_interfaces` 정의를 고치면 두 번 빌드한다: `cd ~/pcb_ws && colcon build` (다른 노드용, Python 3.12)
그리고 `bash ~/pcb_ws/isaac/build_interfaces_isaac.sh` (Isaac 용, Python 3.11).

## Isaac 이 하는 일

| # | 이름 | 타입 | Isaac 쪽 동작 |
| --- | --- | --- | --- |
| ③ | `/sim/spawn_one` | srv `SpawnPcb` | 요청은 비어 있다. 벨트 시작 쪽에 무작위 PCB 한 장 (정상 50 %, 나머지는 불량 3 종 중 하나)을 놓고 **Isaac 이 pcb_id 를 1 부터 붙여** 응답(`success`, `pcb_id`)한다. **벨트 위에 보드가 있으면 `success` false** (스토퍼 앞에서 기다리는 보드 포함. 팔이 들어 올린 보드는 벨트 위가 아니다) |
| ④ | `/conveyor/run` | `std_msgs/Bool` | true 벨트 켬 (0.1 m/s), false 끔. 검사 박스에서 찍는 0.5 초 동안은 Isaac 이 잠깐 세웠다가 이 상태로 돌아간다 |
| ⑤ | `/inspection/camera/image_raw` | `sensor_msgs/Image` | 검사 카메라 영상, rgb8 640 x 480, 약 10 Hz (웹 / 모니터용). QoS RELIABLE + VOLATILE |
| ⑥ | `/inspection/snapshot` | `PcbImage` | 보드가 검사 박스 가운데에 오면 벨트를 0.5 초 세우고 찍은 사진 한 장 + `pcb_id`. `image.header.stamp` = 찍은 시각(시뮬레이션), `frame_id` = `inspection_camera`. **QoS: RELIABLE + TRANSIENT_LOCAL, depth 1** (팀 약속. 늦게 켠 구독자도 마지막 한 장을 받는다). ⑥ 을 보내는 노드는 하나만: 웹 서버 PC 의 `snapshot_relay` 는 끈다 |
| ⑧ | `/conveyor/at_work` | `std_msgs/Int32` | 보드가 **스토퍼(팔이 집는 자리)** 에 멈추면 그 `pcb_id` 를 한 번 |
| ⑨ | `/robot/sort` | action `SortPcb` | goal(`pcb_id`, `label`, `tray_id`): 그 보드가 스토퍼에 올 때까지 최대 30 초 기다렸다가 집어서 `tray_id` 트레이(0 ~ 3 이 아니면 `label`)의 다음 빈 포켓에 담는다. 한 번에 하나 (처리 중이면 새 goal 거절), 트레이 번호가 0 ~ 3 이 아니면 거절, 취소는 안 받는다. feedback `stage` (한국어 문장): `PCB #3 작업 위치 도착 대기` -> `PCB #3 집으러 이동` -> `PCB #3 흡착` -> `PCB #3 -> 트레이 1 (파손) 이동` -> `PCB #3 -> 트레이 1 (파손) 적재` -> `PCB #3 적재 끝, 대기 자세로`. result: `success`, `message` (예: `PCB #3 -> 트레이 1 (파손) 적재 (pocket_0_2)`). (팀 표에서는 로봇팔 PC 몫이지만, 시뮬레이션에서는 Isaac 팔이 맡는다) |
| ⑭ | `/sim/ground_truth` | `PcbResult` | 소환할 때 정답 라벨 (`confidence` 1.0) |
| ⑦ | `/vision/result` | `PcbResult` | 원래 cell_manager 몫이라 평소에는 구독하지 않는다. `--vision` (cell_manager 없이 비전과 바로 시험)일 때만 받아 이 판정대로 담는다: [vision_test.md](vision_test.md) |

- 트레이: AMR 리프트 위 앞에서부터 0 정상(초록 턱) / 1 파손(빨강) / 2 누락(노랑) / 3 조립 불량(파랑), 각 포켓 10 개.
- 트레이가 다 찬 뒤 또 담으라고 하면 그 트레이를 비우고 담는다 (`cell_config.TEAM_AUTO_EMPTY_TRAY`, 시뮬레이션 편의. 끄면 실패로 돌려준다).
- 한 장 흐름 (cell_manager 쪽 예): `conveyor/run true` -> `spawn_one` (pcb_id 받음) -> (`snapshot` -> 비전 -> `vision/result`) -> `at_work` -> `robot/sort` -> 결과 -> 다음 `spawn_one`.
- PCB 는 검사 박스 입구 바로 앞(촬영 위치에서 0.2 m 앞, `cell_config.TEAM_SPAWN_X`)에 놓는다.
- 걸리는 시간 (시뮬레이션 시간): 소환 -> 사진 약 2.5 초, 사진 -> 스토퍼 약 8 초, 분류 약 12 초 (팔이 PCB 를 들어 올리기까지 약 4 초).
  cell_manager 가 분류 액션을 보낸 뒤 PCB 가 벨트에서 들리자마자(약 4 초 뒤) 다음 `spawn_one` 을 부르면 한 장당 약 15 초.

## 아직 정하지 않은 것 (팀 확인)

- ⑧ `at_work` 를 스토퍼 도착으로 둔 것 (검사 위치 도착이 아니라)
- 검사 박스에서 Isaac 이 스스로 벨트를 잠깐 세우는 것 (cell_manager 가 세우지 않아도 사진이 찍힌다)
- ⑬ `/amr/move_tray` (AMR) 는 Isaac 쪽에 아직 없다 (AMR 은 Nav2 `/cmd_vel` 로 움직인다)
