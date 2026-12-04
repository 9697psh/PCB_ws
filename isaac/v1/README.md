# Pico W 셀 (Isaac Sim 5.1)

컨베이어가 Pico W 보드를 실어 오면 **검사 박스** 안에서 벨트가 멈춰 카메라로 찍고(검출), 벨트가 다시 가서
로봇 앞에 서면 **M0609 + UR10 흡착 그리퍼**가 집어서 **AMR(iw_hub) 위 트레이**에 담고, AMR 이 Nav2 로 실어 나르는 시나리오용 씬.

![셀 전체](docs/cell_overview.png)

데모 (2 배속. 왼쪽 위 작은 화면이 검사 박스 카메라. 원본은 [docs/picow_cell_demo.mp4](docs/picow_cell_demo.mp4)):

![데모](docs/picow_cell_demo.gif)

| 에셋 | 씬에서의 위치 | 출처 |
| --- | --- | --- |
| iw_hub + ROS 그래프 | `/World/iw_hub_ROS` | Isaac 예제 `iw_hub_warehouse_navigation.usd` (sublayer, 경로·토픽 그대로). 예제의 창고 `/Warehouse` 는 꺼 둔다 |
| 바닥 + 벽 | `/World/GroundPlane`, `/World/walls` | `scenes/walls.usd` (sublayer. GUI 에서 고쳐 저장하면 다시 빌드하지 않아도 반영. `cell_config.ENVIRONMENT_USD = None` 이면 창고로 돌아간다) |
| 일자 컨베이어 | `/World/Conveyor` | Isaac `ConveyorBelt_A09.usd` 를 **0.5 배**로 축소 |
| 검사 박스 (상자 + 카메라 + 바 조명 2 개) | `/World/Cell/InspectionBox`, 카메라는 `.../InspectionBox/Camera` | 직접 만든 상자, 벨트 위에 얹음 |
| M0609 + 흡착 그리퍼 | `/World/M0609` | `M0609/robot/m0609/urdf/m0609.urdf` + Isaac `ur10/grippers/short_gripper.usd` |
| 트레이 4 개 | `/World/Tray` (정상), `TrayMissing`, `TrayAssembleError`, `TrayBreak` | `picoW_tray.step` (144 x 120 x 5 mm, 포켓 10 개). AMR 리프트 위 앞에서 뒤로 한 줄 |
| 트레이 거치대 / 잠금 | `.../lift/tray_mount(_missing, _assemble_error, _break)`, `/World/Tray...Lock` | 직접 만든 상자 + FixedJoint. 턱 색: 정상 초록, 누락 노랑, 조립 불량 파랑, 파손 빨강 |
| Pico W 보드 3 개 | `/World/Parts/picow_00..02` | `M0609/props/picow/picow.usd` |

## 폴더

```
picow_cell/
├── scenes/picow_cell.usd     씬 (Isaac Sim 에서 바로 열 수 있다)
├── assets/                   변환한 에셋 (트레이, Pico W, M0609, M0609+흡착 그리퍼, IK 용 URDF/yaml)
│   ├── PicoW_asset/          정상 / 불량 PCB 의 STEP 원본 (normal 1, Break 5, missing 6, AssembleError 3)
│   └── pcb/<종류>/           위 STEP 을 변환한 보드 에셋 (build_pcb_assets.py 가 만든다)
├── nav/picow_cell_map.*      Nav2 지도 (예제 지도 + 셀 자리를 장애물로 칠한 것)
├── cell_config.py            배치 값 (좌표, 높이, 속도). 여기만 고치면 된다
├── build_assets.py           1) 에셋 만들기      (STEP/URDF 가 바뀌었을 때만)
├── build_scene.py            2) 씬 조립          (cell_config.py 를 고쳤을 때)
├── run_scene.py              3) 실행 + 조작 함수 (벨트, 흡착, 트레이 잠금, 팔 이동, 데모)
├── build_pcb_assets.py       정상 / 불량 PCB STEP -> 보드 에셋 (처음 한 번)
├── run_normal.py             정상 보드만 벨트에 올려 실행 (검사 사진을 captures/normal/ 에 저장)
├── run_break.py              파손 보드만            (captures/break/)
├── run_missing.py            부품 누락 보드만       (captures/missing/)
├── run_assemble_error.py     조립 불량 보드만       (captures/assemble_error/)
├── cell_selftest.py          자체 점검 (run_scene.py --test)
├── cell_record.py            데모 녹화 (run_scene.py --record)
├── docs/team_interface.md    팀 규약 중 Isaac 이 맡는 것 (③④⑤⑥⑧⑨⑭)
└── backup/                   지난 코드 (selftest_20261127: --topic-spawn·더미 판정, vision_v1_20261127: /inspection_image 방식)
```

## 실행

```bash
source ~/pcb_ws/isaac/isaac_env.sh   # ROS2 bridge + pcb_interfaces 경로 등록 (isaac_ros 대신. 새 터미널, ros_set 은 하지 말 것)
cd ~/pcb_ws/isaac/picow_cell
isaac_python run_scene.py                        # 씬 실행. 벨트가 돌고, AMR 은 /cmd_vel 을 기다린다
isaac_python run_scene.py --amr-at-dock --demo   # AMR 을 셀 앞에 두고 보드 3 개를 트레이로 옮기는 데모
isaac_python run_scene.py --amr-at-dock --demo --feed --pcb mixed   # 정상 / 불량 보드가 무작위로 계속 나오고, 팔이 끝없이 옮긴다
isaac_python run_scene.py --headless --test      # 화면 없이 자체 점검 (PASS/FAIL)
isaac_python run_scene.py --headless --record docs   # 데모를 녹화 -> docs/picow_cell_demo.mp4, .gif (ffmpeg 필요)
```

`--test` 와 `--record` 는 AMR 을 움직이려고 `/cmd_vel` 을 직접 보낸다. 팀 LAN 의 다른 로봇이 받지 않도록
이 둘은 ROS 도메인을 99, 탐색 범위를 이 PC 안(`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`)으로 바꿔서 실행한다.

GUI 로만 볼 때는 Isaac Sim 에서 `scenes/picow_cell.usd` 를 열고 Play 하면 된다
(벨트와 AMR 의 ROS 그래프는 스크립트 없이도 동작. 팔과 흡착은 코드로 움직인다).

씬을 다시 만들 때:

```bash
isaac_python build_assets.py   # 에셋 (약 1 분)
isaac_python build_scene.py    # 씬 + Nav2 지도 (약 1 분)
```

## 조작 방법

| 무엇 | 코드 (`run_scene.py` 의 `PicowCell`) | USD 속성 (GUI 에서 직접) |
| --- | --- | --- |
| 벨트 속도 | `cell.set_belt_speed(0.1)` / `(0)` | `/World/Conveyor/Belt` 의 `physxSurfaceVelocity:surfaceVelocity` (x 값 = 속도 / 0.5) |
| 검사 사진 | `cell.inspection_image()` (480 x 640 x 3, RGB) | ROS: `/inspection/snapshot` (PcbImage, 찍을 때마다 1 장), 영상 `/inspection/camera/image_raw` |
| 검사 결과 | `cell.inspection_results["/World/Parts/picow_00"]` | - |
| 검출 함수 바꾸기 | `cell.detect = 내_함수` (사진 -> dict) | - |
| 자동 검사 끄기 | `cell.auto_inspect = False` | - |
| 트레이 부착 | `cell.lock_tray(True)` (4 개 모두) | `/World/Tray...Lock` 의 `physics:jointEnabled` = True |
| 트레이 분리 | `cell.lock_tray(False)` | 같은 속성 = False (트레이가 자유 물체가 된다) |
| 흡착 on/off | `cell.suction(True)` / `(False)` | SurfaceGripper: `/World/M0609/suction_gripper/SurfaceGripper` |
| 팔 이동 | `for _ in cell.move_to([x, y, z]): world.step()` | 관절 `joint_1` ~ `joint_6` 위치 제어 |
| 포켓 좌표 | `cell.pocket_position("pocket_0_0", cfg.TRAYS["break"][0])` (트레이를 안 주면 정상 트레이) | `/World/Tray.../pockets/pocket_<행>_<열>` |

- 트레이는 **잠금(부착)** 상태로 시작한다. 잠금을 풀어도 거치대의 턱(4 mm) 안에 얹혀 있어서 주행 중에 밀리지 않고, 위로 들어 올리면 빠진다.
- 다시 잠글 때는 트레이가 거치대 자리에 놓여 있어야 한다 (다른 곳에 있으면 자리로 끌려간다).
- 흡착은 컵 끝에서 2 cm 안에 있는 물체 하나가 붙는다.

## 검사 박스

![검사 박스](docs/inspection_box.png)

벨트를 덮는 상자(길이 0.28 x 폭 0.50 x 높이 0.30 m)다. 보드는 입구 틈(높이 4 cm)으로 들어와 가운데에서 찍히고 출구 틈으로 나간다.
천장 가운데에 **아래를 똑바로 보는 카메라**, 입구 / 출구 쪽 천장에 **바 조명 2 개**가 있다 (안은 조명 없이는 어둡다).

| 항목 | 값 |
| --- | --- |
| 카메라 | `/World/Cell/InspectionBox/Camera`, 640 x 480, 벨트 위 0.26 m, 초점 거리 24 mm |
| 찍히는 범위 | 벨트 위 227 x 170 mm, **1 픽셀 = 0.355 mm** |
| 사진 방향 | 오른쪽 = +x (보드가 가는 쪽), 위 = +y (로봇 쪽). 사진 한가운데 = 촬영 위치 (-5.067, -7.75) |
| ROS 토픽 | 사진 `/inspection/snapshot` (PcbImage, 보드마다 1 장), 영상 `/inspection/camera/image_raw` (약 10 Hz) |

`run_scene.py` 를 실행하면 검사는 저절로 돈다 (`PicowCell._inspection_step`):

1. 보드가 촬영 위치에 오면 벨트를 세운다 (`cell.board_in_box()`. 실물의 포토 센서 역할)
2. 0.5 초 기다렸다가 사진을 찍고 `cell.detect(사진)` 을 부른다
3. 결과를 `cell.inspection_results[보드 경로]` 에 넣고 벨트를 다시 돌린다 -> 보드는 스토퍼로 가고 팔이 집는다

![검사 카메라 사진](docs/inspection_camera.png)

지금 들어 있는 `detect_board()` 는 **자리표시용**이다: 어두운 벨트에서 초록색 픽셀을 찾아 보드 중심 / 크기 / 촬영 위치에서 벗어난 거리(mm)를 돌려준다.
팀의 검출 모델을 쓰려면 `cell.detect = 내_함수` 로 바꾼다 (입력: RGB 사진 numpy 배열, 출력: dict).
비전 PC 는 `/inspection/snapshot` 을 받아 판정한다 (팀 규약: [docs/team_interface.md](docs/team_interface.md)).

## 정상 / 불량 보드 촬영 (YOLO 용)

`assets/PicoW_asset/` 의 STEP 15 개를 종류별로 벨트에 올려, 검사 박스 카메라로 찍는다.

```bash
isaac_python build_pcb_assets.py        # 처음 한 번: STEP -> assets/pcb/<종류>/*.usd (15 개, 몇 분)
isaac_python run_normal.py              # 정상 보드만
isaac_python run_break.py               # 파손 보드만
isaac_python run_missing.py             # 부품 누락 보드만
isaac_python run_assemble_error.py      # 조립 불량 보드만
```

| 파일 | 보드 | 사진 저장 폴더 |
| --- | --- | --- |
| `run_normal.py` | `PicoW_normal` (1 종. 벨트 위 3 개가 모두 같다) | `captures/normal/` |
| `run_break.py` | `PicoW_Break1 ~ 5` 중 3 개 | `captures/break/` |
| `run_missing.py` | `PicoW_missing1 ~ 6` 중 3 개 | `captures/missing/` |
| `run_assemble_error.py` | `PicoW_AssembleError1 ~ 3` | `captures/assemble_error/` |

- 네 파일은 옵션만 다르고 모두 `run_scene.py` 를 실행한다 (`--pcb 종류 --variants 번호 --save-images 폴더`).
  그래서 `--headless`, `--amr-at-dock --demo`, `--no-ros` 같은 옵션을 그대로 붙여 쓸 수 있다.
- **벨트에는 3 개까지 올라간다.** Break(5 개), missing(6 개)의 나머지는 번호를 바꿔 한 번 더 실행한다:
  `isaac_python run_missing.py --variants 4,5,6` (또는 파일 맨 위의 `VARIANTS` 를 고친다).
  `--feed` 를 붙이면 보드가 계속 나오므로 고른 번호가 차례로 모두 지나간다.

### 팀 규약 모드 (`--team`) = cell_manager / 비전 PC 와 통합

```bash
source ~/pcb_ws/isaac/isaac_env.sh
isaac_python run_scene.py --team        # 보드 0 개, 벨트 멈춤으로 시작. cell_manager 의 신호대로 움직인다
```

Isaac 이 맡는 것: ③ `/sim/spawn_one` (보드 소환), ④ `/conveyor/run` (벨트), ⑤ `/inspection/camera/image_raw` (영상),
⑥ `/inspection/snapshot` (사진 한 장 + pcb_id), ⑧ `/conveyor/at_work` (스토퍼 도착), ⑨ `/robot/sort` (분류 액션), ⑭ `/sim/ground_truth` (정답).
자세한 동작은 **[docs/team_interface.md](docs/team_interface.md)**, 인터페이스 정의는 `~/pcb_ws/src/pcb_interfaces` (초안).

AMR 리프트 위 트레이 4 개 (앞 +x 에서 뒤로, 번호 = 팀 규약 라벨): **0 정상 `/World/Tray` (초록 턱)**, **1 파손 `/World/TrayBreak` (빨강)**,
**2 누락 `/World/TrayMissing` (노랑)**, **3 조립 불량 `/World/TrayAssembleError` (파랑)**.

- `--team` 은 `--amr-at-dock` 을 저절로 켜고, `--demo` / `--feed` 는 끈다. `--no-ros` 와는 같이 쓸 수 없다.
- `--team` 이 아니어도 ROS 를 켜면 위 토픽 / 서비스 / 액션이 모두 열린다 (처음 보드 3 개의 pcb_id 는 -1).
- 지난 방식 (`--sort`, `/inspection_image` -> `/inspection_result`) 은 [backup/vision_v1_20261127/](backup/vision_v1_20261127/README.md).

### 보드 계속 공급 (`--feed`) / 정상 + 불량 섞기 (`--pcb mixed`)

```bash
isaac_python run_scene.py --amr-at-dock --demo --feed --pcb mixed          # 무작위로 계속
isaac_python run_scene.py --feed --pcb mixed --save-images captures/mixed  # 팔 없이 검사 사진만 계속 모으기
```

- `--feed`: 벨트가 돌고 있고, 벨트 위 보드가 3 개(`cell_config.FEED_MAX_ON_BELT`)보다 적고, 벨트 시작 쪽 자리(0.17 m)가 비어 있으면
  새 보드(`/World/Parts/feed_0001` ...)를 놓는다. 팔이 집어 가지 않으면 벨트 위에 3 개가 쌓인 채로 멈춘다.
- `--demo` 와 같이 쓰면 데모가 끝나지 않는다. 트레이 포켓 10 개가 다 차면 트레이 위 보드를 치우고(= AMR 이 실어 가고 빈 트레이로 돌아온 셈) 첫 포켓부터 다시 담는다.
- `--pcb mixed`: 보드마다 정상(확률 `cell_config.FEED_NORMAL_RATIO` = 0.5) 또는 불량 14 종 중 하나를 무작위로 고른다.
  처음 벨트 위 3 개도 이렇게 고른다. `--seed 1` 처럼 주면 매번 같은 순서로 나온다.
- 이름표(검사 결과의 `"label"`, 사진 파일 이름)는 STEP 이름 그대로다: `PicoW_normal`, `PicoW_Break3`, `PicoW_missing5` ...
- `--pcb` 없이 `--feed` 만 쓰면 기본 Pico W 보드가 계속 나온다.
- 새 보드는 실행 중에만 있다 (씬 파일에 저장하지 않는다). Stop -> Play 하면 처음 3 개로 돌아간다.
- 사진은 보드가 박스 가운데에 멈췄을 때 한 장씩 저장된다: `<보드 이름>_<실행 시각>_<번호>.png` (640 x 480).
  화면 없이 찍고 끝내려면 `--headless --quit-when-inspected` 를 붙인다.
- YOLO 로 판정하는 방법은 세 가지다: 저장된 png 를 쓰거나, ROS 토픽 `/inspection/snapshot` 을 구독하거나,
  `run_scene.py` 안에서 `cell.detect = 내_함수` 로 바꿔 끼운다. 판정 결과는 `cell.inspection_results[보드 경로]` 에 들어간다
  (보드 이름은 그 안의 `"label"`).
- 불량 보드도 충돌 모양은 정상 보드와 같은 상자(21 x 51 x 0.97 mm)다. 떨어져 나간 조각은 보드와 한 몸으로 움직인다.
- 모든 보드는 STEP 좌표의 같은 점(PCB 판 한가운데)을 원점으로 맞춘다 (`cell_config.PCB_STEP_ORIGIN_MM`).

## AMR / Nav2

AMR 과 ROS 그래프는 예제 그대로다: `/cmd_vel`, `/chassis/odom`, `/tf`, `/front_2d_lidar/scan`, `/back_2d_lidar/scan`, `/clock`.
(팀 규약 토픽 / 서비스 / 액션이 추가됐다: [docs/team_interface.md](docs/team_interface.md))
시작 위치도 예제와 같아서(-6, 0, yaw 0) `iw_hub_navigation` 의 params 를 그대로 쓸 수 있다.

```bash
# 터미널 2 (ros_set 한 뒤)
ros2 launch iw_hub_navigation iw_hub_navigation.launch.py \
    map:=$HOME/pcb_ws/isaac/picow_cell/nav/picow_cell_map.yaml
```

- 셀 앞 정차 위치(Nav2 목표): **x -4.0, y -6.5, yaw 0** (`cell_config.AMR_DOCK`, 바닥의 노란 테두리)
  - 이 자리에 서야 트레이가 팔이 닿는 거리(0.60 m)에 온다. 트레이 거치대는 AMR **오른쪽**으로 0.15 m 치우쳐 있으므로 방향(yaw 0)도 맞춰야 한다.
- AMR 옆면과 로봇 받침대 사이 여유는 0.34 m 다. Nav2 가 목표 근처에서 멈칫하면 `footprint_padding` / `inflation_radius` 를 줄이거나 마지막 구간만 직접 `/cmd_vel` 로 붙인다.
- `nav/picow_cell_map.png` 는 예제 지도에 컨베이어와 받침대 자리를 칠한 것이다. 배치를 바꾸면 `build_scene.py` 가 다시 만든다.

## 배치 (월드 좌표, m)

| 항목 | 값 |
| --- | --- |
| AMR 시작 / 정차 | (-6.0, 0.0) / (-4.0, -6.5), 둘 다 yaw 0 |
| M0609 base_link | (-4.257, -7.25, 0.65) 받침대 위, yaw 0 |
| 컨베이어 | x -5.707 ~ -3.707, 중심선 y -7.75, 벨트 윗면 z 0.8905, 물건은 +x 로 이동 (0.1 m/s) |
| 검사 박스 = 촬영 위치 | 벨트 윗면 (-5.067, -7.75, 0.8905). 박스는 x -5.207 ~ -4.927, 윗면 z 1.20 |
| 보드 3 개 (시작) | x -5.298, -5.468, -5.638 (박스 입구 앞, 0.17 m 간격) |
| 스토퍼 = 집는 자리 | 보드 윗면 가운데 (-4.2505, -7.75, 0.8915). 촬영 위치에서 0.82 m 뒤 |
| 트레이 (정차 시) | 바닥 가운데 y -6.65, z 0.40. x: 정상 -3.987, 파손 -4.167, 누락 -4.347, 조립 불량 -4.527. 포켓 바닥은 +3.5 mm |

## 확인한 것 (`run_scene.py --headless --test`, 27 항목 모두 PASS)

- 벨트: 보드가 0.10 m/s 로 실려 간다
- 검사 박스: 보드가 촬영 위치에서 1.4 mm 안에 멈추고, 사진이 찍히고, 검출한 위치 / 크기가 실제와 맞고(오차 0.1 mm 안),
  검사 뒤 벨트가 다시 간다. 보드 3 개 모두 검사를 거친다
- 팔 + 흡착: 검사를 마친 보드가 스토퍼 앞에 멈추면 집어서 포켓에 놓는다 (포켓 중심에서 0.7 mm 안). 데모는 3 개 연속 성공
- 트레이: 잠금 상태에서는 안 떨어지고, 풀면 들리며, 다시 잠글 수 있다
- AMR: `/clock`, `/chassis/odom`, `/tf`, 라이다 2 개, 검사 카메라 영상 토픽이 나오고 `/cmd_vel` 로 직진·회전한다.
  주행 중 트레이는 자리에서 0.2 mm, 담긴 보드는 포켓 중심에서 0.7 mm 안에 있다
- 확인하지 않은 것: **Nav2 로 정차 위치까지 실제 주행** (지도와 목표 좌표만 준비), GUI 로 띄운 실행
- 정상 / 불량 보드 변환(`build_pcb_assets.py`, 15 개 모두 성공)과 `--feed --pcb mixed --amr-at-dock --demo`:
  화면 없이 15 분 동안 보드 32 개가 나오고 31 개를 모두 포켓에 넣었다 (포켓 중심에서 0.7 mm 안). 트레이는 10 개마다 3 번 비웠다
- `--sort --feed --pcb mixed` + 더미 판정 노드 (지금은 backup, ROS 도메인 99): 15 분 동안 27 개를 분류해 27 개 모두 판정대로 담았다
  (판정 = 이름표 정답, 포켓 중심에서 1.1 mm 안). 불량 / 정상 트레이를 한 번씩 비우고 다시 담았다
- 확인하지 않은 것: 종류별 실행 파일(`run_normal.py` 등)과 GUI 에서의 `--feed` / `--team`

![트레이에 담긴 보드](docs/tray_with_boards.png)

## 알아 둘 점

- **컨베이어를 0.5 배로 줄였다.** 원본은 벨트 높이가 1.78 m 라 M0609(도달 0.9 m)가 벨트와 AMR 위 트레이를 둘 다 닿을 수 없다. `cell_config.CONVEYOR_SCALE` 로 바꿀 수 있지만 높이·거리도 같이 맞춰야 한다.
- **컨베이어 옆면의 투명 아크릴 덮개를 회색 판으로 바꿨다.** 투명 재질이 있으면 벨트를 위에서 수직으로 내려다보는 카메라에
  벨트와 보드가 새까맣게 찍힌다 (Isaac Sim RTX 렌더러의 굴절 처리 문제). 검사 카메라를 위해 `build_scene.py` 가 재질을 바꾼다.
- **벨트 위 보드는 3 개까지다.** 검사 박스 뒤(상류)로 벨트가 0.48 m 밖에 없다. 더 필요하면 보드를 벨트 시작점에 새로 놓아 주는 코드가 필요하다.
- 보드는 "잠들지 않게"(`sleepThreshold = 0`) 해 두었다. 벨트가 서 있는 동안 보드가 잠들면 벨트를 다시 돌려도 안 따라간다.
  보드를 직접 추가할 때도 같은 설정을 넣어야 한다.
- 촬영 위치에 보드가 왔는지는 시뮬레이션의 실제 위치로 판단한다 (카메라로 판단하는 것이 아니다). 실물에서는 포토 센서가 할 일이다.
- 컨베이어 양옆에 벨트 위로 솟은 기둥이 있다. 로봇과 스토퍼는 두 기둥 사이 한가운데에 두었다 (끝에 두면 팔이 기둥에 걸린다).
- 스토퍼는 벨트 위로 2 mm 만 나와 있다. 흡착 컵이 보드보다 넓어서, 높으면 컵이 스토퍼에 걸린다.
- 씬을 GUI 에서 저장할 때: AMR 을 옮겼다면 `/World/Tray` 도 같이 옮겨야 한다 (트레이는 AMR 의 자식이 아니라 별도 물체).
- `--amr-at-dock` 은 실행 중에만 AMR 을 옮긴다. 씬 파일은 바뀌지 않는다.
- 데모의 팔 이동은 Lula IK 로 직선 보간만 한다 (장애물 회피 없음). 벨트 -> 트레이는 로봇 정면 경유점을 거친다.
