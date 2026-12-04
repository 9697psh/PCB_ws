# SCARA 단위 시험 셀: 컨베이어 트래킹 (Isaac Sim 5.1)

PCB(Pico W)가 무작위 자세로 연달아 컨베이어에 올라오고, 벨트는 멈추지 않습니다. 동작 순서는 다음과 같습니다.

1. 벨트 상류 기둥에 고정한 **RealSense D455** (Isaac Sim 에셋 `rsd455.usd`, 컬러 OV9782 1280×800) 영상으로 PCB의 위치와 방향(USB 쪽)을 찾습니다.
2. 찾은 위치를 벨트 엔코더 기준으로 추적합니다.
3. SCARA(Epson GX4-A351)가 PCB를 만날 시각을 계산해 그 위로 갑니다.
4. **벨트 속도로 같이 움직이며** 내려가서 집습니다.
5. 올바른 방향(보드 +y, 즉 USB 쪽이 월드 +y)으로 돌려 트레이 6칸에 놓습니다.
6. 6칸이 차면 컨테이너가 빠지고 빈 컨테이너가 들어옵니다.

동작 원리(각도 검출, 방향 맞추기, 속도 맞추기)와 코드 위치는 [docs/how_it_works.md](docs/how_it_works.md)에 정리했습니다.

**그리퍼 (2026-12-03부터):** 흡착 그리퍼 세션이 만든 `~/scara_description/urdf/scara_gripper/scara_gripper.usd`(컵 A·B Surface Gripper)와 `tools/vacuum_gripper.py`를 경로로 참조합니다. 기본은 실제 흡착(`--gripper vacuum`)이고, 비교용으로 예전 가상 흡착(`--gripper virtual`)도 남겨 두었습니다. 흡착 순간 밀봉 검사(컵 중심이 칩 안), 컵 입술 높이, J3 처짐을 기록합니다. 시험할 때마다 그리퍼 파일 지문이 `gripper_version.txt`에 남습니다. 비교 결과: [test_logs/20261203_gripper_compare/COMPARE.md](test_logs/20261203_gripper_compare/COMPARE.md)

## 실행 1: ROS 2로 나눈 구성 (실제 장비와 같은 구조)

| 프로세스 | 파일 | 실제 장비에서는 |
|---|---|---|
| 시뮬레이터 | `ros/sim_cell_ros.py` (Isaac Sim) | realsense-ros, 컨베이어 엔코더, Epson 컨트롤러, 흡착기 |
| 비전 노드 | `ros/vision_node.py` | 그대로 씀 |
| 피커 노드 | `ros/scara_picker_node.py` | 그대로 씀 |

터미널 두 개에서 각각 실행합니다. 첫 번째 터미널은 ROS를 source하지 않은 새 터미널이어야 합니다.
```bash
~/scara_cell/ros/run_sim.sh
```
```bash
~/scara_cell/ros/run_nodes.sh
```

**주요 토픽**
- 카메라: `/camera/color/image_raw`, `/camera/color/camera_info`, 고정 TF `world → camera_link → camera_color_optical_frame`
- 엔코더·로봇·흡착·컨테이너 상태: `/conveyor/joint_states`, `/scara/joint_states`, `/scara/gripper/state`, `/container/state`
- 비전 결과: `/vision/pcb_poses` (PoseArray, 촬영 시각 기준) + TF `pcb_det_<n>`, 디버그 영상 `/vision/debug_image`
- 로봇 명령: `/scara/joint_trajectory` (시작 시각이 찍힌 궤적), `/scara/gripper/command`
- 평가용: `/sim/events` (JSON), `/scara/pick_target`

다른 PC의 ROS 토픽과 섞이지 않게 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`로 실행합니다. 팀 네트워크와 연결할 때는 이 값을 바꾸면 됩니다.

## Epson 컨베이어 트래킹 에뮬레이터

피커 노드 대신 Epson 컨트롤러의 동작을 흉내 내는 노드로 돌릴 수 있습니다. 엔코더 래치, `Cnv_QueAdd` 큐, 구역 대기, `Jump Cnv_QueGet`, 오류 4406을 SPEL+ 공식 예제 흐름 그대로 따릅니다.
```bash
~/scara_cell/ros/run_nodes.sh epson
```
- 비전 쪽에서 몇 번 평균한 뒤 큐에 등록할지는 `register_after`로 정합니다. 기본 8, 1이면 공식 예제처럼 처음 검출을 바로 등록합니다.
- 실제 장비용 SPEL+ 초안: [spel/PickParts.prg](spel/PickParts.prg), 설명과 확인할 점: [spel/README.md](spel/README.md)
- 조사 내용과 비교 결과: [docs/epson_conveyor_tracking_notes.md](docs/epson_conveyor_tracking_notes.md)

## 시험 기록 남기기

모든 시험은 `tools/run_test.sh`로 돌립니다. 시험마다 `test_logs/<날짜_시각>_<이름>/` 폴더에 다음을 남기고, [test_logs/TEST_INDEX.md](test_logs/TEST_INDEX.md)에 한 줄 요약을 덧붙입니다.
- 명령, 설정 사본(`cell_config_snapshot.py`), 카메라 보정값
- 로그 전부, 보고서(`report.json`)
- 장면 사진(`scene/`), 비전 검출 사진(`vision/`)

```bash
~/scara_cell/tools/run_test.sh ros_baseline ros --duration 60 --seed 1
```
Epson 에뮬레이터로 돌릴 때는 앞에 `PICKER=epson`을 붙입니다(옵션은 `PICKER_ARGS="-p register_after:=8"`).
```bash
~/scara_cell/tools/run_test.sh cell_fast cell --duration 90 --vision gt --interval 1.0 1.4
```
```bash
~/scara_cell/tools/run_test.sh d455_accuracy vision --n 25 --seed 11
```
기록 스크립트를 만들기 전의 시험(T01~T14)은 [test_logs/20261203_archive_before_recording/ARCHIVE.md](test_logs/20261203_archive_before_recording/ARCHIVE.md)에 모았습니다.

## 실행 2: 한 프로세스 버전 (빠른 실험용)

```bash
~/isaacsim/python.sh ~/scara_cell/run_scara_cell.py
```
화면으로 보면서 계속 돕니다.

```bash
~/isaacsim/python.sh ~/scara_cell/run_scara_cell.py --headless --duration 60 --report ~/scara_cell/out/report.json --snapshot ~/scara_cell/out/snap --vision-debug ~/scara_cell/out/vdbg
```
화면 없이 60초 돌리고, 보고서와 장면 사진, 검출 사진을 남깁니다.

```bash
~/isaacsim/python.sh ~/scara_cell/run_scara_cell.py --headless --duration 90 --vision gt --interval 1.0 1.4
```
카메라 렌더링 없이 빠르게 돌립니다(정답값 + 잡음). 처리량 한계를 볼 때 씁니다.

| 옵션 | 뜻 |
|---|---|
| `--duration S` | 시뮬레이션 S초 후 종료 (화면 없이 돌릴 때 기본 60) |
| `--belt-speed V` | 컨베이어 속도 m/s (기본 0.08) |
| `--interval A B` | PCB 투입 간격 범위 s (기본 1.6 ~ 2.6) |
| `--vision camera\|gt` | camera: 카메라 영상 검출 (기본) / gt: 정답값 + 잡음 (빠름) |
| `--vision-debug DIR` | 검출 결과(테두리, USB 방향 화살표)를 그린 카메라 사진 |
| `--snapshot DIR` | 장면 사진 (옮기는 중, 컨테이너가 찼을 때, 끝) |
| `--speed S` | 로봇 궤적 속도·가속도 배율 |
| `--seed N` | 난수 씨앗 |

## 파일

| 파일 | 내용 |
|---|---|
| `cell_config.py` | 배치, 치수, 속도, 카메라, 비전 기준값, 스폰 범위 (값은 모두 여기서 바꿉니다) |
| `scara_kin.py` | SCARA FK/IK, 최소 저크·5차 궤적, 보드와 TCP 사이 좌표 변환 (Isaac Sim 없이도 돕니다) |
| `vision.py` | D455 장착과 보정값 저장(`cam_calib.json`), PCB 검출 (OpenCV): 위치와 USB 방향 |
| `cell_scene.py` | 테이블, 컨베이어(표면 속도), 컨테이너와 트레이, 조명, 로봇, 임시 도구 |
| `run_scara_cell.py` | 실행: Feeder(투입), Tracker(비전 추적), 추적 집기, 놓기, 컨테이너 교체, 측정 |
| `tools/vision_capture.py` | 비전 시험 사진과 정답 만들기 (Isaac Sim) |
| `tools/vision_eval.py` | 비전 정확도 평가 (시스템 python) |
| `tools/run_scara_cell_stopgo_v1.py` | 이전 버전: 벨트를 멈추고 집는 방식 |

## 동작 방식

- **컨베이어:** 벨트는 kinematic 강체에 `PhysxSurfaceVelocityAPI`(표면 속도)를 준 것이라, PCB는 마찰로 벨트를 따라갑니다. 집지 못한 PCB가 벨트 끝에 닿으면 "놓침"으로 셉니다.
- **카메라:** D455 모델을 벨트 위 0.40 m(D455 깊이 최소 거리 약 0.4 m)에 수직 하향으로 고정하고, 0.1초마다 찍습니다.
  - 수평 화각이 약 90°라 시야는 약 0.81 × 0.51 m, 0.63 mm/화소입니다.
  - 에셋은 질량 있는 강체라 고정(kinematic)으로 바꿨고, 인터넷의 Isaac 에셋 서버에서 불러옵니다.
  - 씬을 만들 때 카메라 자세와 내부값을 `cam_calib.json`에 쓰고, 검출은 그 값으로 화소를 벨트 평면 좌표로 바꿉니다. 실제 장비의 카메라 보정 파일과 같은 역할입니다.
  - 검출은 벨트 위 관심 구역(x −0.82 ~ −0.36, 벨트 폭 안)만 씁니다. 화각이 넓어 교체 중인 컨테이너의 보드까지 보이기 때문입니다.
- **검출 (`vision.detect`):**
  1. HSV로 초록 기판 영역을 찾고, 최소 외접 사각형으로 중심과 긴 축을 구합니다.
  2. 방향은 **보드 끝 바깥으로 튀어나온 USB 커넥터**(흰 화소)로 정합니다.
  3. USB 단서가 애매하면 RF 실드(10×12 mm 은색 사각)가 있는 쪽을 −y로 봅니다.
- **추적:** 검출 위치를 벨트 좌표(s = x − 엔코더)로 바꿔 평균합니다. 두 번 이상 본 것만 집기 후보로 씁니다.
- **추적 집기:**
  1. 하류(먼저 빠져나갈 것)부터 집는 구간(x −0.24 ~ −0.03, 빨간 선 두 줄) 안에서 만날 수 있는 PCB를 고릅니다.
  2. 만나는 위치까지 5차 궤적으로 가되, 도착 순간의 속도를 벨트 속도에 맞춥니다.
  3. 0.14초 동안 따라가며 내려가서 흡착하고, 0.12초 동안 따라가며 올라옵니다.

## 비전 정확도 (`tools/vision_eval.py`, 정지한 보드)

| 카메라 | 보드 수 | 못 찾음 / 방향 반대 / 헛검출 | 위치 오차 평균 / 최대 | 방향 오차 최대 |
|---|---|---|---|---|
| **D455 (0.40 m)** 시드 5 | 40 | 0 / 0 / 0 | 0.54 / 1.15 mm | 0.86° |
| **D455 (0.40 m)** 시드 11 | 100 | 0 / 0 / 0 | 0.53 / 0.84 mm | 0.81° |
| (이전) D435 사양 카메라 0.35 m | 40 | 0 / 0 / 0 | 0.33 / 0.66 mm | 0.81° |

## 셀 시험 결과 (2026-12-03, 헤드리스, 벨트 0.08 m/s)

| 조건 | 투입 | 놓음 | 놓침 | 흡착 실패 | 처리량 | 평균 사이클 | 비전+예측 오차 최대 |
|---|---|---|---|---|---|---|---|
| **D455 카메라 검출**, 간격 1.6~2.6 s, 60 s | 29 | 24 | 1 | 0 | 분당 24.0 | 2.23 s | 0.48 mm / 0.39° |
| 정답값, 간격 1.4~1.8 s, 90 s | 56 | 38 | 13 | 0 | 분당 25.3 | 2.21 s | 0.14 mm |
| 정답값, 간격 1.0~1.4 s, 90 s | 75 | 37 | 30 | 0 | 분당 24.7 | 2.26 s | 0.14 mm |

- 지금 설정에서 **로봇 처리량은 분당 약 25장에서 포화**됩니다. 교체가 없는 사이클은 약 1.6~1.9 s입니다.
- 6장마다 있는 컨테이너 교체 사이클은 약 3.7 s이고, 교체 중에 지나가는 PCB는 놓칩니다. 위 D455 시험의 놓침 1장도 교체 중에 나왔습니다.
- D455 영상 촬영과 검출에 한 번에 약 110 ms(렌더링 포함)가 걸려, 헤드리스에서 실시간보다 조금 느리게 돕니다.

## 아직 임시인 것

| 항목 | 지금 | 나중에 |
|---|---|---|
| 그리퍼 | **가상 흡착**: TCP가 집는 자리 ±3 mm 안이면 보드를 TCP에 고정. 치수와 보드-TCP 관계는 `~/scara_description/gripper_params.json`을 따릅니다 | 개발 중인 흡착 그리퍼로 `VirtualSuction`만 바꿉니다. 놓은 오차와 흡착 시간을 다시 재야 합니다 |
| 관절 속도·가속도 한도 | `J_VMAX`, `J_AMAX`는 **가정값** | Epson GX4 카탈로그 값으로 바꾸면 처리량 숫자가 달라집니다 |
| 카메라 | D455 컬러 영상만 사용, 잡음 없음. 좌표는 같은 스크립트 안에서 바로 넘깁니다 (ROS/TF 없음) | 깊이(뒤집힘·겹침 확인), 영상 잡음과 노출 변화, ROS 2 토픽/TF로 내보내기 |
| 엔코더 | 벨트 속도를 정확히 압니다 | 실제 엔코더 값과 카메라 촬영 시각 지연 보정 |
| 컨테이너 교체 | 같은 컨테이너가 빠졌다가 비워져 돌아옵니다 | 교체 중 놓침을 줄이려면 2단 버퍼나 교체 로봇 |

실행 중에 강체 prim을 지우면 물리 뷰가 깨집니다. 그래서 다 찬 보드와 놓친 보드는 화면 밖 바닥으로 옮긴 뒤 숨깁니다.
