# 다른 PC 로 옮기기 (2026-12-03)

## 한 번에 옮기기
1. 이 PC: `bash ~/scara_cell/tools/make_bundle.sh` -> `~/scara_bundle_<날짜>.run` 파일 하나 (시험 기록 포함). 기록을 빼려면 `--no-logs`.
2. 그 파일(과 `.sha256`)을 새 PC 로 복사 (USB 등).
3. 새 PC: `bash scara_bundle_<날짜>.run`
   - 홈 폴더에 `scara_cell`, `scara_description` 을 푼다 (이미 있으면 `.bak_<시각>` 으로 옮겨 둔다). 다른 곳: `SCARA_DEST=<폴더> bash ...`
   - 이어서 `scara_cell/tools/install_on_new_pc.sh` 가 자동으로 돈다: Isaac Sim·GPU·ROS·패키지 확인, 경로 맞추기, 짧은 시험 2 개(약 1 분)로 이 PC 결과와 비교.

## 새 PC 에 미리 있어야 하는 것
- Ubuntu 24.04, NVIDIA 드라이버, **Isaac Sim 5.1.0** (`~/isaacsim`. 다른 곳이면 `ISAACSIM_PATH=<폴더> bash ...` 로 실행하면 연결해 준다)
- ROS 2 Jazzy (`/opt/ros/jazzy`, ROS 버전 셀에만)
- `python3-opencv python3-matplotlib python3-numpy fonts-nanum` (없으면 설치 스크립트가 물어본다)
- 인터넷 (RealSense D455 모델을 실행할 때 받는다)

## 경로
- 셀 코드는 `scara_cell` 폴더 기준이고, `scara_description` 은 그 옆에서 찾는다 (다른 곳이면 환경변수 `SCARA_DESC_DIR`).
- `scara_description` (그리퍼 세션 결과물, 2026-12-03 상태 그대로) 에는 만든 PC 경로 `/home/rokey/...` 가 박혀 있어서 설치 스크립트가 새 경로로 바꾼다.
- 로봇 USD 는 경로 없이 그대로 쓴다. 2모듈 그리퍼 URDF 는 설치 때 새 경로로 다시 만든다.

## 원래 환경에 넣을 때
- 좌표: 코드는 **로봇 베이스 = 월드 원점** 기준 (`scara_kin.fk`, `cell_config.py` 의 벨트·카메라·트레이). 로봇이 다른 자리면 그 변환을 한 군데 넣는다 (ROS 라면 TF `world -> scara_base`).
- 고정 베이스 로봇을 다른 위치에 참조로 넣을 때 베이스 고정 관절이 원래 자리에 묶이지 않는지 먼저 확인 (이 셀은 원점에서만 써 봤다).
- 로봇 USD: 한 장 그리퍼 `scara_description/urdf/scara_gripper/scara_gripper.usd` (ROS 버전 있음), 2모듈 `scara_cell/robot/scara_dual_gripper/scara_dual_gripper.usd` (한 프로세스 셀 `run_dual_cell.py` 만, 받침 30 mm 포함).
- ROS 토픽: 내는 것 `/scara/joint_states`, `/conveyor/joint_states`, `/conveyor/latch` / 받는 것 `/scara/joint_trajectory` (시작 시각이 찍힌 궤적), `/scara/gripper/command` / 비전 `/vision/pcb_poses` + TF.
- 실험으로 정한 값: `cell_config.py`, `ros/scara_picker_node.py` (T_DOWN 0.14 / T_HOLD 0.15 / T_UP 0.12 s, GRIP_ON_EARLY), `robot/dual_gripper_params.json`, `run_dual_cell.py` 옵션. 근거: `test_logs/TEST_INDEX.md`, `docs/*.pdf`.
- 아직 가정값: 관절 최대 속도·가속도 (Epson 카탈로그 아님), 2모듈 헤드·구동부 치수, 패널 열·줄 간격.
