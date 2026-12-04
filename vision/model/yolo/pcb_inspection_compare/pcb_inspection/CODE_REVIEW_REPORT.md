# PCB 불량 검사 프로젝트 코드 검토 보고서

- 작성일: 2026-11-30
- 대상: `~/vision/model/yolo/pcb_inspection_compare/pcb_inspection` (18개 파일)
- 비교 대상(읽기 전용): `~/cobotD1_ws/rokey_cobot_D1/src/basic/suhyeong/프로젝트/pcb_ws`
- 원본 백업: `backup_review_20261130/` (수정 전 파일 그대로)
- 팀 프로젝트 원본은 **수정하지 않았다.** 팀 쪽 변경은 9장에 제안으로만 기록한다.

> **검증 수준 구분**
> - ✅ 실행 검증: 실제로 실행해 결과를 확인함
> - 🔶 가상 데이터 검증: 인공(NumPy) 데이터로만 확인함. 실제 성능 수치가 아님
> - ⬜ 미검증: 실제 데이터 / 장비 / 사용자 PC 터미널이 필요함

---

## 1. 현재 PC 실행 환경

### 1-1. 이번 작업에서 사용한 환경

이번 세션에는 사용자 PC 터미널(셸) 실행 도구가 없었다. 파일 읽기/쓰기는 데스크톱 앱 폴더 연결로 했고,
테스트는 **별도의 클라우드 작업 공간**에 같은 코드를 복사해 실행했다.

| 항목 | 사용자 PC (보고 내용) | 테스트 실행 환경 (클라우드) |
| --- | --- | --- |
| OS | Ubuntu | Linux |
| Python | 3.12.3 (`~/venvs/pcb`) | 3.13 (venv) |
| PyTorch | 설치됨 | 2.15.0 (CPU) |
| torchvision | 설치됨 | 0.29.2 |
| Ultralytics | 설치됨 | 8.4.222 |
| NumPy / SciPy | 설치됨 | 2.5.5 / 1.18.1 |
| OpenCV | 설치됨 | 4.x (headless) |
| GPU | ⬜ 미확인 | 없음 (CPU만) |
| ROS2 Jazzy / rclpy | 설치됨 (보고) | 없음 → 가짜 모듈로 대체 시험 |
| Isaac Sim 5.1 | `~/isaacsim` | 없음 |

**사용자 PC에서 직접 확인해야 하는 항목** (11장 명령어 참고): GPU, `pip check`, `ros2 pkg list`,
`pcb_interfaces` Import, Isaac Sim 실행.

### 1-2. 폴더에서 직접 확인한 사실

- 비전 프로젝트는 **Git 저장소가 아니다** (`.git` 없음). 그래서 수정 전 백업 폴더를 따로 만들었다.
- `config.py`의 데이터 경로 `data_zoom/`, 저장 경로 `/home/rokey/yolo_patch_batch/`는 **모두 존재하지 않는다**.
  새 파이프라인용 데이터(Replicator RGB-D 세션)와 가중치는 아직 없다.
- 기존 `data/`, `weights/`, `runs/`는 이전(v1) 640×480 RGB 데이터다 (YOLO 348장, PatchCore 152장, test 70장).
  Depth / Instance ID / Ground Truth JSON이 없어 새 RGB-D 파이프라인에는 사용할 수 없다. **삭제하거나 변경하지 않았다.**
- 팀 `pcb_ws`:
  - `install_isaac/pcb_interfaces/lib/python3.11/` 만 있다. **Python 3.12용 빌드(`install/`)는 없다.**
  - `isaac/picow_cell/scenes/` 폴더가 없다 (씬 USD 미생성). `build_scene.py`, `build_interfaces_isaac.sh`도 이 폴더에는 없다.
  - 홈 폴더 목록에 `~/pcb_ws`가 **보이지 않는다** → `isaac_env.sh`와 `cell_config.py`의 기존 경로가 깨져 있을 가능성이 높다 (9장). 심볼릭 링크는 목록에 안 보일 수 있으므로 `ls -la ~/pcb_ws`로 확인 ⬜.

---

## 2. 발견한 오류 목록

심각도: 🔴 실행 불가 / 결과 오류, 🟠 판정 논리 오류, 🟡 성능 / 유지보수

| # | 심각도 | 파일 | 오류 | 상태 |
| --- | --- | --- | --- | --- |
| E1 | 🔴 | inspection_node.py | 실제 `PcbImage`에 없는 `line_id`, `board_type`를 필수로 요구 → **노드 시작 즉시 RuntimeError** | 수정 ✅ |
| E2 | 🔴 | inspection_node.py | 검사 시 `msg.board_type`, `msg.line_id` 접근 → 모든 PCB가 AttributeError → error | 수정 ✅ |
| E3 | 🔴 | config.py / 팀 Isaac | 팀 카메라 실제 640×480, f=24 mm인데 config는 1280×960, f=70.5 mm → `align_board`, 노드가 **모든 스냅샷을 해상도 오류로 거부** | 설정 전환 기능 추가 ✅ / 카메라 변경은 팀 요청 |
| E4 | 🔴 | 팀 Isaac | Depth, CameraInfo **미발행** → rgbd_full은 항상 Depth 없음 → 재검사 | 팀 요청 (9장) |
| E5 | 🔴 | config.py | `ISAAC_CELL_DIR = ~/pcb_ws/...` (실제 경로와 다름) | 수정 ✅ |
| E6 | 🔴 | config.py | `SAVE_DIR=/home/rokey/yolo_patch_batch` (존재하지 않음, 절대 경로 하드코딩) | 수정 ✅ |
| E7 | 🟠 | run_inspection.py | 팀 트레이 코드(불량 종류)를 **수리 가능성 판정**에 묶음 → 수리 근거가 없으면 불량 종류가 확실해도 /vision/result 미발행. 두 코드 체계 혼용 | 수정 ✅ |
| E8 | 🟠 | ipc_acceptability.py | PatchCore 이상이면 **이미 확인된 불량이 있어도** "설명 안 된 이상"으로 재검사 → 불량 PCB 대부분 재검사 | 수정 ✅ |
| E9 | 🟠 | ipc_acceptability.py | 파손은 패드/회로/기판 손상 미확인 시 항상 `unknown` → 파손 PCB는 항상 재검사. (이 정보는 "불량 여부"가 아니라 "수리 가능성" 정보) | 수정 ✅ |
| E10 | 🟠 | ipc_acceptability.py | 조립불량 점수 = max인데, 다른 항목 측정 누락 시 이미 불량(defect)인 결과까지 `unknown`으로 내림 | 수정 ✅ |
| E11 | 🟠 | slots.py | 매칭된 부품도 IoU < 0.3이면 `uncertain`/`present=None` → **위치가 많이 틀어진 부품(=조립불량)이 재검사**로 빠짐 | 수정 ✅ |
| E12 | 🟠 | slots.py | 정사각형 부품(종횡비 < 1.2)은 각도 계산 안 함 → 회전 측정 항상 불가 → 재검사. 원형 부품의 "측정 불필요"와 "측정 불가"를 구분하지 않음 | 수정 ✅ |
| E13 | 🟠 | slots.py / run_inspection.py | YOLO를 `conf=0.25`로 실행한 뒤 0.25 미만을 "낮은 신뢰도"로 분류 → 목록이 항상 비어 **누락과 YOLO 미검출을 구분 불가** | 수정 ✅ |
| E14 | 🟠 | align.py | ECC를 보드 전체로 수행 → 크게 틀어진 부품에 맞춰 보드가 움직여 **실제 조립불량 일부가 보정**될 수 있음 | 수정 ✅ |
| E15 | 🟠 | defect_analysis.py | 균열 길이(`crack_length_mm`) 미구현 → 균열은 항상 측정 누락 | 근사 구현 ✅ |
| E16 | 🟠 | run_inspection.py / run_compare.py | rgbd_full에 K 행렬을 `--camera-k`로만 받음. 촬영 시 저장한 `camera_params.json` 미사용 → K 없으면 Depth 검사 불가 | 수정 ✅ |
| E17 | 🟠 | depth_geom.py | Depth 단위 확인 없음 (mm Depth를 m로 처리하면 높이가 1000배) | 수정 ✅ |
| E18 | 🟠 | inspection_node.py | Depth/CameraInfo 구독이 TRANSIENT_LOCAL → VOLATILE 발행자(ROS2CameraHelper 등)와 **연결 안 됨** | 수정 ✅ |
| E19 | 🟠 | inspection_node.py | 중복 판정 방지가 타임스탬프 기준만 → 같은 pcb_id가 다른 경로로 오면 결과 2번 발행 가능 | 수정 ✅ |
| E20 | 🟠 | 전체 | `validated: false` → 모든 PCB 최종 재검사 (설계 의도) → 비교 실험에서 rgbd_full 성능 비교 불가 | 임시 판정 별도 기록 ✅ (validated는 false 유지) |
| E21 | 🟡 | patchcore.py | 부품 클래스마다 WideResNet-50 백본을 따로 생성 → 부품 10종이면 GPU 메모리 / 로딩 시간 10배 | 수정 ✅ |
| E22 | 🟡 | run_inspection.py | 부품별 PatchCore 모델이 없으면 경고 한 줄 → 이후 **모든 PCB 재검사** 원인을 알기 어려움 | 경고 강화 ✅ |
| E23 | 🟡 | config.py | `ROS_RESULT_QOS = None` | 팀 코드 확인 후 설정 ✅ |
| E24 | 🟡 | run_opencv.py | RGB-D 샘플 폴더(`*/capture/rgb.png`) 미지원 | 수정 ✅ |
| E25 | 🟡 | 기존 파일 4개 | `crop_roi.py`, `evaluate.py`, `run_all.py`, `run_yolo_only.py`가 삭제된 config 변수(`LABEL_KO`, `RESULT_DIR`, `YOLO_WEIGHTS`, `select_model` 등) 사용 → 실행 불가 | 18개 범위 밖 → **미수정, 보고만** |
| E26 | 🟡 | thresholds.yaml | `broken` 점수가 `weighted_mean` → 길이 3.6 mm 균열(길이 점수 100)이 작은 면적 점수와 평균되어 38점 → 불량 확정 안 됨(재검사) | **팀 결정 필요** (수치 변경 안 함) |

18개 파일 모두 **Python 문법 오류는 없었다** (원본 `py_compile` 통과). 문제는 파일 간 인터페이스, 실제 팀 환경과의 불일치, 판정 논리였다.

---

## 3. 오류별 원인

- **E1, E2**: inspection_node.py가 팀 확정본(`PcbImage: int32 pcb_id, sensor_msgs/Image image`)이 아닌 가정된 v0.3.1 정의로 작성됨.
- **E3**: 팀 `cell_config.py`는 `INSPECT_CAMERA_RESOLUTION = (640, 480)`, `INSPECT_CAMERA_FOCAL = 24.0`. 비전 config의 목표값(1280×960, 70.5 mm)이 팀 씬에 반영되지 않음.
  실제 스냅샷에서 보드를 검출하니 59×143 px → 20.9 × 50.7 mm (0.355 mm/px)로 팀 설정과 일치함 ✅.
- **E4**: `run_scene.py`는 `Camera.get_rgba()`만 사용하고, `/inspection/depth`, `/inspection/camera_info` 발행 코드가 없음.
- **E5, E6**: 이전 담당자 PC 경로가 남아 있음.
- **E7**: `inspect_full`이 `repairability`(내부 코드)가 normal/repairable/non_repairable일 때만 팀 라벨을 만들었다.
  수리 근거(`verification`)는 외부 확인 정보로만 채워지므로 현재 구조에서는 불량 PCB가 **항상** 재검사가 된다.
- **E8**: `check_anomalies`가 확인된 불량과 PatchCore 이상의 관계를 보지 않았다. 불량 PCB는 거의 항상 PatchCore 이상이므로 재검사로 빠진다.
- **E9, E10**: 수리 가능성 정보와 측정 누락이 "불량 여부"를 덮어썼다.
- **E11, E12, E13**: Slot 매칭 결과를 판정에 쓰는 기준이 실제 불량 형태와 맞지 않았다.
- **E14**: ECC가 보드 전체의 밝기 상관을 최대화하므로, 큰 부품(무선 쉴드 등)이 틀어지면 보드 정렬이 따라 움직인다.
- **E18**: ROS2에서 구독자의 TRANSIENT_LOCAL은 발행자도 TRANSIENT_LOCAL이어야 연결된다.

### "모든 PCB가 재검사로 분류되는 원인" 정리

| 원인 | 정상 PCB | 불량 PCB | 조치 |
| --- | --- | --- | --- |
| `validated: false` | 재검사 | 재검사 | 설계 의도 → 유지. 실험용 임시 판정 별도 기록 |
| Depth / CameraInfo 없음 (팀 Isaac) | 재검사 | 대부분 재검사 | 팀 요청 |
| 카메라 해상도 불일치 | error | error | 설정 전환 기능 추가, 팀 요청 |
| 부품별 PatchCore 모델 없음 | 재검사 | - | 경고 강화 (학습 필요) |
| 회전 측정 불가 (정사각형, 대칭성 미입력) | 재검사 | - | 수정 + Slot Table 입력 필요 |
| PatchCore 이상 = 무조건 재검사 | - | 재검사 | 수정 |
| 수리 가능성 미확정 → 팀 라벨 미발행 | - | 재검사 | 수정 |
| 파손 = 항상 unknown | - | 재검사 | 수정 |
| 틀어진 부품 IoU < 0.3 | - | 재검사 | 수정 |

가상 데이터 확인 🔶: 모든 측정이 가능하고 `validated`를 **메모리 사본에서만** true로 바꾸면 정상 → `acceptable` / 팀 라벨 0,
누락 → `defect` / 팀 라벨 2 (수리 가능성은 근거가 없어 내부 코드 3 재검사)로 분리되는 것을 확인했다. `validated: false`에서는 재검사 사유가 `thresholds_not_validated` 하나만 남는다.

---

## 4. 수정한 파일 목록

| 파일 | 수정 | 비고 |
| --- | --- | --- |
| config.py | ✔ | 경로, 카메라 설정, QoS, 기본값 |
| patchcore.py | ✔ | 백본 공유 |
| generate_dataset.py | TODO만 | 코드 변경 없음 |
| prepare_dataset.py | - | 변경 없음 |
| export_slot_table.py | TODO만 | 코드 변경 없음 |
| train_patchcore.py | - | 변경 없음 |
| train_yolo.py | - | 변경 없음 |
| align.py | ✔ | ECC 영역 제한 |
| slots.py | ✔ | 매칭 / 회전 / 낮은 신뢰도 |
| depth_geom.py | ✔ | Depth 단위 확인 |
| defect_analysis.py | ✔ | 누락 증거, 회전 적용성, 균열 길이 |
| config/thresholds.yaml | - | **수치 / validated 변경 없음** |
| ipc_acceptability.py | ✔ | 이상 설명, 파손 / 형상 판정 |
| repairability.py | - | 변경 없음 |
| run_inspection.py | ✔ | 코드 체계 분리, K 계산, 낮은 신뢰도 |
| run_opencv.py | ✔ | 샘플 폴더, 재검사 키 |
| run_compare.py | ✔ | 샘플별 K, 임시 판정 지표 |
| inspection_node.py | ✔ | 실제 메시지 호환, QoS, 중복 방지 |
| tests/test_synthetic.py | 신규 | 가상 데이터 단위 테스트 (22개) |
| CODE_REVIEW_REPORT.md | 신규 | 이 문서 |

---

## 5. 파일별 변경 내용 및 수정 이유

### config.py
- `PCB_WS` 한 곳에서 팀 작업 공간 경로 관리 (환경 변수 `PCB_WS`로 변경 가능). `ISAAC_CELL_DIR`, `PCB_INTERFACES_SRC`는 여기서 파생. → E5
- `SAVE_DIR` 기본값을 프로젝트 내부 `outputs/rgbd_<preset>`으로 변경, 환경 변수 `PCB_SAVE_DIR`로 변경 가능. → E6
- `CAMERA_PRESET`을 환경 변수 `PCB_CAMERA_PRESET`(zoom / wide)로 선택. 기본값은 목표값 `zoom` 유지.
  **데이터 / 가중치 폴더를 preset별로 분리**(`data_zoom`, `data_wide`)해 해상도가 다른 데이터가 섞이지 않게 함. → E3
- `YOLO_LOW_CONF = 0.05` 추가 (누락 / 미검출 구분용). → E13
- `ROS_RESULT_QOS`(팀 run_scene.py 구독과 동일: RELIABLE+VOLATILE, depth 10), `ROS_SENSOR_QOS`, `ROS_IMAGE_FRAME_ID`, `DEFAULT_LINE_ID`, `DEFAULT_BOARD_TYPE` 추가. → E1, E18, E23
- 실행 시 Isaac 셀 폴더 존재 여부 출력.

### patchcore.py
- `get_backbone()` 모듈 캐시: 같은 백본 / 층 / 장치는 한 번만 생성하고 공유. 두 번째 모델 생성 시간 ≈ 0 s 확인 ✅. → E21
- 전처리, 메타데이터, 저장 형식은 그대로 (기존 학습 / 추론 일치 유지).

### align.py
- ECC를 **PCB 긴 변 가장자리 ±1.5 mm 띠(캐스털레이션 패드 영역)**로 제한 (`ECC_MASK`). 짧은 변(USB 커넥터)은 제외. → E14
- 메타데이터에 `ecc_region` 기록.
- 가상 시험 🔶: 회전 −8°/+4° + 이동, 180° 뒤집힘 정렬 성공. 부품만 0.4 mm 옮긴 경우 정렬 후에도 0.4 mm(±0.08)가 측정됨 → 부품 불량이 정렬로 지워지지 않음.

### slots.py
- 거리 / 클래스 조건으로 매칭되면 `status="matched"`, `present=True`. IoU < 0.3은 `low_iou` 정보로만 기록. → E11
- `mask_info`에 `rect_angle_deg`(90° 주기) 추가. 회전 측정 규칙:
  `rotation_period_deg` 0 = 회전 대칭(측정 불필요, `not_applicable`), 90 = 정사각형, 180 = 직사각형, 그 외 / null = 측정 불가. → E12
- `conf < YOLO_CONF` 검출도 마스크 정보를 계산해 보관하고, 누락 후보 슬롯 위치에 같은 클래스의 약한 검출이 있으면 `low_confidence_match=True`. → E13

### depth_geom.py
- Depth 중앙값이 카메라 높이의 50~150% 범위를 벗어나면 `depth_invalid` (mm Depth, 잘못된 형식 차단). → E17
- 기판 휨 계산이 IPC-TM-650 2.4.22 측정과 다른 영상 근사값이라는 주석 추가.
- 가상 시험 🔶: 부품 높이(0.5~2.6 mm) 오차 < 0.05 mm, 휨 0.3 mm 입력 → 0.3 mm(±0.05) 측정, 누락 부품 위치에서 `supports_missing`.

### defect_analysis.py
- 누락: 약한 YOLO 검출이 있으면 Depth가 지지해도 `cross_checked`가 아니라 `uncertain`(재검사). 증거에 `yolo_low_confidence_match`, `yolo_low_confidence_max` 기록. → E13
- 조립 상태: `rotation_status`, `low_iou`, `not_applicable` 전달. → E12
- 균열 길이: 최소 외접 사각형 긴 변으로 근사(`crack_length_method` 기록, 휘어진 균열은 짧게 측정됨). → E15

### ipc_acceptability.py
- `check_anomalies`: 불량(defect)이 확인된 PCB의 전체 PatchCore 이상, 불량이 확인된 부품의 부품별 이상은 "설명된 이상"으로 처리. 설명되지 않는 이상만 재검사. `unexplained` 값 기록. → E8
  (한계: 이상 지도와 불량 마스크의 **위치**는 아직 비교하지 않음. TODO 7)
- `grade_geometry`: `not_applicable` 항목 제외. 이미 `defect`인 경우 측정 누락으로 등급을 내리지 않음 (max 방식이므로 누락 항목이 결과를 바꾸지 못함). 누락 사유는 `incomplete_measurements`에 기록. → E10, E12
- `grade_damage`: 패드 / 회로 / 기판 손상 미확인은 `repair_unverified`로 옮김 (repairability.py가 이미 같은 항목을 확인함). 작은 파손을 정상 처리하지 않는 규칙은 유지. → E9

### run_inspection.py
- **두 코드 체계 분리** (E7):
  - 불량 여부 / 종류 → `ipc_grade` 기준 → `team_label_candidate`(0 정상, 1 파손, 2 누락, 3 조립불량)
  - 수리 가능성 → `repairability` / `final_code`(0 정상, 1 수리 가능, 2 수리 불가능, 3 재검사)
  - 복합 불량(카테고리 2개 이상)은 `team_label_candidate=None` (임의 트레이 발행 안 함)
  - `classification_requires_review` 추가 (불량 종류 판정의 재검사 여부)
- `provisional_predicted_defect`: 검증 전 기준으로 계산한 임시 판정. 실험 분석용이며 **발행하지 않음**. → E20
- `camera_matrix_from_params()`: Replicator `camera_params.json`으로 K 계산 (fx = f / aperture × W, 정사각형 픽셀). `cameraProjection`과 1% 이내로 교차 확인, Aperture Offset이 있으면 오류. `load_camera_matrix()`가 이 형식도 읽음. 샘플 폴더에 파일이 있으면 자동 사용. → E16
- rgbd_full은 YOLO를 `YOLO_LOW_CONF`로 실행 (판정 기준은 slots에서 `YOLO_CONF`). → E13
- 부품별 PatchCore 모델이 없으면 "모든 PCB가 재검사로 분류된다"는 경고를 명확히 출력. → E22

### run_opencv.py
- `*/capture/rgb.png` 샘플 폴더 지원, `classification_requires_review` 추가. → E24

### run_compare.py
- 샘플별 `camera_params.json`으로 K 자동 계산 (`--camera-k`는 선택). → E16
- rgbd_full은 정식 결과 외에 **`rgbd_full[provisional]`** 행을 별도로 저장 (`Run_Status=provisional_unvalidated`). 정식 지표에는 섞지 않음. → E20
- 재검사 / 오류는 기존과 같이 정상으로 처리하지 않음 (Accuracy 분모 = 전체, False_Pass_Rate = FN / 전체 불량).

### inspection_node.py
- 필수 필드 `{pcb_id, image}`. `line_id`, `board_type`은 메시지에 있으면 검증하고, 없으면 config 기본값 사용 (결과에 `line_board_source` 기록). → E1, E2
- 시작 시 `PcbResult` 상수(NORMAL=0, DAMAGED=1, MISSING=2, MISASSEMBLED=3)가 `TEAM_RESULT_CODES`와 같은지 확인 → 코드 혼용 방지.
- `/vision/result` 발행 조건: `classification_requires_review is False`, status completed, 제한 시간 내, 팀 코드 0~3만. 내부 코드(재검사 3 등)가 섞여 나갈 수 없음.
- QoS: 스냅샷 RELIABLE+TRANSIENT_LOCAL depth 1(팀 약속), 결과 RELIABLE+VOLATILE depth 10(팀 구독과 동일), Depth / CameraInfo BEST_EFFORT+VOLATILE. → E18
- 같은 pcb_id 재수신은 60초 동안 무시. Isaac을 다시 실행하면 pcb_id가 1부터 다시 시작하므로 영구 차단하지 않음. → E19
- **팀 메시지 정의는 변경하지 않았다.**

### TODO만 갱신
generate_dataset.py (씬 USD 없음, 초점 거리는 세션 레이어에만 적용), export_slot_table.py (`rotation_period_deg` 입력 규칙, pxr 필요).

### 변경하지 않은 파일
prepare_dataset.py, train_patchcore.py, train_yolo.py, repairability.py, thresholds.yaml: 연결 시험에서 오류가 없었다.

---

## 6. 실행한 테스트 명령어

모두 클라우드 작업 공간의 프로젝트 사본에서 실행했다 (사용자 PC 아님).

```bash
python -m py_compile *.py                       # 원본 / 수정본 18개 + tests
python config.py ; PCB_CAMERA_PRESET=wide python config.py
python -c "import <모듈>"                        # Isaac / ROS 의존 모듈 제외 14개
python -m unittest tests/test_synthetic.py -v   # 22개
PCB_CAMERA_PRESET=wide python -m unittest tests/test_synthetic.py   # 환경 변수 영향 없음 확인
# 실제 Isaac 스냅샷 3장(data/test, 640x480)으로 detect_board / align_board
# Inspector.inspect() 종단 시험 (YOLO / PatchCore 자리에 가상 출력)
# inspection_node: 팀 실제 msg 정의를 흉내낸 가짜 rclpy / pcb_interfaces로 원본과 수정본 비교
# PatchCore fit / predict / save / load / 백본 공유 (CPU)
# YOLO(yolov8n-seg.yaml, 미학습) retina_masks 마스크 해상도 확인
# run_compare.calculate_metrics 재검사 / 오류 집계
```

---

## 7. 테스트 성공 및 실패 결과

| 시험 | 결과 | 수준 |
| --- | --- | --- |
| 문법 검사 (원본 / 수정본) | 통과 | ✅ |
| 모듈 Import (14개) | 통과 | ✅ |
| thresholds.yaml 로드, `validated: false` 유지 | 통과 | ✅ |
| 실제 Isaac 스냅샷 보드 검출 (wide) | 20.9 × 50.7 mm, 각도 0°, 정렬 성공 | ✅ (3장) |
| 정렬: 회전 / 이동 / 180° / 부품 이동 보존 | 통과 | 🔶 |
| Slot 매칭: 정상 / 누락 / 약한 검출 / 큰 이동 | 통과 | 🔶 |
| Depth: 부품 높이, 휨, mm 단위 차단, 누락 교차 확인 | 통과 | 🔶 |
| 판정: 미검증 기준 → 재검사, 정상 / 누락 / 조립불량 / 파손, 설명 안 된 이상 | 통과 | 🔶 |
| 가상 Replicator 세션 → prepare_dataset → align → slots | 통과 (24장, 정렬 경고 0, 불량 CAD group 분할 누수 없음, 누락 라벨 생성, Instance ID 정렬 일치) | 🔶 |
| K 계산 (camera_params) | 통과 | 🔶 |
| Inspector 종단 (JSON 직렬화 `allow_nan=False`) | 통과, CPU 약 260 ms (YOLO 제외) | 🔶 |
| inspection_node **원본** | `RuntimeError: PcbImage 인터페이스 버전을 확인하세요.` → **E1 재현** | ✅ (가짜 ROS) |
| inspection_node **수정본** | 시작, 기본값 적용, 결과 1회 발행, 중복 2종 차단, 재검사 / 오류 / 복합 불량 / 시간 초과 / 내부 코드 미발행 | ✅ (가짜 ROS) |
| PatchCore 코드 경로 | fit / predict / 저장 / 로드 / 덮어쓰기 방지 / 설정 불일치 차단 통과 | 🔶 (ImageNet 가중치 다운로드가 작업 공간에서 차단되어 무작위 초기화로 시험) |
| YOLO Segmentation 마스크 해상도 | `retina_masks=True` → 입력 크기(917×417) 일치 | ✅ (미학습 모델) |
| run_compare 지표 | 재검사 / 오류를 정상으로 세지 않음 | 🔶 |

**실패 / 미실행**
- 실제 학습 가중치로 검사, GPU 시간 측정, P95: ⬜ (데이터와 가중치 없음, GPU 없음)
- 실제 ROS2 통신, `pcb_interfaces` Import: ⬜ (Python 3.12 빌드 없음, 사용자 PC 터미널 없음)
- Isaac Sim 실행 (generate_dataset, export_slot_table): ⬜

가상 시험은 결과 파일을 남기지 않으며(임시 폴더 사용), **실제 실험 결과로 사용하지 않는다.**

---

## 8. 해결하지 못한 문제

1. **Depth / CameraInfo 미발행** (E4): rgbd_full은 팀 Isaac 수정 전까지 항상 재검사.
2. **카메라 설정 불일치** (E3): 현재 팀 카메라(0.355 mm/px)로는 0402 수동 부품이 약 3×1.5 px. 목표 설정(0.060 mm/px) 반영 필요.
   - 목표 설정의 시야는 77.3 × 58.0 mm. 보드 긴 변(51 mm)이 이미지 세로 방향이므로 **벨트 폭 방향 여유는 ±3.5 mm뿐이다.** 벨트 방향은 ±28 mm로, Isaac 정지 범위(−2~+20 mm)를 수용한다.
3. **pcb_interfaces Python 3.12 빌드 없음** (문제 4): 11장 명령으로 별도 작업 공간에서 빌드 필요.
4. `validated: false` → 정식 판정은 모두 재검사 (의도된 상태). 실험 후 팀이 수치를 검증해야 한다.
5. **재검사 / 복합 불량의 /vision/result 처리 규약 미확정**: 현재 미발행 → Isaac 팔이 스토퍼 앞에서 계속 기다린다 ("판정을 기다리는 중" 로그). 팀 결정 필요.
6. `PcbResult.confidence`는 보정된 신뢰도가 없어 0.0으로 발행.
7. 파손 점수 `weighted_mean` 희석 (E26). 예: `max` 방식이나 균열 별도 규칙 등은 팀 결정 사항이며 수치를 변경하지 않았다.
8. 정상 CAD가 1개뿐이므로 정상 클래스는 `--allow-single-normal`로 **촬영 이미지 단위 분할**만 가능 (같은 CAD의 자세만 다른 이미지가 train / test에 섞임). 불량 클래스는 CAD 변형(group) 단위 분할로 누수 없음 🔶.
9. 기판 휨 / 비틀림은 2차 곡면 근사값이며 IPC-TM-650 2.4.22 측정법과 대조 검증 필요. 부품 기울기는 국부 기판면이 아닌 전체 기판 평면 기준.
10. PatchCore 이상 지도와 불량 마스크의 위치 비교 미구현 (PCB / 부품 단위로만 설명 여부 판단).
11. 정렬 이미지(417×917)를 PatchCore 입력 256×256으로 비율 변경 (학습 / 추론은 동일하므로 일치하지만 성능 영향 확인 필요).
12. 기존 v1 파일 4개(E25) 실행 불가. 새 비교 실험은 `run_compare.py`를 사용하고, v1 파일은 정리 여부를 결정해야 한다.
13. Replicator `camera_params` 키 이름(`cameraFocalLength`, `cameraAperture`, `renderProductResolution`, `cameraProjection`)은 Isaac Sim 5.1 실제 출력으로 확인 필요 ⬜.

---

## 9. Isaac Sim 담당자에게 요청해야 할 사항

팀 원본은 수정하지 않았다. 아래는 제안이다.

### 9-1. 경로 (문제 1)
`~/pcb_ws`가 없다면(`ls -la ~/pcb_ws`로 확인) `isaac_env.sh`의 `_PCB_WS="$HOME/pcb_ws"`와 `cell_config.py`의
`PCB_INTERFACES_PY = Path.home() / "pcb_ws/install_isaac/..."`가 깨져 있다. `--team` / `--vision` 실행 시 pcb_interfaces Import 실패가 예상된다.

**가장 간단한 방법 (팀 파일 수정 없음)**: 심볼릭 링크

```bash
ln -s "$HOME/cobotD1_ws/rokey_cobot_D1/src/basic/suhyeong/프로젝트/pcb_ws" "$HOME/pcb_ws"
```

**근본 수정 제안 (팀 승인 후)**: 스크립트 위치 기준 상대 경로

```bash
# isaac_env.sh
_PCB_WS="${PCB_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
```
```python
# cell_config.py
PCB_WS = CELL_DIR.parents[1]
PCB_INTERFACES_PY = PCB_WS / "install_isaac/pcb_interfaces/lib/python3.11/site-packages"
```

### 9-2. 검사 카메라 (문제 6)

| 항목 | 목표 | 현재 팀 설정 (cell_config.py) |
| --- | --- | --- |
| 해상도 | 1280 × 960 | **640 × 480** |
| 초점 거리 | 70.5 mm | **24.0 mm** |
| 카메라 높이 (벨트 윗면 기준) | 0.26 m | 0.26 m |
| Horizontal Aperture | 20.955 mm | 20.955 mm |
| 공간 해상도 | 0.0604 mm/px | 0.355 mm/px (실측 0.355 ✅) |
| Depth | 32FC1, m, distance_to_image_plane | **없음** |
| CameraInfo | 발행 | **없음** |

`/inspection/camera/image_raw` (웹 / 모니터용 10 Hz)는 그대로 두고, **스냅샷 카메라만** 바꾸는 방식을 제안한다.

### 9-3. Depth / CameraInfo 발행 (문제 5)
스냅샷 순간 같은 프레임의 RGB, Depth, K를 **같은 `header.stamp`, `frame_id=inspection_camera`**로 발행해야 비전 노드가 짝을 맞춘다.
아래 API 이름은 Isaac Sim 5.1 문서로 확인이 필요하다 ⬜.

```python
# PicowCell.__init__ (inspect_camera.initialize() 다음)
self.inspect_camera.add_distance_to_image_plane_to_frame()

# 촬영 시 (get_rgba()와 같은 프레임)
depth = self.inspect_camera.get_depth()            # (H, W) float32, meter
K = self.inspect_camera.get_intrinsics_matrix()    # 3x3

# TeamLink.on_inspected: 스냅샷과 같은 stamp / frame_id
depth_msg = Image(); depth_msg.header = img.header
depth_msg.height, depth_msg.width = depth.shape
depth_msg.encoding, depth_msg.is_bigendian = "32FC1", 0
depth_msg.step = depth.shape[1] * 4
depth_msg.data = np.ascontiguousarray(depth, np.float32).tobytes()

info = CameraInfo(); info.header = img.header
info.height, info.width = depth.shape
info.distortion_model = "plumb_bob"; info.d = [0.0] * 5
info.k = K.flatten().tolist()
# 토픽: /inspection/depth, /inspection/camera_info (비전 config.py 기준)
```

### 9-4. 그 밖의 요청
- `scenes/picow_cell.usd` 생성 (`build_scene.py`). 현재 폴더에 없음.
- `/vision/result`가 오지 않는 경우(재검사)의 처리 규약 (현재 팔이 무한 대기).
- RGB-D 학습 데이터 생성용 USD 구조: 정상 / 불량 CAD 변형을 공통 Pose Prim 아래에 두고, 부품별 Prim 경로 목록 (generate_dataset.py `--variants` JSON).
- ROS 통합 시험은 `ROS_DOMAIN_ID=99`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`에서만 (팀 130 사용 안 함).

---

## 10. CAD 담당자에게 요청해야 할 사항

1. `--variants` JSON: 변형별 `variant_id`, `group_id`, `defect_type`(normal / missing / misaligned / broken), `prim`, `components`(slot → class, prim), `defects`.
   - 누락: `reference_id`(정상 모델), 누락된 `slot`
   - 조립불량: `type`(position_offset / rotation / component_lift / component_tilt), `slot`, 실제 이동량 / 회전각 / 들뜸 높이 (정답 수치)
   - 파손: `damage_prim`(파손 영역 Prim), `damage_class`(crack / chip_break)
2. 부품별 `rotation_period_deg`: 0(원형), 90(정사각형), 180(직사각형), null(방향 구분 필요).
3. 부품 클래스 확정 (`config.YOLO_COMPONENT_CLASSES` 초안: rp2040, wireless_shield, flash, crystal, usb, button, led, regulator, ic_small, passive).
4. 기판 윗면 높이(`board_surface_z_mm`) 또는 기판 Prim 경로 (STEP 기준 윗면 z = 0으로 보임 ✅ cell_config 주석).
5. **독립적인 정상 CAD 변형 3개 이상** (정상 클래스 분할 누수 방지). 어렵다면 현재처럼 이미지 단위 분할을 한계로 명시한다.
6. 현재 STEP: 정상 1, 파손 5, 누락 6, 조립불량 3 → 조립불량은 group 3개로 최소 조건만 충족 (train / val / test 각 1개).

---

## 11. 실제 데이터 확보 후 실행할 명령어

### 11-1. 사용자 PC 환경 확인 (이번에 실행하지 못한 항목)

```bash
source ~/venvs/pcb/bin/activate
cd ~/vision/model/yolo/pcb_inspection_compare/pcb_inspection
pip check
python -c "import torch; print(torch.__version__, torch.cuda.is_available(), torch.cuda.get_device_name(0) if torch.cuda.is_available() else '')"
python config.py
python -m unittest tests/test_synthetic.py -v
```

### 11-2. pcb_interfaces를 Python 3.12용으로 별도 빌드 (팀 원본 미변경)

```bash
# 새 터미널 (Isaac 환경과 섞지 않음)
source /opt/ros/jazzy/setup.bash
mkdir -p ~/vision/ros_ws/src
ln -s "$HOME/cobotD1_ws/rokey_cobot_D1/src/basic/suhyeong/프로젝트/pcb_ws/src/pcb_interfaces" ~/vision/ros_ws/src/pcb_interfaces
cd ~/vision/ros_ws && colcon build --packages-select pcb_interfaces
source install/setup.bash
ros2 interface show pcb_interfaces/msg/PcbImage    # int32 pcb_id / sensor_msgs/Image image
echo $AMENT_PREFIX_PATH ; echo $PYTHONPATH
source ~/venvs/pcb/bin/activate
python -c "from pcb_interfaces.msg import PcbImage, PcbResult; print(PcbImage.get_fields_and_field_types(), PcbResult.MISASSEMBLED)"
```
가상환경에서 rclpy가 보이려면 ROS setup을 먼저 source해야 한다 (`--system-site-packages` 또는 source 순서 확인).

### 11-3. 데이터 생성 ~ 학습

```bash
# (1) Isaac Python으로 촬영 (Isaac 환경)
~/isaacsim/python.sh generate_dataset.py --usd <scene.usd> --variants <variants.json> --headless
# (2) 형식 검증 → 데이터셋
python prepare_dataset.py --session <세션 폴더명> --check-only
python prepare_dataset.py --session <세션 폴더명> --allow-single-normal
# (3) Slot Table (pxr 필요: Isaac Python)
~/isaacsim/python.sh export_slot_table.py --usd <normal.usd> --variants <variants.json> --substrate-prim <기판 Prim>
# (4) 정렬 데이터 → 부품별 크롭
python align.py
python slots.py
# (5) 학습
python train_yolo.py --task detect  --model yolov8n.pt
python train_yolo.py --task segment --model yolov8n-seg.pt
python train_yolo.py --task component
python train_patchcore.py --scope global
python train_patchcore.py --scope aligned
python train_patchcore.py --scope slot --slot-class rp2040     # 부품 클래스별 반복
```

현재 팀 카메라(640×480)로 먼저 파이프라인만 시험하려면 모든 명령 앞에 `export PCB_CAMERA_PRESET=wide`를 붙인다
(데이터는 `data_wide/`, 결과는 `outputs/rgbd_wide/`에 따로 저장됨).

### 11-4. 비교 실험 / 노드

```bash
python run_compare.py --split test --save-images     # 5개 비교 + rgbd_full + rgbd_full[provisional]
export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python inspection_node.py --ros-args -p mode:=rgbd_full -p publish_sim_result:=true
```

---

## 12. 최종 프로젝트 실행 순서

1. Isaac: 경로 수정(9-1), 카메라 목표 설정, Depth / CameraInfo 발행(9-2, 9-3), 씬 생성
2. 비전: pcb_interfaces Python 3.12 빌드 (11-2)
3. CAD: variants JSON, 부품 대칭성, 독립 변형 (10장)
4. `generate_dataset.py` → `prepare_dataset.py` → `export_slot_table.py` → `align.py` → `slots.py`
5. `train_yolo.py` (detect / segment / component), `train_patchcore.py` (global / aligned / slot)
6. `run_compare.py --split val`로 임계값 실험 → `rgbd_full[provisional]` 결과로 thresholds.yaml 검토
7. 팀 검증 후에만 `validated: true` 변경 → `run_compare.py --split test` 최종 비교
8. `inspection_node.py` 독립 도메인(99) 통합 시험 → 팀 승인 후 팀 환경 연결

---

## 13. 현재 프로젝트 완성도와 검증 수준

| 영역 | 코드 완성도 | 검증 수준 |
| --- | --- | --- |
| 설정 / 경로 | 높음 | ✅ |
| 데이터 생성 (Isaac Replicator) | 작성됨 | ⬜ (Isaac 실행 필요) |
| 데이터셋 변환 / 분할 / 라벨 | 높음 | 🔶 가상 세션 |
| Slot Table 추출 (USD) | 작성됨 | ⬜ (pxr 필요) |
| 정렬 | 높음 | ✅ 실제 스냅샷 3장 + 🔶 |
| Slot 매칭 / Depth 형상 | 높음 | 🔶 |
| 판정 (IPC 참고 / 수리 가능성) | 구조 완성, 수치 미검증 | 🔶, `validated: false` |
| PatchCore / YOLO 학습 | 작성됨 | 🔶 코드 경로만 |
| 비교 실험 | 높음 | 🔶 지표 계산만 |
| ROS2 노드 | 높음 | ✅ 가짜 ROS / ⬜ 실제 통신 |
| 실제 성능 (Recall, P95 등) | - | ⬜ 데이터 / 가중치 없음 |

**요약**: 실행을 막던 인터페이스 오류(E1~E6)와 대부분의 PCB를 재검사로 보내던 판정 논리 오류(E7~E14)는 비전 프로젝트 안에서 수정했다.
실제 성능은 아직 한 번도 측정되지 않았다. 다음 단계는 팀 Isaac의 카메라 / Depth 반영과 RGB-D 데이터 생성이다.

---

# 2차 수정 (2026-11-30 저녁): Isaac 인터페이스 변경 + 새 에셋 반영

근거 자료: Isaac 쪽 `vision_team_notice.md`, `PicoW_asset_2.zip` (STEP 35개).
팀 폴더(`pcb_ws`)의 `PcbImage.msg`와 `cell_config.py`는 아직 이전 버전이다(수정 시각 동일). 그래서 이번 수정은 **공지 내용 기준**이고, 이전 정의에서도 동작하도록 유지했다.

## A. Isaac 변경 사항과 비전 대응

| Isaac 변경 | 비전 수정 | 파일 |
| --- | --- | --- |
| `PcbImage`에 `line_id`, `board_type`, `depth`(32FC1, m) 추가 | `depth`가 있으면 메시지에서 꺼내 사용, 별도 Depth / CameraInfo 구독 안 함. `depth.width == 0`이면 `depth_missing_in_snapshot` 기록. 이전 정의(depth 없음)도 계속 지원 | inspection_node.py |
| `line_id` / `board_type` 값 | 0 / 빈 문자열이면 기본값 사용(`line_board_source` 기록). `picow`, `pico_w`, `PicoW` 등 표기 허용, 다른 보드는 오류 | inspection_node.py, config.py |
| CameraInfo 없음 | K = 카메라 설정값으로 계산(`config.camera_matrix()`), 결과에 `camera_matrix_source: config` 기록 | config.py, run_inspection.py |
| 카메라 확대: 640×480, 0.129 mm/px | 새 기본 카메라 설정 `team`(초점 거리 66.0 mm로 역산, 0.129 mm/px 확인). `wide`(이전), `zoom`(설계 목표) 유지. 데이터 / 결과 폴더가 설정별로 분리됨(`data_team/`) | config.py |
| 라벨 의미: 1 폐기, 2 수리(누락), 3 수리(조립불량) | 번호가 같아 코드 변경 없음, 주석만 갱신 | config.py |
| `--save-images`의 `<이름>_depth.npy`, `_depth.png`, `_side.png` | 검사 시 `<이름>_depth.npy` 자동 사용, 미리보기 / 45도 사진은 검사 대상에서 제외 | run_inspection.py |

## B. 새 에셋 분석 (STEP 형상 비교, `config/picow_assets.yaml`)

STEP을 직접 읽어(OpenCascade) 정상 모델과 솔리드 24개를 하나씩 비교했다. Isaac 측정과 결과가 일치한다.

| 에셋 | 형상 비교 결과 | Isaac 측정 |
| --- | --- | --- |
| AssembleError1 / 2 / 3 | 차폐 캔 40° 회전 / RP2040 3 mm 이동 + 25° / USB 외곽이 반대쪽 끝으로 이동 | 색 사진으로 보임 |
| Minor1 | 오른쪽 위 2단자 부품 8° 기울어짐 + 윗면 표식 1.7 mm 이동 | 21 px |
| **Minor2** | **정상과 형상 차이 없음** | 차이 없음 |
| Minor3 | 버튼 10° 기울어짐, 기판 안으로 0.84 mm | 높이만 |
| Minor4 / 5 / 6 | 2단자 부품 / RP2040 / 차폐 캔 각 5° 기울어짐 | 높이만 |
| Minor7 | 버튼 0.4 mm 이동 + 5° | 140 px |
| incline 8종 | 차폐 캔 ±5°, ±10° (앞뒤 / 옆). 10° 4종은 캔 부피 12~19% 감소 | 대부분 높이만 |
| Break1~5 | 기판 결손 1.7% ~ 절반 | 보임 |
| BreakMinor1 / 4 | 기판 모서리 0.12~0.17% 결손 | 보임 (작음) |
| BreakMinor2 / 5 | 차폐 캔 0.7% / USB 1.3% 결손 | 높이 / 거의 없음 |
| **BreakMinor3** | **정상과 형상 차이 없음** | 차이 없음 |

**CAD 확인 필요 (중요)**: 기울기 에셋(Minor3~7, incline 8종)은 모두 **부품 중심을 축으로** 회전되어 있다. 그래서 한쪽 아래 모서리가 **기판 안으로 0.8~0.9 mm 파고든다**(기판 두께 0.96 mm). 실제 불량(한쪽 들뜸, 툼스톤)은 아래 모서리를 축으로 들려 올라간다. 10° 4종은 파고든 부분이 잘려 부품 모양 자체가 달라졌다.
→ 지금 에셋으로 학습하면 "한쪽이 기판 아래로 꺼지는" 비현실적인 모양을 배운다. 아래 모서리 축 회전으로 다시 만드는 것을 권장한다.

**부품 이름 정정**: `labels.csv`의 USD 이름으로 확인한 결과는 다음과 같다. CAD에는 flash와 수동 부품이 없다.

- 4×3 mm 부품은 flash가 아니라 레귤레이터(`RT-WDFN-14AL`)
- 3.2×2.5 mm 부품은 크리스탈(`XTAL320X250X100`)

`YOLO_COMPONENT_CLASSES`를 CAD 기준 8종 + 파손 2종으로 정리했다: rp2040, wireless_shield, regulator, crystal, usb, button, led, diode, crack, chip_break.

**분할 그룹**: 거울상에 가까운 변형(incline ±5° 등)은 같은 그룹으로 묶었다. 차폐 캔 기울기는 앞뒤(`shield_tilt_x`)와 옆(`shield_tilt_y`)으로 나눴다. 결과: 누락 6, 조립불량 8, 파손 8 그룹(각 3개 이상 조건 충족). Minor2 / BreakMinor3는 `use: false`로 제외한다.

## C. 깊이로 기울기 판정 (`depth_geom.py`)

기존 방식은 부품 윗면 점들로 평면을 맞춰 기울기를 쟀다. 그래서 버튼, USB처럼 윗면이 평평하지 않으면 측정할 수 없었다. 측정 불가는 재검사로 이어진다.

추가한 방식: **정상 기준 보드의 높이 지도와 빼서**, 차이 지도의 평면 기울기로 잰다(`relative_tilt`). 부품 모양과 상관없이 동작하고, 낮아지는 방향(`tilt_direction_deg`)과 높이 차 범위도 기록한다. 기준 높이 지도는 `data/reference/normal_depth.npy`(align.py가 저장)로 검사 프로그램 시작 시 한 번 계산하고, 없으면 기존 방식으로 동작한다.

가상 데이터 확인 🔶 (`team` 설정, 0.129 mm/px):

| 경우 | 측정 기울기 | 판정 (validated를 메모리에서만 true로) |
| --- | --- | --- |
| 정상 | 0° | 정상, 팀 라벨 0 |
| RP2040 5° | 5.0° | 조립불량, 팀 라벨 3 |
| 윗면에 돌기가 있는 커넥터 5° (기존 방식은 측정 불가) | 4.98° | 조립불량, 팀 라벨 3 |
| 같은 커넥터 2° | 2.0° | 공정 지표 → 재검사 |

시뮬레이션 깊이에는 잡음이 없다. 실제 깊이 카메라(약 0.1 mm 잡음)에서는 작은 부품(Minor4: 0.12~0.21 mm)이 잡음 수준이라 어렵다. 잡음을 넣은 시험이 필요하다 ⬜.

## D. 학습 데이터 처리

- `generate_dataset.py`: `use: false` 변형을 촬영하지 않고, `rgb_visible`을 정답 파일에 기록한다.
- `prepare_dataset.py`: `rgb_visible: false` 샘플(기울기 등 13종)은 **RGB YOLO 학습 라벨에서 제외**하고 val / test에는 포함한다. 색 사진으로 정상과 같은 모양을 불량으로 외우는 것을 막고, RGB 방식의 한계는 시험에서 그대로 드러나게 한다. 분할 목록에 `rgb_visible`을 기록한다.

## E. 2차 테스트

| 시험 | 결과 | 수준 |
| --- | --- | --- |
| 단위 테스트 23개 (`team`, `zoom` 두 설정) | 모두 통과 | 🔶 |
| 기울기 판정 종단 시험 (위 표) | 통과 | 🔶 |
| 노드: 새 `PcbImage`(depth 포함) | depth 사용, K = config, 빈 line_id / board_type 기본값, depth 없음 경고, 다른 보드 오류 | ✅ (가짜 ROS) |
| 노드: 이전 `PcbImage` | 기존과 같이 동작 | ✅ (가짜 ROS) |
| CAD 형상 비교 (STEP 35개) | 위 B 표 | ✅ |
| 기존 `isaac_pcb_image` segmentation 학습 시험 | 아래 F | ✅ (시험용) |

## F. 기존 `isaac_pcb_image`로 segmentation 동작 시험

(아래 결과 참고. 이 시험은 동작 확인용이며 성능 평가가 아니다.)

- 데이터: `isaac_pcb_image/yolo` 467장 중 5장마다 1장, 94장(정상 25 / 누락 23 / 조립불량 25 / 파손 21). **이전 카메라(640×480, 0.355 mm/px)** 사진이다.
- 라벨: 원본은 박스(detection) 라벨이라 마스크가 없다. 시험용으로 변환했다.
  - `pcb`: 박스 안 초록 기판 윤곽(실제 모양, 파손 보드 포함)
  - `missing_part` / `misplaced_part` / `broken_area`: 박스를 사각형 polygon으로 변환
- 분할: 에셋 단위(AssembleError3, Break5, missing4와 정상 5장 중 1장을 검증용) → 학습 67장 / 검증 27장. 검증 불량은 **학습에 없던 CAD 변형**이다.
- 모델: `yolo11n-seg.yaml` + PC의 `coco_dataset/yolo11n.pt`(detection) 가중치 이식, 640, 30 epoch, CPU (23분)

| 클래스 | box mAP50 | mask mAP50 |
| --- | --- | --- |
| pcb | 1.000 | 1.000 |
| missing_part | 0.000 | 0.000 |
| misplaced_part | 0.000 | 0.000 |
| broken_area | 0.000 | 0.000 |

- 비전 코드의 `Inspector.predict_yolo()`(retina_masks)로 검증 27장 추론: 마스크 해상도 = 입력 해상도(480×640) ✅. pcb 마스크와 정답 윤곽의 IoU 평균 0.955(최소 0.933). CPU 추론 약 93 ms/장.
- **결론**: segmentation 학습 → 추론 → 비전 파이프라인 연결은 동작한다 ✅. 불량 클래스가 0인 이유는 다음과 같다. 성능 문제로 보기는 이르다.
  1. 학습 67장, CPU 30 epoch
  2. 불량 영역이 0.355 mm/px에서 6~15 px로 매우 작음
  3. 검증 불량이 처음 보는 CAD 변형
  4. 불량 "마스크"가 실제 모양이 아닌 박스
  5. 라벨 방식의 문제: AssembleError3은 USB 원래 위치~새 위치를 하나의 긴 박스로 표시
- 이 시험의 가중치와 변환 데이터는 비교 실험 결과로 쓰지 않는다(프로젝트 폴더에 저장하지 않음).
- 새 카메라(0.129 mm/px) 사진과 부품별 Instance ID 마스크로 다시 만들어야 한다. 계획된 부품 segmentation(`component` 학습)은 불량 영역이 아니라 **부품 마스크**를 학습하므로 Instance ID가 꼭 필요하다.

## G. 2차 수정 파일

| 파일 | 변경 |
| --- | --- |
| config.py | 카메라 `team` 설정(기본), `camera_matrix()`, 부품 클래스 CAD 기준 정리, `ROS_DEPTH_IN_SNAPSHOT`, `BOARD_TYPE_ALIASES`, 라벨 의미 주석 |
| config/picow_assets.yaml | **신규**: 에셋 35개 정답(불량 종류, 부품, 그룹, rgb_visible, 제외 여부)과 정상 부품 표 |
| depth_geom.py | 정상 높이 지도 기반 기울기(`relative_tilt`, `reference_height_map`, `height_map`) |
| run_inspection.py | 정상 높이 지도 로드, K 없으면 config K(출처 기록), `<이름>_depth.npy` 자동 사용 |
| inspection_node.py | `PcbImage.depth` 사용, 빈 line_id / board_type 처리, board_type 별칭 |
| generate_dataset.py | `use: false` 제외, `rgb_visible` 기록 |
| prepare_dataset.py | `rgb_visible: false` RGB 학습 제외, `component_sink` 매핑 |
| tests/test_synthetic.py | 기울기 시험 추가, 새 클래스 이름, team / zoom 설정 모두 실행 |

백업: 1차 수정본은 `backup_review_20261130_v2/`, 원본은 `backup_review_20261130/`.
`thresholds.yaml`(validated: false 포함)과 팀 프로젝트는 변경하지 않았다.

## H. 2차 이후 실행 명령

```bash
cd ~/vision/model/yolo/pcb_inspection_compare/pcb_inspection
source ~/venvs/pcb/bin/activate
python config.py                                   # 카메라: team (640, 480), mm/px 0.129
python -m unittest tests/test_synthetic.py -v      # 23개
# 새 PcbImage 빌드 후 (Python 3.12, 별도 작업 공간)
ros2 interface show pcb_interfaces/msg/PcbImage    # depth 줄 확인
export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python inspection_node.py --ros-args -p mode:=rgbd_full -p publish_sim_result:=true
```
