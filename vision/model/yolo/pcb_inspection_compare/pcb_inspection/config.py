# ============================================================
# TODO: 실제 환경 확정 후 수정할 항목
# 1. PCB별 USD 및 부품 Prim 경로 (Pico W 한 종류만 사용)
# 2. 카메라 Prim, ROI 및 Depth 출력 확인
#    - 2026-11-30 Isaac 공지: 640x480, 0.129 mm/px (시야 82.5 x 61.9 mm)
#      → 초점 거리 약 66 mm로 역산. cell_config.py 실제 값 확인 필요
#    - Depth는 PcbImage.depth에 포함 (32FC1, m). CameraInfo 미발행
#      → K는 config 카메라 값으로 계산 (camera_matrix())
# 3. 45도 측면 카메라 사용 여부 (현재 미사용)
# 4. 정상 PCB의 부품별 Slot Table 생성
# 5. 실제 부품 종류 및 학습 클래스 확정
# 6. IPC 참고 판정 기준 및 수리 가능 조건 확정
# 7. 학습 데이터 수량 및 모델 설정 확정
# 8. 재검사 / 복합 불량의 /vision/result 처리 규약 팀 확정
# ============================================================

import os
from pathlib import Path
from copy import deepcopy

# ============================================================
# 1. 프로젝트 경로
# ============================================================

ROOT = Path(__file__).resolve().parent

# team: 현재 팀 Isaac 검사 카메라 (2026-11-30 공지, 기본값)
# zoom: 초기 설계 목표값 / wide: 이전 팀 카메라 (0.355 mm/px)
# 환경 변수 PCB_CAMERA_PRESET으로 변경
# 데이터와 가중치는 카메라 설정별로 분리 저장 (혼용 방지)
CAMERA_PRESET = os.environ.get("PCB_CAMERA_PRESET", "team")

DATA_DIR = ROOT / f"data_{CAMERA_PRESET}"

# 학습 결과 저장 위치 (환경 변수 PCB_SAVE_DIR로 변경 가능)
# 기존 기본값 /home/rokey/yolo_patch_batch 는 현재 PC에 없어 프로젝트 내부로 변경
SAVE_DIR = Path(
    os.environ.get("PCB_SAVE_DIR", ROOT / "outputs")
).expanduser() / f"rgbd_{CAMERA_PRESET}"
PRETRAINED_DIR = SAVE_DIR / "pretrained"
REPLICATOR_RAW_DIR = DATA_DIR / "replicator_raw"

CONFIG_DIR = ROOT / "config"
THRESHOLDS_PATH = CONFIG_DIR / "thresholds.yaml"

# Isaac Sim 팀 작업 공간 (경로는 이 한 곳에서만 관리)
# 다른 PC에서는 export PCB_WS=<pcb_ws 경로> 로 변경
PCB_WS = Path(os.environ.get(
    "PCB_WS",
    "~/cobotD1_ws/rokey_cobot_D1/src/basic/suhyeong/프로젝트/pcb_ws",
)).expanduser()
ISAAC_CELL_DIR = PCB_WS / "isaac/picow_cell"
PCB_INTERFACES_SRC = PCB_WS / "src/pcb_interfaces"

# ============================================================
# 2. PCB 종류별 설정
# ============================================================

PCB_CONFIGS = {
    "pico_w": {
        "enabled": True,
        "board_type": "picow",
        "conveyor_id": 1,
        "board_size_mm": (21.0, 51.0, 0.97),
        "step_origin_mm": (10.5, 25.5, -0.48),
        "camera_prim": "/World/Cell/InspectionBox/Camera",
        "pcb_prim": None,
        "roi": None,
    },
}

SUPPORTED_PCBS = tuple(PCB_CONFIGS)
PCB_TYPE = "pico_w"

# ============================================================
# 3. 카메라 및 Depth 설정 (Pico W 기준)
# ============================================================

CAMERA_DIRECTION = "vertical_down"
CAMERA_HEIGHT_M = 0.26
CAMERA_APERTURE_MM = 20.955

CAMERA_PRESETS = {
    "team": {"resolution": (640, 480), "focal_mm": 66.0},
    "wide": {"resolution": (640, 480), "focal_mm": 24.0},
    "zoom": {"resolution": (1280, 960), "focal_mm": 70.5},
}

if CAMERA_PRESET not in CAMERA_PRESETS:
    raise ValueError(f"지원하지 않는 카메라 설정: {CAMERA_PRESET}")

CAMERA_RESOLUTION = CAMERA_PRESETS[CAMERA_PRESET]["resolution"]
CAMERA_FOCAL_MM = CAMERA_PRESETS[CAMERA_PRESET]["focal_mm"]
VIEW_WIDTH_MM = CAMERA_HEIGHT_M * 1000 * CAMERA_APERTURE_MM / CAMERA_FOCAL_MM
MM_PER_PIXEL = VIEW_WIDTH_MM / CAMERA_RESOLUTION[0]

# 주의: 카메라 높이는 벨트 윗면 기준이므로 PCB 윗면에서는
# 실제 mm/px가 약 0.4% 작다.


def camera_matrix():
    # CameraInfo가 없으므로 카메라 설정값으로 K 계산
    # Isaac Sim은 정사각형 픽셀, 주점은 영상 중앙
    width, height = CAMERA_RESOLUTION
    fx = CAMERA_FOCAL_MM / CAMERA_APERTURE_MM * width

    return [
        [fx, 0.0, width / 2],
        [0.0, fx, height / 2],
        [0.0, 0.0, 1.0],
    ]


ENABLE_DEPTH = True
DEPTH_ENCODING = "32FC1"
DEPTH_ANNOTATOR = "distance_to_image_plane"
DEPTH_SYNC_TIMEOUT_SEC = 1.0
DEPTH_TEST_NOISE_MM = (0.0, 0.02, 0.05)

INSPECTION_TARGET_SEC = 2.0
INSPECTION_DEADLINE_SEC = 8.0

# ============================================================
# 4. YOLO 모델 및 학습 설정
# ============================================================

SUPPORTED_YOLO_TASKS = ("detect", "segment")
YOLO_TASK = "detect"

YOLO_TASK_MODELS = {
    "detect": "yolov8n.pt",
    "segment": "yolov8n-seg.pt",
}

YOLO_DETECT_CANDIDATES = [
    f"{version}{size}.pt"
    for version in ("yolov8", "yolo11")
    for size in ("n", "s", "m", "l", "x")
]

YOLO_SEGMENT_CANDIDATES = [
    f"{version}{size}-seg.pt"
    for version in ("yolov8", "yolo11")
    for size in ("n", "s", "m", "l", "x")
]

YOLO_IMG_SIZE = 640
YOLO_EPOCHS = 100
YOLO_BATCH = 4
YOLO_CONF = 0.25
# RGB-D 검사에서 "부품 누락"과 "YOLO 미검출"을 구분하기 위해
# 낮은 신뢰도 검출까지 받아 별도로 기록한다 (판정에는 YOLO_CONF 사용)
YOLO_LOW_CONF = 0.05
YOLO_IOU = 0.45
YOLO_DEVICE = 0
YOLO_PATIENCE = 20

SEG_RETINA_MASKS = True

# 최종 시스템용 부품 Segmentation
COMPONENT_SEG_MODEL = "yolov8n-seg.pt"
COMPONENT_SEG_IMG_SIZE = 1024
COMPONENT_SEG_EPOCHS = 150
COMPONENT_SEG_BATCH = 8

# ============================================================
# 5. 학습 클래스
# ============================================================

# 기존 비교 실험용 불량 클래스
YOLO_CLASSES = {
    0: "missing",
    1: "misaligned",
    2: "broken",
}

# 최종 부품 검사 클래스 (Pico W CAD 기준, 2026-11-30 확인)
# CAD(PicoW_normal.step)에 있는 부품만 사용 (flash, 수동 부품 없음)
#   USD 이름: RPI_RP2040, RF_SHIELD_PICOW, RT-WDFN-14AL(레귤레이터),
#   XTAL320X250X100, FCI_10103594-0001LF(USB),
#   TONEPARTS_TP-1221U-K9K5325(버튼), LED, 오른쪽 위 2단자 소형 부품(diode)
YOLO_COMPONENT_CLASSES = dict(enumerate([
    "rp2040", "wireless_shield", "regulator", "crystal",
    "usb", "button", "led", "diode",
    "crack", "chip_break",
]))

# ============================================================
# 6. PatchCore 설정
# ============================================================

PC_BACKBONE = "wide_resnet50_2"
PC_LAYERS = ("layer2", "layer3")
PC_IMAGE_SIZE = 256
PC_CENTER_CROP = 224
PC_CORESET_RATIO = 0.1
PC_NUM_NEIGHBORS = 1
PC_BATCH = 8
PC_SEED = 42

ENABLE_GLOBAL_PATCHCORE = True
ENABLE_SLOT_PATCHCORE = True
PC_SLOT_CROP_SCALE = 1.5
PC_NORMAL_PERCENTILE = 99.0

# ============================================================
# 7. Replicator 및 데이터셋 설정
# ============================================================

REPLICATOR_RESOLUTION = CAMERA_RESOLUTION
REPLICATOR_SEED = 42
REPLICATOR_COUNTS = {
    "normal": 100, "missing": 100,
    "misaligned": 150, "broken": 100,
}

REPLICATOR_ANNOTATORS = {
    name: True for name in (
        "rgb", "instance_segmentation", "semantic_segmentation",
        "bounding_box_2d_tight", "distance_to_image_plane",
        "camera_params",
    )
}

TRAIN_RATIO = 0.7
VAL_RATIO = 0.2
TEST_RATIO = 0.1
DATASET_SEED = 42
GROUP_SPLIT_BY_VARIANT = True

# ============================================================
# 8. 산업표준 참고 및 판정 코드
# ============================================================

IPC_ACCEPTABILITY_STANDARD = "IPC-A-610J"
IPC_REPAIR_STANDARD = "IPC-7711/7721D"
IPC_PRODUCT_CLASS = None  # 팀 협의 후 결정

IPC_ACCEPTABILITY_CODES = {
    "acceptable": 0, "process_indicator": 1,
    "defect": 2, "unknown": 3,
}

# 팀의 ROS2 트레이 분류 코드 (번호 불변)
# 2026-11-30 의미: 0 정상, 1 폐기(파손), 2 수리(누락), 3 수리(조립불량)
TEAM_RESULT_CODES = {
    "normal": 0, "broken": 1, "missing": 2, "misaligned": 3,
}
RESULT_CODES = TEAM_RESULT_CODES.copy()
YOLO_TO_RESULT = {0: 2, 1: 3, 2: 1}

# 자체 수리 가능 여부 판정 코드
FINAL_RESULT_CODES = {
    "normal": 0, "repairable": 1,
    "non_repairable": 2, "recheck": 3,
}

# 재검사 결과를 기존 팀 트레이로 보내는 규칙은 미확정
TEAM_UNKNOWN_RESULT_CODE = None

# ============================================================
# 9. ROS2 통신 설정
# ============================================================

ISAAC_VERSION = "5.1"
ROS_VERSION = "jazzy"
INTERFACE_VERSION = "0.3.1"

TEAM_ROS_DOMAIN_ID = 130
TEST_ROS_DOMAIN_ID = 99

ROS_NODE_NAME = "pcb_inspection_node"
ROS_IMAGE_TOPIC = "/inspection/snapshot"
ROS_RESULT_TOPIC = "/vision/result"
ROS_CAMERA_STREAM_TOPIC = "/inspection/camera/image_raw"
ROS_DEPTH_TOPIC = "/inspection/depth"
ROS_CAMERA_INFO_TOPIC = "/inspection/camera_info"
ROS_DETAILS_TOPIC = "/vision/inspection_detail"
ROS_ANNOTATED_TOPIC = "/vision/annotated"

ROS_IMAGE_MSG_TYPE = "pcb_interfaces/msg/PcbImage"
ROS_RESULT_MSG_TYPE = "pcb_interfaces/msg/PcbResult"
ROS_IMAGE_QOS = {"depth": 1, "reliability": "reliable",
                 "durability": "transient_local"}
# run_scene.py 확인: /vision/result 구독 depth 10 (RELIABLE + VOLATILE)
ROS_RESULT_QOS = {"depth": 10, "reliability": "reliable",
                  "durability": "volatile"}
# Depth / CameraInfo 발행 QoS 미확정 → 어떤 발행 QoS와도 연결되는 설정
ROS_SENSOR_QOS = {"depth": 5, "reliability": "best_effort",
                  "durability": "volatile"}
ROS_IMAGE_FRAME_ID = "inspection_camera"

# PcbImage.depth 사용 (2026-11-30 Isaac 변경). 필드가 없는 이전 정의면
# 별도 Depth / CameraInfo 토픽을 구독한다.
ROS_DEPTH_IN_SNAPSHOT = True

# Isaac이 보낼 수 있는 board_type 표기 (모두 Pico W)
BOARD_TYPE_ALIASES = {"picow", "pico_w", "pico w", "raspberry_pi_pico_w"}

# 실제 PcbImage에는 pcb_id, image만 있다 (line_id, board_type 없음)
# 단일 보드 / 단일 컨베이어이므로 비전 내부 기본값 사용
DEFAULT_LINE_ID = PCB_CONFIGS[PCB_TYPE]["conveyor_id"]
DEFAULT_BOARD_TYPE = PCB_CONFIGS[PCB_TYPE]["board_type"]

# ============================================================
# 10. 검사 방식
# ============================================================

BENCHMARK_MODES = (
    "yolo_detect_only",
    "patchcore_yolo_detect",
    "yolo_segment_only",
    "patchcore_yolo_segment",
    "opencv_only",
)

INSPECTION_MODES = (*BENCHMARK_MODES, "rgbd_full")
INSPECTION_MODE = "rgbd_full"

# ============================================================
# 11. PCB별 경로 및 모델 설정
# ============================================================

def get_pcb_config(pcb_type, yolo_task=None):
    task = yolo_task or YOLO_TASK
    if pcb_type not in PCB_CONFIGS or task not in SUPPORTED_YOLO_TASKS:
        raise ValueError("지원하지 않는 PCB 또는 YOLO Task")

    cfg = deepcopy(PCB_CONFIGS[pcb_type])
    data = DATA_DIR / pcb_type
    save = SAVE_DIR / pcb_type
    weights = save / "weights"
    model = YOLO_TASK_MODELS[task]
    name = f"{Path(model).stem}_b{YOLO_BATCH}_e{YOLO_EPOCHS}_img{YOLO_IMG_SIZE}"

    cfg.update({
        "pcb_type": pcb_type,
        "data_dir": data,
        "save_dir": save,
        "raw_dir": REPLICATOR_RAW_DIR / pcb_type,
        "pc_train_dir": data / "patchcore/train/good",
        "pc_val_good_dir": data / "patchcore/val/good",
        "pc_val_defect_dir": data / "patchcore/val/defect",
        "pc_slot_train_dir": data / "patchcore_slots/train",
        "yolo_task": task,
        "yolo_base_model": model,
        "yolo_dataset_dir": data / f"yolo_{task}",
        "yolo_data_yaml": data / f"yolo_{task}/data.yaml",
        "component_seg_data_yaml": data / "component_segment/data.yaml",
        "rgbd_dataset_dir": data / "rgbd",
        "test_dir": data / "test",
        "split_manifest": data / "dataset_split.json",
        "reference_dir": data / "reference",
        "reference_image": data / "reference/normal.png",
        "slot_table": data / "reference/slot_table.json",
        "weights_dir": weights,
        "patchcore_weights": weights / "patchcore_pcb.pt",
        "patchcore_aligned_weights": weights / "patchcore_aligned.pt",
        "patchcore_slot_weights_dir": weights / "patchcore_slots",
        "yolo_weights": weights / task / f"{name}.pt",
        "component_seg_weights": weights / "component_segment/best.pt",
        "result_dir": save / "results",
        "runs_dir": save / "runs",
        "val_dir": save / "validation",
    })
    return cfg


# 기존 PatchCore 코드 호환용
ROI = PCB_CONFIGS[PCB_TYPE]["roi"]

# ============================================================
# 12. 설정 검증
# ============================================================

if abs(TRAIN_RATIO + VAL_RATIO + TEST_RATIO - 1.0) > 1e-8:
    raise ValueError("데이터 분할 비율 오류")

if INSPECTION_MODE not in INSPECTION_MODES:
    raise ValueError("검사 모드 설정 오류")

if __name__ == "__main__":
    print("PCB:", PCB_TYPE)
    print("카메라:", CAMERA_PRESET, CAMERA_RESOLUTION)
    print("mm/px:", round(MM_PER_PIXEL, 4))
    print("검사 방식:", INSPECTION_MODE)
    print("저장 경로:", SAVE_DIR)
    print("Isaac 셀:", ISAAC_CELL_DIR,
          "(존재)" if ISAAC_CELL_DIR.is_dir() else "(없음)")
    print("설정 확인 완료")