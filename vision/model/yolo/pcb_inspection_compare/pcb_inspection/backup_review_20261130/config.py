# ============================================================
# TODO: 실제 환경 확정 후 수정할 항목
# 1. PCB 2, 3의 모델명 및 board_type
# 2. PCB별 USD 및 부품 Prim 경로
# 3. 카메라 Prim, ROI 및 Depth 출력 확인
# 4. ROS2 메시지 구조, 토픽 및 QoS 확인
# 5. 정상 PCB의 부품별 Slot Table 생성
# 6. 실제 부품 종류 및 학습 클래스 확정
# 7. IPC 참고 판정 기준 및 수리 가능 조건 확정
# 8. 학습 데이터 수량 및 모델 설정 확정
# ============================================================

from pathlib import Path
from copy import deepcopy

# ============================================================
# 1. 프로젝트 경로
# ============================================================

ROOT = Path(__file__).resolve().parent
DATA_DIR = ROOT / "data_zoom"
SAVE_DIR = Path("/home/rokey/yolo_patch_batch") / "rgbd_zoom"
PRETRAINED_DIR = SAVE_DIR / "pretrained"
REPLICATOR_RAW_DIR = DATA_DIR / "replicator_raw"

CONFIG_DIR = ROOT / "config"
THRESHOLDS_PATH = CONFIG_DIR / "thresholds.yaml"
ISAAC_CELL_DIR = Path.home() / "pcb_ws/isaac/picow_cell"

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

CAMERA_PRESET = "zoom"
CAMERA_DIRECTION = "vertical_down"
CAMERA_HEIGHT_M = 0.26
CAMERA_APERTURE_MM = 20.955

CAMERA_PRESETS = {
    "wide": {"resolution": (640, 480), "focal_mm": 24.0},
    "zoom": {"resolution": (1280, 960), "focal_mm": 70.5},
}

CAMERA_RESOLUTION = CAMERA_PRESETS[CAMERA_PRESET]["resolution"]
CAMERA_FOCAL_MM = CAMERA_PRESETS[CAMERA_PRESET]["focal_mm"]
VIEW_WIDTH_MM = CAMERA_HEIGHT_M * 1000 * CAMERA_APERTURE_MM / CAMERA_FOCAL_MM
MM_PER_PIXEL = VIEW_WIDTH_MM / CAMERA_RESOLUTION[0]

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

# 최종 부품 검사 클래스 (Pico W 초안)
YOLO_COMPONENT_CLASSES = dict(enumerate([
    "rp2040", "wireless_shield", "flash", "crystal",
    "usb", "button", "led", "regulator", "ic_small",
    "passive", "crack", "chip_break",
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

# 팀의 기존 ROS2 트레이 분류 코드 (v0.3.1)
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
ROS_RESULT_QOS = None  # 원본 코드 확인 필요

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
    print("설정 확인 완료")