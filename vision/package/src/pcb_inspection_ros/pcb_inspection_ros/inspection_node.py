#!/usr/bin/env python3
"""
==========================================================================
 inspection_node.py — 비전 PC 판정 노드 (PatchCore → YOLO → /vision/result)
==========================================================================

■ 팀 인터페이스 약속 (INTERFACE_PROMPT.md) 중 비전 PC 담당
    구독 ⑥  /inspection/snapshot   pcb_interfaces/msg/PcbImage    RELIABLE + TRANSIENT_LOCAL, depth 10
    발행 ⑦  /vision/result         pcb_interfaces/msg/PcbResult   기본 (depth 10 = RELIABLE + VOLATILE)
    발행 ⑲  /vision/annotated      pcb_interfaces/msg/PcbImage    RELIABLE + TRANSIENT_LOCAL, depth 10
            라벨링 사진 (박스 + 판정 글자). 웹 "검사 사진" 카드의 검출 결과에 뜬다 (팀 규약 v0.3.1)
            ※ ⑲ 를 ⑥ 과 같은 이름으로 보내면 안 된다 (자기 사진을 다시 검사하고, 시스템 모니터가 촬영을 또 한 것으로 본다)
    (그 밖의 토픽·서비스·액션은 다른 역할 담당이라 만들지 않는다)

■ 팀 설정값 (실행 전에 터미널에 맞춰 둘 것)
    ROS_DOMAIN_ID=130
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    FASTRTPS_DEFAULT_PROFILES_FILE=~/.ros/fastdds_whitelist.xml

■ 결과 라벨 (= 트레이 번호, PcbResult 상수 그대로)
    0 NORMAL        정상
    1 DAMAGED       파손     ← YOLO 클래스 2 broken
    2 MISSING       누락     ← YOLO 클래스 0 missing
    3 MISASSEMBLED  조립불량 ← YOLO 클래스 1 misaligned (위치 틀어짐)

■ 위치 맞추기 (정렬)
    학습 사진은 보드가 항상 같은 자리에 찍혔다. 그래서 보드가 2 mm 만 밀려도 PatchCore 는 전부 불량으로 본다.
    → 검사 전에 기준 사진(weights/reference_normal.png, 학습에 쓴 정상 사진)에서 보드 모양을 잘라 두고,
      들어온 사진에서 같은 모양을 찾아(템플릿 매칭) 기준 위치로 옮긴 뒤 검사한다.

■ 배경 맞추기
    검사 카메라의 조명 줄무늬는 카메라에 붙어 있어서, 보드를 옮기면(위치 맞추기) 줄무늬가 엉뚱한 곳에 온다.
    PatchCore 는 보드 둘레의 벨트·조명까지 보기 때문에 이 차이만으로도 정상을 불량으로 본다.
    → 위치를 맞춘 뒤 보드 영역(기준 보드 사각형 + 여유 BOARD_MARGIN)만 남기고 나머지를 기준 사진의 배경으로 바꾼다.
      모델은 보드만 비교하게 되고, 기준 사진 배경 = 학습 사진 배경이라 다시 학습할 필요가 없다.
    → 라벨링 사진에는 바꾸기 전(위치만 맞춘) 실제 사진을 저장한다.

■ confidence (0.0 ~ 1.0)
    YOLO 로 판정한 경우 : 대표 박스의 확신도
    PatchCore 로만 판정  : 임계값에서 얼마나 떨어졌는지로 계산 (0.5 ~ 1.0)
                          정상  = 0.5 + 0.5 x (임계값 - 점수) / 임계값
                          불량  = 0.5 + 0.5 x (점수 - 임계값) / 임계값   (YOLO 박스가 없을 때)

■ 실행
    ros2 run pcb_inspection_ros inspection_node
    ros2 run pcb_inspection_ros inspection_node --ros-args -p threshold:=1.2486
    ros2 run pcb_inspection_ros inspection_node --ros-args -p annotated_max_width:=0   # ⑲ 원본 크기로

■ 흐름도 (사진 한 장 = PCB 한 장)

    ⑥ /inspection/snapshot  (PcbImage: pcb_id + image)
       │
       ├─ 이미 판정한 pcb_id 면 건너뜀 (TRANSIENT_LOCAL 이라 노드를 다시 켜면 마지막 사진이 또 온다)
       ▼
    ⓪ 위치 맞추기 ──────── 기준 사진과 같은 자리로 보드를 옮김 (밀린 픽셀 수를 로그·CSV 에 남김)
       ▼                     + 배경 맞추기: 보드 영역 밖을 기준 사진 배경으로 바꿈 (모델 입력용)
       ▼
    ① 원본 저장 ─────────── ~/vision/inspection_output/captures/<날짜>/<시각>_pcb<id>.png (정렬된 사진)
       ▼
    ② PatchCore 점수 ─┬─ 점수 <  임계값 ──▶ 0 NORMAL ───────────────┐
                      └─ 점수 >= 임계값 (불량)                       │
                             ▼                                       │
                      ③ YOLO ─┬─ broken     ──▶ 1 DAMAGED            │
                              ├─ missing    ──▶ 2 MISSING            │
                              ├─ misaligned ──▶ 3 MISASSEMBLED       │
                              └─ 박스 없음  ──▶ unknown_label (1)    │
       ┌─────────────────────────────────────────────────────────────┘
       ▼
    ④ ⑦ /vision/result 발행 (PcbResult: pcb_id, label, confidence) — PCB 한 장당 1 번
       ▼
    ⑤ 라벨링 사진 저장 ──── ~/vision/inspection_output/labeled/<날짜>/<시각>_pcb<id>_<라벨>_<이름>.jpg
       │                    + ⑲ /vision/annotated 발행 (⑤ ~ ⑦ 이 실패해도 판정은 이미 나갔으므로 오류 로그만)
       ▼
    ⑥ 원본 삭제
       ▼
    ⑦ CSV 한 줄 추가 ────── ~/vision/inspection_output/results/inspection_log.csv (날짜·시간순으로 계속 쌓임)

    ※ 도중에 오류가 나면 결과를 발행하지 않고, 원본 사진을 남긴 채 오류 로그만 남긴다.
"""
import array
import csv
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from sensor_msgs.msg import Image as ImageMsg
from pcb_interfaces.msg import PcbImage, PcbResult

# 같은 폴더의 config.py, patchcore.py 를 찾을 수 있게 이 파일의 폴더를 검색 경로에 넣는다
sys.path.insert(0, str(Path(__file__).resolve().parent))
import config                                   # noqa: E402
from patchcore import PatchCore, load_image     # noqa: E402


# ══════════════════════════════════════════════════════════════════════
# 1. 설정 — 경로와 값은 여기서만 고치면 된다
# ══════════════════════════════════════════════════════════════════════
def _weights_dir():
    """모델 폴더 찾기.
    ros2 run 으로 실행: 빌드할 때 설치된 install/pcb_inspection_ros/share/pcb_inspection_ros/weights/
    python 으로 직접 실행: src 의 weights/ (패키지 맨 위 또는 이 파일 옆)"""
    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory("pcb_inspection_ros")) / "weights"
        if (share / "patchcore_pcb.pt").is_file():
            return share
    except Exception:
        pass
    here = Path(__file__).resolve().parent
    for folder in (here / "weights", here.parent / "weights"):
        if folder.is_dir():
            return folder
    return here / "weights"


WEIGHTS_DIR = _weights_dir()

# 모델 (학습 결과)
PATCHCORE_MODEL = WEIGHTS_DIR / "patchcore_pcb.pt"   # 정상 기억 노트 + 학습 때 임계값
YOLO_MODEL = WEIGHTS_DIR / "yolo_pcb.pt"             # 불량 종류 찾는 YOLO (3 클래스)
REFERENCE_IMAGE = WEIGHTS_DIR / "reference_normal.png"  # 위치 맞추기 기준 (학습에 쓴 정상 사진 1 장, 640x480)

# 저장 위치 (설치 폴더가 아니라 고정된 곳에 저장. 다시 빌드해도 결과가 지워지지 않는다)
OUTPUT_DIR = Path.home() / "vision" / "inspection_output"
CAPTURE_DIR = OUTPUT_DIR / "captures"                     # ① 원본 임시 저장 (검사 끝나면 삭제)
LABELED_DIR = OUTPUT_DIR / "labeled"                      # ⑤ 라벨링 사진
CSV_PATH = OUTPUT_DIR / "results" / "inspection_log.csv"  # ⑦ 결과 기록

# 토픽 (팀 약속. 바꾸지 말 것)
SNAPSHOT_TOPIC = "/inspection/snapshot"     # ⑥ 구독
RESULT_TOPIC = "/vision/result"             # ⑦ 발행
ANNOTATED_TOPIC = "/vision/annotated"       # ⑲ 발행 (라벨링 사진)
ANNOTATED_MAX_WIDTH = 640                   # ⑲ 사진 가로가 이보다 크면 줄여서 보낸다 (웹이 가볍게). 0 = 원본 크기

# QoS (팀 약속 v0.3.1)
#   ⑥ 사진 · ⑲ 라벨링 사진: RELIABLE + TRANSIENT_LOCAL, depth 10
#     → 비전을 다시 켜는 사이에 찍힌 사진도 받는다 (지난 사진이 다시 와도 시스템 모니터가 모르는 pcb_id 판정은 버린다).
#       웹을 나중에 열어도 마지막 ⑲ 가 보인다
SNAPSHOT_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
ANNOTATED_QOS = SNAPSHOT_QOS
#   ⑦ 결과: 기본 (depth 10 = RELIABLE + VOLATILE)
RESULT_QOS_DEPTH = 10

# 판정 기준
THRESHOLD = 1.2486                  # PatchCore 점수가 이 값 이상이면 불량 → YOLO 실행
UNKNOWN_LABEL = PcbResult.DAMAGED   # 불량인데 YOLO 박스가 하나도 없을 때 보낼 라벨 (1 파손)
YOLO_CONF = config.YOLO_CONF        # YOLO 박스 확신도 기준 (0.25)

# 위치 맞추기
ALIGN_MAX_SHIFT = 40        # 보드를 찾아볼 범위 (기준 위치에서 위아래좌우 몇 픽셀까지)
ALIGN_MIN_SCORE = 0.6       # 일치도가 이보다 낮으면 보드를 못 찾은 것으로 보고 옮기지 않는다 (배경도 안 바꿈)
                            #   크게 깨진 보드는 0.4 대가 나와서, 0.3 이면 엉뚱한 곳으로 옮겼다
BOARD_MARGIN = 10           # 배경 맞추기: 기준 보드 사각형 둘레로 남길 여유 (픽셀). 부품이 조금 삐져나와도 남는다


# ══════════════════════════════════════════════════════════════════════
# 2. 라벨 (팀 약속: 라벨 = 트레이 번호)
# ══════════════════════════════════════════════════════════════════════
LABEL_OF_CLASS = {                                  # YOLO 클래스 이름 → PcbResult 라벨
    "broken": PcbResult.DAMAGED,                    # 1 파손
    "missing": PcbResult.MISSING,                   # 2 누락
    "misaligned": PcbResult.MISASSEMBLED,           # 3 조립불량
}
NAME_KO = {0: "정상", 1: "파손", 2: "누락", 3: "조립불량"}
NAME_EN = {0: "normal", 1: "damaged", 2: "missing", 3: "misassembled"}   # 파일 이름, 사진 글자용

BOX_COLOR = {"missing": (0, 0, 255), "misaligned": (0, 165, 255), "broken": (255, 0, 255)}  # BGR
CSV_HEADER = ["datetime", "pcb_id", "label", "label_name", "confidence", "patchcore_score", "threshold",
              "align_dx", "align_dy", "align_score", "yolo_detections", "labeled_image", "process_ms"]


# ══════════════════════════════════════════════════════════════════════
# 3. 도움 함수
# ══════════════════════════════════════════════════════════════════════
def image_msg_to_rgb(img_msg):
    """sensor_msgs/Image → (세로, 가로, 3) RGB 배열. 팀 약속 인코딩: rgb8, bgr8, rgba8, bgra8, mono8
    cv_bridge 대신 직접 바꾼다 (가상환경 numpy 2.x 와 cv_bridge 가 충돌할 수 있어서)."""
    channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}.get(img_msg.encoding)
    if channels is None:
        raise ValueError(f"지원하지 않는 인코딩: {img_msg.encoding}")
    rows = np.frombuffer(bytes(img_msg.data), dtype=np.uint8).reshape(img_msg.height, img_msg.step)
    img = rows[:, :img_msg.width * channels].reshape(img_msg.height, img_msg.width, channels)  # 줄 끝 여백 제거
    if img_msg.encoding == "mono8":
        return np.repeat(img, 3, axis=2)
    if img_msg.encoding.startswith("bgr"):
        img = img[:, :, 2::-1]                                    # BGR → RGB
    return np.ascontiguousarray(img[:, :, :3])


def bgr_to_image_msg(bgr, max_width=0):
    """BGR 배열 → sensor_msgs/Image (bgr8). cv_bridge 없이. max_width 보다 넓으면 비율대로 줄인다."""
    h, w = bgr.shape[:2]
    if max_width and w > max_width:
        bgr = cv2.resize(bgr, (max_width, round(h * max_width / w)), interpolation=cv2.INTER_AREA)
        h, w = bgr.shape[:2]
    bgr = np.ascontiguousarray(bgr)
    msg = ImageMsg(height=h, width=w, encoding="bgr8", is_bigendian=0, step=w * 3)
    msg.data = array.array("B", bgr.tobytes())
    return msg


def board_box(rgb, margin=4):
    """초록 PCB 판이 있는 사각형 (x1, y1, x2, y2). 초록색 = G 가 R, B 보다 15 이상 큰 픽셀"""
    r, g, b = (rgb[:, :, i].astype(int) for i in range(3))
    ys, xs = np.nonzero((g > r + 15) & (g > b + 15))
    if len(xs) == 0:
        raise ValueError("기준 사진에서 초록 PCB 를 찾지 못했습니다")
    h, w = rgb.shape[:2]
    return (max(0, xs.min() - margin), max(0, ys.min() - margin),
            min(w, xs.max() + 1 + margin), min(h, ys.max() + 1 + margin))


def patchcore_confidence(score, threshold):
    """PatchCore 점수만으로 판정했을 때의 확신도 (0.5 ~ 1.0). 임계값에서 멀수록 1 에 가깝다."""
    margin = abs(score - threshold) / threshold
    return float(min(1.0, 0.5 + 0.5 * margin))


def draw_labeled(rgb, pcb_id, label, confidence, score, threshold, detections):
    """라벨링 사진: 원본 + ROI 테두리 + YOLO 박스 + 판정 글자 (BGR 배열을 돌려준다)"""
    img = np.ascontiguousarray(rgb[:, :, ::-1])                  # OpenCV 는 BGR
    ox, oy = 0, 0
    if config.ROI:
        ox, oy = config.ROI[0], config.ROI[1]
        cv2.rectangle(img, config.ROI[:2], config.ROI[2:], (160, 160, 160), 1)
    for name, conf, (x1, y1, x2, y2) in detections:              # YOLO 좌표는 ROI 기준 → 원본 기준으로 이동
        color = BOX_COLOR.get(name, (255, 255, 255))
        cv2.rectangle(img, (x1 + ox, y1 + oy), (x2 + ox, y2 + oy), color, 2)
        cv2.putText(img, f"{name} {conf:.2f}", (x1 + ox, max(12, y1 + oy - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
    text_color = (0, 200, 0) if label == PcbResult.NORMAL else (0, 0, 255)
    cv2.putText(img, f"PCB #{pcb_id}  {label} {NAME_EN[label].upper()}  conf={confidence:.2f}",
                (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, text_color, 2)   # putText 는 한글 불가
    cv2.putText(img, f"score={score:.3f} thr={threshold:.3f}",
                (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.5, text_color, 1)
    return img


# ══════════════════════════════════════════════════════════════════════
# 4. 비전 판정 노드
# ══════════════════════════════════════════════════════════════════════
class InspectionNode(Node):

    # ──────────────── 시작 준비 ────────────────
    def __init__(self):
        super().__init__("pcb_inspection_node")       # 팀 웹 '토픽 연결 상태' 표에 이 이름으로 보인다
        self.log = self.get_logger()
        self.count = 0
        self.last_pcb_id = None            # 같은 pcb_id 를 두 번 판정하지 않게
        self.load_params()
        self.load_models()
        self.prepare_csv()

        # ⑦ 발행: /vision/result  pcb_interfaces/msg/PcbResult  기본 QoS (depth 10)
        self.pub = self.create_publisher(PcbResult, RESULT_TOPIC, RESULT_QOS_DEPTH)
        # ⑲ 발행: /vision/annotated  pcb_interfaces/msg/PcbImage  RELIABLE + TRANSIENT_LOCAL, depth 10
        self.annotated_pub = self.create_publisher(PcbImage, ANNOTATED_TOPIC, ANNOTATED_QOS)
        # ⑥ 구독: /inspection/snapshot  pcb_interfaces/msg/PcbImage  RELIABLE + TRANSIENT_LOCAL, depth 10
        self.sub = self.create_subscription(PcbImage, SNAPSHOT_TOPIC, self.on_snapshot, SNAPSHOT_QOS)

        self.log.info(f"구독 ⑥ {SNAPSHOT_TOPIC} (PcbImage, RELIABLE+TRANSIENT_LOCAL) → "
                      f"발행 ⑦ {RESULT_TOPIC} (PcbResult), ⑲ {ANNOTATED_TOPIC} (PcbImage) | 임계값 {self.threshold:.4f}")
        self.log.info(f"저장 위치: {OUTPUT_DIR}")
        self.log.info("사진 기다리는 중...")

    def load_params(self):
        """ROS 파라미터 (판정 기준과 모델 경로만. 토픽 이름과 QoS 는 팀 약속이라 파라미터로 열지 않는다)"""
        self.declare_parameter("threshold", THRESHOLD)
        self.declare_parameter("unknown_label", int(UNKNOWN_LABEL))
        self.declare_parameter("patchcore_model", str(PATCHCORE_MODEL))
        self.declare_parameter("yolo_model", str(YOLO_MODEL))
        self.declare_parameter("annotated_max_width", ANNOTATED_MAX_WIDTH)
        get = lambda name: self.get_parameter(name).value
        self.annotated_max_width = int(get("annotated_max_width"))
        self.threshold = float(get("threshold"))
        self.unknown_label = int(get("unknown_label"))
        self.patchcore_model = Path(get("patchcore_model")).expanduser()
        self.yolo_model = Path(get("yolo_model")).expanduser()

    def load_models(self):
        """모델은 처음에 한 번만 불러온다 (사진마다 불러오면 너무 느리다)"""
        from ultralytics import YOLO

        for path in (self.patchcore_model, self.yolo_model):
            if not path.is_file():
                raise FileNotFoundError(f"모델 파일이 없습니다: {path}")

        self.log.info(f"PatchCore 불러오는 중: {self.patchcore_model}")
        self.patchcore = PatchCore().load(self.patchcore_model)
        if abs(self.patchcore.threshold - self.threshold) > 1e-4:
            self.log.warn(f"학습 때 임계값 {self.patchcore.threshold:.4f} ≠ 사용할 임계값 {self.threshold:.4f}"
                          " → 사용할 임계값으로 판정합니다")

        self.log.info(f"YOLO 불러오는 중: {self.yolo_model}")
        self.yolo = YOLO(str(self.yolo_model))
        # 모델의 클래스 순서가 config 와 다르면 누락/조립불량/파손이 뒤바뀐다 → 시작할 때 막는다
        model_classes = [self.yolo.names[i] for i in range(len(self.yolo.names))]
        config_classes = [config.YOLO_CLASSES[i] for i in range(len(config.YOLO_CLASSES))]
        if model_classes != config_classes:
            raise RuntimeError(f"YOLO 클래스 순서가 다릅니다: 모델 {model_classes} / config {config_classes}")
        unknown = set(model_classes) - set(LABEL_OF_CLASS)
        if unknown:
            raise RuntimeError(f"팀 라벨로 바꿀 수 없는 YOLO 클래스: {unknown}")
        self.log.info("YOLO 클래스 → 팀 라벨: " + ", ".join(
            f"{c} → {LABEL_OF_CLASS[c]} {NAME_KO[LABEL_OF_CLASS[c]]}" for c in model_classes))

        self.yolo.predict(np.zeros((480, 640, 3), np.uint8), conf=YOLO_CONF, verbose=False)  # 워밍업
        self.load_reference()
        self.log.info("모델 준비 완료")

    def load_reference(self):
        """위치 맞추기 기준: 기준 사진에서 보드 부분만 잘라 템플릿으로 둔다"""
        if not REFERENCE_IMAGE.is_file():
            raise FileNotFoundError(f"기준 사진이 없습니다: {REFERENCE_IMAGE}")
        ref = cv2.imread(str(REFERENCE_IMAGE))[:, :, ::-1]                       # BGR → RGB
        self.ref_rgb = np.ascontiguousarray(ref)                                  # 배경 맞추기에 쓰는 기준 배경
        self.ref_size = ref.shape[:2]
        self.tpl_box = board_box(ref)                                             # 기준 사진의 보드 위치
        self.keep_box = board_box(ref, margin=BOARD_MARGIN)                       # 배경 맞추기에서 남길 영역
        x1, y1, x2, y2 = self.tpl_box
        self.template = cv2.cvtColor(np.ascontiguousarray(ref[y1:y2, x1:x2]), cv2.COLOR_RGB2GRAY)
        self.log.info(f"위치 맞추기 기준: {REFERENCE_IMAGE.name} 보드 위치 {self.tpl_box}")

    def prepare_csv(self):
        """CSV 가 없으면 제목 줄을 만든다. 있으면 그 아래로 계속 이어 쓴다.
        예전 형식(제목 줄이 다름) 파일이 있으면 이름을 바꿔 보관하고 새로 시작한다."""
        CSV_PATH.parent.mkdir(parents=True, exist_ok=True)
        if CSV_PATH.is_file() and CSV_PATH.stat().st_size > 0:
            with open(CSV_PATH, encoding="utf-8-sig") as f:
                header = next(csv.reader(f), [])
            if header == CSV_HEADER:
                return
            old = CSV_PATH.with_name(f"inspection_log_old_{datetime.now():%Y%m%d_%H%M%S}.csv")
            CSV_PATH.rename(old)
            self.log.warn(f"예전 형식 CSV 를 {old.name} 로 보관하고 새로 만듭니다")
        with open(CSV_PATH, "w", newline="", encoding="utf-8-sig") as f:
            csv.writer(f).writerow(CSV_HEADER)

    # ──────────────── PCB 사진 한 장 처리 (흐름도 ①~⑦) ────────────────
    def on_snapshot(self, msg):
        pcb_id = int(msg.pcb_id)
        if pcb_id == self.last_pcb_id:
            self.log.info(f"PCB #{pcb_id} 는 이미 판정함 → 건너뜀")
            return
        if pcb_id <= 0:
            self.log.warn(f"pcb_id={pcb_id} (0 = 없음) 인 사진입니다. 그대로 판정합니다")

        start = time.perf_counter()
        now = datetime.now()
        day = now.strftime("%Y%m%d")                                     # 날짜 폴더 이름
        stamp = f"{now:%H%M%S_%f}"[:-3] + f"_pcb{pcb_id}"                # 시분초_밀리초_pcb번호
        self.count += 1
        img = msg.image
        self.log.info(f"━━━ [{self.count}] PCB #{pcb_id} (벨트 {msg.line_id}, {msg.board_type}) 사진 수신 "
                      f"{img.width}x{img.height} {img.encoding} "
                      f"({now:%Y-%m-%d %H:%M:%S}) ━━━")
        raw_path = None
        try:
            rgb = image_msg_to_rgb(img)
            rgb, align = self.align(rgb)                                                 # ⓪ 위치 맞추기
            model_rgb = self.replace_background(rgb, align)                              # ⓪ 배경 맞추기
            raw_path = self.save_raw(model_rgb, day, stamp)                              # ① (모델 입력)
            score = self.run_patchcore(raw_path)                                         # ②
            if score < self.threshold:
                label, confidence, detections = PcbResult.NORMAL, patchcore_confidence(score, self.threshold), []
            else:
                label, confidence, detections = self.run_yolo(raw_path, score)           # ③
            self.publish(pcb_id, label, confidence)                                      # ④
            self.last_pcb_id = pcb_id
        except Exception as e:
            self.log.error(f"PCB #{pcb_id} 검사 실패 → 결과 발행 안 함: {e!r} | 원본: {raw_path}")
            return

        # 판정은 이미 보냈다. 아래(라벨링 사진, ⑲, CSV)가 실패해도 오류 로그만 남긴다
        try:
            labeled_path, labeled = self.save_labeled(rgb, pcb_id, label, confidence, score, detections,
                                                      day, stamp)                        # ⑤
            self.publish_annotated(msg, labeled)                                         # ⑤ ⑲
            self.delete_raw(raw_path)                                                    # ⑥
            ms = (time.perf_counter() - start) * 1000
            self.write_csv(now, pcb_id, label, confidence, score, align, detections, labeled_path, ms)  # ⑦
        except Exception as e:
            self.log.error(f"PCB #{pcb_id} 판정 발행 뒤 처리 실패 (판정은 보냄): {e!r} | 원본: {raw_path}")

    # ⓪ 위치 맞추기 → (정렬된 사진, (dx, dy, 일치도))
    def align(self, rgb):
        h, w = rgb.shape[:2]
        if (h, w) != self.ref_size:
            self.log.warn(f"⓪ 사진 크기 {w}x{h} 가 기준 {self.ref_size[1]}x{self.ref_size[0]} 와 다릅니다 "
                          "(ROI·모델이 맞지 않을 수 있음)")
        x1, y1, x2, y2 = self.tpl_box
        m = ALIGN_MAX_SHIFT
        sx1, sy1, sx2, sy2 = max(0, x1 - m), max(0, y1 - m), min(w, x2 + m), min(h, y2 + m)
        gray = cv2.cvtColor(np.ascontiguousarray(rgb[sy1:sy2, sx1:sx2]), cv2.COLOR_RGB2GRAY)
        if gray.shape[0] < self.template.shape[0] or gray.shape[1] < self.template.shape[1]:
            self.log.warn("⓪ 찾을 범위가 기준보다 작아서 위치 맞추기를 건너뜁니다")
            return rgb, (0, 0, 0.0)
        result = cv2.matchTemplate(gray, self.template, cv2.TM_CCOEFF_NORMED)
        _, match, _, (lx, ly) = cv2.minMaxLoc(result)
        dx, dy = sx1 + lx - x1, sy1 + ly - y1                       # 보드가 기준보다 밀린 픽셀 수 (+ 오른쪽/아래)
        if match < ALIGN_MIN_SCORE:
            self.log.warn(f"⓪ 보드를 찾지 못함 (일치도 {match:.2f}) → 옮기지 않고 그대로 검사")
            return rgb, (0, 0, float(match))
        if dx == 0 and dy == 0:
            self.log.info(f"⓪ 위치 맞추기: 이미 기준 위치 (일치도 {match:.2f})")
            return rgb, (0, 0, float(match))
        shift = np.float32([[1, 0, -dx], [0, 1, -dy]])               # 반대로 옮겨서 기준 위치로
        aligned = cv2.warpAffine(rgb, shift, (w, h), borderMode=cv2.BORDER_REPLICATE)
        self.log.info(f"⓪ 위치 맞추기: 보드가 오른쪽 {dx:+d}px, 아래 {dy:+d}px 밀려 있어 되돌림 (일치도 {match:.2f})")
        return aligned, (int(dx), int(dy), float(match))

    # ⓪ 배경 맞추기 → 모델에 넣을 사진 (보드 영역만 실제, 나머지는 기준 배경)
    def replace_background(self, rgb, align):
        dx, dy, match = align
        if match < ALIGN_MIN_SCORE or rgb.shape != self.ref_rgb.shape:
            self.log.info("⓪ 배경 맞추기: 보드 위치를 확신할 수 없어 건너뜀")
            return rgb
        x1, y1, x2, y2 = self.keep_box
        out = self.ref_rgb.copy()
        out[y1:y2, x1:x2] = rgb[y1:y2, x1:x2]
        self.log.info(f"⓪ 배경 맞추기: 보드 영역 {self.keep_box} 밖을 기준 배경으로 바꿈")
        return out

    # ① 원본 저장
    def save_raw(self, rgb, day, stamp):
        folder = CAPTURE_DIR / day
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f"{stamp}.png"                                  # PNG: 화질 손실 없음
        cv2.imwrite(str(path), rgb[:, :, ::-1])
        self.log.info(f"① 원본 저장: {path}")
        return path

    # ② PatchCore
    def run_patchcore(self, raw_path):
        score, _ = self.patchcore.predict(raw_path)                     # 안에서 config.ROI 로 자른다
        if score < self.threshold:
            self.log.info(f"② PatchCore {score:.4f} < 임계값 {self.threshold:.4f} → 정상")
        else:
            self.log.info(f"② PatchCore {score:.4f} >= 임계값 {self.threshold:.4f} → 불량, YOLO 실행")
        return score

    # ③ YOLO → (라벨, 확신도, 박스 목록)
    def run_yolo(self, raw_path, score):
        crop_bgr = np.array(load_image(raw_path))[:, :, ::-1]           # PatchCore 와 같은 ROI 로 자른 사진
        result = self.yolo.predict(crop_bgr, conf=YOLO_CONF, verbose=False)[0]
        detections = []
        for box in result.boxes:
            name = config.YOLO_CLASSES[int(box.cls)]
            conf = float(box.conf)
            xyxy = [int(v) for v in box.xyxy[0].tolist()]
            detections.append((name, conf, xyxy))
            label = LABEL_OF_CLASS[name]
            self.log.info(f"③ YOLO 박스: {name} → {label} {NAME_KO[label]} 확신도 {conf:.2f} {xyxy}")

        if not detections:
            confidence = patchcore_confidence(score, self.threshold)
            self.log.warn(f"③ YOLO 박스 없음 → {self.unknown_label} ({NAME_KO.get(self.unknown_label, '?')}) 로 처리")
            return self.unknown_label, confidence, detections
        best = max(detections, key=lambda d: d[1])                      # 가장 확실한 박스로 대표 판정
        return LABEL_OF_CLASS[best[0]], best[1], detections

    # ④ 결과 발행 (PCB 한 장당 1 번)
    def publish(self, pcb_id, label, confidence):
        msg = PcbResult()
        msg.pcb_id = int(pcb_id)
        msg.label = int(label)
        msg.confidence = float(confidence)
        self.pub.publish(msg)
        self.log.info(f"④ 발행 {RESULT_TOPIC}: pcb_id={pcb_id}, label={label} ({NAME_KO.get(label, '?')}), "
                      f"confidence={confidence:.2f}")

    # ⑤ 라벨링 사진 저장 → (경로, 라벨링 사진 BGR)
    def save_labeled(self, rgb, pcb_id, label, confidence, score, detections, day, stamp):
        folder = LABELED_DIR / day
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f"{stamp}_{label}_{NAME_EN.get(label, 'unknown')}.jpg"
        labeled = draw_labeled(rgb, pcb_id, label, confidence, score, self.threshold, detections)
        cv2.imwrite(str(path), labeled)
        self.log.info(f"⑤ 라벨링 저장: {path}")
        return path, labeled

    # ⑤ ⑲ 라벨링 사진 발행 (받은 ⑥ 의 pcb_id, 벨트, 보드, 촬영 시각을 그대로 붙인다)
    def publish_annotated(self, src, labeled):
        out = PcbImage(pcb_id=src.pcb_id, line_id=src.line_id, board_type=src.board_type)
        out.image = bgr_to_image_msg(labeled, self.annotated_max_width)
        out.image.header = src.image.header                            # 촬영 시각 / 프레임 그대로
        self.annotated_pub.publish(out)
        self.log.info(f"⑲ 발행 {ANNOTATED_TOPIC} PCB #{src.pcb_id} {out.image.width}x{out.image.height}")

    # ⑥ 원본 삭제 (라벨링 사진이 저장된 다음에만)
    def delete_raw(self, raw_path):
        raw_path.unlink(missing_ok=True)
        self.log.info(f"⑥ 원본 삭제: {raw_path.name}")

    # ⑦ CSV 기록
    def write_csv(self, now, pcb_id, label, confidence, score, align, detections, labeled_path, ms):
        dets = "; ".join(f"{name}({conf:.2f})" for name, conf, _ in detections)
        dx, dy, match = align
        row = [now.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3], pcb_id, label, NAME_KO.get(label, "?"),
               f"{confidence:.3f}", f"{score:.4f}", f"{self.threshold:.4f}", dx, dy, f"{match:.3f}",
               dets, str(labeled_path), f"{ms:.1f}"]
        with open(CSV_PATH, "a", newline="", encoding="utf-8-sig") as f:
            csv.writer(f).writerow(row)
        self.log.info(f"⑦ CSV 기록 완료 ({ms:.0f} ms)")


# ══════════════════════════════════════════════════════════════════════
# 5. 실행
# ══════════════════════════════════════════════════════════════════════
def main():
    rclpy.init()
    node = None
    try:
        node = InspectionNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
