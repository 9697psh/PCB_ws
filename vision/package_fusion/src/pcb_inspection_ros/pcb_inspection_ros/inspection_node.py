#!/usr/bin/env python3
"""
==========================================================================
 inspection_node.py — 비전 PC 판정 노드 (PatchCore → YOLO → /vision/result)
==========================================================================

■ 팀 인터페이스 약속 (INTERFACE_PROMPT.md) 중 비전 PC 담당
    구독 ⑥  /inspection/snapshot   pcb_interfaces/msg/PcbImage    RELIABLE + TRANSIENT_LOCAL, depth 10
    발행 ⑦  /vision/result         pcb_interfaces/msg/PcbResult   기본 (depth 10 = RELIABLE + VOLATILE)
    발행 ⑲  /vision/annotated      pcb_interfaces/msg/PcbImage    RELIABLE + TRANSIENT_LOCAL, depth 10
            라벨링 사진 (박스 + 판정 글자). 웹 "검사 사진" 카드의 검출 결과에 뜬다 (팀 규약 v0.3.2)
            ※ ⑲ 를 ⑥ 과 같은 이름으로 보내면 안 된다 (자기 사진을 다시 검사하고, 시스템 모니터가 촬영을 또 한 것으로 본다)
    (그 밖의 토픽·서비스·액션은 다른 역할 담당이라 만들지 않는다)

■ SMT 셀 약속 v2 (smt_contract.py VERSION = 2 — 팀 공용 파일, 고치지 않는다. 이름·QoS 는 모두 여기서 가져온다)
    구독 ⑥  /inspection/snapshot      PcbImage     board_type = "picow_panel" 이면 패널 사진 (pcb_id = panel_id)
    구독 S5 /smt/aoi/panel_info       std_msgs/String (JSON)  smt.qos(PANEL_INFO) = RELIABLE + TRANSIENT_LOCAL, 10
            유닛 6 개의 명목 ROI, 피듀셜 3 개 명목 위치, mm_per_px, usb_up. ⑥ 바로 앞에 온다 (없으면 1 초 기다림)
    발행 S6 /smt/vision/unit_results  std_msgs/String (JSON)  smt.qos(UNIT_RESULTS) = RELIABLE + VOLATILE, 10
            유닛 6 개의 원인 label(0 ~ 3, 판정 못 함 -1)과 confidence. 처분(OK/REPAIR/NG)은 시스템 모니터가 정한다
    발행 ⑲  /vision/annotated         PcbImage     패널 검출 그림 (가로 1280 이하, board_type = "picow_panel")
    ※ 패널 사진에는 ⑦ /vision/result 를 보내지 않는다. 단품 사진(board_type = "picow")은 예전처럼 ⑦ 만
    ※ /smt/sim/ground_truth (S8) 는 정답이라 구독하지 않는다
    유닛 판정: 피듀셜로 패널 어긋남(이동 + 회전) 보정 → 유닛마다 단품 검사 사진과 같은 배율·방향·자리로 옮겨
               (smt_panel.py) 기존 PatchCore → YOLO 에 그대로 넣는다 (다시 학습하지 않음)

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
    ros2 run pcb_inspection_ros inspection_node --ros-args -p evidence:=false          # 근거(S6 reason / ⑲ 근거 그림) 끄기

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
import math
import sys
import time
import zlib
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from sensor_msgs.msg import Image as ImageMsg
from std_msgs.msg import String
from pcb_interfaces.msg import PcbImage, PcbResult

# 같은 폴더의 config.py, patchcore.py 를 찾을 수 있게 이 파일의 폴더를 검색 경로에 넣는다
sys.path.insert(0, str(Path(__file__).resolve().parent))
import config                                   # noqa: E402
import smt_contract as smt                      # noqa: E402  SMT 팀 약속 v2 (고치지 않는다. VERSION 이 다르면 smt.loads 가 버린다)
import smt_panel as sp                          # noqa: E402
import evidence                                 # noqa: E402  판정 근거: S6 reason / defects 측정값, ⑲ 근거 그림 (2026-12-02)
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
        if (share / "patchcore_pcb.pt").is_file() or (share / "fusion_model.pt").is_file():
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
#   ↑ 세 파일은 단품(board_type "picow") → ⑦ 판정용. 없으면 단품 판정만 꺼진다 (패널 판정은 아래 융합 모델로)
FUSION_MODEL = WEIGHTS_DIR / "fusion_model.pt"         # SMT 패널 판정: 세그(YOLO) + 깊이 융합 묶음 (fusion_judge.py)
PANEL_METHOD = "fusion"     # 패널 판정 방법: "fusion" (융합 모델) / "unit_crop" (유닛을 잘라 단품 PatchCore → YOLO)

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

# QoS (팀 약속 v0.3.2. ⑥ PcbImage 에 depth 칸이 생긴 것 말고는 v0.3.1 과 같다)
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

# SMT 패널 (토픽 이름·QoS 는 smt_contract.py 에서 가져온다)
S5_WAIT_S = 1.0             # ⑥ 패널 사진을 받았는데 그 panel_id 의 S5 가 없으면 이만큼 기다린다 (약속)
S6_DEADLINE_S = 8.0         # ⑥ 받고 이 안에 S6 을 보내야 한다 (약속). 넘으면 경고 로그
PANEL_ANNOTATED_MAX_WIDTH = 1280   # 패널 ⑲ 사진 가로 최대 (약속)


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

        # SMT 패널 (smt_contract.py v2)
        self.panel_info = {}               # panel_id -> S5 dict (최근 것)
        self.last_panel_info = None        # S5 가 끝내 안 오면 마지막 S5 의 유닛 배치(명목값)를 다시 쓴다
        self.pending = {}                  # panel_id -> (⑥ 메시지, 받은 시각)  S5 기다리는 중
        self.done_panels = set()           # 이미 판정한 패널 사진 (panel_id, 촬영 시각, 사진 일부 해시)
        # S5 구독: /smt/aoi/panel_info  std_msgs/String (JSON)  RELIABLE + TRANSIENT_LOCAL, depth 10
        self.s5_sub = self.create_subscription(String, smt.PANEL_INFO, self.on_panel_info, smt.qos(smt.PANEL_INFO))
        # S6 발행: /smt/vision/unit_results  std_msgs/String (JSON)  RELIABLE + VOLATILE, depth 10
        self.s6_pub = self.create_publisher(String, smt.UNIT_RESULTS, smt.qos(smt.UNIT_RESULTS))
        self.create_timer(0.1, self.check_pending)

        if self.single_ok:
            self.log.info(f"구독 ⑥ {SNAPSHOT_TOPIC} (PcbImage, RELIABLE+TRANSIENT_LOCAL) → "
                          f"발행 ⑦ {RESULT_TOPIC} (PcbResult), ⑲ {ANNOTATED_TOPIC} (PcbImage) | 임계값 {self.threshold:.4f}")
        else:
            self.log.warn("단품 모델(patchcore_pcb.pt / yolo_pcb.pt / reference_normal.png)이 없어 "
                          f"단품 사진(board_type 'picow') → ⑦ 판정은 꺼짐")
        how = (self.fusion.model_name if self.panel_method == "fusion"
               else f"유닛 잘라 단품 모델 (배율 {self.model_mm_per_px:.4f} mm/px)")
        self.log.info(f"SMT v{smt.VERSION}: board_type='{smt.PANEL_BOARD_TYPE}' 이면 구독 S5 {smt.PANEL_INFO} → "
                      f"발행 S6 {smt.UNIT_RESULTS} + ⑲ (⑦ 은 보내지 않음) | 패널 판정: {how}")
        self.log.info(f"저장 위치: {OUTPUT_DIR}")
        self.log.info("사진 기다리는 중...")

    def load_params(self):
        """ROS 파라미터 (판정 기준과 모델 경로만. 토픽 이름과 QoS 는 팀 약속이라 파라미터로 열지 않는다)"""
        self.declare_parameter("threshold", THRESHOLD)
        self.declare_parameter("unknown_label", int(UNKNOWN_LABEL))
        self.declare_parameter("patchcore_model", str(PATCHCORE_MODEL))
        self.declare_parameter("yolo_model", str(YOLO_MODEL))
        self.declare_parameter("annotated_max_width", ANNOTATED_MAX_WIDTH)
        self.declare_parameter("fusion_model", str(FUSION_MODEL))
        self.declare_parameter("panel_method", PANEL_METHOD)
        self.declare_parameter("evidence", True)          # 융합 판정의 근거를 S6 (reason, board_box_px, defects 측정값) 와 ⑲ 그림에 싣는다
        get = lambda name: self.get_parameter(name).value
        self.evidence_on = bool(get("evidence"))
        self.fusion_model = Path(get("fusion_model")).expanduser()
        self.panel_method = str(get("panel_method"))
        if self.panel_method not in ("fusion", "unit_crop"):
            raise ValueError(f"panel_method 는 fusion / unit_crop 중 하나: {self.panel_method}")
        self.annotated_max_width = int(get("annotated_max_width"))
        self.threshold = float(get("threshold"))
        self.unknown_label = int(get("unknown_label"))
        self.patchcore_model = Path(get("patchcore_model")).expanduser()
        self.yolo_model = Path(get("yolo_model")).expanduser()

    def load_models(self):
        """모델은 처음에 한 번만 불러온다 (사진마다 불러오면 너무 느리다)
        패널(SMT): 융합 모델 (panel_method = fusion) / 단품: PatchCore + YOLO (파일이 있을 때만)"""
        self.fusion = None
        if self.panel_method == "fusion":
            if not self.fusion_model.is_file():
                raise FileNotFoundError(f"융합 모델이 없습니다: {self.fusion_model} (panel_method:=unit_crop 이면 단품 모델로)")
            from fusion_judge import FusionJudge
            self.log.info(f"융합 모델 불러오는 중: {self.fusion_model}")
            self.fusion = FusionJudge(self.fusion_model)
            self.log.info(f"융합 모델 준비: {self.fusion.model_name}, 학습 사진 배율 {self.fusion.model_mmpp:.4f} mm/px")
        single = (self.patchcore_model, self.yolo_model, REFERENCE_IMAGE)
        self.single_ok = all(p.is_file() for p in single)
        if not self.single_ok:
            if self.panel_method == "unit_crop":
                raise FileNotFoundError(f"단품 모델 파일이 없습니다: {[str(p) for p in single if not p.is_file()]}")
            return
        self.load_single_models()

    def load_single_models(self):
        """단품 판정 모델: PatchCore → YOLO (+ 위치 맞추기 기준 사진)"""
        from ultralytics import YOLO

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
        # SMT 패널 유닛을 이 배율·자리·방향으로 옮겨 넣는다 (Pico W 긴 변 51 mm 로 기준 사진의 mm/px 를 구함)
        self.model_mm_per_px, self.model_center, self.model_vertical = sp.model_scale_from_reference(self.tpl_box)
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
        if msg.board_type == smt.PANEL_BOARD_TYPE:       # SMT 패널 사진 → S6 (⑦ 은 보내지 않는다)
            self.on_panel_snapshot(msg)
            return
        pcb_id = int(msg.pcb_id)
        if not self.single_ok:
            self.log.error(f"PCB #{pcb_id} 단품 사진: 단품 모델이 없어 판정하지 않음 (⑦ 안 보냄)")
            return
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

    # ══════════════════ SMT 패널 (smt_contract.py v2) ══════════════════
    # S5 받기: 유닛 배치 저장. 그 panel_id 의 ⑥ 이 먼저 와서 기다리고 있으면 바로 판정
    def on_panel_info(self, msg):
        try:
            d = smt.loads(msg.data)
        except (ValueError, TypeError) as e:
            self.log.warn(f"S5 {smt.PANEL_INFO} 버림 (약속 버전·형식이 다름): {e}")
            return
        problems = smt.check(smt.PANEL_INFO, d)
        if problems:
            self.log.warn(f"S5 panel_id={d.get('panel_id')} 이 약속과 다름 (그래도 씀): {problems[:3]}")
        pid = int(d["panel_id"])
        self.panel_info[pid] = d
        self.last_panel_info = d
        for old in sorted(self.panel_info)[:-20]:                      # 최근 20 개만 둔다
            self.panel_info.pop(old, None)
        self.log.info(f"S5 패널 #{pid} 유닛 배치 받음 (사진 {d['image']['width']}x{d['image']['height']}, "
                      f"{d['image']['mm_per_px']} mm/px, usb_up={d.get('usb_up')})")
        if pid in self.pending:
            snap, _ = self.pending.pop(pid)
            self.judge_panel(snap, d, "S5")

    # ⑥ 패널 사진 받기
    def on_panel_snapshot(self, msg):
        pid = int(msg.pcb_id)
        key = self.panel_key(msg)
        if key in self.done_panels:
            self.log.info(f"패널 #{pid} 사진은 이미 판정함 → 건너뜀")
            return
        info = self.panel_info.get(pid)
        if info is not None:
            self.judge_panel(msg, info, "S5")
            return
        self.pending[pid] = (msg, time.monotonic())
        self.log.info(f"⑥ 패널 #{pid} 사진 받음, 그 S5 가 아직 없음 → 최대 {S5_WAIT_S:.0f} 초 기다림")

    # S5 를 1 초 기다려도 없으면: 마지막 S5 의 유닛 배치(명목값)로, 그것도 없으면 전부 판정 못 함(-1)
    def check_pending(self):
        now = time.monotonic()
        for pid, (msg, t0) in list(self.pending.items()):
            if now - t0 < S5_WAIT_S:
                continue
            self.pending.pop(pid, None)
            if self.last_panel_info is not None:
                self.log.warn(f"패널 #{pid}: S5 가 {S5_WAIT_S:.0f} 초 안에 안 옴 → 마지막 S5 "
                              f"(패널 #{self.last_panel_info['panel_id']}) 의 유닛 배치로 판정")
                self.judge_panel(msg, dict(self.last_panel_info, panel_id=pid), "마지막 S5")
            else:
                self.log.error(f"패널 #{pid}: S5 를 한 번도 못 받아 유닛 위치를 모름 → 6 개 모두 label -1")
                self.judge_panel(msg, None, "S5 없음")

    @staticmethod
    def panel_key(msg):
        """같은 패널 사진인지 (Isaac 을 다시 켜면 panel_id 가 1 부터 다시 시작하므로 촬영 시각·사진 일부까지 본다)"""
        st = msg.image.header.stamp
        return (int(msg.pcb_id), int(st.sec), int(st.nanosec), zlib.crc32(bytes(msg.image.data[::4099])))

    # 패널 한 장 판정 → S6 (+ ⑲, 라벨링 사진, CSV)
    def judge_panel(self, msg, info, info_source):
        start = time.perf_counter()
        pid = int(msg.pcb_id)
        self.done_panels.add(self.panel_key(msg))
        now = datetime.now()
        day, stamp = now.strftime("%Y%m%d"), f"{now:%H%M%S_%f}"[:-3] + f"_panel{pid}"
        self.count += 1
        img = msg.image
        depth_msg = getattr(msg, "depth", None)                      # v0.3.2: 32FC1, m, image 와 같은 크기. 안 보내면 width == 0
        depth_note = (f"깊이 {depth_msg.width}x{depth_msg.height} {depth_msg.encoding}"
                      if depth_msg is not None and depth_msg.width else "깊이 없음")
        self.log.info(f"━━━ [{self.count}] 패널 #{pid} 사진 {img.width}x{img.height} {img.encoding}, {depth_note}, "
                      f"유닛 배치 = {info_source}, 판정 = {self.panel_method} ━━━")
        units, offset, drawn = {}, None, []
        try:
            rgb = image_msg_to_rgb(img)
            if info is not None and self.panel_method == "fusion":
                depth = depth_msg_to_array(depth_msg, rgb.shape[:2], self.log)
                units, offset, drawn = self.judge_units_fusion(rgb, depth, info)
            elif info is not None:
                units, offset, drawn = self.judge_units(rgb, info, day, stamp)
        except Exception as e:
            self.log.error(f"패널 #{pid} 판정 중 오류 → 판정 못 한 유닛은 label -1: {e!r}")
            rgb = None
        for i in range(smt.UNITS_PER_PANEL):                          # 약속: unit_index 0 ~ 5 를 한 번씩
            units.setdefault(i, {"unit_index": i, "label": -1, "confidence": 0.0})
        ms = (time.perf_counter() - start) * 1000
        d = {"panel_id": pid, "units": [units[i] for i in range(smt.UNITS_PER_PANEL)],
             "model": (self.fusion.model_name if self.panel_method == "fusion"
                       else f"patchcore+{self.yolo_model.stem} (unit crop)"), "elapsed_ms": round(ms, 1)}
        if offset is not None:
            d["fiducial_offset"] = offset
        self.publish_unit_results(d)
        if ms > S6_DEADLINE_S * 1000:
            self.log.warn(f"패널 #{pid} 판정 {ms:.0f} ms: 약속 {S6_DEADLINE_S:.0f} 초를 넘음")

        # 판정은 이미 보냈다. 아래(그림, ⑲, CSV)가 실패해도 오류 로그만 남긴다
        if rgb is None:
            return
        try:
            labeled = None
            if self.evidence_on and self.panel_method == "fusion" and any(x.get("explain") for x in drawn):
                try:
                    labeled = evidence.draw_panel_evidence(rgb, pid, d, drawn)          # ⑲ 근거 그림 (dH 겹침 + 근거 글)
                except Exception as e:
                    self.log.warn(f"패널 #{pid} 근거 그림 실패 → 기본 그림으로: {e!r}")
            if labeled is None:
                labeled = self.draw_panel(rgb, pid, d, drawn)
            folder = LABELED_DIR / day
            folder.mkdir(parents=True, exist_ok=True)
            path = folder / f"{stamp}.jpg"
            cv2.imwrite(str(path), labeled)
            self.log.info(f"⑤ 패널 라벨링 저장: {path}")
            out = PcbImage(pcb_id=msg.pcb_id, line_id=msg.line_id, board_type=msg.board_type)   # depth 는 비움
            out.image = bgr_to_image_msg(labeled, PANEL_ANNOTATED_MAX_WIDTH)
            out.image.header = img.header
            self.annotated_pub.publish(out)
            self.log.info(f"⑲ 발행 {ANNOTATED_TOPIC} 패널 #{pid} {out.image.width}x{out.image.height}")
            for u in d["units"]:
                ex = drawn_by_index(drawn).get(u["unit_index"], {})
                self.write_csv(now, smt.board_id(pid, u["unit_index"]), u["label"], u["confidence"],
                               ex.get("score", float("nan")), ex.get("align", (0, 0, 0.0)), ex.get("detections", []),
                               path, ms)
        except Exception as e:
            self.log.error(f"패널 #{pid} S6 발행 뒤 처리 실패 (판정은 보냄): {e!r}")

    def judge_units_fusion(self, rgb, depth, info):
        """융합 모델로 유닛 6 개 판정 → ({unit_index: S6 유닛 dict}, fiducial_offset 또는 None, 그림용 목록)
        S5 명목 ROI 를 피듀셜 보정(A)으로 옮긴 자리를 보드 자리로 넘긴다 (모델이 학습 때 받은 center_px / bbox_px 와 같은 뜻)"""
        H, W = rgb.shape[:2]
        k = W / float(info["image"]["width"])
        if abs(k - H / float(info["image"]["height"])) > 1e-3 or abs(k - 1.0) > 1e-6:
            self.log.warn(f"사진 {W}x{H} 가 S5 의 {info['image']['width']}x{info['image']['height']} 와 다름 → 좌표를 {k:.3f} 배로")
        mmpp = float(info["image"]["mm_per_px"]) / k
        A, offset, notes = sp.panel_offset(rgb, [[x * k, y * k] for x, y in info["fiducials_px"]], mmpp)
        self.log.info(f"피듀셜: {' / '.join(notes)} → 보정 {offset if offset else '못 함 (명목 위치 그대로)'}")
        theta = math.atan2(A[1, 0], A[0, 0])
        units_in, corners = [], {}
        for u in sorted(info["units"], key=lambda u: u["unit_index"]):
            idx = int(u["unit_index"])
            c4 = sp.roi_corners(A, [v * k for v in u["roi_px"]])
            corners[idx] = c4
            if not sp.inside(c4, W, H, margin=2):
                self.log.warn(f"유닛 {idx}: 보정한 ROI 가 사진 밖으로 나감 → label -1")
                continue
            center = sp.affine_apply(A, [[c * k for c in u["center_px"]]])[0]
            units_in.append({"unit": idx, "center_px": [float(center[0]), float(center[1])],
                             "bbox_px": [float(c4[:, 0].min()), float(c4[:, 1].min()), float(c4[:, 0].max()), float(c4[:, 1].max())]})
        # 패널 회전: 사진 좌표(y 아래)의 theta → 위에서 본 반시계 + (모델 yaw 규약, vision_depth.panel_yaw)
        evs = [] if self.evidence_on else None
        res, ms = self.fusion.judge(rgb, depth, units_in, -math.degrees(theta), mmpp, evidence=evs) if units_in else ([], {})
        ev_by = {e["unit"]: e for e in (evs or [])}
        from fusion_judge import unit_confidence
        units, drawn = {}, []
        for r in res:
            idx = r["unit"]
            conf = unit_confidence(r)
            entry = {"unit_index": idx, "label": r["label"], "confidence": conf,
                     "result": r["result"], "scores": r["scores"]}            # result / scores 는 약속에 없는 추가 칸 (받는 쪽은 무시)
            defects = []
            for x in r["defects"]:                                            # 세그 근거가 있으면 세그 상자, 아니면 보드 자리
                box = (r["seg"]["box_px"] if x["evidence"]["seg"] and r["seg"]
                       else [round(float(corners[idx][:, 0].min()), 1), round(float(corners[idx][:, 1].min()), 1),
                             round(float(np.ptp(corners[idx][:, 0])), 1), round(float(np.ptp(corners[idx][:, 1])), 1)])
                defects.append({"cls": f"{x['category']}:{x.get('slot', '')}:{x['type']}", "box_px": box,
                                "score": float(x["conf"])})
            exp = None
            if self.evidence_on:                                              # 근거: reason / board_box_px / defects 에 측정값·기준
                try:
                    exp = evidence.explain(r, ev_by.get(idx), corners[idx])
                    f6 = evidence.s6_fields(exp)
                    entry["reason"], entry["board_box_px"] = f6["reason"], f6["board_box_px"]
                    defects = f6["defects"]                                   # cls / box_px / score 칸은 그대로 + 측정값 칸
                except Exception as e:
                    self.log.warn(f"   유닛 {idx} 근거 만들기 실패 (판정은 그대로): {e!r}")
                    exp = None
            if defects:
                entry["defects"] = defects
            units[idx] = entry
            ev = ("S" if any(x["evidence"]["seg"] for x in r["defects"]) else "") + \
                 ("D" if any(x["evidence"]["depth"] for x in r["defects"]) else "")
            self.log.info(f"   유닛 {idx} → {r['result']} label {r['label']} ({NAME_KO.get(r['label'], '?')}) "
                          f"confidence {conf:.2f} 근거 {ev or '-'} 점수 {r['scores']}"
                          + (" [깊이 없음: 세그만]" if r["depth_missing"] else ""))
            if exp is not None and r["result"] != "NORMAL":
                self.log.info(f"      근거: {exp['reason']}")
            drawn.append({"unit_index": idx, "corners": corners[idx], "result": r["result"],
                          "defects": [{"cls": d["cls"].split(':')[0], "box_px": d["box_px"]} for d in defects
                                      if r["seg"] and d["box_px"] == r["seg"]["box_px"]],
                          "score": r["patchcore"] if r["patchcore"] is not None else float("nan"),
                          "explain": exp, "ev": ev_by.get(idx)})
        for idx, c4 in corners.items():
            if idx not in units:
                drawn.append({"unit_index": idx, "corners": c4})
        self.log.info(f"융합 판정 {ms.get('total', 0):.0f} ms (세그 {ms.get('seg', 0):.0f} ms)")
        return units, offset, drawn

    def judge_units(self, rgb, info, day, stamp):
        """유닛 6 개 판정 → ({unit_index: S6 유닛 dict}, fiducial_offset 또는 None, 그림용 목록)"""
        H, W = rgb.shape[:2]
        k = W / float(info["image"]["width"])                        # S5 와 사진 크기가 다르면 비율로 맞춘다
        if abs(k - H / float(info["image"]["height"])) > 1e-3 or abs(k - 1.0) > 1e-6:
            self.log.warn(f"사진 {W}x{H} 가 S5 의 {info['image']['width']}x{info['image']['height']} 와 다름 → 좌표를 {k:.3f} 배로")
        mmpp = float(info["image"]["mm_per_px"]) / k
        fids = [[x * k, y * k] for x, y in info["fiducials_px"]]
        A, offset, notes = sp.panel_offset(rgb, fids, mmpp)
        self.log.info(f"피듀셜: {' / '.join(notes)} → 보정 {offset if offset else '못 함 (명목 위치 그대로)'}")
        theta = math.atan2(A[1, 0], A[0, 0])
        usb_up = bool(info.get("usb_up", True))
        units, drawn = {}, []
        for u in sorted(info["units"], key=lambda u: u["unit_index"]):
            idx = int(u["unit_index"])
            try:
                res = self.judge_unit(rgb, u, A, theta, k, mmpp, usb_up, day, f"{stamp}_u{idx}")
            except Exception as e:
                self.log.error(f"유닛 {idx} 판정 실패 → label -1: {e!r}")
                res = {"unit_index": idx, "label": -1, "confidence": 0.0,
                       "corners": sp.roi_corners(A, [v * k for v in u["roi_px"]])}
            entry = {"unit_index": idx, "label": int(res["label"]), "confidence": round(float(res["confidence"]), 3)}
            if res.get("defects"):
                entry["defects"] = res["defects"]
            units[idx] = entry
            drawn.append(res)
        return units, offset, drawn

    def judge_unit(self, rgb, u, A, theta, k, mmpp, usb_up, day, stamp):
        """유닛 하나: 단품 사진처럼 옮김 → 기존 ⓪ 위치·배경 맞추기 → ② PatchCore → ③ YOLO"""
        idx = int(u["unit_index"])
        H, W = rgb.shape[:2]
        roi = [v * k for v in u["roi_px"]]
        corners = sp.roi_corners(A, roi)
        if not sp.inside(corners, W, H, margin=2):
            self.log.warn(f"유닛 {idx}: 보정한 ROI 가 사진 밖으로 나감 → label -1")
            return {"unit_index": idx, "label": -1, "confidence": 0.0, "corners": corners}
        center = sp.affine_apply(A, [[c * k for c in u["center_px"]]])[0]
        M = sp.unit_matrix(center, roi[2:], theta, mmpp, self.model_mm_per_px, self.model_center, usb_up,
                           self.model_vertical)
        ref_h, ref_w = self.ref_size
        warped = sp.warp_to_model(rgb, M, (ref_w, ref_h))
        s = mmpp / self.model_mm_per_px
        short, long_ = sorted(sp.unit_crop_wh(roi[2:], mmpp))
        crop = (short * s, long_ * s) if self.model_vertical else (long_ * s, short * s)
        sample = sp.keep_unit(warped, self.model_center, crop, self.ref_rgb)   # 옆 유닛·프레임은 기준 배경으로 덮음
        self.log.info(f"── 유닛 {idx} (row {u.get('row')}, col {u.get('col')}) 가운데 ({center[0]:.0f}, {center[1]:.0f}) "
                      f"→ 단품 사진 배율 {s:.3f} 배")
        aligned, align = self.align(sample)
        model_rgb = self.replace_background(aligned, align)
        raw_path = self.save_raw(model_rgb, day, stamp)
        score = self.run_patchcore(raw_path)
        if score < self.threshold:
            label, confidence, detections = PcbResult.NORMAL, patchcore_confidence(score, self.threshold), []
        else:
            label, confidence, detections = self.run_yolo(raw_path, score)
        self.delete_raw(raw_path)
        # YOLO 상자 (ROI 로 자른 모델 사진 좌표) → 위치 맞추기 전 단품 사진 → 패널 사진 [x, y, w, h]
        ox, oy = (config.ROI[0], config.ROI[1]) if config.ROI else (0, 0)
        dx, dy = align[0], align[1]
        m_inv = cv2.invertAffineTransform(M)
        defects = [{"cls": name, "score": round(conf, 3),
                    "box_px": sp.box_to_panel(m_inv, (x1 + ox + dx, y1 + oy + dy, x2 + ox + dx, y2 + oy + dy))}
                   for name, conf, (x1, y1, x2, y2) in detections]
        self.log.info(f"   유닛 {idx} → label {label} ({NAME_KO.get(label, '?')}) confidence {confidence:.2f}")
        return {"unit_index": idx, "label": label, "confidence": confidence, "defects": defects, "score": score,
                "align": align, "detections": detections, "corners": corners}

    def publish_unit_results(self, d):
        """S6 발행. 약속 검사(smt.check)를 통과한 것만 보낸다 (못 보내면 시스템 모니터가 10 초 뒤 정답으로 처리)"""
        body = smt.loads(smt.dumps(d))                                 # v, t 를 채운 그대로 검사
        problems = smt.check(smt.UNIT_RESULTS, body)
        if problems:
            self.log.error(f"S6 패널 #{d['panel_id']} 이 약속과 달라 보내지 않음: {problems}")
            return
        self.s6_pub.publish(String(data=smt.dumps(d)))
        labels = [u["label"] for u in d["units"]]
        self.log.info(f"④ 발행 {smt.UNIT_RESULTS}: 패널 #{d['panel_id']} label {labels} "
                      f"confidence {[u['confidence'] for u in d['units']]} ({d['elapsed_ms']:.0f} ms)")

    @staticmethod
    def draw_panel(rgb, pid, d, drawn):
        """패널 검출 그림 (BGR): 유닛 칸, 번호, label 글자, 불량 상자"""
        img = np.ascontiguousarray(rgb[:, :, ::-1]).copy()
        units = {u["unit_index"]: u for u in d["units"]}
        thick = max(1, img.shape[1] // 640)
        for res in drawn:
            u = units.get(res["unit_index"], {})
            label = u.get("label", -1)
            color = (0, 200, 0) if label == 0 else (160, 160, 160) if label < 0 else (0, 0, 255)
            pts = np.int32(np.round(res["corners"]))
            cv2.polylines(img, [pts], True, color, 2 * thick)
            x, y = pts[:, 0].min(), pts[:, 1].min()
            name = NAME_EN.get(label, "unknown")
            cv2.putText(img, f"{res['unit_index']} {label} {name}", (int(x) + 2, int(y) + 14 * thick),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4 * thick, color, thick)
            cv2.putText(img, f"{u.get('confidence', 0):.2f}", (int(x) + 2, int(y) + 30 * thick),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4 * thick, color, thick)
            for df in res.get("defects", []):
                bx, by, bw, bh = df["box_px"]
                c = BOX_COLOR.get(df["cls"], (255, 255, 255))
                cv2.rectangle(img, (int(bx), int(by)), (int(bx + bw), int(by + bh)), c, thick)
        off = d.get("fiducial_offset")
        head = f"PANEL #{pid}  labels {[u['label'] for u in d['units']]}"
        if off:
            head += f"  fid dx {off['dx_mm']:+.2f} dy {off['dy_mm']:+.2f} mm yaw {off['dyaw_deg']:+.2f}"
        cv2.putText(img, head, (8, 18 * thick), cv2.FONT_HERSHEY_SIMPLEX, 0.45 * thick, (0, 255, 255), thick)
        return img


def drawn_by_index(drawn):
    return {r["unit_index"]: r for r in drawn}


def depth_msg_to_array(depth_msg, image_hw, log):
    """⑥ depth (sensor_msgs/Image 32FC1, m) → (H, W) float32. 없거나 모양이 다르면 None (그때 융합 모델은 세그만으로 판정)"""
    if depth_msg is None or depth_msg.width == 0:
        return None
    if depth_msg.encoding != "32FC1":
        log.warn(f"깊이 인코딩 {depth_msg.encoding} 은 약속(32FC1)과 달라 쓰지 않음")
        return None
    dt = np.dtype(">f4" if depth_msg.is_bigendian else "<f4")
    rows = np.frombuffer(bytes(depth_msg.data), dtype=np.uint8).reshape(depth_msg.height, depth_msg.step)
    d = rows[:, :depth_msg.width * 4].copy().view(dt).reshape(depth_msg.height, depth_msg.width).astype(np.float32)
    if d.shape != tuple(image_hw):
        log.warn(f"깊이 {d.shape} 가 사진 {tuple(image_hw)} 와 크기가 달라 쓰지 않음")
        return None
    return np.nan_to_num(d, nan=0.0, posinf=0.0, neginf=0.0)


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
