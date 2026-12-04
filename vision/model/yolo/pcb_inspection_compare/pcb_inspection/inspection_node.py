#!/usr/bin/env python3

# ============================================================
# TODO: 실제 환경 확정 후 확인할 항목
# 1. pcb_interfaces Python 3.12 빌드 및 메시지 필드
#    (2026-11-30 Isaac 제안: PcbImage = pcb_id, line_id, board_type,
#     image, depth / PcbResult: pcb_id, label, confidence)
#    → 인터페이스 확정본(관리: yuchan) 반영 후 Python 3.12로 다시 빌드
# 2. CameraInfo 미발행 → K는 config.camera_matrix() (카메라 값 확인 필요)
# 3. 실제 발행 측과 QoS 일치 여부
# 4. RGB / Depth 타임스탬프 일치 여부
# 5. 최종 YOLO 및 PatchCore 가중치
# 6. 검사 시간 8초 제한 충족 여부
# 7. 재검사 결과 처리 방식에 대한 팀 합의
# 8. 실제 장비 연결 전 별도 통합 검증
# ============================================================

import os
import csv
import json
from collections import OrderedDict
from datetime import datetime
from time import perf_counter

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
)

from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from pcb_interfaces.msg import PcbImage, PcbResult

import config
from run_inspection import Inspector
from run_opencv import OpenCVInspector


CFG = config.get_pcb_config("pico_w")

CACHE_LIMIT = 16
CACHE_TTL_SEC = 10.0
SEEN_LIMIT = 512

# 같은 pcb_id 재수신(릴레이 중복, TRANSIENT_LOCAL 재전달) 무시 시간
# Isaac을 다시 실행하면 pcb_id가 1부터 다시 시작하므로 영구 차단하지 않음
PCB_ID_DEDUP_SEC = 60.0

CSV_FIELDS = [
    "datetime",
    "pcb_id",
    "line_id",
    "board_type",
    "mode",
    "status",
    "team_label",
    "final_code",
    "ipc_grade",
    "repairability",
    "depth_missing",
    "total_ms",
    "node_elapsed_ms",
    "result_published",
    "error",
]


def make_qos(setting):
    return QoSProfile(
        depth=setting["depth"],
        reliability={
            "reliable": ReliabilityPolicy.RELIABLE,
            "best_effort": ReliabilityPolicy.BEST_EFFORT,
        }[setting["reliability"]],
        durability={
            "volatile": DurabilityPolicy.VOLATILE,
            "transient_local": DurabilityPolicy.TRANSIENT_LOCAL,
        }[setting["durability"]],
    )


# ============================================================
# 1. ROS 이미지 변환
# ============================================================

def image_to_bgr(msg):
    channels = {
        "rgb8": 3,
        "bgr8": 3,
        "rgba8": 4,
        "bgra8": 4,
        "mono8": 1,
    }.get(msg.encoding)

    if channels is None:
        raise ValueError(f"지원하지 않는 인코딩: {msg.encoding}")

    rows = np.frombuffer(
        bytes(msg.data), dtype=np.uint8
    ).reshape(msg.height, msg.step)

    image = rows[:, :msg.width * channels].reshape(
        msg.height, msg.width, channels
    )

    conversions = {
        "rgb8": cv2.COLOR_RGB2BGR,
        "rgba8": cv2.COLOR_RGBA2BGR,
        "bgra8": cv2.COLOR_BGRA2BGR,
        "mono8": cv2.COLOR_GRAY2BGR,
    }

    if msg.encoding in conversions:
        image = cv2.cvtColor(
            image, conversions[msg.encoding]
        )

    return np.ascontiguousarray(image)


def image_to_depth(msg):
    if msg.encoding != "32FC1":
        raise ValueError("Depth는 32FC1 형식이어야 합니다.")

    dtype = np.dtype(
        ">f4" if msg.is_bigendian else "<f4"
    )

    depth = np.ndarray(
        shape=(msg.height, msg.width),
        dtype=dtype,
        buffer=bytes(msg.data),
        strides=(msg.step, 4),
    )

    return depth.astype(np.float32, copy=True)


def bgr_to_message(image, header):
    image = np.ascontiguousarray(image, dtype=np.uint8)

    msg = Image()
    msg.header = header
    msg.height = image.shape[0]
    msg.width = image.shape[1]
    msg.encoding = "bgr8"
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    msg.data = image.tobytes()

    return msg


# ============================================================
# 2. 타임스탬프 및 카메라 정보
# ============================================================

def stamp_key(header):
    if not header.frame_id:
        raise ValueError("frame_id가 없습니다.")

    return (
        header.stamp.sec,
        header.stamp.nanosec,
        header.frame_id,
    )


def camera_matrix(msg, image):
    if (msg.height, msg.width) != image.shape[:2]:
        raise ValueError("CameraInfo 해상도 불일치")

    K = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)

    if (
        not np.isfinite(K).all()
        or K[0, 0] <= 0
        or K[1, 1] <= 0
        or not np.allclose(K[2], [0, 0, 1])
    ):
        raise ValueError("카메라 내부 파라미터 오류")

    if any(abs(v) > 1e-8 for v in msg.d):
        raise ValueError("카메라 왜곡 보정이 필요합니다.")

    return K


# ============================================================
# 3. ROS2 검사 노드
# ============================================================

class InspectionNode(Node):

    def __init__(self):
        super().__init__(config.ROS_NODE_NAME)

        self.log = self.get_logger()

        self.declare_parameter(
            "mode", config.INSPECTION_MODE
        )
        self.declare_parameter("weights", "")
        self.declare_parameter(
            "device", str(config.YOLO_DEVICE)
        )
        self.declare_parameter(
            "publish_sim_result", False
        )

        self.mode = self.get_parameter("mode").value
        self.weights = self.get_parameter("weights").value
        self.device = self.get_parameter("device").value

        self.publish_sim_result = self.get_parameter(
            "publish_sim_result"
        ).value

        self.full = self.mode == "rgbd_full"

        self.check_interfaces()

        # 새 PcbImage는 같은 순간의 Depth를 함께 싣는다
        self.depth_in_snapshot = (
            config.ROS_DEPTH_IN_SNAPSHOT
            and "depth" in PcbImage.get_fields_and_field_types()
        )

        # 모델은 프로그램 시작 시 한 번만 불러온다.
        if self.mode == "opencv_only":
            self.inspector = OpenCVInspector()
        else:
            self.inspector = Inspector(
                mode=self.mode,
                yolo_weights=self.weights or None,
                device=self.device,
            )

        # 타임스탬프별 메시지 저장
        self.rgb_cache = OrderedDict()
        self.depth_cache = OrderedDict()
        self.info_cache = OrderedDict()

        # 이미 처리한 메시지 중복 검사 방지
        self.seen = OrderedDict()

        # 이미 판정한 pcb_id 중복 결과 발행 방지
        self.inspected_ids = OrderedDict()

        # 스냅샷 QoS: 팀 약속 (RELIABLE + TRANSIENT_LOCAL, depth 1)
        input_qos = make_qos(config.ROS_IMAGE_QOS)

        # 결과 QoS: run_scene.py의 /vision/result 구독과 동일
        output_qos = make_qos(config.ROS_RESULT_QOS)

        # Depth / CameraInfo 발행 QoS 미확정
        # TRANSIENT_LOCAL 구독은 VOLATILE 발행과 연결되지 않으므로
        # 어떤 발행 설정과도 연결되는 BEST_EFFORT + VOLATILE 사용
        sensor_qos = make_qos(config.ROS_SENSOR_QOS)

        self.result_pub = None

        if self.publish_sim_result:
            self.result_pub = self.create_publisher(
                PcbResult,
                config.ROS_RESULT_TOPIC,
                output_qos,
            )

        self.detail_pub = self.create_publisher(
            String,
            config.ROS_DETAILS_TOPIC,
            output_qos,
        )

        self.annotated_pub = self.create_publisher(
            Image,
            config.ROS_ANNOTATED_TOPIC,
            output_qos,
        )

        self.rgb_sub = self.create_subscription(
            PcbImage,
            config.ROS_IMAGE_TOPIC,
            self.on_rgb,
            input_qos,
        )

        # 이전 PcbImage 정의(depth 없음)일 때만 별도 토픽 구독
        if self.full and not self.depth_in_snapshot:
            self.depth_sub = self.create_subscription(
                Image,
                config.ROS_DEPTH_TOPIC,
                self.on_depth,
                sensor_qos,
            )

            self.info_sub = self.create_subscription(
                CameraInfo,
                config.ROS_CAMERA_INFO_TOPIC,
                self.on_camera_info,
                sensor_qos,
            )

        self.timer = self.create_timer(
            0.05, self.process_pending
        )

        self.prepare_storage()

        self.log.info(f"검사 모드: {self.mode}")
        self.log.info(f"구독: {config.ROS_IMAGE_TOPIC}")
        self.log.info(
            f"시뮬레이션 결과 발행: {self.publish_sim_result}"
        )
        self.log.info("PCB 이미지 수신 대기 중...")


    # ========================================================
    # 4. 인터페이스 검증
    # ========================================================

    def check_interfaces(self):
        fields = PcbImage.get_fields_and_field_types()

        # 팀 PcbImage: pcb_id, image
        # line_id / board_type은 없으면 config 기본값 사용
        required = {"pcb_id", "image"}

        if not required.issubset(fields):
            raise RuntimeError(
                "PcbImage 인터페이스 버전을 확인하세요."
            )

        # 팀 결과 코드와 config 값이 같은지 확인 (코드 혼용 방지)
        team_constants = {
            "normal": getattr(PcbResult, "NORMAL", None),
            "broken": getattr(PcbResult, "DAMAGED", None),
            "missing": getattr(PcbResult, "MISSING", None),
            "misaligned": getattr(PcbResult, "MISASSEMBLED", None),
        }

        if team_constants != config.TEAM_RESULT_CODES:
            raise RuntimeError(
                f"PcbResult 상수 불일치: {team_constants}"
            )

        if self.publish_sim_result:
            result_fields = (
                PcbResult.get_fields_and_field_types()
            )

            required_result = {"pcb_id", "label"}

            supported_result = {
                "pcb_id", "line_id", "board_type",
                "label", "confidence",
            }

            if not required_result.issubset(result_fields):
                raise RuntimeError("PcbResult 필드 불일치")

            if set(result_fields) - supported_result:
                raise RuntimeError(
                    "확인되지 않은 PcbResult 필드가 있습니다."
                )


    # ========================================================
    # 5. 검사 결과 저장 폴더
    # ========================================================

    def prepare_storage(self):
        session = datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )

        self.output = (
            CFG["result_dir"] / "ros2" / session
        )

        self.output.mkdir(parents=True, exist_ok=False)

        self.csv_path = (
            self.output / "inspection_log.csv"
        )

        with open(
            self.csv_path, "w",
            newline="", encoding="utf-8-sig"
        ) as f:
            csv.DictWriter(
                f, fieldnames=CSV_FIELDS
            ).writeheader()


    # ========================================================
    # 6. RGB / Depth / CameraInfo 수신
    # ========================================================

    def cache_message(self, cache, key, msg):
        cache[key] = (perf_counter(), msg)

        while len(cache) > CACHE_LIMIT:
            cache.popitem(last=False)

    def on_rgb(self, msg):
        try:
            key = stamp_key(msg.image.header)

            if key in self.seen or key in self.rgb_cache:
                self.log.warning("중복 PCB 이미지 수신")
                return

            # pcb_id 0 = Isaac이 번호를 붙이지 않은 보드
            pcb_id = int(msg.pcb_id)

            last = self.inspected_ids.get(pcb_id)

            if (
                pcb_id > 0 and last is not None
                and perf_counter() - last < PCB_ID_DEDUP_SEC
            ):
                self.log.warning(
                    f"이미 검사한 pcb_id {pcb_id} 재수신: 무시"
                )
                return

            if len(self.rgb_cache) >= CACHE_LIMIT:
                self.log.error("RGB 검사 대기열 초과")
                return

            self.rgb_cache[key] = (
                perf_counter(), msg
            )

        except Exception as error:
            self.log.error(f"RGB 수신 실패: {error}")

    def on_depth(self, msg):
        try:
            key = stamp_key(msg.header)

            if key not in self.seen:
                self.cache_message(
                    self.depth_cache, key, msg
                )

        except Exception as error:
            self.log.error(f"Depth 수신 실패: {error}")

    def on_camera_info(self, msg):
        try:
            key = stamp_key(msg.header)

            if key not in self.seen:
                self.cache_message(
                    self.info_cache, key, msg
                )

        except Exception as error:
            self.log.error(f"CameraInfo 수신 실패: {error}")


    # ========================================================
    # 7. RGB / Depth 동기화
    # ========================================================

    def process_pending(self):
        now = perf_counter()

        for key in list(self.rgb_cache):
            received, msg = self.rgb_cache[key]

            ready = self.depth_in_snapshot or (
                key in self.depth_cache
                and key in self.info_cache
            )

            timeout = (
                now - received
                >= config.DEPTH_SYNC_TIMEOUT_SEC
            )

            if self.full and not ready and not timeout:
                continue

            self.rgb_cache.pop(key)

            depth_entry = self.depth_cache.pop(key, None)
            info_entry = self.info_cache.pop(key, None)

            self.seen[key] = True

            while len(self.seen) > SEEN_LIMIT:
                self.seen.popitem(last=False)

            if int(msg.pcb_id) > 0:
                self.inspected_ids[int(msg.pcb_id)] = perf_counter()

                while len(self.inspected_ids) > SEEN_LIMIT:
                    self.inspected_ids.popitem(last=False)

            depth_msg = (
                depth_entry[1] if depth_entry else None
            )

            info_msg = (
                info_entry[1] if info_entry else None
            )

            self.inspect_pcb(
                msg, depth_msg, info_msg, received
            )

            # 한 번에 PCB 한 장 처리
            break

        # 오래된 미사용 Depth / CameraInfo 제거
        now = perf_counter()

        for cache in (self.depth_cache, self.info_cache):
            expired = [
                key for key, (received, _) in cache.items()
                if now - received > CACHE_TTL_SEC
            ]

            for key in expired:
                cache.pop(key, None)


    # ========================================================
    # 8. PCB 검사
    # ========================================================

    def inspect_pcb(self, msg, depth_msg,
                    info_msg, received):

        image = None
        depth = None
        K = None
        annotated = None
        input_warnings = []

        # 실제 팀 메시지에는 line_id / board_type이 없다.
        # 필드가 있으면 검증하고, 없으면 단일 보드 / 단일 컨베이어 기본값
        # 값이 비어 있으면(line_id 0, board_type "") 기본값을 쓰고 기록한다.
        line_id = getattr(msg, "line_id", None)
        board_type = getattr(msg, "board_type", None)
        source = "message"

        if not line_id:
            line_id = config.DEFAULT_LINE_ID
            source = "default"

        if not board_type:
            board_type = config.DEFAULT_BOARD_TYPE
            source = "default"

        try:
            if str(board_type).strip().lower() not in (
                config.BOARD_TYPE_ALIASES | {CFG["board_type"]}
            ):
                raise ValueError(f"지원하지 않는 PCB 종류: {board_type}")

            if int(line_id) != CFG["conveyor_id"]:
                raise ValueError("지원하지 않는 컨베이어 번호")

            image = image_to_bgr(msg.image)

            if image.shape[:2] != (
                config.CAMERA_RESOLUTION[1],
                config.CAMERA_RESOLUTION[0],
            ):
                raise ValueError("카메라 해상도 불일치")

            if self.full and self.depth_in_snapshot:
                # depth.width == 0 → Isaac이 깊이를 보내지 않음 (--no-depth)
                if msg.depth.width > 0:
                    depth = image_to_depth(msg.depth)
                    K = np.asarray(config.camera_matrix())

                    if depth.shape != image.shape[:2]:
                        raise ValueError("RGB / Depth 크기 불일치")
                else:
                    input_warnings.append("depth_missing_in_snapshot")

            elif self.full:
                try:
                    if depth_msg is not None and info_msg is not None:
                        depth = image_to_depth(depth_msg)
                        K = camera_matrix(info_msg, image)

                        if depth.shape != image.shape[:2]:
                            raise ValueError("RGB / Depth 크기 불일치")

                except Exception as error:
                    depth = None
                    K = None
                    input_warnings.append(str(error))

                if depth is None or K is None:
                    input_warnings.append("depth_or_camera_info_missing")

            result, annotated = self.inspector.inspect(
                image, depth=depth, K=K
            )

        except Exception as error:
            result = {
                "status": "error",
                "predicted_defect": None,
                "team_label_candidate": None,
                "requires_review": True,
                "error": str(error),
                "timings": {},
            }

        result.update({
            "pcb_id": int(msg.pcb_id),
            "line_id": int(line_id),
            "board_type": board_type,
            "line_board_source": source,
            "camera_matrix_source": (
                "config" if self.depth_in_snapshot and K is not None
                else "camera_info" if K is not None else None
            ),
            "mode": self.mode,
            "depth_missing": self.full and depth is None,
            "input_warnings": input_warnings,
        })

        if annotated is None and image is not None:
            annotated = image.copy()

        self.publish_and_save(
            msg, result, image, depth,
            annotated, received
        )


    # ========================================================
    # 9. 기존 팀 결과 코드 처리
    # ========================================================

    def get_team_label(self, result):
        # 오류 또는 재검사를 정상으로 발행하지 않는다.
        if result.get("status") != "completed":
            return None

        # 불량 종류 판정의 재검사 여부만 확인
        # (rgbd_full의 requires_review는 수리 가능성 미확정도 포함)
        review = result.get(
            "classification_requires_review",
            result.get("requires_review"),
        )

        if review is not False:
            return None

        if result.get("deadline_exceeded"):
            return None

        label = result.get("team_label_candidate")

        if label not in config.TEAM_RESULT_CODES.values():
            return None

        return int(label)

    def publish_result(self, msg, label):
        if self.result_pub is None or label is None:
            return False

        output = PcbResult()

        output.pcb_id = int(msg.pcb_id)
        output.label = int(label)

        if hasattr(output, "confidence"):
            # 보정된 최종 confidence가 아직 없으므로
            # 임의의 높은 신뢰도를 사용하지 않는다.
            output.confidence = 0.0

        self.result_pub.publish(output)

        return True


    # ========================================================
    # 10. 결과 발행 및 시각화
    # ========================================================

    def publish_and_save(self, msg, result,
                         image, depth, annotated, received):

        elapsed = (perf_counter() - received) * 1000

        deadline_exceeded = (
            elapsed > config.INSPECTION_DEADLINE_SEC * 1000
        )

        result["node_elapsed_ms"] = elapsed

        result["deadline_exceeded"] = (
            deadline_exceeded
            or result.get("deadline_exceeded", False)
        )

        if result["deadline_exceeded"]:
            result["status"] = "recheck"
            result["requires_review"] = True
            result["classification_requires_review"] = True
            result["predicted_defect"] = None
            result["team_label_candidate"] = None
            result["final_code"] = (
                config.FINAL_RESULT_CODES["recheck"]
            )

        label = self.get_team_label(result)

        result["team_label"] = label
        result["result_published"] = False

        try:
            result["result_published"] = (
                self.publish_result(msg, label)
            )

        except Exception as error:
            result["publish_error"] = str(error)
            self.log.error(f"결과 발행 실패: {error}")

        # 상세 결과 토픽
        try:
            detail = String()

            detail.data = json.dumps(
                result,
                ensure_ascii=False,
                allow_nan=False,
            )

            self.detail_pub.publish(detail)

        except Exception as error:
            self.log.error(f"상세 결과 발행 실패: {error}")

        # 라벨링 이미지 토픽
        if annotated is not None:
            try:
                self.annotated_pub.publish(
                    bgr_to_message(
                        annotated, msg.image.header
                    )
                )

            except Exception as error:
                self.log.error(f"이미지 발행 실패: {error}")

        try:
            self.save_result(
                result, image, depth, annotated
            )

        except Exception as error:
            self.log.error(f"결과 저장 실패: {error}")

        self.log.info(
            f"PCB={msg.pcb_id} | "
            f"status={result['status']} | "
            f"label={label} | "
            f"published={result['result_published']} | "
            f"time={elapsed:.2f} ms"
        )


    # ========================================================
    # 11. 원본 / Depth / 결과 저장
    # ========================================================

    def save_result(self, result, image,
                    depth, annotated):

        timestamp = datetime.now().strftime(
            "%H%M%S_%f"
        )

        folder = self.output / (
            f"pcb_{result['pcb_id']}_{timestamp}"
        )

        folder.mkdir(exist_ok=False)

        if image is not None:
            if not cv2.imwrite(
                str(folder / "rgb.png"), image
            ):
                raise RuntimeError("원본 이미지 저장 실패")

        if depth is not None:
            np.save(folder / "depth.npy", depth)

        if annotated is not None:
            if not cv2.imwrite(
                str(folder / "annotated.png"), annotated
            ):
                raise RuntimeError("라벨링 이미지 저장 실패")

        with open(
            folder / "result.json", "w",
            encoding="utf-8"
        ) as f:
            json.dump(
                result, f, indent=2,
                ensure_ascii=False,
                allow_nan=False,
            )

        row = {
            "datetime": datetime.now().isoformat(),
            "total_ms": result.get(
                "timings", {}
            ).get("total_ms"),
            **result,
        }

        with open(
            self.csv_path, "a",
            newline="", encoding="utf-8-sig"
        ) as f:
            writer = csv.DictWriter(
                f,
                fieldnames=CSV_FIELDS,
                extrasaction="ignore",
            )

            writer.writerow(row)


# ============================================================
# 12. ROS2 실행
# ============================================================

def main():
    # 현재 버전은 Isaac Sim 단독 시험 전용
    domain = os.environ.get("ROS_DOMAIN_ID")
    discovery = os.environ.get(
        "ROS_AUTOMATIC_DISCOVERY_RANGE"
    )

    if (
        domain != str(config.TEST_ROS_DOMAIN_ID)
        or discovery != "LOCALHOST"
    ):
        raise RuntimeError(
            "현재 노드는 LOCALHOST 시뮬레이션 시험 전용입니다."
        )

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