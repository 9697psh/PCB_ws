# ============================================================
# TODO: 실제 환경 확정 후 확인할 항목
# 1. 최종 선정된 YOLO 및 PatchCore 가중치
# 2. Camera Intrinsic Matrix(K)
# 3. RGB와 Depth의 동기화 및 해상도
# 4. 부품별 PatchCore 모델 확보
# 5. IPC 참고 판정 기준 검증
# 6. 검사 시간 2초 목표 / 8초 제한 검증
# 7. 재검사 / 복합 불량의 팀 결과 코드 처리 규약 (팀 합의 필요)
# 8. Replicator camera_params로 계산한 K와 CameraInfo K 비교
# ============================================================

import argparse
import json
from pathlib import Path
from datetime import datetime
from time import perf_counter

import cv2
import numpy as np
import torch
from ultralytics import YOLO

import config
from patchcore import PatchCore
from align import align_board
from slots import load_reference_slots, match_slots, crop_slot
from depth_geom import analyze_depth, reference_height_map
from defect_analysis import analyze_defects
from ipc_acceptability import load_thresholds, evaluate_acceptability
from repairability import evaluate_repairability


MODES = (
    "yolo_detect_only",
    "patchcore_yolo_detect",
    "yolo_segment_only",
    "patchcore_yolo_segment",
    "rgbd_full",
)

IMAGE_EXTENSIONS = {".png", ".jpg", ".jpeg", ".bmp"}


# ============================================================
# 1. 검사 클래스 초기화
# ============================================================

class Inspector:

    def __init__(
        self,
        mode="rgbd_full",
        yolo_weights=None,
        device=None,
        imgsz=None,
    ):
        if mode not in MODES:
            raise ValueError(f"지원하지 않는 검사 모드: {mode}")

        self.mode = mode
        self.full = mode == "rgbd_full"
        self.use_gate = mode.startswith("patchcore_")
        self.task = (
            "segment"
            if "segment" in mode or self.full
            else "detect"
        )

        self.cfg = config.get_pcb_config("pico_w", self.task)

        self.device = str(
            device if device is not None else config.YOLO_DEVICE
        )

        self.torch_device = (
            f"cuda:{self.device}"
            if self.device.isdigit()
            else self.device
        )

        if self.torch_device == "cuda":
            self.torch_device = "cuda:0"

        self.imgsz = imgsz or (
            config.COMPONENT_SEG_IMG_SIZE
            if self.full else config.YOLO_IMG_SIZE
        )

        self.yolo = None
        self.patchcore = None
        self.slot_models = {}
        self.reference_slots = {}
        self.reference_image = None
        self.reference_height = None
        self.thresholds = None

        default_weights = (
            self.cfg["component_seg_weights"]
            if self.full else self.cfg["yolo_weights"]
        )

        self.yolo_weights = Path(
            yolo_weights or default_weights
        )

        self.load_models()


    # ========================================================
    # 2. 모델 불러오기
    # ========================================================

    def load_models(self):
        if not self.yolo_weights.is_file():
            raise FileNotFoundError(
                f"YOLO 가중치 없음: {self.yolo_weights}"
            )

        self.yolo = YOLO(str(self.yolo_weights))

        if self.yolo.task != self.task:
            raise ValueError("YOLO 모델 Task 불일치")

        expected = (
            config.YOLO_COMPONENT_CLASSES
            if self.full else config.YOLO_CLASSES
        )

        names = self.yolo.names

        if isinstance(names, list):
            names = dict(enumerate(names))

        names = {int(k): v for k, v in names.items()}

        if names != expected:
            raise ValueError("YOLO 모델 클래스 불일치")

        print(f"[로드] YOLO: {self.yolo_weights}")

        if self.use_gate:
            self.patchcore = self.load_patchcore("global")

        if self.full:
            self.reference_image = cv2.imread(
                str(self.cfg["reference_image"])
            )

            if self.reference_image is None:
                raise FileNotFoundError("정상 기준 이미지 없음")

            self.reference_slots = load_reference_slots()
            self.thresholds = load_thresholds()
            self.reference_height = self.load_reference_height()

            if config.ENABLE_GLOBAL_PATCHCORE:
                self.patchcore = self.load_patchcore("aligned")

            if config.ENABLE_SLOT_PATCHCORE:
                classes = {
                    slot["class"]
                    for slot in self.reference_slots.values()
                }

                missing = []

                for name in sorted(classes):
                    path = (
                        self.cfg["patchcore_slot_weights_dir"]
                        / f"{name}.pt"
                    )

                    if not path.is_file():
                        missing.append(name)
                        continue

                    self.slot_models[name] = (
                        self.load_patchcore("slot", name)
                    )

                # 모델이 없는 부품은 이상 탐지 미수행 → 해당 PCB 재검사
                if missing:
                    print(
                        f"[주의] 부품별 PatchCore 모델 없음: {missing}\n"
                        "       해당 부품이 있는 모든 PCB는 재검사로 "
                        "분류됩니다 (patchcore_unavailable)."
                    )

        print(f"[준비 완료] {self.mode}")

    def load_reference_height(self):
        # 정상 기준 PCB의 높이 지도 (부품 기울기 비교용)
        folder = self.cfg["reference_dir"]
        depth_path = folder / "normal_depth.npy"
        meta_path = folder / "alignment_reference.json"

        if not depth_path.is_file() or not meta_path.is_file():
            print("[주의] 정상 높이 지도 없음 → 기울기는 부품 윗면 평면으로만 측정")
            return None

        with open(meta_path, encoding="utf-8") as f:
            meta = json.load(f)

        height = reference_height_map(
            self.reference_image,
            np.load(depth_path, allow_pickle=False),
            np.asarray(config.camera_matrix()),
            meta["inverse_matrix"],
            self.reference_slots,
        )

        print("[로드] 정상 높이 지도")
        return height

    def load_patchcore(self, scope, slot_class=None):
        model = PatchCore(
            pcb_type="pico_w",
            scope=scope,
            slot_class=slot_class,
            device=self.torch_device,
        )

        model.load()

        if model.threshold is None:
            raise ValueError("PatchCore 임계값이 없습니다.")

        if not np.isfinite(model.threshold):
            raise ValueError("PatchCore 임계값 오류")

        print(f"[로드] PatchCore: {scope} {slot_class or ''}")

        return model


    # ========================================================
    # 3. GPU 동기화 및 실행 시간 측정
    # ========================================================

    def sync(self):
        if (
            self.torch_device.startswith("cuda")
            and torch.cuda.is_available()
        ):
            torch.cuda.synchronize(
                torch.device(self.torch_device)
            )

    def measure(self, timings, name, function, *args, **kwargs):
        self.sync()
        start = perf_counter()

        result = function(*args, **kwargs)

        self.sync()
        timings[name] = (perf_counter() - start) * 1000

        return result


    # ========================================================
    # 4. PatchCore 검사
    # ========================================================

    def predict_patchcore(self, model, image):
        score, _ = model.predict(image)

        score = float(score)
        threshold = float(model.threshold)

        if not np.isfinite(score):
            raise ValueError("PatchCore 이상 점수 오류")

        return {
            "score": score,
            "threshold": threshold,
            "is_anomaly": bool(score >= threshold),
        }


    # ========================================================
    # 5. YOLO Detection / Segmentation
    # ========================================================

    def predict_yolo(self, image):
        # RGB-D 검사는 누락 / 미검출 구분을 위해 낮은 신뢰도까지 받고
        # slots.match_slots에서 YOLO_CONF 기준으로 다시 나눈다.
        options = {
            "source": image,
            "conf": (
                config.YOLO_LOW_CONF if self.full
                else config.YOLO_CONF
            ),
            "iou": config.YOLO_IOU,
            "imgsz": self.imgsz,
            "device": self.device,
            "verbose": False,
        }

        if self.task == "segment":
            options["retina_masks"] = True

        result = self.yolo.predict(**options)[0]

        detections = []
        boxes = result.boxes

        if boxes is None or len(boxes) == 0:
            return detections, result

        xyxy = boxes.xyxy.cpu().numpy()
        classes = boxes.cls.cpu().numpy().astype(int)
        confidence = boxes.conf.cpu().numpy()

        masks = None

        if self.task == "segment":
            if result.masks is None:
                raise RuntimeError("Segmentation 마스크 없음")

            masks = result.masks.data.cpu().numpy()

            if len(masks) != len(boxes):
                raise ValueError("마스크와 검출 부품 수 불일치")

            if masks.shape[1:] != image.shape[:2]:
                raise ValueError("마스크 해상도 불일치")

        for i, class_id in enumerate(classes):
            detection = {
                "class_id": int(class_id),
                "class": result.names[int(class_id)],
                "conf": float(confidence[i]),
                "bbox": xyxy[i].tolist(),
            }

            if masks is not None:
                detection["mask"] = (
                    masks[i] > 0.5
                ).astype(np.uint8)

            detections.append(detection)

        return detections, result


    # ========================================================
    # 6. 기존 비교 실험
    # ========================================================

    def inspect_comparison(self, image, timings):
        patchcore_result = None

        # PatchCore가 정상으로 판단하면 YOLO를 실행하지 않음
        if self.use_gate:
            patchcore_result = self.measure(
                timings,
                "patchcore_ms",
                self.predict_patchcore,
                self.patchcore,
                image,
            )

            if not patchcore_result["is_anomaly"]:
                timings["yolo_ms"] = 0.0

                return {
                    "status": "completed",
                    "classification_requires_review": False,
                    "predicted_defect": False,
                    "defect_categories": [],
                    "team_label_candidate": 0,
                    "patchcore": patchcore_result,
                    "yolo_executed": False,
                    "detections": [],
                }, image.copy()

        detections, yolo_result = self.measure(
            timings,
            "yolo_ms",
            self.predict_yolo,
            image,
        )

        categories = sorted({
            d["class"] for d in detections
        })

        # PatchCore 이상 + YOLO 미검출
        if self.use_gate and not detections:
            predicted = None
            team_label = None
            status = "recheck"

        elif not detections:
            predicted = False
            team_label = 0
            status = "completed"

        else:
            predicted = True
            status = "completed"

            # 복합 불량을 임의로 단일 코드로 변경하지 않음
            team_label = (
                config.TEAM_RESULT_CODES[categories[0]]
                if len(categories) == 1 else None
            )

        # JSON 저장 시 대용량 마스크 제외
        records = [
            {k: v for k, v in d.items() if k != "mask"}
            for d in detections
        ]

        annotated = yolo_result.plot()

        return {
            "status": status,
            "classification_requires_review": predicted is None,
            "predicted_defect": predicted,
            "defect_categories": categories,
            "team_label_candidate": team_label,
            "patchcore": patchcore_result,
            "yolo_executed": True,
            "detections": records,
        }, annotated


    # ========================================================
    # 7. 부품별 PatchCore 검사
    # ========================================================

    def predict_slots(self, image):
        results = {}

        if not config.ENABLE_SLOT_PATCHCORE:
            return results

        for slot_id, slot in self.reference_slots.items():
            model = self.slot_models.get(slot["class"])

            if model is None:
                results[slot_id] = {
                    "score": None,
                    "threshold": None,
                    "is_anomaly": None,
                }
                continue

            crop = crop_slot(image, slot)

            results[slot_id] = self.predict_patchcore(
                model, crop
            )

        return results


    # ========================================================
    # 8. 최종 RGB-D 통합 검사
    # ========================================================

    def inspect_full(self, image, depth, K,
                     verification, timings):

        # CameraInfo가 없으면 카메라 설정값으로 K 계산 (출처 기록)
        camera_source = "input"

        if depth is not None and K is None:
            K = np.asarray(config.camera_matrix())
            camera_source = "config"

        # ① PCB 정렬
        aligned = self.measure(
            timings,
            "alignment_ms",
            align_board,
            image,
            depth=depth,
            reference=self.reference_image,
        )

        rgb = aligned["rgb"]

        # ② 부품 Segmentation
        detections, yolo_result = self.measure(
            timings,
            "yolo_ms",
            self.predict_yolo,
            rgb,
        )

        # ③ 정상 부품과 실제 부품 매칭
        slot_results = self.measure(
            timings,
            "slot_matching_ms",
            match_slots,
            self.reference_slots,
            detections,
        )

        # ④ Depth 형상 검사
        depth_results = self.measure(
            timings,
            "depth_ms",
            analyze_depth,
            rgb,
            aligned["depth"],
            K,
            aligned["metadata"]["inverse_matrix"],
            slot_results,
            self.reference_slots,
            self.reference_height,
        )

        # ⑤ PCB 전체 PatchCore
        global_result = None

        if self.patchcore is not None:
            global_result = self.measure(
                timings,
                "patchcore_global_ms",
                self.predict_patchcore,
                self.patchcore,
                rgb,
            )

        # ⑥ 부품별 PatchCore
        slot_anomalies = self.measure(
            timings,
            "patchcore_slots_ms",
            self.predict_slots,
            rgb,
        )

        patchcore_results = {
            "global": global_result,
            "slots": slot_anomalies,
        }

        # ⑦ 전체 불량 정보 통합
        analysis = self.measure(
            timings,
            "defect_analysis_ms",
            analyze_defects,
            slot_results,
            depth_results,
            patchcore_results,
            aligned["metadata"],
        )

        # ⑧ IPC-A-610J 참고 불량 판정
        analysis = self.measure(
            timings,
            "acceptability_ms",
            evaluate_acceptability,
            analysis,
            self.thresholds,
        )

        # ⑨ IPC-7711/7721D 참고 수리 가능성 판정
        result = self.measure(
            timings,
            "repairability_ms",
            evaluate_repairability,
            analysis,
            verification=verification,
            thresholds=self.thresholds,
        )

        categories = sorted({
            item["category"]
            for item in result["graded_observations"]
            if item["evaluation"]["grade"] == "defect"
        })

        # 두 코드 체계를 분리한다.
        # - 불량 여부 / 종류 (팀 트레이 코드 후보): IPC 참고 등급 기준
        # - 수리 가능 여부 (내부 final_code): repairability 기준
        # 수리 가능성이 미확정이어도 불량 종류 판정은 유지한다.
        grade = result["ipc_grade"]

        if grade == "acceptable":
            predicted = False
            team_label = 0

        elif grade == "defect":
            predicted = True

            # 복합 불량은 임의로 단일 트레이 코드로 바꾸지 않음
            team_label = (
                config.TEAM_RESULT_CODES.get(categories[0])
                if len(categories) == 1 else None
            )

        else:
            predicted = None
            team_label = None

        # 검증 전 기준으로 계산한 임시 판정 (실험 분석용, 발행 금지)
        provisional = result["provisional_grade"]

        result.update({
            "status": (
                "completed" if predicted is not None
                else "recheck"
            ),
            "classification_requires_review": predicted is None,
            "provisional_predicted_defect": (
                False if provisional == "acceptable"
                else True if provisional == "defect"
                else None
            ),
            "predicted_defect": predicted,
            "defect_categories": categories,
            "team_label_candidate": team_label,
            "alignment": aligned["metadata"],
            "depth_status": depth_results["status"],
            "camera_matrix_source": camera_source if depth is not None else None,
            "yolo_executed": True,
        })

        return result, yolo_result.plot()


    # ========================================================
    # 9. 메인 검사 함수
    # ========================================================

    def inspect(self, image, depth=None, K=None,
                verification=None):

        timings = {}

        self.sync()
        start = perf_counter()

        try:
            if image is None:
                raise ValueError("입력 이미지 없음")

            if (
                image.ndim != 3
                or image.shape[2] != 3
                or image.dtype != np.uint8
            ):
                raise ValueError("BGR uint8 이미지 필요")

            if self.full:
                result, annotated = self.inspect_full(
                    image, depth, K,
                    verification, timings,
                )

            else:
                result, annotated = self.inspect_comparison(
                    image, timings
                )

        except Exception as error:
            # 검사 실패를 정상으로 처리하지 않음
            result = {
                "status": "error",
                "predicted_defect": None,
                "defect_categories": [],
                "team_label_candidate": None,
                "final_code": config.FINAL_RESULT_CODES["recheck"],
                "requires_review": True,
                "classification_requires_review": True,
                "error": f"{type(error).__name__}: {error}",
            }

            annotated = (
                image.copy()
                if isinstance(image, np.ndarray) else None
            )

        self.sync()

        total_ms = (perf_counter() - start) * 1000

        timings["total_ms"] = total_ms

        result.update({
            "mode": self.mode,
            "pcb_type": "pico_w",
            "timings": timings,
            "target_exceeded": (
                total_ms > config.INSPECTION_TARGET_SEC * 1000
            ),
            "deadline_exceeded": (
                total_ms > config.INSPECTION_DEADLINE_SEC * 1000
            ),
        })

        return result, annotated


# ============================================================
# 10. Camera Intrinsic Matrix 불러오기
# ============================================================

def camera_matrix_from_params(params):
    # Replicator camera_params 주석기 결과 → K
    # Isaac Sim은 정사각형 픽셀을 사용하므로 fy = fx
    width, height = [
        int(v) for v in params["renderProductResolution"]
    ]
    focal = float(params["cameraFocalLength"])
    aperture_h = float(np.asarray(params["cameraAperture"]).ravel()[0])
    offset = np.asarray(
        params.get("cameraApertureOffset", [0.0, 0.0]),
        dtype=np.float64,
    ).ravel()

    if np.any(np.abs(offset) > 1e-6):
        raise ValueError("Aperture Offset이 있는 카메라는 미지원")

    fx = focal / aperture_h * width

    # 투영 행렬이 있으면 교차 확인 (P[0][0] = 2f / aperture)
    projection = params.get("cameraProjection")

    if projection is not None:
        p00 = float(np.asarray(projection).ravel()[0])
        fx_projection = p00 * width / 2

        if abs(fx_projection - fx) > 0.01 * fx:
            raise ValueError("camera_params 초점 거리 불일치")

    return np.array([
        [fx, 0.0, width / 2],
        [0.0, fx, height / 2],
        [0.0, 0.0, 1.0],
    ])


def load_camera_matrix(path):
    with open(path, encoding="utf-8") as f:
        data = json.load(f)

    if isinstance(data, dict) and "cameraFocalLength" in data:
        return camera_matrix_from_params(data)

    if isinstance(data, dict):
        data = data.get("K", data.get("k"))

    if data is None:
        raise ValueError("카메라 K 행렬이 없습니다.")

    K = np.asarray(data, dtype=np.float64).reshape(3, 3)

    if (
        not np.isfinite(K).all()
        or K[0, 0] <= 0
        or K[1, 1] <= 0
        or not np.allclose(K[2], [0, 0, 1])
    ):
        raise ValueError("카메라 K 행렬 오류")

    return K


# ============================================================
# 11. 검사 대상 찾기
# ============================================================

def find_sources(source):
    source = Path(source)

    if source.is_file():
        return [source]

    if not source.is_dir():
        raise FileNotFoundError(source)

    # RGB-D 단일 샘플 폴더
    capture = source / "capture/rgb.png"

    if capture.is_file():
        return [capture]

    # RGB-D 전체 또는 일반 이미지 폴더
    images = []

    for item in sorted(source.iterdir()):
        if (
            item.is_file()
            and item.suffix.lower() in IMAGE_EXTENSIONS
            # Isaac --save-images 부가 파일(깊이 미리보기, 45도 사진) 제외
            and not item.stem.endswith(("_depth", "_side"))
        ):
            images.append(item)

        elif item.is_dir():
            path = item / "capture/rgb.png"

            if path.is_file():
                images.append(path)

    if not images:
        raise RuntimeError("검사할 이미지가 없습니다.")

    return images


# ============================================================
# 12. 개별 검사 결과 저장
# ============================================================

def save_result(output, name, result, annotated):
    with open(
        output / f"{name}.json", "w", encoding="utf-8"
    ) as f:
        json.dump(
            result, f, indent=2,
            ensure_ascii=False, allow_nan=False,
        )

    if annotated is not None:
        path = output / f"{name}_annotated.png"

        if not cv2.imwrite(str(path), annotated):
            raise RuntimeError(f"이미지 저장 실패: {path}")


# ============================================================
# 13. 실행
# ============================================================

def main():
    parser = argparse.ArgumentParser()

    parser.add_argument("--source", required=True)

    parser.add_argument(
        "--mode", choices=MODES,
        default=config.INSPECTION_MODE,
    )

    parser.add_argument("--weights", default=None)
    parser.add_argument("--device", default=None)
    parser.add_argument("--imgsz", type=int, default=None)
    parser.add_argument("--depth", default=None)
    parser.add_argument("--camera-k", default=None)

    args = parser.parse_args()

    images = find_sources(args.source)

    if args.depth and len(images) != 1:
        parser.error("--depth는 단일 이미지 검사에서만 사용")

    inspector = Inspector(
        mode=args.mode,
        yolo_weights=args.weights,
        device=args.device,
        imgsz=args.imgsz,
    )

    K = (
        load_camera_matrix(args.camera_k)
        if args.camera_k else None
    )

    timestamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    output = (
        inspector.cfg["result_dir"]
        / args.mode / timestamp
    )

    output.mkdir(parents=True, exist_ok=False)

    print(f"검사 이미지: {len(images)}장")

    for index, path in enumerate(images, start=1):
        image = cv2.imread(str(path))
        depth = None

        if inspector.full:
            # Replicator 샘플: capture/depth.npy
            # Isaac --save-images: <이름>_depth.npy (미리보기 png는 사용 안 함)
            depth_path = (
                Path(args.depth)
                if args.depth
                else path.with_name(f"{path.stem}_depth.npy")
                if path.with_name(f"{path.stem}_depth.npy").is_file()
                else path.parent / "depth.npy"
            )

            if depth_path.is_file():
                depth = np.load(
                    depth_path, allow_pickle=False
                )

        sample_K = K

        # --camera-k가 없으면 같은 폴더의 camera_params.json 사용
        if inspector.full and sample_K is None:
            params = path.parent / "camera_params.json"

            if params.is_file():
                sample_K = load_camera_matrix(params)

        result, annotated = inspector.inspect(
            image, depth=depth, K=sample_K
        )

        result["source"] = str(path)
        name = f"{index:05d}_{path.stem}"

        save_result(output, name, result, annotated)

        print(
            f"[{index}/{len(images)}] "
            f"{path.name} | "
            f"{result['status']} | "
            f"{result['timings']['total_ms']:.2f} ms"
        )

    print("=" * 60)
    print("검사 완료")
    print("결과 저장:", output)
    print("=" * 60)


if __name__ == "__main__":
    main()