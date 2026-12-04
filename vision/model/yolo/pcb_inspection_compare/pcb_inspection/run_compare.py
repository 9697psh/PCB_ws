# ============================================================
# TODO: 실제 실험 후 확인할 항목
# 1. 최종 YOLO Detection / Segmentation 가중치
# 2. PatchCore 임계값 및 OpenCV 판정 기준
# 3. 실제 Camera Intrinsic Matrix(K)
# 4. 동일 Test 데이터 사용 여부
# 5. 재검사율 및 불량 미검출률
# 6. 검사 시간 2초 목표 / 8초 제한 충족 여부
# 7. rgbd_full[provisional] 결과는 검증 전 기준(validated: false)으로
#    계산한 참고값이며 최종 성능으로 보고하지 않는다.
# ============================================================

import argparse
import csv
import gc
import json
from datetime import datetime
from pathlib import Path
from collections import Counter

import cv2
import numpy as np
import torch

import config
from run_inspection import Inspector, load_camera_matrix
from run_opencv import OpenCVInspector

CFG = config.get_pcb_config("pico_w")

MODES = config.INSPECTION_MODES
CLASSES = ("normal", "missing", "misaligned", "broken")


# ============================================================
# 1. 시험 데이터 불러오기
# ============================================================

def read_json(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def load_samples(split):
    manifest = read_json(CFG["split_manifest"])
    samples = []

    for entry in manifest[split]:
        sid = entry["sample_id"]
        folder = CFG["rgbd_dataset_dir"] / split / sid
        capture = folder / "capture"

        gt = read_json(folder / "ground_truth.json")
        label = gt["defect_type"]

        if label not in CLASSES:
            raise ValueError(f"알 수 없는 정답: {label}")

        if label != entry["defect_type"]:
            raise ValueError(f"Manifest 정답 불일치: {sid}")

        rgb_path = capture / "rgb.png"

        if not rgb_path.is_file():
            raise FileNotFoundError(rgb_path)

        samples.append({
            "sample_id": sid,
            "actual": label,
            "variant_id": gt["variant_id"],
            "rgb_path": rgb_path,
            "depth_path": capture / "depth.npy",
            "camera_params": capture / "camera_params.json",
        })

    if not samples:
        raise RuntimeError(f"{split} 데이터 없음")

    return samples


def read_input(sample, use_depth=False):
    image = cv2.imread(str(sample["rgb_path"]))

    if image is None:
        raise RuntimeError(
            f"이미지 로드 실패: {sample['sample_id']}"
        )

    depth = None

    if use_depth and sample["depth_path"].is_file():
        depth = np.load(
            sample["depth_path"],
            allow_pickle=False,
        )

    return image, depth


# ============================================================
# 2. 검사 방식 선택
# ============================================================

def create_inspector(mode, args):
    if mode == "opencv_only":
        return OpenCVInspector()

    if mode == "rgbd_full":
        weights = args.component_weights
        imgsz = args.component_imgsz

    elif "segment" in mode:
        weights = args.segment_weights
        imgsz = args.imgsz

    else:
        weights = args.detect_weights
        imgsz = args.imgsz

    return Inspector(
        mode=mode,
        yolo_weights=weights,
        device=args.device,
        imgsz=imgsz,
    )


def sample_camera_matrix(sample, K):
    # --camera-k가 없으면 촬영 당시 camera_params.json 사용
    if K is not None:
        return K

    if sample["camera_params"].is_file():
        return load_camera_matrix(sample["camera_params"])

    return None


# ============================================================
# 3. Warm-up
# ============================================================

def warmup(inspector, mode, count, K):
    if count == 0:
        return

    # Test 데이터 대신 정상 Train 데이터 사용
    samples = load_samples("train")

    normal = next(
        (s for s in samples if s["actual"] == "normal"),
        None,
    )

    if normal is None:
        raise RuntimeError("Warm-up용 정상 이미지 없음")

    image, depth = read_input(
        normal, use_depth=mode == "rgbd_full"
    )

    K = sample_camera_matrix(normal, K)

    for _ in range(count):
        result, _ = inspector.inspect(
            image, depth=depth, K=K
        )

        if result["status"] == "error":
            raise RuntimeError(
                f"Warm-up 실패: {result.get('error')}"
            )

    print(f"[Warm-up 완료] {count}회")


# ============================================================
# 4. 개별 이미지 검사
# ============================================================

def inspect_sample(inspector, mode, sample, K):
    try:
        image, depth = read_input(
            sample, use_depth=mode == "rgbd_full"
        )

        sample_K = (
            sample_camera_matrix(sample, K)
            if mode == "rgbd_full" else None
        )

        result, annotated = inspector.inspect(
            image, depth=depth, K=sample_K
        )

    except Exception as error:
        result = {
            "status": "error",
            "predicted_defect": None,
            "error": str(error),
            "timings": {},
        }
        annotated = None

    actual = sample["actual"]
    actual_defect = actual != "normal"

    predicted = result.get("predicted_defect")
    status = result.get("status", "error")

    categories = result.get("defect_categories", [])

    if status == "completed" and predicted is False:
        predicted_label = "normal"

    elif status == "completed" and predicted is True:
        predicted_label = (
            categories[0] if len(categories) == 1
            else "multiple" if categories
            else "unknown"
        )

    else:
        predicted = None
        predicted_label = (
            "error" if status == "error" else "recheck"
        )

    row = {
        "mode": mode,
        "sample_id": sample["sample_id"],
        "variant_id": sample["variant_id"],
        "actual": actual,
        "actual_defect": actual_defect,
        "predicted": predicted_label,
        "predicted_defect": predicted,
        "defect_categories": ";".join(categories),
        "status": status,
        "binary_correct": predicted == actual_defect,
        "class_correct": predicted_label == actual,
        "yolo_executed": result.get("yolo_executed"),
        "provisional_grade": result.get("provisional_grade"),
        "provisional_predicted_defect": result.get(
            "provisional_predicted_defect"
        ),
        "provisional_repairability": result.get(
            "provisional_repairability"
        ),
        "final_repairability": result.get("repairability"),
        "target_exceeded": result.get("target_exceeded"),
        "deadline_exceeded": result.get("deadline_exceeded"),
        "error": result.get("error"),
    }

    row.update(result.get("timings", {}))

    return row, annotated


# ============================================================
# 5. 성능 지표 계산
# ============================================================

def divide(a, b):
    return a / b if b else None


def calculate_metrics(rows):
    tp = tn = fp = fn = 0
    recheck_normal = recheck_defect = 0
    errors = 0

    for row in rows:
        actual = row["actual_defect"]
        predicted = row["predicted_defect"]

        if row["status"] == "error":
            errors += 1

        if predicted is None:
            if actual:
                recheck_defect += 1
            else:
                recheck_normal += 1

        elif actual and predicted:
            tp += 1

        elif not actual and predicted:
            fp += 1

        elif actual and not predicted:
            fn += 1

        else:
            tn += 1

    total = len(rows)
    decided = tp + tn + fp + fn

    actual_defects = tp + fn + recheck_defect
    undecided = recheck_normal + recheck_defect

    precision = divide(tp, tp + fp)

    # 전체 불량 중 확정 검출한 비율
    recall = divide(tp, actual_defects)

    f1 = (
        divide(2 * precision * recall, precision + recall)
        if precision is not None and recall is not None
        else None
    )

    times = [
        row["total_ms"] for row in rows
        if row.get("total_ms") is not None
    ]

    metrics = {
        "Total": total,
        "TP": tp,
        "TN": tn,
        "FP": fp,
        "FN": fn,
        "Recheck_Normal": recheck_normal,
        "Recheck_Defect": recheck_defect,
        "Errors": errors,

        # 전체 데이터 기준 성능
        "Accuracy": divide(tp + tn, total),
        "Precision": precision,
        "Recall": recall,
        "F1_score": f1,

        # 확정 판정된 데이터만 평가
        "Decided_Accuracy": divide(tp + tn, decided),
        "Decided_Recall": divide(tp, tp + fn),

        # 검사 시스템 운영 지표
        "Coverage": divide(decided, total),
        "Recheck_Rate": divide(undecided, total),
        "False_Pass_Rate": divide(fn, actual_defects),

        # 불량 종류까지 정확하게 분류한 비율
        "Classification_Accuracy": divide(
            sum(r["class_correct"] for r in rows),
            total,
        ),

        "Mean_ms": float(np.mean(times)) if times else None,
        "Median_ms": float(np.median(times)) if times else None,
        "P95_ms": float(np.percentile(times, 95)) if times else None,
        "Min_ms": min(times) if times else None,
        "Max_ms": max(times) if times else None,
        "Timing_Count": len(times),

        "Target_Exceeded_Count": sum(
            r.get("target_exceeded") is True for r in rows
        ),

        "Deadline_Exceeded_Count": sum(
            r.get("deadline_exceeded") is True for r in rows
        ),

        "YOLO_Executed_Count": sum(
            r.get("yolo_executed") is True for r in rows
        ),
    }

    # 불량 종류별 검출률 및 분류 정확도
    for label in CLASSES:
        items = [r for r in rows if r["actual"] == label]

        metrics[f"{label}_Count"] = len(items)

        metrics[f"{label}_Classification_Recall"] = divide(
            sum(r["predicted"] == label for r in items),
            len(items),
        )

        if label != "normal":
            metrics[f"{label}_Detection_Recall"] = divide(
                sum(r["predicted_defect"] is True for r in items),
                len(items),
            )

    return metrics


# ============================================================
# 6. 혼동 행렬 생성
# ============================================================

def make_confusion_matrix(rows):
    predictions = [
        *CLASSES, "multiple", "recheck", "error", "unknown"
    ]

    counts = Counter(
        (r["actual"], r["predicted"]) for r in rows
    )

    return [
        {
            "Actual": actual,
            **{
                predicted: counts[(actual, predicted)]
                for predicted in predictions
            },
        }
        for actual in CLASSES
    ]


# ============================================================
# 7. CSV 저장
# ============================================================

def write_csv(path, rows):
    if not rows:
        return

    path.parent.mkdir(parents=True, exist_ok=True)

    fields = list(dict.fromkeys(
        key for row in rows for key in row
    ))

    with open(
        path, "w", newline="", encoding="utf-8-sig"
    ) as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


# ============================================================
# 8. 검사 방식별 비교 실험
# ============================================================

def run_mode(mode, samples, args, K, output):
    inspector = None

    try:
        inspector = create_inspector(mode, args)

        warmup(inspector, mode, args.warmup, K)

        mode_dir = output / mode
        mode_dir.mkdir(parents=True, exist_ok=True)

        rows = []

        for i, sample in enumerate(samples, start=1):
            row, annotated = inspect_sample(
                inspector, mode, sample, K
            )

            rows.append(row)

            if args.save_images and annotated is not None:
                image_dir = mode_dir / "images"
                image_dir.mkdir(exist_ok=True)

                cv2.imwrite(
                    str(image_dir / f"{sample['sample_id']}.png"),
                    annotated,
                )

            elapsed = row.get("total_ms")
            time_text = (
                f"{elapsed:.2f} ms"
                if elapsed is not None else "N/A"
            )

            print(
                f"[{i}/{len(samples)}] "
                f"{sample['sample_id']} | "
                f"GT={row['actual']} | "
                f"Pred={row['predicted']} | {time_text}"
            )

        metrics = calculate_metrics(rows)

        metrics = {
            "Mode": mode,
            "Run_Status": "completed",
            "Weights": str(
                getattr(inspector, "yolo_weights", "")
            ),
            "Image_Size": getattr(inspector, "imgsz", None),
            **metrics,
        }

        write_csv(mode_dir / "results.csv", rows)

        write_csv(
            mode_dir / "confusion_matrix.csv",
            make_confusion_matrix(rows),
        )

        summaries = [metrics]

        # 검증 전 기준의 임시 판정 성능 (참고용, 별도 행으로 저장)
        if mode == "rgbd_full":
            provisional_rows = []

            for row in rows:
                value = row["provisional_predicted_defect"]
                categories = [
                    c for c in row["defect_categories"].split(";")
                    if c
                ]

                if row["status"] == "error":
                    value, label = None, "error"
                elif value is False:
                    label = "normal"
                elif value is True:
                    label = (
                        categories[0] if len(categories) == 1
                        else "multiple" if categories
                        else "unknown"
                    )
                else:
                    label = "recheck"

                provisional_rows.append({
                    **row,
                    "predicted_defect": value,
                    "predicted": label,
                    "class_correct": label == row["actual"],
                })

            summaries.append({
                "Mode": f"{mode}[provisional]",
                "Run_Status": "provisional_unvalidated",
                **calculate_metrics(provisional_rows),
            })

        return summaries, rows

    except Exception as error:
        print(f"[실험 실패] {mode}: {error}")

        return [{
            "Mode": mode,
            "Run_Status": "failed",
            "Error": f"{type(error).__name__}: {error}",
        }], []

    finally:
        del inspector
        gc.collect()

        if torch.cuda.is_available():
            torch.cuda.empty_cache()


# ============================================================
# 9. 메인 실행
# ============================================================

def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--modes",
        nargs="+",
        choices=MODES,
        default=list(MODES),
    )

    parser.add_argument(
        "--split", choices=["val", "test"], default="test"
    )

    parser.add_argument("--detect-weights", default=None)
    parser.add_argument("--segment-weights", default=None)
    parser.add_argument("--component-weights", default=None)

    parser.add_argument("--camera-k", default=None)
    parser.add_argument("--device", default=str(config.YOLO_DEVICE))
    parser.add_argument("--imgsz", type=int, default=config.YOLO_IMG_SIZE)

    parser.add_argument(
        "--component-imgsz",
        type=int,
        default=config.COMPONENT_SEG_IMG_SIZE,
    )

    parser.add_argument("--warmup", type=int, default=3)
    parser.add_argument("--save-images", action="store_true")

    args = parser.parse_args()

    if args.warmup < 0:
        parser.error("--warmup은 0 이상이어야 합니다.")

    samples = load_samples(args.split)

    K = (
        load_camera_matrix(args.camera_k)
        if args.camera_k else None
    )

    timestamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    output = (
        CFG["result_dir"] / "compare"
        / f"{args.split}_{timestamp}"
    )

    output.mkdir(parents=True, exist_ok=False)

    print("=" * 60)
    print("PCB: Pico W")
    print("평가 데이터:", args.split)
    print("전체 이미지:", len(samples))
    print("클래스별 수량:", Counter(s["actual"] for s in samples))
    print("검사 방식:", args.modes)
    print("=" * 60)

    summaries = []
    all_rows = []

    for mode in dict.fromkeys(args.modes):
        print("\n" + "=" * 60)
        print("실험 시작:", mode)
        print("=" * 60)

        summary, rows = run_mode(
            mode, samples, args, K, output
        )

        summaries.extend(summary)
        all_rows.extend(rows)

        write_csv(output / "benchmark_results.csv", summaries)
        write_csv(output / "all_results.csv", all_rows)

    metadata = {
        "arguments": vars(args),
        "dataset_manifest": str(CFG["split_manifest"]),
        "sample_count": len(samples),
        "torch_version": str(torch.__version__),
        "camera_matrix": K.tolist() if K is not None else None,
        "target_sec": config.INSPECTION_TARGET_SEC,
        "deadline_sec": config.INSPECTION_DEADLINE_SEC,
    }

    with open(
        output / "experiment_config.json",
        "w", encoding="utf-8",
    ) as f:
        json.dump(metadata, f, indent=2, ensure_ascii=False)

    print("\n" + "=" * 60)
    print("전체 비교 실험 종료")

    for summary in summaries:
        print(
            summary["Mode"],
            "|", summary["Run_Status"],
            "| Recall:", summary.get("Recall"),
            "| Mean ms:", summary.get("Mean_ms"),
        )

    print("저장 경로:", output)
    print("=" * 60)


if __name__ == "__main__":
    main()