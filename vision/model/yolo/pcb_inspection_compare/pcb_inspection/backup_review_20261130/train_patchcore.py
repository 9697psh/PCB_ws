# ============================================================
# TODO: 실제 학습 후 확인할 항목
# 1. 정상 및 불량 검증 데이터 수량
# 2. 전체 PCB와 부품별 이상 탐지 임계값
# 3. 정상 오검출률 및 불량 Recall
# 4. Coreset 비율에 따른 성능 및 GPU 메모리 사용량
# 5. align.py 구현 후 정렬 이미지 학습
# 6. slots.py 구현 후 부품별 이미지 학습
# ============================================================

import argparse
import csv
import json
import random
from datetime import datetime
from pathlib import Path

import numpy as np
import torch

import config
from patchcore import PatchCore

CFG = config.get_pcb_config("pico_w")

IMAGE_EXTENSIONS = {".png", ".jpg", ".jpeg", ".bmp"}

SLOT_CLASSES = [
    name for name in config.YOLO_COMPONENT_CLASSES.values()
    if name not in ("crack", "chip_break")
]


# ============================================================
# 1. 학습 범위별 데이터 경로
# ============================================================

def get_data_paths(scope, slot_class=None):
    if scope == "global":
        return {
            "train": CFG["pc_train_dir"],
            "val_good": CFG["pc_val_good_dir"],
            "val_defect": CFG["pc_val_defect_dir"],
        }

    if scope == "aligned":
        root = CFG["data_dir"] / "patchcore_aligned"

        return {
            "train": root / "train/good",
            "val_good": root / "val/good",
            "val_defect": root / "val/defect",
        }

    if scope == "slot":
        if slot_class not in SLOT_CLASSES:
            raise ValueError("올바른 부품 클래스를 지정하세요.")

        root = CFG["data_dir"] / "patchcore_slots"

        return {
            "train": root / "train" / slot_class / "good",
            "val_good": root / "val" / slot_class / "good",
            "val_defect": root / "val" / slot_class / "defect",
        }

    raise ValueError(f"지원하지 않는 학습 범위: {scope}")


def get_images(folder):
    folder = Path(folder)

    if not folder.is_dir():
        return []

    return sorted(
        p for p in folder.rglob("*")
        if p.is_file() and p.suffix.lower() in IMAGE_EXTENSIONS
    )


# ============================================================
# 2. 검증 이미지 이상 점수 계산
# ============================================================

def calculate_scores(model, images, label):
    records = []

    for i, path in enumerate(images, start=1):
        score, _ = model.predict(path)

        if not np.isfinite(score):
            raise ValueError(f"유효하지 않은 이상 점수: {path}")

        records.append({
            "image": str(path),
            "actual": label,
            "score": float(score),
        })

        print(f"[검증] {label}: {i}/{len(images)} | {score:.4f}")

    return records


# ============================================================
# 3. 이상 탐지 임계값 설정
# ============================================================

def calculate_threshold(normal_records, percentile):
    if not normal_records:
        raise ValueError("정상 검증 데이터가 없습니다.")

    if not 0 < percentile < 100:
        raise ValueError("Percentile은 0 초과 100 미만이어야 합니다.")

    scores = [r["score"] for r in normal_records]

    return float(np.percentile(scores, percentile))


# ============================================================
# 4. 성능 평가
# ============================================================

def safe_div(a, b):
    return a / b if b else None


def evaluate(records, threshold):
    tp = tn = fp = fn = 0

    for record in records:
        actual = record["actual"] == "defect"
        predicted = record["score"] >= threshold

        record["predicted"] = (
            "defect" if predicted else "normal"
        )
        record["correct"] = actual == predicted

        if actual and predicted:
            tp += 1
        elif actual and not predicted:
            fn += 1
        elif not actual and predicted:
            fp += 1
        else:
            tn += 1

    precision = safe_div(tp, tp + fp)
    recall = safe_div(tp, tp + fn)

    return {
        "TP": tp,
        "TN": tn,
        "FP": fp,
        "FN": fn,
        "Accuracy": safe_div(tp + tn, tp + tn + fp + fn),
        "Precision": precision,
        "Recall": recall,
        "Specificity": safe_div(tn, tn + fp),
        "F1_score": safe_div(2 * tp, 2 * tp + fp + fn),
        "False_Positive_Rate": safe_div(fp, fp + tn),
        "False_Negative_Rate": safe_div(fn, fn + tp),
    }


# ============================================================
# 5. 검증 결과 저장
# ============================================================

def save_results(model, records, metrics, summary):
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    name = model.scope

    if model.slot_class:
        name += f"_{model.slot_class}"

    output = CFG["val_dir"] / "patchcore" / name / timestamp
    output.mkdir(parents=True, exist_ok=False)

    with open(output / "validation_scores.csv",
              "w", newline="", encoding="utf-8") as f:

        writer = csv.DictWriter(
            f, fieldnames=[
                "image", "actual", "score",
                "predicted", "correct",
            ]
        )
        writer.writeheader()
        writer.writerows(records)

    summary["metrics"] = metrics

    with open(output / "summary.json", "w", encoding="utf-8") as f:
        json.dump(
            summary, f, indent=2,
            ensure_ascii=False, allow_nan=False
        )

    print(f"검증 결과 저장: {output}")


# ============================================================
# 6. PatchCore 학습
# ============================================================

def train(args):
    random.seed(config.PC_SEED)
    np.random.seed(config.PC_SEED)
    torch.manual_seed(config.PC_SEED)

    paths = get_data_paths(args.scope, args.slot_class)

    train_images = get_images(paths["train"])
    val_good = get_images(paths["val_good"])
    val_defect = get_images(paths["val_defect"])

    if not train_images:
        raise RuntimeError(f"정상 학습 이미지 없음: {paths['train']}")

    if not val_good:
        raise RuntimeError(f"정상 검증 이미지 없음: {paths['val_good']}")

    if not val_defect and args.scope != "slot":
        raise RuntimeError(f"불량 검증 이미지 없음: {paths['val_defect']}")

    if not val_defect:
        print("[주의] 부품별 불량 검증 데이터가 없습니다.")

    print("=" * 60)
    print("PCB:", config.PCB_TYPE)
    print("학습 범위:", args.scope)
    print("부품 종류:", args.slot_class)
    print("정상 학습:", len(train_images))
    print("정상 검증:", len(val_good))
    print("불량 검증:", len(val_defect))
    print("Batch size:", args.batch)
    print("Coreset ratio:", config.PC_CORESET_RATIO)
    print("=" * 60)

    model = PatchCore(
        pcb_type="pico_w",
        scope=args.scope,
        slot_class=args.slot_class,
        device=args.device,
    )

    weight_path = model.get_weight_path()

    if weight_path.exists() and not args.overwrite:
        raise FileExistsError(f"기존 모델 존재: {weight_path}")

    # 정상 이미지만 사용하여 Memory Bank 생성
    model.fit(train_images, batch_size=args.batch)

    # 정상 및 불량 검증 이미지의 이상 점수 계산
    normal_records = calculate_scores(model, val_good, "normal")
    defect_records = calculate_scores(model, val_defect, "defect")

    # 정상 검증 데이터로만 임계값 설정
    threshold = calculate_threshold(
        normal_records, args.percentile
    )

    model.threshold = threshold

    records = normal_records + defect_records
    metrics = evaluate(records, threshold)

    # 불량 검증 데이터가 없으면 관련 성능은 미평가
    if not val_defect:
        for key in (
            "Recall", "Precision", "F1_score",
            "False_Negative_Rate",
        ):
            metrics[key] = None

    model.save(overwrite=args.overwrite)

    summary = {
        "pcb_type": config.PCB_TYPE,
        "scope": args.scope,
        "slot_class": args.slot_class,
        "backbone": config.PC_BACKBONE,
        "batch_size": args.batch,
        "coreset_ratio": config.PC_CORESET_RATIO,
        "threshold_method": "normal_percentile",
        "percentile": args.percentile,
        "threshold": threshold,
        "train_normal_count": len(train_images),
        "val_normal_count": len(val_good),
        "val_defect_count": len(val_defect),
        "memory_bank_shape": list(model.memory_bank.shape),
        "weights": str(weight_path),
    }

    save_results(model, records, metrics, summary)

    print("\n" + "=" * 60)
    print("PatchCore 학습 완료")
    print(f"Threshold: {threshold:.6f}")

    for key, value in metrics.items():
        if value is None:
            print(f"{key}: 미평가")
        elif isinstance(value, int):
            print(f"{key}: {value}")
        else:
            print(f"{key}: {value:.4f}")

    print("=" * 60)


# ============================================================
# 7. 실행
# ============================================================

def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--scope",
        choices=["global", "aligned", "slot"],
        default="global",
    )

    parser.add_argument(
        "--slot-class",
        choices=SLOT_CLASSES,
        default=None,
    )

    parser.add_argument("--batch", type=int, default=config.PC_BATCH)
    parser.add_argument("--device", default=None)
    parser.add_argument("--overwrite", action="store_true")

    parser.add_argument(
        "--percentile",
        type=float,
        default=config.PC_NORMAL_PERCENTILE,
    )

    args = parser.parse_args()

    if args.batch < 1:
        parser.error("Batch size는 1 이상이어야 합니다.")

    if not 0 < args.percentile < 100:
        parser.error("Percentile은 0 초과 100 미만이어야 합니다.")

    if args.scope == "slot" and not args.slot_class:
        parser.error("slot 학습에는 --slot-class가 필요합니다.")

    if args.scope != "slot" and args.slot_class:
        parser.error("--slot-class는 slot 학습에서만 사용합니다.")

    train(args)


if __name__ == "__main__":
    main()