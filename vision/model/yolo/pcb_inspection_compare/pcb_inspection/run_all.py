import argparse
import csv
import gc
import json

from pathlib import Path
from time import perf_counter
from collections import Counter

import torch

import config
import train_patchcore
import train_yolo

from run_inspection import PCBInspector, draw_result


IMG_EXT = {".png", ".jpg", ".jpeg", ".bmp"}


def sync():
    if torch.cuda.is_available():
        torch.cuda.synchronize()


def clear_memory():
    gc.collect()

    if torch.cuda.is_available():
        torch.cuda.empty_cache()


def inspect_model(images):

    inspector = PCBInspector()

    # GPU 워밍업
    inspector.yolo.predict(
        str(images[0]),
        conf=config.YOLO_CONF,
        verbose=False
    )

    inspector.inspect(images[0])
    sync()

    out = (
        config.RESULT_DIR
        / "patchcore_yolo"
        / config.EXPERIMENT_NAME
    )

    image_dir = out / "images"

    image_dir.mkdir(parents=True, exist_ok=True)

    times = []
    labels = []

    with (out / "results.csv").open(
        "w", newline="", encoding="utf-8-sig"
    ) as f:

        writer = csv.writer(f)

        writer.writerow([
            "image",
            "label",
            "inspection_ms",
            "patchcore_score",
            "detections"
        ])

        for path in images:

            sync()
            start = perf_counter()

            result = inspector.inspect(path)

            sync()
            elapsed = (perf_counter() - start) * 1000

            times.append(elapsed)
            labels.append(result["label"])

            writer.writerow([
                path.name,
                result["label"],
                round(elapsed, 3),
                float(result["score"]),
                json.dumps(result["detections"])
            ])

            f.flush()

            # 결과 이미지 저장
            # 이미지 저장 시간은 검사 시간에서 제외
            draw_result(
                path,
                result,
                image_dir / f"{path.stem}_result.jpg",
                inspector.patchcore.threshold
            )

            print(
                f"{path.name} | "
                f"{result['label']} | "
                f"{elapsed:.3f} ms"
            )

    counts = Counter(labels)

    summary = {
        "Inspection_Images": len(times),
        "Combined_Mean_ms": sum(times) / len(times),
        "Combined_Min_ms": min(times),
        "Combined_Max_ms": max(times),
        "Normal_Count": counts["normal"],
        "Defect_Count": len(times) - counts["normal"],
        "Missing_Count": counts["missing"],
        "Misaligned_Count": counts["misaligned"],
        "Broken_Count": counts["broken"],
        "Other_Count": counts["other"],
    }

    del inspector
    clear_memory()

    return summary


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--source",
        type=Path,
        default=config.TEST_DIR
    )

    args = parser.parse_args()

    source = args.source

    if not source.is_dir():
        raise FileNotFoundError(
            f"검사 이미지 폴더가 없습니다: {source}"
        )

    images = sorted(
        p for p in source.iterdir()
        if p.is_file() and p.suffix.lower() in IMG_EXT
    )

    if not images:
        raise RuntimeError(
            f"검사 이미지가 없습니다: {source}"
        )

    if not config.YOLO_DATA_YAML.is_file():
        raise FileNotFoundError(config.YOLO_DATA_YAML)

    print(f"검사 이미지: {len(images)}장")
    print(f"저장 경로: {config.SAVE_DIR}")

    # 기존 종합 결과 덮어쓰기 방지
    from datetime import datetime

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")

    csv_path = (
        config.SAVE_DIR
        / f"benchmark_results_{timestamp}.csv"
    )

    # 이번 실험의 결과 폴더를 별도로 구분
    config.RUNS_DIR = config.RUNS_DIR / timestamp
    config.VAL_DIR = config.VAL_DIR / timestamp
    config.RESULT_DIR = config.RESULT_DIR / timestamp
    config.WEIGHTS_DIR = config.WEIGHTS_DIR / timestamp

    for folder in [
        config.RUNS_DIR,
        config.VAL_DIR,
        config.RESULT_DIR,
        config.WEIGHTS_DIR,
    ]:
        folder.mkdir(parents=True, exist_ok=True)

    config.PATCHCORE_WEIGHTS = (
        config.WEIGHTS_DIR / "patchcore_pcb.pt"
    )

    # 1. PatchCore 학습
    print("\n===== PatchCore 학습 =====")

    train_patchcore.main()
    clear_memory()

    # 2. YOLO 모델 10개 학습 및 검사
    writer = None

    with csv_path.open(
        "w", newline="", encoding="utf-8-sig"
    ) as f:

        for index, model_name in enumerate(
            config.YOLO_MODELS, start=1
        ):

            print("\n" + "=" * 60)
            print(f"[{index}/10] {model_name}")
            print("=" * 60)

            config.select_model(model_name)

            # YOLO 학습 및 검증
            yolo_result = train_yolo.main()

            clear_memory()

            # PatchCore + YOLO 통합 검사
            combined_result = inspect_model(images)

            # 종합 결과
            row = {
                **yolo_result,
                **combined_result
            }

            if writer is None:

                writer = csv.DictWriter(
                    f,
                    fieldnames=list(row.keys())
                )

                writer.writeheader()

            writer.writerow(row)
            f.flush()

            print(f"현재 완료: {index}/10")
            print(f"종합 CSV: {csv_path}")

    print("\n===== 모든 실험 완료 =====")
    print(f"저장 위치: {config.SAVE_DIR}")
    print(f"종합 결과: {csv_path}")


if __name__ == "__main__":
    main()