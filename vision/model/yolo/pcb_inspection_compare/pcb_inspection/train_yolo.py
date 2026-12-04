# ============================================================
# TODO: 실제 학습 후 확인할 항목
# 1. YOLO Detection 및 Segmentation 모델별 성능
# 2. Batch size, Epoch, 이미지 크기별 성능
# 3. 작은 부품의 Recall 및 마스크 정확도
# 4. GPU 메모리 사용량과 학습 시간
# 5. align.py 구현 후 부품 Segmentation 학습
# ============================================================

import argparse
import json
import shutil
from pathlib import Path
from datetime import datetime
from time import perf_counter

import yaml
import torch
import ultralytics
from ultralytics import YOLO

import config


# ============================================================
# 1. 학습 설정 선택
# ============================================================

def get_settings(args):
    component = args.task == "component"
    task = "segment" if component else args.task
    cfg = config.get_pcb_config("pico_w", task)

    candidates = (
        config.YOLO_DETECT_CANDIDATES
        if task == "detect"
        else config.YOLO_SEGMENT_CANDIDATES
    )

    model_name = args.model or (
        config.COMPONENT_SEG_MODEL
        if component
        else config.YOLO_TASK_MODELS[task]
    )

    if model_name not in candidates:
        raise ValueError(f"지원하지 않는 모델: {model_name}")

    return {
        "cfg": cfg,
        "task": task,
        "model": model_name,
        "data": (
            cfg["component_seg_data_yaml"]
            if component else cfg["yolo_data_yaml"]
        ),
        "classes": (
            config.YOLO_COMPONENT_CLASSES
            if component else config.YOLO_CLASSES
        ),
        "batch": args.batch if args.batch is not None else (
            config.COMPONENT_SEG_BATCH
            if component else config.YOLO_BATCH
        ),
        "epochs": args.epochs if args.epochs is not None else (
            config.COMPONENT_SEG_EPOCHS
            if component else config.YOLO_EPOCHS
        ),
        "imgsz": args.imgsz if args.imgsz is not None else (
            config.COMPONENT_SEG_IMG_SIZE
            if component else config.YOLO_IMG_SIZE
        ),
    }


# ============================================================
# 2. 데이터셋 확인
# ============================================================

def check_dataset(path, expected_classes):
    if not path.is_file():
        raise FileNotFoundError(f"데이터셋 없음: {path}")

    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f)

    names = data["names"]

    if isinstance(names, list):
        names = dict(enumerate(names))
    else:
        names = {int(k): v for k, v in names.items()}

    if names != expected_classes:
        raise ValueError("데이터셋 클래스가 config.py와 다릅니다.")

    root = Path(data.get("path", path.parent))

    if not root.is_absolute():
        root = path.parent / root

    for split in ("train", "val"):
        folder = root / data[split]

        images = [
            p for p in folder.rglob("*")
            if p.suffix.lower() in (".png", ".jpg", ".jpeg", ".bmp")
        ]

        if not images:
            raise RuntimeError(f"{split} 이미지 없음: {folder}")

        print(f"{split}: {len(images)}장")


# ============================================================
# 3. YOLO 학습
# ============================================================

def train(args):
    s = get_settings(args)
    cfg = s["cfg"]

    if min(s["batch"], s["epochs"], s["imgsz"]) < 1:
        raise ValueError("학습 설정은 1 이상이어야 합니다.")

    if s["imgsz"] % 32 != 0:
        raise ValueError("imgsz는 32의 배수로 설정하세요.")

    check_dataset(s["data"], s["classes"])

    stem = Path(s["model"]).stem
    experiment = (
        f"{stem}_b{s['batch']}"
        f"_e{s['epochs']}_img{s['imgsz']}"
    )

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    run_name = f"{experiment}_{timestamp}"
    project = cfg["runs_dir"] / args.task

    print("=" * 60)
    print("PCB: Pico W")
    print("학습 방식:", args.task)
    print("모델:", s["model"])
    print("Batch:", s["batch"])
    print("Epochs:", s["epochs"])
    print("Image size:", s["imgsz"])
    print("Device:", args.device)
    print("데이터:", s["data"])
    print("=" * 60)

    config.PRETRAINED_DIR.mkdir(parents=True, exist_ok=True)
    pretrained = config.PRETRAINED_DIR / s["model"]

    model = YOLO(str(pretrained))

    if model.task != s["task"]:
        raise ValueError("모델의 Task가 학습 방식과 다릅니다.")

    options = {
        "data": str(s["data"]),
        "epochs": s["epochs"],
        "batch": s["batch"],
        "imgsz": s["imgsz"],
        "device": args.device,
        "patience": args.patience,
        "project": str(project.resolve()),
        "name": run_name,
        "exist_ok": False,
        "seed": config.DATASET_SEED,
        "deterministic": True,
        "pretrained": True,
        "val": True,
        "plots": True,
        "save": True,

        # 고정된 PCB 검사 환경을 고려한 증강 설정
        "fliplr": 0.0,
        "flipud": 0.0,
        "degrees": 0.0,
        "mosaic": 0.0,
        "mixup": 0.0,
        "translate": 0.0,
        "scale": 0.0,
        "hsv_h": 0.0,
        "hsv_s": 0.0,
        "hsv_v": 0.0,
    }

    # 작은 부품의 마스크 정보 손실 완화
    if s["task"] == "segment":
        options["mask_ratio"] = 2
        options["overlap_mask"] = False

    start = perf_counter()
    model.train(**options)
    elapsed = perf_counter() - start

    run_dir = Path(model.trainer.save_dir)
    best = run_dir / "weights/best.pt"

    if not best.is_file():
        raise FileNotFoundError("best.pt 생성 실패")

    # ========================================================
    # 4. 학습 가중치 저장
    # ========================================================

    if args.task == "component":
        default_settings = (
            s["model"] == config.COMPONENT_SEG_MODEL
            and s["batch"] == config.COMPONENT_SEG_BATCH
            and s["epochs"] == config.COMPONENT_SEG_EPOCHS
            and s["imgsz"] == config.COMPONENT_SEG_IMG_SIZE
        )

        destination = (
            cfg["component_seg_weights"]
            if default_settings else
            cfg["weights_dir"] / "component_segment"
            / f"{experiment}.pt"
        )
    else:
        destination = (
            cfg["weights_dir"] / s["task"]
            / f"{experiment}.pt"
        )

    destination.parent.mkdir(parents=True, exist_ok=True)

    # 기존 모델을 덮어쓰지 않음
    if destination.exists() and not args.overwrite:
        destination = destination.with_name(
            f"{destination.stem}_{timestamp}.pt"
        )

    shutil.copy2(best, destination)

    # ========================================================
    # 5. 실험 정보 저장
    # ========================================================

    summary = {
        "pcb_type": "pico_w",
        "training_mode": args.task,
        "yolo_task": s["task"],
        "model": s["model"],
        "batch": s["batch"],
        "epochs_requested": s["epochs"],
        "imgsz": s["imgsz"],
        "training_time_sec": elapsed,
        "device": args.device,
        "torch_version": str(torch.__version__),
        "ultralytics_version": ultralytics.__version__,
        "dataset": str(s["data"]),
        "weights": str(destination),
        "run_dir": str(run_dir),
        "training_options": options,
    }

    with open(run_dir / "experiment_summary.json",
              "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)

    print("\n" + "=" * 60)
    print("YOLO 학습 완료")
    print(f"학습 시간: {elapsed / 60:.2f}분")
    print("가중치:", destination)
    print("실험 결과:", run_dir)
    print("=" * 60)


# ============================================================
# 6. 실행
# ============================================================

def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--task",
        choices=["detect", "segment", "component"],
        default="detect",
    )

    parser.add_argument("--model", default=None)
    parser.add_argument("--batch", type=int, default=None)
    parser.add_argument("--epochs", type=int, default=None)
    parser.add_argument("--imgsz", type=int, default=None)
    parser.add_argument("--device", default=str(config.YOLO_DEVICE))
    parser.add_argument("--patience", type=int,
                        default=config.YOLO_PATIENCE)
    parser.add_argument("--overwrite", action="store_true")

    train(parser.parse_args())


if __name__ == "__main__":
    main()