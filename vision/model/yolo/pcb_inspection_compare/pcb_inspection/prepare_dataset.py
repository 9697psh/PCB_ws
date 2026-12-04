# ============================================================
# TODO: 실제 환경 확정 후 확인할 항목
# 1. Replicator Instance ID와 Prim 경로 매핑 형식
# 2. Pico W 실제 부품 이름 및 클래스
# 3. 누락 부품의 정상 기준 마스크 확인
# 4. 파손 영역 및 부품별 불량 마스크 확인
# 5. 독립적인 CAD 변형 모델 확보
# 6. align.py 구현 후 Component Segmentation 데이터 정렬
# 7. 생성된 YOLO 라벨 시각화 및 검증
# 8. rgb_visible: false 샘플(기울기 등)은 RGB YOLO 학습에서 제외,
#    val / test에는 포함 (RGB 방식의 한계를 시험에서 확인)
# ============================================================

import argparse
import json
import random
import shutil
import tempfile
from pathlib import Path
from collections import defaultdict, Counter

import cv2
import numpy as np
import yaml
import config

CFG = config.get_pcb_config("pico_w")

DEFECT_IDS = {
    name: idx for idx, name in config.YOLO_CLASSES.items()
}

COMPONENT_IDS = {
    name: idx for idx, name in config.YOLO_COMPONENT_CLASSES.items()
}

SPLITS = ("train", "val", "test")

DEFECT_MAP = {
    "missing": "missing",
    "misaligned": "misaligned",
    "position_offset": "misaligned",
    "rotation": "misaligned",
    "component_lift": "misaligned",
    "component_tilt": "misaligned",
    "component_sink": "misaligned",
    "board_bow": "misaligned",
    "board_twist": "misaligned",
    "lift": "misaligned",
    "tilt": "misaligned",
    "broken": "broken",
    "crack": "broken",
    "chip_break": "broken",
}


# ============================================================
# 1. JSON 및 원본 데이터 불러오기
# ============================================================

def read_json(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def save_json(path, data):
    path.write_text(
        json.dumps(data, indent=2, ensure_ascii=False),
        encoding="utf-8",
    )


def collect_samples(session_dir):
    samples = []
    seen = set()

    for path in sorted(session_dir.rglob("ground_truth.json")):
        gt = read_json(path)

        if gt["pcb_type"] != "pico_w":
            raise ValueError(f"Pico W가 아닌 데이터: {path}")

        sample_id = gt["sample_id"]

        if sample_id in seen:
            raise ValueError(f"중복 sample_id: {sample_id}")

        seen.add(sample_id)

        samples.append({
            "id": sample_id,
            "folder": path.parent,
            "gt": gt,
            "group": gt.get("group_id") or gt["variant_id"],
            "defect_type": gt["defect_type"],
        })

    if not samples:
        raise RuntimeError("촬영 데이터가 없습니다.")

    return samples


# ============================================================
# 2. Train / Validation / Test 분할
# ============================================================

def split_samples(samples, allow_single_normal=False):
    rng = random.Random(config.DATASET_SEED)
    result = {split: [] for split in SPLITS}
    categories = defaultdict(list)
    group_categories = defaultdict(set)

    for sample in samples:
        category = sample["defect_type"]
        categories[category].append(sample)
        group_categories[sample["group"]].add(category)

    # 동일 group이 서로 다른 클래스에 걸쳐 있으면
    # 임의로 분할하지 않고 중단한다.
    for group, values in group_categories.items():
        if len(values) > 1:
            raise ValueError(f"여러 클래스에 걸친 group: {group}")

    for category, items in categories.items():
        groups = defaultdict(list)

        for sample in items:
            groups[sample["group"]].append(sample)

        if len(groups) < 3:
            if category == "normal" and allow_single_normal:
                print("[주의] 정상 데이터만 촬영 이미지 단위로 분할합니다.")
                groups = {s["id"]: [s] for s in items}
            else:
                raise ValueError(
                    f"{category}: 독립적인 group이 최소 3개 필요합니다."
                )

        keys = list(groups)
        rng.shuffle(keys)
        n = len(keys)

        if n < 3:
            raise ValueError(f"{category}: 데이터 부족")

        n_train = max(1, min(n - 2, round(n * config.TRAIN_RATIO)))
        n_val = max(1, min(n - n_train - 1,
                           round(n * config.VAL_RATIO)))

        divided = {
            "train": keys[:n_train],
            "val": keys[n_train:n_train + n_val],
            "test": keys[n_train + n_val:],
        }

        for split, group_keys in divided.items():
            for key in group_keys:
                result[split].extend(groups[key])

    return result


# ============================================================
# 3. Instance ID 마스크 불러오기
# ============================================================

def load_instance_data(folder):
    ids = np.load(
        folder / "instance_id.npy",
        allow_pickle=False
    )

    info = read_json(folder / "instance_info.json")
    mapping = info["idToLabels"]

    if ids.ndim != 2:
        raise ValueError(f"Instance ID 배열 오류: {folder}")

    if not np.issubdtype(ids.dtype, np.integer):
        raise ValueError("Instance ID는 정수 배열이어야 합니다.")

    return ids, mapping


def extract_paths(value):
    if isinstance(value, str):
        return [value] if value.startswith("/") else []

    if isinstance(value, dict):
        return [
            path for item in value.values()
            for path in extract_paths(item)
        ]

    if isinstance(value, list):
        return [
            path for item in value
            for path in extract_paths(item)
        ]

    return []


def get_mask(instance_data, prim_path):
    ids, mapping = instance_data
    matched = []

    for instance_id, value in mapping.items():
        paths = extract_paths(value)

        if any(
            path == prim_path or path.startswith(prim_path + "/")
            for path in paths
        ):
            matched.append(int(instance_id))

    if not matched:
        raise ValueError(f"Prim ID를 찾을 수 없음: {prim_path}")

    mask = np.isin(ids, matched).astype(np.uint8)

    if not np.any(mask):
        raise ValueError(f"화면에서 보이지 않는 부품: {prim_path}")

    return mask


# ============================================================
# 4. YOLO Bounding Box / Polygon 변환
# ============================================================

def mask_to_labels(mask, class_id, allow_lossy=False):
    h, w = mask.shape

    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )

    if len(contours) > 1 and not allow_lossy:
        raise ValueError(
            "분리된 마스크 발견. 원본 확인 또는 "
            "--allow-lossy-masks 옵션이 필요합니다."
        )

    if not contours:
        raise ValueError("빈 마스크")

    # 여러 영역이 존재할 경우 명시적으로 허용했을 때만
    # 가장 큰 영역을 사용한다.
    contour = max(contours, key=cv2.contourArea)

    if len(contours) > 1:
        print("[주의] 분리된 마스크 중 가장 큰 영역만 사용")

    perimeter = cv2.arcLength(contour, True)
    polygon = cv2.approxPolyDP(
        contour, 0.001 * perimeter, True
    ).reshape(-1, 2)

    if len(polygon) < 3 or cv2.contourArea(contour) <= 0:
        raise ValueError("유효한 Polygon을 생성할 수 없습니다.")

    x, y, bw, bh = cv2.boundingRect(contour)

    box = [
        (x + bw / 2) / w,
        (y + bh / 2) / h,
        bw / w,
        bh / h,
    ]

    polygon = polygon.astype(np.float64)
    polygon[:, 0] /= w
    polygon[:, 1] /= h

    bbox_text = (
        str(class_id) + " " +
        " ".join(f"{v:.6f}" for v in box)
    )

    polygon_text = (
        str(class_id) + " " +
        " ".join(f"{v:.6f}" for v in polygon.flatten())
    )

    return bbox_text, polygon_text


# ============================================================
# 5. 부품 종류별 Segmentation 라벨
# ============================================================

def component_labels(gt, instance_data, allow_lossy):
    labels = []

    for slot, component in gt["components"].items():
        class_name = component["class"]
        class_id = COMPONENT_IDS[class_name]

        mask = get_mask(instance_data, component["prim"])
        _, polygon = mask_to_labels(mask, class_id, allow_lossy)
        labels.append(polygon)

    return labels


# ============================================================
# 6. 불량 영역 라벨
# ============================================================

def defect_labels(sample, instance_data, allow_lossy):
    gt = sample["gt"]
    bbox_labels, seg_labels, damage_labels = [], [], []

    defects = gt.get("defects", [])

    if gt["defect_type"] == "normal":
        if defects:
            raise ValueError("정상 이미지에 불량 정보가 있습니다.")
        return bbox_labels, seg_labels, damage_labels

    if not defects:
        raise ValueError(f"불량 정보 없음: {sample['id']}")

    for defect in defects:
        defect_type = DEFECT_MAP[defect["type"]]
        class_id = DEFECT_IDS[defect_type]
        slot = defect.get("slot")

        if defect_type == "missing":
            # 누락 부품은 정상 기준 모델에서 마스크 추출
            reference = load_instance_data(
                sample["folder"] / "normal_reference"
            )

            prim = gt["reference_components"][slot]["prim"]
            mask = get_mask(reference, prim)

        elif defect_type == "broken":
            # 실제 손상 영역 Prim이 필요함
            damage_prim = defect.get("damage_prim")
            damage_class = defect.get("damage_class", defect["type"])

            if not damage_prim:
                raise ValueError(f"파손 영역 Prim 없음: {sample['id']}")

            if damage_class not in ("crack", "chip_break"):
                raise ValueError("파손 클래스 지정 필요")

            mask = get_mask(instance_data, damage_prim)

            _, damage_polygon = mask_to_labels(
                mask, COMPONENT_IDS[damage_class], allow_lossy
            )
            damage_labels.append(damage_polygon)

        else:
            # 위치 이탈, 회전, 들뜸, 기판 휨
            prim = defect.get("mask_prim")

            if not prim:
                prim = gt["components"][slot]["prim"]

            mask = get_mask(instance_data, prim)

        bbox, polygon = mask_to_labels(
            mask, class_id, allow_lossy
        )

        bbox_labels.append(bbox)
        seg_labels.append(polygon)

    return bbox_labels, seg_labels, damage_labels


# ============================================================
# 7. 샘플 검증 및 라벨 생성
# ============================================================

def prepare_sample(sample, allow_lossy):
    capture = sample["folder"] / "capture"
    rgb_path = capture / "rgb.png"

    image = cv2.imread(str(rgb_path))

    if image is None:
        raise ValueError(f"이미지 로드 실패: {rgb_path}")

    h, w = image.shape[:2]
    depth = np.load(capture / "depth.npy", allow_pickle=False)
    instance_data = load_instance_data(capture)

    if depth.shape != (h, w):
        raise ValueError("RGB / Depth 해상도 불일치")

    if instance_data[0].shape != (h, w):
        raise ValueError("RGB / Instance ID 해상도 불일치")

    components = component_labels(
        sample["gt"], instance_data, allow_lossy
    )

    bbox, seg, damage = defect_labels(
        sample, instance_data, allow_lossy
    )

    return rgb_path, bbox, seg, components + damage


# ============================================================
# 8. 데이터 저장 함수
# ============================================================

def copy_file(source, destination):
    destination.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, destination)


def save_yolo(root, split, sample_id, rgb_path, labels):
    copy_file(
        rgb_path,
        root / "images" / split / f"{sample_id}.png"
    )

    label_path = root / "labels" / split / f"{sample_id}.txt"
    label_path.parent.mkdir(parents=True, exist_ok=True)

    label_path.write_text(
        "\n".join(labels) + ("\n" if labels else ""),
        encoding="utf-8",
    )


def write_yaml(root, final_path, classes):
    for split in SPLITS:
        for folder in ("images", "labels"):
            (root / folder / split).mkdir(
                parents=True, exist_ok=True
            )

    data = {
        "path": str(final_path.resolve()),
        "train": "images/train",
        "val": "images/val",
        "test": "images/test",
        "nc": len(classes),
        "names": classes,
    }

    with open(root / "data.yaml", "w", encoding="utf-8") as f:
        yaml.safe_dump(
            data, f, sort_keys=False, allow_unicode=True
        )


# ============================================================
# 9. 데이터셋 전체 저장
# ============================================================

def build_dataset(root, splits, allow_lossy):
    manifest = {}

    for split, samples in splits.items():
        manifest[split] = []

        for sample in samples:
            sid = sample["id"]
            normal = sample["defect_type"] == "normal"

            rgb, bbox, seg, components = prepare_sample(
                sample, allow_lossy
            )

            # YOLO 비교 실험
            # 색 사진으로 보이지 않는 불량을 학습 라벨로 쓰면
            # 정상과 같은 모양을 불량으로 외우게 되므로 학습에서 제외
            rgb_visible = sample["gt"].get("rgb_visible", True)

            if split != "train" or rgb_visible:
                save_yolo(root / "yolo_detect", split, sid, rgb, bbox)
                save_yolo(root / "yolo_segment", split, sid, rgb, seg)

            # 정렬 전 부품 Segmentation 데이터
            save_yolo(
                root / "component_segment_raw",
                split, sid, rgb, components
            )

            # PatchCore: 정상 이미지만 학습
            if split == "train" and normal:
                copy_file(
                    rgb, root / "patchcore/train/good" / f"{sid}.png"
                )

            elif split == "val":
                category = "good" if normal else "defect"
                copy_file(
                    rgb, root / "patchcore/val" / category / f"{sid}.png"
                )

            elif split == "test":
                copy_file(rgb, root / "test" / f"{sid}.png")

            # Depth, Instance ID, Ground Truth 보존
            shutil.copytree(
                sample["folder"],
                root / "rgbd" / split / sid
            )

            manifest[split].append({
                "sample_id": sid,
                "defect_type": sample["defect_type"],
                "rgb_visible": sample["gt"].get("rgb_visible", True),
                "variant_id": sample["gt"]["variant_id"],
                "group_id": sample["group"],
                "source": str(sample["folder"]),
            })

        counts = Counter(s["defect_type"] for s in samples)
        print(f"[{split}] 총 {len(samples)}장: {dict(counts)}")

    for name, classes in (
        ("yolo_detect", config.YOLO_CLASSES),
        ("yolo_segment", config.YOLO_CLASSES),
        ("component_segment_raw", config.YOLO_COMPONENT_CLASSES),
    ):
        write_yaml(
            root / name,
            CFG["data_dir"] / name,
            classes,
        )

    save_json(root / "dataset_split.json", manifest)


# ============================================================
# 10. 메인 실행
# ============================================================

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--session", required=True)
    parser.add_argument("--check-only", action="store_true")
    parser.add_argument("--allow-single-normal", action="store_true")
    parser.add_argument("--allow-lossy-masks", action="store_true")
    args = parser.parse_args()

    session_dir = CFG["raw_dir"] / args.session
    samples = collect_samples(session_dir)

    # 소량 촬영 데이터 검증용
    if args.check_only:
        for sample in samples:
            prepare_sample(sample, args.allow_lossy_masks)

        print(f"데이터 형식 검증 완료: {len(samples)}장")
        return

    if CFG["roi"] is not None:
        raise ValueError("현재 코드는 ROI=None 기준입니다.")

    required = set(config.REPLICATOR_COUNTS)
    actual = {s["defect_type"] for s in samples}

    if required != actual:
        raise ValueError(f"불량 종류 확인 필요: {required - actual}")

    splits = split_samples(samples, args.allow_single_normal)

    destination = CFG["data_dir"]

    if destination.exists() and any(destination.iterdir()):
        raise FileExistsError(
            f"기존 데이터셋을 보호하기 위해 중단: {destination}"
        )

    destination.parent.mkdir(parents=True, exist_ok=True)

    # 변환 도중 실패해도 불완전한 데이터셋을 남기지 않는다.
    with tempfile.TemporaryDirectory(
        dir=destination.parent
    ) as temp_dir:
        staging = Path(temp_dir) / "dataset"
        staging.mkdir()

        build_dataset(
            staging, splits, args.allow_lossy_masks
        )

        if destination.exists():
            destination.rmdir()

        staging.rename(destination)

    print(f"\n데이터셋 생성 완료: {destination}")


if __name__ == "__main__":
    main()