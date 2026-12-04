"""AOI 사진 -> PatchCore (정상 / 불량) -> 불량이면 YOLO 로 종류 (assemble_error / break / missing)

흐름
    1. dataset    촬영 결과(RAW_DIR: aoi_panel_*.png / .json / .npy)를 학습 / 검증으로 나눈다 (패널 단위).
                  - PatchCore 용: 보드 한 장씩 잘라낸 사진 (crops/)
                  - YOLO 용: 불량 3 종만 라벨로 단 segmentation 데이터셋 (yolo_dataset/). 정상 보드는 배경
                    마스크는 깊이 사진에서 '패널 윗면 높이에 있는 픽셀' 로 만든다 (깨져 나간 부분은 저절로 빠진다)
    2. patchcore  학습 쪽 정상 보드로 메모리 뱅크를 만든다 (wide_resnet50_2 의 layer2 + layer3 특징, coreset).
                  정상 보드 일부는 뱅크에 넣지 않고 남겨서, 그 점수로 임계값을 정한다 (PATCHCORE_THRESHOLD = None 일 때)
    3. yolo       불량 3 종으로 YOLO 를 학습한다
    4. evaluate   검증 패널의 보드마다: PatchCore 점수 > 임계값 이면 불량 -> YOLO 결과로 종류를 정한다.
                  최종 4 종(normal / assemble_error / break / missing) 정확도와 혼동 행렬을 남긴다
    inspect       (따로) 새로 찍은 폴더를 저장된 모델로 검사한다: INSPECT_DIR 을 정하고 STEPS = ["inspect"]

실행 (이 폴더에서, ultralytics 가상환경의 python):
    ~/aoi_train_venv/bin/python vision_patch_yolo.py                  # STEPS 에 적힌 단계를 차례로
    ~/aoi_train_venv/bin/python vision_patch_yolo.py patchcore evaluate   # 고른 단계만 (명령줄이 STEPS 보다 먼저)

결과 (SAVE_DIR):
    crops/{train,val}/<라벨>/*.png        보드 한 장씩
    yolo_dataset/                          YOLO 데이터셋 (data.yaml)
    patchcore/patchcore.pt                 메모리 뱅크 + 임계값 + 설정
    patchcore/scores_*.csv, score_hist.png 점수
    yolo/<YOLO_RUN_NAME>/weights/best.pt   YOLO 모델
    evaluate/result.csv, summary.json, images/   보드별 판정, 정확도, 판정을 그린 사진
"""

import csv
import json
import random
import shutil
import sys
import time
from collections import Counter
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn.functional as F

HERE = Path(__file__).resolve().parent

# ============================================================
# 사용자 설정 (여기만 고치면 된다)
# ============================================================
RAW_DIR = HERE / "out_pictur" / "20261201" / "raw_replicator"          # 촬영 결과 (aoi_replicator.py: Replicator, 위치 / 조명 흔들기)
SAVE_DIR = HERE / "out_pictur" / "20261201" / "vision_patch_yolo_replicator"   # 모든 결과를 여기에
# 벨트 라인으로 찍은 사진(흔들기 없음)으로 하려면:
#   RAW_DIR = HERE / "out_pictur" / "20261201" / "raw"   (run_scene_v4.py --aoi-only --random --save-images)
#   SAVE_DIR = HERE / "out_pictur" / "20261201" / "vision_patch_yolo"
STEPS = ["dataset", "patchcore", "yolo", "evaluate"]         # 할 단계 ("inspect" 는 따로)
INSPECT_DIR = None                                           # "inspect" 단계: 검사할 폴더 (png + json). 예: HERE / "out_pictur" / "20261202" / "raw"

VAL_RATIO = 0.2                  # 검증으로 뺄 패널 비율 (make_yolo_seg.py 와 같은 SEED 면 같은 패널이 검증이 된다)
SEED = 0
DEVICE = "cuda:0" if torch.cuda.is_available() else "cpu"

# 보드 잘라내기
CROP_PAD = 4                     # 상자 바깥으로 더 넣는 픽셀
BOARD_BAND_MM = 2.5              # 마스크: 패널 윗면에서 이만큼 아래까지를 보드로 본다

# PatchCore
PATCHCORE_BACKBONE = "wide_resnet50_2"     # torchvision 모델 이름 (ImageNet 가중치)
PATCHCORE_WEIGHTS = "IMAGENET1K_V1"        # 백본 가중치 판 (V1 = PatchCore 논문, 예전 patchcore_pcb.pt 와 같은 판)
PATCHCORE_LAYERS = ("layer2", "layer3")
PATCHCORE_INPUT_HW = (320, 128)  # 보드 사진을 이 크기(세로, 가로)로 바꿔 넣는다 (보드 비율 51 : 21 에 맞춤)
PATCHCORE_MAX_BANK_IMAGES = 300  # 메모리 뱅크에 쓰는 정상 보드 수 (많을수록 정확하지만 느리다)
PATCHCORE_CALIB_RATIO = 0.2      # 학습 쪽 정상 보드 가운데 임계값을 정하려고 남겨 두는 비율
PATCHCORE_CORESET_RATIO = 0.05   # 메모리 뱅크에 남기는 패치 비율
PATCHCORE_THRESHOLD = None       # 숫자로 정하면 그 값. None 이면 남겨 둔 정상 보드 점수로 자동
THRESHOLD_PERCENTILE = 99.0      # 자동: 남겨 둔 정상 보드 점수의 이 백분위수
THRESHOLD_MARGIN = 1.05          # 자동: 위 값에 곱한다 (1 보다 크면 정상을 불량으로 덜 본다)

# YOLO (불량 3 종)
YOLO_CLASSES = ["assemble_error", "break", "missing"]
YOLO_EXCLUDE_BOARDS = ()         # 보드 이름에 이 글자가 들어가면 YOLO 라벨을 달지 않고 배경으로 둔다. 예: ("Minor",)
                                 #   미세 불량(BreakMinor, AssembleErrorMinor)은 사진으로는 정상과 같아서, 불량으로 가르치면
                                 #   YOLO 가 정상 보드에도 불량이라고 답하는 버릇이 생겼다 (2026-12-01, 새 사진 시험의 정상 오판 5 개)
YOLO_MODEL = "yolov8m-seg.pt"    # 시작 가중치 (처음에 한 번 내려받는다). 처음부터 학습하려면 "yolov8n-seg.yaml"
YOLO_IMGSZ = 640
YOLO_RECT = True                 # True: 640 x 480 그대로 학습 (대신 순서 섞기 / mosaic 이 꺼진다). False: 640 x 640
YOLO_BATCH = 4
YOLO_EPOCHS = 100
YOLO_PATIENCE = 0                # 0 = 조기 종료 없음
YOLO_WORKERS = 4
YOLO_RUN_NAME = "yolov8m_seg_640x480_b4_e100"
YOLO_CONF = 0.25                 # 검사할 때 이보다 낮은 YOLO 결과는 버린다
YOLO_MATCH_IOU = 0.3             # YOLO 결과와 보드 상자가 이만큼 겹쳐야 그 보드의 결과로 본다

# 라벨 (촬영 json 의 label 번호 = smt_dims.LABEL_OF_BOARD_PREFIX)
LABEL_NAMES = {0: "normal", 1: "break", 2: "missing", 3: "assemble_error"}
SAVE_EVAL_IMAGES = 12            # 판정을 그린 검증 사진 몇 장


def log(msg):
    print(f"[vision] {msg}", flush=True)


# ============================================================
# 1. 데이터
# ============================================================
def panels(folder):
    """폴더의 촬영 결과 [(json 경로, info dict)]"""
    items = sorted(Path(folder).glob("aoi_panel_*.json"))
    return [(p, json.loads(p.read_text())) for p in items]


def split_panels(items):
    """패널 단위로 학습 / 검증 나누기 (make_yolo_seg.py 와 같은 방법)"""
    order = [p.name for p, _ in items]
    random.Random(SEED).shuffle(order)
    n_val = max(1, int(round(len(order) * VAL_RATIO)))
    val = set(order[:n_val])
    return {p.name: ("val" if p.name in val else "train") for p, _ in items}


def board_box(u, w, h, pad=0):
    x0, y0, x1, y1 = u["bbox_px"]
    return (max(int(np.floor(x0)) - pad, 0), max(int(np.floor(y0)) - pad, 0),
            min(int(np.ceil(x1)) + pad, w), min(int(np.ceil(y1)) + pad, h))


def board_mask_polygon(depth, info, u):
    """깊이에서 보드 윤곽 다각형 (픽셀 Nx2). 없으면 None"""
    h, w = depth.shape
    top = float(info["camera"]["to_panel_top_m"])
    board = ((depth > 0) & (depth < top + BOARD_BAND_MM / 1000.0)).astype(np.uint8)
    board = cv2.morphologyEx(board, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
    x0, y0, x1, y1 = board_box(u, w, h, pad=1)
    sub = np.zeros_like(board)
    sub[y0:y1, x0:x1] = board[y0:y1, x0:x1]
    contours, _ = cv2.findContours(sub, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    poly = cv2.approxPolyDP(max(contours, key=cv2.contourArea), 0.7, True).reshape(-1, 2)
    return poly if len(poly) >= 3 else None


def step_dataset():
    items = panels(RAW_DIR)
    if not items:
        sys.exit(f"촬영 결과가 없습니다: {RAW_DIR}")
    split = split_panels(items)
    crops_dir, yolo_dir = SAVE_DIR / "crops", SAVE_DIR / "yolo_dataset"
    for d in (crops_dir, yolo_dir):
        if d.exists():
            shutil.rmtree(d)
    for s in ("train", "val"):
        for name in LABEL_NAMES.values():
            (crops_dir / s / name).mkdir(parents=True, exist_ok=True)
        (yolo_dir / "images" / s).mkdir(parents=True, exist_ok=True)
        (yolo_dir / "labels" / s).mkdir(parents=True, exist_ok=True)
    counts = {"crops": Counter(), "yolo": Counter()}
    rows = []
    for js, info in items:
        s = split[js.name]
        img = cv2.imread(str(RAW_DIR / info["image"]))
        h, w = img.shape[:2]
        depth = np.load(RAW_DIR / info["depth"]) if info.get("depth") else None
        lines = []
        for u in info["units"]:
            name = LABEL_NAMES[int(u["label"])]
            x0, y0, x1, y1 = board_box(u, w, h, pad=CROP_PAD)
            crop_file = crops_dir / s / name / f"{js.stem}_u{u['unit']}.png"
            cv2.imwrite(str(crop_file), img[y0:y1, x0:x1])
            rows.append(dict(split=s, crop=str(crop_file.relative_to(SAVE_DIR)), label=name, board=u["board"],
                             panel=js.stem, unit=u["unit"], bbox=list(board_box(u, w, h))))
            counts["crops"][f"{s}/{name}"] += 1
            if name == "normal":
                continue                                          # YOLO 는 불량 3 종만 (정상은 배경)
            if any(p in u["board"] for p in YOLO_EXCLUDE_BOARDS):
                counts["yolo"][f"{s}/제외(배경)"] += 1
                continue                                          # 겉보기가 정상과 같은 미세 불량: 라벨 없이 배경으로 둔다
            poly = board_mask_polygon(depth, info, u) if depth is not None else None
            if poly is None:                                      # 깊이가 없으면 상자를 다각형으로
                bx0, by0, bx1, by1 = board_box(u, w, h)
                poly = np.array([[bx0, by0], [bx1, by0], [bx1, by1], [bx0, by1]])
            cls = YOLO_CLASSES.index(name)
            lines.append(str(cls) + " " + " ".join(f"{x / w:.6f} {y / h:.6f}" for x, y in poly))
            counts["yolo"][f"{s}/{name}"] += 1
        shutil.copy(RAW_DIR / info["image"], yolo_dir / "images" / s / info["image"])
        (yolo_dir / "labels" / s / f"{Path(info['image']).stem}.txt").write_text("\n".join(lines) + ("\n" if lines else ""))
    (yolo_dir / "data.yaml").write_text(f"path: {yolo_dir.resolve()}\ntrain: images/train\nval: images/val\nnames:\n"
                                        + "".join(f"  {i}: {n}\n" for i, n in enumerate(YOLO_CLASSES)))
    with open(SAVE_DIR / "crops.csv", "w", newline="") as fp:
        wr = csv.DictWriter(fp, fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)
    log(f"데이터: 패널 {len(items)} 장 (학습 {sum(v == 'train' for v in split.values())} / 검증 {sum(v == 'val' for v in split.values())})")
    log("  보드 사진: " + ", ".join(f"{k} {v}" for k, v in sorted(counts["crops"].items())))
    log("  YOLO 라벨: " + ", ".join(f"{k} {v}" for k, v in sorted(counts["yolo"].items())))


def crop_rows(split=None, label=None):
    with open(SAVE_DIR / "crops.csv") as fp:
        rows = list(csv.DictReader(fp))
    return [r for r in rows if (split is None or r["split"] == split) and (label is None or r["label"] == label)]


# ============================================================
# 2. PatchCore
# ============================================================
class PatchCore:
    def __init__(self):
        import torchvision

        weights = torchvision.models.get_model_weights(PATCHCORE_BACKBONE)[PATCHCORE_WEIGHTS]
        net = torchvision.models.get_model(PATCHCORE_BACKBONE, weights=weights)
        self.net = net.eval().to(DEVICE)
        self.feats = {}
        for name in PATCHCORE_LAYERS:
            getattr(self.net, name).register_forward_hook(lambda m, i, o, name=name: self.feats.__setitem__(name, o))
        self.mean = torch.tensor([0.485, 0.456, 0.406], device=DEVICE).view(1, 3, 1, 1)
        self.std = torch.tensor([0.229, 0.224, 0.225], device=DEVICE).view(1, 3, 1, 1)
        self.bank = None
        self.threshold = None

    def _tensor(self, bgr_list):
        x = [cv2.resize(cv2.cvtColor(b, cv2.COLOR_BGR2RGB), PATCHCORE_INPUT_HW[::-1], interpolation=cv2.INTER_AREA) for b in bgr_list]
        x = torch.from_numpy(np.stack(x)).to(DEVICE).permute(0, 3, 1, 2).float() / 255.0
        return (x - self.mean) / self.std

    @torch.no_grad()
    def features(self, bgr_list):
        """보드 사진들 -> (N, 패치 수, 특징). layer 마다 3x3 평균, 작은 쪽을 큰 쪽 크기로 늘려 붙인다"""
        self.feats.clear()
        self.net(self._tensor(bgr_list))
        maps = [F.avg_pool2d(self.feats[n], 3, 1, 1) for n in PATCHCORE_LAYERS]
        size = maps[0].shape[-2:]
        maps = [m if m.shape[-2:] == size else F.interpolate(m, size=size, mode="bilinear", align_corners=False) for m in maps]
        f = torch.cat(maps, 1)
        self.feature_hw = tuple(size)
        return f.permute(0, 2, 3, 1).reshape(f.shape[0], -1, f.shape[1])

    @staticmethod
    def coreset(feats, n, proj_dim=128):
        """greedy coreset: 서로 멀리 떨어진 패치 n 개 (임의 투영으로 거리 계산을 줄인다)"""
        g = torch.Generator(device=feats.device).manual_seed(SEED)
        proj = torch.randn(feats.shape[1], proj_dim, device=feats.device, generator=g) / proj_dim ** 0.5
        z = feats @ proj
        idx = [int(torch.randint(len(z), (1,), device=feats.device, generator=g))]
        mind = torch.cdist(z, z[idx[-1]:idx[-1] + 1]).squeeze(1)
        for _ in range(n - 1):
            i = int(torch.argmax(mind))
            idx.append(i)
            mind = torch.minimum(mind, torch.cdist(z, z[i:i + 1]).squeeze(1))
        return feats[idx]

    def fit(self, bgr_list, batch=32):
        parts = [self.features(bgr_list[i:i + batch]) for i in range(0, len(bgr_list), batch)]
        feats = torch.cat([p.reshape(-1, p.shape[-1]) for p in parts])
        n = max(1, int(len(feats) * PATCHCORE_CORESET_RATIO))
        log(f"PatchCore: 정상 보드 {len(bgr_list)} 장, 패치 {len(feats)} 개 (특징 {feats.shape[1]} 차원) -> 메모리 뱅크 {n} 개 (coreset {PATCHCORE_CORESET_RATIO:.0%})")
        self.bank = self.coreset(feats, n)

    @torch.no_grad()
    def score(self, bgr_list, batch=32):
        """보드마다 이상 점수 (패치마다 메모리 뱅크에서 가장 가까운 거리, 그 가운데 가장 큰 값)와 이상 지도"""
        scores, maps = [], []
        for i in range(0, len(bgr_list), batch):
            f = self.features(bgr_list[i:i + batch])
            d = torch.stack([torch.cdist(x, self.bank).min(1).values for x in f])
            scores += d.max(1).values.tolist()
            maps += [m.view(self.feature_hw).cpu().numpy() for m in d]
        return np.array(scores), maps

    def save(self, path):
        path.parent.mkdir(parents=True, exist_ok=True)
        torch.save(dict(memory_bank=self.bank.cpu(), threshold=float(self.threshold), feature_hw=tuple(self.feature_hw),
                        backbone=PATCHCORE_BACKBONE, weights=PATCHCORE_WEIGHTS, layers=list(PATCHCORE_LAYERS), input_hw=list(PATCHCORE_INPUT_HW),
                        crop_pad=CROP_PAD), path)

    def load(self, path):
        d = torch.load(path, map_location=DEVICE, weights_only=True)
        if d["backbone"] != PATCHCORE_BACKBONE or d.get("weights") != PATCHCORE_WEIGHTS or tuple(d["input_hw"]) != tuple(PATCHCORE_INPUT_HW) or list(d["layers"]) != list(PATCHCORE_LAYERS):
            sys.exit(f"{path} 은 다른 설정으로 만든 것입니다 ({d['backbone']}, {d['layers']}, {d['input_hw']}). patchcore 단계를 다시 돌리세요")
        self.bank, self.feature_hw = d["memory_bank"].to(DEVICE), tuple(d["feature_hw"])
        self.threshold = d["threshold"] if PATCHCORE_THRESHOLD is None else float(PATCHCORE_THRESHOLD)
        return self


def read_crops(rows):
    return [cv2.imread(str(SAVE_DIR / r["crop"])) for r in rows]


def auroc(normal_scores, defect_scores):
    """정상보다 불량 점수가 클 확률 (같으면 반)"""
    a, b = np.asarray(normal_scores), np.asarray(defect_scores)
    if len(a) == 0 or len(b) == 0:
        return float("nan")
    return float(((b[:, None] > a[None, :]).sum() + 0.5 * (b[:, None] == a[None, :]).sum()) / (len(a) * len(b)))


def step_patchcore():
    normals = crop_rows("train", "normal")
    random.Random(SEED).shuffle(normals)
    n_cal = max(1, int(round(len(normals) * PATCHCORE_CALIB_RATIO)))
    calib, bank_rows = normals[:n_cal], normals[n_cal:][:PATCHCORE_MAX_BANK_IMAGES]
    pc = PatchCore()
    t0 = time.time()
    pc.fit(read_crops(bank_rows))
    cal_scores, _ = pc.score(read_crops(calib))
    if PATCHCORE_THRESHOLD is None:
        pc.threshold = float(np.percentile(cal_scores, THRESHOLD_PERCENTILE) * THRESHOLD_MARGIN)
        how = f"남겨 둔 정상 보드 {len(calib)} 장 점수의 {THRESHOLD_PERCENTILE:g} 백분위 x {THRESHOLD_MARGIN}"
    else:
        pc.threshold = float(PATCHCORE_THRESHOLD)
        how = "PATCHCORE_THRESHOLD 값"
    pc.save(SAVE_DIR / "patchcore" / "patchcore.pt")
    log(f"PatchCore 임계값 {pc.threshold:.4f} ({how}), {time.time() - t0:.0f} 초")
    # 검증 보드 점수 (확인용)
    val = crop_rows("val")
    scores, _ = pc.score(read_crops(val))
    with open(SAVE_DIR / "patchcore" / "scores_val.csv", "w", newline="") as fp:
        wr = csv.writer(fp)
        wr.writerow(["crop", "label", "board", "score", "defect_pred"])
        for r, s in zip(val, scores):
            wr.writerow([r["crop"], r["label"], r["board"], f"{s:.5f}", int(s > pc.threshold)])
    nrm = [s for r, s in zip(val, scores) if r["label"] == "normal"]
    dft = [s for r, s in zip(val, scores) if r["label"] != "normal"]
    tp, fn = sum(s > pc.threshold for s in dft), sum(s <= pc.threshold for s in dft)
    fp_, tn = sum(s > pc.threshold for s in nrm), sum(s <= pc.threshold for s in nrm)
    log(f"PatchCore 검증: AUROC {auroc(nrm, dft):.4f}, 불량을 불량으로 {tp}/{tp + fn}, 정상을 정상으로 {tn}/{tn + fp_}")
    for name in LABEL_NAMES.values():
        ss = [s for r, s in zip(val, scores) if r["label"] == name]
        if ss:
            log(f"  {name:15s} 점수 {min(ss):.3f} ~ {max(ss):.3f} (불량 판정 {sum(s > pc.threshold for s in ss)}/{len(ss)})")
    _score_hist(val, scores, pc.threshold, SAVE_DIR / "patchcore" / "score_hist.png")


def _score_hist(rows, scores, threshold, path):
    """점수 분포 그림 (라벨별 점 + 임계값 선)"""
    W, H, pad = 900, 300, 40
    img = np.full((H, W, 3), 255, np.uint8)
    lo, hi = float(min(scores.min(), threshold)), float(max(scores.max(), threshold))
    xs = lambda v: int(pad + (v - lo) / max(hi - lo, 1e-9) * (W - 2 * pad))
    colors = {"normal": (0, 160, 0), "break": (0, 0, 220), "missing": (0, 170, 230), "assemble_error": (220, 120, 0)}
    rows_y = {n: 60 + 50 * i for i, n in enumerate(colors)}
    for r, s in zip(rows, scores):
        y = rows_y[r["label"]] + random.Random(hash(r["crop"])).randint(-12, 12)
        cv2.circle(img, (xs(s), y), 3, colors[r["label"]], -1)
    for n, y in rows_y.items():
        cv2.putText(img, n, (5, y - 16), cv2.FONT_HERSHEY_SIMPLEX, 0.4, colors[n], 1)
    cv2.line(img, (xs(threshold), 30), (xs(threshold), H - 30), (0, 0, 0), 1)
    cv2.putText(img, f"threshold {threshold:.3f}", (xs(threshold) + 4, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
    cv2.putText(img, f"{lo:.2f}", (pad - 20, H - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
    cv2.putText(img, f"{hi:.2f}", (W - pad - 20, H - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
    cv2.imwrite(str(path), img)


# ============================================================
# 3. YOLO
# ============================================================
def step_yolo():
    from ultralytics import YOLO

    data = SAVE_DIR / "yolo_dataset" / "data.yaml"
    if not data.is_file():
        sys.exit(f"{data} 가 없습니다. dataset 단계를 먼저 돌리세요")
    model = YOLO(YOLO_MODEL)
    model.train(data=str(data), imgsz=YOLO_IMGSZ, rect=YOLO_RECT, batch=YOLO_BATCH, epochs=YOLO_EPOCHS, patience=YOLO_PATIENCE,
                device=DEVICE.replace("cuda:", "") if DEVICE.startswith("cuda") else "cpu", workers=YOLO_WORKERS, seed=SEED,
                project=str(SAVE_DIR / "yolo"), name=YOLO_RUN_NAME, exist_ok=True)
    log(f"YOLO 학습 끝: {yolo_weights()}")


def yolo_weights():
    return SAVE_DIR / "yolo" / YOLO_RUN_NAME / "weights" / "best.pt"


# ============================================================
# 4. 판정 (PatchCore -> YOLO)
# ============================================================
def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    return inter / max((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter, 1e-9)


class Inspector:
    """저장된 PatchCore + YOLO 로 패널 사진 한 장의 보드들을 판정한다"""

    def __init__(self):
        from ultralytics import YOLO

        pt = SAVE_DIR / "patchcore" / "patchcore.pt"
        if not pt.is_file():
            sys.exit(f"{pt} 가 없습니다. patchcore 단계를 먼저 돌리세요")
        if not yolo_weights().is_file():
            sys.exit(f"{yolo_weights()} 가 없습니다. yolo 단계를 먼저 돌리세요")
        self.pc = PatchCore().load(pt)
        self.yolo = YOLO(str(yolo_weights()))
        log(f"검사 모델: PatchCore 임계값 {self.pc.threshold:.4f}, YOLO {yolo_weights()}")

    def inspect(self, img, boxes):
        """img: BGR 사진, boxes: 보드 상자 [(x0, y0, x1, y1)]. 결과: 보드마다 dict(pred, score, yolo_conf)"""
        h, w = img.shape[:2]
        crops = []
        for x0, y0, x1, y1 in boxes:
            x0, y0, x1, y1 = max(x0 - CROP_PAD, 0), max(y0 - CROP_PAD, 0), min(x1 + CROP_PAD, w), min(y1 + CROP_PAD, h)
            crops.append(img[y0:y1, x0:x1])
        scores, _ = self.pc.score(crops)
        out = [dict(pred="normal", score=float(s), yolo_conf=None) for s in scores]
        flagged = [i for i, s in enumerate(scores) if s > self.pc.threshold]
        if flagged:
            r = self.yolo.predict(img, imgsz=YOLO_IMGSZ, conf=YOLO_CONF, device=DEVICE.replace("cuda:", "") if DEVICE.startswith("cuda") else "cpu",
                                  verbose=False)[0]
            dets = [(b.tolist(), int(c), float(p)) for b, c, p in zip(r.boxes.xyxy.cpu(), r.boxes.cls.cpu(), r.boxes.conf.cpu())]
            for i in flagged:
                best = max(((d, iou(d[0], boxes[i])) for d in dets), key=lambda t: (t[1] >= YOLO_MATCH_IOU, t[0][2]), default=None)
                if best is not None and best[1] >= YOLO_MATCH_IOU:
                    out[i]["pred"], out[i]["yolo_conf"] = YOLO_CLASSES[best[0][1]], best[0][2]
                else:
                    out[i]["pred"] = "defect_unknown"           # PatchCore 는 불량, YOLO 는 못 찾음
        return out


def draw(img, boxes, results, truth=None):
    colors = {"normal": (0, 200, 0), "break": (0, 0, 255), "missing": (0, 200, 255), "assemble_error": (255, 140, 0), "defect_unknown": (255, 0, 255)}
    img = img.copy()
    for k, (b, r) in enumerate(zip(boxes, results)):
        c = colors[r["pred"]]
        cv2.rectangle(img, (b[0], b[1]), (b[2], b[3]), c, 1)
        text = f"{r['pred'][:6]} {r['score']:.2f}"
        if truth is not None and truth[k] != r["pred"]:
            text += f" (gt {truth[k][:6]})"
            cv2.rectangle(img, (b[0] - 2, b[1] - 2), (b[2] + 2, b[3] + 2), (0, 0, 255), 1)
        cv2.putText(img, text, (b[0], max(b[1] - 3, 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.28, c, 1)
    return img


def prf(tp, fp, fn):
    """precision, recall, F1 (분모가 0 이면 0)"""
    p = tp / (tp + fp) if tp + fp else 0.0
    r = tp / (tp + fn) if tp + fn else 0.0
    return p, r, (2 * p * r / (p + r) if p + r else 0.0)


def metrics(rows):
    """보드별 (정답, 판정) -> 클래스별 P / R / F1, macro / weighted F1, 1 단계(정상 대 불량) / 2 단계(불량 종류) 지표"""
    classes = list(LABEL_NAMES.values())
    per = {}
    for c in classes:
        tp = sum(r["truth"] == c and r["pred"] == c for r in rows)
        fp = sum(r["truth"] != c and r["pred"] == c for r in rows)
        fn = sum(r["truth"] == c and r["pred"] != c for r in rows)
        p, rc, f = prf(tp, fp, fn)
        per[c] = dict(precision=p, recall=rc, f1=f, support=tp + fn)
    n = len(rows)
    out = dict(accuracy=sum(r["truth"] == r["pred"] for r in rows) / n, per_class=per,
               macro_f1=float(np.mean([per[c]["f1"] for c in classes])),
               weighted_f1=float(sum(per[c]["f1"] * per[c]["support"] for c in classes) / n))
    # 1 단계: PatchCore (불량 = positive)
    tp = sum(r["truth"] != "normal" and r["pred"] != "normal" for r in rows)
    fp = sum(r["truth"] == "normal" and r["pred"] != "normal" for r in rows)
    fn = sum(r["truth"] != "normal" and r["pred"] == "normal" for r in rows)
    p, rc, f = prf(tp, fp, fn)
    out["stage1_patchcore_defect"] = dict(precision=p, recall=rc, f1=f, tp=tp, fp=fp, fn=fn)
    # 2 단계: PatchCore 가 잡은 진짜 불량 가운데 YOLO 가 종류를 맞힌 비율
    caught = [r for r in rows if r["truth"] != "normal" and r["pred"] != "normal"]
    out["stage2_yolo_type_accuracy"] = dict(correct=sum(r["truth"] == r["pred"] for r in caught), caught=len(caught),
                                            accuracy=(sum(r["truth"] == r["pred"] for r in caught) / len(caught)) if caught else 0.0,
                                            unknown=sum(r["pred"] == "defect_unknown" for r in caught))
    return out


def yolo_train_metrics():
    """ultralytics 학습 기록(results.csv)의 마지막 epoch 와 mask mAP50-95 가 가장 좋은 epoch"""
    path = SAVE_DIR / "yolo" / YOLO_RUN_NAME / "results.csv"
    if not path.is_file():
        return None
    with open(path) as fp:
        rows = [{k.strip(): v for k, v in r.items()} for r in csv.DictReader(fp)]
    keys = ["metrics/precision(B)", "metrics/recall(B)", "metrics/mAP50(B)", "metrics/mAP50-95(B)",
            "metrics/precision(M)", "metrics/recall(M)", "metrics/mAP50(M)", "metrics/mAP50-95(M)"]
    pick = lambda r: {"epoch": int(float(r["epoch"])), **{k: float(r[k]) for k in keys if k in r}}
    best = max(rows, key=lambda r: float(r.get("metrics/mAP50-95(M)", r.get("metrics/mAP50-95(B)", 0))))
    return dict(last=pick(rows[-1]), best=pick(best))


def step_evaluate():
    insp = Inspector()
    items = panels(RAW_DIR)
    split = split_panels(items)
    items = [(p, i) for p, i in items if split[p.name] == "val"]
    out_dir = SAVE_DIR / "evaluate"
    if out_dir.exists():
        shutil.rmtree(out_dir)
    (out_dir / "images").mkdir(parents=True)
    names = ["normal"] + YOLO_CLASSES + ["defect_unknown"]
    cm = {t: Counter() for t in LABEL_NAMES.values()}
    rows, t0 = [], time.time()
    for k, (js, info) in enumerate(items):
        img = cv2.imread(str(RAW_DIR / info["image"]))
        h, w = img.shape[:2]
        boxes = [board_box(u, w, h) for u in info["units"]]
        truth = [LABEL_NAMES[int(u["label"])] for u in info["units"]]
        res = insp.inspect(img, boxes)
        for u, t, r in zip(info["units"], truth, res):
            cm[t][r["pred"]] += 1
            rows.append(dict(panel=js.stem, unit=u["unit"], board=u["board"], truth=t, pred=r["pred"], ok=int(t == r["pred"]),
                             patchcore_score=round(r["score"], 5), yolo_conf=None if r["yolo_conf"] is None else round(r["yolo_conf"], 4)))
        if k < SAVE_EVAL_IMAGES or any(t != r["pred"] for t, r in zip(truth, res)):
            cv2.imwrite(str(out_dir / "images" / f"{js.stem}.png"), draw(img, boxes, res, truth))
    sec = time.time() - t0
    with open(out_dir / "result.csv", "w", newline="") as fp:
        wr = csv.DictWriter(fp, fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)
    total = len(rows)
    correct = sum(r["ok"] for r in rows)
    defect_truth = [r for r in rows if r["truth"] != "normal"]
    m = metrics(rows)
    ym = yolo_train_metrics()
    summary = dict(panels=len(items), boards=total, accuracy=correct / total, metrics=m, yolo_train_metrics=ym,
                   normal_vs_defect=dict(
                       defect_caught=sum(r["pred"] != "normal" for r in defect_truth), defects=len(defect_truth),
                       normal_kept=sum(r["pred"] == "normal" for r in rows if r["truth"] == "normal"),
                       normals=sum(r["truth"] == "normal" for r in rows)),
                   confusion={t: dict(cm[t]) for t in cm}, threshold=insp.pc.threshold, seconds_per_panel=sec / max(len(items), 1),
                   settings=dict(PATCHCORE_BACKBONE=PATCHCORE_BACKBONE, PATCHCORE_INPUT_HW=PATCHCORE_INPUT_HW,
                                 PATCHCORE_CORESET_RATIO=PATCHCORE_CORESET_RATIO, PATCHCORE_THRESHOLD=PATCHCORE_THRESHOLD,
                                 THRESHOLD_PERCENTILE=THRESHOLD_PERCENTILE, THRESHOLD_MARGIN=THRESHOLD_MARGIN, YOLO_MODEL=YOLO_MODEL,
                                 YOLO_RUN_NAME=YOLO_RUN_NAME, YOLO_CONF=YOLO_CONF, YOLO_MATCH_IOU=YOLO_MATCH_IOU))
    (out_dir / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=1))
    log(f"판정 (검증 패널 {len(items)} 장, 보드 {total} 개): 정확도 {correct}/{total} = {correct / total:.1%}, 패널 한 장 {sec / max(len(items), 1) * 1000:.0f} ms")
    nd = summary["normal_vs_defect"]
    log(f"  불량을 불량으로 {nd['defect_caught']}/{nd['defects']}, 정상을 정상으로 {nd['normal_kept']}/{nd['normals']}")
    log("  혼동 행렬 (행 = 정답, 열 = 판정)")
    log("  " + " " * 16 + "".join(f"{n[:10]:>11s}" for n in names))
    for t in LABEL_NAMES.values():
        log(f"  {t:16s}" + "".join(f"{cm[t][n]:>11d}" for n in names))
    log("  클래스별 (최종 4 종 판정)")
    log(f"  {'':16s}{'precision':>11s}{'recall':>11s}{'F1':>11s}{'보드 수':>9s}")
    for c, v in m["per_class"].items():
        log(f"  {c:16s}{v['precision']:>11.3f}{v['recall']:>11.3f}{v['f1']:>11.3f}{v['support']:>11d}")
    log(f"  accuracy {m['accuracy']:.3f}, macro F1 {m['macro_f1']:.3f}, weighted F1 {m['weighted_f1']:.3f}")
    s1, s2 = m["stage1_patchcore_defect"], m["stage2_yolo_type_accuracy"]
    log(f"  1 단계 PatchCore (불량 찾기): precision {s1['precision']:.3f}, recall {s1['recall']:.3f}, F1 {s1['f1']:.3f}")
    log(f"  2 단계 YOLO (불량 종류): PatchCore 가 잡은 불량 {s2['caught']} 개 중 종류를 맞힘 {s2['correct']} ({s2['accuracy']:.1%}), YOLO 가 못 찾음 {s2['unknown']}")
    if ym:
        for k in ("last", "best"):
            v = ym[k]
            log(f"  YOLO 학습 기록 {'마지막' if k == 'last' else '최고'} epoch {v['epoch']}: "
                f"mask mAP50 {v.get('metrics/mAP50(M)', float('nan')):.3f}, mask mAP50-95 {v.get('metrics/mAP50-95(M)', float('nan')):.3f}, "
                f"box P {v.get('metrics/precision(B)', float('nan')):.3f} / R {v.get('metrics/recall(B)', float('nan')):.3f}")
    log(f"결과: {out_dir}")


def step_inspect():
    if INSPECT_DIR is None:
        sys.exit("INSPECT_DIR 을 정하세요 (검사할 촬영 폴더)")
    insp = Inspector()
    items = panels(INSPECT_DIR)
    out_dir = SAVE_DIR / "inspect" / Path(INSPECT_DIR).name
    (out_dir / "images").mkdir(parents=True, exist_ok=True)
    rows = []
    for js, info in items:
        img = cv2.imread(str(Path(INSPECT_DIR) / info["image"]))
        h, w = img.shape[:2]
        boxes = [board_box(u, w, h) for u in info["units"]]
        res = insp.inspect(img, boxes)
        cv2.imwrite(str(out_dir / "images" / f"{js.stem}.png"), draw(img, boxes, res))
        for u, r in zip(info["units"], res):
            rows.append(dict(panel=js.stem, unit=u["unit"], pred=r["pred"], patchcore_score=round(r["score"], 5), yolo_conf=r["yolo_conf"]))
    with open(out_dir / "result.csv", "w", newline="") as fp:
        wr = csv.DictWriter(fp, fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)
    log(f"검사 {len(items)} 장: " + ", ".join(f"{k} {v}" for k, v in Counter(r["pred"] for r in rows).items()) + f" -> {out_dir}")


STEP_FUNCS = {"dataset": step_dataset, "patchcore": step_patchcore, "yolo": step_yolo, "evaluate": step_evaluate, "inspect": step_inspect}

if __name__ == "__main__":
    steps = sys.argv[1:] or STEPS
    bad = [s for s in steps if s not in STEP_FUNCS]
    if bad:
        sys.exit(f"모르는 단계: {bad}. 쓸 수 있는 단계: {list(STEP_FUNCS)}")
    SAVE_DIR.mkdir(parents=True, exist_ok=True)
    log(f"촬영 폴더 {RAW_DIR}, 결과 폴더 {SAVE_DIR}, 단계 {steps}, 장치 {DEVICE}")
    for s in steps:
        t0 = time.time()
        log(f"===== {s} =====")
        STEP_FUNCS[s]()
        log(f"===== {s} 끝 ({time.time() - t0:.0f} 초) =====")
