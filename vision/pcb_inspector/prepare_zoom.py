"""SDG zoom 샘플 → 보드 정렬 데이터셋 (YOLO-seg 라벨, 정상 높이 지도, 슬롯 표, PatchCore 정상 목록)

  python prepare_zoom.py --train <SDG 학습 폴더> --test <SDG 시험 폴더> --out data_zoom

출력 (out/):
  aligned/{train,test}/<id>.npz   rgb_b, H_b, inst_b (보드 좌표계, 0.06 mm/px, 417×917)
  yolo/images|labels/{train,val,test}/<id>.png|txt   YOLO-seg 다각형 라벨 (클래스: zoom_common.CLASSES)
  yolo/data.yaml
  golden.npz      H_golden (정상 학습 샘플 높이 중앙값), board_mask, golden_gray
  slot_table.json 부품별 중심(px, mm)·각도·크기·윗면 높이 (정상 학습 샘플 중앙값)
  split.json      학습/검증/시험 id, 정상 목록, 정렬 정보
"""
import argparse
import json
import random
from pathlib import Path

import cv2
import numpy as np

import zoom_common as zc


def polygons(mask, min_area=20):
    cnts, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cnts = [c for c in cnts if cv2.contourArea(c) >= min_area]
    if not cnts:
        return []
    c = max(cnts, key=cv2.contourArea)                       # 부품 하나 = 다각형 하나 (가장 큰 덩어리)
    c = cv2.approxPolyDP(c, 1.0, True).reshape(-1, 2)
    return [c] if len(c) >= 3 else []


def mask_geom(mask):
    ys, xs = np.nonzero(mask)
    if len(xs) < 10:
        return None
    (cx, cy), (w, h), ang = cv2.minAreaRect(np.column_stack([xs, ys]).astype(np.float32))
    return {"cx": float(xs.mean()), "cy": float(ys.mean()), "angle": float(ang), "w": float(w), "h": float(h),
            "area": int(len(xs))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--train", required=True)
    ap.add_argument("--test", required=True)
    ap.add_argument("--out", default="data_zoom")
    ap.add_argument("--val-ratio", type=float, default=0.15)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()
    out = Path(args.out)
    src = {"train": sorted(Path(args.train).glob("0*")), "test": sorted(Path(args.test).glob("0*"))}

    # 1) 정상 학습 샘플 하나로 템플릿(golden_gray) → 모든 샘플을 같은 기준으로 정렬
    first_normal = next(d for d in src["train"] if json.loads((d / "gt.json").read_text())["kind"] == "normal")
    rgb, depth, gt, _, _ = zc.load_sample(first_normal)
    golden_gray = cv2.cvtColor(zc.align_sample(rgb, depth, gt["camera"]["K"])["rgb_b"], cv2.COLOR_RGB2GRAY)

    rng = random.Random(args.seed)
    ids_train = [d.name for d in src["train"]]
    rng.shuffle(ids_train)
    n_val = max(1, int(len(ids_train) * args.val_ratio))
    split_of = {i: "val" for i in ids_train[:n_val]}
    split_of.update({i: "train" for i in ids_train[n_val:]})

    info, normals = {}, {"train": [], "val": [], "test": []}
    H_normals, geoms = [], {c: [] for c in zc.CLASSES[1:]}
    foot = {c: np.zeros((zc.B_H, zc.B_W), np.float32) for c in zc.CLASSES[1:]}   # 부품 자리 빈도 (정상 학습)
    for part, dirs in src.items():
        (out / "aligned" / part).mkdir(parents=True, exist_ok=True)
        for d in dirs:
            rgb, depth, gt, inst, imap = zc.load_sample(d)
            a = zc.align_sample(rgb, depth, gt["camera"]["K"], golden_gray=golden_gray, inst=inst)
            split = split_of.get(d.name, "test") if part == "train" else "test"
            key = f"{part}/{d.name}"
            np.savez_compressed(out / "aligned" / part / f"{d.name}.npz", rgb_b=a["rgb_b"], H_b=a["H_b"],
                                inst_b=a["inst_b"])
            masks = zc.class_masks(a["inst_b"], imap)
            img_dir, lab_dir = out / "yolo/images" / split, out / "yolo/labels" / split
            img_dir.mkdir(parents=True, exist_ok=True)
            lab_dir.mkdir(parents=True, exist_ok=True)
            name = f"{part}_{d.name}"
            cv2.imwrite(str(img_dir / f"{name}.png"), a["rgb_b"][:, :, ::-1])
            lines = []
            for ci, c in enumerate(zc.CLASSES):
                for poly in polygons(masks[c]):
                    xy = (poly / np.array([zc.B_W, zc.B_H])).ravel()
                    lines.append(f"{ci} " + " ".join(f"{v:.5f}" for v in xy))
            (lab_dir / f"{name}.txt").write_text("\n".join(lines) + "\n")
            info[key] = {"split": split, "kind": gt["kind"], "align": a["info"]}
            if gt["kind"] == "normal":
                normals[split].append(key)
                if split == "train":
                    H_normals.append(a["H_b"])
                    for c in zc.CLASSES[1:]:
                        foot[c] += masks[c]
                        g = mask_geom(masks[c])
                        if g:
                            v = a["H_b"][masks[c] & np.isfinite(a["H_b"])]
                            g["top_mm"] = float(np.quantile(v, 0.9)) if v.size else None
                            geoms[c].append(g)
            print(f"{key}: {split:5s} {gt['kind']:9s} 각도 {a['info']['angle_deg']:+.2f}° 보정 {a['info']['refine']}")

    Hs = np.stack(H_normals)
    H_golden = np.nanmedian(Hs, axis=0)
    board_mask = np.mean(np.isfinite(Hs), axis=0) > 0.5
    # 슬롯 발자국: 정상 학습 사진의 절반 이상에서 그 부품이던 픽셀 (minAreaRect 의 w/h 는 각도에 따라 뒤바뀌어 쓰지 않는다)
    slot_masks = np.stack([foot[c] / len(H_normals) >= 0.5 for c in zc.CLASSES[1:]])
    np.savez_compressed(out / "golden.npz", H_golden=H_golden.astype(np.float32), board_mask=board_mask,
                        golden_gray=golden_gray, slot_masks=slot_masks, slot_names=np.array(zc.CLASSES[1:]))
    slots = {}
    for c, gs in geoms.items():
        if not gs:
            continue
        med = {k: float(np.median([g[k] for g in gs if g.get(k) is not None])) for k in ("cx", "cy", "angle", "w", "h", "area", "top_mm")}
        med["cx_mm"], med["cy_mm"] = med["cx"] * zc.MM_PER_PX, med["cy"] * zc.MM_PER_PX
        med["n"] = len(gs)
        slots[c] = med
    (out / "slot_table.json").write_text(json.dumps(slots, ensure_ascii=False, indent=1))
    (out / "split.json").write_text(json.dumps({"normals": normals, "samples": info}, ensure_ascii=False, indent=1))
    (out / "yolo/data.yaml").write_text(
        f"path: {(out / 'yolo').resolve()}\ntrain: images/train\nval: images/val\ntest: images/test\n"
        f"names:\n" + "".join(f"  {i}: {c}\n" for i, c in enumerate(zc.CLASSES)))
    print(f"\n정상 학습 {len(H_normals)} 장으로 H_golden, 슬롯 표 {len(slots)} 개 → {out}")
    print({k: len(v) for k, v in normals.items()}, "정상 수 (train/val/test)")
    print({s: sum(1 for v in info.values() if v["split"] == s) for s in ("train", "val", "test")}, "샘플 수")


if __name__ == "__main__":
    main()
