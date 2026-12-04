"""zoom 데이터로 YOLO-seg(부품 분할) 와 PatchCore(정상만, 1 차 관문) 학습

  python train_zoom.py yolo      --data data_zoom --epochs 100
  python train_zoom.py patchcore --data data_zoom

YOLO-seg : yolo11n-seg 구조에 이 PC 에 있는 COCO 사전학습 yolo11n.pt 가중치를 옮겨 시작 (다운로드 없음).
           amp=False (AMP 점검이 yolo11n.pt 를 내려받으려 해서 끈다).
PatchCore: 비전 패키지 patchcore.py 의 백본(wide_resnet50_2 layer2+3)·coreset 을 그대로 쓴다 (파일은 고치지 않음).
           보드 영상(417×917)을 위·아래 두 타일로 나눠 타일마다 메모리 뱅크 → 224×224 로 줄여도 세부가 덜 뭉개진다.
           임계값 = 검증용 정상 사진 점수 최대값 × margin.
출력: models_zoom/yolo_seg/weights/best.pt, models_zoom/patchcore_tiles.pt
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
PKG = Path.home() / "vision/package/src/pcb_inspection_ros/pcb_inspection_ros"
COCO_YOLO11N = Path.home() / "Desktop/yolo_patch/pretrained/yolo11n.pt"


def train_yolo(args):
    from ultralytics import YOLO
    model = YOLO("yolo11n-seg.yaml").load(str(COCO_YOLO11N))
    model.train(data=str(Path(args.data) / "yolo/data.yaml"), imgsz=args.imgsz, epochs=args.epochs, batch=8,
                amp=False, workers=4, patience=40, project=str(HERE / "models_zoom"), name="yolo_seg",
                exist_ok=True, seed=0, verbose=False)


# ---------------- PatchCore (타일) ----------------
def tiles(rgb_b, n=2):
    h = rgb_b.shape[0]
    step = h // n
    return [rgb_b[i * step:(i + 1) * step if i < n - 1 else h] for i in range(n)]


class TilePatchCore:
    """보드 영상을 n 타일로 나눠 타일마다 PatchCore 메모리 뱅크"""

    def __init__(self, device=None, n_tiles=2):
        if str(PKG) not in sys.path:
            sys.path.insert(0, str(PKG))
        import torch
        from torchvision import transforms
        import config as pc_config
        import patchcore as pc_module
        self.torch, self.cfg, self.n = torch, pc_config, n_tiles
        self.pc = pc_module.PatchCore(device=device)
        self.tf = transforms.Compose([transforms.ToPILImage(), transforms.Resize((224, 224)), transforms.ToTensor(),
                                      transforms.Normalize([0.485, 0.456, 0.406], [0.229, 0.224, 0.225])])
        self.banks, self.threshold = None, None

    def _feats(self, imgs):
        with self.torch.no_grad():
            return self.pc._extract(self.torch.stack([self.tf(np.ascontiguousarray(im)) for im in imgs]))

    def fit(self, rgbs):
        self.banks = []
        for t in range(self.n):
            f = self._feats([tiles(r, self.n)[t] for r in rgbs])
            self.banks.append(self.pc._coreset(f.reshape(-1, f.shape[-1]), self.cfg.PC_CORESET_RATIO))
        return self

    def score(self, rgb_b):
        """→ (이미지 점수 = 타일 점수 최대, [타일 점수], [타일 이상 지도 (h, w)])"""
        torch = self.torch
        out, maps = [], []
        hw = self.pc.feature_hw
        for t, tile in enumerate(tiles(rgb_b, self.n)):
            emb = self._feats([tile])[0]
            with torch.no_grad():
                d = torch.cat([torch.cdist(c, self.banks[t]).topk(self.cfg.PC_NUM_NEIGHBORS, largest=False).values.mean(1)
                               for c in torch.split(emb, 1024)])
            out.append(float(d.max()))
            maps.append(d.reshape(hw).cpu().numpy())
        return max(out), out, maps

    def save(self, path):
        self.torch.save({"banks": [b.cpu() for b in self.banks], "threshold": self.threshold, "n_tiles": self.n,
                         "feature_hw": self.pc.feature_hw}, path)

    def load(self, path):
        ck = self.torch.load(path, map_location="cpu", weights_only=False)
        self.banks = [b.to(self.pc.device) for b in ck["banks"]]
        self.threshold, self.n = ck["threshold"], ck["n_tiles"]
        self.pc.feature_hw = ck["feature_hw"]
        return self


def train_patchcore(args):
    data = Path(args.data)
    split = json.loads((data / "split.json").read_text())
    load = lambda key: np.load(data / "aligned" / f"{key}.npz")["rgb_b"]
    train = [load(k) for k in split["normals"]["train"]]
    val = [load(k) for k in split["normals"]["val"]]
    pc = TilePatchCore().fit(train)
    val_scores = [pc.score(r)[0] for r in val]
    pc.threshold = max(val_scores) * args.margin
    out = HERE / "models_zoom"
    out.mkdir(exist_ok=True)
    pc.save(out / "patchcore_tiles.pt")
    print(f"PatchCore: 정상 학습 {len(train)} 장, 검증 정상 {len(val)} 장 점수 {np.round(val_scores, 3).tolist()}")
    print(f"임계값 = {max(val_scores):.3f} × {args.margin} = {pc.threshold:.3f}  → {out / 'patchcore_tiles.pt'}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=["yolo", "patchcore"])
    ap.add_argument("--data", default=str(HERE / "data_zoom"))
    ap.add_argument("--epochs", type=int, default=100)
    ap.add_argument("--imgsz", type=int, default=960)
    ap.add_argument("--margin", type=float, default=1.1)
    a = ap.parse_args()
    train_yolo(a) if a.what == "yolo" else train_patchcore(a)
