# ============================================================
# TODO: 실제 환경 확정 후 확인할 항목
# 1. Pico W 전체 이미지 ROI 및 정렬 방식
# 2. 부품별 Slot Table과 정상 이미지 크롭 범위
# 3. 전체 및 부품별 PatchCore 임계값 설정
# 4. GPU 메모리 사용량 및 Coreset 학습 시간 확인
# 5. 부품별 이상 탐지 성능 및 처리 시간 비교
# 6. 정렬 이미지(417x917)를 256x256으로 비율 변경하여 입력함
#    (학습 / 추론 동일 전처리이므로 일치하지만 성능 영향 확인 필요)
# 7. 첫 실행 시 ImageNet 가중치 다운로드 필요 (오프라인 PC 주의)
# ============================================================

from pathlib import Path
import numpy as np
import torch
import torch.nn.functional as F
import torchvision
from torchvision import transforms
from PIL import Image, ImageFilter
import config


# ============================================================
# 1. 이미지 불러오기
# ============================================================

def load_image(source, roi=None, color_format="BGR"):
    if isinstance(source, (str, Path)):
        with Image.open(source) as image:
            img = image.convert("RGB")

    elif isinstance(source, np.ndarray):
        if source.dtype != np.uint8:
            raise ValueError("이미지는 uint8 형식이어야 합니다.")

        if source.ndim == 3 and source.shape[2] == 3:
            if color_format.upper() == "BGR":
                source = source[:, :, ::-1].copy()
            elif color_format.upper() != "RGB":
                raise ValueError("RGB 또는 BGR만 지원합니다.")

        img = Image.fromarray(source).convert("RGB")

    elif isinstance(source, Image.Image):
        img = source.convert("RGB")

    else:
        raise TypeError("지원하지 않는 이미지 형식입니다.")

    if roi is not None:
        x1, y1, x2, y2 = roi
        w, h = img.size

        if not (0 <= x1 < x2 <= w and 0 <= y1 < y2 <= h):
            raise ValueError(f"잘못된 ROI: {roi}")

        img = img.crop(roi)

    return img


# ============================================================
# 2. 이미지 전처리
# ============================================================

def build_transform():
    return transforms.Compose([
        transforms.Resize(
            (config.PC_IMAGE_SIZE, config.PC_IMAGE_SIZE)
        ),
        transforms.ToTensor(),
        transforms.Normalize(
            mean=[0.485, 0.456, 0.406],
            std=[0.229, 0.224, 0.225],
        ),
    ])


# ============================================================
# 3. 백본 공유
# ============================================================

# 부품별 PatchCore를 여러 개 불러올 때 백본을 모델마다 따로 만들면
# GPU 메모리와 로딩 시간이 부품 종류 수만큼 늘어난다.
# 동일한 백본 / 장치 / 층 조합은 한 번만 생성하여 공유한다.
_BACKBONES = {}


def get_backbone(name, layers, device):
    key = (name, tuple(layers), str(device))

    if key not in _BACKBONES:
        backbone = getattr(torchvision.models, name)(
            weights="IMAGENET1K_V1"
        ).to(device).eval()

        for param in backbone.parameters():
            param.requires_grad = False

        features = {}

        def make_hook(layer):
            def hook(module, inp, out):
                features[layer] = out
            return hook

        for layer in layers:
            getattr(backbone, layer).register_forward_hook(
                make_hook(layer)
            )

        _BACKBONES[key] = (backbone, features)

    return _BACKBONES[key]


# ============================================================
# 4. PatchCore 클래스
# ============================================================

class PatchCore:

    def __init__(
        self,
        device=None,
        pretrained=True,
        pcb_type=None,
        scope="global",
        slot_class=None,
    ):
        self.pcb_type = pcb_type or config.PCB_TYPE
        self.cfg = config.get_pcb_config(self.pcb_type)

        if scope not in ("global", "aligned", "slot"):
            raise ValueError(f"지원하지 않는 검사 범위: {scope}")

        if scope == "slot":
            if not slot_class or not slot_class.replace("_", "").isalnum():
                raise ValueError("올바른 부품 클래스가 필요합니다.")

        if not pretrained:
            raise ValueError("PatchCore는 사전학습 백본을 사용합니다.")

        self.scope = scope
        self.slot_class = slot_class
        self.roi = self.cfg["roi"] if scope == "global" else None

        self.device = torch.device(
            device or ("cuda" if torch.cuda.is_available() else "cpu")
        )

        self.transform = build_transform()
        self.layers = tuple(config.PC_LAYERS)
        self.backbone_name = config.PC_BACKBONE
        self.coreset_ratio = config.PC_CORESET_RATIO
        self.num_neighbors = config.PC_NUM_NEIGHBORS

        self.backbone, self.features = get_backbone(
            self.backbone_name, self.layers, self.device
        )

        self.memory_bank = None
        self.threshold = None
        self.feature_hw = None

        print(
            f"[PatchCore] PCB={self.pcb_type}, "
            f"scope={self.scope}, slot={self.slot_class}, "
            f"device={self.device}"
        )

    # ========================================================
    # 4. 특징 추출
    # ========================================================

    @torch.no_grad()
    def _extract(self, x):
        self.features.clear()
        self.backbone(x.to(self.device))

        feats = [
            F.avg_pool2d(self.features[name], 3, 1, 1)
            for name in self.layers
        ]

        target_hw = feats[0].shape[-2:]

        feats = [
            F.interpolate(
                f, size=target_hw,
                mode="bilinear", align_corners=False
            )
            if f.shape[-2:] != target_hw else f
            for f in feats
        ]

        emb = torch.cat(feats, dim=1)
        b, d, h, w = emb.shape
        self.feature_hw = (h, w)

        return emb.permute(0, 2, 3, 1).reshape(b, h * w, d)

    # ========================================================
    # 5. Coreset: 대표 정상 특징 선택
    # ========================================================

    @torch.no_grad()
    def _coreset(self, feats):
        n, d = feats.shape
        ratio = self.coreset_ratio

        if not 0 < ratio <= 1:
            raise ValueError("Coreset 비율 설정 오류")

        k = max(1, int(n * ratio))

        if k >= n:
            return feats.to(self.device)

        generator = torch.Generator().manual_seed(config.PC_SEED)
        proj = torch.randn(d, 128, generator=generator)
        proj = proj.to(self.device) / np.sqrt(128)

        reduced = torch.cat([
            chunk.to(self.device) @ proj
            for chunk in feats.split(4096)
        ])

        rng = np.random.default_rng(config.PC_SEED)
        idx = int(rng.integers(n))

        selected = []
        min_dist = torch.full(
            (n,), float("inf"), device=self.device
        )

        norms = (reduced ** 2).sum(dim=1)

        for _ in range(k):
            selected.append(idx)
            point = reduced[idx]

            dist = (
                norms + (point ** 2).sum()
                - 2 * (reduced @ point)
            ).clamp_min(0)

            min_dist = torch.minimum(min_dist, dist)
            min_dist[idx] = -1
            idx = int(torch.argmax(min_dist).item())

        return feats[selected].to(self.device)

    # ========================================================
    # 6. 정상 이미지 학습
    # ========================================================

    @torch.no_grad()
    def fit(self, image_paths, batch_size=None):
        paths = list(image_paths)
        batch_size = config.PC_BATCH if batch_size is None else batch_size

        if not paths or batch_size < 1:
            raise ValueError("학습 이미지 또는 Batch 설정 오류")

        self.threshold = None
        all_feats = []

        for i in range(0, len(paths), batch_size):
            batch = torch.stack([
                self.transform(load_image(p, self.roi))
                for p in paths[i:i + batch_size]
            ])

            emb = self._extract(batch)
            all_feats.append(
                emb.reshape(-1, emb.shape[-1]).cpu()
            )

            print(
                f"특징 추출: "
                f"{min(i + batch_size, len(paths))}/{len(paths)}"
            )

        feats = torch.cat(all_feats, dim=0)
        del all_feats

        self.memory_bank = self._coreset(feats)

        print("Memory Bank:", tuple(self.memory_bank.shape))

    # ========================================================
    # 7. 이상 탐지
    # ========================================================

    @torch.no_grad()
    def predict(self, image_path, color_format="BGR"):
        if self.memory_bank is None:
            raise RuntimeError("PatchCore 학습 또는 로드가 필요합니다.")

        img = load_image(image_path, self.roi, color_format)
        x = self.transform(img).unsqueeze(0)
        emb = self._extract(x)[0]

        scores = []
        k = min(self.num_neighbors, len(self.memory_bank))

        # Memory Bank를 나눠 비교하여 GPU 메모리 부담 완화
        for chunk in emb.split(512):
            nearest = torch.full(
                (len(chunk), k), float("inf"), device=self.device
            )

            for bank in self.memory_bank.split(4096):
                distances = torch.cdist(chunk, bank)
                nearest = torch.cat(
                    [nearest, distances], dim=1
                ).topk(k, largest=False).values

            scores.append(nearest.mean(dim=1))

        scores = torch.cat(scores)
        image_score = float(scores.max().item())

        h, w = self.feature_hw
        amap = scores.reshape(1, 1, h, w)

        amap = F.interpolate(
            amap, size=(img.height, img.width),
            mode="bilinear", align_corners=False
        ).squeeze().cpu().numpy()

        return image_score, amap

    def is_anomaly(self, score):
        if self.threshold is None:
            raise RuntimeError("이상 탐지 임계값이 설정되지 않았습니다.")

        return score >= self.threshold

    # ========================================================
    # 8. 검사 범위별 가중치 경로
    # ========================================================

    def get_weight_path(self):
        if self.scope == "global":
            return self.cfg["patchcore_weights"]

        if self.scope == "aligned":
            return self.cfg["patchcore_aligned_weights"]

        return (
            self.cfg["patchcore_slot_weights_dir"]
            / f"{self.slot_class}.pt"
        )

    def _metadata(self):
        return {
            "pcb_type": self.pcb_type,
            "scope": self.scope,
            "slot_class": self.slot_class,
            "roi": self.roi,
            "backbone": self.backbone_name,
            "layers": self.layers,
            "image_size": config.PC_IMAGE_SIZE,
            "num_neighbors": self.num_neighbors,
            "preprocessing": "full_resize_v1",
        }

    # ========================================================
    # 9. 모델 저장
    # ========================================================

    def save(self, path=None, overwrite=False):
        if self.memory_bank is None:
            raise RuntimeError("학습된 Memory Bank가 없습니다.")

        path = Path(path or self.get_weight_path())

        if path.exists() and not overwrite:
            raise FileExistsError(f"기존 모델이 존재합니다: {path}")

        path.parent.mkdir(parents=True, exist_ok=True)

        torch.save({
            "metadata": self._metadata(),
            "memory_bank": self.memory_bank.cpu(),
            "threshold": self.threshold,
            "feature_hw": self.feature_hw,
            "coreset_ratio": self.coreset_ratio,
        }, path)

        print(f"모델 저장 완료: {path}")

    # ========================================================
    # 10. 모델 불러오기
    # ========================================================

    def load(self, path=None):
        path = Path(path or self.get_weight_path())

        if not path.is_file():
            raise FileNotFoundError(f"모델 없음: {path}")

        ckpt = torch.load(path, map_location="cpu")

        if ckpt.get("metadata") != self._metadata():
            raise ValueError(
                "학습 설정이 현재 설정과 다릅니다. 재학습이 필요합니다."
            )

        self.memory_bank = ckpt["memory_bank"].to(self.device)
        self.threshold = ckpt["threshold"]
        self.feature_hw = ckpt["feature_hw"]

        print(f"모델 로드 완료: {path}")
        return self