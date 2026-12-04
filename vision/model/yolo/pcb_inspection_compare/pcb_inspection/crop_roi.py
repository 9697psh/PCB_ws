# TODO: 실제 카메라 환경 확정 후 PCB별 ROI, 이미지 해상도 및 RGB/BGR 형식 확인 필요
# TODO: PCB별 정상 데이터 학습 및 이상 탐지 임계값 재설정 필요
# TODO: PCB 3종 모델 동시 로딩 시 GPU 메모리 사용량 확인 필요

from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as F
import torchvision
from torchvision import transforms
from PIL import Image

import config

# ============================================================
# 1. 이미지 입력 및 ROI 처리
# ============================================================
_DEFAULT_ROI = object()


def load_image(source, roi=_DEFAULT_ROI, color_format="BGR"):
    """
    지원하는 이미지 입력 방식:
    1. 이미지 파일 경로
    2. NumPy 배열 (ROS2, OpenCV)
    3. PIL 이미지
    """
    if roi is _DEFAULT_ROI:
        roi = config.ROI

    if isinstance(source, (str, Path)):
        with Image.open(source) as image:
            img = image.convert("RGB")

    elif isinstance(source, np.ndarray):
        if source.dtype != np.uint8:
            raise ValueError("이미지는 uint8 형식이어야 합니다.")

        if source.ndim == 2:
            img = Image.fromarray(source).convert("RGB")

        elif source.ndim == 3 and source.shape[2] == 3:
            color_format = color_format.upper()

            if color_format == "BGR":
                source = source[:, :, ::-1].copy()
            elif color_format != "RGB":
                raise ValueError("RGB 또는 BGR 형식만 지원합니다.")

            img = Image.fromarray(source).convert("RGB")

        else:
            raise ValueError("지원하지 않는 이미지 배열 형식입니다.")

    elif isinstance(source, Image.Image):
        img = source.convert("RGB")

    else:
        raise TypeError(f"지원하지 않는 입력 형식: {type(source)}")

    if roi is not None:
        x1, y1, x2, y2 = roi
        width, height = img.size

        if not (0 <= x1 < x2 <= width and
                0 <= y1 < y2 <= height):
            raise ValueError(
                f"ROI 범위 오류: {roi}, 이미지 크기: {img.size}"
            )

        img = img.crop(roi)

    return img


# ============================================================
# 2. 이미지 전처리
# ============================================================
def build_transform():
    return transforms.Compose([
        transforms.Resize((
            config.PC_IMAGE_SIZE,
            config.PC_IMAGE_SIZE
        )),
        transforms.CenterCrop(config.PC_CENTER_CROP),
        transforms.ToTensor(),
        transforms.Normalize(
            mean=[0.485, 0.456, 0.406],
            std=[0.229, 0.224, 0.225]
        ),
    ])


# ============================================================
# 3. PatchCore 모델 초기화
# ============================================================
class PatchCore:
    def __init__(self, device=None, pretrained=True, pcb_type=None):
        self.pcb_type = pcb_type or config.PCB_TYPE
        self.pcb_config = config.get_pcb_config(self.pcb_type)
        self.roi = self.pcb_config["roi"]

        self.device = device or (
            "cuda" if torch.cuda.is_available() else "cpu"
        )

        self.transform = build_transform()
        self.layers = tuple(config.PC_LAYERS)
        self.backbone_name = config.PC_BACKBONE
        self.image_size = config.PC_IMAGE_SIZE
        self.center_crop = config.PC_CENTER_CROP
        self.coreset_ratio = config.PC_CORESET_RATIO
        self.num_neighbors = config.PC_NUM_NEIGHBORS
        self.pretrained = pretrained

        # 사전 학습된 백본 신경망 불러오기
        weights = "IMAGENET1K_V1" if pretrained else None

        backbone = getattr(
            torchvision.models,
            self.backbone_name
        )(weights=weights)

        self.backbone = backbone.to(self.device).eval()

        for p in self.backbone.parameters():
            p.requires_grad = False

        # 중간층 특징 추출을 위한 Hook 등록
        self._features = {}

        for name in self.layers:
            layer = getattr(self.backbone, name)
            layer.register_forward_hook(self._make_hook(name))

        # PCB별 학습 데이터
        self.memory_bank = None
        self.threshold = None
        self.feature_hw = None

        print(
            f"[PatchCore] PCB={self.pcb_type} | "
            f"Device={self.device} | ROI={self.roi}"
        )

    def _make_hook(self, name):
        def hook(module, inp, out):
            self._features[name] = out

        return hook

    # ========================================================
    # 4. 특징 벡터 추출
    # ========================================================
    @torch.no_grad()
    def _extract(self, x):
        self._features.clear()
        self.backbone(x.to(self.device))

        feats = []

        for name in self.layers:
            f = self._features[name]

            f = F.avg_pool2d(
                f,
                kernel_size=3,
                stride=1,
                padding=1
            )

            feats.append(f)

        target_hw = feats[0].shape[-2:]
        resized = [feats[0]]

        for f in feats[1:]:
            resized.append(
                F.interpolate(
                    f,
                    size=target_hw,
                    mode="bilinear",
                    align_corners=False
                )
            )

        emb = torch.cat(resized, dim=1)
        self.feature_hw = tuple(target_hw)

        B, D, H, W = emb.shape

        emb = emb.permute(0, 2, 3, 1).reshape(
            B, H * W, D
        )

        return emb

    # ========================================================
    # 5. Coreset Sampling
    # ========================================================
    @torch.no_grad()
    def _coreset(self, feats, ratio, proj_dim=128):
        n = feats.shape[0]

        if not 0 < ratio <= 1:
            raise ValueError("Coreset 비율은 0 초과 1 이하여야 합니다.")

        k = max(1, int(n * ratio))

        if k >= n:
            return feats

        proj = torch.randn(
            feats.shape[1],
            proj_dim,
            device=feats.device
        )

        reduced = feats @ proj

        selected = [int(np.random.randint(n))]
        first = selected[0]

        min_dist = torch.cdist(
            reduced,
            reduced[first:first + 1]
        ).squeeze(1)

        min_dist[first] = -1

        for _ in range(k - 1):
            idx = int(torch.argmax(min_dist))
            selected.append(idx)

            new_dist = torch.cdist(
                reduced,
                reduced[idx:idx + 1]
            ).squeeze(1)

            min_dist = torch.minimum(
                min_dist,
                new_dist
            )

            min_dist[idx] = -1

        return feats[selected]

    # ========================================================
    # 6. 정상 이미지 학습
    # ========================================================
    @torch.no_grad()
    def fit(self, image_paths, batch_size=None):
        image_paths = list(image_paths)
        batch_size = config.PC_BATCH if batch_size is None else batch_size

        if not image_paths:
            raise ValueError("학습할 정상 이미지가 없습니다.")

        if batch_size < 1:
            raise ValueError("Batch size는 1 이상이어야 합니다.")

        if not self.pretrained:
            raise ValueError("학습에는 사전 학습된 백본을 사용하세요.")

        self.threshold = None
        all_feats = []

        print(f"\n[{self.pcb_type}] PatchCore 학습 시작")
        print(f"정상 이미지: {len(image_paths)}장")
        print(f"Batch size: {batch_size}")

        for i in range(0, len(image_paths), batch_size):
            batch_paths = image_paths[i:i + batch_size]

            batch = torch.stack([
                self.transform(
                    load_image(p, roi=self.roi)
                )
                for p in batch_paths
            ])

            emb = self._extract(batch)

            all_feats.append(
                emb.reshape(-1, emb.shape[-1])
            )

            print(
                f"특징 추출: "
                f"{min(i + batch_size, len(image_paths))}"
                f"/{len(image_paths)}"
            )

        feats = torch.cat(all_feats, dim=0)

        print(f"전체 패치 수: {feats.shape[0]:,}")
        print(f"Coreset 비율: {self.coreset_ratio * 100:.1f}%")

        self.memory_bank = self._coreset(
            feats,
            self.coreset_ratio
        )

        print(f"Memory Bank: {tuple(self.memory_bank.shape)}")
        print(f"[{self.pcb_type}] 특징 학습 완료")

    # ========================================================
    # 7. 이상 점수 및 히트맵 계산
    # ========================================================
    @torch.no_grad()
    def predict(self, image_path, color_format="BGR"):
        if self.memory_bank is None:
            raise RuntimeError("fit() 또는 load()를 먼저 실행하세요.")

        img = load_image(
            image_path,
            roi=self.roi,
            color_format=color_format
        )

        x = self.transform(img).unsqueeze(0)
        emb = self._extract(x)[0]

        dists = []

        k = min(
            self.num_neighbors,
            self.memory_bank.shape[0]
        )

        for chunk in torch.split(emb, 1024):
            d = torch.cdist(
                chunk,
                self.memory_bank
            )

            d = d.topk(
                k,
                largest=False
            ).values.mean(1)

            dists.append(d)

        patch_scores = torch.cat(dists)

        image_score = float(patch_scores.max())

        H, W = self.feature_hw

        amap = patch_scores.reshape(1, 1, H, W)

        amap = F.interpolate(
            amap,
            size=(self.center_crop, self.center_crop),
            mode="bilinear",
            align_corners=False
        )

        amap = transforms.functional.gaussian_blur(
            amap,
            kernel_size=33,
            sigma=4
        )

        return image_score, amap.squeeze().cpu().numpy()

    # ========================================================
    # 8. 정상 및 불량 판정
    # ========================================================
    def is_anomaly(self, score):
        if self.threshold is None:
            raise RuntimeError("임계값이 설정되지 않았습니다.")

        return score >= self.threshold

    # ========================================================
    # 9. PCB별 모델 저장
    # ========================================================
    def save(self, path=None):
        if self.memory_bank is None:
            raise RuntimeError("학습된 Memory Bank가 없습니다.")

        if not self.pretrained:
            raise RuntimeError("사전 학습되지 않은 백본은 저장할 수 없습니다.")

        path = Path(
            path or self.pcb_config["patchcore_weights"]
        )

        path.parent.mkdir(parents=True, exist_ok=True)

        torch.save({
            "pcb_type": self.pcb_type,
            "memory_bank": self.memory_bank.cpu(),
            "threshold": self.threshold,
            "feature_hw": self.feature_hw,
            "roi": self.roi,
            "backbone": self.backbone_name,
            "layers": self.layers,
            "image_size": self.image_size,
            "center_crop": self.center_crop,
            "coreset_ratio": self.coreset_ratio,
            "num_neighbors": self.num_neighbors,
        }, path)

        print(f"[{self.pcb_type}] 모델 저장: {path}")

    # ========================================================
    # 10. PCB별 모델 불러오기
    # ========================================================
    def load(self, path=None):
        if not self.pretrained:
            raise RuntimeError("사전 학습된 백본을 사용해야 합니다.")

        path = Path(
            path or self.pcb_config["patchcore_weights"]
        )

        if not path.is_file():
            raise FileNotFoundError(
                f"PatchCore 가중치가 없습니다: {path}"
            )

        ckpt = torch.load(
            path,
            map_location=self.device
        )

        saved_pcb = ckpt.get("pcb_type")

        if saved_pcb is None:
            print("[경고] 기존 가중치에 PCB 종류 정보가 없습니다.")

        elif saved_pcb != self.pcb_type:
            raise ValueError(
                f"PCB 모델 불일치: "
                f"저장={saved_pcb}, 현재={self.pcb_type}"
            )

        saved_roi = ckpt.get("roi")

        if saved_roi != self.roi:
            raise ValueError(
                f"ROI 불일치: 저장={saved_roi}, "
                f"현재={self.roi}. 재학습이 필요합니다."
            )

        expected_settings = {
            "backbone": self.backbone_name,
            "layers": self.layers,
            "image_size": self.image_size,
            "center_crop": self.center_crop,
            "num_neighbors": self.num_neighbors,
        }

        for key, expected in expected_settings.items():
            if key in ckpt and ckpt[key] != expected:
                raise ValueError(
                    f"학습 설정 불일치: {key}, "
                    f"저장={ckpt[key]}, 현재={expected}"
                )

        self.memory_bank = ckpt["memory_bank"].to(self.device)
        self.threshold = ckpt["threshold"]
        self.feature_hw = ckpt["feature_hw"]

        print(f"[{self.pcb_type}] 모델 로딩 완료")
        print(f"Threshold: {self.threshold}")
        print(f"Memory Bank: {tuple(self.memory_bank.shape)}")

        return self