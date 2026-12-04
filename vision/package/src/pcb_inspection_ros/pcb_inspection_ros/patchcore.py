"""
==========================================================================
 patchcore.py — PatchCore 이상 탐지 모델 (1단계: 정상인가 아닌가?)
==========================================================================

■ 한 줄 요약
  "정상 PCB 사진만 잔뜩 외워 둔 다음, 새 사진에서 '외운 것과 다르게 생긴 부분'을 찾는다."

■ 비유로 이해하기 — '틀린 그림 찾기'
  1) 정상 PCB 사진을 아주 작은 조각(패치) 수백 개로 자른다.
  2) 조각마다 "이 조각은 이렇게 생겼다"는 설명 숫자(특징 벡터)를 만든다.
  3) 정상 사진 수십~수백 장의 조각 설명을 전부 "기억 노트(메모리 뱅크)"에 적어 둔다.
     → 이게 학습의 전부다! (YOLO처럼 수십 epoch 반복하는 학습이 없다.)
  4) 새 사진이 오면 그 사진도 조각내서, 조각마다 기억 노트에서 "제일 닮은 정상 조각"을 찾는다.
       - 닮은 게 있다 → 거리가 가깝다 → 정상 조각
       - 아무리 찾아도 닮은 게 없다 → 거리가 멀다 → 이상한 조각!
  5) 가장 이상한 조각의 거리 = 그 사진의 '이상 점수'.
     이 점수가 임계값(threshold)보다 크면 → 비정상.

■ 장점
  - 불량 사진 없이 "정상 사진만으로" 학습 가능 (불량은 종류도 많고 모으기 어렵다)
  - 처음 보는 종류의 불량(예: 파손)도 "정상과 다르다"는 이유로 잡아낸다.

■ 이 파일의 구성
  load_image()        : 사진 읽기 + ROI 자르기
  build_transform()   : 사진을 신경망 입력 형태로 바꾸기
  class PatchCore
     __init__()       : 백본(눈 역할 신경망) 준비
     _extract()       : 사진 → 조각별 특징 벡터           ← 핵심 ①
     _coreset()       : 기억 노트 크기 줄이기             ← 핵심 ②
     fit()            : 정상 사진으로 기억 노트 만들기 (= 학습)
     predict()        : 새 사진의 이상 점수 + 히트맵 계산  ← 핵심 ③
     save() / load()  : 기억 노트를 파일로 저장 / 불러오기

※ anomalib 라는 라이브러리로도 PatchCore를 쓸 수 있지만, 버전마다 사용법이 자주 바뀌고
  내부가 안 보여서 발표 때 설명하기 어렵다. 그래서 핵심만 직접 구현했다.
"""
import numpy as np
import torch
import torch.nn.functional as F          # 풀링, 보간(크기 조절) 같은 함수 모음
import torchvision                        # 사전학습 모델(WideResNet 등) 제공
from torchvision import transforms        # 사진 전처리 도구
from PIL import Image                     # 사진 파일 읽기

import config


# ══════════════════════════════════════════════════════════════════════
# 사진 읽기 / 전처리
# ══════════════════════════════════════════════════════════════════════
def load_image(path, roi=config.ROI):
    """
    사진 파일을 읽어서 PCB 영역만 잘라 돌려준다.

    .convert("RGB") : PNG에 투명도 채널(RGBA)이 있거나 흑백이어도 무조건 3채널 컬러로 통일
    .crop(roi)      : (x1, y1, x2, y2) 영역만 잘라냄
    """
    img = Image.open(path).convert("RGB")
    if roi is not None:
        img = img.crop(roi)
    return img


def build_transform():
    """
    사진(PIL 이미지)을 신경망이 먹을 수 있는 숫자 덩어리(텐서)로 바꾸는 '변환 순서표'.

    Compose([...]) 안의 작업이 위에서부터 차례대로 적용된다.
      1. Resize      : 256x256 으로 크기 통일 (사진마다 크기가 달라도 OK)
      2. CenterCrop  : 가운데 224x224 만 남김
      3. ToTensor    : 픽셀값 0~255 → 0.0~1.0 숫자로, 모양은 (채널3, 높이, 너비)
      4. Normalize   : ImageNet 사진들의 평균/표준편차로 맞춰 줌
                       → 백본이 ImageNet으로 학습됐기 때문에, 같은 기준으로 맞춰야 제대로 본다.
    """
    return transforms.Compose([
        transforms.Resize((config.PC_IMAGE_SIZE, config.PC_IMAGE_SIZE)),
        transforms.CenterCrop(config.PC_CENTER_CROP),
        transforms.ToTensor(),
        transforms.Normalize(mean=[0.485, 0.456, 0.406],   # ImageNet R,G,B 평균
                             std=[0.229, 0.224, 0.225]),   # ImageNet R,G,B 표준편차
    ])


# ══════════════════════════════════════════════════════════════════════
# PatchCore 모델
# ══════════════════════════════════════════════════════════════════════
class PatchCore:
    def __init__(self, device=None, pretrained=True):
        """
        device     : "cuda"(GPU) 또는 "cpu". 안 정하면 GPU가 있으면 GPU를 쓴다.
        pretrained : True면 ImageNet으로 미리 학습된 가중치를 다운로드해서 쓴다. (항상 True로 사용!)
        """
        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.transform = build_transform()

        # ── (1) 백본 신경망 불러오기 ──
        # getattr(torchvision.models, "wide_resnet50_2") 는
        # torchvision.models.wide_resnet50_2 와 같은 뜻. (config에서 이름을 바꿀 수 있게 이렇게 씀)
        weights = "IMAGENET1K_V1" if pretrained else None
        backbone = getattr(torchvision.models, config.PC_BACKBONE)(weights=weights)

        # .eval()  : '평가 모드' — 학습할 때만 쓰는 동작(드롭아웃 등)을 꺼서 항상 같은 결과가 나오게
        # requires_grad = False : 이 신경망은 '학습하지 않는다'고 선언 (눈으로만 빌려 쓰니까)
        self.backbone = backbone.to(self.device).eval()
        for p in self.backbone.parameters():
            p.requires_grad = False

        # ── (2) 중간층 출력 가로채기 (forward hook) ──
        # 신경망에 사진을 넣으면 보통은 '최종 결과(1000개 클래스 점수)'만 나온다.
        # 우리는 중간층(layer2, layer3)의 출력이 필요하므로,
        # 그 층을 지나갈 때 출력을 몰래 복사해서 self._features 에 저장하는 '갈고리(hook)'를 단다.
        self._features = {}
        for name in config.PC_LAYERS:
            layer = getattr(self.backbone, name)            # 예: self.backbone.layer2
            layer.register_forward_hook(self._make_hook(name))

        # ── (3) 학습 후 채워질 값들 ──
        self.memory_bank = None   # 기억 노트: (정상 패치 개수, 1536) 크기의 숫자 표
        self.threshold = None     # 이상 점수가 이 값 이상이면 "비정상"
        self.feature_hw = None    # 특징 지도의 가로세로 크기 (보통 28x28)

    def _make_hook(self, name):
        """layer를 지나갈 때 자동으로 호출되는 함수를 만들어 준다. out = 그 층의 출력."""
        def hook(module, inp, out):
            self._features[name] = out
        return hook

    # ──────────────────────────────────────────────────────────────────
    # 핵심 ① 사진 → 조각(패치)별 특징 벡터
    # ──────────────────────────────────────────────────────────────────
    @torch.no_grad()   # 학습을 안 하니 기울기 계산을 꺼서 메모리·속도 절약
    def _extract(self, x):
        """
        입력 x : (B, 3, 224, 224)  — B장의 사진
        출력   : (B, 784, 1536)    — 사진마다 784개(=28x28) 조각, 조각마다 1536개 숫자

        [모양 변화 따라가기]
          사진 (3, 224, 224)
            │ 백본 통과
            ├─ layer2 출력: (512 채널, 28 x 28)   ← 28x28 격자 = 사진을 784칸으로 나눈 것
            └─ layer3 출력: (1024 채널, 14 x 14)  ← 더 똑똑하지만 격자가 더 거칠다
            │
            │ layer3 를 28x28 로 늘려서 layer2 와 칸을 맞춤
            ▼
          이어 붙이기: (512 + 1024 = 1536 채널, 28 x 28)
            │
            ▼
          칸마다 1536개 숫자 = "그 조각이 어떻게 생겼는지 설명하는 벡터"
        """
        self._features.clear()
        self.backbone(x.to(self.device))   # 사진을 넣기만 하면 hook이 _features 를 채워 준다

        feats = []
        for name in config.PC_LAYERS:
            f = self._features[name]
            # 3x3 평균 풀링: 각 칸의 값을 '자기 + 주변 8칸'의 평균으로 바꾼다.
            # → 조각 하나가 주변 맥락까지 담게 되고,
            #   PCB가 1~2픽셀 밀려 찍혀도 덜 민감해진다. (stride=1, padding=1 이라 크기는 그대로)
            f = F.avg_pool2d(f, kernel_size=3, stride=1, padding=1)
            feats.append(f)

        # layer3(14x14)를 layer2 크기(28x28)로 늘린다. bilinear = 부드럽게 보간
        target_hw = feats[0].shape[-2:]          # (28, 28)
        resized = [feats[0]]
        for f in feats[1:]:
            resized.append(F.interpolate(f, size=target_hw, mode="bilinear", align_corners=False))

        # 채널 방향(dim=1)으로 이어 붙이기 → (B, 1536, 28, 28)
        emb = torch.cat(resized, dim=1)
        self.feature_hw = tuple(target_hw)

        # (B, 1536, 28, 28) → (B, 28, 28, 1536) → (B, 784, 1536)
        # 즉 "784개 조각 각각의 1536차원 설명" 목록으로 펼친다.
        B, D, H, W = emb.shape
        emb = emb.permute(0, 2, 3, 1).reshape(B, H * W, D)
        return emb

    # ──────────────────────────────────────────────────────────────────
    # 핵심 ② Coreset — 기억 노트를 대표 조각만 남겨 줄이기
    # ──────────────────────────────────────────────────────────────────
    @torch.no_grad()
    def _coreset(self, feats, ratio, proj_dim=128):
        """
        feats : (N, 1536) 모든 정상 조각
        반환  : (N*ratio, 1536) 대표 조각만

        [왜 필요?]
          정상 사진 100장 x 784조각 = 78,400개. 검사할 때마다 이걸 전부와 비교하면 느리다.
          그런데 PCB의 빈 초록 기판 조각은 거의 다 비슷비슷하다 → 하나만 있어도 충분.

        [방법: Greedy(욕심쟁이) 선택]
          ① 아무거나 하나 고른다.
          ② 남은 것 중 "지금까지 고른 것들과 가장 멀리 떨어진(가장 안 닮은)" 조각을 고른다.
          ③ 목표 개수가 될 때까지 ②를 반복.
          → 비슷한 것은 안 뽑히고, 다양한 모양이 골고루 뽑힌다.
            (흔한 '초록 기판' 조각은 몇 개만, 드문 '칩 모서리' 조각도 빠짐없이)

        [속도 꼼수: 무작위 투영]
          1536차원에서 거리를 계산하면 느리니, 무작위 행렬을 곱해 128차원으로 줄여서 계산한다.
          신기하게도 무작위로 줄여도 '누가 누구와 가까운지' 관계는 거의 유지된다.
          (Johnson-Lindenstrauss 정리) 선택만 128차원으로 하고, 저장은 원래 1536차원으로 한다.
        """
        n = feats.shape[0]
        k = max(1, int(n * ratio))     # 남길 개수
        if k >= n:
            return feats

        proj = torch.randn(feats.shape[1], proj_dim, device=feats.device)  # (1536, 128) 무작위 행렬
        reduced = feats @ proj                                              # (N, 128)

        # ① 첫 조각은 무작위로
        selected = [np.random.randint(n)]
        # min_dist[i] = "i번 조각 ↔ 지금까지 고른 조각들 중 가장 가까운 것" 까지의 거리
        first = selected[0]
        min_dist = torch.cdist(reduced, reduced[first:first + 1]).squeeze(1)

        for _ in range(k - 1):
            # ② min_dist 가 가장 큰 조각 = 고른 것들 중 어느 것과도 안 닮은 조각
            idx = int(torch.argmax(min_dist))
            selected.append(idx)
            # 새로 고른 조각까지의 거리로 min_dist 갱신 (더 가까우면 작은 값으로)
            new_dist = torch.cdist(reduced, reduced[idx:idx + 1]).squeeze(1)
            min_dist = torch.minimum(min_dist, new_dist)

        return feats[selected]

    # ──────────────────────────────────────────────────────────────────
    # 학습 = 정상 사진으로 기억 노트(메모리 뱅크) 만들기
    # ──────────────────────────────────────────────────────────────────
    @torch.no_grad()
    def fit(self, image_paths, batch_size=8):
        """
        image_paths : 정상 사진 경로 목록
        batch_size  : 한 번에 몇 장씩 백본에 넣을지 (메모리 부족하면 줄이기)
        """
        all_feats = []
        for i in range(0, len(image_paths), batch_size):
            # 사진 batch_size 장을 읽어 전처리 → 하나의 묶음 텐서 (B, 3, 224, 224)
            batch_paths = image_paths[i:i + batch_size]
            batch = torch.stack([self.transform(load_image(p)) for p in batch_paths])

            emb = self._extract(batch)                       # (B, 784, 1536)
            all_feats.append(emb.reshape(-1, emb.shape[-1])) # (B*784, 1536) 로 펼쳐서 모음
            print(f"  특징 추출 {min(i + batch_size, len(image_paths))}/{len(image_paths)}")

        feats = torch.cat(all_feats, dim=0)                  # 모든 정상 조각 (N, 1536)
        print(f"  전체 패치 수: {feats.shape[0]:,} → coreset {config.PC_CORESET_RATIO*100:.0f}% 샘플링 중...")
        self.memory_bank = self._coreset(feats, config.PC_CORESET_RATIO)
        print(f"  메모리 뱅크 크기: {tuple(self.memory_bank.shape)}")

    # ──────────────────────────────────────────────────────────────────
    # 핵심 ③ 검사 = 새 사진의 이상 점수 계산
    # ──────────────────────────────────────────────────────────────────
    @torch.no_grad()
    def predict(self, image_path):
        """
        반환: (image_score, anomaly_map)
          image_score : 숫자 하나. 클수록 이상함. threshold 와 비교해서 판정.
          anomaly_map : (224, 224) 숫자 지도. 어디가 이상한지 보여 주는 히트맵용.

        [계산 과정]
          새 사진 → 784개 조각 특징
             │
             │ 조각마다: 기억 노트의 모든 정상 조각과 거리 재기 → 가장 가까운 거리만 남김
             ▼
          조각별 이상 점수 784개 (= 28x28 지도)
             ├─ 그중 최댓값 → 이미지 이상 점수   (한 곳이라도 이상하면 불량이니까 '최대'를 씀)
             └─ 224x224 로 늘리고 흐리게 → 히트맵
        """
        assert self.memory_bank is not None, "fit() 또는 load()를 먼저 하세요."

        x = self.transform(load_image(image_path)).unsqueeze(0)   # (1, 3, 224, 224) — 1장짜리 묶음
        emb = self._extract(x)[0]                                  # (784, 1536)

        # 784개 조각 x 메모리 뱅크(수천 개) 거리를 한 번에 계산하면 메모리가 부족할 수 있어
        # 1024개씩 나눠서(split) 계산한다.
        dists = []
        for chunk in torch.split(emb, 1024):
            d = torch.cdist(chunk, self.memory_bank)   # (조각수, 뱅크크기) 모든 쌍의 유클리드 거리
            # topk(..., largest=False) = 가장 작은 값(=가장 가까운 정상 조각) k개
            d = d.topk(config.PC_NUM_NEIGHBORS, largest=False).values.mean(1)
            dists.append(d)
        patch_scores = torch.cat(dists)                # (784,) 조각별 이상 점수

        # 이미지 점수 = 가장 이상한 조각의 점수
        image_score = float(patch_scores.max())

        # 히트맵 만들기: 28x28 → 224x224 로 늘리고, 가우시안 블러로 계단 모양을 부드럽게
        H, W = self.feature_hw
        amap = patch_scores.reshape(1, 1, H, W)
        amap = F.interpolate(amap, size=(config.PC_CENTER_CROP, config.PC_CENTER_CROP),
                             mode="bilinear", align_corners=False)
        amap = transforms.functional.gaussian_blur(amap, kernel_size=33, sigma=4)
        return image_score, amap.squeeze().cpu().numpy()

    def is_anomaly(self, score):
        """점수가 임계값 이상이면 True(비정상)."""
        return score >= self.threshold

    # ──────────────────────────────────────────────────────────────────
    # 저장 / 불러오기
    # ──────────────────────────────────────────────────────────────────
    def save(self, path):
        """
        저장하는 것: 기억 노트 + 임계값 + 학습 때 쓴 ROI
        (백본 신경망은 저장 안 함 — 어차피 ImageNet 가중치 그대로라 다시 다운로드하면 같다)
        """
        path.parent.mkdir(parents=True, exist_ok=True)   # weights 폴더가 없으면 만들기
        torch.save({
            "memory_bank": self.memory_bank.cpu(),
            "threshold": self.threshold,
            "feature_hw": self.feature_hw,
            "roi": config.ROI,
        }, path)

    def load(self, path):
        """저장해 둔 기억 노트를 불러온다. 사용 예: model = PatchCore().load(경로)"""
        ckpt = torch.load(path, map_location=self.device)
        self.memory_bank = ckpt["memory_bank"].to(self.device)
        self.threshold = ckpt["threshold"]
        self.feature_hw = ckpt["feature_hw"]
        # 학습 때와 다른 ROI로 자르면, 같은 PCB여도 다르게 보여서 전부 불량이 나올 수 있다.
        if ckpt.get("roi") != config.ROI:
            print("[경고] 학습 때 ROI와 현재 config.ROI가 다릅니다. 재학습을 권장합니다.")
        return self   # self를 돌려주면 PatchCore().load(...) 처럼 한 줄로 쓸 수 있다
