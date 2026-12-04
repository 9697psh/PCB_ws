# Pico W PCB 불량 판별 — PatchCore + YOLO 2단계 모델

## 1. 전체 흐름 한눈에 보기

```
[준비]  Isaac Sim 사진 ──crop_roi.py──▶ PCB 부분만 잘린 사진
                                         │
            ┌────────────────────────────┴────────────────────────────┐
            ▼                                                         ▼
  [학습 A] 정상 사진만                                     [학습 B] 불량 사진 + 우리가 그린 박스
   train_patchcore.py                                       train_yolo.py
   → weights/patchcore_pcb.pt                               → weights/yolo_pcb.pt
            └────────────────────────────┬────────────────────────────┘
                                         ▼
[검사]  run_inspection.py
   사진 → PatchCore 점수 < 임계값? ──예──▶ 정상
                    │아니오
                    ▼
          YOLO 박스 찾음? ──예──▶ 부품 누락 / 위치 틀어짐
                    │아니오
                    ▼
            기타 불량(파손 등)
```

## 2. 두 모델의 역할

| | PatchCore (1단계) | YOLO (2단계) |
|---|---|---|
| 질문 | "정상이랑 다른 곳이 있나?" | "그게 무슨 불량이고 어디 있나?" |
| 학습 데이터 | **정상 사진만** (라벨링 X) | **불량 사진 + 박스 라벨** |
| 학습 방식 | 정상 조각들을 '외워 둠' (몇 분) | 정답 박스와 비교하며 반복 연습 (100 epoch) |
| 출력 | 이상 점수(숫자) + 히트맵 | 박스 + 클래스 + 확신도 |
| 장점 | 처음 보는 불량(파손)도 잡음 | 불량 종류와 위치를 알려 줌 |

**PatchCore 원리(틀린 그림 찾기):** 정상 PCB를 784개 작은 조각으로 나눠 조각마다 "생김새 숫자"를 기억한다 →
새 사진의 각 조각이 기억 속 정상 조각과 얼마나 다른지 거리를 잰다 → 가장 다른 조각의 거리 = 이상 점수.

## 3. 파일 구성
| 파일 | 역할 |
|---|---|
| `config.py` | 경로·ROI·설정값 (여기만 고치면 됨) |
| `crop_roi.py` | 원본 사진을 PCB 영역만 잘라 저장 (라벨링 전에 실행) |
| `patchcore.py` | PatchCore 모델 본체 |
| `train_patchcore.py` | 정상 사진으로 학습 + 임계값 자동 결정 |
| `yolo/data.yaml` | YOLO 데이터 위치·클래스 정의 |
| `train_yolo.py` | 라벨링한 불량 사진으로 YOLO 학습 |
| `run_inspection.py` | 최종 검사 (그림 + CSV 저장) |

## 4. 실행 순서
```bash
pip install -r requirements.txt

# 0) 카메라 고정 → 사진 한 장에서 PCB 영역 좌표를 config.ROI 에 입력
# 1) 사진 자르기
python crop_roi.py --src raw/good       --dst data/patchcore/train/good
python crop_roi.py --src raw/good_val   --dst data/patchcore/val/good
python crop_roi.py --src raw/defect_val --dst data/patchcore/val/defect
python crop_roi.py --src raw/defect     --dst data/yolo_raw      # ← 라벨링 툴에 올릴 사진

# 2) PatchCore 학습
python train_patchcore.py

# 3) 라벨링 → data/yolo/images|labels/{train,val} 에 배치 → YOLO 학습
python train_yolo.py

# 4) 검사 → results/ 폴더 확인
python run_inspection.py --source data/test
```

## 5. 데이터 준비 가이드
- **PatchCore 학습(정상)**: 50~200장. 실제 검사처럼 PCB 위치·조명을 조금씩 바꿔 가며 찍기.
- **PatchCore 검증**: 정상 20장 이상(학습과 다른 사진!) + 불량 종류별 몇 장 → 임계값 계산에 사용.
- **YOLO**: 클래스당 100장 이상 권장. 정상 사진도 조금 섞고 라벨 txt는 빈 파일로.
- **라벨링 툴**: CVAT / Roboflow / Label Studio → "YOLO" 형식으로 내보내기.
- 같은 사진이 train과 val에 동시에 들어가지 않게 주의.

## 6. 문제 해결
| 증상 | 원인 / 해결 |
|---|---|
| 정상 사진도 자꾸 불량 판정 | 배경이 많이 찍힘 → ROI를 좁히기 / 정상 학습 사진 늘리기 |
| "[주의] 정상의 X%가 불량으로 오판" | 정상·불량 점수가 겹침 → 위와 동일, 조명 고정 |
| 누락인데 "기타 불량"으로 나옴 | YOLO가 못 찾음 → 라벨 데이터 늘리기, `YOLO_CONF` 낮추기 |
| 누락/틀어짐이 서로 바뀌어 나옴 | `data.yaml` names 순서와 `config.YOLO_CLASSES` 순서 확인 |
| 학습 후 ROI를 바꿈 | PatchCore 재학습 필요 (경고 메시지가 뜸) |

첫 실행 시 WideResNet50(ImageNet)과 yolo11n.pt 가중치가 자동 다운로드됩니다.
