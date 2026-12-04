# pcb_inspector — PCB 불량 판정 (PatchCore 관문 → 증거·측정 → 점수 → 등급 → 수리 가능 / 폐기)

설계 문서: `~/Desktop/pcb_ws/isaac/picow_cell/docs/pcb_inspector_algorithm.pdf`
기존 파일은 고치지 않았다. 모델·코드는 비전 ROS 패키지의 것을 **읽기만** 한다
(`~/vision/package/src/pcb_inspection_ros/pcb_inspection_ros/{config.py, patchcore.py, weights/}`).

## 파일

| 파일 | 내용 |
|---|---|
| `inspector.py` | `Inspector.inspect(rgb, depth_m=None, K=None, H_golden=None)` → 결과 dict (⑦ 라벨, 등급, 처분, 점수, 불량 목록, 시간) |
| `scoring.py` | [3]~[5] 심각도 점수 → 등급 → 처분 (순수 함수) |
| `depth_geom.py` | 깊이: 보드 평면 높이, 휨, ΔH 덩어리(누락·들뜸·위치 이탈), 조각 떨어짐 면적 |
| `thresholds.yaml` | 모든 기준값 (`validated: false` = 보정 전 초기값) |
| `run_offline.py` | 저장된 사진에 돌려 정답과 비교, 기존 노드 규칙과 나란히 (results/ 아래에 csv, json, report.md, overlay) |
| `calibrate_area.py` | 정상 사진으로 초록 보드 면적 잡음 측정 → x_ok 근거 |
| `tests/` | `test_scoring.py` (규칙 15 건), `test_depth_geom.py` (인공 깊이 8 건) |

### zoom RGB-D 파이프라인 (2026-11-30 추가)

| 파일 | 내용 |
|---|---|
| `zoom_common.py` | 보드 정렬: 깊이의 기판 높이 띠 → minAreaRect → 보드 좌표계(0.06 mm/px, 417×917) + 템플릿 미세 보정 |
| `prepare_zoom.py` | SDG zoom 샘플 → 정렬 데이터, YOLO-seg 다각형 라벨(보드 + 부품 8 종), 정상 높이 지도 H_golden, 슬롯 표 |
| `train_zoom.py` | `yolo`: yolo11n-seg (로컬 COCO yolo11n.pt 에서 시작) / `patchcore`: 위·아래 2 타일 PatchCore, 검증 정상으로 임계값 |
| `rgbd_inspector.py` | `ZoomInspector.inspect(rgb, depth, K)`: [0] 정렬 → [1] 관문(s_rgb, s_geo, 면적 손실) → [2] 세그·슬롯·깊이 증거 → scoring |
| `eval_zoom.py` | 따로 남긴 시험셋으로 평가 (정답 수치로 만든 기대 판정 vs 결과, 측정 오차, 관문, `--depth-noise-mm`) |
| `data_zoom/`, `models_zoom/`, `results_zoom*/` | 데이터·모델·결과 (크다) |

```bash
O=~/Desktop/pcb_ws/isaac/picow_cell/sdg/output
python prepare_zoom.py --train $O/zoom_train100 --test $O/zoom_test60 --out data_zoom
python train_zoom.py yolo --epochs 100
python train_zoom.py patchcore
python eval_zoom.py --test $O/zoom_test60 --out results_zoom
python eval_zoom.py --test $O/zoom_test60 --out results_zoom_noise002 --depth-noise-mm 0.02
```

## 실행

```bash
source ~/venvs/pcb/bin/activate
cd ~/vision/pcb_inspector
python tests/test_scoring.py
python tests/test_depth_geom.py
python run_offline.py --overlay            # 기본: 기존 학습 프로젝트의 data/test (70 장, ground_truth.csv)
```

## 모드

- **RGB 모드** (지금 데이터: 640×480, 깊이 없음): PatchCore 관문 + 초록 보드 면적 안전장치 → YOLO(detect) 박스와 면적 손실로 근사 측정.
  들뜸·휨은 판정하지 않고 `depth_missing: true`. 누락 부품 중요도는 슬롯 표가 없어 **누락 박스 면적으로 추정**한다.
- **RGB-D 모드**: `depth_m`(m, 사진과 같은 픽셀 정렬) + `K` (+ 정상 높이 지도 `H_golden`) 를 주면 깊이 측정이 켜진다.
  인공 깊이로만 시험했다 (실제 깊이 데이터 없음).

## 지금 데이터로 시험한 결과 (2026-11-30, `results/run2_calibrated/report.md`)

- ⑦ 라벨 70/70 (기존 노드 규칙 69/70: 정상 1 장(s_rgb 1.08)을 파손으로 봄 → 새 알고리즘은 증거가 없어 정상으로 풀어 줌)
- 처분: 정상 19 → NORMAL, 파손 16 → SCRAP, 누락 18 → REPAIRABLE 6 / SCRAP 12, 조립불량 17 → REPAIRABLE
- 시간: 중앙 16 ms, P95 58 ms (GPU)

**주의 (결과를 읽는 법)**
- 시험 사진은 학습 사진과 파일은 겹치지 않지만 **같은 CAD 15 종**(Break1~5, missing1~6, AssembleError1~3, normal)을 자세만 바꿔 찍은 것이다 → 처음 보는 불량 모양에 대한 성능은 아직 모른다.
- 누락 1 장은 PatchCore s_rgb 1.005 로 관문 경계에 바로 붙어 있었다. 면적 안전장치(1.021) 도 상한 1.025 아래라 PatchCore 가 조금만 낮았으면 놓쳤을 것이다.
- 처분(수리 / 폐기)에는 정답이 없다. 규칙대로 나온 결과일 뿐이며, 보드 값·수리비·성공률(`repair`) 이 가정값이다.
- 면적 기준 x_ok 는 시험셋이 아니라 PatchCore 학습·검증용 정상 107 장으로 정했다 (`calibrate_area.py`). x_ng 와 나머지 수치는 초기값.
