# 비전 PC: SMT 패널 판정 보고 (pcb_interfaces v0.3.2 + SMT 약속 v2, 2026-12-01)

## 고친 파일 (`~/vision/package_fusion/src/pcb_inspection_ros/pcb_inspection_ros/`)

| 파일 | 내용 |
|---|---|
| `smt_contract.py` | 팀 약속 **v2** 파일을 그대로 복사 (고치지 않음, 자체 검사 PASS) |
| `smt_panel.py` (새로 만듦) | 피듀셜 찾기 → 패널 어긋남(이동 + 회전), 유닛을 단품 검사 사진과 같은 배율·방향·자리로 옮기기, YOLO 상자를 패널 좌표로 되돌리기 |
| `inspection_node.py` | `board_type == "picow_panel"` 이면 패널 길로: S5 구독, S6 발행, ⑲ 패널 그림. ⑦ 은 보내지 않음. 단품(`"picow"`) 길은 그대로 |
| `../package.xml` | `std_msgs` 의존 추가 |
| `weights/` | 기존 `patchcore_pcb.pt`, `yolo_pcb.pt`, `reference_normal.png` 복사 (이 작업 폴더만으로 빌드되게) |
| 백업 | `inspection_node.py.before_smt_20261201` |

토픽 (이름·QoS 는 모두 `smt_contract.py` 에서 가져온다):

| # | 토픽 | 방향 | QoS |
|---|---|---|---|
| ⑥ | `/inspection/snapshot` (`PcbImage`) | 구독 | RELIABLE + TRANSIENT_LOCAL, 10 |
| S5 | `/smt/aoi/panel_info` (String JSON) | 구독 | `smt.qos(PANEL_INFO)` |
| S6 | `/smt/vision/unit_results` (String JSON) | 발행 | `smt.qos(UNIT_RESULTS)` |
| ⑲ | `/vision/annotated` (`PcbImage`) | 발행 | ⑥ 과 같음, 가로 1280 이하 |
| ⑦ | `/vision/result` | 단품 사진에만 발행 | 그대로 |

S5 가 ⑥ 보다 늦으면 1 초 기다리고, 그래도 없으면 마지막으로 받은 S5 의 유닛 배치(명목값)로 판정한다 (한 번도 못 받았으면 6 개 모두 label -1).
S6 은 보내기 전에 `smt.check` 로 검사하고, 통과하지 못하면 보내지 않는다.

## 실행

```bash
source /opt/ros/jazzy/setup.bash
source ~/vision/package_fusion/install/setup.bash
source ~/venvs/pcb/bin/activate
ros2 run pcb_inspection_ros inspection_node
```

## 인터페이스 v0.3.2 · SMT v2 반영

- `src/pcb_interfaces` 를 v0.3.2 로 바꾸고 다시 빌드 (`ros2 interface show pcb_interfaces/msg/PcbImage` 의 `sensor_msgs/Image` 2 개). v0.3.1 백업: `~/vision/package_fusion_backup_v031_interfaces_20261201/`
- `smt_interface/` (팀 약속 v2, 검사기, 가짜 Isaac) 를 워크스페이스에 그대로 복사
- 노드: ⑥ `depth` 칸을 읽어 로그에 남김 (판정에는 아직 안 씀). 사진 방향·배율·유닛 순서는 코드에 박지 않고 S5 에서 읽으므로 v2 에서 고칠 곳 없음

## 팀 도구 시험 (v2, 도메인 99)

`smt_fake_isaac.py --snapshot --auto 2 --self-disposition` + `smt_contract_check.py --duration 60 --expect S6 -v` → **결과: PASS** (S5 2 개, S6 2 개, ⑥ 2 개). `/vision/result` 는 조용함.
가짜 Isaac 의 ⑥ 은 회색 그림이라 판정 값(전부 1)과 피듀셜 못 찾음은 의미 없다 (배관 시험).

## 시험 결과 (v1 때, 도메인 99, LOCALHOST)

`smt_fake_isaac.py`, `smt_contract_check.py` 는 받은 파일에 없어서, 같은 일을 하는 시험 스크립트로 확인했다.
패널 사진 = Isaac 폴더의 `docs/smt_aoi.png` (640 × 480 미리보기), S5 = `smt_frames.json` 에서 만든 값.

- S6 이 패널마다 한 번, 약속 검사 PASS (S5 → ⑥ / ⑥ → S5 0.5 초 뒤 / S5 없음 세 경우 모두)
- 패널 사진에는 ⑦ 이 나오지 않음, 단품 사진(`"picow"`)에는 ⑦ 이 나옴
- ⑲ 패널 그림 발행 (유닛 칸, 번호, label, 불량 상자)
- 판정 시간 `elapsed_ms` 약 300 ~ 420 ms (⑥ 받고 S6 까지 0.4 s, S5 를 1 초 기다린 경우 1.3 s)
- 피듀셜 보정: 3 개 중 2 개를 찾아 dx −1.00 mm, dy −0.17 mm, 회전 −0.01°, 맞춘 뒤 남은 차이 0.57 mm.
  S5 값을 사진에서 눈으로 잡아 만든 것이라 이 오차는 "명목값이 틀린 만큼" 도 들어 있다

데모 패널 S6 (label 만): `[1, 1, 1, 1, 2, 1]`
- 불량 유닛 두 개는 종류를 맞혔다 (윗줄 가운데 = 파손 상자, 아랫줄 가운데 = 누락 상자). 다만 이 미리보기 사진의 윗줄/아랫줄이
  `smt_frames.json` 의 demo_board 배치(유닛 1 누락, 유닛 4 파손)와 반대라서, 실제 순서는 Isaac 의 S5 로 다시 확인해야 한다
- **정상 유닛 4 개가 모두 불량(1)으로 나왔다.** PatchCore 점수 1.8 ~ 1.9 (임계값 1.25)

## 정상이 불량으로 나오는 원인과 할 일

유닛을 단품 사진과 같은 배율(0.354 mm/px)·방향·자리로 옮긴 것은 맞았다 (위치 맞추기 일치도 0.67 ~ 0.82).
차이는 **조명/색**이다: AOI 후드 사진의 보드가 단품 검사 박스 사진보다 어둡고 진한 녹색이다.
보드 색을 기준 사진에 맞추는 보정도 해 봤지만 점수가 1.9 → 1.7 정도로만 내려가 쓰지 않았다.

→ **다시 학습하지 않고는 쓸 수 없다.** PatchCore 는 정상 사진만 있으면 되므로, Isaac 에 AOI 패널 사진(정상 패널, 여러 장)을
요청해서 유닛을 잘라 기억 노트를 다시 만들면 된다. YOLO 는 불량 종류를 맞혔지만 패널 사진으로 확인이 더 필요하다.

## 팀에 알릴 것 / 확인하지 못한 것

1. (해결) `pcb_interfaces` v0.3.2 와 SMT v2 를 `vision_interface_v0.3.2_smt_v2.zip` 으로 받아 반영했다.
   단, 팀 망에서 지금 돌리는 `~/vision/package` 는 아직 v0.3.1 이다 (v0.3.2 Isaac 의 ⑥ 과 연결되지 않음)
2. (해결) `smt_fake_isaac.py`, `smt_contract_check.py` 로 시험함
3. 실제 Isaac 패널 사진(1280 × 960)과 실제 S5 로는 아직 시험하지 못했다
4. confidence 는 보정되지 않은 점수다 (YOLO 상자 확신도, 또는 PatchCore 점수가 임계값에서 떨어진 정도로 0.5 ~ 1.0)
5. `fiducial_offset` 의 dx, dy 는 사진 축(x 오른쪽, y 아래) 기준 mm
6. 약속 "팀이 정해 줘야 하는 것" 3 번(사진 크기): 1280 × 960 이면 1 픽셀 약 0.18 mm 라 단품 모델(0.354 mm/px)보다 자세하다.
   지금 코드는 S5 의 `mm_per_px` 로 배율을 맞추므로 크기가 바뀌어도 된다.
   5 번(신뢰도 기준 0.6): 지금 confidence 로는 정상 판정이 대부분 0.5 ~ 0.8 이라 0.6 이면 정상 일부가 REPAIR 로 간다. 다시 학습한 뒤 정하는 것이 좋다

## 융합 모델(fusion_model.pt) 적용 (2026-12-01 밤)

패널 판정을 **융합 모델**로 바꿨다 (`panel_method` 기본값 `fusion`. 예전 유닛 잘라내기 방식은 `panel_method:=unit_crop`).

| 파일 | 내용 |
|---|---|
| `fusion/vision_fusion.py`, `vision_depth.py`, `vision_patch_yolo.py` | `~/share/picow_cell_smt_20261201/` 의 모델 코드를 **그대로 복사** (판정 규칙 같음) |
| `fusion_judge.py` (새로 만듦) | ⑥ 사진·깊이 + S5(피듀셜 보정) → 모델이 학습한 모양(640 × 480, 0.353 mm/px, 패널 가운데)으로 바꿔 판정, 상자를 다시 ⑥ 좌표로 |
| `inspection_node.py` | 패널 → 융합 판정 → S6. 단품 모델 파일이 없으면 단품(⑦) 판정만 꺼짐 |

- 모델: YOLO11s-seg(패널 한 장에 한 번) + 깊이(부품 자리별 높이 측정) + PatchCore(메모만). 판정 NORMAL / REPAIRABLE / SCRAP, label 0 ~ 3
- S6 confidence: 정상 = 1 − (가장 높은 범주 점수 / 100) (0.6 이상), 불량 = 모델의 근거 신뢰도 (세그 + 깊이 0.9, 깊이만 0.7, 세그만 0.6). 보정된 확률이 아니다
- S6 유닛에 약속에 없는 칸 `result`, `scores` 를 더 넣었다 (받는 쪽은 무시해도 된다)

확인:
- 어댑터 검증: 모델을 만든 쪽 검증 패널 40 장(보드 240)에서 그쪽 판정과 **240/240 같음**, 정답 정확도 0.896
  (SMT v2 크기 1280 × 960 · 0.14 mm/px 로 키운 사진: 227/240 같음, 정확도 0.867)
- 팀 도구 시험 (도메인 99): `smt_fake_isaac.py --snapshot --image/--depth` (녹화 패널 aoi_panel_014 를 v2 크기로) + `smt_contract_check.py` → **PASS**
  - 피듀셜 3 개 모두 찾음, 회전 0.92° 를 녹화 정답(0.919°)대로 찾음
  - label [2, 3, 0, 0, 2, 0] / 정답 [누락, 조립, 정상, 파손, 누락, 정상] → 5/6 (BreakMinor4 를 정상으로 놓침. 모델 쪽 판정과 같다)
  - 판정 약 0.55 초, ⑦ 조용함

알아 둘 것: 이 모델은 검증에서 파손을 40 개 중 16 개 놓쳤다 (작은 파손). 실제 1280 × 960 Isaac 사진으로는 아직 시험하지 않았다.
