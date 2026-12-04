# 비전 PC 에 넘길 프롬프트: 패널 판정 (SMT 인터페이스 v2)

아래 "프롬프트" 부분을 그대로 붙여 넣는다. 그 전에 "넘기기 전에" 를 먼저 한다.

v2 (2026-12-01 저녁): 비전에 닿는 칸은 그대로다. Isaac 이 사진 방향·배율·피듀셜 위치를 확정해 아래에 적었다. `smt_contract.py` 는 v2 로 바꿔야 한다 (`VERSION` 이 다르면 `smt.loads` 가 버린다).

## 넘기기 전에

1. 이 폴더의 `smt_contract.py`, `SMT_INTERFACE_PROMPT.md`, `smt_contract_check.py`, `smt_fake_isaac.py` 를 비전 프로젝트에 복사한다 (`smt_contract.py` 는 고치지 않는다).
2. `pcb_interfaces` 는 v0.3.2 그대로다 (⑥ 에 `depth` 가 있는 빌드). 새로 빌드할 것은 없다.

---

## 프롬프트

우리 팀의 PCB 검사 셀이 "PicoW 6 장 패널 → AOI → 분류 → Tripler 조립" 셀(SMT 셀)로 바뀌었습니다. 지금 비전 노드는 보드 한 장 사진(⑥, `board_type` = `"picow"`)을 받아 ⑦ `/vision/result` 로 판정을 냅니다.
여기에 **패널 사진(`board_type` = `"picow_panel"`)을 받아 유닛 6 개를 한 번에 판정해 S6 으로 내는 길**을 더해 주세요. 예전 길(단품 → ⑦)은 그대로 둡니다.

### 먼저 읽을 것

- `SMT_INTERFACE_PROMPT.md`: 팀 약속 (특히 ⑥, S5, S6, ⑲, "한 패널의 순서")
- `smt_contract.py`: 토픽 이름, QoS, `smt.dumps` / `smt.loads` / `smt.check`, 예시 `smt.EXAMPLES[smt.UNIT_RESULTS]`. 이름 글자를 코드에 다시 적지 말고 이 파일에서 가져다 쓰세요. **고치지 마세요**
- 지금 비전 노드의 ⑥ 구독, 모델 추론, ⑦ / ⑲ 발행 코드

### 받는 것

| # | 토픽 | QoS | 내용 |
|---|---|---|---|
| ⑥ | `/inspection/snapshot` (`PcbImage`) | RELIABLE + TRANSIENT_LOCAL, 10 | 패널 전체 사진 + 깊이. `pcb_id` = **panel_id**, `board_type` = `"picow_panel"` |
| S5 | `/smt/aoi/panel_info` (String JSON) | `smt.qos(smt.PANEL_INFO)` | 같은 panel_id 의 유닛 ROI(`roi_px` = [x, y, w, h]), `row / col`, 피듀셜 3 개의 명목 픽셀 위치, `mm_per_px`, `usb_up` |

- Isaac 은 S5 를 ⑥ 바로 앞에 보냅니다. 그래도 받는 순서는 바뀔 수 있으니, ⑥ 을 받았는데 그 panel_id 의 S5 가 없으면 1 초까지 기다립니다. 그래도 없으면 S5 없이 판정하고(전체 사진에서 유닛을 찾아) 로그에 남깁니다.
- ROI 는 패널이 정위치에 섰을 때의 **명목값**입니다. 실제 패널은 정지 오차(약 ±2 mm)만큼 밀려 있습니다. 피듀셜 3 개를 찾아 어긋남(dx, dy, 회전)을 구하고 ROI 를 옮긴 뒤 잘라 주세요. 찾은 어긋남은 S6 `fiducial_offset` 에 mm 로 넣습니다.
- 사진 (Isaac 답 B-1, B-2): 1280 × 960 rgb8 + 32FC1 깊이, **약 0.14 mm/px** (정확한 값은 S5 `image.mm_per_px`). 오른쪽 = 패널이 흐르는 방향, 위 = +y, USB 위쪽.
  - **유닛 0, 1, 2 가 아래 줄** (왼쪽부터), 3, 4, 5 가 위 줄. 순서를 코드에 박지 말고 S5 의 `unit_index / row / col / roi_px` 를 씁니다.
  - 피듀셜 3 개 (패널 가운데 기준 mm): (-40.5, -60) 왼쪽 아래, (40.5, -60) 오른쪽 아래, (-40.5, 60) 왼쪽 위. 유닛 21 × 51 mm, 중심 간격 가로 23 · 세로 59 mm (`smt.FIDUCIALS_MM`, `UNIT_SIZE_MM`, `UNIT_PITCH_MM`).
  - 레일 사이는 검은 무광 판, 패널 양옆에 레일(어두운 띠)이 찍힙니다. 박스 조명이 예전보다 밝습니다. 시뮬레이션의 정지 오차는 지금 0.01 mm 수준이지만, 보정은 피듀셜로 하는 것이 약속입니다.
- `/smt/sim/ground_truth` (S8) 는 **구독하지 마세요** (정답입니다. 시스템 모니터가 정확도 계산에만 씁니다).

### 내는 것

| # | 토픽 | QoS | 내용 |
|---|---|---|---|
| S6 | `/smt/vision/unit_results` (String JSON) | `smt.qos(smt.UNIT_RESULTS)` (RELIABLE + VOLATILE, 10) | 유닛 6 개의 원인 label(0 ~ 3)과 신뢰도 |
| ⑲ | `/vision/annotated` (`PcbImage`) | ⑥ 과 같다 | 검출 결과 그림: 유닛마다 칸, 번호, label 글자, 불량 상자. `pcb_id` = panel_id, `board_type` = `"picow_panel"`, `depth` 비움, 가로 1280 이하 |

S6 형식 (예시는 `python3 smt_contract.py --example /smt/vision/unit_results`):
```json
{"v": 1, "t": 1764570000.0, "panel_id": 3,
 "units": [{"unit_index": 0, "label": 0, "confidence": 0.97},
           {"unit_index": 1, "label": 2, "confidence": 0.88, "defects": [{"cls": "missing", "box_px": [512, 300, 40, 36], "score": 0.88}]},
           ... unit_index 0 ~ 5 를 한 번씩, 6 개],
 "fiducial_offset": {"dx_mm": 0.21, "dy_mm": -0.08, "dyaw_deg": 0.05},
 "model": "yolov8n+patchcore", "elapsed_ms": 640}
```
- `smt.dumps(dict)` 로 만들고, 보내기 전에 `smt.check(smt.UNIT_RESULTS, d)` 가 `[]` 인지 확인합니다.
- `label` 은 원인입니다: 0 정상, 1 파손, 2 부품 누락, 3 조립 불량 (`PcbResult` 와 같은 번호).
- 판정하지 못한 유닛(유닛을 못 찾음, 사진이 잘림 등)은 빼지 말고 `"label": -1, "confidence": 0` 으로 넣습니다.
- **처분(OK / REPAIR / NG)은 비전이 정하지 않습니다.** 시스템 모니터가 label 과 신뢰도로 정합니다 (OK 인데 신뢰도가 0.6 미만이면 REPAIR). 그래서 `confidence` 는 "이 label 이 맞을 확률" 에 가깝게 내 주세요 (보정되지 않은 점수면 보고에 적어 주세요).
- **⑥ 을 받고 8 초 안에** 보냅니다 (시뮬레이션이 실제의 0.4 ~ 0.65 배로 돌아, 촬영 뒤 로봇이 집기 시작할 때까지는 실제 약 30 초 여유가 있습니다). 늦으면 로봇 A 가 기다리고, 10 초가 넘으면 시스템 모니터가 시뮬레이션 정답으로 처리합니다.
- `board_type` 이 `"picow_panel"` 인 사진에는 **⑦ `/vision/result` 를 보내지 않습니다.** `"picow"` 단품 사진은 지금처럼 ⑦ 만 보냅니다.
- ⑲ 를 ⑥ 과 같은 토픽 이름으로 보내면 안 됩니다 (자기 사진을 다시 검사하게 됩니다).

### 모델

- 지금 모델은 보드 한 장(약 164 × 398 px, 0.129 mm/px)으로 학습했습니다. 패널 사진은 약 0.14 mm/px 라 유닛이 약 150 × 364 px 로 찍힙니다. ROI 를 잘라 `mm_per_px / 0.129` 배로 키워 넣으면 다시 학습하지 않고 쓸 수 있는지 먼저 확인해 주세요.
- 학습 사진을 새로 모을 때는 Isaac 이 사진 크기를 1280 × 960 으로 바꾼 뒤 `--save-images` 로 뽑은 것을 씁니다 (정답 파일: 유닛마다 보드 이름, label, 사진 속 상자). 바뀌면 Isaac 이 알립니다.
- 패널 위 유닛은 탭과 프레임에 붙어 있어 ROI 가장자리에 프레임이 보입니다. 이것 때문에 정상이 불량으로 나오면, 학습 사진을 패널에서 잘라 다시 뽑아야 합니다 (Isaac 에 요청).
- 깊이(⑥ `depth`, 32FC1, m)는 ROI 를 같은 칸으로 잘라 씁니다. 사용 여부는 지난번 공지(비전 팀 전달 사항 2 절)대로 비전 팀이 정합니다.

### 시험 (반드시 이 PC 안에서만)

```bash
export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST     # 팀 망 130 에서 시험하지 마세요
```
1. `python3 smt_contract.py` → `결과: PASS`
2. Isaac 없이 배관 시험: `python3 smt_fake_isaac.py --snapshot --auto 2` (회색 사진 + S5) 를 켜고 비전 노드를 켠 뒤
   `python3 smt_contract_check.py --duration 60 --expect S6 -v` → S6 이 패널마다 하나씩, `결과: PASS`. 이때 ⑦ 이 나오지 않아야 합니다 (`ros2 topic echo /vision/result` 조용함)
3. 실제 사진 시험: Isaac 에서 뽑은 패널 사진으로 `python3 smt_fake_isaac.py --snapshot --image panel.png --depth panel_depth.npy --auto 1`. 가짜 셀의 S5 ROI 는 예시값이라 실제 사진과 맞지 않을 수 있습니다. 실제 ROI 시험은 Isaac 과 함께 합니다
4. Isaac 과 함께 (도메인 99, 한 PC 또는 팀이 정한 시험 망): 데모 패널(유닛 1 누락, 유닛 4 파손)에서 S6 이 label [0, 2, 0, 0, 1, 0] 이고, ⑲ 가 웹 `smt.html` 의 "검출 결과" 에 뜨는지
5. 예전 단품 셀(`run_scene.py --vision`)에서 ⑦ 이 지금처럼 나오는지

### 끝나면 보고할 것

- 고친 파일, 실행 명령
- 검사기 결과, 데모 패널의 S6 JSON 한 개
- 패널 한 장 판정 시간(`elapsed_ms`), 유닛별 정확도 (Isaac 정답과 비교할 수 있으면)
- 피듀셜 보정을 했는지, 오차가 얼마인지
- 약속 "팀이 정해 줘야 하는 것" 3 번(사진 크기)과 5 번(신뢰도 기준)에 대한 의견
- 확인하지 못한 것
