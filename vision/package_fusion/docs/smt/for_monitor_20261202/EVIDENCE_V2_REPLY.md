# 비전 → 시스템 모니터: 근거 v2 답변 (`poly_px` + 질문 1 ~ 6) — 2026-12-02

요청서: `PROMPT_VISION_EVIDENCE_V2.md` (시스템 모니터 yuchan → 비전)

## 0. 요약

- `/smt/vision/board_3d` 는 만들지 않았다 (요청대로)
- S6 `units[].defects[]` 에 **`poly_px`** 를 넣었다. 약속 파일은 그대로, `smt.check` = `[]`
- 패널당 **약 +3.0 KB** (데모 패널: 9.0 KB → 12.0 KB, 다각형 23 개)
- 아래 3 절 질문의 답에서 **요청서의 가정과 다른 것 두 가지**가 있다:
  `evidence` 값은 `"S"` / `"D"` / `"SD"` 이고, `result` 값은 `NORMAL` / `REPAIRABLE` / `SCRAP` 이다.
  측정값 칸 이름도 `measured` / `limit` 가 아니라 `value` / `unit` / `x_ok` / `x_ng` 다

## 1. `poly_px` (고친 파일, 실행)

- 고친 파일: `~/vision/package_fusion/src/pcb_inspection_ros/pcb_inspection_ros/evidence.py`
  (`poly_field()` 추가, `explain()` 에서 `defects[].poly_px` 채움. 백업 `evidence.py.before_poly_20261202`)
- 좌표: `box_px` 와 같은 **⑥ 패널 사진 픽셀** (정수). 닫힌 다각형 (마지막 점 → 첫 점)
- 모양: 조각 하나면 `[[x, y], ...]`, 여러 개면 `[[[x, y], ...], ...]` (주로 파손 손상 자리가 여러 조각일 때)
- 무엇의 다각형인가
  - 부품 측정(이탈·회전·들뜸·가라앉음·기울기)·누락: 그 **부품 자리**(깊이 골든의 슬롯 마스크) 윤곽
  - 파손·눌린 부품: 깊이가 찾은 **손상 자리** 윤곽
  - 휨: 보드 네 꼭짓점
  - 사진(YOLO)만 찾은 불량(`seg_*`): **넣지 않음** → `box_px` 로 칠해 주세요
- `box_px` 는 다각형을 감싸는 사각형이라 둘이 서로 맞는다

```bash
source /opt/ros/jazzy/setup.bash && source ~/vision/package_fusion/install/setup.bash && source ~/venvs/pcb/bin/activate && ros2 run pcb_inspection_ros inspection_node
```

## 2. 시험 (도메인 99, 이 PC 안)

- 입력: 녹화 패널 `out_pictur/20261202/raw_replicator_1280x960_test200/aoi_panel_303` (1280 × 960 + 깊이, 정답 있음)
  - S5 는 Isaac 처럼 **명목값**(패널 정위치)으로 만들어 보냄 → 노드가 피듀셜로 실제 어긋남을 찾음
- 결과
  - `smt.check(UNIT_RESULTS, …)` = `[]`
  - label `[1, 0, 0, 3, 0, 2]` = 정답 `[1, 0, 0, 3, 0, 2]` (Break1 / 정상 / 정상 / incline 5° / 정상 / missing4)
  - 피듀셜 보정 dx −0.93 mm, dy −0.76 mm, 회전 0.27° (녹화 정답: x −0.76 mm, y +0.63 mm (위 +), yaw −0.26°)
  - 판정 시간 약 1.3 초 (첫 패널, 모델 준비 포함)
- S6 JSON 한 개: `docs/smt/demo_s6_panel303.json`
- 다각형을 사진에 그린 확인 그림: `docs/smt/demo_poly_check_panel303.png`

## 3. 질문 답

### 3-1. `defects[].cls` 값

`cls` = `"<category>:<part>:<type>"` 문자열이다 (예: `"assembly:rf_shield:tilt"`, `"missing:button:missing"`, `"break:board:break"`).
같은 정보가 따로 칸으로도 있으니 **색은 `type` 칸으로 정하는 것을 권한다** (cls 를 쪼갤 필요 없음).

| 뜻 | 색 (요청서) | `type` 값 | `category` 값 |
|---|---|---|---|
| 부품 누락 | 파랑 | `missing` | `missing` |
| 이탈 · 회전 | 주황 | `shift`, `rotate` | `assembly` |
| 기울기 · 들뜸 | 노랑 | `tilt`, `lift` | `assembly` |
| 가라앉음 | 보라 | `sink` | `assembly` |
| 파손 | 빨강 | `break` | `break` |
| 휨 | 분홍 | `warp` | `warp` |
| 사진으로만 찾은 불량 | 청록 | `seg_missing`, `seg_break`, `seg_assemble_error` | 그 범주 |
| (추가) 눌린 부품 | 보라 권장 | `pressed_in` | `assembly` |

- `broken` 은 쓰지 않는다 (예전 단품 모델의 YOLO 클래스 이름. 패널 판정에는 안 나온다)
- `part` 값: `rf_shield`, `mcu`, `usb`, `button`, `smps`, `xtal`, `diode`, `slot_<번호>` (이름 없는 작은 부품), `board`. 한글은 `part_ko`
- ⚠️ 데모 그림에서 보면 깊이 골든의 `button`(네모 부품)과 `smps`(타원 부품) 이름이 **서로 바뀐 것 같다**. 모델 쪽 슬롯 이름 문제라 확인 중. 색칠에는 영향 없음

### 3-2. `evidence` 값

| 값 | 뜻 | 화면 |
|---|---|---|
| `"S"` | 사진(YOLO 세그)만 | S |
| `"D"` | 깊이만 | D |
| `"SD"` | 둘 다 | S·D |

- `"depth"` / `"image"` 라는 값은 없다
- 불량의 `score`(0 ~ 1)는 이 근거로 정해진다: `SD` 0.9, `D` 0.7, `S` 0.6. 불량 항목 자체의 점수(0 ~ 100)는 `item_score`

### 3-3. `scores`

- 키는 **고정**: `missing`, `assembly`, `break`, `warp`, `anomaly` (이 순서로 그리면 된다)
- 값 0 ~ 100, **경계 40** (40 이상이면 그 범주 불량)
- `anomaly` 는 "설명 안 되는 이상" 메모라 **판정에 쓰지 않는다** (막대는 회색 등으로 구분 권장)
- `panel_method:=unit_crop` (예전 방식)으로 돌리면 `scores` · `result` 칸이 없다. 기본은 융합 모델이라 늘 있다

### 3-4. `result`

- 값은 **`NORMAL` / `REPAIRABLE` / `SCRAP`** (`OK` / `REPAIR` / `NG` 아님)
- 대응: NORMAL ≈ OK, REPAIRABLE ≈ REPAIR (label 2 누락, 3 조립불량), SCRAP ≈ NG (label 1 파손·휨)
- 참고용으로만 쓰는 것 맞다. 처분은 시스템 모니터가 label 과 confidence 로 정한다

### 3-5. 점수 계산식 (도움말용)

```
항목 점수 = 100 × clip((측정값 − 정상 기준) / (불량 기준 − 정상 기준), 0, 1)
범주 점수: 누락 = min(100, Σ 빠진 부품의 중요도 × 100) · 조립 = 부품별 이탈/회전/들뜸/가라앉음/기울기 점수의 최댓값
          파손 = 손상 면적 점수 × 1.5 (가장자리·부품 위면) · 휨 = 휨·비틀림 점수의 최댓값
          사진(YOLO) 점수 = 100 × clip((확신도 − 0.25) / (0.60 − 0.25), 0, 1), 범주마다 깊이 점수와 큰 쪽
          (깊이가 아무 불량도 못 찾았으면 사진 확신도 0.70 이상일 때만 사진 점수를 인정)
판정: 파손·휨 ≥ 40 → 폐기 / 누락·조립 ≥ 40 → 수리 / 모두 40 미만 → 정상
```

한 줄 버전: "항목마다 측정값을 정상 기준~불량 기준 사이에서 0 ~ 100 점으로 바꾸고, 범주마다 가장 큰 점수(누락은 합)를 씁니다. 40 점 이상이면 그 범주 불량입니다."

### 3-6. 측정값 칸과 단위

칸 이름: `value` (측정값), `unit` (단위 글자), `x_ok` (정상 기준), `x_ng` (불량 기준). 단위가 칸 안에 들어 있으니 그대로 표시하면 된다.

| `type` | `value` 의 뜻 | `unit` | `x_ok` / `x_ng` |
|---|---|---|---|
| `shift` | 부품 위치 이탈 | `mm` | 있음 |
| `rotate` | 부품 회전 | `°` | 있음 |
| `lift` | 부품 들뜸 | `mm` | 있음 |
| `sink` | 부품 가라앉음 | `mm` | 있음 |
| `tilt` | 부품 기울기 | `°` | 있음 |
| `missing` | 그 자리 높이가 낮아진 정도 | `mm` | `x_ok` = null, `x_ng` = 그 부품 높이 |
| `break` · `pressed_in` | 손상 면적 / 보드 면적 | `%` | 있음 (%) |
| `warp` | 휨·비틀림 중 큰 값 | `%` | 있음 |
| `seg_*` | YOLO 확신도 | `conf` | 0.25 / 0.60 |

- 기준(`x_ok`, `x_ng`)은 부품마다 다르다 (모델이 정상 보드로 정한 값)
- 사람이 읽는 한 줄: `defects[].text`, 유닛의 `reason`

## 4. 바로잡은 것 확인

- ⑥ QoS: 비전 노드는 RELIABLE + TRANSIENT_LOCAL, **depth 10** 으로 구독한다 (맞음)
- S6 `reason` 이름 겹침: 비전은 지금 이름 그대로 둔다 (시스템 모니터가 `evidence` 칸으로 따로 저장)
