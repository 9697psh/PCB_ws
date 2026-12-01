# 미니 SMT 백엔드 에셋 (STEP)

> **v5 로 맞췄다 (2026-12-01).** 배치와 치수는 `docs/smt_reference/smt_cell_layout_v5_notes.md` 를 따른다.
> 아래 "v5 에서 바뀐 것" 을 먼저 읽을 것. 그 아래의 표와 검사 결과는 v1 때의 설명이라 일부는 지금과 다르다.

## v5 에서 바뀐 것

| 무엇 | 지금 |
| --- | --- |
| 배치 | `smt_layout.py` 를 v5 좌표로 다시 썼다. AMR 자리와 트레이 줄·열은 `layout_cfg.py` (받은 파일) 에서 읽는다. 셀 원점의 월드 위치는 v4 공장 안 (-9.78, 6.53) m |
| 없앤 에셋 | `hold_tray`, `tripler_jig`, `ng_tray`, `tripler_kit_tray`, `amr_tray_fixture`, 4 포켓 완제품 트레이, 테이블 가로대. 만드는 함수는 참고용으로 남아 있지만 부르지 않는다 |
| 새 에셋 | `amr_ng_tray`, `amr_repair_tray` (6 포켓, 색만 다르다), `tripler_nest_tray` (위치 결정 핀), `product_tray` (2 포켓), `amr_tray` (블록), `amr_tray_mount` (거치판) |
| 사람이 고친 형상 | `assets/SMT_asset/edited/` 에 있으면 그것을 쓴다: `pico_tray_notched.step` (6 포켓 트레이 3 종이 함께 쓴다. 핑거 홈), `tripler_nest_tray.step`, `amr_tray.step` |
| `amr_tray.step` | Fusion 으로 만든 형상이라 다시 만들지 않는다. `extract_v5_parts.py` 가 `smt_cell_layout_v5.step` 에서 떼어 `edited/` 에 둔다 |
| 판정 3 종 | `smt_dims.DISPOSITION_OF_LABEL` (0 → OK, 1 → NG, 2 / 3 → REPAIR). 데모 패널: 유닛 0, 2, 3, 5 OK / 1 REPAIR / 4 NG |
| 도달 범위 | 노트의 방법으로 바꿨다 (`smt_layout.reach_ratio`: 가장 먼 점까지 수평 거리 ÷ 그 높이의 한계. 0.92 이하면 닿음) |

```bash
cd ~/pcb_ws/isaac/picow_cell/cad
../../../.venv_cad/bin/python extract_v5_parts.py     # 처음 한 번: v5 STEP 에서 amr_tray 를 떼어 낸다
../../../.venv_cad/bin/python make_smt_steps.py       # STEP 25 개 + smt_frames.json + 배치 STEP (약 45 초)
../../../.venv_cad/bin/python compare_v5.py           # 다시 만든 배치가 받은 v5 STEP 과 같은지 (약 1 분)
../../../.venv_cad/bin/python check_smt_steps.py      # 맞춤 검사 (약 1 분)
```

2026-12-01 결과 (이 PC, `~/pcb_ws`):
- `compare_v5.py` **4 / 4 PASS**: 좌표 표의 물체 23 개와 그 밖의 17 개 모두 v5 STEP 과 차이 0.0000 mm. 없앤 것이 배치에 없다. 다른 점은 패널이 놓인 자리 하나 (v5 는 AOI, 여기는 레일 시작)
- `check_smt_steps.py` **49 / 49 PASS** (v1 때는 48): 부품 맞춤 30 + 셀 배치 19. 도달 범위 값이 노트의 표와 같다
  (A → AMR NG r1c0 0.90, REPAIR r1c1 1.03 안 닿음 / B → 완제품 r1c3 0.90, r1c2 1.01 안 닿음)
- AMR (차체 + 트레이 블록) 과 가장 가까운 것: 로봇 A 받침대 발, 60 mm
- v1 원본은 `backup/cad_v1_20261201/` 에 있다

---

혼합 판정 패널 시나리오(02 ~ 14)에 새로 필요한 에셋을 **CadQuery 스크립트로 만든 STEP** 이다.
치수는 모두 [smt_dims.py](smt_dims.py) 한 곳에 있고, 숫자를 고친 뒤 다시 실행하면 STEP 이 새로 만들어진다.
로봇(M0609 두 대), AMR, AOI 검사 박스는 기존 것을 그대로 쓰므로 여기에 없다.

![에셋 한눈에](../assets/SMT_asset/preview/overview.png)

## 환경 STEP (셀 배치대로 조립)

**`assets/SMT_asset/smt_cell_layout.step`** 을 FreeCAD 에서 열면 셀 전체가 실제 자리에 놓여 보인다 (약 47 MB, 여는 데 시간이 걸린다).
배치는 [smt_layout.py](smt_layout.py) 의 `PLACEMENTS` 한 곳에서 정한다 (셀 좌표 mm, 원점 = 매거진 출구 면 한가운데의 바닥). 씬 USD 도 같은 값을 쓴다.

```
  y =    0   [매거진]==AOI 레인 [AOI 박스]==[셔틀]
  y = -260                                [셔틀]==절단 레인 [커팅 박스]==[픽업]        [AMR (y -100)]
  y = -760                 (스크랩함)                         로봇 A   [NG][OK 버퍼]   로봇 B   [검사 박스][보류]
  y = -1260                                                                     [지그][Tripler 공급]
```

- 로봇 / AMR 은 자리 표시다: 받침대(650) + 베이스 원기둥 + **도달 범위 고리(반지름 900, 받침대 윗면 높이)**, AMR 차체 상자 (위에 실제 거치대 `amr_tray_fixture` + 완제품 트레이가 놓인다)
- 시작 상태로 레일 시작 부분(`PANEL_SPAWN`, 패널이 생기는 자리)에 데모 패널(Pico + 헤더 6 장), 공급 트레이에 빈 Tripler 2 장을 같이 놓았다. 매거진은 장식이라 패널을 내보내지 않는다
- 셀 원점의 월드 위치는 `CELL_ORIGIN_WORLD` = (-6.3, -6.2) m (방 안쪽 x -12 ~ 4, y -10 ~ 6). 씬을 만들 때 기존 컨베이어 셀 자리를 대신한다

## 실행

```bash
cd ~/Desktop/pcb_ws/isaac/picow_cell/cad
../../../.venv_cad/bin/python make_smt_steps.py       # STEP 전부 + smt_frames.json + 확인용 조립품 (약 30 초)
python3 render_smt_previews.py                        # 미리보기 그림 preview/*.png (시스템 Python 의 matplotlib)
../../../.venv_cad/bin/python check_smt_steps.py      # 맞춤 검사 (약 1 분)
```

- `~/Desktop/pcb_ws/.venv_cad` = CadQuery 가상환경. 시스템 Python 과 Isaac Python 은 건드리지 않는다.
  다시 만들 때: `python3 -m venv .venv_cad && .venv_cad/bin/pip install cadquery`
- `make_smt_steps.py tripler` 처럼 이름 일부를 주면 그것만 만든다 (이때는 `smt_frames.json` 을 새로 쓰지 않는다).

## 출력 (`assets/SMT_asset/`)

| STEP | 단계 | 원점 | 비고 |
| --- | --- | --- | --- |
| `picow_header.step` | 11 ~ 13 | Pico STEP 좌표 그대로 | 2 x 20 수 핀헤더 (Pico WH 모양). 기존 Pico 보드 15 종 모두에 같은 원점으로 겹친다 |
| `tripler.step` | 10 ~ 14 | 가운데 슬롯 중심, 보드 윗면 | 임시 3 슬롯 캐리어 (88 x 62 mm, 슬롯 간격 25.4, 1 x 20 암 헤더 6 줄, 장착 구멍 4 개, 납땜 꼬리) |
| `panel_2x3.step` | 02 ~ 09 | 패널 한가운데, 윗면 | 프레임 + 탭 24 개(`tab_u<유닛>_<spine/rail><k>`, 따로 숨길 수 있다) + 피듀셜 3 개 + 툴링홀 2 개 + 라벨. 유닛(Pico)은 씬에서 기존 보드 USD 를 얹는다 |
| `edge_rail_lane_aoi.step`, `edge_rail_lane_cut.step` | 02 ~ 05 | 모듈 한가운데의 패스 라인 | 레일 한 쌍 + 벨트(`belt_L`, `belt_R`: 표면 속도를 줄 부품) + 다리. 길이는 `RL_MODULES` |
| `shuttle_carriage.step`, `shuttle_base.step` | 04 | 패스 라인 | 캐리어(짧은 레일)가 베이스의 가이드 위를 y 로 260 mm 움직인다 |
| `cutting_box.step` | 05 | 박스 한가운데의 패스 라인 | 안이 빈 캐비닛. 입구 / 출구, 앞 창, 경광등 3 색(`lamp_*`) |
| `depanel_nest.step` | 04, 05 | 지그 윗면 = 올라온 상태의 패널 아랫면 | 픽업 스테이션 지지 지그. 유닛마다 헤더 홈 2 줄, 툴링홀 핀 2 개 |
| `lift_cylinder.step`, `clamp_jaw.step`, `stopper.step` | 02, 04 | 각 파일 설명 | 리프트 / 팝업형 끝면 클램프 (출구 쪽은 스토퍼 겸용) / 팝업 스토퍼 (움직이는 부품은 `rod`, `jaw` 등 이름이 따로 있다) |
| `ok_buffer.step`, `ng_tray.step` | 06 ~ 12 | 윗면 한가운데 | Pico WH 포켓 2 x 3 (입구 경사, 헤더 홈). 주황 / 빨강 |
| `scrap_bin.step` | 09 | 바닥 한가운데 | 빈 프레임 스크랩함 |
| `tripler_kit_tray.step` | 10 | 윗면 한가운데 | 빈 Tripler 2 장 |
| `tripler_jig.step` | 10 ~ 13 | 윗면 한가운데 | Tripler 조립 지그: 얕은 포켓 + 둥근 핀 / 다이아몬드 핀 + 꼬리 홈 |
| `product_tray.step` | 13, 14 | 몸체 윗면 한가운데 | AMR 위 완제품 ESD 트레이 300 x 200: 조립체 포켓 2 x 2 (입구 경사, 꼬리 홈, 손가락 홈), 둘레 턱 + 아래 발로 쌓기(간격 28), 방향 모따기(-x +y), 밑면 위치 결정 구멍(둥근 + 장공), DataMatrix ID, 피듀셜 2 개 |
| `amr_tray_fixture.step` | 14 | 판 윗면 = 트레이 밑면 | iw_hub 리프트 위 거치대: 기둥 4 개 + 판, 둥근 핀 / 다이아몬드 핀, 코너 가이드 4 곳(입구 모따기), 방향 키 블록, 스윙 클램프 2 개(`clamp_arm_*` 가 턱을 누른다), 트레이 감지 센서 |
| `hold_tray.step` | 13 | 윗면 한가운데 | 실패품 보류 1 자리 |
| `aoi_hood.step` | 03 | 박스 한가운데의 패스 라인 | AOI 박스: 옆벽이 레일 가이드 위에 얹히고 양 끝은 패널 통로(패스 라인 위 25 mm). 천장 카메라(렌즈 260 mm) + 바 조명 2 개 |
| `assembly_hood.step` | 13 | 바닥 한가운데 = 작업대 윗면 | 조립 검사 박스: -x 면이 열려 있어 로봇 B 가 조립체를 넣는다. 천장 카메라 + 링 조명 |
| `magazine_loader.step` | 01 (장식) | 매거진 출구 면 한가운데의 패스 라인 | 움직이지 않는 장식. 패널 6 장이 꽂혀 있다 |
| `table_600x400.step`, `table_400x300.step` | - | 윗면 한가운데 | 트레이 / 지그를 올릴 작업대 (윗면 높이 850) |
| `smt_frames.json` | - | - | 씬 조립에 필요한 기준 좌표 (mm): 포켓 자리, 슬롯 자세 / 접근 높이 / 삽입 깊이 / 허용 오차, 탭 절단 순서, 피듀셜 ... |
| `preview/*.step` | - | - | 확인용 조립품: `panel_demo_preview` (패널 + 데모 보드 6 장 + 헤더), `tripler_assembly_preview` (Tripler + Pico WH 3 장), `amr_tray_preview` (거치대 + 완제품 트레이 + 조립체 4 개) |

- 단위는 모두 mm, z 가 위. **패스 라인** = 레일 벨트 윗면 = 패널 아랫면 (바닥에서 900 mm, `PASS_LINE_H`).
- 부품마다 이름과 색이 붙은 STEP 어셈블리다 (`belt_L`, `tab_u0_spine0`, `lamp_red` ...). 씬을 만들 때 이 이름으로 찾아 물리 / 관절을 붙인다.
- 13 단계 조립 검사 카메라는 STEP 이 없다: 지금 AOI 검사 박스처럼 `build_scene.py` 에서 코드로 만든다 (앞면이 열린 박스 + 천장 카메라).

## 정해 둔 약속

- **데모 패널** (`DEMO_UNITS`): 유닛 번호 = 행 x 3 + 열 (0 번이 -x, -y 쪽). 0 정상, 1 누락(missing2), 2 정상, 3 정상, 4 파손(Break3), 5 정상 = OK 4, NG 2
- **커팅 박스**: 박스 안에서는 탭 메시만 숨기고(겉보기 절단), 출구 뒤 픽업 스테이션에서 지지 지그가 올라와 받친 뒤
  `tabs_in_cut_order` 순서로 유닛-프레임 조인트를 푼다. 유닛의 마지막 탭이 풀리는 순간 그 유닛이 떨어진다
- **Tripler 삽입**: 접근 자세(핀 끝이 소켓 위 5 mm) -> 6 mm 내려 꽂기. 구멍 여유는 한쪽 0.18 mm 이고,
  `TR_TOL_XY` 0.35 mm / `TR_TOL_YAW` 1° 안이면 소켓 입구가 끌어들인다고 보고 자리에 맞춰 FixedJoint 로 체결한다. 밖이면 정렬 실패
- **Pico 방향**: 패널, 버퍼, Tripler 어디서나 USB 가 +y (같은 yaw 로 집고 놓는다)

## 검사 (`check_smt_steps.py`)

실제 Pico W STEP(데모 보드 3 종)과 이 STEP 들을 기준 자리에 놓고, 서로 파고드는지(겹친 부피) 본다.
0.01 mm 보다 얇은 겹침 층은 닿음으로 본다 (Pico STEP 판 두께가 0.9607 mm 라 0.96 보다 0.0007 mm 두껍다).

2026-12-01 결과: **48 / 48 PASS** (부품 맞춤 36 + 셀 배치 12)
- 완제품 트레이: 포켓 4 개에 완성 조립체, 2 단으로 쌓아도 겹침 없음 (조립체 맨 위와 위 트레이 밑면 사이 0.75 mm)
- 거치대: 제자리 트레이는 핀 / 가이드 / 키 블록 / 클램프 팔에 닿기만 한다. 거꾸로(180°) 놓거나 x 로 1.5 mm 어긋나면 걸린다. 클램프 팔 끝이 턱 위(|y| 94, 턱 92 ~ 100)에 온다
- 셀 배치: 놓인 물건 28 개를 솔리드 하나씩 비교해 파고드는 곳 없음 (닿음 제외). AMR 과 가장 가까운 작업대 틈 130 mm
- 로봇 도달 (손목 = 목표 위 150 mm, 어깨 = 받침대 위 150 mm 로 어림): A 는 픽업 6 유닛 + 프레임 / NG / OK / 스크랩함, B 는 OK / 지그 3 슬롯 / 공급 / 검사 박스 / 보류 / 완제품 모두 900 mm 안 (가장 먼 곳 661 mm, B -> 보류 트레이)
- Tripler 슬롯 3 개에 Pico WH 를 끝까지 꽂아도 겹침 없음, 핀 6 mm 삽입 (구멍 바닥까지 1.5 mm 남음), 접근 자세에서도 겹침 없음
- 헤더를 0.16 mm 어긋나게 꽂으면 들어가고, 0.30 mm 어긋나면 소켓에 걸린다 (구멍 여유 0.18 mm 와 맞다)
- 패널 프레임 + 탭과 유닛 6 장 (데모 보드 + 헤더), 이웃 유닛끼리 겹침 없음
- 패스 라인 위 패널(헤더 포함)이 레일 두 모듈 / 셔틀 캐리어 / 커팅 박스 입구를 지나간다. 벨트가 패널 가장자리 3.5 mm 를 받친다
- 지지 지그가 레일 사이로 올라와 패널을 받치고 헤더가 홈에 들어간다. 클램프가 닫혀도 겹침 없음
- OK 버퍼 / NG 트레이 / Tripler 트레이 3 종 / 조립 지그의 모든 자리에 해당 물건이 들어간다. Tripler 를 지그에서 0.3 mm 어긋나게 놓으면 핀에 걸린다
- 빈 프레임이 스크랩함에, 패널이 지금 AOI 카메라 한 장(227 x 170 mm)에 들어간다

Isaac Sim 5.1 CAD 변환기(`omni.kit.converter.hoops_core`, `build_pcb_assets.py` 와 같은 방법)로 22 개 모두 USD 로 바뀌고,
크기(mm), z 위, 부품 이름(`belt_L`, `rod`, `tab_u0_spine0` ...)과 색(재질)이 유지되는 것을 확인했다 (시험 변환이라 저장소에는 USD 를 두지 않았다).

아직 안 한 것: 씬용 USD (m 단위, 충돌 상자, 강체 / 관절, 벨트 표면 속도), 셀 배치와 로봇 도달 범위 확인, 13 단계 검사 박스.
