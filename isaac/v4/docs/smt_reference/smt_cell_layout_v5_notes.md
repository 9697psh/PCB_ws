# smt_cell_layout_v5.step 변경 노트

`smt_cell_layout_v2.step` (Fusion 에서 고쳐 내보낸 파일) 을 바탕으로 조립 트리를 직접 고쳐 만들었다.
AMR 을 옮긴 새 그림(Fusion 화면)은 STEP 으로 받지 못해서, **그림의 배치 의도를 따르되 좌표는 도달 범위 계산으로 정했다.**
`cad/` 의 생성 스크립트(`smt_dims.py`, `smt_layout.py`, `make_smt_steps.py`)는 GitHub 저장소에 없어서 **고치지 못했다.** 맨 아래 "cad/ 에 옮겨야 할 것" 을 반영해야 STEP 과 `cad/` 가 다시 같아진다.

좌표는 모두 셀 좌표 mm (원점 = 매거진 출구 면 한가운데의 바닥).

![위에서 본 그림](smt_cell_layout_v5_top.png)

## v4 에서 바뀐 것

| # | 무엇 | v4 | v5 |
| --- | --- | --- | --- |
| 1 | 테이블 밑 가로대 (`stretcher`) | 테이블 3 개에 하나씩 | **모두 삭제** |
| 2 | AMR 자리 | 라인 쪽 (2230, -100) | **중앙 테이블의 -y 쪽, 두 로봇 한가운데 (1730, -1280).** 로봇 A 가 NG / REPAIR 를 AMR 에 바로 놓는다 |
| 3 | 분류 테이블 위 `ng_tray`, `repair_buffer` | 있음 | **삭제** (AMR 위 트레이에 바로 놓으므로) |
| 4 | 조립 테이블 `table_assy` | (2230, -1260) | **삭제** (AMR 이 그 자리에 온다. 조립은 중앙 테이블에서) |
| 5 | 조립 지그 `tripler_jig` | 조립 테이블 위 | **삭제.** 지그의 위치 결정 핀(둥근 핀 + 다이아몬드 핀)을 Tripler 공급 트레이의 포켓 두 곳에 옮겨 달았다 → `tripler_nest_tray`. Tripler 를 트레이에 둔 채 그 자리에서 조립한다 |
| 6 | 중앙 테이블 | `table_sort` (1730, -760) | `table_center` (1730, -690). +y 로 70 옮김 (AMR 을 로봇 쪽으로 70 더 붙이려고) |
| 7 | 중앙 테이블 위 | 6 포켓 트레이 3 개 | `ok_buffer` (1750, -760) + `tripler_nest_tray` (1920, -760) + Tripler 2 장 |
| 8 | 그 밖 (라인, 로봇 받침대, 스크랩함, 검사 박스와 그 테이블 등) | | 위치·색·이름 그대로 (237 개 비교해 확인) |

v2 → v4 에서 한 것(REPAIR 색, AMR 트레이 블록 정리, 보류 트레이 삭제, 6 포켓 트레이 핑거 홈)은 그대로다.

### 지그를 없앤 이유

지그가 하던 일은 두 가지다: Tripler 의 위치를 정확히 잡는 것, 꽂는 힘을 받치는 것. 공급 트레이의 포켓은 여유가 ±0.8 mm 라 그대로는 위치가 모자라지만, 지그의 핀 두 개를 포켓에 달면 같은 정밀도가 나온다. 그러면 "Tripler 를 지그로 옮기는" 단계(이전 10 번)가 없어지고, 로봇 B 는 Pico 폭(21 mm)만 잡으면 된다. Tripler 의 구멍(지름 2.6)에 핀(지름 2.4)이 들어가는 것은 CAD 로 확인했다 (겹침 0).

## 배치 좌표

| 이름 | x | y | z | 원점 |
| --- | --- | --- | --- | --- |
| `table_center` | 1730 | -690 | 850 | 윗면 한가운데. 600 × 400 (x 1430 ~ 2030, y -890 ~ -490) |
| `ok_buffer` | 1750 | -760 | 866 | 트레이 윗면 한가운데. 돌리지 않음 (보드 긴 변이 y, USB 가 +y) |
| `tripler_nest_tray` | 1920 | -760 | 860 | 트레이 윗면 한가운데 |
| `tripler_0` / `tripler_1` | 1920 | -797.5 / -722.5 | 858 (기판 아랫면) | |
| `amr` | 1730 | -1280 | 0 | 차체 한가운데 바닥 |
| `amr_tray` | 1730 | -1285 | 230 | 블록 바닥 한가운데 (= AMR 리프트 윗면) |
| `amr_tray_mount_r{r}c{c}` | 열 x | 줄 y | 427 | 거치판 윗면 한가운데 |
| `amr_ng_tray_r{r}c0` | 1387.5 | 줄 y | 443 | 트레이 윗면 한가운데 |
| `amr_repair_tray_r{r}c1` | 1620 | 줄 y | 443 | 〃 |
| `product_tray_r{r}c2` | 1840 | 줄 y | 437 | 〃 |
| `product_tray_r{r}c3` | 2072.5 | 줄 y | 437 | 〃 |

- 줄 y: `r0` = -1165 (로봇 쪽), `r1` = -1405 (먼 쪽). 열: `c0`, `c1` 은 로봇 A 쪽, `c2`, `c3` 은 로봇 B 쪽
- `ok_buffer` 포켓 6 개 (트레이 중심 기준): x -30 / 0 / +30, y ±32. 보드 아랫면이 앉는 턱 z 864
- AMR 6 포켓 트레이의 포켓도 같다. 턱 z 441
- `tripler_nest_tray` 포켓 2 개: 트레이 중심 기준 y ±37.5, 턱 z 858. 포켓마다 핀 2 개: 포켓 중심에서 (-40.5, -27.5) 둥근 핀, (+40.5, +27.5) 다이아몬드 핀, 턱 위로 3.2
- Tripler 슬롯 중심: x 1890.6 / 1916.0 / 1941.4 (슬롯 0 / 1 / 2), y 는 Tripler 중심. 소켓 윗면 z 868.1
- `product_tray` 포켓 2 개: 트레이 중심 기준 y ±37.5, 턱 z 435
- 간격: AMR 차체 ↔ 로봇 받침대 발 60, AMR 차체 ↔ 중앙 테이블 75, `ok_buffer` ↔ `tripler_nest_tray` 60

## 자체 검사 (38 / 38 PASS)

- `stretcher`, `hold_tray`, `table_assy`, `tripler_jig`, 테이블 위 `ng_tray` / `repair_buffer`, 옛 이름 `table_sort` / `tripler_kit_tray` 가 없다
- `ok_buffer`, `tripler_nest_tray`: 바닥이 테이블 윗면(850)에 있고 테이블과 겹침 0, 가장자리 여유 51 mm 이상
- Tripler 2 장: 네스트 트레이 턱에 앉고, 핀이 구멍에 들어가 겹침 0
- AMR 차체와 트레이 블록이 로봇 받침대, 중앙 테이블, 검사 테이블, 스크랩함에서 50 mm 넘게 떨어져 있다
- 거치판 8 개는 포켓 바닥(392)에, 트레이 8 개는 거치판 윗면(427)에 앉고 겹침 0
- 닿지 않는 AMR 포켓이 아래 표와 같다 (r1c1, r1c2 두 개)

## 도달 범위

M0609 치수(어깨 높이 135, 위팔 411, 아래팔 368, 손목~플랜지 121 mm)로 계산했다. 받침대 650 mm 라 어깨가 785 mm 에 있고, 도구를 아래로 세우면 손목 중심이 닿는 수평 거리는 `sqrt(779² - 높이차²)` 이다. 도구 길이는 로봇 A 흡착 161 mm, 로봇 B 는 RG2 + 전용 핑거팁 247.5 mm. 비율은 "가장 먼 포켓까지 거리 ÷ 그 높이의 한계" 이고, 30 mm 위(접근 높이)에서 0.92 이하면 닿는 것으로 봤다.

| 로봇 | 대상 | 가장 먼 포켓 | 한계 | 비율 (30 mm 위) | 판정 |
| --- | --- | --- | --- | --- | --- |
| A | 픽업 스테이션 | 529 | 668 | 0.79 (0.82) | 닿음 |
| A | `ok_buffer` | 551 | 690 | 0.80 (0.82) | 닿음 |
| A | 스크랩함 | 286 | 673 | 0.43 | 닿음 |
| A | AMR NG `r0c0` / REPAIR `r0c1` | 476 / 606 | 777 | 0.61 / 0.78 | 닿음 |
| A | AMR NG `r1c0` | 702 | 777 | 0.90 | 닿음 (여유 적음) |
| A | **AMR REPAIR `r1c1`** | 797 | 777 | 1.03 | **안 닿음** |
| B | `ok_buffer` | 511 | 637 | 0.80 (0.83) | 닿음 |
| B | `tripler_nest_tray` 슬롯 6 개 | 341 | 632 | 0.54 (0.56) | 닿음 |
| B | 조립 검사 박스 | 430 | 637 | 0.68 (0.70) | 닿음 |
| B | AMR 완제품 `r0c2` / `r0c3` | 592 / 471 | 778 | 0.76 / 0.61 | 닿음 |
| B | AMR 완제품 `r1c3` | 701 | 778 | 0.90 | 닿음 (여유 적음) |
| B | **AMR 완제품 `r1c2`** | 788 | 778 | 1.01 | **안 닿음** |

**AMR 포켓 8 개 중 6 개가 닿는다** (v4 에서는 4 개). 먼 줄 안쪽 두 개(`r1c1`, `r1c2`)는 어느 로봇도 닿지 않아 예비로 둔다.
더 붙이지 못하는 이유는 AMR 차체(1160 × 660)가 두 로봇의 받침대 발 사이(740)에 들어가지 않아, 받침대 발 아래쪽 선(y -890)보다 위로 올라갈 수 없기 때문이다. 8 개를 모두 쓰려면 트레이 블록의 줄 간격(240)을 줄이거나 블록을 리프트 위에서 로봇 쪽으로 35 mm 당기는 정도로는 모자라고, 안쪽 열을 바깥으로 옮기는 식의 블록 재설계가 필요하다.

중앙 테이블을 +70 옮긴 것은 이 때문이다. 옮기지 않으면 AMR 이 70 mm 더 멀어져 먼 줄 네 개가 모두 0.99 이상이 된다 (가까운 줄 4 개만 쓸 수 있다).

## 확인 안 함

- Isaac Sim 에서 실제 IK / 충돌 검증은 하지 않았다. 위 표는 팔 길이로 계산한 값이다
- AMR 과 받침대 발 사이 60 mm 는 AMR 의 정차 오차를 고려하지 않은 값이다. 정차 오차가 크면 간격을 늘려야 하고, 그만큼 먼 줄이 덜 닿는다
- AMR 자리는 그림을 보고 정했다. Fusion 에서 옮긴 실제 좌표와 다를 수 있다
- 두 팔이 AMR 위에서 가까이 만난다 (`r0c1` 과 `r0c2` 사이 220 mm). 팔끼리의 충돌은 계산하지 않았다
- FreeCAD / Fusion 에서 다시 열어 보지는 않았다. OpenCascade 로 다시 읽어 부품 수·이름·색·위치만 확인했다

## cad/ 에 옮겨야 할 것

1. `smt_layout.py` 의 `PLACEMENTS`: 위 좌표 표대로. `table_sort` → `table_center` (y -690), `table_assy` / `tripler_jig` / `hold_tray` / 테이블 위 `ng_tray` 삭제, `ok_buffer` (1750, -760, yaw 0), `tripler_kit_tray` → `tripler_nest_tray` (1920, -760), `AMR` (1730, -1280), AMR 쪽 17 개. `AMR_TRAY` 는 줄·열 표로 (`tools/layout_cfg.py` 의 `COL_DX`, `ROW_DY`, `COL_KIND`, `UNREACHABLE`)
2. `smt_dims.py`: 테이블 가로대 삭제, `amr_tray` 블록 치수, 거치판 120 × 170 × 35, REPAIR 색, 판정 3 종 (`DEMO_UNITS`: 유닛 1 = REPAIR, 유닛 4 = NG), 네스트 트레이 핀
3. `make_smt_steps.py`: `amr_tray.step`, `amr_ng_tray.step`, `amr_repair_tray.step`, `tripler_nest_tray.step` 추가. `hold_tray.step`, `tripler_jig.step`, `ng_tray.step`, `tripler_kit_tray.step` 삭제. `amr_tray` 는 v5 STEP 에서 떼어 `assets/SMT_asset/edited/amr_tray.step` 으로 둔다. `pico_tray_notched.step`, `tripler_nest_tray.step` 은 받은 파일을 `edited/` 에 두면 된다
4. `smt_frames.json`: `tripler_nest_tray` (포켓, 핀, 슬롯 좌표), `amr_tray.pockets`, `amr_ng_tray`, `amr_repair_tray`, `layout.placements` 갱신. `tripler_jig`, `hold_tray` 삭제. 6 포켓 트레이의 핑거 홈 치수 (`tools/gripper_cfg.py` 의 `NOTCH_*`)
5. `check_smt_steps.py`: 검사 항목이 바뀐다. 검사 개수 42 는 더 이상 맞지 않는다
6. Nav2 지도: AMR 정차 자리가 바뀌었다
