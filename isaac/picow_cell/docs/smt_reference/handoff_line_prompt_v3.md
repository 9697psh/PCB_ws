# 다른 PC 에 넘길 프롬프트 v3: SMT 셀 씬 + 패널 이송 + AMR 트레이 블록

아래 "프롬프트" 부분을 그대로 붙여 넣는다. 그 전에 "넘기기 전에" 를 먼저 한다.

v2 에서 달라진 점 (v5 배치): 테이블 밑 가로대 삭제, **AMR 자리를 중앙 테이블의 -y 쪽으로 옮김**, 로봇 A 가 NG·REPAIR 를 AMR 에 바로 놓음(테이블 위 NG·REPAIR 트레이 삭제), 조립 테이블과 조립 지그 삭제(Tripler 네스트 트레이에서 바로 조립), 중앙 테이블을 +y 로 70. 이전부터 유지: 판정 3 종, AMR 트레이 블록(포켓 8), 보류 트레이 없음, 조립 검사 박스는 설치만, 6 포켓 트레이 핑거 홈.

## 넘기기 전에 (이 PC 에서)

1. `pcb_ws` 폴더를 통째로 복사한다. 빼도 되는 것: `.venv_cad/`, `build*/`, `install*/`, `log/` (다른 PC 에서 다시 만든다)
2. 다른 PC 에서 경로를 확인한다. 이 PC 는 `~/Desktop/pcb_ws` 이고, README 에 적힌 `~/pcb_ws` 는 링크가 없으면 없는 경로다
3. 이번에 받은 파일을 아래 자리에 넣는다
   - `smt_cell_layout_v5.step` -> `isaac/picow_cell/assets/SMT_asset/`
   - `pico_tray_notched.step`, `tripler_nest_tray.step` -> `isaac/picow_cell/assets/SMT_asset/edited/` (6 포켓 트레이 다섯 개, Tripler 네스트 트레이)
   - `rg2_pico_gripper.step`, `rg2_pico_fingertip.step`, `rg2_clearance_check.step` -> `isaac/picow_cell/assets/SMT_asset/gripper/` (로봇 PC 용)
   - `tools/gripper_cfg.py`, `tools/layout_cfg.py` -> `isaac/picow_cell/cad/`
   - `smt_cell_layout_v5_notes.md`, `smt_cell_layout_v5_top.png`, `scenario_prompt_v3.txt`, `robot_b_gripper_note.md` -> `isaac/picow_cell/docs/smt_reference/`
4. 로봇 쪽(06 ~ 13, 이 PC)과 동시에 작업한다면 아래 "파일 나누기" 를 지킨다. 나중에 폴더를 합칠 때 겹치지 않는다

---

## 프롬프트

Isaac Sim 5.1 기반 Pico W PCB 검사 셀 프로젝트를 "미니 SMT 백엔드 / 혼합 판정 패널" 시나리오로 확장하고 있습니다. 프로젝트 이름은 "PicoW 기판 불량 검사 및 tripler 조립과 이력 관리 시스템" 입니다.
이 PC 에서는 **새 셀의 씬 USD 와, 패널 이송(02 ~ 05) 및 AMR 반출(14)** 을 맡아 주세요.
로봇팔 작업(06 ~ 13: 분류와 AMR 적재, 프레임 회수, Tripler 조립, 완제품 적재)은 다른 PC 에서 따로 하고, 나중에 이 작업 결과에 붙습니다.

### 먼저 읽을 것 (저장소 경로는 `pcb_ws/isaac/picow_cell` 기준, 실제 위치를 먼저 확인하세요)

- `docs/smt_reference/scenario_prompt_v3.txt`, `scenario.gif`: 시나리오 전체(02 ~ 14)와 동작 의도. GIF 는 v1 기준이라 AMR 자리, 조립 지그, 보류 트레이 등 배치가 지금과 다릅니다. 순서와 동작 의도만 참고하세요
- `docs/smt_reference/smt_cell_layout_v5_notes.md`: **v5 배치의 좌표 표, 검사 결과, 도달 범위 계산.** 배치에 관해서는 이 문서가 `cad/` 보다 최신입니다
- `docs/smt_reference/robot_b_gripper_note.md`: 로봇 B 그리퍼와 조립 동작, 체결(FixedJoint) 방식. 로봇 PC 몫이지만 트레이 형상에 영향을 줍니다
- `cad/README.md`: 에셋 STEP 목록, 원점 약속, 검사 결과 (v1 기준)
- `cad/smt_dims.py`(치수), `cad/smt_layout.py`(셀 배치), `assets/SMT_asset/smt_frames.json`(포켓·슬롯·탭 절단 순서·피듀셜·배치 좌표, mm)
- 기존 셀: `README.md`, `cell_config.py`, `build_pcb_assets.py`(STEP -> USD 변환 방법), `build_scene.py`, `run_scene.py`(벨트 표면 속도, 트레이 잠금 FixedJoint, 보드 공급, 검사 박스 촬영), `docs/team_interface.md`
- FreeCAD 로 `assets/SMT_asset/smt_cell_layout_v5.step` 을 열면 완성된 배치를 볼 수 있습니다

### 맨 먼저 할 일: cad/ 를 v5 에 맞추기

`smt_cell_layout_v5.step` 은 v2 STEP 을 직접 고친 결과라, `cad/` 의 생성 스크립트와 아직 맞지 않습니다.
`smt_cell_layout_v5_notes.md` 의 "cad/ 에 옮겨야 할 것" 6 항목 (`tools/layout_cfg.py` 에 배치 값이 모여 있습니다)을 `cad/` 에 반영해 주세요.

- CadQuery 가상환경을 만들어 `make_smt_steps.py` 와 `check_smt_steps.py` 를 다시 돌립니다 (`python3 -m venv .venv_cad && .venv_cad/bin/pip install cadquery`)
- 다시 만든 배치 STEP 이 v5 STEP 과 같은지 확인합니다: 노트의 좌표 표에 있는 물체(중앙 테이블 쪽 5 개, AMR 쪽 18 개)의 위치가 0.01 mm 안에서 같고, 노트의 "v4 에서 바뀐 것" 표에서 삭제한 것들이 없어야 합니다
- 검사 개수는 42 에서 바뀝니다. 새 개수와 PASS 여부를 보고해 주세요
- `amr_tray` 블록은 사람이 Fusion 으로 만든 형상입니다. v5 STEP 에서 떼어 `assets/SMT_asset/edited/amr_tray.step` 으로 두고 그대로 쓰세요 (모양을 다시 만들지 않습니다)

### 이미 정해진 것 (바꾸지 마세요)

- 셀 배치는 **v5** 를 따릅니다 (`cad/` 를 v5 에 맞춘 뒤의 `cad/smt_layout.py` 의 `PLACEMENTS`). 셀 좌표 mm, 원점 = 매거진 출구 면 한가운데의 바닥, 월드 오프셋 `CELL_ORIGIN_WORLD` (-6.3, -6.2) m
- **패스 라인**(레일 벨트 윗면 = 패널 아랫면)은 바닥에서 900 mm 입니다. 각 STEP 의 원점은 `cad/README.md` 표에 있습니다
- 커팅 박스는 기계가 없습니다. 박스 안에서는 탭 메시(`tab_u<유닛>_<spine|rail><k>`)만 숨깁니다. 출구 뒤 픽업 스테이션에서 지지 지그가 올라와 받치고 끝면 클램프가 닫힌 뒤, `smt_frames.json` 의 `panel.tabs_in_cut_order` 순서로 유닛-프레임 조인트를 풉니다
- **매거진 로더는 움직이지 않는 장식입니다.** 패널을 내보내지 않습니다
- **패널은 레일 시작 부분에서 생깁니다.** 자리는 `smt_layout.PANEL_SPAWN` = 셀 (61.5, 0, 900.96) mm 이고, 패널 원점(한가운데 윗면) 기준입니다. `smt_frames.json` 의 `layout.panel_spawn` 에도 있습니다
- 생긴 패널은 레일을 타고 AOI 정지 위치 `layout.aoi_stop` (x 330) 까지 갑니다
- 로봇(M0609 두 대)과 AMR(iw_hub)은 기존 에셋을 씁니다. 환경 STEP 의 `robot_placeholder` / `amr_placeholder` 는 자리 표시일 뿐입니다
- **판정은 3 종입니다:** OK(정상) / REPAIR(수리 가능) / NG(불량). 팀 라벨과의 대응은 설정값으로 두고 기본은 NORMAL(0) -> OK, DAMAGED(1) -> NG, MISSING(2) -> REPAIR, MISASSEMBLED(3) -> REPAIR
- 데모 패널: 유닛 0, 2, 3, 5 는 OK, 유닛 1 은 누락(PicoW_missing2) -> REPAIR, 유닛 4 는 파손(PicoW_Break3) -> NG (`smt_dims.DEMO_UNITS`). 모든 Pico 는 수 핀헤더(`picow_header.step`)를 단 상태이고 패널 위에서 USB 는 +y 쪽입니다
- **중앙 테이블 (`table_center`, 1730, -690):** `ok_buffer` (초록, 1750, -760, 돌리지 않음) 와 `tripler_nest_tray` (1920, -760, Tripler 2 장이 핀에 꽂혀 놓임). 두 로봇이 모두 닿는 자리라 `ok_buffer` 를 옮기면 안 됩니다. 테이블 위 `ng_tray` / `repair_buffer`, 조립 테이블 `table_assy`, 조립 지그 `tripler_jig` 는 없앴습니다. 씬과 코드에 만들지 마세요
- **AMR 자리:** 중앙 테이블의 -y 쪽 (1730, -1280), 두 로봇의 한가운데. **AMR 위:** `amr_tray` 블록(포켓 8) + 포켓마다 거치판 + 트레이. 열 c0 = NG(빨강), c1 = REPAIR(노랑) 는 로봇 A 쪽, c2·c3 = 완제품(짙은 초록) 은 로봇 B 쪽. 줄 r0 = 로봇 쪽(y -1165), r1 = 먼 쪽(y -1405)
- **AMR 포켓 8 개 중 `r1c1`, `r1c2` 두 개는 어느 로봇도 닿지 않습니다.** 씬에 두되 "예비" 로 표시하고 적재 대상에서 뺍니다 (`layout_cfg.UNREACHABLE`). `r1c0`, `r1c3` 은 닿지만 여유가 적어 r0 줄부터 채웁니다
- **테이블 밑 가로대(`stretcher`)는 없앴습니다.** 테이블은 윗판 + 다리 4 + 발 4 입니다
- **보류 트레이(`hold_tray`)는 없앴습니다.** 씬과 코드에 만들지 마세요
- **조립 검사 박스(`assembly_hood`)는 설치만 합니다.** 박스와 카메라 prim 은 씬에 만들되, 촬영·토픽 발행·판정에는 쓰지 않습니다
- `src/pcb_interfaces`(팀 공용 메시지)는 고치지 마세요. 새 신호가 필요하면 내부 Python API 로 만들고, ROS 로 꼭 내보내야 하면 `/smt/...` 이름의 std_msgs 토픽으로 하세요. 인터페이스 변경이 필요하면 문서에 제안으로 남겨 주세요 (예: `PcbResult` 에 REPAIR 처분을 싣는 방법)

### 할 일

**1. 씬용 USD 에셋** (`build_smt_assets.py`, 새 파일)
- `assets/SMT_asset/*.step` 을 `build_pcb_assets.py` 와 같은 방법(`omni.kit.converter.hoops_core`)으로 변환합니다. 결과는 `assets/smt/<이름>/<이름>_raw.usd` 와 씬용 `<이름>.usd` 입니다
- 씬용 USD 는 m 단위이고, 원점은 STEP 과 같습니다
- `assets/SMT_asset/edited/<같은 이름>.step` 이 있으면 그것을 먼저 씁니다 (사람이 FreeCAD / Fusion 으로 고친 파일. `amr_tray` 가 여기에 해당합니다)
- **충돌은 메시가 아니라 상자로 넣습니다.** 얇은 판에 메시 충돌을 쓰면 튀거나 뚫립니다. 기존 트레이 방식(바닥 + 벽 상자)을 따르고, 치수는 `smt_dims.py` 를 읽어 만듭니다. 특히:
  - 레일: 벨트 2 줄(`belt_L` / `belt_R`)과 가이드
  - 포켓 트레이(6 포켓 트레이, 완제품 트레이, Tripler 네스트 트레이) / 지지 지그: 바닥과 벽. 네스트 트레이의 위치 결정 핀 4 개는 보이는 메시만 두고 충돌은 넣지 않습니다 (Tripler 는 조립하는 동안 FixedJoint 로 고정)
  - `amr_tray` 블록: 포켓 8 개의 바닥과 벽 (가운데 뚫린 창은 충돌에서 빼도 됩니다)
  - 패널 프레임
- **6 포켓 트레이는 한 형상을 색만 바꿔 씁니다** (`ok_buffer`, `amr_ng_tray`, `amr_repair_tray`). 형상이 바뀌면 다섯 개(테이블 1 + AMR 4)가 함께 바뀌도록 하나의 치수 정의에서 만드세요. **포켓 양옆에 핑거 홈이 있습니다** (로봇 B 의 RG2 핑거용. 로봇 B 가 집는 것은 `ok_buffer` 뿐이지만 같은 형상을 씁니다. 치수는 `gripper_cfg.py` 의 `NOTCH_*`, 설명은 `robot_b_gripper_note.md` 5 절). 충돌 상자를 만들 때 홈 구간의 포켓 사이 벽은 빼야 합니다. 안 빼면 핑거가 벽에 부딪칩니다
- **움직이는 부품**은 관절과 함께 만듭니다:
  - 셔틀 캐리어 (y prismatic, 260 mm)
  - 리프트 (z)
  - 팝업 클램프(`jaw` + `pad` + `rod`, z 로 `CLAMP_DROP` 25 mm)
  - 스토퍼 `rod`
- **패널:**
  - 프레임 + 탭 + 유닛 6 장(기존 `assets/pcb/*/` 보드 USD + 헤더)으로 조립합니다
  - 기존 보드 USD 에는 핀이 없습니다. 유닛마다 `picow_header` 를 자식으로 붙입니다: 보이는 메시(스페이서 2 + 핀 40)와, 충돌은 스페이서 자리의 상자 2 개만. 핀 하나하나에는 충돌을 넣지 않습니다
  - 이송 중에는 강체 하나로 움직이고, 픽업 스테이션에서 "프레임 + 유닛 6 강체 + FixedJoint" 로 바꿉니다 (얇은 판과 조인트가 많으면 레일 위에서 불안정합니다)
  - 보드는 `sleepThreshold = 0` 으로 둡니다 (기존 셀에서 확인한 문제: 잠든 보드는 벨트가 다시 돌아도 따라가지 않습니다)

**2. 씬 조립** (`build_smt_scene.py` -> `scenes/smt_cell.usd`, 새 파일)
- 기존 `build_scene.py` / `scenes/picow_cell.usd` 는 그대로 둡니다 (기존 데모가 계속 돌아야 합니다)
- 바닥, 벽, iw_hub, ROS 그래프 sublayer 는 기존 방식을 따릅니다. 새 셀은 기존 컨베이어 셀 자리를 대신합니다
- `PLACEMENTS`(v5) 대로 배치합니다. 로봇 받침대와 M0609 두 대는 `ROBOT_A` / `ROBOT_B` 에, 받침대 높이 650 으로 둡니다. 로봇 A 는 기존 흡착 그리퍼 에셋(`m0609_suction`)을 씁니다. 로봇 B 는 RG2 + 전용 핑거팁(`rg2_pico_gripper.step`, 도구 길이 247.5 mm)을 쓸 예정이고 그 에셋은 로봇 PC 가 만듭니다. 지금은 같은 흡착 에셋을 자리 표시로 두고 prim 경로만 바꿔 끼울 수 있게 합니다
- **AOI 카메라:** `aoi_hood` 안에 USD 카메라를 만듭니다. 렌즈는 패스 라인 위 260 mm, 640 x 480, 24 mm 렌즈로 기존과 같습니다
- **조립 검사 카메라:** `assembly_hood` 안에 같은 설정의 카메라 prim 만 만들어 둡니다. 렌더 제품과 그래프는 연결하지 않습니다 (조립 검사는 나중에 13 단계 앞에 붙입니다)
- **Nav2 지도:** 새 배치로 다시 만듭니다. AMR 정차 위치는 `smt_layout.AMR` 입니다

**3. 라인 제어** (`smt_line.py`, 새 파일. `run_smt_scene.py` 에서 매 스텝 부른다)

| 단계 | 동작 |
| --- | --- |
| 02 | `line.spawn_panel()` 로 레일 시작 부분(`PANEL_SPAWN`)에 데모 패널을 만든다. 스폰 자리에 다른 패널이 있으면 거부한다. 레일 벨트(표면 속도) 로 AOI 스토퍼까지 이송한다. 스토퍼가 올라와 있다가, 촬영 후 내려간다 |
| 03 | AOI 사진 한 장을 찍는다. 피듀셜 3 개(`panel.fiducials`)로 패널 위치를 보정한 값을 저장한다. 유닛별 판정(OK / REPAIR / NG)과 원인 라벨은 우선 `DEMO_UNITS` 정답으로 채워 `panel_id` / `unit_index` 에 연결한다 (비전 모델 연결은 나중에) |
| 04 | 셔틀이 AOI 레인에서 패널을 받아 y 로 260 mm 옮긴다. 절단 레인이 "받을 준비 됨" 일 때만 넘긴다 (SMEMA 처럼 ready / available 두 신호) |
| 05 | 패널이 커팅 박스를 통과한다. 박스 안에서 정해진 시간 머물며 탭을 숨긴다. 픽업 위치에서 출구 클램프(스토퍼 겸용)에 멈추면 순서대로: 리프트 상승 -> 입구 클램프 상승·닫힘 -> 고정 완료 신호 -> 탭 순서대로 조인트 해제 -> "픽업 가능" |
| 14 | **AMR 은 패널이 들어오기 전에 먼저 도킹하고 트레이 블록과 트레이 8 개를 잠가 둔다** (로봇 A 가 분류하면서 AMR 에 바로 놓기 때문. 기존 `lock_tray` 방식). 도킹, 트레이 제자리, 잠금, 두 로봇이 AMR 위에서 물러남이 모두 확인될 때만 반출한다 |

- 로봇 PC 가 쓸 수 있게 아래 API 를 만들어 주세요. 이름을 바꾸면 문서에 적어 주세요:
  - `line.spawn_panel(units=DEMO_UNITS)`: panel_id 를 돌려준다. 스폰 자리가 비어 있지 않으면 거부
  - `line.state`: 단계 이름
  - `line.pick_ready()`: 픽업 스테이션 고정 + 조인트 해제 완료
  - `line.unit_prim(i)`
  - `line.unit_result(i)`: `{"disposition": "OK" | "REPAIR" | "NG", "label": 0 ~ 3, "board_id": "<panel_id>-<unit_index>"}`
  - `line.mark_unit_picked(i)`: 같은 유닛 중복 픽업 금지. 이미 집은 유닛이면 False
  - `line.frame_prim()`, `line.mark_frame_removed()`: 클램프·리프트가 내려가고 다음 패널을 받을 수 있다
  - `amr.dock()`, `amr.is_docked()`, `amr.lock_tray(bool)`, `amr.tray_locked()`, `amr.depart()`: 잠기지 않았거나 도킹 전이면 거부하고 이유를 돌려준다
  - `amr.slots(kind=None)`: 쓸 수 있는 트레이 자리 목록. kind 는 `"product"` / `"ng"` / `"repair"`. 닿지 않는 자리(`r1c1`, `r1c2`)는 빼고, r0 줄을 먼저 돌려준다 (예: `["r0c0", "r1c0"]`)
  - `amr.tray_prim(slot)`, `amr.pocket_pose(slot, pocket)`: 로봇이 놓을 자리의 월드 자세
  - `amr.place_allowed(kind)`: 도킹 + 그 종류 트레이 제자리 + 잠금 + 빈 포켓 있음일 때만 `(True, slot, pocket)`. 아니면 `(False, 이유)`. **로봇 A (NG / REPAIR) 와 로봇 B (완제품) 가 모두 놓기 전에 확인한다**
  - `amr.robots_clear(bool)` / `amr.depart()`: 로봇 PC 가 "두 팔이 AMR 위에서 물러났다" 를 알려 주기 전에는 반출을 거부한다
  - `amr.mark_placed(slot, pocket, item_id)`: 포켓 점유 기록. 이미 찬 포켓이면 False
  - `amr.tray_present(slot=None)`: 트레이가 제자리에 있는지. slot 을 안 주면 쓰는 자리 전부
- 로봇 없이도 돌아가는 모드(`--no-robot`)를 만들어 주세요:
  - 로봇 PC 대신 유닛과 프레임을 "치운 것으로" 처리한다
  - AMR 은 처음부터 도킹·잠금 상태로 기다리다가, 유닛과 프레임이 치워지면 반출까지 끝까지 돈다

### 확인 (화면 없이 도는 자체 점검 `smt_selftest.py`, 결과는 PASS / FAIL 로)

**배치**
- 씬의 `table_center`, `ok_buffer`, `tripler_nest_tray`, Tripler 2 장, `amr` 과 AMR 쪽 17 개 물체가 v5 좌표 표와 0.1 mm 안에서 같다
- `hold_tray`, `table_assy`, `tripler_jig`, 테이블 위 `ng_tray` / `repair_buffer`, 테이블 가로대가 씬에 없다. `assembly_hood` 카메라는 있지만 렌더 제품이 연결돼 있지 않다
- AMR 차체와 로봇 받침대, 중앙 테이블 사이가 50 mm 넘게 떨어져 있다

**라인**
- 스폰한 패널이 레일 위에서 기울거나 떨어지지 않는다
- 스폰 자리가 차 있으면 두 번째 `spawn_panel` 이 거부된다
- 패널이 AOI 스토퍼에서 촬영 위치 ±2 mm 안에 멈추고 사진이 저장된다
- 피듀셜 보정값이 실제 위치와 0.5 mm 안이다
- `unit_result` 가 데모 패널에서 OK 4, REPAIR 1, NG 1 을 돌려준다
- 셔틀 인계 중 패널이 레일·가이드와 부딪치지 않고, 수신 준비 전에는 넘기지 않는다
- 커팅 박스를 지나면 탭 24 개가 모두 숨겨져 있다

**픽업 스테이션**
- 패널이 픽업 위치 ±1 mm 에 멈춘다
- 조인트를 모두 푼 뒤 5 초 동안 유닛 6 장이 지지 지그 위에서 1 mm 넘게 움직이지 않는다
- 이미 집은 유닛은 `mark_unit_picked` 가 False 를 돌려준다

**AMR**
- 도킹 전 / 잠금 전 / 트레이가 제자리에 없을 때는 `depart()` 와 `place_allowed()` 가 거부한다
- `amr.slots()` 가 `r1c1`, `r1c2` 를 돌려주지 않는다. 같은 포켓에 `mark_placed` 를 두 번 하면 두 번째는 False 다
- `robots_clear(True)` 전에는 `depart()` 가 거부한다
- 잠근 뒤 주행 중 트레이 블록과 트레이 8 개가 1 mm 넘게 밀리지 않는다

**기존 셀**
- `run_scene.py --headless --test` 가 여전히 PASS 다

### AMR 트레이 블록: 바꿔 끼울 수 있게

AMR 위의 블록(`amr_tray`), 거치판(`amr_tray_mount`), 트레이는 사람이 Fusion 으로 잡은 1 차 형상입니다. 위치 결정 핀, 안내 경사, 트레이 감지, 클램프, 방향 키, 트레이 ID 는 아직 없고 나중에 다듬습니다. 먼 줄이 닿지 않는 문제 때문에 블록 모양이 바뀔 수도 있습니다.

- **모양에 묶이지 않게:** 블록, 거치판, 트레이를 각각 따로 바꿔 끼울 수 있는 prim / USD 로 둡니다
  - 예: `/World/SMT/AMR/TrayBlock`, `/World/SMT/AMR/Mount_r0c0`, `/World/SMT/AMR/Tray_r0c0`
  - 치수와 자리는 코드에 숫자로 넣지 말고 `smt_frames.json` (`amr_tray`, `layout.placements`) 과 `smt_layout` 의 줄·열 표에서 읽습니다. 줄 수와 열 수가 바뀌어도 코드를 고치지 않게 합니다
- **잠금은 `amr.lock_tray()` 안에 감춥니다.** 지금은 기존 셀처럼 FixedJoint 로 잠급니다 (리프트 - 블록 1 개, 블록 - 트레이 8 개). 나중에 "클램프가 닫힌 뒤 FixedJoint" 로 바뀌어도 `amr.*` API 이름과 동작(도킹·잠금 전 거부)은 그대로 유지합니다
- **트레이 감지:** `amr.tray_present()` 는 지금은 위치 비교(자리에서 2 mm 안)로 충분합니다. 나중에 센서로 바꿉니다
- 형상을 다듬는 데 시간을 쓰지는 마세요

### 지켜 주세요

- 새 파일 위주로 작업하고, 기존 파일은 꼭 필요한 곳만 고칩니다. 고친 곳은 보고에 적어 주세요
- `cad/` 의 치수나 배치를 v5 와 다르게 바꿔야 하면 바꿔도 됩니다. 다만 다음을 지켜 주세요:
  - `make_smt_steps.py` 와 `check_smt_steps.py` 를 다시 돌리고 모든 검사가 PASS 인지 확인합니다
  - 두 로봇의 도달 범위를 노트의 방법으로 다시 계산해 "닿음" 인지 확인합니다
  - 무엇을 왜 바꿨는지 적어 주세요
- 로봇 PC 와 겹치지 않게 **로봇 제어(06 ~ 13) 파일은 만들지 마세요.** 위 API 까지만 만듭니다
- 확인하지 못한 것은 "확인 안 함" 으로 따로 적어 주세요

### 끝나면 보고할 것

- 바꾸거나 만든 파일 목록
- 실행 명령 (씬 만들기, 실행, 자체 점검, `--no-robot` 데모)
- 자체 점검 결과 (항목별 수치)
- 확인하지 못한 것
- 로봇 PC 가 알아야 할 것: API, 좌표, 타이밍

---

## 파일 나누기 (두 PC 가 동시에 작업할 때)

| 이 프롬프트를 받는 PC (라인 / AMR) | 로봇 PC (06 ~ 13) |
| --- | --- |
| `build_smt_assets.py`, `build_smt_scene.py`, `smt_line.py`, `run_smt_scene.py`, `smt_selftest.py`, `assets/smt/`, `scenes/smt_cell.usd` | 로봇 분류 / 조립 / AMR 적재 / 공유 구역 상호 배제 파일 (새 파일), `smt_line.py` 의 API 를 부르기만 한다 |
| `cad/` 를 v5 에 맞춘다. 그 뒤 바꾸면 보고에 적는다 | `cad/` 를 바꾸면 상대 PC 에 알린다 |
| 중앙 테이블의 `ok_buffer`, `tripler_nest_tray` 는 씬에 놓고 포켓·슬롯 좌표를 `smt_frames.json` 에 둔다 | `ok_buffer` 의 포켓 점유 기록, 두 공유 구역(`ok_buffer`, AMR 트레이 블록)의 상호 배제 |
| AMR 은 `amr.*` API 와 바꿔 끼울 수 있는 prim 까지. 6 포켓 트레이는 핑거 홈이 있는 형상으로 만든다 | **로봇 B 그리퍼 에셋** (RG2 + 전용 핑거팁), 조립 체결(FixedJoint). 핑거 치수를 바꾸면 홈 치수도 함께 바꾸고 상대 PC 에 알린다 |
