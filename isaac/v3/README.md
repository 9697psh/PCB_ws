# PCB 공장 (Isaac Sim 5.1) — 벨트 구간 + 분기 (팀 규약 v0.3 A단계)

> **v3 보관 폴더 (2026-12-04 정리).** 최종 버전은 [../v4/](../v4/README.md) 다. 에셋 빌더 (`build_assets.py`, `build_pcb_assets.py`), Nav2 스크립트 (`nav2_params.yaml`, `run_nav2.sh`, `amr_trip_test.py`) 는 v4 쪽에만 있고 v4 에 맞게 바뀌었다. v3 시점 그대로의 코드는 git 커밋 `3f03e6c` 에 있다. `assets` 는 `../v4/assets` 를 가리키는 링크다. 정리한 뒤 이 폴더에서 실행해 보지는 않았다.

![라인 1](docs/factory_line1.png)

라인 3 개가 있는 PCB 검사·분류 공장. 지금은 **라인 1 (남쪽, 투입 장비를 볼 때 왼쪽) 만 Pico W 용으로 쓴다**.
예전 셀(스토퍼 방식, `picow_cell.usd` + `walls.usd`)과 그 스크립트, 예전 README 는 `../v1/` (v1 폴더) 에 있다
(GUI 로 만든 원본 공장: `../v1/scenes/PCB_factory_gui_original.usd`).

```
 투입 장비 ──[검사 박스]──── MAIN ────▶ 분기 문 ──── PICK ────▶ [로봇팔 앞 정지점] ── 팔 ──▶ AMR 트레이 (0 정상 / 2 수리-누락 / 3 수리-조립 불량)
                                         │
                                         └── BRANCH (내려가는 벨트) ──▶ 폐기 상자 (떨어져 쌓임)
```

**처리 규칙 (v3, 2026-11-30)**: 정상(0)과 수리 가능(2 누락, 3 조립 불량)은 직진해 로봇팔 앞에 서고 팔이 트레이에 담는다. 폐기(1)는 분기 벨트로 흘러 폐기 상자에 떨어진다. 규칙은 `cell_config.ROUTE_OF_LABEL` 한 곳에 있다. 전체 흐름은 [docs/scenario.md](docs/scenario.md). v2 까지는 반대였다 (정상이 분기 → 상자, 불량을 팔이 담음): 브랜치 `v2`, 폴더 `../picow_cell_v2_20261130`.

| 구간 | 번호 (④ zone) | 범위 | 현장(Isaac)이 바로 세우는 때 |
| --- | --- | --- | --- |
| MAIN | 1 | 투입 → 검사 박스 → 분기 | 검사 촬영 (0.5 초), 분기 앞에서 경로를 모를 때 / 앞 보드와 경로가 다를 때 |
| PICK | 2 | 분기 → 로봇팔 앞 정지점 | 보드가 정지점의 **스토퍼**에 닿아 0.25 초 동안 안 움직이면 (그동안 벨트가 밀어 보드가 반듯해진다) |
| BRANCH | 3 | 분기 → 폐기 상자 | 없음 (PICK 이 서 있어도 따로 돈다) |

벨트는 **명령**(시스템 모니터 ④ / 데모)과 **현장 정지**를 따로 들고, "명령이 켜짐 + 현장 정지 없음" 일 때만 돈다.

## 공장 배치 (월드 좌표 m, 바닥 z = 0, 북쪽 +y)

![전체](docs/factory_overview.png)

| 무엇 | 값 |
| --- | --- |
| 건물 | Isaac 모듈 창고 조각 0.5 배, 5 m 칸 격자. x -14 ~ 6, y -3.5 ~ 21.5 (계단 모양), 벽 높이 약 5 m. 기둥은 모두 끔. **지붕과 천장 쪽 구조물은 뗐다** (`cfg.FACTORY_ROOF = False`. 바닥에서 4 m 위에만 있는 것 전부: 지붕, 천장 판, 트러스, 배관, 환기 덕트, 등기구 모형. 위에서 안이 그대로 보인다). 빛을 내는 천장 조명(`/World/Factory/CeilingLights`, z 4.2, 17 개)은 남아 있다 |
| 라인 1 / 2 / 3 중심선 | y 0 / 5 / 10. 벨트 x -13.6 (투입 장비 안) ~ -6.6, 벨트 윗면 0.8905 |
| 검사 박스 (촬영 위치) | x -11.15 |
| 검사 카메라 (탑뷰) | `InspectionBox/Camera`. 벨트 위 0.26 m 에서 수직으로 본다. 640 x 480, 초점 66 mm → 보이는 범위 82.5 x 61.9 mm, **1 픽셀 = 0.129 mm**. 보드(21 x 51 mm)가 약 164 x 398 px 로 사진 높이의 83 % 를 채운다 (`cfg.INSPECT_CAMERA_FOCAL`) |
| 분기 문 회전축 / 경로 결정선 | x -10.35 / x -10.8 (이 앞에서 경로가 있어야 한다) |
| 로봇팔 앞 정지점 | x -8.05 (라인 y), 보드 윗면 z 0.8915. 스토퍼 막대(`BeltStopper`, 벨트 위 2 mm)는 x -8.0365 |
| 로봇 (M0609 + 흡착) | (-8.05, 라인 y + 0.5), 받침대 0.65 m. 라인마다 1 대 (라인 2, 3 은 대기 자세로 서 있음) |
| 폐기 상자 | 내려가는 벨트 끝 아래 빨간 상자 `ScrapBin` (라인 1: (-7.76, -2.13)) |
| AMR 3 자리 (`cfg.AMR_DOCKS`) | (-7.793, 1.25) / (-7.793, 6.25) / (-7.793, 11.25), yaw 0. AMR 1 대는 라인 1 자리에서 시작 |
| 출하장 / 트레이 교체대 | x 1.4 ~ 5.6, y 12 ~ 21.1 (동쪽 벽 셔터 문) / (3.2, 20.7) |
| AMR 통로 | 바닥 노란 선 (-6, 3) → (-2.8, 3) → (-2.8, 13) → (1.4, 13). 갈림길 (-2.8, 3) 에서 직진하는 파란 선 → 수리 구역 |
| 수리 구역 (`cfg.REPAIR_AREA`) | x 1.9 ~ 4.8, y 0.9 ~ 3.6 (동쪽 빈 바닥, 파란 선). 수리대 (3.24, 1.6) |
| AMR 이 서는 자리 (`cfg.AMR_STOPS`) | `line1` (-7.793, 1.25, 0°) / `shipping` (2.943, 19.6, 180°) / `repair` (3.5, 3.0, 0°). 트레이 0 → 출하장, 2 / 3 → 수리 구역 |

**AMR 주행 (Nav2)**: 라인 1 자리 ↔ 출하장 / 수리 구역 왕복을 확인했다 (2026-11-30). 실행 방법, 목적지, 확인한 값: [docs/amr_nav.md](../v4/docs/amr_nav.md).
아직 없는 것: ⑬ `MoveTray` 서버, 목적지에서의 트레이 교체, AMR 이 없는 동안 팔이 기다리는 규칙.
Nav2 지도 `nav/pcb_factory_map.yaml` 은 `build_scene.py` 가 만든다 (칸 안 = 빈 곳, 벽 + 바닥 물건 = 장애물).

## 파일

```
v3/
├── cell_config.py          배치 값 전부 (공장 칸, 라인, 구간 벨트, 분기, 로봇, AMR 자리, 팀 규약 이름)
├── build_assets.py         에셋 (트레이, Pico W, M0609 + 흡착)            (STEP/URDF 가 바뀌었을 때만)
├── build_pcb_assets.py     정상 / 불량 PCB 에셋                           (STEP 이 바뀌었을 때만)
├── build_factory_env.py    공장 건물 + 꾸밈 프롭 -> scenes/pcb_factory_env.usd   (건물을 바꿨을 때)
├── build_scene.py          라인 3 개 + AMR + 트레이 -> scenes/pcb_factory.usd  (cell_config.py 를 고쳤을 때)
├── run_scene.py            실행 (구간 벨트, 분기, 정지점, 팔, 팀 규약 TeamLink)
├── scenes/pcb_factory.usd  최종 씬 (Isaac Sim 에서 바로 열 수 있다)
└── nav/                    Nav2: 지도 pcb_factory_map.*, 설정 nav2_params.yaml, 실행 run_nav2.sh, 주행 시험 amr_trip_test.py
```

## 실행 (새 터미널, ros_set 하지 말 것)

```bash
cd ~/pcb_ws/isaac/v3
isaac_python build_factory_env.py      # 처음 한 번 (건물)
isaac_python build_scene.py            # 처음 한 번 + cell_config.py 를 고칠 때마다
isaac_python run_scene.py --no-ros --demo --pcb mixed     # 데모: 폐기 -> 폐기 상자, 정상 / 수리 가능 -> 팔 -> AMR 트레이
```

- `--demo` 에 `--pcb` 가 없으면 보드가 기본 Pico W (정상) 라 모두 팔 앞으로 간다. 분기(폐기)까지 보려면 `--pcb mixed` / `--pcb break`.
- `--feed` 를 붙이면 보드를 계속 공급한다. `--trace` 는 1 초마다 보드 위치, 구간 상태, 분기 문 각도를 찍는다 (문제 찾기용).
- `--save-images 폴더`: 검사할 때마다 탑뷰 사진(`이름.png`)을 저장한다 (깊이는 같은 이름 + `_depth.npy` / `_depth.png`).
- 깊이: 탑뷰 카메라의 깊이도 **기본으로** 찍는다 (끄려면 `--no-depth`). `--save-images` 폴더에 `이름_depth.npy` (m) / `이름_depth.png` (높이 미리보기)를 남기고,
  ROS 를 켰으면 사진 ⑥ (`PcbImage`) 의 **`depth` 칸**(32FC1, m)에 실어 보낸다. 이 칸은 2026-11-30 에 `pcb_interfaces` 에 추가했다 (다른 PC 도 다시 빌드해야 한다).
  받는 법: [docs/vision_test.md](docs/vision_test.md) 5 절, 팀 전달 사항: [docs/vision_team_notice.md](docs/vision_team_notice.md).
- 화면 없이 시험: `--headless --quit-when-done`. 시뮬레이션은 실제의 약 1/3 속도로 돈다 (조명, 검사 카메라, 로봇 3 대).
- 팀 규약 v0.3.1 (`pcb_interfaces`, yuchan 2026-11-29) 로 시스템 모니터와 연동:
  ```bash
  source ~/pcb_ws/isaac/isaac_env.sh && cd ~/pcb_ws/isaac/v3 && isaac_python run_scene.py --team
  ```
  ④ 구간 명령, ⑮ 경로(시스템 모니터가 정한다. v3 규칙: 폐기 → 분기, 정상 / 수리 가능 → PICK), ⑧ INSPECT / DIVERTER / PICK / TRAY, ⑨ 분류 + `picked`, ⑰ 긴급 정지를 처리한다.
  PICK 은 정지점에서 Isaac 이 세우고, 팔이 들어 올린 뒤 **시스템 모니터의 ④ (PICK, run)** 으로만 다시 돈다.
  ⑮ 가 오기 전에 보드가 분기 결정선에 오면 MAIN 앞쪽을 세우고 ⑧ DIVERTER 를 보낸 뒤 기다린다.
  시스템 모니터를 `use_branch:=false`(예전 호환)로 켤 때는 `--default-route pick` 을 붙인다 (⑮ 없이 모두 팔 앞으로).
- `--vision`: 시스템 모니터 없이 비전과 바로 시험. 판정 ⑦ 이 폐기(1)면 분기로, 정상(0) / 수리 가능(2, 3)이면 팔이 그 트레이에 담는다.

## 셀 조작 API (`run_scene.py` 의 `PicowCell`, C 단계 TeamLink 가 쓸 것)

| 함수 / 값 | 뜻 |
| --- | --- |
| `cell.command_zone(zone, speed)` | 구간 명령. zone: `"main"` / `"pick"` / `"branch"` / `"all"` (④ 1 / 2 / 3 / 0), speed m/s (0 = 끔) |
| `cell.zone_running()` | [MAIN, PICK, BRANCH] 가 지금 실제로 도는가 (⑪ zone_running) |
| `cell.set_route(board, "branch" / "pick")` | 보드 경로 (⑮). 분기 결정선 전에 와야 그대로 지나간다 |
| `cell.route_policy` | 경로를 모를 때 부르는 함수. None 이면 `default_route` ("pick"). 데모는 보드 종류대로 |
| `cell.on_arrived(board, place)` | 보드가 `"INSPECT"` / `"DIVERTER"` (경로 대기) / `"PICK"` / `"TRAY"` 에 오면 불린다 (⑧ place) |
| `cell.board_at_pick`, `cell.release_pick()` | 정지점 보드. 기본은 그 보드가 들려 나가면 PICK 현장 정지가 저절로 풀린다 (`auto_release_pick = False` 로 끄면 `release_pick()` 로) |
| `cell.scrap_count` | 폐기 상자에 떨어진 보드 수 (v2 까지는 `normal_count`) |
| `cell.holds` | 지금 걸린 현장 정지 (`inspect`, `route_wait`, `at_pick`, `pick_queue`) |
| 예전 이름 | `set_belt_speed`, `command_belt` (= 모든 구간), `find_board_at_stopper` (= 정지점 보드), `cfg.PICK_POINT`, `cfg.CONVEYOR_ORIGIN` 등은 그대로 쓸 수 있다 |

## 확인한 것 (2026-11-29, `--no-ros --headless --demo --pcb mixed --seed 3`)

**v3 규칙 (2026-11-30, 같은 명령에 `--quit-when-done --trace`)**: 정상 2 장은 PICK → 팔 → AMR 트레이 0 의 포켓 1, 2 번 (포켓 중심에서 x 0.25 mm, y 0.84 mm 안),
파손 1 장(Break2)은 분기 문 열림 → 폐기 상자 도착. 분기 문 각도는 물리와 화면(USD)이 같았다 (`문 -45 (화면 -45)`).
이때는 놓인 높이가 기준보다 1.5 ~ 2 mm 높아 결과 문장이 "실패"로 나왔다. 보드가 벨트에서 돌아간 채로 놓여 포켓 칸막이에 걸친 것이었고,
돌아간 원인은 정지점을 확인하는 코드가 보드 위치를 읽으면서 자세 값을 씬에 다시 써넣던 것이었다 (`run_scene.prim_position` 의 설명). 고친 뒤 처음 3 장도 0.200 m/s 로 반듯하게 간다.
**스토퍼를 다시 넣은 뒤 (같은 날)**: 두 정상 보드가 정지점에서 방향 0.0 deg 로 서고, 포켓 중심에서 x 0.17 mm, y 0.56 mm 안, 바닥에서 0.5 mm 에 놓여 "성공". 자세한 것은 [docs/scenario.md](docs/scenario.md) 10 절.

아래는 규칙을 바꾸기 전(v2) 결과다.

- 정상 2 장: 검사 촬영 → 분기 문 열림 → 내려가는 벨트 → 정상 트레이 도착 (TRAY 2 번)
- 불량 1 장 (Break2): 앞 정상 보드가 분기를 빠져나갈 때까지 분기 앞에서 기다림 → 문 닫힘 → PICK → 정지점 x -8.052 (오차 2 mm) 에서 섬 →
  팔이 집어 파손 트레이 포켓에 놓음 (포켓 중심에서 x 0.06 mm, y 0.86 mm). 높이가 판정 기준보다 1.5 mm 높아 결과 문장은 "실패" 로 나옴 (확인 필요)

## 알아 둘 점

- **이음판**: 컨베이어 조각 이음매는 벨트 끝이 둥글게 말려 2 cm 쯤 V 자 홈이 생긴다. 작은 PCB 가 빠지므로 이음매마다 표면 속도가 있는 얇은 판을 깔았다
  (`cfg.BRIDGES`, 분기 입구 / 출구 포함).
- **내려가는 벨트**는 Isaac 경사 컨베이어(A37) 대신 곧은 판 하나로 만들었다. A37 은 꺾이는 곳마다 홈이 있어 보드가 걸렸다.
- 분기 문은 kinematic 강체이고 0.3 초에 걸쳐 돈다 (열림 -45°, 닫힘 0°). 코드가 물리와 화면(USD) 양쪽에 자세를 쓴다: kinematic 강체는 물리에만 쓰면 화면의 문이 안 움직인다. `--trace` 의 `문 -45 (화면 -45)` 두 값이 같아야 한다. 경로 결정선(x -10.8)은 검사 조각 위라서, 기다리는 보드는 문에 닿기 전에 선다.
- 씬 파일에 GUI 렌더 설정(`rtx:useViewLightingMode`)이 들어가면 화면 없이 열 때 GPU 가 멈춘다. 빌드 스크립트는 이 설정을 넣지 않는다.
- `cell_selftest.py` (`--test`) 와 `cell_record.py` (`--record`) 는 예전 스토퍼 셀 기준이라 아직 새 씬에 맞추지 않았다.
