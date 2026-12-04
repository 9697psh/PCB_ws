# AMR 트레이 이송: Nav2 주행

AMR(iw_hub)이 라인 1 자리에서 하역 구역까지 Nav2 로 다녀오는 주행. **기준 배치 = v4 공장** (`cell_config_v4.py`, [README_v4.md](../README_v4.md)).
**아직 없는 것**: ⑬ `MoveTray` 서버, 구역에서의 트레이 교체, AMR 이 없는 동안 팔이 기다리는 규칙. 지금은 AMR 이 가서 섰다가 돌아오기만 한다.
> **2026-12-01 오후: 공장이 바뀌었다.** v4 가 미니 SMT 셀 + 건물 15 x 10 m 로 바뀌어 아래 1 절의 좌표를 새 값으로 고쳤다.
> 2, 3 절은 새 배치의 순회 주행이다. 5 절의 5.1, 5.2 와 7 절의 조정 기록은 **예전 v4 (20 x 15 m, 컨베이어 라인, 구역마다 왕복)** 에서 얻은 것이다.

## 0. 6 차 (2026-12-04 밤): 근접 감속 / 정지 — **시험하지 않음**

처음 요청 ("오도메트리 말고 rpp 버전 nav2 로", "하역장 둘의 위치를 바꿔줘") 대로 바꿨다가, 사용자 요청 ("다시 수정 전 오도메트리로, 이동 선도 직선으로", "하역장도 교체") 으로
**주행 (오도메트리 일자), 하역장 자리, 바닥 길은 5 차로 되돌렸다**. 남은 것:

| 무엇 | 5 차 | 6 차 |
|---|---|---|
| 근접 감속 / 정지 | 없음 (교차점 허락만) | **셀 (smt_amr.Traffic) 이 `<ns>/cmd_vel` -> `<ns>/cmd_vel_safe`** 로 줄여 보낸다. Isaac AMR 은 `cmd_vel_safe` 를 듣는다 (build_scene_v4). 두 차체 (돌아간 발자국 사각형) 사이 거리가 1.0 m 안이고 다른 AMR 쪽으로 다가가면 줄이고 (최저 20 %), 0.15 m 안이면 선다. 멀어지거나 나란히 지나가는 움직임은 줄이지 않는다. 명령이 0.5 초 끊기면 세운다 |
| 기록 | 축 정렬 상자 거리 | + 발자국 거리 (`traffic.min_gap_footprint_m`), 감속 / 정지 사건 (`traffic.proximity`) |
| Nav2 (선택) | amr1 만 | `run_nav2.sh` 가 두 대를 띄운다 (amr2 = 이름공간 amr2). `amr_trip_test.py --nav2 --amr amr2` 도 된다. 기본 순회는 Nav2 를 쓰지 않는다 |

확인하지 않은 것: 게이트가 실제로 줄이는 정도 (AMR 1 이 도킹해 있는 AMR 2 앞을 지날 때 차체 틈 약 0.2 m: 다가가는 동안 감속, 나란히 지나갈 때는 그대로).

AMR 은 바닥의 노란 통로 선을 따라 다닌다 (통로 가중치 지도, 2026-12-01 적용. 근거와 조정 과정: [amr_lane_decision.md](amr_lane_decision.md)).

## 1. 목적지 (v4. 지도 좌표 = 씬 좌표)

`cell_config_v4.AMR_STOPS`, `TRAY_DESTINATION`. 좌표는 AMR `base_link` 의 x, y. 모두 동쪽(yaw 0°)을 보고 선다.

| 이름 | x | y | 가는 방법 | 내리는 트레이 |
| --- | --- | --- | --- | --- |
| `line1` | -7.793 | 5.25 | **도킹** `DockRobot` (dock_id `line1`) | (팔이 담는 자리) |
| `repair` 수리 가능 | 1.0 | 5.25 | `NavigateToPose` | 2 누락, 3 조립 불량 |
| `shipping` 조립 완료 | 1.0 | 2.25 | `NavigateToPose` | 0 정상 |
| `scrap` 불량 | 1.0 | 8.25 | `NavigateToPose` | 1 폐기 |

트레이는 AMR 의 오른쪽에 실려 있다. 동쪽을 보고 서면 오른쪽 = 남쪽이라, 라인 자리에서는 팔이, 구역에서는 하역대가 남쪽에 있다.

## 2. 순회 순서 (SMT 셀, 15 x 10 m. 2026-12-01)

AMR 은 **처음부터 끝까지 동쪽을 본다**. 구역에서 180° 돌지 않고 후진으로 남북 통로까지 나온 뒤 다음 구역으로 간다.

```
out 3.79 m                       라인 자리에서 남북 통로 (-4.0, 5.25) 까지 그대로 앞으로 (Nav2 를 거치지 않고 /cmd_vel 로 직접)
NavigateToPose (scrap)           통로에서 북쪽으로 3 m -> 동쪽으로 5 m, 정차
BackUp 5 m (0.35 m/s)            후진으로 통로까지
NavigateToPose (shipping)        남쪽으로 6 m -> 동쪽으로 5 m, 정차
BackUp 5 m
NavigateToPose (repair)          북쪽으로 3 m -> 동쪽으로 5 m, 정차  (라인 자리의 정면)
BackUp 5 m                       통로의 (-4.0, 5.25) 로. 라인 자리의 정면 3.79 m
DockRobot (line1, 대기 자리로 가지 않음)   그대로 후진으로 라인 자리까지
```

- `amr_trip_test.py tour` 가 이 순서를 만든다. `tour:scrap,repair` 처럼 구역을 고르면 그 구역만 들른다 (트레이에 보드가 없는 구역은 뺀다).
  라인 자리 정면의 구역(repair)을 늘 마지막에 둔다. repair 를 안 들르면 마지막 구역에서 나온 뒤 `go:-4.0,5.25,0` 으로 정면에 선다.
- **라인 자리에서 나올 때 Nav2 의 `DriveOnHeading` / `UndockRobot` 을 쓰지 않는 까닭**: SMT 셀에서는 AMR 차체 북쪽 틈이 39 ~ 64 mm 다
  (스크랩 통, 가운데 테이블, 받침대). 장애물 지도의 한 칸이 50 mm, 차체 여유(footprint_padding)가 100 mm 라서 Nav2 는 자리에 선 AMR 을 "이미 부딪힌" 것으로 본다.
  나가는 길은 늘 같은 직선이므로 `out` 단계가 오도메트리만 보고 곧장 나간다 (장애물 검사 없음).
- 들어올 때는 도킹 서버가 후진으로 넣는다. 대기 자리로 가는 주행을 건너뛰려고 `navigate_to_staging_pose = false` 로 부른다 (`dock:line1,here`).
  도킹 서버도 장애물 지도로 충돌을 검사해서, 처음에는 자리 2.2 m 앞에서 `Collision detected` 로 멈췄다 (같은 까닭: 틈 39 ~ 64 mm).
  → `docking_server.controller.dock_collision_threshold` 를 0.3 → 2.6 m 로: 자리에서 2.6 m 안에서는 검사를 건너뛰고, 그 밖 통로에서는 그대로 검사한다.
- 후진 도킹에서 dock 의 yaw 는 "들어가는 방향"(AMR 이 끝에 보는 방향의 반대)으로 적는다. `run_nav2.sh` 가 배치에서 읽어 넣는다.
- 예전 순서 (구역마다 라인 자리로 돌아오는 왕복, `fwd` / `undock` / `back` / `dock:line1`) 의 단계도 그대로 남아 있다.

## 3. 실행 (터미널 3 개)

아래는 **이 PC 안에서만 보이는 설정**(도메인 99)이다. `/cmd_vel` 이 팀 네트워크로 나가지 않는다.

```bash
# 1) Isaac (SMT 씬, 패널 없이, AMR 은 라인 자리)
export ROS_DOMAIN_ID=130 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/.ros/fastdds_whitelist.xml && unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY && source ~/pcb_ws/isaac/isaac_env.sh && cd ~/pcb_ws/isaac/v4 && isaac_python run_scene_v4.py --ros --units 0,0,0,2,3,2

# 2) Nav2 (새 터미널. Isaac 로그에 "씬 실행" 이 나온 뒤)
export ROS_DOMAIN_ID=130 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/.ros/fastdds_whitelist.xml && unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY && bash ~/pcb_ws/isaac/v4/nav/run_nav2.sh

# 3) 순회 (새 터미널)
export ROS_DOMAIN_ID=130 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/.ros/fastdds_whitelist.xml && unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY && source /opt/ros/jazzy/setup.bash && python3 ~/pcb_ws/isaac/v4/nav/amr_trip_test.py --serve


- `amr_trip_test.py` 의 단계: `tour[:구역,...]` / `go:구역이름` / `go:x,y,yaw도` / `out:거리,속도` / `dock:line1` / `dock:line1,here` / `undock:tray_dock` /
  `fwd:거리,속도` / `back:거리,속도` / `wait:초` / `clear`. 단계마다 걸린 시간, 진짜 위치(Isaac), 목표와의 차이를 출력한다.
- `run_nav2.sh` 는 지도, 처음 위치, 도킹 자리를 배치 파일에서 읽는다. 예전 공장으로 돌리려면 `run_nav2.sh --base`, `amr_trip_test.py --base`, Isaac 은 `run_scene.py`.
- 팀 도메인(130)에서 돌리려면 `export ...` 줄과 `--local` 을 뺀다. 그러면 `/cmd_vel`, `/tf`, 라이다가 팀 네트워크에 보인다.
- RViz 의 `2D Pose Estimate` 는 누를 필요가 없다 (아래 4 절의 기본 방식에서는 눌러도 위치가 안 바뀐다).
- 통로 지도를 끄고 가장 짧은 길로 보내려면 `run_nav2.sh --no-lanes`. 통로 지도는 `python3 nav/build_lane_mask.py` 로 다시 만든다 (배치나 Nav2 지도를 바꾼 뒤).
- **AMR 만 빨리 시험할 때** (화면 없이): 1) 의 마지막 줄을 `isaac_python run_scene_v4.py --team --headless --no-viewport --no-aoi-camera` 로.
- **셀과 연결해서 돌릴 때** (시나리오 14: 로봇이 실은 뒤 AMR 반출): 3) 을 `python3 .../amr_trip_test.py --serve` 로 켜 두면 셀이 `/amr/tour_request` 로 요청할 때 순회한다.
  Isaac 은 `run_scene_v4.py --panels 1` (ROS 켬). 설명과 결과: [README_v4.md](../README_v4.md) 의 'AMR 반출' 절.

## 4. 위치를 어떻게 아는가 (중요)

`run_nav2.sh` 는 기본으로 **Isaac 의 오도메트리를 그대로 믿는다**: `map -> odom` 을 "AMR 이 시작한 자리 = 라인 1 자리" 로 고정한다.
Isaac 의 `/chassis/odom` 은 오차가 없으므로 Nav2 가 아는 위치 = 진짜 위치다. 실제 로봇에서는 쓸 수 없는 방식이다.

- 조건: Isaac 을 AMR 이 라인 1 자리에 있는 상태로 켠다 (`--team`, `--amr-at-dock`). Isaac 을 다시 켜면 Nav2 도 다시 켠다.
- `--amcl` 을 붙이면 실제 로봇처럼 라이다로 추정한다 (AMCL). 지금 설정으로는 1 m/s 로 달릴 때 **0.2 ~ 0.44 m** 틀어지고
  멈춘 뒤에도 그대로 남아서 후진 도킹이 실패한다 (예전 공장에서 측정). 설정을 더 맞춰야 쓸 수 있다.

## 5. 확인한 것 (2026-12-01)

### 5.0 SMT 셀 + 15 x 10 m 에서의 순회 (2026-12-01 오후, 화면 없이, AOI 카메라 끔)

`amr_trip_test.py tour` 한 바퀴: 11 단계 모두 성공, 시뮬레이션 114 초 (구역마다 2 초 대기 포함). AMR 은 트레이 블록(트레이 8 개 잠금)을 싣고 달렸다.

| 단계 | 시간, 거리 | 선 자리의 오차 |
| --- | --- | --- |
| `out` 라인 자리 -> 통로 | 10.2 초, 3.78 m | x -0.6 cm |
| `go:scrap` | 12.7 초, 7.96 m | x -4.8 cm, y -0.4 cm, yaw 0.0° (멈춘 뒤) |
| `go:shipping` | 14.4 초, 10.73 m | x -4.7 cm, y -0.7 cm, yaw -0.8° |
| `go:repair` | 12.0 초, 7.94 m | x -4.7 cm, y -0.3 cm, yaw -0.6° |
| `back` 5 m (세 번) | 14.5 초씩 | 통로에서 옆으로 1.6 ~ 5.8 cm |
| `dock:line1,here` | 12.7 초, 3.68 m | 도킹 직후 x +3.7 cm, 완전히 멈춘 뒤 x +0.6 cm, y 0, yaw 0° |

- 구역 정차가 x 로 늘 4.7 cm 모자란 것은 도착 허용 오차(5 cm) 안에 들어오자마자 서기 때문이다.
- 처음 돌렸을 때의 문제 두 가지와 고친 것:
  1. 마지막 도킹이 자리 2.2 m 앞에서 `Collision detected` 로 실패 → `dock_collision_threshold` 0.3 → 2.6 m (2 절).
  2. 구역에 선 직후 방향이 2 ~ 4° 지나쳤고, 그 방향 그대로 5 m 후진해서 통로에서 19 ~ 34 cm 옆으로 벗어났다
     → 주행 제어기의 `max_angular_accel` 3.2 → 1.2 rad/s² (정차 자리에서 방향을 맞추는 회전이 천천히 시작한다). 고친 뒤 0 ~ 0.8°, 1.6 ~ 5.8 cm.
- **아직 확인 안 한 것**: 두 값은 켜져 있는 Nav2 에 `ros2 param set` 으로 넣고 잰 것이다. `nav2_params.yaml` 에 같은 값을 적었지만 그 파일로 새로 켜서는 안 돌려 봤다.
  화면을 켠 상태(실시간에 가까운 속도)로도 아직 안 돌려 봤다. 구역 일부만 도는 `tour:scrap,shipping` (repair 없이 돌아오는 길)도 안 돌려 봤다.

### 5.1 통로 가중치 지도 + 새 주행 제어기 + 속도 올린 뒤 (화면 없이, 검사 카메라 끔)

위 3 절의 명령 (구역 순서만 조립 완료 → 불량 → 수리 가능). **13 단계 모두 성공.** 시간은 시뮬레이션 초, 오차는 진짜 위치 - 목표.

| 단계 | 수리 가능 | 조립 완료 | 불량 |
| --- | --- | --- | --- |
| 구역까지 | 8.0 초, 8.9 m | 11.6 초, 14.0 m | 10.6 초, 12.2 m |
| 구역에 선 자리의 오차 | x +1.5, y -0.1 cm, yaw +1.5° | x +5.4, y +0.2 cm, yaw +0.8° | x +1.0, y -0.1 cm, yaw +1.0° |
| 뒤로 3.5 m | 10.2 초 | 10.2 초 | 10.3 초 |
| 라인 1 도킹 | 21.3 초, 8.0 m | 23.8 초, 13.4 m | 25.5 초, 11.8 m |

- 도킹한 자리의 오차: 도킹 직후 x +3.8 ~ +4.0 cm, y 0, yaw 0.4° 이내. 완전히 멈춘 뒤 x +0.5 cm (마지막 도킹에서 잰 값).
- 라인 자리에서 나오기: 처음 `fwd:2.5` 8.6 초, 그 뒤 `undock` 9.5 초. 최고 속도 1.30 m/s.
- 달리는 동안 통로 선에서 벗어난 거리: 평균 4 cm, 최대 34 cm (모서리). 궤적 그림: `docs/lane_result.png`.
- 화면을 켠 상태로는 이 설정에서 아직 안 돌려 봤다. 보드가 트레이에 담긴 상태로도 안 돌려 봤다.

### 5.2 바꾸기 전 (가장 짧은 길, DWB 제어기, 1.0 m/s. 화면을 켠 상태, 사용자 실행)

| 단계 | 수리 가능 | 조립 완료 | 불량 |
| --- | --- | --- | --- |
| 구역까지 | 15.7 초, 8.8 m | 21.0 초, 11.3 m | 13.9 초, 9.8 m |
| 구역에 선 자리의 오차 | x -7.6, y -5.5 cm, yaw +2.7° | x -6.2, y +6.5 cm, yaw -2.8° | x -9.2, y +1.4 cm, yaw +2.8° |
| 뒤로 3.5 m (0.25 m/s) | 14.2 초 | 14.2 초 | 14.2 초 |
| 라인 1 도킹 | 38.0 초, 7.8 m | 38.0 초, 10.6 m | 36.3 초, 9.4 m |

라인 자리에서 나오기: `fwd:2.5` 8.5 초, `undock` 16.4 초. AMR 은 통로 선을 무시하고 대각선으로 갔다.

## 6. 지도

`nav/pcb_factory_v4_map.yaml` (0.05 m / 칸). `build_scene_v4.py` 가 씬에서 만든다: 칸 안 = 빈 곳, 벽, 바닥에 닿는 물건(컨베이어, 팔 받침대, 폐기 상자, 하역대, 팔레트, 표지판) = 장애물.
벽면은 칸 가장자리에서 0.10 m 안쪽이다 (AMR 라이다로 잰 값). AMR 라이다는 바닥에서 8 cm 높이라 컨베이어는 다리만 본다.
구역 표지판은 기둥(6 cm)만 지도에 넣는다 (색 판은 1.9 m 높이라 AMR 과 상관없다).
통로 가중치 지도는 `nav/pcb_factory_v4_lanes.yaml` (`nav/build_lane_mask.py` 가 만든다. 흰색 = 선 위, 어두울수록 비싼 곳). 확인용 그림: `docs/lane_mask.png`.

## 7. Nav2 설정에서 고친 곳 (`nav/nav2_params.yaml`, 바탕 = Isaac 예제 `iw_hub_navigation`)

| 항목 | 예제 | 공장 | 까닭 |
| --- | --- | --- | --- |
| 처음 위치, 도킹 자리 | (-6, 0), 충전기 | 배치의 라인 1 자리 (`run_nav2.sh` 가 넣는다), `tray_dock` 후진 | 2 절 |
| 도착 허용 오차 | 0.25 m, 0.25 rad | 0.05 m, 0.03 rad | 받는 쪽 앞에 반듯하게 서야 한다 |
| 주행 제어기 | `dwb_core::DWBLocalPlanner` (DWA) | `RegulatedPurePursuitController` (Pure Pursuit) | DWB 가 정차 자리 10 ~ 21 cm 앞에서 멈췄다. 경로를 그대로 따라야 통로 주행이 된다 (amr_lane_decision.md 5.3) |
| 제어기가 듣는 속도 토픽 (`controller_server.odom_topic`) | 없음 (기본 `odom`) | `/chassis/odom` | 없으면 제어기가 지금 속도를 0 으로 안다 |
| 통로 가중치 지도 (global costmap `filters`) | 없음 | `lane_filter` (`KeepoutFilter`) | AMR 이 통로로 다닌다 |
| 장애물 주변 비용 (global costmap) | 반경 1.5 m, 기울기 0.3 | 반경 1.0 m, 기울기 3.0 | 예제 값은 장애물 1.5 m 안이 모두 비싸 통로 안에서도 경로가 휘었다 |
| 주행 속도 | 1.0 m/s | 1.3 m/s | |
| 도킹 / 나오기 속도 | 0.15 m/s | 0.30 m/s (끝 0.35 m 는 0.15) | |
| 발자국 여유 | 0.3 / 0.25 m | 0.10 / 0.15 m | 라인 자리가 좁다 |
| 진행 판정 | Simple | Pose | 제자리 회전도 진행으로 친다 |
| 장애물 지우는 범위 (`raytrace_min_range`) | 0.5 m 부터 | 0 m 부터 | 라이다 가까이에 남은 자국도 지운다 |
| AMCL alpha, max_beams | 0.2, 60 | 0.05, 180 | `--amcl` 일 때만 쓰인다 |

---

## 부록: 예전 공장 (라인 3 개, 출하장) 에서의 기록 (2026-11-30)

`run_scene.py` + `run_nav2.sh --base` + `amr_trip_test.py --base`. 아래 좌표와 측정값은 예전 공장 것이다.


AMR(iw_hub)이 라인 1 자리에서 출하장 / 수리 구역까지 다녀오는 주행을 Nav2 로 확인한 내용이다.
**아직 없는 것**: ⑬ `MoveTray` 서버, 목적지에서의 트레이 교체, AMR 이 없는 동안 팔이 기다리는 규칙. 지금은 AMR 이 가서 섰다가 돌아오기만 한다.

### 1. 목적지 (지도 좌표 = 씬 좌표)

`cell_config.AMR_STOPS`, `cell_config.TRAY_DESTINATION`. 좌표는 AMR `base_link` 의 x, y, yaw.

| 이름 | x | y | yaw | 가는 방법 | 무엇 |
| --- | --- | --- | --- | --- | --- |
| `line1` | -7.793 | 1.25 | 0° (동쪽) | **도킹** `DockRobot` (dock_id `line1`) | 라인 1 AMR 자리. 팔이 남쪽 |
| `shipping` | 2.943 | 19.6 | 180° (서쪽) | `NavigateToPose` | 출하장 트레이 교체대 앞 (교체대가 북쪽) |
| `repair` | 3.5 | 3.0 | 0° (동쪽) | `NavigateToPose` | 수리 구역 (수리대가 남쪽) |

- 트레이는 AMR 의 오른쪽에 실려 있다. 그래서 받는 쪽(팔, 교체대, 수리대)이 AMR 오른쪽에 오게 선다.
- 트레이 번호(= 라벨) → 목적지: **0 정상 → `shipping`**, **2 누락 / 3 조립 불량 → `repair`**. 1 번(폐기 예비)은 아직 정하지 않았다.
- 수리 구역은 통로의 갈림길 (-2.8, 3) 에서 직진한 동쪽 빈 바닥이다 (북쪽으로 꺾으면 출하장). 바닥 파란 선, 수리대 (3.24, 1.6).

### 2. 라인 자리에는 후진으로 들어간다

AMR 은 길이 1.44 m 이고 `base_link` 가 앞쪽에 있어서, 제자리에서 돌면 뒤쪽이 반경 1.16 m 를 쓴다.
라인 자리는 팔 받침대까지 0.35 m 라 안에서 돌 수 없다. 그래서

- **나갈 때**: 그대로 앞으로 2.5 m (`UndockRobot`, dock_type `tray_dock`). Nav2 를 켠 뒤 처음 한 번은 도킹 기록이 없어 `UndockRobot` 이 거절된다 → 처음에는 `DriveOnHeading` 2.5 m 로 나간다.
- **들어올 때**: `DockRobot` (dock_id `line1`) 하나면 된다. 대기 자리 (-5.293, 1.25, 동쪽을 봄) 까지 가서 방향을 맞춘 뒤 후진으로 2.5 m 들어간다.

Nav2 의 후진 도킹에서는 dock 의 yaw 를 "들어가는 방향"(AMR 이 끝에 보는 방향의 반대)으로 적는다. 그래서 `nav2_params.yaml` 의 `line1` 은 `pose: [-7.793, 1.25, 3.14159]` 이다.

### 3. 실행

터미널 3 개. 아래는 **이 PC 안에서만 보이는 설정**(도메인 99)이다. `/cmd_vel` 이 팀 네트워크로 나가지 않는다.

```bash
# 1) Isaac (보드 없이, AMR 은 라인 1 자리)
export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && unset FASTRTPS_DEFAULT_PROFILES_FILE
source ~/pcb_ws/isaac/isaac_env.sh
cd ~/pcb_ws/isaac/v4 && isaac_python run_scene.py --team

# 2) Nav2 (새 터미널. Isaac 로그에 "팀 규약 모드" 가 나온 뒤)
bash ~/pcb_ws/isaac/v4/nav/run_nav2.sh --local          # --rviz 를 붙이면 RViz 도

# 3) 주행 (새 터미널)
export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && unset FASTRTPS_DEFAULT_PROFILES_FILE
source /opt/ros/jazzy/setup.bash
python3 ~/pcb_ws/isaac/v4/nav/amr_trip_test.py fwd:2.5,0.3 go:2.943,19.6,180 wait:3 dock:line1 wait:2 \
        undock:tray_dock go:3.5,3,0 wait:3 dock:line1
```

`amr_trip_test.py` 의 단계: `go:x,y,yaw도` / `dock:line1` / `undock:tray_dock` / `fwd:거리,속도` / `back:거리,속도` / `wait:초`.
단계마다 걸린 시간, 진짜 위치(Isaac), 목표와의 차이를 출력한다. ⑬ 서버를 만들 때 이 파일이 Nav2 를 부르는 예가 된다.

팀 도메인(130)에서 돌리려면 `export ...` 줄과 `--local` 을 뺀다. 그러면 `/cmd_vel`, `/tf`, 라이다가 팀 네트워크에 보인다.

### 4. 위치를 어떻게 아는가 (중요)

`run_nav2.sh` 는 기본으로 **Isaac 의 오도메트리를 그대로 믿는다**: `map -> odom` 을 "AMR 이 시작한 자리 = 라인 1 자리" 로 고정한다.
Isaac 의 `/chassis/odom` 은 오차가 없으므로 Nav2 가 아는 위치 = 진짜 위치다. 실제 로봇에서는 쓸 수 없는 방식이다.

- 조건: Isaac 을 AMR 이 라인 1 자리에 있는 상태로 켠다 (`--team`, `--amr-at-dock`). Isaac 을 다시 켜면 Nav2 도 다시 켠다.
- `--amcl` 을 붙이면 실제 로봇처럼 라이다로 추정한다 (AMCL). 지금 설정으로는 1 m/s 로 달릴 때 **0.2 ~ 0.44 m** 틀어지고
  멈춘 뒤에도 그대로 남아서 후진 도킹이 실패한다. 천천히 돌거나 0.15 m/s 로 갈 때는 0.05 m 안으로 줄어든다. 설정을 더 맞춰야 쓸 수 있다.

### 5. 확인한 것 (화면 없이, 2026-11-30)

`fwd:2.5 → shipping → dock:line1 → undock → repair → dock:line1`, 모두 성공. 시간은 시뮬레이션 초.

| 단계 | 시간 | 거리 | 선 자리의 오차 (진짜 위치 - 목표) |
| --- | --- | --- | --- |
| 라인 1 자리에서 나옴 | 8.5 초 | 2.50 m | x 0.000, y 0.000 m |
| → 출하장 | 74.9 초 (아래) | 21.2 m | x -0.093, y +0.005 m, yaw -2.7° |
| → 라인 1 도킹 | 57.2 초 | 23.6 m | x +0.005, y 0.000 m, yaw -0.2° |
| 다시 나옴 | 16.4 초 | 2.45 m | |
| → 수리 구역 | 18.5 초 | 9.25 m | x -0.069, y +0.059 m, yaw -2.8° |
| → 라인 1 도킹 | 40.2 초 | 11.9 m | x +0.004, y 0.000 m, yaw +0.1° |

- 출하장에서 74.9 초 중 49 초는 도착한 뒤 제자리에서 180° 도는 데 썼다 (Nav2 가 "진행이 없다"고 5 번 다시 시작). 그 뒤 진행 판정을 바꿨다
  (`PoseProgressChecker`). **바꾼 뒤로는 아직 안 돌려 봤다.**
- 도킹 첫 시도가 "충돌 예상" 으로 한 번 다시 시작한 적이 있다 (다시 해서 성공).
- **화면을 켜고 돌렸을 때 (사용자 확인)**: 첫 출발(`fwd:2.5`)이 `Collision Ahead` 로 거절됐다. AMR 앞 0.3 ~ 0.4 m 에 장애물 자국 한 칸이 남아 있었다
  (그때 라이다에는 아무것도 안 잡혔다. Nav2 를 켤 때 한 번 찍힌 것으로 보이고, 무엇이 찍혔는지는 못 찾았다).
  장애물 지도를 지우니 사라지고 다시 생기지 않았다. 그래서 (1) `amr_trip_test.py` 가 시작할 때 장애물 지도를 한 번 지우고,
  (2) `raytrace_min_range` 를 0.5 → 0.0 으로 바꿨다. ⑬ 서버도 출발 전에 `clear_entirely_local_costmap` 을 한 번 부르는 것이 안전하다.
- 시뮬레이션은 화면 없이 실제 시간의 약 1/4 속도로 돈다 (왕복 두 번에 약 14 분).
- 화면을 켠 상태, 보드가 트레이에 담긴 상태로는 아직 안 돌려 봤다.

### 6. 지도

`nav/pcb_factory_map.yaml` (0.05 m / 칸). `build_scene.py` 가 씬에서 만든다: 칸 안 = 빈 곳, 벽, 바닥에 닿는 물건(컨베이어, 팔 받침대, 폐기 상자, 탁자, 팔레트) = 장애물.
벽면은 칸 가장자리에서 0.10 m 안쪽이다 (AMR 라이다로 12 곳에서 잰 값. 예전에는 0.35 m 로 그려서 AMCL 이 0.25 m 틀리게 맞췄다).
AMR 라이다는 바닥에서 8 cm 높이라 컨베이어는 다리만 본다.

### 7. Nav2 설정에서 고친 곳 (`nav/nav2_params.yaml`, 바탕 = Isaac 예제 `iw_hub_navigation`)

| 항목 | 예제 | 공장 | 까닭 |
| --- | --- | --- | --- |
| 처음 위치 | (-6, 0) | (-7.793, 1.25) | 라인 1 자리 |
| 도착 허용 오차 | 0.25 m, 0.25 rad | 0.10 m, 0.05 rad | 받는 쪽 앞에 반듯하게 서야 한다 |
| 발자국 여유 | 0.3 / 0.25 m | 0.10 / 0.15 m | 라인 자리가 좁다 |
| 진행 판정 | Simple | Pose | 제자리 회전도 진행으로 친다 |
| 장애물 지우는 범위 (`raytrace_min_range`) | 0.5 m 부터 | 0 m 부터 | 라이다 가까이에 남은 자국도 지운다 |
| 도킹 | 충전기 (감지기) | `tray_dock` (지도 좌표), 후진, dock `line1` | 2 절 |
| AMCL alpha, max_beams | 0.2, 60 | 0.05, 180 | `--amcl` 일 때만 쓰인다 |

## v4 셀 (2026-12-03 저녁): AMR 2 대, 교차점 관제, Nav2 없이 직선 주행

- 배치: `cad/smt_layout.AMRS`. AMR 1 (수리 트레이 4, 리프트 가운데 셀 (1430, -1320), 동쪽) / AMR 2 (완제품 트레이 4, (3534, -228), 남쪽, 블록 바닥 0.73 m)
- 씬: AMR 2 = 예제 iw_hub 의 내부 참조 복사본 `/World/iw_hub_ROS_2`. ROS 토픽은 `/amr2/...` (cmd_vel, chassis/odom, tf, 라이다, 카메라, clock)
- 주행 노드: AMR 마다 하나. 기본은 Nav2 없이 오도메트리 직선 주행 (`--nav2` 는 amr1 만)
  - `python3 nav/amr_trip_test.py --serve --amr amr1`  (셀 토픽 `/amr/...`)
  - `python3 nav/amr_trip_test.py --serve --amr amr2`  (셀 토픽 `/amr2/...`)
- 길: AMR 1 은 라인 자리 -> 남북 통로 (x -4.0) -> 수리 가능 구역. AMR 2 는 자기 남북 길 (x -6.246) 로 y 2.25 까지 -> 동쪽으로 조립 완료 구역
- 교차점 (AMR 2 남북 길 x AMR 1 동서 길, 월드 (-6.246, 5.355)): 셀 (`smt_amr.Traffic`) 이 한 대씩 들여보낸다.
  순회 노드는 교차점을 지나는 구간 앞에서 `/<topic>/traffic_request` 로 청하고 `/<topic>/traffic_grant` 를 기다린다. 나중 온 쪽은 자기 정차 자리 / 길에서 선다
- 시험 (2026-12-03, 도메인 99, 헤드리스, 두 AMR 가득 채워 시작): 둘 다 반출 -> 하역 (트레이 4 장씩 교체, 실패 0) -> 복귀.
  AMR 1 이 교차점에서 5.1 초 기다림. 두 차체 사이 가장 가까운 거리 116 mm (AMR 1 이 서 있는 AMR 2 옆을 지날 때, 축 정렬 상자).
  돌아온 자리 오차 AMR 1 5.3 mm / 0.03 deg, AMR 2 9.5 mm / 0.01 deg (Nav2 도킹 때는 0.7 ~ 2.6 mm). 요청 ~ 도킹 AMR 1 82.5 초, AMR 2 73.0 초 (시뮬레이션)
- 2026-12-03 밤 (사용자 요청 "속도 올리고 도착지점 간격 좁혀줘"):
  - 속도: 직선 1.2 -> 2.0 m/s, 후진 1.0 -> 1.5, 가감속 0.5 -> 0.8 m/s^2, 회전 1.2 -> 1.5 rad/s (3.0 rad/s^2)
  - 정차 자리 맞추기 (settle): 선 뒤에 재고 0.03 ~ 0.08 m/s 로 앞 / 뒤 (세 번까지). 빠르게 서면 1 ~ 2.6 cm 지나쳤다
  - 하역 구역: 정차 x 1.0 -> -1.5 (셀 쪽 2.5 m), 조립 완료 정차 y 2.25 -> 3.2 (두 구역 간격 3.0 -> 2.05 m. 갠트리 다리 사이 0.1 m)
  - 시험 (도메인 99, 헤드리스): 요청 ~ 도킹 AMR 1 70.1 초 (전 82.5), AMR 2 63.1 초 (전 73.0). 그중 갠트리 하역 약 30 초.
    돌아온 자리 오차 AMR 1 1.1 mm / 0.09 deg, AMR 2 0.3 mm / 0.03 deg. 미리 실은 수리 보드 포켓에서 최대 0.01 mm, Tripler 0.57 mm (속도 올리기 전과 같다).
    교차점에서 AMR 1 이 2.9 초 기다림, 두 차체 사이 가장 가까운 거리 103 mm (AMR 1 이 서 있는 AMR 2 옆을 지날 때)
