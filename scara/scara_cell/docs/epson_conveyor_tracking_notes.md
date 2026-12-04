# Epson 컨베이어 트래킹 조사 메모 (2026-12-03)

로드맵 2단계(Epson 연동)에서 쓸 내용입니다. Epson 공식 문서에서 **직접 확인한 것**과 **아직 확인하지 못한 것**을 나눠 적었습니다.

## 공식 문서에서 확인한 것

출처: Epson RC+ 8.0 User's Guide, Conveyor Tracking "Sample Program" (170-010-200), "Conveyor Tracking with 6-Axis Robot" (170-010-240)

### 구조: 태스크 두 개

비전 태스크가 부품을 찾아 큐에 넣고, 집기 태스크가 큐에서 꺼내 따라가며 집습니다.

```
Function main
  Motor On
  Power High
  Speed 30
  Accel 30, 30
  Xqt ScanConveyorStrobed  'Task that registers queues
  Xqt PickParts            'Task that tracks parts (queue)
Fend
```

### 비전 태스크 (하드웨어 트리거)

출력 I/O 하나가 **카메라 촬영과 엔코더 값 고정(래치)을 동시에** 합니다.

```
trigger = 10             'Allocates pin10 of controller I/O
Off trigger
Do
  VRun FindParts
  On trigger             'Turns ON the camera trigger and encoder latch I/O
  Do
    VGet FindParts.AcquireState, state
  Loop Until state = 3
  VGet FindParts.Parts.NumberFound, numFound
  For i = 1 to numFound
    VGet FindParts.Parts.CameraXYU(i), found, x, y, u
    Cnv_QueAdd 1, Cnv_Point(1, x, y)
  Next i
  Off trigger
  Wait 0.1
Loop
```

- **소프트웨어 트리거:** `VRun FindParts` 뒤에 `Cnv_Trigger 1`로 엔코더를 래치합니다. 이때 FindParts의 RuntimeAcquire 속성은 "Stationary"입니다.
- **센서 컨베이어(카메라 없음):** `Cnv_LPulse(1)` 값이 바뀌면 `Cnv_QueAdd 1, Cnv_Point(1, 0, 0)`.

### 집기 태스크 (SCARA)

```
OnErr GoTo ErrHandler
Cnv_Mode 1,1
WaitParts:
Do
  Wait Cnv_QueLen(1, CNV_QUELEN_PICKUPAREA) > 0
  Jump Cnv_QueGet(1)
  Wait 0.1               'The robot moves at the same speed as the conveyor for the Wait time
  Jump P1
  Cnv_QueRemove 1, 0
Loop
```

- 하류 한계를 넘은 부품: 오류 4406("The specified queue data is outside the set area")이 나면 `Cnv_QueRemove 1, 0` 후 `EResume WaitParts`.
- **`Cnv_QueGet`은 반드시 동작 명령 안에서 써야 따라갑니다.** `P1 = Cnv_QueGet(1)`처럼 변수에 넣은 뒤 `Jump P1`을 하면, 넣은 순간의 위치로 가서 따라가지 않습니다.
- 6축 로봇은 `Jump3 Cnv_QueGet(1):Z(0):U(90):V(0):W(180)`처럼 자세를 같이 줍니다. SCARA는 `Jump Cnv_QueGet(1)`.
- 트래킹 좌표의 Z 원점은 보정 위치입니다. +는 위, −는 아래입니다. `print P1@cnv1`은 로봇 좌표 점을 컨베이어 좌표로 바꿔 보여 줍니다.

### 우리 셀과의 대응

| 우리 셀 | Epson |
|---|---|
| 촬영 시각 + 엔코더 보간 (`enc_at`) | 트리거 I/O로 엔코더 래치 (하드웨어) |
| `/vision/pcb_poses` → 추적 쌓기 | `Cnv_QueAdd 1, Cnv_Point(1, x, y)` |
| 후보 고르기 + 만날 시각 계산 + 5차 궤적 + 따라가기 | `Wait Cnv_QueLen(...)>0` + `Jump Cnv_QueGet(1)` (컨트롤러가 함) |
| T_HOLD 동안 따라가며 흡착 대기 | `Wait 0.1` (그동안 벨트 속도로 따라감) |
| 구간 끝을 지나면 포기 | 오류 4406 → `Cnv_QueRemove` |
| 놓을 때 방향 맞추기 | 놓는 점 P1의 U축 (SPEL+에서 계산) |

**주의:** 예제는 `Cnv_Point(1, x, y)`로 위치만 넣습니다. 보드 방향(u)을 큐에 함께 담는 방법(사용자 데이터 등)은 명령 목록 페이지에서 확인해야 합니다.

## 아직 확인하지 못한 것

명령 목록(170-010-100), 배선(-050), 엔코더 설정(-060), 직선 컨베이어 비전 보정(-130-030), 집기 구간·상하류 한계(-160), 정확도 팁(-290) 페이지는 아직 읽지 못했습니다. `/en/` 경로는 404였고, `/us/` 경로로 다시 읽어야 합니다.

**지원 컨트롤러:** 제품 페이지(일부만 읽힘)에는 컨트롤러로 RC700A만, 로봇으로 GX 계열이 적혀 있었습니다. 앞서 "RC700-E, RC800"이라고 했던 것은 확인되지 않은 내용입니다. 실제 장비의 컨트롤러 모델과 RC+ 버전으로 다시 확인해야 합니다.

## 출처
- Sample Program: https://download.epson.biz/robots/us/data/html/UsersGuide/en/170/170-010/170-010-200.html
- Conveyor Tracking with 6-Axis Robot: https://download.epson.biz/robots/us/data/html/UsersGuide/en/170/170-010/170-010-240.html
- 제품 페이지: https://epson.com/For-Work/Robots/Integrated-Options/Epson-Conveyor-Tracking/p/R12NZ900AA-W
- SPEL+ Language Reference (RC+ 8.0, RC700): https://download.epson.biz/robots/us/data/pdf/en/SPEL+Ref80_RC700.pdf

## 시뮬레이션 에뮬레이터 결과 (2026-12-03, `ros/epson_cnv_node.py`)

같은 조건(60 s, 시드 1, 실제 흡착, D455 검출)에서 "무엇을 언제 집는가"만 바꿨습니다.

| 방식 | 시험 폴더 | 놓음 / 놓침 (투입 29) | 밀봉 실패 | 부분 흡착 | 성공 흡착 비전 오차 평균 |
|---|---|---|---|---|---|
| 피커 노드 (추적 약 45번 평균, 구역에 들어오기 전에 미리 계획) | `20261203_154545_ros_vacuum_60s_j4fix` | **22 / 2** | 1 | 0 | 0.37 mm |
| Epson 공식 예제 흐름 (처음 검출 바로 `Cnv_QueAdd`) | `20261203_162733_epson_emulator_vacuum_60s` | 13 / 11 | **11** | 0 | 0.49 mm |
| Epson + 비전 쪽 8번 평균 후 등록 | `20261203_163139_epson_emulator_register8_60s` | 16 / 7 | 4 | 2 | 0.45 mm |

**읽는 법**
- **가장 큰 차이는 큐에 들어가는 점의 정확도입니다.** 처음 검출 한 장은 시야 가장자리라 오차가 최대 약 1 mm이고, 컵 A의 밀봉 여유 ±0.5 mm를 자주 넘습니다.
- **두 번째 차이는 시작 시점입니다.** Epson 흐름은 부품이 집는 구역에 들어온 뒤에야 움직이기 시작합니다(`Wait Cnv_QueLen(...PICKUPAREA) > 0`). 피커 노드는 구역에 들어오는 순간 만나도록 미리 출발합니다. 그래서 사이클이 길어집니다(평균 2.39 s 대 3.3~4.2 s).
- **실제 장비 적용 시:** 비전 쪽 평균 등록과 컵 A 지름 5 mm(여유 ±1.0 mm)를 같이 검토해야 공식 예제 흐름으로도 피커 노드 수준이 나올 것으로 봅니다.

## 추가 조사 (2026-12-04): 보정·구역·큐·정확도·문제 해결
읽은 쪽 (/us/ 경로): 170-010-060, -070, -100, -120, -130, -130-010/-020/-030, -150, -160, -160-010, -180, -190, -200, -290-020/-030/-040/-050.
아직 못 읽은 쪽: -040, -050, -080, -090, -110, -130-050, -140, -170 (Z 조정), -210~-280, -290-010, -290-060, -300.

- **비전 보정 (직선 컨베이어, 170-010-130-030):** 카메라 단독 보정(Vision Guide, mm 좌표)을 먼저 하고 → 부품 2 개를 시야에 대각선으로 놓는다(2 번이 하류) → 컨베이어만 움직여 로봇이 닿게 한 뒤 두 부품의 집는 위치를 로봇으로 티칭 (그사이 엔코더 값이 바뀌어야 함) → 상류 한계·하류 한계 위치 티칭 → (기울어짐 모드) 하류 끝에서 좌우 기울기 티칭. 결과: 컨베이어 좌표계(X Y Z U V W) + 상·하류 한계 + 집는 구역. 두 티칭 점은 될수록 멀리.
- **보정 품질 (290-030):** mm/화소, 보정 오차(Error)·기울기(Tilt)가 1 을 넘으면 나쁜 보정.
- **엔코더 (060/070/120):** 컨베이어마다 엔코더. Cnv_Pulse 로 확인. 로봇·엔코더·방향·종류·비전 시퀀스를 바꾸면 다시 보정.
- **집는 구역 (150/160):** 상류 한계 = 부품이 넘으면 집기 시작, 로봇이 닿는 한 될수록 상류로. 하류 한계 = 집기를 시작했으면 넘어도 끝까지 함, 될수록 하류로 (속도와 로봇 시작 위치에 따라). 대각선 한계 가능 (흐름과 직각/평행이면 오류 4415). 프로그램: Cnv_Upstream / Cnv_Downstream.
- **큐 (180/190):** Cnv_QueReject 기본 0 mm (같은 부품이 여러 번 등록됨) → 부품 크기 정도로. 두 번째 촬영 때 같은 부품의 위치가 첫 등록에서 조금 어긋나기 때문 (카메라·컨베이어 오차). 큐는 컨베이어 X 로 정렬, Cnv_QueGet(…, 0) = 가장 하류. Cnv_QueGet 은 동작 명령 안에서만 따라감. 로봇을 일시 정지하면 트래킹 복구 불가 (4403).
- **정확도 (290-020/030/040, 130-010):** 검출 정확도는 필요한 집기 정확도의 약 3 배 좋아야 함. 시야가 넓으면 mm/화소가 커짐 → 작업 거리 단축·고해상도·긴 렌즈. 기준점은 정원(Blob). 노출이 길면 흐려짐 (예: 100 mm/s 에서 0.5 mm 흐림 허용 → 5 ms). 형광등 깜박임 → LED. 공구 편심은 일정한 집기 오프셋. 카메라와 컨베이어 평행, 엔코더 미끄럼·진동 없게. 공구·부품을 바꾸면 Z 조정.
- **문제 해결 (290-050):** 검출 실패 → 노출 줄임, 형상 점수(Accept) 조정, 검색 창 줄임, NumberToFind 1, 필요 없는 Scale/Angle 끔. 두꺼운 부품은 옆면이 윗면과 섞임 → 작업 거리 늘리기·긴 렌즈. 4406 은 큐 삭제 후 재개.
