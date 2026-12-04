# SPEL+ 프로그램 초안 (실제 Epson 장비용)

`PickParts.prg`는 시뮬레이션의 Epson 에뮬레이터(`ros/epson_cnv_node.py`)와 **같은 흐름**으로 쓴 SPEL+ 초안입니다. 구조는 RC+ 8.0 컨베이어 트래킹 공식 예제(비전 컨베이어, 직선)를 따랐습니다. 근거는 [docs/epson_conveyor_tracking_notes.md](../docs/epson_conveyor_tracking_notes.md)에 있습니다.

**아직 실제 컨트롤러에서 돌려 본 적이 없는 초안입니다.** `TODO(VERIFY)` 표시는 매뉴얼에서 확인하지 못한 부분입니다.

## 흐름 대응

| 단계 | SPEL+ (`PickParts.prg`) | 시뮬레이션 (`epson_cnv_node.py`) |
|---|---|---|
| 촬영 + 엔코더 래치 | `On TRIG_IO` (출력 하나로 둘 다) | 시뮬레이터 `/conveyor/latch` |
| 큐 추가 | `Cnv_QueAdd CNV, Cnv_Point(CNV, x, y)` | `que_add()` (가까운 중복 거부) |
| 보드 각도 | 큐가 실제로 늘었을 때만 `gPartU()`에 따로 보관 | 큐 항목에 같이 저장 |
| 구역 대기 | `Wait Cnv_QueLen(CNV, CNV_QUELEN_PICKUPAREA) > 0` | `que_len_pickup()` |
| 따라가며 집기 | `Jump Cnv_QueGet(CNV) :U(uPick)` → `On VAC_IO` → `Wait 0.15` | `jump_track()` |
| 흡착 확인 | 컵별 진공 스위치 `Sw(VACSW_A/B)` (한 컵만 = 부품 누락 의심) | 시뮬레이터 컵 상태 (`judge`) |
| 방향 맞춰 놓기 | `Jump PlacePoint(gSlot) :U(uPlace)` → `Off VAC_IO` | `jump_place()` |
| 하류 통과 | 오류 4406 → `Cnv_QueRemove` → `EResume WaitParts` | `Cnv4406` |

## 시뮬레이션에서 나온 주의점

**처음 검출을 바로 `Cnv_QueAdd`하면 밀봉 실패가 많습니다.** 공식 예제처럼 매 촬영에서 처음 본 부품을 바로 큐에 넣고, 이후 검출은 컨트롤러가 중복으로 거부하는 방식으로 시험했습니다(`test_logs/20261203_162733_epson_emulator_vacuum_60s`).
- 처음 검출은 PCB가 시야 가장자리에 막 들어온 순간의 한 장이라 오차가 최대 약 1 mm였습니다.
- 컵 A의 밀봉 여유(±0.5 mm)를 자주 넘어 **밀봉 실패 11/24**, 놓은 수 13장이었습니다. 피커 방식(약 45장 평균)은 22장이었습니다.
- 권장: 비전 쪽(Vision Guide 또는 외부 비전 PC)에서 같은 부품을 여러 장 보고, 각 장의 래치 엔코더로 벨트 좌표를 맞춰 평균한 뒤 **한 번만 등록**합니다. 에뮬레이터의 `register_after` 옵션이 이 방식입니다.
- 컵 A를 지름 5 mm로 바꾸면(그리퍼 세션 검토 중) 여유가 ±1.0 mm가 됩니다.

## 실제 장비에서 확인할 것 (TODO(VERIFY))

1. **SCARA에서 큐 점에 `:U()` 붙이기:** 가이드에는 6축 예제(`Jump3 Cnv_QueGet(1):Z(0):U(90):V(0):W(180)`)만 있었습니다.
2. **`Cnv_QueLen(CNV)` (구역 인자 없음)의 의미:** 전체 개수인지 확인. 중복 거부 여부를 이 값의 증가로 판단합니다.
3. **보드 각도(u)를 큐와 함께 다루는 공식 방법:** 명령 목록 페이지(170-010-100) 확인 필요. 있으면 `gPartU()` 배열을 없앱니다.
4. **I/O 번호:** 트리거, 진공 밸브, 컵별 진공 스위치 배선.
5. **놓는 점 P10~P15 티칭:** 높이는 포켓 바닥 위 0.3 mm. 시뮬레이션에서 눌러 넣으면 보드가 튕겼습니다.
6. **컨베이어 보정:** 펄스/mm, 상류·하류 한계를 시뮬레이션 값(x −0.24 ~ −0.03 m에 해당하는 구간)과 맞춤.
7. **지원 컨트롤러와 옵션 라이선스:** 제품 페이지에는 RC700A만 적혀 있었습니다.
