# 4단계: 2모듈 그리퍼 (v4, 2026-12-03)

- `scara_dual_gripper.urdf` : 로봇 + 2모듈 그리퍼. **직접 고치지 말고** `python3 tools/make_dual_gripper_urdf.py` 로 다시 만든다 (설계값은 스크립트 맨 위 `P`).
- `scara_dual_gripper/scara_dual_gripper.usd` : Isaac 용 (`~/isaacsim/python.sh tools/import_dual_gripper_robot.py`). 관절 게인과 Surface Gripper 4 개 (SurfaceGripper_Aa/Ab/Ba/Bb).
- `dual_gripper_params.json` : 설계값 (셀 코드 run_dual_cell.py 가 읽는다).
- `preview_dual_gripper_v*.png` : Isaac 없이 그린 미리보기 (`python3 tools/preview_urdf_tool.py robot/scara_dual_gripper.urdf 출력.png`).
- 로봇 부분은 `~/scara_description/urdf/scara_gripper.urdf` 에서 복사한다 (그리퍼 세션 파일, 수정하지 않음).

## 구조 (v4)
- 샤프트 아래 브래킷(샤프트가 가운데) 양 끝에 모듈 A(-x), B(+x). **간격 31 mm 고정** = 벨트 위 두 열 간격 (패널 배치 추정값).
- 모듈마다 **승강**(`lift_a`, `lift_b`: 0 = 내림, 15 mm = 올림)과 **회전**(`mod_a_rot`, `mod_b_rot`). 회전 0 일 때 컵 줄 = 브래킷과 직각.
- 헤드: 그리퍼 세션 헤드(윗부분 28 x 28 mm)는 31 mm 간격에 두 개가 안 들어가서 **폭 18 mm 좁은 헤드**를 단순 도형으로 새로 그렸다 (가정 설계).
  컵 위치·지름·입술 높이는 그대로 (컵 A Ø6 / B Ø8, 13.85 mm 간격) -> 보드-TCP 관계와 흡착 판정이 같다.
- 로봇 받침 30 mm (URDF world_fixed). 도구 길이(샤프트 아랫면 -> 컵 A 입술) 98 mm 라 받침 없이는 트레이 위로 30 mm 를 못 든다.

## 이력
v1 A 고정 + B 간격 가변 (샤프트가 한쪽으로 치우침) -> v2 대칭 간격 가변 -> v3 간격 75 mm 고정 + 승강 -> v4 옆 열 31 mm + 좁은 헤드 (모두 사용자 결정).

## 가정값과 확인할 것
- 헤드 몸체, 승강·회전 구동부의 치수와 질량은 가정값. 실제 부품(소형 실린더, 지름 18 mm 전동 회전축)을 고르면 바꾼다.
- 두 보드를 들고 있을 때 모듈 회전은 ±25° 안 (그 이상 돌리면 두 보드가 엇갈려 부딪힌다).
