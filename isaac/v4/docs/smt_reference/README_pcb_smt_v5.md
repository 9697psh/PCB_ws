# pcb_smt_v5 — PicoW 기판 불량 검사 및 tripler 조립과 이력 관리 시스템

v4 묶음에서 달라진 점: 테이블 밑 가로대 삭제, AMR 을 중앙 테이블 옆(두 로봇 사이)으로 옮김, 로봇 A 가 NG·REPAIR 를 AMR 에 바로 적재, 조립 테이블과 조립 지그 삭제(Tripler 네스트 트레이에서 바로 조립).

| 폴더 | 파일 | 내용 | 프로젝트에서 둘 자리 (`pcb_ws/isaac/picow_cell/` 기준) |
| --- | --- | --- | --- |
| `01_배치_STEP` | `smt_cell_layout_v5.step` | 셀 배치 | `assets/SMT_asset/` |
| | `smt_cell_layout_v5_notes.md`, `smt_cell_layout_v5_top.png` | 바뀐 것, 좌표 표, 검사 결과, 도달 범위 | `docs/smt_reference/` |
| `02_그리퍼_RG2` | `rg2_pico_gripper.step` | RG2 + 전용 핑거팁 (원점 = 플랜지) | `assets/SMT_asset/gripper/` |
| | `rg2_pico_fingertip.step` | 핑거팁 단품 | `assets/SMT_asset/gripper/` |
| | `pico_tray_notched.step` | 핑거 홈을 판 6 포켓 트레이 | `assets/SMT_asset/edited/` |
| | `tripler_nest_tray.step` | 위치 결정 핀을 단 Tripler 트레이 (조립 지그를 대신한다) | `assets/SMT_asset/edited/` |
| | `rg2_clearance_check.step`, `.png` | 간섭 확인 장면 2 개 | `assets/SMT_asset/gripper/` |
| | `robot_b_gripper_note.md` | 그리퍼 검토, 세부 동작, 체결 방식 | `docs/smt_reference/` |
| `03_프롬프트` | `scenario_prompt_v3.txt` | 시나리오 (02 ~ 14) | `docs/smt_reference/` |
| | `handoff_line_prompt_v3.md` | 라인 / AMR PC 에 넘길 프롬프트 | `docs/smt_reference/` |
| `04_기획문서` | `project_requirements_v3.md` | 문제 정의, 목표, 요구사항, Critical Point, 흐름도 | 팀 문서 |
| `tools` | `gripper_cfg.py`, `layout_cfg.py` | 그리퍼·핑거 홈 치수, 배치 좌표 | `cad/` |
| | 나머지 `.py`, `gripper_check.json` | STEP 을 만들고 검사한 스크립트와 결과 | 참고용 |

- 단위는 모두 mm 이다
- `tools` 의 스크립트를 다시 돌리려면 CadQuery (`pip install cadquery`) 와 원본 `smt_cell_layout_v2.step`, 공개 RG2 메시 (`Osaka-University-Harada-Laboratory/onrobot`) 가 필요하다
- 확인하지 않은 것은 각 문서의 "확인 안 함" 절에 있다. Isaac Sim 에서 돌려 본 것은 없다
