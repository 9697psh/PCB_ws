# 그리퍼 시험 색인

시험마다 폴더 하나. 덮어쓰지 않는다. 실패한 시험도 지우지 않고 원인을 적는다.

| 폴더 | 무엇 | 결과 |
|---|---|---|
| calib, sweep_main, sweep_missing, cases, figures | 2026-12-03 짧은 조건 확인 (컵 A Ø6, 시각 폴더 규칙 전) | 전체 흐름 동작 확인 |
| 20261204_081422_pick | 컵 A Ø5 적용 후 집기 확인 (USD sha256 78898db08e62…) | 판정 ok, 미끄러짐 0.004 mm, 놓은 오차 0.000 mm, success.gif |
| 20261204_081508_pick_missing | 컵 A Ø5, RP2040 없는 보드 | 컵 a Open / b Closed → partial (누락 감지), fail.gif |
| 20261204_081546_t4_scan_cupA5 | Ø5 에서 T4 조건 찾기 (move:0.15, 40/50/60 kPa) | 컵 1개는 60 kPa 에서도 떨어짐, 2컵은 50·60 성공 / 40 미끄러짐 → T4 를 60 kPa 로 |
| 20261204_081625_cases_cupA5 | 트러블슈팅 사례 7개 (Ø5) | 7개 모두 고치기 전 실패 → 고친 후 성공 재현. 그림 figures/cases/ |
| 20261204_083258_industry_compare | 산업 기준(Schmalz·SMC)·연구(IJEEE 2025, Dex-Net 3.0)와 비교 (계산만, 시뮬레이션 아님. tools/industry_compare.py) | 2컵 Ø5+Ø8 S=4.4 (공칭)/2.8 (유효), 1컵 Ø5 S=1.2 → 기준 미달. 2컵 시뮬 경계(40 미끄러짐/50 성공) ≈ Schmalz S=2 |
| 20261204_082715_cell_release_fix | 셀 복사본으로 '놓은 보드 따라 올라감' 재현·수정 (NOTE.md) | 원인: 과잉 구속 + 컵 A 끊김·재부착 중 off(). 컵 A 축방향 잠금 + 합 한계로 1·2 배속 60 s 끊김 0, 실패 0 |
| 20261204_083323_pick | 최종 USD (deb2c54d) 집기 확인 | ok, 놓은 오차 0.000 mm, success.gif |
| 20261204_083433_pick_missing | 최종 USD, RP2040 없는 보드 | partial, fail.gif. 놓기 반복 15 회 따라 올라감 0 |
