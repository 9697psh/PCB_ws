# scara: SCARA 컨베이어 트래킹 셀과 흡착 그리퍼

Epson GX4-A351 SCARA 가 움직이는 컨베이어 위 Pico W 를 RealSense D455 로 찾아, 벨트 속도에 맞춰 따라가며 흡착으로 집고 트레이에 방향을 맞춰 놓는 Isaac Sim 5.1 / ROS 2 Jazzy 셀입니다.

| 폴더 | 내용 | 시작 문서 |
|---|---|---|
| [scara_cell/](scara_cell/) | 셀 (씬, 비전, 추적·궤적 계획, ROS 2 노드, Epson SPEL 예제) | [scara_cell/README.md](scara_cell/README.md), 동작 원리 [scara_cell/docs/how_it_works.md](scara_cell/docs/how_it_works.md) |
| [scara_description/](scara_description/) | 로봇·흡착 그리퍼 모델 (URDF, USD, 메시, STEP)과 흡착 실험 | 흡착 실험·산업 기준 비교 [scara_description/EXPERIMENTS.md](scara_description/EXPERIMENTS.md) |

## 발표 순서로 본 문서

1. [SCARA 컨베이어 트래킹 원리 (개요)](scara_cell/docs/SCARA_컨베이어_트래킹_원리.pdf)
2. [동작 원리와 구현 위치](scara_cell/docs/how_it_works.md) ([PDF](scara_cell/docs/how_it_works.pdf))
3. [Epson 컨베이어 트래킹 방식 적용 결과](scara_cell/docs/Epson_컨베이어트래킹_적용결과_20261203.pdf)
4. [카메라·컨베이어 보정과 집는 구역 시험](scara_cell/docs/카메라_컨베이어_보정_집는구역_시험_20261204.pdf)
5. [벨트·로봇 속도 실험 결과](scara_cell/docs/3단계_속도실험_결과_20261204.pdf)
6. [흡착 그리퍼 실험과 산업 기준 비교](scara_description/EXPERIMENTS.md) ([PDF](scara_description/EXPERIMENTS.pdf))
7. [흡착 실험 요약 (숫자 표)](scara_description/experiments/figures/summary.md)
8. [2모듈 그리퍼 판단 기준을 정한 과정](scara_cell/docs/2모듈_그리퍼_판단기준_과정_20261204.pdf)
9. (참고) [Epson 컨베이어 트래킹 조사 메모](scara_cell/docs/epson_conveyor_tracking_notes.md)

## 이 저장소에 없는 것

용량 때문에 올리지 않았습니다. 원래 PC 의 `~/scara_cell`, `~/scara_description` 에 있습니다.

- `scara_cell/test_logs/` (시험 로그·사진·영상, 약 1.4 GB), `scara_cell/out/`: 문서 안 `test_logs/...` 링크는 이 저장소에서는 열리지 않습니다
- `scara_description/versions/` (설계를 바꾸기 전 사본)
- 원자료 배열 (`*.npz`, `*.npy`), 압축본, 파이썬 캐시
- Epson RC+ 8.0 사용자 가이드 원문 PDF (저작권). 문서에 인용한 그림 몇 장만 출처를 적어 넣었습니다

경로는 원래 PC 기준(`~/scara_cell`, `~/scara_description`)으로 적혀 있습니다. 다른 곳에 받으면 두 폴더를 홈 아래에 같은 이름으로 두거나 링크를 거세요.
