# vision: Pico W PCB 불량 검출 비전

Isaac Sim 으로 찍은 Pico W 보드 사진(RGB-D)에서 불량(파손, 누락, 조립 불량)을 찾아 정상 / 수리 가능 / 폐기를 정하는 비전 파트입니다. PatchCore → YOLO 2단계 검사에서 시작해, YOLO11s-seg 와 깊이 측정을 함께 쓰는 점수 기반 융합 판정으로 바뀌었습니다.

전체 흐름, 날짜별 기록, 수치, 발표 순서는 [비전_발표자료_정리.md](비전_발표자료_정리.md) 에 있습니다. 슬라이드용 그림은 [presentation_assets/](presentation_assets/) 에 슬라이드 순서대로 번호가 붙어 있습니다.

| 폴더 | 내용 |
|---|---|
| [package/](package/) | ROS 2 패키지 첫 판: 검사 노드 `pcb_inspection_ros`, 인터페이스 `pcb_interfaces` |
| [package_fusion/](package_fusion/) | ROS 2 패키지 융합 판 (YOLO-seg + 깊이), SMT 셀 연동 `smt_interface`, 도구, 문서 |
| [pcb_inspector/](pcb_inspector/) | 점수 → 등급 → 처분 판정 알고리즘과 오프라인 평가 ([README](pcb_inspector/README.md)) |
| [model/yolo/pcb_inspection_compare/](model/yolo/pcb_inspection_compare/) | YOLO·PatchCore 학습과 모델 비교 코드, 결과 표 |
| [documentary/](documentary/) | 판정 알고리즘 설계 PDF, 발표 슬라이드(pptx), 실험 비교 페이지 |
| [inspection_output/](inspection_output/) | ROS 검사 결과 표(csv) |
| [doc/](doc/), [memo/](memo/) | 라벨링 가이드, 메모 |

## 이 저장소에 없는 것

용량과 저작권 때문에 올리지 않았습니다. 원래 PC 의 `~/vision` 에 있습니다.

- 모델 가중치 (`*.pt`): 학습 코드로 다시 만들 수 있습니다
- 학습·평가 사진과 라벨 (데이터셋, `pcb_inspector/data_zoom/`, 검사 캡처 사진)
- Isaac Sim 환경과 Pico W STEP·USD 에셋 (`aisaac/`, 약 720 MB). Isaac 셀은 이 저장소 main 브랜치의 `isaac/` 에 있습니다
- 백업 폴더, 빌드 결과(`build/`, `install/`, `log/`), 가상환경, 압축본, 원자료 배열(`*.npz`, `*.npy`)
- IPC 수리 규격 PDF (저작권)

경로는 원래 PC 기준(`~/vision/...`)으로 적혀 있습니다.
