# 비전 → 시스템 모니터 시험 데이터 (2026-12-02)

패널 1 장 (녹화 패널 aoi_panel_303, 1280 x 960, 정답 있음) 을 비전 노드(융합 모델)로 판정한 결과.
비전 노드에서 panel_id 는 7 로 보냈다.

| 파일 | 무엇 | 토픽 |
|---|---|---|
| `S6_unit_results_panel303.json` | 비전이 보낸 S6 그대로 (reason, board_box_px, defects[] + poly_px, result, scores). smt.check = [] | S6 `/smt/vision/unit_results` |
| `annotated_panel303.jpg` | 비전 근거 그림 | ⑲ `/vision/annotated` |
| `input_panel303/aoi_panel_303.png` | 패널 사진 (1280 x 960) | ⑥ image |
| `input_panel303/aoi_panel_303.npy` | 깊이 float32 (960 x 1280), m, 0 = 없음 | ⑥ depth (32FC1) |
| `input_panel303/aoi_panel_303.json` | 녹화 정보: 유닛 자리·정답 label·보드 이름, 카메라 mm_per_px 0.13253 | (S5 · S8 를 만들 재료) |
| `poly_px_check_panel303.png` | poly_px 를 사진에 그려 본 확인 그림 | - |
| `EVIDENCE_V2_REPLY.md` | 근거 v2 질문 1 ~ 6 답 | - |

판정 label [1, 0, 0, 3, 0, 2] = 정답 [1, 0, 0, 3, 0, 2] (Break1 / 정상 / 정상 / incline 5° / 정상 / missing4).
