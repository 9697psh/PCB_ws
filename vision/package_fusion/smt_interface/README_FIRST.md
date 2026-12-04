# 비전 팀 전달: 인터페이스 v0.3.2 + SMT 약속 v2 (2026-12-01)

| 폴더 / 파일 | 무엇 | 할 일 |
| --- | --- | --- |
| `pcb_interfaces/` | 팀 공용 ROS 메시지 **v0.3.2** (⑥ `PcbImage` 에 `depth` 칸) | 워크스페이스 `src/` 에 넣고 빌드 (아래) |
| `INTERFACE_PROMPT.md` | 예전 컨베이어 셀 약속 ① ~ ⑲ (v0.3.2) | 참고 |
| `smt_interface/` | SMT 셀 (6 장 패널) 약속 **v2**: `smt_contract.py`, 약속 문서, 검사기, 가짜 Isaac 셀 | 비전 프로젝트에 폴더째 복사. `smt_contract.py` 는 고치지 않는다 |
| `smt_interface/PROMPT_VISION.md` | **비전 작업 프롬프트** (패널 사진 → S6 판정) | AI 에 붙여 넣고 시작 |

```bash
cp -r pcb_interfaces ~/<워크스페이스>/src/
cd ~/<워크스페이스> && colcon build --packages-select pcb_interfaces && source install/setup.bash
ros2 interface show pcb_interfaces/msg/PcbImage | grep -c "^sensor_msgs/Image"   # 2 면 v0.3.2
python3 smt_interface/smt_contract.py                                            # 결과: PASS (약속 v2)
```

시험은 반드시 자기 PC 안에서만: `export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (팀 망 130 금지).
문의: yuchan (인터페이스 관리)
