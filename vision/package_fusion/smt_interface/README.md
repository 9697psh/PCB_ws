# smt_interface — SMT 셀 인터페이스 약속 v2

PicoW 6 장 패널 → AOI → 분류(로봇 A) → Tripler 조립(로봇 B) → AMR 반출 셀(pcb_smt_v5, 시나리오 02 ~ 14)의 팀 약속과 시험 도구.
`pcb_interfaces` 는 바꾸지 않는다 (SR-22). 새 신호는 모두 `/smt/...` `std_msgs/String` JSON.
ROS 패키지가 아니다 (`COLCON_IGNORE`). 파일을 그대로 복사해 쓴다.

| 파일 | 무엇 | 누구에게 |
| --- | --- | --- |
| `SMT_INTERFACE_PROMPT.md` | 약속 전체 (AI 에 붙여 넣는 프롬프트) + 팀이 정할 것 | 모두 |
| `smt_contract.py` | 이름, QoS, JSON 칸, 검사, 예시. **글과 다르면 이 파일이 맞다** | 모두 (고치지 않음) |
| `PROMPT_ISAAC.md` | Isaac 라인·AMR / 로봇 PC 작업 프롬프트 (ROS 연결 층) | Isaac |
| `PROMPT_VISION.md` | 비전 PC 작업 프롬프트 (패널 판정 → S6) | 비전 |
| `smt_contract_check.py` | 오가는 /smt 토픽을 받아 약속대로인지 검사 (받기만) | 모두 |
| `smt_fake_isaac.py` | 물리 없는 가짜 Isaac 셀 (S1 ~ S5, S8, ⑥, S11, S12) | 비전, 시스템 모니터, 웹 시험 |

시스템 모니터 쪽 구현은 `../pcb_cell_manager/pcb_cell_manager/smt_monitor.py` (이력: `smt_history.py`). `smt_contract.py` 는 그 폴더에 링크로 들어가 있다 (사본이 하나뿐이게).

```bash
export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST     # 시험은 이 PC 안에서만 (130 금지)
source /opt/ros/jazzy/setup.bash && source ~/sysmonitor_ws/install/setup.bash   # ⑥ 을 쓸 때 pcb_interfaces
python3 smt_contract.py                                   # 자체 검사
python3 smt_contract.py --table                           # 토픽 표
python3 smt_fake_isaac.py --self-disposition --auto 2     # 가짜 셀 (시스템 모니터 없이)
python3 smt_contract_check.py --duration 60 --expect S1,S2,S3,S4,S5,S8,S11,S12
```

약속을 바꿀 때는 `smt_contract.py` 의 `VERSION` 과 `SMT_INTERFACE_PROMPT.md` 를 함께 고쳐 다시 나눠 준다. 관리: yuchan
