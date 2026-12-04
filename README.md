# pcb_ws: PicoW 기판 불량 검사 및 Tripler 조립과 이력 관리 시스템 (Isaac Sim 디지털 트윈)

```
~/pcb_ws/
├── src/
│   └── pcb_interfaces/     팀 공용 msg / srv / action. colcon 으로 빌드
├── scara_bundle/           스카라 담당이 준 번들 (로컬 전용, git 제외)
└── isaac/                  (COLCON_IGNORE: colcon 빌드 대상 아님)
    ├── isaac_env.sh        Isaac 실행 전에 source: ROS2 bridge + pcb_interfaces (Python 3.11)
    ├── build_interfaces_isaac.sh   pcb_interfaces 를 Isaac 용 (Python 3.11) 으로 빌드 -> install_isaac/
    ├── v4/                 ★ 최종: 미니 SMT 셀 (AOI, 커팅, 스카라 A/B, 로봇 B Tripler 조립, AMR 2 대, ROS 브리지)
    ├── v3/                 보관: 컨베이어 라인 공장 (벨트 구간 + 분기, 2026-11-30)
    ├── v2/                 보관: 정상 보드가 분기되던 셀 (2026-11-30 사본, 브랜치 v2)
    ├── v1/                 보관: 스토퍼 셀 (2026-11-27 ~ 29, 브랜치 v1)
    └── picow_cell -> v4    링크 (예전 경로 `isaac/picow_cell` 명령이 그대로 된다)
```

- 최종 셀: [isaac/v4/README.md](isaac/v4/README.md)
- 인터페이스: [src/pcb_interfaces/README.md](src/pcb_interfaces/README.md)
- 팀 약속 (SMT 인터페이스 v2, 시스템 모니터 팀 소유): `isaac/v4/smt_ros/smt_contract.py`
- `~/cobot3_ws/isaacpjt/picow_cell` 은 `isaac/picow_cell` (= v4) 을 가리키는 링크다.
- 에셋 (`isaac/v*/assets/`), 백업, 촬영 사진, 문서 그림 / 영상은 용량 때문에 저장소에 올리지 않는다.
- 로봇 원본 (URDF / 메시) 은 수업 폴더 `~/cobot3_ws/isaacpjt/M0609` 를 쓴다 (에셋을 다시 만들 때만 필요, `M0609_DIR` 로 바꿀 수 있다).

```bash
# 인터페이스 빌드 (정의를 고치면 둘 다)
cd ~/pcb_ws && source /opt/ros/jazzy/setup.bash && colcon build && source install/setup.bash   # 다른 노드용 (Python 3.12)
bash ~/pcb_ws/isaac/build_interfaces_isaac.sh                                                   # Isaac 용 (Python 3.11)
# 최종 셀 혼자 실행 (팀 망 없이)
source ~/pcb_ws/isaac/isaac_env.sh && cd ~/pcb_ws/isaac/v4 && ~/isaacsim/python.sh run_scene_v4.py --no-ros --no-amr-depart --panels 3
```
