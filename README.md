# pcb_ws: Pico W PCB 검사 셀 프로젝트

```
~/pcb_ws/
├── src/
│   └── pcb_interfaces/     팀 공용 msg / srv / action (초안). colcon 으로 빌드
└── isaac/                  (COLCON_IGNORE: colcon 빌드 대상 아님)
    ├── isaac_env.sh        Isaac 실행 전에 source (isaac_ros 대신): ROS2 bridge + pcb_interfaces(Python 3.11)
    ├── build_interfaces_isaac.sh   pcb_interfaces 를 Isaac 용(Python 3.11)으로 빌드 -> install_isaac/
    └── picow_cell/         Isaac Sim 셀 (씬 + 실행 스크립트). isaac_python 으로 실행
```

- 인터페이스: [src/pcb_interfaces/README.md](src/pcb_interfaces/README.md)
- Isaac 셀: [isaac/picow_cell/README.md](isaac/picow_cell/README.md), 팀 규약 중 Isaac 몫: [isaac/picow_cell/docs/team_interface.md](isaac/picow_cell/docs/team_interface.md)
- `~/cobot3_ws/isaacpjt/picow_cell` 은 `isaac/picow_cell` 을 가리키는 링크다 (예전 명령도 그대로 된다).
- 로봇 원본(URDF / 메시)은 수업 폴더 `~/cobot3_ws/isaacpjt/M0609` 를 그대로 쓴다 (에셋을 다시 만들 때만 필요, `M0609_DIR` 환경 변수로 바꿀 수 있다).

```bash
# 인터페이스 빌드 (정의를 고치면 둘 다)
cd ~/pcb_ws && source /opt/ros/jazzy/setup.bash && colcon build && source install/setup.bash   # 다른 노드용 (Python 3.12)
bash ~/pcb_ws/isaac/build_interfaces_isaac.sh                                                   # Isaac 용 (Python 3.11)
# Isaac 셀 실행: 팀 규약 모드 (새 터미널, ros_set 하지 말 것)
source ~/pcb_ws/isaac/isaac_env.sh && cd ~/pcb_ws/isaac/picow_cell && isaac_python run_scene.py --team
```
