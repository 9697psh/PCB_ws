"""[PCB 공장] 씬 실행 + 셀 조작 함수 (벨트 구간, 분기, 흡착, 트레이 잠금, 팔 이동)

씬: scenes/pcb_factory.usd  (build_factory_env.py -> build_scene.py 가 만든다). 라인 1 (Pico W) 을 움직인다
    투입 장비에서 PCB 가 나온다 -> 검사 박스에서 MAIN 구간이 서고 카메라로 찍는다 -> 분기 문에서 경로가 갈린다
      폐기 (route branch):          분기 문이 열려 BRANCH 구간(내려가는 벨트)을 타고 폐기 상자에 떨어진다
      정상 / 수리 가능 (route pick): PICK 구간을 타고 로봇팔 앞 정지점에 오면 PICK 구간이 곧바로 선다 ->
                           M0609(+UR10 흡착 그리퍼)가 집어 AMR(iw_hub) 위 트레이(0 정상 / 2 수리-누락 / 3 수리-조립 불량) 포켓에 놓는다
      (처리 규칙 v3 = cell_config.ROUTE_OF_LABEL. v2 까지는 반대였다: 정상이 분기 -> 상자, 불량을 팔이 담았다)
    벨트 구간 (cell_config.ZONES): main 1, pick 2, branch 3. 명령(command_zone)과 현장 정지(검사 촬영, 경로 대기,
    정지점 도착)를 따로 들고 있다가 "명령이 켜짐이고 현장 정지가 없을 때"만 돈다 (팀 규약 v0.3 PLAN)
    AMR 은 예제와 같은 ROS 토픽(/cmd_vel, /chassis/odom, /tf, 라이다)으로 움직인다 -> Nav2 그대로 사용

실행 (새 터미널, ros_set 하지 말 것):
    source ~/pcb_ws/isaac/isaac_env.sh               # ROS2 bridge + pcb_interfaces(Python 3.11) 경로 등록 (isaac_ros 대신)
    cd ~/pcb_ws/isaac/picow_cell
    isaac_python run_scene.py --team                 # 팀 규약 모드: cell_manager 의 신호대로 움직인다 (아래)
    isaac_python run_scene.py                        # 씬만 실행. 벨트가 돌고 AMR 은 ROS 명령을 기다린다
    isaac_python run_scene.py --no-ros --demo --pcb mixed   # 데모: 폐기는 분기 -> 폐기 상자, 정상 / 수리 가능은 팔 -> AMR 트레이
    isaac_python run_scene.py --headless --test      # 화면 없이 자체 점검 (PASS/FAIL 출력)
    isaac_python run_scene.py --headless --record docs   # 데모를 영상(mp4, gif)으로 녹화
    isaac_python run_break.py                        # 불량 보드만 올려서 실행 (run_normal / run_missing / run_assemble_error 도 같다)

옵션:
    --amr-at-dock   AMR(과 트레이)을 셀 앞 정차 위치에서 시작 (씬 파일은 바꾸지 않는다)
    --demo          데모: 벨트 위 보드를 종류대로 보낸다 (폐기 -> 분기 -> 폐기 상자, 정상 / 수리 가능 -> 팔 -> 그 종류 트레이)
                    --pcb 가 없으면 보드가 기본 Pico W(정상)라 모두 팔 앞으로 간다. 분기까지 보려면 --pcb mixed / break ...
    --quit-when-done  --demo 가 끝나면 종료 (화면 없이 시험할 때)
    --no-ros        ROS2 bridge 를 켜지 않는다 (AMR 의 ROS 그래프는 동작하지 않는다)
    --shots DIR     전체 보기 카메라 사진을 DIR 에 저장 (--test 와 같이)
    --record DIR    데모 + AMR 출발 장면을 녹화해 DIR 에 picow_cell_demo.mp4 / .gif 로 저장하고 종료
    (--test 와 --record 는 /cmd_vel 을 직접 보낸다 -> 이 PC 안에서만 보이는 ROS 도메인으로 바꿔서 실행한다)
    --pcb 종류      벨트 위 보드를 이 종류로 바꾼다: normal / break / missing / assemble_error (build_pcb_assets.py 를 먼저 실행)
                    mixed 면 보드마다 정상 / 불량을 무작위로 (정상 확률 cell_config.FEED_NORMAL_RATIO)
    --variants 1,2,3   그 종류의 몇 번 보드를 올릴지 (벨트에는 3 개까지. 기본은 1 번부터)
    --feed          보드를 계속 공급한다: 벨트 시작 쪽에 새 보드를 하나씩 놓는다 (벨트 위 3 개까지)
                    --demo 와 같이 쓰면 끝없이 옮기고, 트레이 포켓 10 개가 차면 트레이를 비운다
    --seed N        --pcb mixed 의 무작위 순서를 고정한다 (같은 N 이면 같은 순서)
    --team          팀 규약 모드: 처음 보드 3 개 없이, 벨트는 멈춘 채로 시작한다 (--amr-at-dock 이 저절로 켜진다)
                    보드는 /sim/spawn_one 으로만 나오고, 벨트는 /conveyor/run 대로, 팔은 /robot/sort 대로 움직인다
    --belt-on       --team 에서 벨트를 켠 채로 시작한다
    --vision        비전 연동 시험 (cell_manager 없이): Isaac 이 PCB 를 한 장씩 소환하고, 찍은 사진을 ⑥ 으로 보내고,
                    ⑦ /vision/result 로 온 그 pcb_id 의 판정(label 0 ~ 3)대로 트레이에 담는다. 판정과 정답이 맞는지 로그에 남긴다

팀 규약 v0.3 호환 모드 (~/pcb_ws/src/pcb_interfaces, ROS 를 켜고 실행하면 항상. TeamLink 클래스):
    지금 씬은 벨트 하나 + 스토퍼라 구간·분기가 없다 -> cell_manager 를 use_branch:=false 로 켠다 (정상도 팔이 담는다).
    새 공장 씬(구간 MAIN / PICK / BRANCH + 분기)이 생기면 ④ zone, ⑮ 경로, ⑧ DIVERTER / TRAY 를 제대로 처리하게 바꾼다.
    이 씬의 벨트 번호는 TeamLink.LINE_ID (1), 보드 종류는 "picow" 하나 (main 의 boards_by_type)
    ③ /sim/spawn_one               srv SpawnPcb       받음  그 벨트 시작 쪽에 PCB 한 장 (line_id, board_type, label 지정. 벨트에 보드가 있으면 거절)
    ④ /conveyor/run                ConveyorRun        받음  zone 0(전체) / 1(MAIN) 만 벨트에 적용. 2 PICK / 3 BRANCH 는 이 씬에 없어 무시
    ⑤ /inspection/camera/image_raw sensor_msgs/Image  보냄  검사 카메라 영상 (약 10 Hz, 웹 / 모니터용)
    ⑥ /inspection/snapshot         PcbImage           보냄  보드가 검사 박스 가운데에서 찍힐 때 사진 한 장 (pcb_id, line_id, board_type 포함)
                                                            depth 칸에 같은 순간의 깊이 (32FC1, m) 를 같이 싣는다 (--no-depth 면 비운다)
    ⑧ /conveyor/arrived            PcbArrived         보냄  INSPECT (사진 찍음), PICK (스토퍼 = 팔이 집는 자리 도착)
    ⑨ /robot/sort                  action SortPcb     받음  그 pcb_id 보드를 집어 label(0 정상 / 1 파손 / 2 누락 / 3 조립 불량) 트레이에.
                                                            피드백 picked: 보드를 벨트에서 들어 올리면 true
    ⑮ /conveyor/route              PcbRoute           받음  분기가 없어 기록만 (BRANCH 가 오면 use_branch:=false 로 켜라고 경고)
    ⑰ /cell/estop_state            std_msgs/Bool      받음  true: 벨트 정지, 팔 그 자리 정지, 소환·분류 거절 / false: 멈추기 전 상태로
    ⑭ /sim/ground_truth            PcbResult          보냄  소환한 PCB 의 정답 라벨
    ⑦ /vision/result               PcbResult          받음  비전 판정 (--vision 에서 이대로 담는다)
    --save-images DIR  검사 박스 카메라가 찍은 사진을 DIR 에 png 로 저장 (깊이는 같은 이름 + _depth.npy / _depth.png)

    --quit-when-inspected   벨트 위 보드를 모두 찍으면 종료

다른 코드에서 쓰기:
    from run_scene import ...  가 아니라, 아래 PicowCell 클래스를 복사하거나 이 파일을 고쳐서 쓴다.
"""

import argparse
import itertools
import os
import random
import sys
import time
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true", help="화면 없이 실행")
parser.add_argument("--amr-at-dock", action="store_true", help="AMR 을 셀 앞 정차 위치에서 시작")
parser.add_argument("--demo", action="store_true", help="보드를 트레이로 옮기는 팔 데모")
parser.add_argument("--test", action="store_true", help="자체 점검 후 종료")
parser.add_argument("--no-ros", action="store_true", help="ROS2 bridge 를 켜지 않는다")
parser.add_argument("--shots", type=str, default="", help="전체 보기 카메라 사진을 저장할 폴더")
parser.add_argument("--record", type=str, default="", help="데모를 녹화해서 이 폴더에 mp4 / gif 로 저장")
parser.add_argument("--pcb", type=str, default="",
                    help="벨트 위 보드 종류: normal / break / missing / assemble_error / mixed (정상 + 불량 무작위)")
parser.add_argument("--variants", type=str, default="", help="그 종류의 몇 번 보드를 올릴지. 예: 1,2,3")
parser.add_argument("--feed", action="store_true", help="보드를 계속 공급 (벨트 시작 쪽에 새 보드를 놓는다)")
parser.add_argument("--seed", type=int, default=None, help="--pcb mixed 의 무작위 순서 고정")
parser.add_argument("--team", action="store_true", help="팀 규약 모드 (cell_manager 의 신호대로 움직인다)")
parser.add_argument("--belt-on", action="store_true", help="--team 에서 벨트를 켠 채로 시작")
parser.add_argument("--vision", action="store_true", help="비전 연동 시험 (cell_manager 없이 비전 판정대로 분류)")
parser.add_argument("--save-images", type=str, default="", help="검사 카메라 사진을 저장할 폴더")
parser.add_argument("--depth", dest="depth", action="store_true", default=True,
                    help="(기본으로 켜져 있다) 검사 카메라의 깊이도 찍는다: --save-images 폴더에 _depth.npy / _depth.png 저장, "
                         "ROS 를 켰으면 사진 ⑥ (PcbImage) 의 depth 칸에 실어 보낸다 (32FC1, m)")
parser.add_argument("--no-depth", dest="depth", action="store_false",
                    help="깊이를 찍지 않는다 (⑥ 의 depth 칸은 비워서 보낸다. 깊이 파일도 안 남는다)")
parser.add_argument("--quit-when-inspected", action="store_true", help="벨트 위 보드를 모두 찍으면 종료")
parser.add_argument("--quit-when-done", action="store_true", help="--demo 가 끝나면 종료")
parser.add_argument("--default-route", choices=["pick", "branch"], default=None,
                    help="--team 에서 ⑮ 경로가 안 와도 이쪽으로 (pick = 예전처럼 모두 팔 앞, cell_manager use_branch:=false 용)")
parser.add_argument("--trace", action="store_true", help="1 초마다 보드 위치, 구간 상태, 분기 문 각도를 출력 (문제 찾기용)")
parser.add_argument("--no-inspect-camera", action="store_true",
                    help="검사 카메라를 만들지 않는다 (사진, 깊이, ⑤ 영상, ⑥ 스냅숏이 안 나온다). 보드 없이 AMR 주행만 시험할 때 쓴다: "
                         "카메라 렌더링이 빠져 시뮬레이션이 빨리 돈다")
parser.add_argument("--no-viewport", action="store_true",
                    help="--headless 와 같이: 화면(뷰포트)을 그리지 않아 시뮬레이션이 빨리 돈다. 검사 카메라, 라이다, ROS 는 그대로다")
parser.add_argument("--render-every", type=int, default=1,
                    help="물리 N 걸음마다 한 번만 화면 / 카메라 / 라이다 / ROS 를 갱신한다 (기본 1 = 매번). "
                         "크게 하면 시뮬레이션이 빨리 돌지만 ROS 토픽(odom, tf, 라이다)이 그만큼 드물게 나온다. "
                         "주의: 2 이상이면 라이다 스캔이 번져 Nav2 장애물 지도에 가짜 장애물이 찍힌다 (2026-12-01 확인). AMR 주행 시험에는 쓰지 말 것")
args, _ = parser.parse_known_args()
if args.vision:
    args.team, args.belt_on = True, True  # 팀 규약 통신 위에서 돈다. 벨트는 계속 켠다
if args.team:
    if args.no_ros:
        print("[picow_cell] --team / --vision 은 ROS 로 움직이므로 --no-ros 와 같이 쓸 수 없습니다", flush=True)
        sys.exit(1)
    args.amr_at_dock = True              # 트레이가 팔 닿는 자리에 있어야 한다
    args.demo, args.feed = False, False  # 보드와 팔은 cell_manager 가 시킨다
if args.test or args.record:
    args.amr_at_dock = True              # 점검 / 녹화는 팔 -> 트레이 옮기기부터 하므로 AMR 이 셀 앞에 있어야 한다
    # 점검 / 녹화는 /cmd_vel 을 직접 보낸다. 같은 도메인의 다른 로봇(팀 LAN)이 받지 않도록 이 PC 안에만 머물게 한다
    os.environ["ROS_DOMAIN_ID"] = "99"
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    os.environ.pop("ROS_LOCALHOST_ONLY", None)
    os.environ.pop("ROS_STATIC_PEERS", None)

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저)
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.headless,
                                # --no-viewport: 화면(뷰포트)을 그리지 않는다. 검사 카메라와 라이다는 그대로 그린다 (화면 없이 시험을 빨리 돌릴 때)
                                "disable_viewport_updates": bool(args.headless and args.no_viewport)})

# ============================================================
# 2. 확장 켜기 (다른 Isaac 모듈 import 보다 먼저)
# ============================================================
from isaacsim.core.utils.extensions import enable_extension

if not args.no_ros:
    enable_extension("isaacsim.ros2.bridge")             # AMR 의 ROS 그래프(/cmd_vel, /odom, 라이다 ...)가 쓴다
enable_extension("isaacsim.robot.surface_gripper")       # 흡착 그리퍼
simulation_app.update()

# ============================================================
# 3. Isaac 모듈 import
# ============================================================
import numpy as np
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim, SingleXFormPrim
from isaacsim.core.utils.rotations import euler_angles_to_quat
from isaacsim.core.utils.stage import is_stage_loading, open_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.utils.numpy.rotations import rot_matrices_to_quats
from isaacsim.robot.surface_gripper import GripperView
from isaacsim.robot.surface_gripper._surface_gripper import GripperStatus
from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver
from isaacsim.sensors.camera import Camera
from PIL import Image as PILImage
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

import cell_config as cfg

PHYSICS_DT = 1.0 / 60.0
SESSION = time.strftime("%Y%m%d_%H%M%S")           # 저장하는 사진 이름에 붙는 실행 시각 (실행마다 다른 이름이 되게)
IMAGE_NUMBER = itertools.count(1)                  # 저장하는 사진 번호


def log(msg):
    print(f"[picow_cell] {msg}", flush=True)


# ============================================================
# 4. 셀 조작 클래스
# ============================================================
class PicowCell:
    """씬 안의 장치들을 한곳에서 다룬다. world.reset() 뒤에 만든다

    벨트:    set_belt_speed(0.1) / set_belt_speed(0)
    검사:    보드가 검사 박스 가운데에 오면 저절로 벨트를 세우고 -> 찍고 -> self.detect(사진) -> 벨트를 다시 돌린다
             결과는 inspection_results[보드 경로], 사진은 inspection_image().  끄려면 auto_inspect = False
    트레이:  lock_tray(True) 부착 / lock_tray(False) 분리,  tray_pose(),  pocket_position("pocket_0_0")
    흡착:    suction(True) / suction(False),  suction_status(),  gripped_objects()
    팔:      move_to(위치) 는 "한 프레임에 한 번 yield" 하는 제너레이터 -> for _ in cell.move_to(p): world.step()
    """

    def __init__(self, world, ros=True):
        self.world = world
        self.stage = omni.usd.get_context().get_stage()

        # 팔
        self.robot = SingleArticulation(prim_path=cfg.ROBOT_PRIM, name="m0609")
        self.robot.initialize()
        self.arm_idx = np.array([self.robot.get_dof_index(n) for n in cfg.ARM_JOINTS])
        self.ik = LulaKinematicsSolver(
            robot_description_path=str(cfg.ROBOT_DESCRIPTION), urdf_path=str(cfg.ROBOT_URDF)
        )
        base_pos, base_quat = self.robot.get_world_pose()
        self.ik.set_robot_base_pose(base_pos, base_quat)          # IK 는 월드 좌표로 목표를 받는다
        self.q_cmd = np.radians(cfg.HOME_DEG)                     # 마지막으로 보낸 관절 명령 (rad)
        self.tcp_cmd, home_rot = self.ik.compute_forward_kinematics("suction_tcp", self.q_cmd)
        self.tool_down = rot_matrices_to_quats(home_rot)          # 컵이 아래를 보는 방향 = 대기 자세의 방향 (w, x, y, z)
        self.tool_yaw = 0.0                                       # 컵을 수직축(월드 z)으로 더 돌린 각도 (deg). 0 = 대기 자세의 방향

        # 흡착 그리퍼, 트레이, AMR
        self.gripper = GripperView(paths=cfg.SURFACE_GRIPPER_PRIM)
        self.tcp = SingleXFormPrim(cfg.SUCTION_TCP_PRIM)
        self.trays = {}                           # 트레이 prim 경로 -> 강체 (정상 / 부품 누락 / 조립 불량 / 부품 파손)
        self._lock_attrs = []
        for kind, (tray_prim, _, lock_prim, _) in cfg.TRAYS.items():
            self.trays[tray_prim] = SingleRigidPrim(tray_prim, name=f"tray_{kind}")
            self.trays[tray_prim].initialize()
            self._lock_attrs.append(self.stage.GetPrimAtPath(lock_prim).GetAttribute("physics:jointEnabled"))
        self.tray = self.trays[cfg.TRAY_PRIM]     # 정상 트레이
        self.amr = SingleArticulation(prim_path=cfg.AMR_PRIM, name="iw_hub")
        self.amr.initialize()
        self._lock_attr = self.stage.GetPrimAtPath(cfg.TRAY_LOCK_PRIM).GetAttribute("physics:jointEnabled")

        # 벨트 구간 (라인 1): 구간 -> [(표면 속도 속성, 방향 부호)]. MAIN 은 앞쪽(투입 + 검사)과 분기 조각 벨트로 나눠 둔다
        #   현장 정지(검사 촬영 / 경로 대기)는 앞쪽만 세운다 -> 분기 조각 위의 보드는 마저 빠져나간다
        self.line = cfg.line_prims(0)
        self.line_y = cfg.LINE_Y[0]
        self._zone_attrs = {}                     # 부분 -> [(표면 속도 속성, 흐름 방향 (dx, dy), 배율)]
        for zone, belts in self.line["zone_belts"].items():
            for belt_path, part, direction, div in belts:
                attr = self.stage.GetPrimAtPath(belt_path).GetAttribute("physxSurfaceVelocity:surfaceVelocity")
                self._zone_attrs.setdefault(part, []).append((attr, direction, div))
        self.zone_command = {zone: cfg.BELT_SPEED for zone in cfg.ZONES}   # 명령 (시스템 모니터 ④ 또는 데모)
        self.holds = {}                           # 현장 정지: 이유 -> 세운 구간 이름 ("main_upstream", "divert_main", "pick")
        self._applied = {}                        # 마지막으로 넣은 속도 (같은 값이면 다시 안 쓴다)

        # 분기 문 + 경로
        self.gate = SingleRigidPrim(cfg.DIVERTER_PRIM, name="diverter")
        self.gate.initialize()
        self.gate_usd = SingleXFormPrim(cfg.DIVERTER_PRIM)   # 같은 문을 USD 로 쓰는 손잡이 (화면에 보이는 쪽. _apply_gate_pose 참고)
        self.gate_yaw = cfg.DIVERTER_CLOSED_YAW   # 지금 각도 (deg)
        self.gate_target = cfg.DIVERTER_CLOSED_YAW
        self._gate_pos = np.array([*cfg.LINES[0]["diverter_pivot"], cfg.BELT_TOP_Z])
        self._apply_gate_pose()                   # 물리와 화면을 닫힘 자세로 맞춘다 (Stop -> Play 뒤에도)
        self.routes = {}                          # 보드 경로 -> "branch" (폐기) / "pick" (정상 / 수리 가능). set_route() 로 넣는다
        self.route_policy = None                  # 경로를 모를 때 부르는 함수 (보드 경로 -> "branch" / "pick" / None)
        self.default_route = "pick"               # policy 도 없을 때 (예전처럼 모두 팔 앞으로. 팀 패치 호환 모드)
        self.admitted = set()                     # 분기 구간에 들여보낸 보드들 (모두 같은 경로. 분기를 다 지나가면 빠진다)
        self.gate_owner = None                    # admitted 중 맨 앞 보드 (참고용)
        self.waiting_route = None                 # 경로를 기다리며 분기 앞에 서 있는 보드
        self.board_at_pick = None                 # 로봇팔 앞 정지점에 서 있는 보드
        self.auto_release_pick = True             # 정지점 보드가 들려 나가면 PICK 현장 정지를 저절로 푼다
        self.scrap_count = 0                      # 폐기 상자에 떨어진 보드 수
        self.arrived = set()                      # (보드, 장소) 를 이미 알린 것
        self._pick_watch = {}                     # 스토퍼에 닿는 중인 보드 -> [x, y, yaw, 멈춰 있던 시간, 구역에 들어온 뒤 시간]
        self.on_arrived = None                    # 보드가 장소에 왔을 때 부를 함수 (보드 경로, "DIVERTER" / "PICK" / "TRAY")

        # 검사 박스: 카메라 + 자동 검사 (물리 한 걸음마다 _inspection_step 이 불린다)
        self.inspect_camera = None                # --no-inspect-camera: 카메라 없이 (AMR 주행 시험용. 보드를 흘리면 검사가 끝나지 않는다)
        if not getattr(args, "no_inspect_camera", False):
            self.inspect_camera = Camera(prim_path=cfg.INSPECT_CAMERA_PRIM, resolution=cfg.INSPECT_CAMERA_RESOLUTION)
            self.inspect_camera.initialize()
        # 탑뷰 카메라의 깊이도 찍는다 (기본. --no-depth 로 끈다)
        self.depth_enabled = bool(getattr(args, "depth", False)) and self.inspect_camera is not None
        if self.depth_enabled:
            self.inspect_camera.add_distance_to_image_plane_to_frame()
        self.last_inspection_depth = None         # 마지막 검사 때의 깊이 (세로 x 가로, float32, m). TeamLink 가 보낸다
        self.detect = detect_board                # 검출 함수: 사진(H x W x 3, uint8) -> dict. 팀의 모델로 바꿔 끼운다
        self.auto_inspect = True
        self.inspection_results = {}              # 보드 경로 -> detect() 가 돌려준 dict (+ "board_xy": 찍을 때 보드의 실제 위치)
        self.last_inspection_image = None
        self.board_labels = {}                    # 보드 경로 -> 이름표 (예: "PicoW_Break1"). 결과와 사진 파일 이름에 쓴다
        self.save_dir = None                      # 폴더를 넣으면 검사 사진을 거기에 png 로 저장한다
        self.on_inspected = None                  # 사진을 찍고 나서 부를 함수 (보드 경로, 결과 dict, 사진). TeamLink 가 쓴다
        self.belt_command = None                  # /conveyor/run 으로 받은 벨트 속도. None 이면 검사 뒤 찍기 전 속도로 돌아간다
        self.sort_stage = "wait"                  # 팔이 지금 하는 일 (pick_and_place 가 바꾼다. SortPcb feedback)
        self._inspecting, self._inspect_timer = None, 0.0
        if world.physics_callback_exists("picow_inspection"):
            world.remove_physics_callback("picow_inspection")
        world.add_physics_callback("picow_inspection", self._line_step)
        self._apply_zones()
        #   (찍은 사진 1 장은 on_inspected -> TeamLink 가 /inspection/snapshot 으로 보낸다)

    # ---------- 벨트 구간 ----------
    def command_zone(self, zone, speed):
        """구간 명령 (m/s, 0 = 정지). zone: "main" / "pick" / "branch" / "all" (팀 규약 ④ zone 1 / 2 / 3 / 0)"""
        for z in (cfg.ZONES if zone == "all" else [zone]):
            self.zone_command[z] = float(speed)
        self._apply_zones()

    def hold(self, reason, part, on=True):
        """현장 정지 켜기 / 끄기 (reason 마다 하나). part: main_upstream / divert_main / pick / branch"""
        if on:
            self.holds[reason] = part
        else:
            self.holds.pop(reason, None)
        self._apply_zones()

    def part_speed(self, part):
        """벨트 부분(main_upstream / divert_main / pick / branch) 의 실제 속도 = 명령, 현장 정지가 있으면 0"""
        zone = "main" if part in ("main_upstream", "divert_main") else part
        if part in self.holds.values():
            return 0.0
        return self.zone_command[zone]

    def _apply_zones(self):
        for part, attrs in self._zone_attrs.items():
            speed = self.part_speed(part)
            if self._applied.get(part) == speed:
                continue
            self._applied[part] = speed
            for attr, (dx, dy), div in attrs:
                attr.Set(Gf.Vec3f(dx * speed / div, dy * speed / div, 0.0))       # 줄인 배율만큼 보정 (이음판은 1)

    def zone_running(self):
        """[MAIN, PICK, BRANCH] 가 지금 실제로 도는가 (팀 규약 ⑪ zone_running)"""
        return [self.part_speed("main_upstream") > 0, self.part_speed("pick") > 0, self.part_speed("branch") > 0]

    # 예전 이름 (팀 패치 / 셀 점검이 쓴다): 벨트 전체
    def set_belt_speed(self, speed):
        """모든 구간 명령을 이 속도로 (m/s). 0 이면 정지"""
        self.command_zone("all", speed)

    def belt_speed(self):
        """MAIN 앞쪽(투입 + 검사) 의 실제 속도 (m/s). 보드 공급(--feed)이 이 값을 본다"""
        return self.part_speed("main_upstream")

    def command_belt(self, speed):
        """벨트 명령 (예전 /conveyor/run Bool). 모든 구간. 검사 촬영 중이면 찍고 나서 이 속도로 간다"""
        self.belt_command = float(speed)
        self.command_zone("all", speed)

    # ---------- 분기 ----------
    def set_route(self, board, route):
        """보드의 경로를 정한다: "branch" (폐기 -> 폐기 상자) / "pick" (정상 / 수리 가능 -> 로봇팔 앞). 팀 규약 ⑮"""
        assert route in ("branch", "pick")
        self.routes[board] = route

    def route_of(self, board):
        route = self.routes.get(board)
        if route is None and self.route_policy is not None:
            route = self.route_policy(board)
            if route:
                self.routes[board] = route
        return route

    def _set_gate(self, route):
        self.gate_target = cfg.DIVERTER_OPEN_YAW if route == "branch" else cfg.DIVERTER_CLOSED_YAW

    def _gate_step(self, dt):
        if self.gate_yaw == self.gate_target:
            return
        step = abs(cfg.DIVERTER_OPEN_YAW - cfg.DIVERTER_CLOSED_YAW) * dt / cfg.DIVERTER_SWING_TIME
        diff = self.gate_target - self.gate_yaw
        self.gate_yaw = self.gate_target if abs(diff) <= step else self.gate_yaw + np.sign(diff) * step
        self._apply_gate_pose()

    def _apply_gate_pose(self):
        """분기 문을 지금 각도(gate_yaw)로 놓는다: 물리와 화면 둘 다

        문은 kinematic 강체다. 실행 중에 SingleRigidPrim.set_world_pose 는 물리 엔진에만 자세를 넣고,
        kinematic 강체는 물리가 그 자세를 USD 로 되돌려 쓰지 않는다 -> 물리 속의 문만 돌고 화면의 문은 그대로였다.
        그래서 USD 에도 같은 자세를 쓴다 (SingleXFormPrim 은 USD 에 쓴다).
        """
        quat = euler_angles_to_quat(np.array([0.0, 0.0, self.gate_yaw]), degrees=True)
        self.gate.set_world_pose(position=self._gate_pos, orientation=quat)       # 물리: 보드를 미는 쪽
        self.gate_usd.set_world_pose(position=self._gate_pos, orientation=quat)   # 화면: 보이는 쪽

    def gate_yaw_on_screen(self):
        """화면(USD)에 그려지는 분기 문의 각도 (deg). gate_yaw 와 같아야 한다"""
        m = omni.usd.get_world_transform_matrix(self.stage.GetPrimAtPath(cfg.DIVERTER_PRIM))
        x_axis = m.TransformDir(Gf.Vec3d(1, 0, 0))
        return float(np.degrees(np.arctan2(x_axis[1], x_axis[0])))

    # ---------- 보드 위치 ----------
    def boards(self):
        """(보드 경로, 위치) 목록 (라인 1 의 PARTS_PRIM 아래 모든 보드)"""
        parts = self.stage.GetPrimAtPath(cfg.PARTS_PRIM)
        out = []
        for prim in parts.GetChildren() if parts else []:
            if prim.IsActive():
                out.append((str(prim.GetPath()), omni.usd.get_world_transform_matrix(prim).ExtractTranslation()))
        return out

    def _on_main(self, pos):
        return abs(pos[2] - cfg.BELT_TOP_Z) < 0.02 and abs(pos[1] - self.line_y) < cfg.BELT_HALF_WIDTH

    def _notify(self, board, place):
        if (board, place) in self.arrived:
            return
        self.arrived.add((board, place))
        log(f"도착 {place}: {board.split('/')[-1]}")
        if self.on_arrived:
            self.on_arrived(board, place)

    def _line_step(self, dt):
        """물리 한 걸음마다: 검사 촬영 -> 분기 문 -> 정지점 -> 폐기 상자 (실물의 구간 센서 + PLC 역할)"""
        self._inspection_step(dt)
        boards = self.boards()

        # 분기: 분기 구간(DECIDE_X ~ CLEAR_X)에 들여보낸 보드들(admitted)은 모두 같은 경로다. 문은 그 경로대로.
        #   새 보드는 경로를 알고, 구간 안 보드들과 경로가 같을 때만 들여보낸다. 아니면 MAIN 앞쪽을 세우고 기다린다
        pos_of = dict(boards)
        self.admitted = {b for b in self.admitted
                         if b in pos_of and self._on_main(pos_of[b]) and pos_of[b][0] <= cfg.DIVERTER_CLEAR_X}
        waiting = None
        for board, pos in sorted(boards, key=lambda bp: -bp[1][0]):   # 분기 문에 가까운 보드부터
            if board in self.admitted or not self._on_main(pos) or pos[0] > cfg.DIVERTER_CLEAR_X:
                continue
            if pos[0] < cfg.DIVERTER_DECIDE_X:
                break                                             # 아직 분기 앞에 안 왔다 (이 뒤 보드들도)
            route = self.route_of(board) or (self.default_route if self.route_policy is None else None)
            if route is None or any(self.routes.get(b) != route for b in self.admitted):
                waiting = board                                   # 경로 모름 (⑧ DIVERTER) 또는 앞 보드가 다른 경로로 지나가는 중
                break
            self.routes[board] = route
            self.admitted.add(board)
        if self.admitted:
            self._set_gate(self.routes[next(iter(self.admitted))])
        self.gate_owner = max(self.admitted, key=lambda b: pos_of[b][0]) if self.admitted else None
        # 들여보낸 보드가 아직 MAIN 앞쪽(검사 조각) 위에 있으면 앞쪽을 세우지 않는다 (세우면 그 보드도 못 빠져나가 서로 기다린다)
        if waiting is not None and any(pos_of[b][0] < cfg.line_x(3.0) + 0.04 for b in self.admitted):
            waiting = None
        if waiting != self.waiting_route:
            self.waiting_route = waiting
            self.hold("route_wait", "main_upstream", waiting is not None)
            if waiting is not None and self.route_of(waiting) is None:
                self._notify(waiting, "DIVERTER")
        self._gate_step(dt)

        # 정지점: PICK 벨트의 보드가 정지점에 오면 PICK 을 곧바로 세운다. 그 보드가 들려 나가면 (auto_release_pick) 푼다
        if self.board_at_pick is not None:
            pos = dict(boards).get(self.board_at_pick)
            if pos is None or pos[2] > cfg.BELT_TOP_Z + 0.02:
                self.board_at_pick = None
                if self.auto_release_pick:
                    self.hold("at_pick", "pick", False)
        if self.board_at_pick is None:
            for board, pos in boards:
                if not self._on_main(pos):
                    continue
                if cfg.PICK_STOPPER:
                    # 스토퍼 방식: 보드가 스토퍼에 닿아 반듯해질 때까지 벨트가 계속 밀어 준다.
                    #   보드가 PICK_SETTLE_TIME 동안 거의 안 움직이면 (또는 PICK_SETTLE_TIMEOUT 이 지나면) PICK 을 세운다
                    if pos[0] < cfg.PICK_X - cfg.PICK_SETTLE_ZONE:
                        continue
                    yaw = prim_yaw(self.stage, board)
                    last = self._pick_watch.get(board)
                    if last is None:
                        self._pick_watch[board] = [pos[0], pos[1], yaw, 0.0, 0.0]
                        continue
                    still = abs(pos[0] - last[0]) < 0.0001 and abs(pos[1] - last[1]) < 0.0001 and abs(yaw - last[2]) < 0.1
                    last[:3] = [pos[0], pos[1], yaw]
                    last[3] = last[3] + dt if still else 0.0
                    last[4] += dt
                    arrived = last[3] >= cfg.PICK_SETTLE_TIME or last[4] >= cfg.PICK_SETTLE_TIMEOUT
                else:
                    arrived = pos[0] >= cfg.PICK_X - cfg.PICK_STOP_LEAD   # 스토퍼 없이: 정지점에 오면 곧바로 세운다
                if arrived:
                    self._pick_watch.pop(board, None)
                    self.board_at_pick = board
                    self.hold("at_pick", "pick", True)
                    self._notify(board, "PICK")
                    break
        # 정지점에 보드가 서 있는데 다음 PICK 보드가 분기 조각 끝까지 오면, 분기 조각 벨트를 세워 부딪히지 않게 한다
        queue = self.board_at_pick is not None and any(
            self._on_main(p) and b != self.board_at_pick and p[0] > cfg.line_x(4.75) and self.routes.get(b) == "pick"
            for b, p in boards)
        self.hold("pick_queue", "divert_main", queue)

        # 폐기 상자 도착 (팀 규약 ⑧ 의 장소 이름은 그대로 TRAY 다)
        bx, by = cfg.LINES[0]["scrap_bin"]
        for board, pos in boards:
            if pos[2] < 0.15 and np.hypot(pos[0] - bx, pos[1] - by) < 0.32 and (board, "TRAY") not in self.arrived:
                self.scrap_count += 1
                self._notify(board, "TRAY")

    def release_pick(self):
        """PICK 현장 정지를 푼다 (auto_release_pick 을 끈 경우 시스템 모니터 명령으로)"""
        self.hold("at_pick", "pick", False)

    # ---------- 트레이 ----------
    def lock_tray(self, locked):
        """True: 트레이(4 개 모두)를 AMR 거치대에 고정 (주행용) / False: 분리 (들어 올릴 수 있다)

        주의: 트레이가 거치대 자리에 있을 때만 True 로. (다른 곳에 있으면 자리로 끌려간다)
        """
        for attr in self._lock_attrs:
            attr.Set(bool(locked))

    def tray_locked(self):
        return bool(self._lock_attr.Get())

    def tray_pose(self, tray_prim=cfg.TRAY_PRIM):
        """트레이 위치와 방향 wxyz. tray_prim = cfg.TRAYS 의 트레이 경로 (기본: 정상 트레이)"""
        return self.trays[tray_prim].get_world_pose()

    def pocket_position(self, name, tray_prim=cfg.TRAY_PRIM):
        """트레이 포켓 바닥면 가운데의 월드 좌표 (트레이가 지금 있는 자리 기준)"""
        prim = self.stage.GetPrimAtPath(f"{tray_prim}/pockets/{name}")
        local = UsdGeom.Xformable(prim).GetLocalTransformation().ExtractTranslation()
        pos, quat = self.tray_pose(tray_prim)
        rot = Gf.Rotation(Gf.Quatd(float(quat[0]), Gf.Vec3d(*[float(v) for v in quat[1:]])))
        return np.array(pos) + np.array(rot.TransformDir(Gf.Vec3d(local)))

    # ---------- 검사 박스 ----------
    def board_in_box(self):
        """검사 박스 가운데(촬영 위치)에 온 보드의 prim 경로. 없으면 None  (실물의 포토 센서 역할)"""
        parts = self.stage.GetPrimAtPath(cfg.PARTS_PRIM)
        for prim in parts.GetChildren() if parts else []:
            pos = omni.usd.get_world_transform_matrix(prim).ExtractTranslation()
            if (-0.002 < pos[0] - cfg.INSPECT_POINT[0] < 0.02 and abs(pos[2] - cfg.INSPECT_POINT[2]) < 0.01
                    and abs(pos[1] - cfg.INSPECT_POINT[1]) < cfg.BELT_HALF_WIDTH):
                return str(prim.GetPath())
        return None

    def inspection_image(self):
        """검사 박스 카메라가 지금 보는 사진 (세로 x 가로 x 3, uint8, RGB). 아직 준비 전이면 None"""
        if self.inspect_camera is None:
            return None
        rgba = self.inspect_camera.get_rgba()
        if rgba is None or not len(rgba):
            return None
        return np.asarray(rgba)[:, :, :3].astype(np.uint8)

    def inspection_depth(self):
        """검사 박스 카메라의 깊이 (세로 x 가로, float32, m): 픽셀마다 카메라 면에서 물체까지의 수직 거리

        --no-depth 로 껐으면 None. 벨트 윗면이 약 0.2602, 그보다 가까우면 그만큼 높은 것이다 (height_from_depth).
        잡힌 것이 없는 픽셀은 0
        """
        if not self.depth_enabled:
            return None
        depth = self.inspect_camera.get_depth()
        if depth is None or not len(depth):
            return None
        return np.nan_to_num(np.asarray(depth, dtype=np.float32), nan=0.0, posinf=0.0, neginf=0.0)

    @staticmethod
    def height_from_depth(depth):
        """깊이 (m) -> 벨트 윗면에서의 높이 (mm). 기판 윗면 약 1 mm, 부품은 그 위

        벨트까지의 거리는 사진에서 잰다 (가운데 값. 사진의 80 % 가 벨트다). 설정값 0.26 m 를 그대로 쓰면 약 0.24 mm 어긋난다
        """
        depth = np.asarray(depth, dtype=np.float32)
        return (float(np.median(depth)) - depth) * 1000.0

    def _inspection_step(self, dt):
        """보드가 촬영 위치에 오면: 벨트 정지 -> 잠깐 기다림 -> 촬영 + 검출 -> 벨트 다시 출발"""
        if not self.auto_inspect:
            return
        if self._inspecting is None:
            board = self.board_in_box()
            if board and board not in self.inspection_results:
                self.hold("inspect", "main_upstream", True)       # MAIN 앞쪽만 잠깐 세운다 (분기 뒤 보드는 계속 간다)
                self._inspecting, self._inspect_timer = board, cfg.INSPECT_SETTLE
            return
        self._inspect_timer -= dt
        if self._inspect_timer > 0:
            return
        board, image = self._inspecting, self.inspection_image()
        depth = self.inspection_depth()                           # 같은 순간의 깊이 (--no-depth 면 None)
        result = dict(self.detect(image)) if image is not None else {"found": False}
        pos = omni.usd.get_world_transform_matrix(self.stage.GetPrimAtPath(board)).ExtractTranslation()
        result["board_xy"] = (round(pos[0], 4), round(pos[1], 4))
        result["label"] = self.board_labels.get(board, board.split("/")[-1])
        result["sim_time"] = round(float(self.world.current_time), 4)          # 찍은 시각 (시뮬레이션 초)
        if self.save_dir and image is not None:                   # 사진 저장: <이름표>_<실행 시각>_<번호>.png
            file = Path(self.save_dir) / f"{result['label']}_{SESSION}_{next(IMAGE_NUMBER):03d}.png"
            PILImage.fromarray(image).save(str(file))
            result["image_file"] = str(file)
            if depth is not None:                                 # 깊이: 같은 이름 + _depth.npy (원본, m) / _depth.png (눈으로 보는 높이 사진)
                depth_file = file.with_name(file.stem + "_depth.npy")
                np.save(str(depth_file), depth)
                gray = np.clip(self.height_from_depth(depth) / cfg.INSPECT_DEPTH_PREVIEW_MM, 0.0, 1.0) * 255.0
                PILImage.fromarray(gray.astype(np.uint8)).save(str(file.with_name(file.stem + "_depth.png")))
                result["depth_file"] = str(depth_file)
        if depth is not None:
            result["height_max_mm"] = round(float(self.height_from_depth(depth).max()), 3)   # 벨트 윗면에서 가장 높은 곳 (mm)
        self.inspection_results[board] = result
        self.last_inspection_image = image
        self.last_inspection_depth = depth
        log(f"검사 {board.split('/')[-1]}: {result}")
        self.hold("inspect", "main_upstream", False)              # 명령 상태로 돌아간다
        self._inspecting = None
        self._notify(board, "INSPECT")
        if self.on_inspected and image is not None:
            self.on_inspected(board, result, image)

    # ---------- 흡착 ----------
    def suction(self, on):
        """True: 흡착 켜기 (컵 끝 2 cm 안의 물체가 붙는다) / False: 놓기"""
        self.gripper.apply_gripper_action([1.0 if on else -1.0])

    def suction_status(self):
        return GripperStatus(self.gripper.get_surface_gripper_status()[0]).name   # "Open" / "Closing" / "Closed"

    def gripped_objects(self):
        return list(self.gripper.get_gripped_objects()[0])

    # ---------- 팔 ----------
    def set_arm_joints(self, q_rad, teleport=False):
        if teleport:
            self.robot.set_joint_positions(np.array(q_rad), joint_indices=self.arm_idx)
        self.robot.apply_action(ArticulationAction(joint_positions=np.array(q_rad), joint_indices=self.arm_idx))
        self.q_cmd = np.array(q_rad)
        self.tcp_cmd, _ = self.ik.compute_forward_kinematics("suction_tcp", self.q_cmd)
        self.tool_yaw = 0.0

    def tool_orientation(self, yaw_deg):
        """컵이 아래를 본 채로 수직축(월드 z)으로 yaw_deg 만큼 돈 방향 (w, x, y, z). 붙잡힌 보드도 같이 돈다"""
        half = np.radians(yaw_deg) / 2.0
        w1, z1 = np.cos(half), np.sin(half)                       # 월드 z 축 회전 (w1, 0, 0, z1) 을 대기 방향 앞에 곱한다
        w2, x2, y2, z2 = [float(v) for v in np.ravel(self.tool_down)]
        return np.array([w1 * w2 - z1 * z2, w1 * x2 - z1 * y2, w1 * y2 + z1 * x2, w1 * z2 + z1 * w2])

    def tcp_position(self):
        """실제(시뮬레이션) 흡착 컵 끝 위치"""
        return np.array(self.tcp.get_world_pose()[0])

    def move_to(self, position, seconds=1.5, yaw=None):
        """흡착 컵 끝을 목표 위치까지 직선으로 (컵은 계속 아래를 본다). 한 프레임에 한 번 yield

        yaw (deg): 컵을 수직축으로 이 각도까지 돌리면서 간다 (붙잡은 보드의 방향을 바꿀 때). None 이면 지금 각도 그대로
        """
        start = np.array(self.tcp_cmd)
        target = np.array(position, dtype=float)
        yaw_start = self.tool_yaw
        yaw_target = yaw_start if yaw is None else float(yaw)
        steps = max(1, int(round(seconds / PHYSICS_DT)))
        for i in range(1, steps + 1):
            s = i / steps
            s = s * s * (3.0 - 2.0 * s)                            # 부드럽게 출발 / 도착
            q, ok = self.ik.compute_inverse_kinematics(
                "suction_tcp", start + (target - start) * s,
                self.tool_orientation(yaw_start + (yaw_target - yaw_start) * s), warm_start=self.q_cmd
            )
            if not ok:
                raise RuntimeError(f"IK 실패: 목표 {np.round(start + (target - start) * s, 3)} (팔이 닿지 않는 위치)")
            self.robot.apply_action(ArticulationAction(joint_positions=q, joint_indices=self.arm_idx))
            self.q_cmd = np.array(q)
            yield
        self.tcp_cmd = target
        self.tool_yaw = yaw_target

    def wait(self, seconds):
        for _ in range(max(1, int(round(seconds / PHYSICS_DT)))):
            yield


# ============================================================
# 5. 검사 박스: 검출 함수 (자리표시용)
# ============================================================
def detect_board(rgb):
    """[자리표시용 검출] 어두운 벨트 위에서 초록색(PCB) 픽셀을 찾아 위치와 크기를 돌려준다

    rgb: 검사 카메라 사진 (세로 x 가로 x 3, uint8).  돌려주는 값은 dict:
        found      보드가 보이는가
        center_px  보드 중심 픽셀 (u 가로, v 세로)
        size_px    보드 크기 픽셀 (가로, 세로)
        offset_mm  촬영 위치(사진 한가운데)에서 벗어난 거리 mm (+x 보드가 가는 쪽, +y 로봇 쪽)
    실제 프로젝트에서는 이 함수를 팀의 검출 모델로 바꾼다:  cell.detect = my_detector
    """
    r, g, b = [rgb[:, :, i].astype(np.int32) for i in range(3)]
    mask = (g > 50) & (g > r + 12) & (g > b + 12)
    if mask.sum() < 300:
        return {"found": False}
    vs, us = np.nonzero(mask)
    u, v = (us.min() + us.max()) / 2.0, (vs.min() + vs.max()) / 2.0
    height, width = mask.shape
    mm = cfg.INSPECT_M_PER_PIXEL * 1000.0
    return {
        "found": True,
        "center_px": (round(float(u), 1), round(float(v), 1)),
        "size_px": (int(us.max() - us.min() + 1), int(vs.max() - vs.min() + 1)),
        "offset_mm": (round(float((u - (width - 1) / 2) * mm), 2), round(float(((height - 1) / 2 - v) * mm), 2)),
    }


# ============================================================
# 6. 팔 데모: 스토퍼 앞 보드를 집어 트레이 포켓에 놓는다
# ============================================================
TRAVEL_Z = cfg.BELT_TOP_Z + 0.12                 # 벨트 쪽 이동 높이 (벨트 옆 난간을 넘어가는 높이)
TRAY_CLEARANCE = 0.08                            # 트레이 쪽 이동 높이: 포켓 바닥에서 이만큼 위
#   트레이는 벨트보다 0.5 m 낮고 0.6 m 떨어져 있다. 벨트 높이(TRAVEL_Z) 그대로 트레이 위까지 가면 팔이 닿지 않는다
VIA_POINT = np.array([cfg.ROBOT_XY[0] + 0.42, cfg.ROBOT_XY[1], TRAVEL_Z])   # 경유점: 로봇 정면(+x)
#   벨트(-y) 에서 트레이(+y) 로 곧장 가면 컵이 로봇 몸통 바로 위를 지나가서(특이점) 팔이 휙 돈다 -> 정면으로 돌아간다
PICK_GAP = 0.002                                 # 흡착할 때 컵 끝과 보드 윗면 사이 틈
PLACE_GAP = 0.002                                # 놓을 때 보드 바닥과 포켓 바닥 사이 틈


def find_board_at_stopper(stage):
    """로봇팔 앞 정지점(PICK_POINT)에 서 있는 보드의 prim 경로. 없으면 None

    보드는 스토퍼(cfg.PICK_STOPPER)에 닿아 반듯해진 뒤 PICK 구간이 선다. 스토퍼를 끄면 정지점에 오자마자 서서 1 cm 안쪽에 멈춘다
    """
    parts = stage.GetPrimAtPath(cfg.PARTS_PRIM)
    if not parts:
        return None
    for prim in parts.GetChildren():
        if not prim.IsActive():
            continue
        pos = prim_position(stage, str(prim.GetPath()))
        if (abs(pos[0] - cfg.PICK_POINT[0]) < 0.012 and abs(pos[1] - cfg.PICK_POINT[1]) < cfg.BELT_HALF_WIDTH - 0.02
                and abs(pos[2] - cfg.PICK_POINT[2]) < 0.004):
            return str(prim.GetPath())
    return None


def wait_board_at_stopper(cell, seconds=30.0):
    """보드가 (검사를 마치고) 정지점에 와서 설 때까지 기다린다 (제너레이터). 돌려주는 값: 보드 경로 또는 None"""
    for _ in range(int(seconds / PHYSICS_DT)):
        board = find_board_at_stopper(cell.stage)
        if board and cell.part_speed("pick") == 0.0:
            return board
        yield
    return None


def prim_position(stage, path):
    """prim 의 월드 위치 (읽기만 한다)

    보드처럼 물리가 움직이는 물체의 위치를 SingleXFormPrim(path).get_world_pose() 로 읽으면 안 된다:
    SingleXFormPrim 은 만들 때 그 prim 의 자세 값을 USD 에 다시 써넣고, 물리 엔진은 그것을 "여기로 옮겨라"로 받아들인다.
    매 프레임 그렇게 하면 벨트 위 보드가 한 프레임 전 자세로 계속 되돌려져서 벨트보다 22 % 느리게 가고 조금씩 돈다
    (팔이 대기하며 정지점을 확인하는 동안의 보드 = 처음 3 장이 그랬다. 2026-11-30 에 찾아 고침)
    """
    return np.array(omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(path)).ExtractTranslation())


def prim_yaw(stage, path):
    """prim 이 월드에서 수직축으로 돌아가 있는 각도 (deg)"""
    x_axis = omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(path)).TransformDir(Gf.Vec3d(1, 0, 0))
    return float(np.degrees(np.arctan2(x_axis[1], x_axis[0])))


def quat_yaw(quat):
    """방향 (w, x, y, z) 의 수직축 각도 (deg)"""
    w, x, y, z = [float(v) for v in quat]
    return float(np.degrees(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))))


def half_turn(deg):
    """각도를 -90 ~ 90 deg 로 줄인다 (보드는 180 deg 돌려도 포켓에 똑같이 들어간다 -> 가까운 쪽으로 돌린다)"""
    return (deg + 90.0) % 180.0 - 90.0


def pick_and_place(cell, pocket_name, tray_prim=cfg.TRAY_PRIM, board=None):
    """보드 하나를 집어 tray_prim 트레이의 pocket_name 포켓에 놓는다 (제너레이터). 결과는 cell.last_result 에

    board 를 주면 그 보드를 집는다 (스토퍼 앞에 있어야 한다). 안 주면 스토퍼에 보드가 올 때까지 최대 30 초 기다린다.
    """
    cell.last_result = "보드 없음"
    if board is None:
        board = yield from wait_board_at_stopper(cell)
    if not board:
        return
    for _ in cell.wait(0.3):                                      # 멈춘 뒤 잠깐 (흔들림 가라앉기)
        yield
    board_pos = prim_position(cell.stage, board)
    pick = np.array([board_pos[0], board_pos[1], cfg.PICK_POINT[2] + PICK_GAP])   # 보드 가운데 바로 위
    above_pick = np.array([pick[0], pick[1], TRAVEL_Z])

    cell.sort_stage = "approach"
    yield from cell.move_to(above_pick, 1.5)
    cell.sort_stage = "pick"
    yield from cell.move_to(pick, 1.0)
    for _ in cell.wait(0.2):
        yield
    miss = np.linalg.norm(cell.tcp_position() - pick)
    if miss > 0.005:                                              # 팔이 무언가에 걸려 못 내려간 경우
        cell.last_result = f"팔이 집는 위치에 못 감 (컵 끝이 목표에서 {miss * 1000:.1f} mm)"
        yield from cell.move_to(above_pick, 1.0)
        return
    cell.suction(True)
    for _ in cell.wait(0.5):
        yield
    if cell.suction_status() != "Closed":
        cell.last_result = f"흡착 실패 (상태 {cell.suction_status()})"
        cell.suction(False)
        yield from cell.move_to(above_pick, 1.0)
        return
    yield from cell.move_to(above_pick, 1.0)

    # 놓을 방향: 보드를 포켓 방향(= 트레이 방향)에 맞춘다
    #   보드가 비스듬한 채로 집혔을 때, 컵 방향을 그대로 두면 돌아간 채로 놓여 포켓 칸막이에 걸친다
    #   -> 돌아간 만큼 손목(컵)을 돌려서 놓는다 (평소에는 스토퍼가 반듯하게 세워 주므로 0 deg 다)
    pocket = cell.pocket_position(pocket_name, tray_prim)
    tray_yaw = quat_yaw(cell.tray_pose(tray_prim)[1])
    picked_yaw = half_turn(prim_yaw(cell.stage, board) - tray_yaw)            # 집었을 때 보드가 포켓 방향에서 벗어난 각도
    above_pocket = np.array([pocket[0], pocket[1], pocket[2] + TRAY_CLEARANCE])

    cell.sort_stage = "transfer"
    yield from cell.move_to(VIA_POINT, 1.5, yaw=-picked_yaw)                  # 옮기면서 돌린다
    yield from cell.move_to(above_pocket, 1.5)
    for _ in cell.wait(0.2):
        yield
    rest = half_turn(prim_yaw(cell.stage, board) - tray_yaw)                  # 돌린 뒤 남은 각도 (흡착 면에서 조금 미끄러질 수 있다)
    if abs(rest) > 0.3:
        yield from cell.move_to(above_pocket, 0.4, yaw=cell.tool_yaw - rest)  # 포켓 위에서 한 번 더 맞춘다
        for _ in cell.wait(0.2):
            yield

    # 놓을 자리: 포켓 가운데. 컵과 보드가 어긋난 만큼(grasp offset) 보정한다. 돌리면 어긋난 방향도 같이 돌므로 돌린 뒤에 잰다
    held = prim_position(cell.stage, board)
    offset = held[:2] - cell.tcp_position()[:2]
    place = np.array([pocket[0] - offset[0], pocket[1] - offset[1], pocket[2] + cfg.BOARD_SIZE[2] + PLACE_GAP])
    above_place = np.array([place[0], place[1], pocket[2] + TRAY_CLEARANCE])
    yield from cell.move_to(above_place, 0.4)
    cell.sort_stage = "place"
    yield from cell.move_to(place, 1.5)
    for _ in cell.wait(0.3):
        yield
    cell.suction(False)
    for _ in cell.wait(0.4):
        yield
    cell.sort_stage = "retreat"
    yield from cell.move_to(above_place, 1.0)
    yield from cell.move_to(VIA_POINT, 1.5, yaw=0.0)                          # 돌아가면서 손목을 원래 방향으로

    final = prim_position(cell.stage, board)
    err = final - cell.pocket_position(pocket_name, tray_prim)
    yaw_err = half_turn(prim_yaw(cell.stage, board) - quat_yaw(cell.tray_pose(tray_prim)[1]))
    in_pocket = (abs(err[0]) < 0.0016 and abs(err[1]) < 0.0016 and abs(err[2] - cfg.BOARD_SIZE[2] / 2) < 0.0008
                 and abs(yaw_err) < 2.0)
    cell.last_result = (
        f"{'성공' if in_pocket else '실패'}: {board.split('/')[-1]} -> {tray_prim.split('/')[-1]}/{pocket_name}, "
        f"포켓 중심과의 차이 x {err[0] * 1000:+.2f} mm, y {err[1] * 1000:+.2f} mm, 바닥에서 {err[2] * 1000:.2f} mm, "
        f"방향 {yaw_err:+.1f} deg (집었을 때 {picked_yaw:+.1f} deg)"
    )
    cell.last_ok = in_pocket


def board_kind(cell, board):
    """보드의 종류 (normal / break / missing / assemble_error). 이름표가 없는 기본 Pico W 는 정상"""
    return cfg.kind_of_label(cell.board_labels.get(board)) or "normal"


def demo_route(cell):
    """데모 경로 정하기: 폐기 -> branch, 정상 / 수리 가능 -> pick (cell_config.ROUTE_OF_LABEL. 실제로는 비전 판정 -> 시스템 모니터 ⑮)"""
    return lambda board: cfg.route_of_kind(board_kind(cell, board))


def demo(cell, feeder=None):
    """벨트 위 보드를 종류대로 보낸다: 폐기는 분기 -> 폐기 상자 (팔 안 씀), 정상 / 수리 가능은 팔이 그 종류 트레이 포켓에 담는다

    feeder(--feed) 가 있으면 끝없이. 트레이 포켓 10 개가 다 차면 그 트레이를 비우고 첫 포켓부터 다시 담는다.
    없으면 처음 보드(PART_COUNT 개)가 모두 끝나면 (폐기 상자 도착 + 팔 분류) 대기 자세로 돌아가고 끝난다.
    """
    fill = {kind: 0 for kind in cfg.TRAYS}
    sorted_count = 0
    total = len([p for p, _ in cell.boards()])
    while True:
        if feeder is None and cell.scrap_count + sorted_count >= total:
            break
        board = find_board_at_stopper(cell.stage)
        if not board or cell.part_speed("pick") != 0.0:
            yield
            continue
        kind = board_kind(cell, board)
        tray_prim = cfg.TRAYS[kind][0]
        if fill[kind] == len(cfg.TRAY_POCKET_NAMES):
            if feeder is None:
                log(f"{cfg.TRAY_NAMES_KO[kind]} 트레이가 가득 찼습니다")
                break
            feeder.empty_tray(cell.tray_pose(tray_prim)[0][:2], f"{cfg.TRAY_NAMES_KO[kind]} 트레이")
            fill[kind] = 0
        yield from pick_and_place(cell, cfg.TRAY_POCKET_NAMES[fill[kind]], tray_prim, board=board)
        if cell.last_result.startswith(("성공", "실패")):    # 놓았다 (실패 = 놓았지만 자리가 어긋남)
            fill[kind] += 1
        sorted_count += 1
        log(f"데모 분류 {sorted_count}: {cfg.TRAY_NAMES_KO[kind]} 트레이 <- {cell.last_result}  "
            f"(폐기 상자 {cell.scrap_count} 개)")
    for _ in cell.wait(1.0):
        yield
    yield from cell.move_to(cell.ik.compute_forward_kinematics("suction_tcp", np.radians(cfg.HOME_DEG))[0], 1.5)
    log(f"데모 끝: 폐기 상자 {cell.scrap_count} 개, 팔 분류 {sorted_count} 개")


# ============================================================
# 6-1. 보드 계속 공급 (--feed)
# ============================================================
class BoardFeeder:
    """벨트 시작 쪽에 새 보드를 하나씩 놓는다. 메인 루프에서 한 프레임에 한 번 step() 을 부른다

    벨트가 돌고 있고, 벨트 위 보드가 cfg.FEED_MAX_ON_BELT 개보다 적고, 놓을 자리가 비어 있을 때만 놓는다.
    새 보드: /World/Parts/feed_0001, feed_0002 ... (씬 파일에는 저장되지 않는다)
    """

    def __init__(self, stage, next_board, labels):
        self.stage = stage
        self.next_board = next_board              # () -> (이름표 또는 None, USD 파일)
        self.labels = labels                      # 보드 경로 -> 이름표 (PicowCell.board_labels 와 같은 dict)
        self.count = 0
        self.spawned = []                         # 새로 놓은 보드 경로
        self.hidden = []                          # 트레이를 비울 때 끈 처음 보드 (Stop -> Play 때 되살린다)
        self.belt_start = cfg.CONVEYOR_ORIGIN[0] - cfg.BELT_LENGTH

    def _board_position(self, prim):
        return omni.usd.get_world_transform_matrix(prim).ExtractTranslation()

    def boards_on_belt(self):
        """벨트 위에 있는 보드들의 x 좌표"""
        xs = []
        parts = self.stage.GetPrimAtPath(cfg.PARTS_PRIM)
        for prim in parts.GetChildren() if parts else []:
            pos = self._board_position(prim)
            if (abs(pos[2] - cfg.BELT_TOP_Z) < 0.02 and abs(pos[1] - cfg.CONVEYOR_ORIGIN[1]) < cfg.BELT_HALF_WIDTH
                    and self.belt_start - 0.02 < pos[0] < cfg.CONVEYOR_ORIGIN[0]):
                xs.append(pos[0])
        return xs

    def step(self, belt_speed):
        if belt_speed <= 0:                       # 검사 중(벨트 정지)에는 놓지 않는다
            return
        xs = self.boards_on_belt()
        if len(xs) >= cfg.FEED_MAX_ON_BELT or any(x < cfg.FEED_SPAWN_X + cfg.PART_SPACING for x in xs):
            return
        self.spawn()

    def spawn(self, board=None, name=None, x=None):
        """보드 하나를 벨트 위 x (기본: 벨트 시작 쪽 FEED_SPAWN_X) 에 놓는다. 경로를 돌려준다

        board = (이름표, USD 파일) (없으면 next_board()), name = prim 이름
        """
        self.count += 1
        path = f"{cfg.PARTS_PRIM}/{name or f'feed_{self.count:04d}'}"
        label, usd_file = board or self.next_board()
        prim = self.stage.DefinePrim(path, "Xform")
        prim.GetReferences().AddReference(str(usd_file))
        # 벨트가 서 있는 동안 잠들면 다시 안 따라가므로 잠들지 않게 (build_scene.py 의 처음 보드와 같은 설정)
        PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateSleepThresholdAttr(0.0)
        SingleXFormPrim(path).set_world_pose(
            position=np.array([cfg.FEED_SPAWN_X if x is None else x, cfg.CONVEYOR_ORIGIN[1],
                               cfg.BELT_TOP_Z + cfg.BOARD_SIZE[2] / 2 + 0.001]),
            orientation=np.array([1.0, 0.0, 0.0, 0.0]),
        )
        if label:
            self.labels[path] = label
        self.spawned.append(path)
        log(f"새 보드 {path.split('/')[-1]}: {label or Path(usd_file).stem}")
        return path

    def empty_tray(self, tray_xy=None, name="트레이"):
        """벨트보다 낮은 곳(트레이 위, 바닥에 떨어진 것)의 보드를 치운다

        tray_xy 를 주면 그 트레이 위(가운데에서 수평 0.1 m 안)의 보드만 치운다 (트레이가 2 개일 때)
        """
        parts = self.stage.GetPrimAtPath(cfg.PARTS_PRIM)
        removed = 0
        for prim in list(parts.GetChildren()) if parts else []:
            pos = self._board_position(prim)
            if pos[2] > cfg.BELT_TOP_Z - 0.2:
                continue
            if tray_xy is not None and np.hypot(pos[0] - tray_xy[0], pos[1] - tray_xy[1]) > 0.1:
                continue
            path = str(prim.GetPath())
            if path in self.spawned:
                self.stage.RemovePrim(path)
                self.spawned.remove(path)
            else:                                 # 씬 파일에 있던 처음 보드는 지우지 않고 끈다
                prim.SetActive(False)
                self.hidden.append(path)
            removed += 1
        log(f"{name} 비움: 보드 {removed} 개")

    def reset(self):
        """Stop -> Play 때: 새로 놓은 보드는 지우고, 끈 처음 보드는 되살린다"""
        for path in self.spawned:
            self.stage.RemovePrim(path)
        for path in self.hidden:
            self.stage.GetPrimAtPath(path).SetActive(True)
        self.spawned, self.hidden = [], []


# ============================================================
# 6-2. 팀 규약 통신 (pcb_interfaces, ~/pcb_ws/src/pcb_interfaces): Isaac 이 맡는 ③④⑤⑥⑧⑨⑭
# ============================================================
def publish_camera_stream(camera, topic=None, graph_name="ROS_inspection_camera_stream"):
    """검사 카메라 영상을 ROS 로 내보낸다 (OmniGraph ROS2CameraHelper, 약 10 Hz). 기본: ⑤"""
    import omni.graph.core as og

    topic = topic or cfg.TOPIC_CAMERA_STREAM
    graph_path = f"{cfg.CELL_PRIM}/{graph_name}"
    stage = omni.usd.get_context().get_stage()
    if stage.GetPrimAtPath(graph_path):                # 이미 있으면 (Stop -> Play) 새 카메라만 이어 준다
        og.Controller.attribute(f"{graph_path}/image.inputs:renderProductPath").set(camera.get_render_product_path())
        return
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": graph_path, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [("tick", "omni.graph.action.OnPlaybackTick"),
                                ("image", "isaacsim.ros2.bridge.ROS2CameraHelper")],
            keys.CONNECT: [("tick.outputs:tick", "image.inputs:execIn")],
            keys.SET_VALUES: [
                ("image.inputs:renderProductPath", camera.get_render_product_path()),
                ("image.inputs:type", "rgb"),
                ("image.inputs:topicName", topic.lstrip("/")),
                ("image.inputs:frameId", cfg.IMAGE_FRAME_ID),
                ("image.inputs:frameSkipCount", cfg.CAMERA_STREAM_SKIP),
            ],
        },
    )


class TeamLink:
    """팀 규약 중 Isaac 쪽 (cell_manager 가 부르는 서비스 / 액션, 셀이 내보내는 토픽)

    ③ /sim/spawn_one   (srv SpawnPcb)    벨트 시작 쪽에 PCB 한 장. 벨트에 보드가 있으면 거절 (한 장씩)
                                         요청 line_id(0 = 1), board_type("" = picow), label(-1 = 무작위)
    ④ /conveyor/run    (ConveyorRun)     구간 켜기 / 끄기 (zone 0 전체, 1 MAIN, 2 PICK, 3 BRANCH). 마지막 명령을 기억한다.
                                         현장 정지(검사 촬영 / 경로 대기 / 정지점)는 Isaac 이 걸고, PICK 재가동은 이 명령(PICK, run)으로만
    ⑤ /inspection/camera/image_raw       검사 카메라 영상 (publish_camera_stream)
    ⑥ /inspection/snapshot (PcbImage)    보드가 검사 박스 가운데에서 찍힐 때 한 장 (line_id, board_type 포함)
    ⑧ /conveyor/arrived (PcbArrived)     INSPECT (사진), DIVERTER (분기 앞에서 경로 대기), PICK (정지점에서 PICK 정지), TRAY (폐기 상자에 떨어짐)
    ⑨ /robot/sort      (action SortPcb)  그 pcb_id 보드를 집어 tray_id(0 ~ 3 이 아니면 label) 트레이에 담는다 (한 번에 하나).
                                         피드백 picked: 보드가 벨트에서 들린 순간부터 true
    ⑭ /sim/ground_truth (PcbResult)      소환한 PCB 의 정답 라벨
    ⑮ /conveyor/route  (PcbRoute)        분기 방향 (0 BRANCH = 폐기 상자 쪽 / 1 PICK = 로봇팔 앞). 분기 결정선 전에 오면 멈추지 않고 지나간다
    ⑰ /cell/estop_state (Bool)           긴급 정지. RELIABLE + TRANSIENT_LOCAL (늦게 켜도 지금 상태를 받는다).
                                         true: 모든 구간 즉시 정지 + 팔 그 자리 정지 + 소환 / 분류 거절. false: 마지막 명령 상태로
    ⑦ /vision/result   (PcbResult)       --vision 모드(cell_manager 없이 비전과 바로 시험)에서만 받아 이 판정대로 담는다
    pcb_id 는 Isaac 이 소환할 때 1 부터 붙인다 (0 = 없음).

    ROS 콜백은 따로 도는 스레드(MultiThreadedExecutor)에서 받고, 씬을 바꾸는 일(보드 놓기, 벨트, 팔)은
    메인 루프가 한 프레임에 한 번 부르는 step() 에서 한다 (USD / 물리는 메인 스레드에서만 만진다).

    벨트를 늘리면: 벨트마다 LINE_ID 가 다른 TeamLink(또는 벨트 목록)를 두고, 그 벨트의 메시지만 받는다.
    보드 종류를 늘리면: BOARD_TYPES 에 이름을 더하고 main 의 boards_by_type 에 그 보드의 {label: [(이름, usd)]} 를 넣는다.
    """

    LINE_ID = 1                     # 이 씬의 벨트 번호 (팀 규약 line_id)
    DEFAULT_BOARD_TYPE = "picow"    # SpawnPcb.board_type 이 "" 일 때
    TOPIC_ARRIVED = "/conveyor/arrived"     # ⑧ (예전 cfg.TOPIC_AT_WORK "/conveyor/at_work" 대신. 나중에 cell_config 로 옮긴다)
    TOPIC_ROUTE = "/conveyor/route"         # ⑮
    TOPIC_ESTOP = "/cell/estop_state"       # ⑰

    def __init__(self, stage, boards_by_type, rng, labels, vision=False):
        import threading

        if str(cfg.PCB_INTERFACES_PY) not in sys.path:
            sys.path.insert(0, str(cfg.PCB_INTERFACES_PY))
        import rclpy
        from rclpy.action import ActionServer, CancelResponse, GoalResponse
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import Bool
        from pcb_interfaces.action import SortPcb
        from pcb_interfaces.msg import ConveyorRun, PcbArrived, PcbImage, PcbResult, PcbRoute
        from pcb_interfaces.srv import SpawnPcb

        self._threading, self._rclpy = threading, rclpy
        self._PcbArrived, self._PcbImage, self._PcbResult, self._SortPcb = PcbArrived, PcbImage, PcbResult, SortPcb
        self._ConveyorRun, self._PcbRoute = ConveyorRun, PcbRoute
        self._GoalResponse = GoalResponse
        self.stage, self.boards_by_type, self.rng = stage, boards_by_type, rng   # boards_by_type: 종류 -> {label: [(이름, usd)]}
        self.feeder = BoardFeeder(stage, None, labels)        # 보드 놓기 / 트레이 비우기에 쓴다 (labels: 보드 경로 -> 이름표)
        self.lock = threading.Lock()
        self.next_pcb_id = 1                                  # 소환할 때 붙일 pcb_id (Stop -> Play 해도 이어서 센다)
        self.estop, self.estop_cmd = False, None              # ⑰ 긴급 정지 (Stop -> Play 해도 유지)
        self.zone_on = None                                   # ④ 마지막 명령 {main, pick, branch: bool}. None = 아직 명령 없음
        self.default_route = None                             # ⑮ 이 안 왔을 때: None = 분기 앞에서 기다림 (v0.3), "pick" = 호환 모드
        self.vision = vision
        self.reset()

        if not rclpy.ok():
            rclpy.init()
        node = self.node = rclpy.create_node("isaac_cell")
        group = ReentrantCallbackGroup()
        # ⑥ 사진: 팀 약속 RELIABLE + TRANSIENT_LOCAL, depth 10 (웹 rosbridge 가 이렇게 구독한다. VOLATILE 이면 웹과 연결되지 않는다.
        #    depth 1 이면 벨트 여러 개에서 사진이 몰릴 때 앞 사진이 덮여 비전이 못 받는다)
        snapshot_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                  durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_snapshot = node.create_publisher(PcbImage, cfg.TOPIC_SNAPSHOT, snapshot_qos)
        # 깊이 (기본으로 켜져 있다): ⑥ PcbImage 의 depth 칸에 싣는다. 이 칸이 없는 예전 pcb_interfaces 로 빌드돼 있으면 못 싣는다
        self._cell = None
        self.depth_in_snapshot = hasattr(PcbImage(), "depth")
        if getattr(args, "depth", False) and not self.depth_in_snapshot:
            log("경고: pcb_interfaces 의 PcbImage 에 depth 칸이 없습니다. 깊이는 파일로만 남습니다. "
                "다시 빌드: cd ~/pcb_ws && colcon build, 그리고 bash ~/pcb_ws/isaac/build_interfaces_isaac.sh")
        # ⑧ ⑭: 기본 (RELIABLE + VOLATILE, depth 10)
        self.pub_arrived = node.create_publisher(PcbArrived, self.TOPIC_ARRIVED, 10)
        self.pub_truth = node.create_publisher(PcbResult, cfg.TOPIC_GROUND_TRUTH, 10)
        node.create_subscription(ConveyorRun, cfg.TOPIC_CONVEYOR_RUN, self._on_conveyor, 10, callback_group=group)
        node.create_subscription(PcbRoute, self.TOPIC_ROUTE, self._on_route, 10, callback_group=group)
        estop_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Bool, self.TOPIC_ESTOP, self._on_estop, estop_qos, callback_group=group)
        if vision:                                            # ⑦ 은 원래 cell_manager 몫. --vision 시험에서만 Isaac 이 받는다
            node.create_subscription(PcbResult, cfg.TOPIC_VISION_RESULT, self._on_vision_result, 10,
                                     callback_group=group)
        node.create_service(SpawnPcb, cfg.SRV_SPAWN, self._on_spawn, callback_group=group)
        self.sort_server = ActionServer(node, SortPcb, cfg.ACTION_SORT, execute_callback=self._execute_sort,
                                        goal_callback=self._on_sort_goal,
                                        cancel_callback=lambda _: CancelResponse.REJECT, callback_group=group)
        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(node)
        threading.Thread(target=self._spin, daemon=True).start()

    # ---------- 공통 ----------
    def _spin(self):
        try:
            self.executor.spin()
        except Exception as e:                                # 종료할 때 ROS 가 먼저 내려가면 여기로 온다
            if self._rclpy.ok():
                log(f"TeamLink 스레드 오류: {type(e).__name__}: {e}")

    def reset(self):
        """처음 상태로 (Stop -> Play 때). 진행 중이던 분류는 실패로 끝낸다"""
        with self.lock:
            job = getattr(self, "sort_job", None)
            self.board_ids = {}                   # 보드 경로 -> pcb_id
            self.board_truth = {}                 # 보드 경로 -> 정답 라벨
            self.board_types = {}                 # 보드 경로 -> 보드 종류 (⑥ 사진에 실어 보낸다)
            self.at_work_sent = set()             # ⑧ PICK(스토퍼 도착)을 이미 보낸 보드
            self.spawn_queue = []                 # 메인 루프가 처리할 소환 요청
            self.conveyor_cmds = []               # 아직 적용하지 않은 ④ (zone, run)
            self.route_cmds = {}                  # ⑮ pcb_id -> route ("branch" / "pick"). 보드가 생기면 셀에 넣는다
            self.belt_on = False                  # cell_manager 가 마지막으로 명령한 벨트 상태 (긴급 정지가 풀리면 이리로)
            self.sort_job = None
            self.tray_fill = {kind: 0 for kind in cfg.TRAYS}
            self.snapshots, self.last_snapshot = 0, None
            self.vision_results = {}              # pcb_id -> (label, confidence)  (/vision/result 로 받은 판정)
            self.auto_feed = False                # True (--vision): 벨트가 비면 step() 이 다음 PCB 를 놓는다
        if job is not None:
            self._finish_sort(job, False, "시뮬레이션이 처음 상태로 돌아가 분류를 멈췄습니다")
        self.feeder.reset()

    def attach(self, cell):
        """새 PicowCell 에 연결 (처음, 그리고 Stop -> Play 때마다). 마지막 구간 명령과 긴급 정지를 다시 건다"""
        self._cell = cell
        cell.on_inspected = self.on_inspected
        cell.on_arrived = self.on_arrived
        cell.auto_release_pick = self.vision                  # v0.3: PICK 재가동은 시스템 모니터 ④ 로만 (--vision 은 혼자 돈다)
        if self.vision:
            cell.route_policy = self.vision_route             # --vision: 비전 판정이 오면 그대로 경로 (정상 -> 분기)
        elif self.default_route is None:
            cell.route_policy = lambda board: None            # 경로는 ⑮ 로만. 없으면 분기 앞에서 기다린다 (⑧ DIVERTER)
        else:
            cell.route_policy, cell.default_route = None, self.default_route
        if self.zone_on is not None:
            for zone, on in self.zone_on.items():
                cell.command_zone(zone, cfg.BELT_SPEED if on else 0.0)
        self._apply_estop(cell)
        if cell.inspect_camera is not None:
            publish_camera_stream(cell.inspect_camera)

    ZONE_NAMES = {1: "main", 2: "pick", 3: "branch"}
    ESTOP_PARTS = ["main_upstream", "divert_main", "pick", "branch"]

    def _apply_estop(self, cell):
        for part in self.ESTOP_PARTS:
            cell.hold(f"estop_{part}", part, self.estop)

    def _stamp(self, msg_header, sim_time):
        msg_header.stamp.sec = int(sim_time)
        msg_header.stamp.nanosec = int(round((sim_time - int(sim_time)) * 1e9)) % 1_000_000_000

    def path_of(self, pcb_id):
        for path, i in self.board_ids.items():
            if i == pcb_id:
                return path
        return None

    # ---------- ④ 벨트 ----------
    def _on_conveyor(self, msg):
        if msg.line_id not in (0, self.LINE_ID):          # 다른 벨트 명령
            return
        if msg.zone not in (0, *self.ZONE_NAMES):
            log(f"④ 구간 {msg.zone} 은 없습니다 (0 전체, 1 MAIN, 2 PICK, 3 BRANCH)")
            return
        with self.lock:
            self.conveyor_cmds.append((int(msg.zone), bool(msg.run)))

    # ---------- ⑮ 경로 ----------
    def _on_route(self, msg):
        if msg.line_id not in (0, self.LINE_ID):
            return
        if msg.route not in (self._PcbRoute.ROUTE_BRANCH, self._PcbRoute.ROUTE_PICK):
            log(f"⑮ 경로 버림: pcb_id {msg.pcb_id} route {msg.route} 은 0 BRANCH / 1 PICK 이 아닙니다")
            return
        route = "branch" if msg.route == self._PcbRoute.ROUTE_BRANCH else "pick"
        with self.lock:
            self.route_cmds[int(msg.pcb_id)] = route
        log(f"⑮ 경로 받음: pcb_id {msg.pcb_id} -> {'BRANCH (폐기 상자)' if route == 'branch' else 'PICK (팔 앞: 정상 / 수리)'} (label {msg.label})")

    def vision_route(self, board):
        """--vision: 그 보드의 비전 판정이 와 있으면 경로 (cell_config.ROUTE_OF_LABEL: 1 폐기 -> branch, 0 / 2 / 3 -> pick).
        없으면 None (분기 앞에서 기다림)"""
        with self.lock:
            verdict = self.vision_results.get(self.board_ids.get(board, 0))
        return None if verdict is None else cfg.ROUTE_OF_LABEL[verdict[0]]

    # ---------- ⑧ 도착 (INSPECT 는 on_inspected 에서 사진과 같이 보낸다) ----------
    def on_arrived(self, board, place):
        """PicowCell.on_arrived: DIVERTER / PICK / TRAY 를 ⑧ 로 알린다 (보드마다 자리마다 한 번)"""
        places = {"DIVERTER": self._PcbArrived.PLACE_DIVERTER, "PICK": self._PcbArrived.PLACE_PICK,
                  "TRAY": self._PcbArrived.PLACE_TRAY}
        pcb_id = self.board_ids.get(board, 0)
        if place not in places or not pcb_id:
            return
        self.pub_arrived.publish(self._PcbArrived(pcb_id=pcb_id, line_id=self.LINE_ID, place=places[place]))
        log(f"⑧ 도착 {place}: pcb_id {pcb_id} ({board.split('/')[-1]}) -> {self.TOPIC_ARRIVED}")

    # ---------- ⑰ 긴급 정지 ----------
    def _on_estop(self, msg):
        with self.lock:
            self.estop_cmd = bool(msg.data)                # 메인 루프 step() 에서 적용

    # ---------- ③ 소환 (+ ⑭ 정답) ----------
    def _on_spawn(self, request, response):
        job = {"request": request, "response": response, "done": self._threading.Event()}
        with self.lock:
            self.spawn_queue.append(job)
        if not job["done"].wait(10.0):
            response.success, response.pcb_id = False, 0
            log("소환 요청: Isaac 이 10 초 안에 처리하지 못했습니다 (시뮬레이션이 멈춰 있나요?)")
        return response

    def _spawn_board(self, cell, board_type="", label=-1):
        """벨트가 비어 있으면 PCB 한 장을 놓고 pcb_id 를 붙인다 -> (pcb_id 또는 None, 설명)

        board_type: "" 이면 DEFAULT_BOARD_TYPE. label: -1 이면 무작위 (정상 확률 FEED_NORMAL_RATIO,
        나머지는 불량 3 종(파손 / 누락 / 조립 불량) 중 하나), 0 ~ 3 이면 그 결함의 보드 중 하나. 정답은 ⑭ 로 알린다
        """
        board_type = board_type or self.DEFAULT_BOARD_TYPE
        if board_type not in self.boards_by_type:
            return None, f"보드 종류 '{board_type}' 는 없습니다 (있는 종류: {sorted(self.boards_by_type)})"
        if label != -1 and label not in cfg.LABEL_TO_TRAY:
            return None, f"label {label} 은 -1(무작위) 또는 {sorted(cfg.LABEL_TO_TRAY)} 이 아닙니다"
        before = [x for x in self.feeder.boards_on_belt() if x < cfg.DIVERTER_CLEAR_X]
        if before:                                             # 앞 PCB 가 분기를 지난 뒤에만 (PLAN: 분기를 지나면 다음 소환 가능)
            on_belt = [i for p, i in self.board_ids.items() if p in self._paths_on_belt()]
            return None, f"분기 앞 벨트에 보드가 있습니다 (pcb_id {on_belt or '?'}). 앞 PCB 가 분기를 지난 뒤 소환하세요"
        boards_by_label = self.boards_by_type[board_type]
        if label == -1:
            label = 0 if self.rng.random() < cfg.FEED_NORMAL_RATIO else self.rng.choice(
                [lb for lb in cfg.LABEL_TO_TRAY if lb != 0])
        if not boards_by_label.get(label):
            return None, f"{board_type} 의 label {label} 보드 에셋이 없습니다"
        name, usd_file = self.rng.choice(boards_by_label[label])
        pcb_id = self.next_pcb_id
        self.next_pcb_id += 1
        path = self.feeder.spawn((name, usd_file), f"pcb_{pcb_id}", x=cfg.TEAM_SPAWN_X)   # 검사 박스 입구 바로 앞
        self.board_ids[path], self.board_truth[path], self.board_types[path] = pcb_id, label, board_type
        truth = self._PcbResult()
        truth.pcb_id, truth.label, truth.confidence = pcb_id, label, 1.0
        self.pub_truth.publish(truth)
        return pcb_id, (f"pcb_id {pcb_id}: {board_type} {name} "
                        f"(정답 label {label} {cfg.TRAY_NAMES_KO[cfg.LABEL_TO_TRAY[label]]}, 벨트 {self.LINE_ID})")

    def _do_spawn(self, job, cell):
        """③ /sim/spawn_one 요청 처리 (요청: line_id, board_type, label. 응답: success, pcb_id, message)"""
        req = job["request"]
        if self.estop:
            pcb_id, message = None, "긴급 정지 중"
        elif req.line_id not in (0, self.LINE_ID):
            pcb_id, message = None, f"벨트 {req.line_id} 는 이 씬에 없습니다 (있는 벨트: {self.LINE_ID})"
        else:
            pcb_id, message = self._spawn_board(cell, req.board_type, int(req.label))
        res = job["response"]
        res.success, res.pcb_id, res.message = pcb_id is not None, int(pcb_id or 0), message
        log(f"소환 요청: {'성공' if res.success else '거절'} - {message}")

    def _paths_on_belt(self):
        parts = self.stage.GetPrimAtPath(cfg.PARTS_PRIM)
        out = set()
        for prim in parts.GetChildren() if parts else []:
            pos = omni.usd.get_world_transform_matrix(prim).ExtractTranslation()
            if abs(pos[2] - cfg.BELT_TOP_Z) < 0.02 and abs(pos[1] - cfg.CONVEYOR_ORIGIN[1]) < cfg.BELT_HALF_WIDTH:
                out.add(str(prim.GetPath()))
        return out

    # ---------- ⑥ 사진 ----------
    def on_inspected(self, board, result, image):
        """PicowCell.on_inspected: 보드가 찍히면 사진 한 장을 pcb_id 와 같이 보낸다"""
        msg = self._PcbImage()
        msg.pcb_id = self.board_ids.get(board, 0)                # 0 = Isaac 이 소환하지 않은 보드 (처음 3 개)
        msg.line_id = self.LINE_ID
        msg.board_type = self.board_types.get(board, self.DEFAULT_BOARD_TYPE)
        img = msg.image
        self._stamp(img.header, float(result.get("sim_time", 0.0)))
        img.header.frame_id = cfg.IMAGE_FRAME_ID
        img.height, img.width = int(image.shape[0]), int(image.shape[1])
        img.encoding, img.is_bigendian, img.step = "rgb8", 0, int(image.shape[1]) * 3
        img.data = np.ascontiguousarray(image, dtype=np.uint8).tobytes()
        depth = self._cell.last_inspection_depth if self.depth_in_snapshot and self._cell is not None else None
        if depth is not None:                                    # 같은 순간의 깊이. --no-depth 면 depth 칸은 빈 채로 간다
            dimg = msg.depth
            dimg.header.stamp, dimg.header.frame_id = img.header.stamp, img.header.frame_id
            dimg.height, dimg.width = int(depth.shape[0]), int(depth.shape[1])
            dimg.encoding, dimg.is_bigendian, dimg.step = "32FC1", 0, int(depth.shape[1]) * 4
            dimg.data = np.ascontiguousarray(depth, dtype="<f4").tobytes()
        self.pub_snapshot.publish(msg)
        if msg.pcb_id:
            self.pub_arrived.publish(self._PcbArrived(pcb_id=msg.pcb_id, line_id=self.LINE_ID,
                                                      place=self._PcbArrived.PLACE_INSPECT))
        self.snapshots += 1
        self.last_snapshot = msg
        log(f"사진 보냄 #{self.snapshots}: pcb_id {msg.pcb_id} ({board.split('/')[-1]}) -> {cfg.TOPIC_SNAPSHOT}"
            + (" (깊이 포함)" if depth is not None else ""))

    # ---------- ⑦ 비전 판정 ----------
    def _on_vision_result(self, msg):
        if msg.label not in cfg.LABEL_TO_TRAY:
            log(f"비전 판정 버림: pcb_id {msg.pcb_id} label {msg.label} 은 {sorted(cfg.LABEL_TO_TRAY)} 이 아닙니다")
            return
        with self.lock:
            self.vision_results[msg.pcb_id] = (int(msg.label), float(msg.confidence))
        log(f"비전 판정 받음: pcb_id {msg.pcb_id} -> label {msg.label} "
            f"({cfg.TRAY_NAMES_KO[cfg.LABEL_TO_TRAY[msg.label]]}), confidence {msg.confidence:.2f}")

    # ---------- ⑨ 분류 액션 ----------
    @staticmethod
    def _goal_tray(goal):
        """담을 트레이 번호: tray_id 가 0 ~ 3 이면 그것, 아니면 label (라벨 = 트레이 번호)"""
        return goal.tray_id if goal.tray_id in cfg.LABEL_TO_TRAY else goal.label

    def _on_sort_goal(self, goal):
        if self.estop:
            log(f"분류 요청 거절: 긴급 정지 중 (pcb_id {goal.pcb_id})")
            return self._GoalResponse.REJECT
        if goal.line_id not in (0, self.LINE_ID):
            log(f"분류 요청 거절: 벨트 {goal.line_id} 는 이 씬에 없습니다 (있는 벨트: {self.LINE_ID})")
            return self._GoalResponse.REJECT
        if self._goal_tray(goal) not in cfg.LABEL_TO_TRAY:
            log(f"분류 요청 거절: tray_id {goal.tray_id} / label {goal.label} 이 {sorted(cfg.LABEL_TO_TRAY)} 이 아닙니다")
            return self._GoalResponse.REJECT
        with self.lock:
            if self.sort_job is not None:
                log(f"분류 요청 거절: 팔이 pcb_id {self.sort_job['goal'].pcb_id} 를 처리하는 중입니다")
                return self._GoalResponse.REJECT
        return self._GoalResponse.ACCEPT

    def _execute_sort(self, goal_handle):
        job = {"goal": goal_handle.request, "done": self._threading.Event(), "result": None, "task": None}
        with self.lock:
            busy = self.sort_job is not None
            if not busy:
                self.sort_job = job
        if busy:
            self._finish_sort(job, False, "팔이 다른 PCB 를 처리하는 중입니다", publish=False)
        feedback = self._SortPcb.Feedback()
        goal = job["goal"]
        while not job["done"].wait(0.2):                      # 끝날 때까지 0.2 초마다 진행 단계 (한국어 문장)
            feedback.stage = self.stage_text(goal.pcb_id, self._goal_tray(goal), job.get("stage", "wait"))
            feedback.picked = bool(job.get("picked"))         # 흡착해서 벨트에서 들어 올린 뒤 (step() 이 보드 높이로 정한다)
            goal_handle.publish_feedback(feedback)
        result = job["result"]
        goal_handle.succeed() if result.success else goal_handle.abort()
        return result

    def _finish_sort(self, job, success, message, publish=True):
        result = self._SortPcb.Result()
        result.success, result.message = bool(success), message
        job["result"] = result
        with self.lock:
            if self.sort_job is job:
                self.sort_job = None
        job["done"].set()
        if publish:
            log(f"분류 pcb_id {job['goal'].pcb_id} -> {'성공' if success else '실패'}: {message}")

    @staticmethod
    def tray_text(tray):
        """예: 트레이 1 (파손)"""
        kind = cfg.LABEL_TO_TRAY.get(tray)
        return f"트레이 {tray} ({cfg.LABEL_SHORT_KO[kind]})" if kind else f"트레이 {tray}"

    def stage_text(self, pcb_id, tray, stage):
        """⑨ feedback stage: 사람이 읽는 짧은 한국어 문장 (팀 약속)"""
        return {
            "wait": f"PCB #{pcb_id} 작업 위치 도착 대기",
            "approach": f"PCB #{pcb_id} 집으러 이동",
            "pick": f"PCB #{pcb_id} 흡착",
            "transfer": f"PCB #{pcb_id} -> {self.tray_text(tray)} 이동",
            "place": f"PCB #{pcb_id} -> {self.tray_text(tray)} 적재",
            "retreat": f"PCB #{pcb_id} 적재 끝, 대기 자세로",
        }.get(stage, f"PCB #{pcb_id} {stage}")

    def _place(self, cell, path, tray):
        """(제너레이터) 스토퍼 앞 보드(path)를 tray 번호 트레이의 다음 빈 포켓에 담는다 -> (성공 여부, 설명)"""
        kind = cfg.LABEL_TO_TRAY[tray]
        tray_prim, tray_name = cfg.TRAYS[kind][0], self.tray_text(tray)
        pcb_id = self.board_ids.get(path, 0)
        if self.tray_fill[kind] >= len(cfg.TRAY_POCKET_NAMES):
            if not cfg.TEAM_AUTO_EMPTY_TRAY:
                return False, f"PCB #{pcb_id}: {tray_name} 가 가득 찼습니다"
            self.feeder.empty_tray(cell.tray_pose(tray_prim)[0][:2], tray_name)
            self.tray_fill[kind] = 0
        pocket = cfg.TRAY_POCKET_NAMES[self.tray_fill[kind]]
        cell.sort_stage = "approach"
        yield from pick_and_place(cell, pocket, tray_prim, board=path)
        placed = cell.last_result.startswith(("성공", "실패"))   # 놓았다 (실패 = 포켓에서 어긋남)
        if placed:
            self.tray_fill[kind] += 1
        ok = cell.last_result.startswith("성공")
        if ok:                                                  # 결과 message: 짧은 한국어 문장
            return True, f"PCB #{pcb_id} -> {tray_name} 적재 ({pocket})"
        return False, f"PCB #{pcb_id} -> {tray_name} 적재 실패: {cell.last_result}"

    def _sort_task(self, cell, job):
        """(제너레이터) ⑨ 그 pcb_id 보드가 스토퍼에 오면 집어 트레이에 담는다"""
        pcb_id, tray = job["goal"].pcb_id, self._goal_tray(job["goal"])
        path = self.path_of(pcb_id)
        if path is None:
            return self._finish_sort(job, False, f"pcb_id {pcb_id} 보드가 없습니다")
        job["path"] = path
        for _ in range(int(60.0 / PHYSICS_DT)):              # 정지점에 와서 설 때까지 최대 60 초
            if find_board_at_stopper(cell.stage) == path and cell.part_speed("pick") == 0.0:
                break
            yield
        else:
            return self._finish_sort(job, False, f"pcb_id {pcb_id} 가 60 초 안에 로봇팔 앞 정지점에 오지 않았습니다")
        ok, message = yield from self._place(cell, path, tray)
        self._finish_sort(job, ok, message)

    def vision_task(self, cell):
        """(제너레이터) --vision: cell_manager 없이 비전과 바로 시험한다

        PCB 소환 -> 검사 박스에서 사진 (⑥) -> 스토퍼 도착 -> 그 pcb_id 의 비전 판정(⑦)을 기다림 -> 판정 label 트레이에 담기.
        소환은 step() 이 한다: 벨트가 비는 순간 (= 팔이 앞 PCB 를 집어 올린 순간) 다음 PCB 를 놓는다 (한 장씩 규칙은 지킨다).
        판정과 정답(소환한 종류)이 맞는지 로그에 남긴다
        """
        done, matched = 0, 0
        self.auto_feed = True
        while True:
            board = yield from wait_board_at_stopper(cell, 60.0)
            if not board:
                continue
            pcb_id, truth = self.board_ids.get(board, 0), self.board_truth.get(board)
            frames = 0
            while True:                                         # 이 pcb_id 의 판정을 기다린다
                with self.lock:
                    verdict = self.vision_results.get(pcb_id)
                if verdict is not None:
                    break
                if frames % int(5.0 / PHYSICS_DT) == 0:
                    log(f"pcb_id {pcb_id} 판정을 기다리는 중: {cfg.TOPIC_VISION_RESULT} (PcbResult, label 0 ~ 3)")
                frames += 1
                yield
            label, confidence = verdict
            if cfg.ROUTE_OF_LABEL[label] == "branch":           # 판정이 늦게 와서 PICK 으로 온 폐기 보드 -> AMR 의 폐기 트레이(1 번, 예비)에
                log(f"pcb_id {pcb_id}: 폐기 판정이 분기 뒤에 와서 팔이 AMR 폐기 트레이(예비)에 담습니다")
            ok, message = yield from self._place(cell, board, label)
            done += 1
            matched += int(label == truth)
            log(f"비전 분류 {done}: pcb_id {pcb_id} 판정 {label} (confidence {confidence:.2f}), 정답 {truth} "
                f"{'일치' if label == truth else '불일치'} -> {'성공' if ok else '실패'} {message}  [판정 일치 {matched}/{done}]")

    # ---------- 메인 루프 ----------
    def step(self, cell):
        """한 프레임에 한 번 (Play 중일 때): 받아 둔 명령(④ ⑮ ⑰ ③ ⑨)을 씬에 적용한다"""
        with self.lock:
            cmds, self.conveyor_cmds = self.conveyor_cmds, []
            estop, self.estop_cmd = self.estop_cmd, None
            spawns, self.spawn_queue = self.spawn_queue, []
            routes = dict(self.route_cmds)
            job = self.sort_job
        if estop is not None and estop != self.estop:          # ⑰ 긴급 정지 / 해제 (명령은 그대로 두고 현장 정지로 건다)
            self.estop = estop
            self._apply_estop(cell)
            log("⑰ 긴급 정지: 모든 구간 정지, 팔 그 자리 정지, 소환 / 분류 거절" if estop else
                f"⑰ 긴급 정지 해제: 마지막 명령으로 (구간 {self.zone_on}), 팔 이어서 움직임")
        for zone, run in cmds:                                  # ④ 구간 명령
            if self.zone_on is None:
                self.zone_on = {name: False for name in self.ZONE_NAMES.values()}
            names = list(self.ZONE_NAMES.values()) if zone == 0 else [self.ZONE_NAMES[zone]]
            for name in names:
                self.zone_on[name] = run
                cell.command_zone(name, cfg.BELT_SPEED if run else 0.0)
            if run and "pick" in names and "at_pick" in cell.holds:
                if cell.board_at_pick is None:
                    cell.release_pick()                         # 팔이 정지점 보드를 들어 올렸다 -> PICK 다시 돈다
                else:
                    log("④ PICK 켜기를 받았지만 정지점에 PCB 가 아직 있어 PICK 은 서 있습니다 (팔이 들어 올리면 다시 켜 주세요)")
            log(f"④ 구간 {'전체' if zone == 0 else names[0].upper()} {'켬' if run else '끔'}"
                + (" (긴급 정지가 풀리면 적용)" if self.estop else ""))
        for pcb_id, route in routes.items():                    # ⑮ 경로: 그 보드가 있으면 셀에 넣는다
            path = self.path_of(pcb_id)
            if path is not None:
                cell.set_route(path, route)
                with self.lock:
                    self.route_cmds.pop(pcb_id, None)
        for spawn in spawns:
            self._do_spawn(spawn, cell)
            spawn["done"].set()
        if self.estop:                                          # 긴급 정지 중: 팔(분류 작업)을 한 프레임도 진행하지 않는다
            return
        if self.auto_feed and not [x for x in self.feeder.boards_on_belt() if x < cfg.DIVERTER_CLEAR_X]:
            pcb_id, message = self._spawn_board(cell)           # --vision: 앞 PCB 가 분기를 지나면 다음 PCB
            log(f"공급: {message}")
        if job is not None:                                     # ⑨ 분류 진행
            if job["task"] is None:
                job["task"] = self._sort_task(cell, job)
            try:
                next(job["task"])
                job["stage"] = cell.sort_stage
                path = job.get("path")
                if path and not job.get("picked") and cell.gripped_objects():
                    pos = omni.usd.get_world_transform_matrix(self.stage.GetPrimAtPath(path)).ExtractTranslation()
                    if pos[2] > cfg.BELT_TOP_Z + 0.01:          # 흡착한 보드가 벨트에서 1 cm 넘게 들렸다
                        job["picked"] = True
                        log(f"⑨ picked: pcb_id {job['goal'].pcb_id} 를 벨트에서 들어 올림 (시스템 모니터가 PICK 을 다시 켤 차례)")
            except StopIteration:
                if not job["done"].is_set():
                    self._finish_sort(job, False, "분류가 결과 없이 끝났습니다")
            except RuntimeError as e:                           # IK 실패 등
                self._finish_sort(job, False, str(e))

    def shutdown(self):
        try:
            self.executor.shutdown(timeout_sec=1.0)
            self.node.destroy_node()
        except Exception:
            pass


# ============================================================
# 7. 씬 열기
# ============================================================
if not cfg.SCENE_USD.is_file():
    log(f"씬 파일이 없습니다 (build_assets.py -> build_scene.py 를 먼저 실행): {cfg.SCENE_USD}")
    simulation_app.close()
    sys.exit(1)
open_stage(str(cfg.SCENE_USD))
simulation_app.update()
while is_stage_loading():                        # 창고 / 로봇 에셋을 서버에서 다 받을 때까지
    simulation_app.update()
stage = omni.usd.get_context().get_stage()

# 벨트에 올릴 보드 고르기: next_board() -> (이름표 또는 None, USD 파일)
#   --pcb 없음: 기본 Pico W (assets/picow/picow.usd)
#   --pcb 종류: 그 종류의 (--variants) 보드를 차례로 돌려 쓴다
#   --pcb mixed: 보드마다 무작위로 정상(FEED_NORMAL_RATIO) 또는 불량 에셋 중 하나
DEFAULT_BOARD = cfg.CELL_DIR / "assets" / "picow" / "picow.usd"
rng = random.Random(args.seed)


def pcb_board(kind, step_file):
    usd_file = cfg.pcb_usd_file(kind, step_file)
    if not usd_file.is_file():
        log(f"보드 에셋이 없습니다 (isaac_python build_pcb_assets.py 를 먼저 실행): {usd_file}")
        simulation_app.close()
        sys.exit(1)
    return step_file.stem, usd_file


chosen = []
if not args.pcb:
    def next_board():
        return None, DEFAULT_BOARD
elif args.pcb == "mixed":
    normal_boards = [pcb_board("normal", f) for f in cfg.pcb_step_files("normal")]
    defect_boards = [pcb_board(k, f) for k in cfg.PCB_KINDS if k != "normal" for f in cfg.pcb_step_files(k)]

    def next_board():
        return rng.choice(normal_boards if rng.random() < cfg.FEED_NORMAL_RATIO else defect_boards)
elif args.pcb in cfg.PCB_KINDS:
    step_files = cfg.pcb_step_files(args.pcb)    # 이 종류의 보드 목록 (1 번부터)
    try:
        numbers = [int(n) for n in args.variants.split(",") if n.strip()] or list(range(1, len(step_files) + 1))
        chosen = [step_files[n - 1] for n in numbers if n >= 1]
        assert chosen and len(chosen) == len(numbers)
    except (ValueError, IndexError, AssertionError):
        log(f"--variants '{args.variants}' 가 잘못됐습니다. '{args.pcb}' 는 1 ~ {len(step_files)} 번까지 있습니다")
        simulation_app.close()
        sys.exit(1)
    board_cycle = itertools.cycle([pcb_board(args.pcb, f) for f in chosen])   # 벨트 위 보드 수보다 적으면 돌려 쓴다

    def next_board():
        return next(board_cycle)
else:
    log(f"모르는 보드 종류 '{args.pcb}'. 쓸 수 있는 종류: {list(cfg.PCB_KINDS) + ['mixed']}")
    simulation_app.close()
    sys.exit(1)

# 씬에 있는 처음 보드 3 개를 고른 보드로 바꾼다 (Play 전에). 씬 파일은 저장하지 않으므로 그대로다
parts_prim = stage.GetPrimAtPath(cfg.PARTS_PRIM)
part_prims = list(parts_prim.GetChildren()) if parts_prim else []
pcb_labels = {}                                  # 보드 경로 -> 이름표
if args.pcb:
    for prim in part_prims:
        label, usd_file = next_board()
        pcb_labels[str(prim.GetPath())] = label
        prim.GetReferences().SetReferences([Sdf.Reference(str(usd_file))])
    if len(chosen) > len(part_prims) and not args.feed:
        log(f"주의: 벨트에는 보드가 {len(part_prims)} 개만 올라갑니다. 나머지는 --variants 로 번호를 바꿔 다시 실행하세요 "
            f"(또는 --feed): {[f.stem for f in chosen[len(part_prims):]]}")
    simulation_app.update()
    while is_stage_loading():
        simulation_app.update()
    log(f"벨트 위 보드 ({args.pcb}): {list(pcb_labels.values())}")
if args.team:
    # 팀 규약 모드: 보드는 /sim/spawn_one 으로만 나온다 -> 씬에 있던 처음 보드 3 개는 끈다
    for prim in part_prims:
        prim.SetActive(False)
    part_prims = []
save_dir = Path(args.save_images).expanduser().resolve() if args.save_images else None
if save_dir:
    save_dir.mkdir(parents=True, exist_ok=True)
    log(f"검사 사진 저장 폴더: {save_dir}")

if args.amr_at_dock:
    # AMR 과 트레이를 정차 위치로 옮긴다 (Play 전에). 이 스크립트는 저장을 안 하므로 씬 파일(.usd)은 그대로다
    #   (session layer 에 쓰면 안 된다: 물리가 계산한 트레이 위치가 그 값에 가려져서 화면에서 안 움직인다)
    amr_z = SingleXFormPrim(cfg.AMR_PRIM).get_world_pose()[0][2]
    yaw_quat = euler_angles_to_quat(np.array([0.0, 0.0, cfg.AMR_DOCK[2]]), degrees=True)
    SingleXFormPrim(cfg.AMR_PRIM).set_world_pose(
        position=np.array([cfg.AMR_DOCK[0], cfg.AMR_DOCK[1], amr_z]), orientation=yaw_quat
    )
    for kind, (tray_prim, _, _, _) in cfg.TRAYS.items():          # 트레이 4 개 모두
        seat_pos, _ = cfg.tray_seat_world(cfg.AMR_DOCK, kind)
        SingleXFormPrim(tray_prim).set_world_pose(position=np.array(seat_pos), orientation=yaw_quat)

world = World(stage_units_in_meters=1.0, physics_dt=PHYSICS_DT, rendering_dt=PHYSICS_DT)
world.reset()                                    # Play 시작 + 물리 초기화

# 팀 규약 통신 (TeamLink): ROS 를 켜면 항상. pcb_interfaces(Python 3.11) 를 못 읽으면 --team 은 멈추고, 그 밖에는 경고만
team = None
if not args.no_ros:
    try:
        # 보드 종류 -> {label: [(이름, usd)]}. 새 보드 종류는 여기에 한 줄 더한다 (예: "esp32": {...})
        boards_by_type = {
            "picow": {label: [pcb_board(kind, f) for f in cfg.pcb_step_files(kind)]
                      for label, kind in cfg.LABEL_TO_TRAY.items()},
        }
        team = TeamLink(stage, boards_by_type, rng, pcb_labels, vision=args.vision)
        if args.default_route:
            team.default_route = args.default_route
        log(f"팀 규약 v0.3 통신 켬 (분기 {'없음: 모두 ' + args.default_route + ' (cell_manager use_branch:=false)' if args.default_route else '사용: ⑮ 경로대로'}): " + ", ".join(
            [cfg.SRV_SPAWN, cfg.TOPIC_CONVEYOR_RUN, cfg.TOPIC_CAMERA_STREAM, cfg.TOPIC_SNAPSHOT, TeamLink.TOPIC_ARRIVED,
             cfg.ACTION_SORT, cfg.TOPIC_GROUND_TRUTH, TeamLink.TOPIC_ROUTE, TeamLink.TOPIC_ESTOP]))
    except ImportError as e:
        log(f"pcb_interfaces 를 읽지 못했습니다 ({e}). source ~/pcb_ws/isaac/isaac_env.sh 를 했는지, "
            f"bash ~/pcb_ws/isaac/build_interfaces_isaac.sh 로 빌드했는지 확인하세요")
        if args.team:
            simulation_app.close()
            sys.exit(1)


def new_cell():
    """셀 조작 객체를 만들고 대기 자세로 둔다 (처음, 그리고 Stop -> Play 때마다)"""
    c = PicowCell(world, ros=not args.no_ros)
    c.last_result, c.last_ok = "", False
    c.board_labels, c.save_dir = pcb_labels, save_dir
    if args.team and team.zone_on is None:
        c.command_belt(cfg.BELT_SPEED if args.belt_on else 0.0)   # 팀 규약 모드: 처음엔 이대로, 그 뒤는 ④ 대로
    if team:
        team.attach(c)                            # ⑧ 알림, 경로 정하기(⑮ / --vision), 마지막 ④ 명령과 ⑰ 을 다시 건다
    if not args.team:
        c.route_policy = demo_route(c)            # 팀 규약 모드가 아니면 보드 종류대로 (정상 -> 분기), 팔 뒤 PICK 은 저절로
        c.auto_release_pick = True
    c.set_arm_joints(np.radians(cfg.HOME_DEG), teleport=True)     # 대기 자세에서 시작
    return c


cell = new_cell()
log(f"씬 실행: {cfg.SCENE_USD.name}  (AMR {'정차 위치' if args.amr_at_dock else '시작 위치'}, "
    f"ROS {'off' if args.no_ros else 'on'}, 벨트 {cfg.BELT_SPEED} m/s)")

# ============================================================
# 8. 실행
# ============================================================
if args.test:
    import cell_selftest

    ok = cell_selftest.run(simulation_app, world, cell, args, pick_and_place)
    simulation_app.close()
    sys.exit(0 if ok else 1)

if args.record:
    import cell_record

    cell_record.run(simulation_app, world, cell, args, demo)
    simulation_app.close()
    sys.exit(0)

feeder = BoardFeeder(stage, next_board, pcb_labels) if args.feed else None
if feeder:
    log(f"보드 계속 공급: 벨트 위 {cfg.FEED_MAX_ON_BELT} 개까지, 보드 종류 {args.pcb or '기본 Pico W'}")
if args.vision:
    log(f"비전 연동 시험: Isaac 이 PCB 를 한 장씩 소환합니다. 사진 -> {cfg.TOPIC_SNAPSHOT}, "
        f"판정 <- {cfg.TOPIC_VISION_RESULT} (PcbResult: pcb_id, label 0 정상 / 1 파손 / 2 누락 / 3 조립 불량, confidence)")
elif args.team:
    log(f"팀 규약 모드: 보드 0 개, 벨트 {'켬' if args.belt_on else '끔'}. cell_manager 의 신호를 기다립니다")


def start_task(c):
    if args.vision:
        return team.vision_task(c)
    return demo(c, feeder) if args.demo else None


task = start_task(cell)
was_playing = True
trace_frame, trace_wall = 0, time.time()
render_every = max(1, args.render_every)
while simulation_app.is_running():
    world.step(render=(trace_frame % render_every == 0))      # 기본은 매번 그린다 (--render-every 1)
    trace_frame += 1
    if args.trace and trace_frame % int(1.0 / PHYSICS_DT) == 0:
        boards = ", ".join(f"{b.split('/')[-1]}({p[0]:.3f},{p[1]:.3f},{p[2]:.3f})" for b, p in cell.boards())
        log(f"[trace] sim {world.current_time:.1f}s wall {time.time() - trace_wall:.0f}s | 구간 {cell.zone_running()} "
            f"현장정지 {cell.holds} | 문 {cell.gate_yaw:.0f} (화면 {cell.gate_yaw_on_screen():.0f}) | {boards}")
    playing = world.is_playing()
    if playing and not was_playing:              # Stop -> Play: 처음 상태로
        if feeder:
            feeder.reset()
        if team:
            team.reset()
        world.reset()
        cell = new_cell()
        task = start_task(cell)
    was_playing = playing
    if playing and team:
        team.step(cell)                          # 팀 규약: 받아 둔 명령(소환, 벨트, 분류)을 씬에 적용
    if playing and feeder:
        feeder.step(cell.belt_speed())
    if playing and task is not None:
        try:
            next(task)                           # 데모를 한 프레임만큼 진행
        except StopIteration:
            task = None
            if args.quit_when_done:
                break
        except RuntimeError as e:
            log(str(e))
            task = None
    if args.quit_when_inspected and part_prims and len(cell.inspection_results) >= len(part_prims):
        log(f"보드 {len(part_prims)} 개를 모두 찍었습니다. 종료합니다")
        break

if team:
    team.shutdown()
simulation_app.close()
