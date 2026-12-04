"""[Pico W 셀] 씬 실행 + 셀 조작 함수 (벨트, 흡착, 트레이 잠금, 팔 이동)

씬: scenes/picow_cell.usd  (build_scene.py 가 만든다)
    컨베이어가 Pico W 보드를 실어 온다 -> 검사 박스 안에서 벨트가 서고 카메라로 찍어 검출한다 -> 벨트가 다시 가서
    로봇 앞 스토퍼에 멈춘다 -> M0609(+UR10 흡착 그리퍼)가 보드를 집어 AMR(iw_hub) 위 트레이 포켓에 놓는다.
    AMR 은 예제와 같은 ROS 토픽(/cmd_vel, /chassis/odom, /tf, 라이다)으로 움직인다 -> Nav2 그대로 사용

실행 (새 터미널, ros_set 하지 말 것):
    source ~/pcb_ws/isaac/isaac_env.sh               # ROS2 bridge + pcb_interfaces(Python 3.11) 경로 등록 (isaac_ros 대신)
    cd ~/pcb_ws/isaac/picow_cell
    isaac_python run_scene.py --team                 # 팀 규약 모드: cell_manager 의 신호대로 움직인다 (아래)
    isaac_python run_scene.py                        # 씬만 실행. 벨트가 돌고 AMR 은 ROS 명령을 기다린다
    isaac_python run_scene.py --amr-at-dock --demo   # AMR 을 셀 앞에 두고, 보드를 트레이에 옮기는 데모
    isaac_python run_scene.py --headless --test      # 화면 없이 자체 점검 (PASS/FAIL 출력)
    isaac_python run_scene.py --headless --record docs   # 데모를 영상(mp4, gif)으로 녹화
    isaac_python run_break.py                        # 불량 보드만 올려서 실행 (run_normal / run_missing / run_assemble_error 도 같다)

옵션:
    --amr-at-dock   AMR(과 트레이)을 셀 앞 정차 위치에서 시작 (씬 파일은 바꾸지 않는다)
    --demo          팔 데모: 보드를 하나씩 집어 트레이 포켓에 놓는다 (--amr-at-dock 과 같이 쓴다)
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

팀 규약 (~/pcb_ws/src/pcb_interfaces, ROS 를 켜고 실행하면 항상. TeamLink 클래스):
    ③ /sim/spawn_one               srv SpawnPcb       받음  벨트 시작 쪽에 PCB 한 장 (벨트에 보드가 있으면 거절)
    ④ /conveyor/run                std_msgs/Bool      받음  벨트 켜기 / 끄기
    ⑤ /inspection/camera/image_raw sensor_msgs/Image  보냄  검사 카메라 영상 (약 10 Hz, 웹 / 모니터용)
    ⑥ /inspection/snapshot         PcbImage           보냄  보드가 검사 박스 가운데에서 찍힐 때 사진 한 장 (pcb_id 포함)
    ⑧ /conveyor/at_work            std_msgs/Int32     보냄  보드가 스토퍼(팔이 집는 자리)에 오면 그 pcb_id
    ⑨ /robot/sort                  action SortPcb     받음  그 pcb_id 보드를 집어 label(0 정상 / 1 파손 / 2 누락 / 3 조립 불량) 트레이에
    ⑭ /sim/ground_truth            PcbResult          보냄  소환한 PCB 의 정답 라벨
    ⑦ /vision/result               PcbResult          받음  비전 판정 (--vision 에서 이대로 담는다)
    --save-images DIR  검사 박스 카메라가 찍은 사진을 DIR 에 png 로 저장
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
parser.add_argument("--quit-when-inspected", action="store_true", help="벨트 위 보드를 모두 찍으면 종료")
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

simulation_app = SimulationApp({"headless": args.headless})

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
        self._belt_attr = self.stage.GetPrimAtPath(cfg.BELT_PRIM).GetAttribute(
            "physxSurfaceVelocity:surfaceVelocity"
        )

        # 검사 박스: 카메라 + 자동 검사 (물리 한 걸음마다 _inspection_step 이 불린다)
        self.inspect_camera = Camera(prim_path=cfg.INSPECT_CAMERA_PRIM, resolution=cfg.INSPECT_CAMERA_RESOLUTION)
        self.inspect_camera.initialize()
        self.detect = detect_board                # 검출 함수: 사진(H x W x 3, uint8) -> dict. 팀의 모델로 바꿔 끼운다
        self.auto_inspect = True
        self.inspection_results = {}              # 보드 경로 -> detect() 가 돌려준 dict (+ "board_xy": 찍을 때 보드의 실제 위치)
        self.last_inspection_image = None
        self.board_labels = {}                    # 보드 경로 -> 이름표 (예: "PicoW_Break1"). 결과와 사진 파일 이름에 쓴다
        self.save_dir = None                      # 폴더를 넣으면 검사 사진을 거기에 png 로 저장한다
        self.on_inspected = None                  # 사진을 찍고 나서 부를 함수 (보드 경로, 결과 dict, 사진). TeamLink 가 쓴다
        self.belt_command = None                  # /conveyor/run 으로 받은 벨트 속도. None 이면 검사 뒤 찍기 전 속도로 돌아간다
        self.sort_stage = "wait"                  # 팔이 지금 하는 일 (pick_and_place 가 바꾼다. SortPcb feedback)
        self._inspecting, self._inspect_timer, self._belt_resume = None, 0.0, cfg.BELT_SPEED
        if world.physics_callback_exists("picow_inspection"):
            world.remove_physics_callback("picow_inspection")
        world.add_physics_callback("picow_inspection", self._inspection_step)
        #   (찍은 사진 1 장은 on_inspected -> TeamLink 가 /inspection/snapshot 으로 보낸다)

    # ---------- 벨트 ----------
    def set_belt_speed(self, speed):
        """벨트 속도 (m/s). 0 이면 정지. 물건은 +x (로봇 쪽) 로 간다"""
        self._belt_attr.Set(Gf.Vec3f(float(speed) / cfg.CONVEYOR_SCALE, 0.0, 0.0))   # 줄인 배율만큼 보정

    def belt_speed(self):
        """지금 벨트 속도 (m/s)"""
        return float(self._belt_attr.Get()[0]) * cfg.CONVEYOR_SCALE

    def command_belt(self, speed):
        """벨트 명령 (/conveyor/run). 검사 박스에서 찍는 중이면 찍고 나서 이 속도로 간다"""
        self.belt_command = float(speed)
        if self._inspecting is None:
            self.set_belt_speed(speed)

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
            if -0.002 < pos[0] - cfg.INSPECT_POINT[0] < 0.02 and abs(pos[2] - cfg.INSPECT_POINT[2]) < 0.01:
                return str(prim.GetPath())
        return None

    def inspection_image(self):
        """검사 박스 카메라가 지금 보는 사진 (세로 x 가로 x 3, uint8, RGB). 아직 준비 전이면 None"""
        rgba = self.inspect_camera.get_rgba()
        if rgba is None or not len(rgba):
            return None
        return np.asarray(rgba)[:, :, :3].astype(np.uint8)

    def _inspection_step(self, dt):
        """보드가 촬영 위치에 오면: 벨트 정지 -> 잠깐 기다림 -> 촬영 + 검출 -> 벨트 다시 출발"""
        if not self.auto_inspect:
            return
        if self._inspecting is None:
            board = self.board_in_box()
            if board and board not in self.inspection_results:
                self._belt_resume = self._belt_attr.Get()[0] * cfg.CONVEYOR_SCALE     # 지금 속도를 기억해 둔다
                self.set_belt_speed(0.0)
                self._inspecting, self._inspect_timer = board, cfg.INSPECT_SETTLE
            return
        self._inspect_timer -= dt
        if self._inspect_timer > 0:
            return
        board, image = self._inspecting, self.inspection_image()
        result = dict(self.detect(image)) if image is not None else {"found": False}
        pos = omni.usd.get_world_transform_matrix(self.stage.GetPrimAtPath(board)).ExtractTranslation()
        result["board_xy"] = (round(pos[0], 4), round(pos[1], 4))
        result["label"] = self.board_labels.get(board, board.split("/")[-1])
        result["sim_time"] = round(float(self.world.current_time), 4)          # 찍은 시각 (시뮬레이션 초)
        if self.save_dir and image is not None:                   # 사진 저장: <이름표>_<실행 시각>_<번호>.png
            file = Path(self.save_dir) / f"{result['label']}_{SESSION}_{next(IMAGE_NUMBER):03d}.png"
            PILImage.fromarray(image).save(str(file))
            result["image_file"] = str(file)
        self.inspection_results[board] = result
        self.last_inspection_image = image
        log(f"검사 {board.split('/')[-1]}: {result}")
        self.set_belt_speed(self.belt_command if self.belt_command is not None else self._belt_resume)
        self._inspecting = None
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

    def tcp_position(self):
        """실제(시뮬레이션) 흡착 컵 끝 위치"""
        return np.array(self.tcp.get_world_pose()[0])

    def move_to(self, position, seconds=1.5):
        """흡착 컵 끝을 목표 위치까지 직선으로 (컵은 계속 아래를 본다). 한 프레임에 한 번 yield"""
        start = np.array(self.tcp_cmd)
        target = np.array(position, dtype=float)
        steps = max(1, int(round(seconds / PHYSICS_DT)))
        for i in range(1, steps + 1):
            s = i / steps
            s = s * s * (3.0 - 2.0 * s)                            # 부드럽게 출발 / 도착
            q, ok = self.ik.compute_inverse_kinematics(
                "suction_tcp", start + (target - start) * s, self.tool_down, warm_start=self.q_cmd
            )
            if not ok:
                raise RuntimeError(f"IK 실패: 목표 {np.round(start + (target - start) * s, 3)} (팔이 닿지 않는 위치)")
            self.robot.apply_action(ArticulationAction(joint_positions=q, joint_indices=self.arm_idx))
            self.q_cmd = np.array(q)
            yield
        self.tcp_cmd = target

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
    """스토퍼 앞(흡착 위치)에 멈춰 있는 보드의 prim 경로. 없으면 None"""
    parts = stage.GetPrimAtPath(cfg.PARTS_PRIM)
    if not parts:
        return None
    for prim in parts.GetChildren():
        pos = np.array(SingleXFormPrim(str(prim.GetPath())).get_world_pose()[0])
        if np.linalg.norm(pos[:2] - np.array(cfg.PICK_POINT[:2])) < 0.006 and abs(pos[2] - cfg.PICK_POINT[2]) < 0.004:
            return str(prim.GetPath())
    return None


def wait_board_at_stopper(cell, seconds=30.0):
    """보드가 (검사를 마치고) 스토퍼에 올 때까지 기다린다 (제너레이터). 돌려주는 값: 보드 경로 또는 None"""
    for _ in range(int(seconds / PHYSICS_DT)):
        board = find_board_at_stopper(cell.stage)
        if board:
            return board
        yield
    return None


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
    board_pos = np.array(SingleXFormPrim(board).get_world_pose()[0])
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

    # 놓을 자리: 포켓 가운데. 집을 때 컵과 보드가 어긋난 만큼(grasp offset) 보정한다
    held = np.array(SingleXFormPrim(board).get_world_pose()[0])
    offset = held[:2] - cell.tcp_position()[:2]
    pocket = cell.pocket_position(pocket_name, tray_prim)
    place = np.array([pocket[0] - offset[0], pocket[1] - offset[1], pocket[2] + cfg.BOARD_SIZE[2] + PLACE_GAP])
    above_place = np.array([place[0], place[1], pocket[2] + TRAY_CLEARANCE])

    cell.sort_stage = "transfer"
    yield from cell.move_to(VIA_POINT, 1.5)
    yield from cell.move_to(above_place, 1.5)
    cell.sort_stage = "place"
    yield from cell.move_to(place, 1.5)
    for _ in cell.wait(0.3):
        yield
    cell.suction(False)
    for _ in cell.wait(0.4):
        yield
    cell.sort_stage = "retreat"
    yield from cell.move_to(above_place, 1.0)
    yield from cell.move_to(VIA_POINT, 1.5)

    final = np.array(SingleXFormPrim(board).get_world_pose()[0])
    err = final - cell.pocket_position(pocket_name, tray_prim)
    in_pocket = abs(err[0]) < 0.0016 and abs(err[1]) < 0.0016 and abs(err[2] - cfg.BOARD_SIZE[2] / 2) < 0.0008
    cell.last_result = (
        f"{'성공' if in_pocket else '실패'}: {board.split('/')[-1]} -> {tray_prim.split('/')[-1]}/{pocket_name}, "
        f"포켓 중심과의 차이 x {err[0] * 1000:+.2f} mm, y {err[1] * 1000:+.2f} mm, 바닥에서 {err[2] * 1000:.2f} mm"
    )
    cell.last_ok = in_pocket


def demo(cell, feeder=None):
    """벨트 위 보드를 차례로 트레이 포켓에 옮긴다 (검사 박스는 PicowCell 이 알아서 돌린다)

    feeder(--feed) 가 있으면 끝없이 옮긴다. 포켓 10 개가 다 차면 트레이를 비우고 첫 포켓부터 다시 담는다.
    """
    if feeder is None:
        for i in range(cfg.PART_COUNT):
            yield from pick_and_place(cell, cfg.TRAY_POCKET_NAMES[i])
            log(f"데모 {i + 1}/{cfg.PART_COUNT}: {cell.last_result}")
        yield from cell.move_to(cell.ik.compute_forward_kinematics("suction_tcp", np.radians(cfg.HOME_DEG))[0], 1.5)
        log("데모 끝")
        return
    pocket, done = 0, 0
    while True:
        if pocket == len(cfg.TRAY_POCKET_NAMES):
            feeder.empty_tray()                                   # = AMR 이 실어 가고 빈 트레이로 돌아온 셈
            pocket = 0
        yield from pick_and_place(cell, cfg.TRAY_POCKET_NAMES[pocket])
        if cell.last_result == "보드 없음":                       # 아직 보드가 안 왔다 -> 다시 기다린다
            continue
        done += 1
        log(f"데모 {done}: {cell.last_result}")
        if cell.last_result.startswith(("성공", "실패")):          # 포켓에 놓았다 (실패 = 놓았지만 자리가 어긋남)
            pocket += 1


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
def publish_camera_stream(camera):
    """⑤ 검사 카메라 영상을 ROS 로 내보낸다 (OmniGraph ROS2CameraHelper, 약 10 Hz)"""
    import omni.graph.core as og

    graph_path = f"{cfg.CELL_PRIM}/ROS_inspection_camera_stream"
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
                ("image.inputs:topicName", cfg.TOPIC_CAMERA_STREAM.lstrip("/")),
                ("image.inputs:frameId", cfg.IMAGE_FRAME_ID),
                ("image.inputs:frameSkipCount", cfg.CAMERA_STREAM_SKIP),
            ],
        },
    )


class TeamLink:
    """팀 규약 중 Isaac 쪽 (cell_manager 가 부르는 서비스 / 액션, 셀이 내보내는 토픽)

    ③ /sim/spawn_one   (srv SpawnPcb)    벨트 시작 쪽에 PCB 한 장. 벨트에 보드가 있으면 거절 (한 장씩)
    ④ /conveyor/run    (std_msgs/Bool)   벨트 켜기 / 끄기 (검사 박스에서 찍는 동안은 잠깐 섰다가 이 상태로 돌아간다)
    ⑤ /inspection/camera/image_raw       검사 카메라 영상 (publish_camera_stream)
    ⑥ /inspection/snapshot (PcbImage)    보드가 검사 박스 가운데에서 찍힐 때 한 장
    ⑧ /conveyor/at_work  (std_msgs/Int32) 보드가 스토퍼(팔이 집는 자리)에 오면 그 pcb_id 를 한 번
    ⑨ /robot/sort      (action SortPcb)  그 pcb_id 보드를 집어 tray_id(0 ~ 3 이 아니면 label) 트레이에 담는다 (한 번에 하나)
    ⑭ /sim/ground_truth (PcbResult)      소환한 PCB 의 정답 라벨
    ⑦ /vision/result   (PcbResult)       --vision 모드(cell_manager 없이 비전과 바로 시험)에서만 받아 이 판정대로 담는다
    pcb_id 는 Isaac 이 소환할 때 1 부터 붙인다 (0 = 없음).

    ROS 콜백은 따로 도는 스레드(MultiThreadedExecutor)에서 받고, 씬을 바꾸는 일(보드 놓기, 벨트, 팔)은
    메인 루프가 한 프레임에 한 번 부르는 step() 에서 한다 (USD / 물리는 메인 스레드에서만 만진다).
    """

    def __init__(self, stage, boards_by_label, rng, labels, vision=False):
        import threading

        if str(cfg.PCB_INTERFACES_PY) not in sys.path:
            sys.path.insert(0, str(cfg.PCB_INTERFACES_PY))
        import rclpy
        from rclpy.action import ActionServer, CancelResponse, GoalResponse
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import Bool, Int32
        from pcb_interfaces.action import SortPcb
        from pcb_interfaces.msg import PcbImage, PcbResult
        from pcb_interfaces.srv import SpawnPcb

        self._threading, self._rclpy = threading, rclpy
        self._Int32, self._PcbImage, self._PcbResult, self._SortPcb = Int32, PcbImage, PcbResult, SortPcb
        self._GoalResponse = GoalResponse
        self.stage, self.boards_by_label, self.rng = stage, boards_by_label, rng
        self.feeder = BoardFeeder(stage, None, labels)        # 보드 놓기 / 트레이 비우기에 쓴다 (labels: 보드 경로 -> 이름표)
        self.lock = threading.Lock()
        self.next_pcb_id = 1                                  # 소환할 때 붙일 pcb_id (Stop -> Play 해도 이어서 센다)
        self.reset()

        if not rclpy.ok():
            rclpy.init()
        node = self.node = rclpy.create_node("isaac_cell")
        group = ReentrantCallbackGroup()
        # ⑥ 사진: 팀 약속 RELIABLE + TRANSIENT_LOCAL, depth 1 (웹 rosbridge 가 이렇게 구독한다. VOLATILE 이면 웹과 연결되지 않는다)
        snapshot_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                  durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_snapshot = node.create_publisher(PcbImage, cfg.TOPIC_SNAPSHOT, snapshot_qos)
        # ⑧ ⑭: 기본 (RELIABLE + VOLATILE, depth 10)
        self.pub_at_work = node.create_publisher(Int32, cfg.TOPIC_AT_WORK, 10)
        self.pub_truth = node.create_publisher(PcbResult, cfg.TOPIC_GROUND_TRUTH, 10)
        node.create_subscription(Bool, cfg.TOPIC_CONVEYOR_RUN, self._on_conveyor, 10, callback_group=group)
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
            self.at_work_sent = set()             # at_work 를 이미 보낸 보드
            self.spawn_queue = []                 # 메인 루프가 처리할 소환 요청
            self.conveyor_cmd = None              # 아직 적용하지 않은 /conveyor/run
            self.sort_job = None
            self.tray_fill = {kind: 0 for kind in cfg.TRAYS}
            self.snapshots, self.last_snapshot = 0, None
            self.vision_results = {}              # pcb_id -> (label, confidence)  (/vision/result 로 받은 판정)
            self.auto_feed = False                # True (--vision): 벨트가 비면 step() 이 다음 PCB 를 놓는다
        if job is not None:
            self._finish_sort(job, False, "시뮬레이션이 처음 상태로 돌아가 분류를 멈췄습니다")
        self.feeder.reset()

    def attach(self, cell):
        """새 PicowCell 에 연결 (처음, 그리고 Stop -> Play 때마다)"""
        cell.on_inspected = self.on_inspected
        publish_camera_stream(cell.inspect_camera)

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
        with self.lock:
            self.conveyor_cmd = bool(msg.data)

    # ---------- ③ 소환 (+ ⑭ 정답) ----------
    def _on_spawn(self, request, response):
        job = {"request": request, "response": response, "done": self._threading.Event()}
        with self.lock:
            self.spawn_queue.append(job)
        if not job["done"].wait(10.0):
            response.success, response.pcb_id = False, 0
            log("소환 요청: Isaac 이 10 초 안에 처리하지 못했습니다 (시뮬레이션이 멈춰 있나요?)")
        return response

    def _spawn_board(self, cell):
        """벨트가 비어 있으면 무작위 PCB 한 장을 놓고 pcb_id 를 붙인다 -> (pcb_id 또는 None, 설명)

        종류: 정상 확률 FEED_NORMAL_RATIO, 나머지는 불량 3 종(파손 / 누락 / 조립 불량) 중 하나. 정답은 ⑭ 로 알린다
        """
        if self.feeder.boards_on_belt():                       # 한 장씩: 앞 PCB 를 집은 뒤에만
            on_belt = [i for p, i in self.board_ids.items() if p in self._paths_on_belt()]
            return None, f"벨트에 보드가 있습니다 (pcb_id {on_belt or '?'}). 앞 PCB 를 집은 뒤 소환하세요"
        label = 0 if self.rng.random() < cfg.FEED_NORMAL_RATIO else self.rng.choice(
            [lb for lb in cfg.LABEL_TO_TRAY if lb != 0])
        name, usd_file = self.rng.choice(self.boards_by_label[label])
        pcb_id = self.next_pcb_id
        self.next_pcb_id += 1
        path = self.feeder.spawn((name, usd_file), f"pcb_{pcb_id}", x=cfg.TEAM_SPAWN_X)   # 검사 박스 입구 바로 앞
        self.board_ids[path], self.board_truth[path] = pcb_id, label
        truth = self._PcbResult()
        truth.pcb_id, truth.label, truth.confidence = pcb_id, label, 1.0
        self.pub_truth.publish(truth)
        return pcb_id, f"pcb_id {pcb_id}: {name} (정답 label {label} {cfg.TRAY_NAMES_KO[cfg.LABEL_TO_TRAY[label]]})"

    def _do_spawn(self, job, cell):
        """③ /sim/spawn_one 요청 처리 (요청은 비어 있다. 응답: success, pcb_id)"""
        pcb_id, message = self._spawn_board(cell)
        res = job["response"]
        res.success, res.pcb_id = pcb_id is not None, int(pcb_id or 0)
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
        img = msg.image
        self._stamp(img.header, float(result.get("sim_time", 0.0)))
        img.header.frame_id = cfg.IMAGE_FRAME_ID
        img.height, img.width = int(image.shape[0]), int(image.shape[1])
        img.encoding, img.is_bigendian, img.step = "rgb8", 0, int(image.shape[1]) * 3
        img.data = np.ascontiguousarray(image, dtype=np.uint8).tobytes()
        self.pub_snapshot.publish(msg)
        self.snapshots += 1
        self.last_snapshot = msg
        log(f"사진 보냄 #{self.snapshots}: pcb_id {msg.pcb_id} ({board.split('/')[-1]}) -> {cfg.TOPIC_SNAPSHOT}")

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
        for _ in range(int(30.0 / PHYSICS_DT)):              # 스토퍼에 올 때까지 최대 30 초
            if find_board_at_stopper(cell.stage) == path:
                break
            yield
        else:
            return self._finish_sort(job, False, f"pcb_id {pcb_id} 가 30 초 안에 스토퍼에 오지 않았습니다")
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
                    verdict = self.vision_results.pop(pcb_id, None)
                if verdict is not None:
                    break
                if frames % int(5.0 / PHYSICS_DT) == 0:
                    log(f"pcb_id {pcb_id} 판정을 기다리는 중: {cfg.TOPIC_VISION_RESULT} (PcbResult, label 0 ~ 3)")
                frames += 1
                yield
            label, confidence = verdict
            ok, message = yield from self._place(cell, board, label)
            done += 1
            matched += int(label == truth)
            log(f"비전 분류 {done}: pcb_id {pcb_id} 판정 {label} (confidence {confidence:.2f}), 정답 {truth} "
                f"{'일치' if label == truth else '불일치'} -> {'성공' if ok else '실패'} {message}  [판정 일치 {matched}/{done}]")

    # ---------- 메인 루프 ----------
    def step(self, cell):
        """한 프레임에 한 번 (Play 중일 때): 받아 둔 명령을 씬에 적용한다"""
        with self.lock:
            cmd, self.conveyor_cmd = self.conveyor_cmd, None
            spawns, self.spawn_queue = self.spawn_queue, []
            job = self.sort_job
        if cmd is not None:
            cell.command_belt(cfg.BELT_SPEED if cmd else 0.0)
            log(f"벨트 {'켬' if cmd else '끔'} ({cfg.TOPIC_CONVEYOR_RUN})")
        for spawn in spawns:
            self._do_spawn(spawn, cell)
            spawn["done"].set()
        if self.auto_feed and not self.feeder.boards_on_belt():   # --vision: 앞 PCB 가 벨트에서 들리면 바로 다음 PCB
            pcb_id, message = self._spawn_board(cell)
            log(f"공급: {message}")
        board = find_board_at_stopper(cell.stage)               # ⑧ 스토퍼 도착
        if board and board not in self.at_work_sent:
            self.at_work_sent.add(board)
            pcb_id = self.board_ids.get(board, -1)
            self.pub_at_work.publish(self._Int32(data=pcb_id))
            log(f"스토퍼 도착: pcb_id {pcb_id} ({board.split('/')[-1]}) -> {cfg.TOPIC_AT_WORK}")
        if job is not None:                                     # ⑨ 분류 진행
            if job["task"] is None:
                job["task"] = self._sort_task(cell, job)
            try:
                next(job["task"])
                job["stage"] = cell.sort_stage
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
#   --pcb mixed: 보드마다 무작위로 정상(FEED_NORMAL_RATIO) 또는 불량 14 종 중 하나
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
        boards_by_label = {label: [pcb_board(kind, f) for f in cfg.pcb_step_files(kind)]
                           for label, kind in cfg.LABEL_TO_TRAY.items()}
        team = TeamLink(stage, boards_by_label, rng, pcb_labels, vision=args.vision)
        log("팀 규약 통신 켬: " + ", ".join([cfg.SRV_SPAWN, cfg.TOPIC_CONVEYOR_RUN, cfg.TOPIC_CAMERA_STREAM,
                                            cfg.TOPIC_SNAPSHOT, cfg.TOPIC_AT_WORK, cfg.ACTION_SORT, cfg.TOPIC_GROUND_TRUTH]))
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
    if team:
        team.attach(c)
    if args.team:
        c.command_belt(cfg.BELT_SPEED if args.belt_on else 0.0)   # 팀 규약 모드: 벨트는 /conveyor/run 대로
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
while simulation_app.is_running():
    world.step(render=True)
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
        except RuntimeError as e:
            log(str(e))
            task = None
    if args.quit_when_inspected and part_prims and len(cell.inspection_results) >= len(part_prims):
        log(f"보드 {len(part_prims)} 개를 모두 찍었습니다. 종료합니다")
        break

if team:
    team.shutdown()
simulation_app.close()
