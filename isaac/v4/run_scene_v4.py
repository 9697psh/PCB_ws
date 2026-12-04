"""[PCB 공장 v4] 미니 SMT 셀 실행 (씬: scenes/pcb_factory_v4.usd)

(2026-12-01 에 다시 썼다. 그 전에는 run_scene.py 를 v4 값으로 돌리는 껍데기였다: backup/v4_line_20261201/)

실행 (새 터미널, ros_set 하지 말 것):
    source ~/pcb_ws/isaac/isaac_env.sh
    cd ~/pcb_ws/isaac/v4
    isaac_python run_scene_v4.py                       # 패널 한 장을 흘린다 (로봇 없이: 유닛과 프레임은 제자리로 옮겨 놓은 것으로 처리)
    isaac_python run_scene_v4.py --panels 3            # 패널 3 장
    isaac_python run_scene_v4.py --panels 0            # 패널 없이 씬만 (AMR 주행 시험용. --team 도 같은 뜻)
옵션:
    --headless          화면 없이.  --no-viewport 를 같이 주면 뷰포트를 안 그려 조금 빨라진다
    --no-ros            ROS2 bridge 를 켜지 않는다 (AMR 의 ROS 그래프가 안 돈다. 라인만 볼 때)
    --no-aoi-camera     AOI 카메라를 만들지 않는다 (사진이 안 남는다. 빨리 돌릴 때)
    --save-images DIR   AOI 사진을 DIR 에 저장 (기본: captures/)
    --quit-when-done    패널을 모두 처리하면 종료
    --report FILE       끝날 때 측정값을 JSON 으로 저장

지금 되는 것: 02 ~ 05 (패널 생성, AOI 정지 / 촬영 / 판정 연결, 셔틀 인계, 커팅 박스, 픽업 스테이션 고정과 탭 분리)
아직 없는 것: 로봇 A / B 의 동작 (06 ~ 13), AMR 도킹 / 잠금 / 반출 (14). 그래서 유닛과 프레임은 순간 이동으로 제자리에 놓는다:
    OK -> 중앙 테이블 OK 버퍼,  NG / REPAIR -> AMR 위 트레이 (가까운 줄부터),  프레임 -> 스크랩함
"""

import argparse
import json
import os
import sys
import time
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true")
parser.add_argument("--no-viewport", action="store_true")
parser.add_argument("--no-ros", action="store_true")
parser.add_argument("--no-aoi-camera", action="store_true")
parser.add_argument("--no-robot", action="store_true", help="로봇을 움직이지 않고 유닛을 순간 이동으로 놓는다 (라인만 볼 때)")
parser.add_argument("--no-robot-b", action="store_true", help="로봇 B 는 세워 둔다 (로봇 A 의 분류만 볼 때)")
parser.add_argument("--no-amr-depart", action="store_true", help="AMR 반출(14)을 요청하지 않는다")
parser.add_argument("--no-ssm", action="store_true", help="거리 감시 동시 작업을 끄고 예전처럼 AMR 블록을 한 팔씩 쓴다 (비교용)")
parser.add_argument("--record", type=str, default="", help="고정 카메라 영상을 mp4 로 녹화한다 (화면 없이도 된다). 예: --record ~/Videos/cell.mp4")
parser.add_argument("--record-cam", type=str, default="-8.55,2.95,3.0,-8.55,5.85,0.55",
                    help="녹화 카메라: 눈 x,y,z, 보는 곳 x,y,z (월드 m). 기본 = 셀 남쪽 위에서 북쪽 (컨베이어, 두 로봇, AMR 이 같이 보인다)")
parser.add_argument("--record-focal", type=float, default=18.15, help="녹화 카메라 초점 거리 (mm, 가로 센서 20.955 mm)")
parser.add_argument("--record-res", type=str, default="1280x720", help="녹화 해상도")
parser.add_argument("--record-start", type=float, default=0.0, help="이 시뮬레이션 초부터 녹화 (그 전에는 녹화 렌더를 하지 않는다)")
parser.add_argument("--record-fps", type=int, default=30, help="녹화 fps (시뮬레이션 시간 기준. 60 / fps 스텝마다 한 장)")
parser.add_argument("--record-max", type=float, default=0.0, help="녹화를 이 시뮬레이션 초에서 끝내고 Isaac 을 닫는다 (0 = 제한 없음)")
parser.add_argument("--record-until-return", action="store_true", help="AMR 이 반출에서 돌아와 리프트를 올린 뒤 5 초 지나면 녹화를 끝내고 Isaac 을 닫는다")
parser.add_argument("--lift-manual", action="store_true", help="화면에 가위 리프트 조작 창 (Lowest / Work / Top 버튼, 높이 0 ~ 900 mm 슬라이더). 패널 없이 보려면 --panels 0 과 같이. 작업 높이가 아닐 때는 로봇이 AMR 에 들어가지 못한다")
parser.add_argument("--wait-amr", action="store_true", help="순회 노드(nav/amr_trip_test.py --serve --amr ...)가 준비됐다고 알릴 때까지 패널을 넣지 않고 AMR 도 떠나지 않는다 (순회 노드를 나중에 켤 때)")
parser.add_argument("--team", action="store_true", help="패널 없이 씬만 (예전 명령과 맞추려고 둔 이름. --panels 0 과 같다)")
parser.add_argument("--panels", type=int, default=None, help="스스로 흘릴 패널 수 (기본 1. --ros 면 기본 0: 패널은 S11 로 받는다)")
parser.add_argument("--ros", action="store_true", help="팀 약속 SMT 인터페이스 v1 대로 상태 / 사건을 내고 명령을 받는다 (smt_ros/smt_ros_bridge.py)")
parser.add_argument("--minor", action="store_true", help="이름에 Minor 가 든 보드(작은 불량)도 무작위 패널에 쓴다. 기본은 쓰지 않는다 (2026-12-01 통합 테스트: Minor 는 스폰하지 않는다)")
parser.add_argument("--self-disposition", action="store_true", help="--ros 에서 시스템 모니터 없이 시험할 때: 처분을 S7 대신 정답으로 정한다")
parser.add_argument("--units", type=str, default="random", help="패널의 유닛 구성: random (기본, 2026-12-02 밤부터) | demo (늘 같은 데모 패널) | 0,2,0,0,1,0 (유닛 0 ~ 5 의 label)")
parser.add_argument("--save-images", type=str, default="", help="AOI 사진 + 정답(.json) + 깊이(.npy) 를 이 폴더에")
parser.add_argument("--no-depth", action="store_true", help="깊이를 읽지 않는다 (--save-images 와 같이 쓸 때 .npy 를 안 남긴다)")
parser.add_argument("--random", action="store_true", help="(예전 이름) --units random 과 같다. 지금은 기본이 random")
parser.add_argument("--mix", type=str, default="2,1,1", help="무작위 패널: 정상, 수리 가능, 폐기 유닛이 나올 비율 (기본 1,1,1 = 1/3 씩). 처분을 고른 뒤 그 처분의 보드를 고르게 고른다")
parser.add_argument("--defect-rate", type=float, default=None, help="(예전 방식) 유닛 하나가 불량일 확률. 주면 --mix 대신 정상 1 - 값, 수리 / 폐기는 반씩")
parser.add_argument("--seed", type=int, default=None, help="무작위 패널 / 미리 채우는 보드의 난수 씨앗 (같은 값이면 같은 순서). 안 주면 정해서 로그에 남긴다")
parser.add_argument("--prefill", type=str, default=None,
                    help="v4: AMR 두 대를 미리 채운다: AMR 1 수리 보드 장수 (0 ~ 24),AMR 2 조립된 Tripler 개수 (0 ~ 8). 기본 cell_config_v4.AMR_PREFILL_V4 = 24,8 (가득 -> 시작하자마자 떠난다)")
parser.add_argument("--amrs", type=str, default="amr1,amr2", help="반출을 요청할 AMR (기본 둘 다). 예: --amrs amr2")
parser.add_argument("--quit-after-trips", type=int, default=0, help="AMR 마다 이 만큼 반출하고 돌아와 도킹하면 끝낸다 (0 = 끝내지 않는다). AMR 시험용")

parser.add_argument("--aoi-only", action="store_true", help="AOI 촬영만 하고 패널을 치운 뒤 다음 패널 (학습 사진을 빨리 모을 때. 로봇 없음)")
parser.add_argument("--quit-when-done", action="store_true")
parser.add_argument("--perf-tag", type=str, default="", help="끝날 때 docs/perf/<이름>.json 과 PERF_LOG.md 에 속도 기록을 남긴다")
parser.add_argument("--perf-note", type=str, default="", help="PERF_LOG.md 한 줄 메모")
parser.add_argument("--belt-speed", type=float, default=None, help="레일 벨트 최고 속도 m/s (시험용. 기본 smt_line.BELT_SPEED)")
parser.add_argument("--report", type=str, default="")
parser.add_argument("--render-every", type=int, default=None, help="렌더링을 이 스텝마다 한 번만 (기본: 헤드리스 30, 화면 1. 물리는 매 스텝. 녹화 / 카메라 판독 스텝은 늘 렌더). 2026-12-04 시험: 30 초 시뮬레이션 실제 96.9 -> 28.6 초")
parser.add_argument("--snaps", type=str, default="", help="장면 사진 목록 JSON: [{name, t, eye:[x,y,z], target:[x,y,z], focal?, res?}] -> docs/media/<name>.png (시뮬레이션 t 초에)")
parser.add_argument("--no-scara-b", action="store_true", help="스카라 B 를 움직이지 않는다 (스카라 A 만 볼 때. 보드는 벨트 끝으로 간다)")
parser.add_argument("--no-camera", action="store_true", help="스카라 A / B 가 카메라 대신 실제 자세 (+잡음) 를 쓴다")
parser.add_argument("--sim-limit", type=float, default=0.0, help="시뮬레이션 이 초가 지나면 끝낸다 (짧은 단위 시험용, 0 = 제한 없음)")
args, _unknown = parser.parse_known_args()
if _unknown:                                                    # 7 차: "-ros" (대시 하나) 같은 오타가 조용히 무시되어 팀 연동 없이 패널을 스스로 흘린 적이 있다
    parser.error(f"모르는 옵션: {' '.join(_unknown)} (옵션은 대시 두 개: --ros, --panels 3 ...)")
if args.panels is None:
    args.panels = 0 if (args.ros or args.team) else 1
if args.team:
    args.panels = 0
if args.ros and args.no_ros:
    parser.error("--ros 와 --no-ros 를 같이 쓸 수 없습니다")
if args.aoi_only:
    args.no_robot = True
# v4 3 차 (2026-12-03 밤): 로봇 = 스카라 A (레일), 스카라 B, 로봇 B (M0609). --no-robot 이면 예전처럼 순간 이동

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.headless,
                                "disable_viewport_updates": bool(args.headless and args.no_viewport)})

from isaacsim.core.utils.extensions import enable_extension

if not args.no_ros:
    enable_extension("isaacsim.ros2.bridge")                     # AMR 의 ROS 그래프 (/cmd_vel, /chassis/odom, 라이다 ...)
    simulation_app.update()

import traceback

import numpy as np
import omni.usd
from pxr import Gf
from isaacsim.core.api import World
from isaacsim.core.prims import SingleRigidPrim
from isaacsim.core.utils.stage import is_stage_loading, open_stage

import cell_config_v4 as cfg

sys.path.insert(0, str(Path(__file__).resolve().parent / "smt_ros"))     # 팀 약속 파일 (smt_contract.py) 과 연결 층
import smt_amr
import smt_line
import smt_robot
import smt_zone

smt, smt_d = cfg.smt, cfg.smt_d
PHYSICS_DT = 1.0 / 60.0
MM = 0.001


_LOG_NOW = {"f": None}


def log(msg):
    t = _LOG_NOW["f"]() if _LOG_NOW["f"] else None
    print(f"[smt_cell]" + (f" t={t:6.1f}" if t is not None else "") + f" {msg}", flush=True)


if not cfg.SCENE_USD.is_file():
    log(f"씬 파일이 없습니다: {cfg.SCENE_USD}  (isaac_python build_scene_v4.py 를 먼저 실행)")
    simulation_app.close()
    sys.exit(1)
open_stage(str(cfg.SCENE_USD))
simulation_app.update()
while is_stage_loading():
    simulation_app.update()
world = World(stage_units_in_meters=1.0, physics_dt=PHYSICS_DT, rendering_dt=PHYSICS_DT)
world.reset()
stage = omni.usd.get_context().get_stage()
save_dir = Path(args.save_images) if args.save_images else cfg.CELL_DIR / "captures"
# AOI 카메라의 초점 거리는 설정값을 따른다 (씬을 다시 만들지 않아도 사진 배율이 맞게)
stage.GetPrimAtPath(cfg.AOI_CAMERA_PRIM).GetAttribute("focalLength").Set(cfg.AOI_CAMERA_FOCAL)
if args.belt_speed:
    smt_line.BELT_SPEED = args.belt_speed
import smt_perf  # noqa: E402

line = smt_line.SmtLine(world, save_dir=save_dir, camera=not args.no_aoi_camera, depth=(bool(args.save_images) or args.ros) and not args.no_depth)

# --random: 보드 목록 (assets/pcb/<종류>/*.usd). incline 은 보드가 아니라 보드 위 부품이 기울어진 것이라 패널에도 쓴다 (라벨 3)
if args.seed is None:
    args.seed = int(np.random.SeedSequence().entropy % (2 ** 31))
rng = np.random.default_rng(args.seed)
BOARDS = {}
for usd in sorted(cfg.PCB_USD_DIR.glob("*/*.usd")):
    if usd.stem.endswith("_raw") or ("minor" in usd.stem.lower() and not args.minor):
        continue
    label = next((lab for prefix, lab in smt_d.LABEL_OF_BOARD_PREFIX.items() if usd.stem.startswith(prefix)), None)
    if label is not None:
        BOARDS.setdefault(label, []).append(usd.stem)


# 처분별 보드 (라벨 0 -> OK, 1 -> NG, 2 / 3 -> REPAIR)
BOARDS_OF = {}
for _lab, _names in BOARDS.items():
    BOARDS_OF.setdefault(smt_d.DISPOSITION_OF_LABEL[_lab], []).extend(_names)
if args.defect_rate is not None:
    MIX = {"OK": 1.0 - args.defect_rate, "REPAIR": args.defect_rate / 2, "NG": args.defect_rate / 2}
else:
    _w = [float(v) for v in args.mix.split(",")]
    if len(_w) != 3 or min(_w) < 0 or sum(_w) <= 0:
        raise SystemExit(f"--mix 는 정상,수리,폐기 비율 3 개입니다: {args.mix}")
    MIX = dict(zip(("OK", "REPAIR", "NG"), _w))
MIX = {k: v for k, v in MIX.items() if v > 0 and BOARDS_OF.get(k)}
_total = sum(MIX.values())
MIX = {k: v / _total for k, v in MIX.items()}


def random_units():
    """유닛 번호 -> 보드 이름. 유닛마다 처분을 --mix 비율로 고르고, 그 처분의 보드 가운데 하나를 고르게 고른다"""
    kinds = list(MIX)
    return {i: str(rng.choice(BOARDS_OF[str(rng.choice(kinds, p=[MIX[k] for k in kinds]))])) for i in range(6)}


FRAMES = line.frames
_LOG_NOW["f"] = lambda: line.now
smt_perf.NOW["f"] = lambda: line.now
import smt_bus  # noqa: E402
smt_bus.set_clock(lambda: line.now)
log(f"씬 실행: {cfg.SCENE_USD.name} (ROS {'off' if args.no_ros else 'on'}, 팀 연동 {'on (S11 / S7 기다림)' if args.ros else 'off'}, 스스로 흘릴 패널 {args.panels} 장, "
    f"{'로봇 동작 없음: 유닛은 순간 이동으로 놓는다' if args.no_robot else '로봇 A 가 분류한다' + ('' if args.no_robot_b else ', 로봇 B 가 Tripler 에 조립한다')})")


# ============================================================
# 포켓 점유 (로봇 A 와 순간 이동 방식이 같이 쓴다) + 순간 이동 방식 (--no-robot)
# ============================================================
book = smt_robot.PocketBook(stage, FRAMES)


class Placer:
    """--no-robot: OK -> OK 버퍼, NG / REPAIR -> AMR 트레이, 프레임 -> 스크랩함 으로 순간 이동"""

    def __init__(self):
        self.bodies = {}
        self.chute = []                                            # 4 차: 내리막에 놓은 정상 유닛
        self.chute_n = 0

    def place_unit(self, prim_path, disposition, board_id):
        if disposition == "OK":                                    # 4 차: 정상 유닛은 내리막 위쪽에 내려놓는다 (미끄러져 컨베이어에 무작위로)
            x, y, z = cfg.smt_world(smt.CHUTE_DROP_X, smt.Y_LINE + rng_chute.uniform(-22.0, 22.0), smt.CHUTE["z"][0])
            self.chute_n += 1
            h = np.radians(90.0 + rng_chute.uniform(-25, 25)) / 2.0
            self._teleport(prim_path, (x, y, z + 0.008), np.array([np.cos(h), 0.0, 0.0, np.sin(h)]))
            self.chute.append(prim_path)
            return "chute", ""
        seat = book.free_seat(disposition)
        if seat is None:
            return None, None
        tray, asset, slot, pocket = seat
        pos, yaw = book.seat(tray, asset, pocket)
        book.fill(tray, pocket, board_id, prim_path)
        h = np.radians(yaw) / 2.0                                  # 포켓 방향으로 (v4: 정상 트레이는 90 deg 돌아 있다)
        self._teleport(prim_path, (pos[0], pos[1], pos[2] + 0.004), np.array([np.cos(h), 0.0, 0.0, np.sin(h)]))   # 포켓 위 4 mm 에서 떨어뜨린다
        return tray, pocket

    def _teleport(self, prim_path, pos, quat=None):
        body = self.bodies.get(prim_path)
        if body is None:
            body = SingleRigidPrim(prim_path, name="placed_" + prim_path.split("/")[-1])
            body.initialize()
            self.bodies[prim_path] = body
        body.set_world_pose(position=np.array(pos), orientation=np.array([1.0, 0.0, 0.0, 0.0]) if quat is None else quat)
        body.set_linear_velocity(np.zeros(3))
        body.set_angular_velocity(np.zeros(3))

    def scrap_frame(self, prim_path, index, attached=()):
        """프레임 (+ 붙어 있는 NG 유닛) 을 스크랩함에. 2 번 (2026-12-03 밤): NG 유닛은 탭을 자르지 않아 프레임째 버린다 -> 같은 거리만큼 같이 옮긴다
        (스카라 A 가 할 일 (3 번) 을 순간 이동으로 대신한다)"""
        x, y, z = cfg.smt_world(*smt.PLACEMENTS["scrap_bin"][1:4])
        top = z + smt_d.SCRAP_BIN[2] * MM                          # 스크랩함 윗면 (v4: 785 mm 높이 통)
        target = np.array((x, y, z + 0.03 + 0.012 * index))      # 통 바닥 위에 눕혀 쌓는다
        here, _ = smt_robot.pose_of(stage, prim_path)
        for unit in attached:
            upos, _ = smt_robot.pose_of(stage, unit)
            self._teleport(unit, tuple(target + (upos - here)))
        self._teleport(prim_path, tuple(target))
        return top


rng_chute = np.random.default_rng(7)
if args.no_robot:                                                  # 4 차: 로봇 없이도 컨베이어는 멈추지 않고 돈다 (0.12 m/s)
    stage.GetPrimAtPath(f"{cfg.SMT_PRIM}/conveyor").GetAttribute("physxSurfaceVelocity:surfaceVelocity").Set(Gf.Vec3f(smt.CONVEYOR_SPEED, 0, 0))
placer = Placer()


def panel_units():
    """다음 패널의 유닛 번호 -> 보드 이름 (--units). None 이면 데모 패널"""
    if args.units == "random" or (args.units == "demo" and args.random):
        return random_units()
    if args.units == "demo":
        return None
    labels = [int(v) for v in args.units.split(",")]
    if len(labels) != 6 or any(lab not in BOARDS or not BOARDS[lab] for lab in labels):
        raise SystemExit(f"--units 는 demo, random, 또는 label 6 개 (0 ~ 3) 입니다: {args.units}")
    return {i: str(rng.choice(BOARDS[lab])) for i, lab in enumerate(labels)}


panel_units()                                                    # 잘못 적었으면 시작할 때 알린다
log("패널에 쓰는 보드: " + ", ".join(f"label {lab}: {len(names)} 종" for lab, names in sorted(BOARDS.items())) + ("" if args.minor else " (Minor 는 뺐다)"))
if args.units == "random" or args.random:
    log(f"패널 유닛: 무작위 (정상 {MIX.get('OK', 0):.0%} / 수리 {MIX.get('REPAIR', 0):.0%} / 폐기 {MIX.get('NG', 0):.0%}, 씨앗 {args.seed}. 같은 순서로 다시: --seed {args.seed})")
else:
    log(f"패널 유닛: {args.units} (무작위 아님)")
report = {"panels": [], "placed": [], "robot_a": [], "robot_b": []}
robot_task, robot_b_task = None, None
# 공유 구역: OK 버퍼는 한 팔씩. AMR 트레이 블록은 두 팔이 함께 쓰고 거리 감시(SpeedSeparation)가 속도를 정한다 (--no-ssm 이면 한 팔씩)
zones = smt_robot.Zones(shared=() if args.no_ssm else ("amr_block",))
ssm = None if args.no_ssm else smt_robot.SpeedSeparation(log=log, now=lambda: line.now)
zones.notify, zones.now = log, (lambda: line.now)               # 구역을 기다리기 시작할 때 / 들어갈 때 한 줄씩
tick = {"A": 0.0, "B": 0.0}                                      # 속도 비율을 쌓아 1 이 넘을 때마다 작업을 한 스텝 진행한다
together = {"t": 0.0}                                            # 두 팔이 AMR 블록에 함께 있었던 시간
b_status = {"waiting": None}
b_idle_since = None
products = {}                                                    # (AMR 슬롯, 포켓) -> 조립체 ID
# AMR 스테이션 (14): AMR 마다 출발 조건을 보고 순회 노드(nav/amr_trip_test.py --serve --amr <이름>)에 반출을 요청한다 (v4: 두 대)
unloader = smt_zone.ZoneUnloader(stage, book, log, FRAMES)       # 구역 하역: 문형 갠트리가 트레이째 바꾼다 (구역마다 따로 돈다)
stations = {}
for _n in cfg.AMR_NAMES:
    stations[_n] = smt_amr.AmrStation(stage, book, zones, log, products, ros=not args.no_ros, now=lambda: line.now, unit=_n)
    stations[_n].unloader = unloader
station = stations["amr1"]                                       # 예전 이름 (리프트 조작 창, 연결 층의 S2)
traffic = smt_amr.Traffic(stage, log, now=lambda: line.now, ros=not args.no_ros)
import smt_tray_lane  # noqa: E402

tray_lane = smt_tray_lane.TrayLane(stage, book, log, now=lambda: line.now)   # 8, 9 번: 정상 트레이가 다 차면 레인으로, 빈 트레이 공급
depart_amrs = [n for n in args.amrs.split(",") if n in stations]
# AMR 미리 채우기 (시연용, 2026-12-03): 뒷줄 (r1, 로봇 팔이 닿지 않는 줄) 은 가득, 앞줄 (r0) 은 로봇이 채울 자리만 남기고.
#   앞줄이 다 차면 AMR 이 떠난다 (smt_amr.auto_depart). 라인의 패널 번호와 로봇 B 의 조립체 번호는 미리 채운 것 다음부터
made_start = 0
try:
    _pf = [int(v) for v in args.prefill.split(",")] if args.prefill else [cfg.AMR_PREFILL_V4["amr1"], cfg.AMR_PREFILL_V4["amr2"]]
except ValueError:
    raise SystemExit(f"--prefill 는 AMR 1 수리 보드 장수,AMR 2 Tripler 개수 입니다: {args.prefill}")
_rows = [r for r in (("r0", _pf[0], 0), ("r1", 0, _pf[1])) if r[1] or r[2]]     # v4: 줄 r0 = AMR 1 (수리), r1 = AMR 2 (완제품)
if _rows:
    import smt_prefill

    report["prefill"] = dict(repair=[], product=[], rows=[])
    for _row, _nr, _np in _rows:
        pre = smt_prefill.prefill_amr(stage, book, FRAMES, products,
                                      repair_boards=lambda: str(rng.choice(BOARDS_OF["REPAIR"])),
                                      ok_boards=lambda: str(rng.choice(BOARDS_OF["OK"])), n_repair=_nr, n_product=_np,
                                      first_panel=line.next_id, row=_row, asm_start=made_start + 1)
        line.next_id = max(line.next_id, pre["next_panel"])
        made_start = max(made_start, pre["assemblies"])
        report["prefill"]["repair"] += pre["repair"]; report["prefill"]["product"] += pre["product"]; report["prefill"]["rows"].append(_row)
        cap = smt_prefill.capacity(FRAMES, _row)
        _rep_slots = ", ".join(sorted({r["slot"] for r in pre["repair"]}))
        _asm_text = ", ".join("asm-%d %s %s" % (q["assembly_id"], q["slot"], q["pocket"]) for q in pre["product"])
        log(f"{'AMR 2' if _row == 'r1' else 'AMR 1'} ({_row}) 미리 채움: 수리 보드 {len(pre['repair'])} 장 ({_rep_slots}), "
            f"조립된 Tripler {len(pre['product'])} 개 ({_asm_text}). 남은 자리: 수리 {cap[0] - len(pre['repair'])}, 완제품 {cap[1] - len(pre['product'])}")
    log(f"AMR 은 트레이가 다 차면 떠난다. 새 패널은 {line.next_id} 번, 새 조립체는 {made_start + 1} 번부터")
depart_enabled = not args.no_amr_depart and not args.no_ros
job_done_t = None
clearance = {"min": 9.9}                                        # 두 팔 겉면 사이의 가장 가까웠던 거리 (m)

# 팀 연결 층 (--ros): 상태 / 사건을 내고 S7, S11, S12, 긴급 정지를 받는다
bridge = None
status_a = {}
if args.ros:
    import smt_ros_bridge

    bridge = smt_ros_bridge.Bridge(line, station, book, zones, log, {"A": status_a, "B": b_status}, self_disposition=args.self_disposition)
    bridge.units_for_spawn = panel_units
    bridge.stations = stations                                   # v4: S2 에 AMR 마다 상태 (amrs 칸)를 같이 싣는다
    for _st in stations.values():
        _st.emit = bridge.emit
emit = bridge.emit if bridge else None
supplier = smt_zone.TriplerSupply(stage, b_status, log, FRAMES, emit=emit, now=lambda: line.now)   # Tripler 보충 (가상 작업자): 네스트가 비면 셀 옆 재고에서
scara_tasks = {}
_DBG_B = bool(os.environ.get("DBG_B"))
arm_b = None
_sa_ref = []
_sb_ref = []
transfer = conveyor = None
sb_status = {}
if not args.no_robot:                                            # v4 3 차: 스카라 A / B (smt_scara.py) + 로봇 B (10 번: AMR 2 조립판에 바로 꽂기)
    import smt_scara

    import smt_vision
    conveyor = smt_scara.Conveyor(stage, log)                    # 4 차: 멈추지 않는 벨트 (0.12 m/s) + 엔코더
    transfer = conveyor
    _sa = smt_scara.ScaraArm(stage, cfg.SCARA_A_PRIM, "scara_a", cfg.smt_world(smt.SCARA_A[0], smt.SCARA_A[1], smt.SCARA_A_BASE_Z),
                             rail=(smt.SCARA_A_RAIL[0] * MM, smt.SCARA_A_RAIL[1] * MM), log=log, keepout=[smt_scara.CUTBOX_KEEPOUT], dual=True)   # 5 차: 2 모듈
    sa_cam = None                                                # 5 차: 스카라 A 카메라는 뺐다 (픽업 지그의 공칭 자리를 쓴다)
    _sa_ref.append(_sa)
    scara_tasks["스카라 A"] = smt_scara.scara_a_task(_sa, line, book, log, report["robot_a"], zones, conveyor, cam=sa_cam, emit=emit, status=status_a)
    if not args.no_scara_b:
        import smt_scara_b
        sb_cam = None if args.no_camera else smt_vision.CamReader(stage, cfg.SB_CAMERA_PRIM, cfg.SB_CAM["res"], cfg.SB_CAM["focal"], cfg.CAM_APERTURE_MM, "conveyor", subframes=2)
        _sb = smt_scara_b.DualScara(stage, cfg.SCARA_B_PRIM, cfg.smt_world(smt.SCARA_B[0], smt.SCARA_B[1], smt.SCARA_B_BASE_Z), log=log)
        _sb_ref.append(_sb)
        scara_tasks["스카라 B"] = smt_scara_b.scara_b_task(_sb, conveyor, sb_cam, book, tray_lane, log, report.setdefault("scara_b", []), status=sb_status,
                                                          now=lambda: line.now)
    if not args.no_robot_b:
        arm_b = smt_robot.GripperArm(cfg.ROBOT_B_PRIM, "robot_b")
        scara_tasks["로봇 B"] = smt_robot.robot_b_task_v5(arm_b, book, tray_lane, log, report["robot_b"], zones, b_status, products, emit=emit, made_start=made_start)   # 4 차: 테이블 조립 지그
if False:
    robot_task = smt_robot.robot_a_task(arm_a, line, book, log, report["robot_a"], zones, emit=emit, status=status_a,
                                        gate=(lambda pid: line.disposed(pid)) if bridge else None)
    if not args.no_robot_b:
        arm_b = smt_robot.GripperArm(cfg.ROBOT_B_PRIM, "robot_b")
        robot_b_task = smt_robot.robot_b_task(arm_b, book, log, report["robot_b"], zones, b_status,
                                              ok_incoming=lambda: sum(line.unit_result(i)["disposition"] == "OK" for i in line.units_left()),
                                              products=products, emit=emit, made_start=made_start)
spawned, spawn_wait = 0, 0.0
ready_t, picks, watch = None, 0.0, None
done_t = None
robot_stopped, robot_b_stopped = False, False
wall0 = time.time()

# --lift-manual: 가위 리프트 조작 창 (2026-12-02 밤, 사용자 요청: 리프트만 직접 움직여 보기). 창 글자는 영어 (Kit 기본 글꼴이 한글을 못 그릴 수 있다)
lift_ui = None
if args.lift_manual:
    if args.headless:
        log("--lift-manual 은 화면이 있어야 한다 (--headless 에서는 창을 띄우지 않는다)")
    else:
        import omni.ui as ui

        lift_ui = {"req": None, "held": False, "t": 0.0}
        _range_mm, _work_mm = cfg.LIFT_RANGE * 1000, cfg.LIFT_DOWN * 1000
        lift_win = ui.Window("AMR scissor lift", width=400, height=210)
        with lift_win.frame:
            with ui.VStack(spacing=6, height=0):
                ui.Label(f"height from lowest: 0 = lowest (block bottom 0.14 m), {_work_mm:.0f} = work (0.23 m), {_range_mm:.0f} = top (1.04 m)", word_wrap=True)
                with ui.HStack(height=32, spacing=6):
                    ui.Button("Lowest", clicked_fn=lambda: lift_ui.__setitem__("req", 0.0))
                    ui.Button(f"Work ({_work_mm:.0f})", clicked_fn=lambda: lift_ui.__setitem__("req", cfg.LIFT_DOWN))
                    ui.Button(f"Top ({_range_mm:.0f})", clicked_fn=lambda: lift_ui.__setitem__("req", cfg.LIFT_RANGE))
                ui.Label("height (mm), release the slider to move")
                lift_slider = ui.FloatSlider(min=0.0, max=_range_mm, height=24)
                lift_slider.model.set_value(_work_mm)
                lift_slider.model.add_end_edit_fn(lambda m: lift_ui.__setitem__("req", m.get_value_as_float() / 1000.0))
                lift_status = ui.Label("")
        log(f"리프트 조작 창을 띄웠다 (Lowest / Work / Top, 높이 0 ~ {_range_mm:.0f} mm 슬라이더). 작업 높이가 아닐 때는 AMR 블록 구역을 잡아 로봇이 들어가지 못한다")

# --record: 고정 카메라 화면을 ffmpeg 로 바로 mp4 에 (2026-12-03, 사용자 요청: 시스템 모니터와 함께 찍을 전경 영상)
recorder = None
if args.record:
    import subprocess
    from isaacsim.sensors.camera import Camera
    from pxr import Gf as _Gf, UsdGeom as _UsdGeom

    _v = [float(v) for v in args.record_cam.split(",")]
    _w, _h = [int(v) for v in args.record_res.lower().split("x")]
    _cam = _UsdGeom.Camera.Define(stage, "/World/RecordCam")
    _cam.CreateFocalLengthAttr(args.record_focal)
    _cam.CreateHorizontalApertureAttr(20.955)
    _cam.CreateVerticalApertureAttr(20.955 * _h / _w)
    _cam.CreateClippingRangeAttr(_Gf.Vec2f(0.05, 200.0))
    _view = _Gf.Matrix4d().SetLookAt(_Gf.Vec3d(*_v[:3]), _Gf.Vec3d(*_v[3:6]), _Gf.Vec3d(0, 0, 1))
    _cam.AddTransformOp().Set(_view.GetInverse())
    _rc = Camera(prim_path="/World/RecordCam", resolution=(_w, _h))
    _rc.initialize()
    _out = os.path.expanduser(args.record)
    os.makedirs(os.path.dirname(os.path.abspath(_out)), exist_ok=True)
    _ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{_w}x{_h}", "-r", str(args.record_fps),
                            "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", "20", "-pix_fmt", "yuv420p", _out], stdin=subprocess.PIPE)
    recorder = dict(cam=_rc, ff=_ff, every=max(1, round(60 / args.record_fps)), n=0, frames=0, out=_out, w=_w, h=_h, t0=None)
    log(f"녹화: {_out} ({_w}x{_h}, {args.record_fps} fps, 카메라 눈 {_v[:3]} -> {_v[3:6]}, 초점 {args.record_focal} mm)")

SNAPS = []
if args.snaps:
    from isaacsim.sensors.camera import Camera as _SnapCamera
    from pxr import Gf as _SGf, UsdGeom as _SUsdGeom
    for _k, _sv in enumerate(json.loads(Path(args.snaps).read_text())):
        _sw, _sh = _sv.get("res", [1280, 720])
        _sp = f"/World/SnapCam_{_k}"
        _sc = _SUsdGeom.Camera.Define(stage, _sp)
        _sc.CreateFocalLengthAttr(float(_sv.get("focal", 18.0)))
        _sc.CreateHorizontalApertureAttr(20.955)
        _sc.CreateVerticalApertureAttr(20.955 * _sh / _sw)
        _sc.CreateClippingRangeAttr(_SGf.Vec2f(0.02, 200.0))
        _sc.AddTransformOp().Set(_SGf.Matrix4d().SetLookAt(_SGf.Vec3d(*_sv["eye"]), _SGf.Vec3d(*_sv["target"]), _SGf.Vec3d(0, 0, 1)).GetInverse())
        _cam_o = _SnapCamera(prim_path=_sp, resolution=(_sw, _sh))
        _cam_o.initialize()
        SNAPS.append(dict(spec=_sv, cam=_cam_o, n=-1, done=False))
    log(f"장면 사진 {len(SNAPS)} 장 예약: " + ", ".join(f"{v['spec']['name']}@{v['spec']['t']}" for v in SNAPS))


def _snap_step():
    for sv in SNAPS:
        if sv["done"] or line.now < float(sv["spec"]["t"]):
            continue
        if sv["n"] < 0:
            sv["n"] = 0
            smt_perf.request_render(6)
            continue
        sv["n"] += 1
        if sv["n"] < 5:
            continue
        rgba = sv["cam"].get_rgba()
        if rgba is None or not len(rgba):
            smt_perf.request_render(3)
            continue
        from PIL import Image
        out = cfg.CELL_DIR / "docs" / "media" / f"{sv['spec']['name']}.png"
        out.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(np.asarray(rgba)[:, :, :3].astype(np.uint8)).save(out)
        sv["done"] = True
        log(f"장면 사진: {out} (t {line.now:.1f} 초)")


_step_k = 0
_wall0 = time.time()
_RENDER_EVERY = args.render_every if args.render_every else (30 if args.headless else 1)
while simulation_app.is_running():
    _step_k += 1
    _rec_on = recorder is not None and line.now >= args.record_start
    _need_render = (_step_k % max(1, _RENDER_EVERY) == 0) or smt_perf.take_render() or (_rec_on and (recorder["n"] + 1) % recorder["every"] == 0)
    if not _need_render and not args.no_ros and any(_st.state != "docked" for _st in stations.values()):
        _need_render = True                                      # AMR 가 움직이는 동안은 매 스텝 (ROS 그래프 = 오도메트리 / cmd_vel 이 렌더 프레임에 돈다. 30 스텝마다면 2.7 m 지나쳤다)
    world.step(render=_need_render)
    if args.sim_limit and line.now >= args.sim_limit:
        for _cp in placer.chute:
            _pp, _py = smt_robot.pose_of(stage, _cp)
            log(f"내리막 유닛 {_cp.split('/')[-1]}: x {_pp[0]:.3f} y {_pp[1]:.3f} z {_pp[2]:.4f} yaw {_py:+.1f} deg")
        log(f"--sim-limit {args.sim_limit:.0f} 초: 끝낸다 (실제 {time.time() - _wall0:.1f} 초, 배속 {line.now / max(1e-6, time.time() - _wall0):.2f})")
        break
    if _rec_on and world.is_playing():
        recorder["n"] += 1
        if recorder["n"] % recorder["every"] == 0:
            _rgba = recorder["cam"].get_rgba()
            if _rgba is not None and len(_rgba) and np.asarray(_rgba).shape[:2] == (recorder["h"], recorder["w"]):
                recorder["ff"].stdin.write(np.ascontiguousarray(np.asarray(_rgba)[:, :, :3], dtype=np.uint8).tobytes())
                recorder["frames"] += 1
        if args.record_max and line.now > args.record_max:
            log(f"녹화: {args.record_max:.0f} 초가 되어 끝낸다")
            break
        if args.record_until_return and all(st.trips and st.trips[-1].get("returned") is not None and st.state == "docked" for n, st in stations.items() if n in depart_amrs):
            if recorder["t0"] is None:
                recorder["t0"] = line.now
            elif line.now - recorder["t0"] > 5.0:
                log("녹화: AMR 이 돌아와 리프트를 올렸다. 5 초 뒤 끝낸다")
                break
    if not world.is_playing():
        continue
    dt = PHYSICS_DT
    line.step(dt)
    if SNAPS:
        _snap_step()

    # 패널 투입: 스폰 자리와 AOI 레인이 비면 다음 패널
    spawn_wait -= dt
    if args.wait_amr and not all(stations[n].driver_ready for n in depart_amrs):
        if not getattr(station, "_wait_logged", False):
            station._wait_logged = True
            log("순회 노드가 준비될 때까지 패널을 넣지 않는다 (--wait-amr)")
    elif spawned < args.panels and spawn_wait <= 0.0:
        new_id = line.spawn_panel(panel_units())
        if new_id is not None:
            smt_perf.mark("panel_spawn", panel=new_id)
            spawned += 1
            if emit:
                emit("line", "panel_spawned", panel_id=new_id)
        spawn_wait = 1.0

    if args.aoi_only:                                            # 촬영이 끝난 패널은 바로 치운다
        line.discard_aoi_panel()
    # 로봇 A: 픽업 가능해지면 06 ~ 09 를 한다
    estop = bool(bridge and bridge.estop)                         # 긴급 정지: 두 로봇은 마지막 자세에서 서 있는다
    if bridge:
        bridge.step()
    # 거리 감시: 두 팔 사이 거리로 팔마다 속도 비율을 정한다 (작업을 그 비율만큼만 진행)
    if ssm is not None and robot_task is not None and robot_b_task is not None:
        ssm.update(smt_robot.arms_clearance(stage, arm_a, arm_b), zones, dt, delicate={"A": arm_a.delicate, "B": arm_b.delicate})
        if len(zones.holders.get("amr_block", [])) == 2:
            together["t"] += dt
        if ssm.deadlock and not (robot_stopped or robot_b_stopped):  # 거리 감시 교착: 두 로봇을 멈추고 기록한다 (비상 정지와 같은 처리)
            log(f"거리 감시 교착: {ssm.deadlock}. 두 로봇을 멈춥니다. 구역 {dict(zones.owner)}")
            report["robot_a"].append(dict(kind="stopped", reason="ssm deadlock", detail=ssm.deadlock, sim_time=round(line.now, 2)))
            robot_task = robot_b_task = None
            robot_stopped = robot_b_stopped = True
    scale = ssm.scale if ssm is not None else {"A": 1.0, "B": 1.0}
    tick["A"] += scale["A"]
    tick["B"] += scale["B"]
    run_a = tick["A"] >= 1.0
    run_b = tick["B"] >= 1.0
    if run_a:
        tick["A"] -= 1.0
    if run_b:
        tick["B"] -= 1.0
    if robot_task is not None and not estop and run_a:
        try:
            next(robot_task)
        except Exception as e:                                   # IK 실패 등: 팔을 세우고 라인은 계속 돌린다
            log(f"로봇 A 가 멈췄습니다: {type(e).__name__}: {e}")
            if not isinstance(e, RuntimeError):
                traceback.print_exc()
            report["robot_a"].append(dict(kind="stopped", reason=str(e), sim_time=round(line.now, 2)))
            status_a.update(state="error", error=str(e)[:200])
            if emit:
                emit("robot", "robot_error", robot="A", message=str(e)[:200], step=status_a.get("step"))
            robot_task, robot_stopped = None, True
    # 로봇 B: OK 버퍼에 보드가 놓이면 10 ~ 13 을 한다
    if robot_b_task is not None and not estop and run_b:
        try:
            next(robot_b_task)
        except Exception as e:
            log(f"로봇 B 가 멈췄습니다: {type(e).__name__}: {e}")
            if not isinstance(e, RuntimeError):
                traceback.print_exc()
            report["robot_b"].append(dict(kind="stopped", reason=str(e), sim_time=round(line.now, 2)))
            b_status.update(state="error", error=str(e)[:200])
            if emit:
                emit("robot", "robot_error", robot="B", message=str(e)[:200], step=b_status.get("step"))
            robot_b_task, robot_b_stopped = None, True
    # 두 팔 사이 간격 감시: 가까워지면 둘 다 멈춘다
    if robot_task is not None and robot_b_task is not None:
        gap = smt_robot.arms_clearance(stage, arm_a, arm_b)
        if gap < clearance["min"]:
            clearance.update(min=gap, sim_time=round(line.now, 2), a=[round(float(v), 3) for v in arm_a.tcp_position()], b=[round(float(v), 3) for v in arm_b.tcp_position()])
        if gap < smt_robot.ARM_CLEARANCE_MIN:
            log(f"두 팔이 너무 가깝습니다: {gap * 1000:.0f} mm (기준 {smt_robot.ARM_CLEARANCE_MIN * 1000:.0f} mm). 두 로봇을 멈춥니다. "
                f"A 도구 끝 {np.round(arm_a.tcp_position(), 3)}, B 도구 끝 {np.round(arm_b.tcp_position(), 3)}, 구역 {dict(zones.owner)}")
            report["robot_a"].append(dict(kind="stopped", reason="arms too close", gap_mm=round(gap * 1000, 1), sim_time=round(line.now, 2)))
            robot_task = robot_b_task = None
            robot_stopped = robot_b_stopped = True
    # --no-robot: 픽업 가능해지면 5 초 동안 유닛이 지지 지그 위에서 움직이지 않는지 본 뒤, 하나씩 제자리로 순간 이동
    if args.no_robot and line.pick_ready():
        if ready_t is None:
            ready_t = line.now
            watch = {i: line.unit_pose(i) for i in line.units_left()}
            picks = 0.0
        elif watch is not None and line.now - ready_t >= 5.0:
            moved = {i: 1000.0 * float(np.hypot(*(np.array(line.unit_pose(i)[:3]) - np.array(p0[:3]))[:2])) for i, p0 in watch.items()}
            drop = {i: 1000.0 * (line.unit_pose(i)[2] - p0[2]) for i, p0 in watch.items()}
            log(f"패널 {line.panel_id()}: 분리 뒤 5 초 동안 유닛이 움직인 거리 최대 {max(moved.values()):.3f} mm (수평), "
                f"높이 변화 {min(drop.values()):+.3f} ~ {max(drop.values()):+.3f} mm")
            report["panels"].append(dict(panel_id=line.panel_id(), unit_move_mm=max(moved.values()), unit_drop_mm=[min(drop.values()), max(drop.values())],
                                         aoi=line.cut_panel.aoi, pick_stop_error_mm=(line.cut_panel.pick_stop[0] - line.x_pick) * 1000.0,
                                         tabs_cut=getattr(line.cut_panel, "tabs_cut", 0), log=list(line.cut_panel.log)))
            watch = None
        elif watch is None:
            picks -= dt
            left = line.units_left()
            if left and picks <= 0.0:
                i = left[0]
                result, prim_path = line.unit_result(i), line.unit_prim(i)
                assert line.mark_unit_picked(i) and not line.mark_unit_picked(i)        # 두 번째는 거부돼야 한다
                tray, pocket = placer.place_unit(prim_path, result["disposition"], result["board_id"])
                report["placed"].append(dict(board_id=result["board_id"], disposition=result["disposition"], tray=tray, pocket=pocket,
                                             prim=prim_path, sim_time=round(line.now, 2)))
                log(f"유닛 {result['board_id']} ({result['disposition']}, {result['board']}) -> {tray.split('/')[-1] if tray else '자리 없음'} {pocket or ''}")
                picks = 0.4
            elif not left and picks <= 0.0:
                frame = line.frame_prim()
                _pp = line._pick_panel()
                _ng = [line.unit_prim(i) for i, u in sorted(_pp.units.items()) if u.get("scrap")] if _pp else []
                if line.mark_frame_removed():
                    placer.scrap_frame(frame, len(line.history), attached=_ng)
                    log(f"프레임 -> 스크랩함 ({frame.split('/')[-1]})" + (f", 탭을 자르지 않은 NG 유닛 {len(_ng)} 장과 함께" if _ng else ""))
                ready_t = None
    robot_done = args.no_robot or robot_stopped or sum(e["kind"] == "panel_done" for e in report["robot_a"]) >= args.panels
    # 로봇 B 는 할 일이 없어 기다리기 시작한 지 2 초가 지나면 끝난 것으로 본다 (로봇 A 가 끝난 뒤에)
    if robot_b_task is not None and b_status["waiting"] and robot_done:
        b_idle_since = line.now if b_idle_since is None else b_idle_since
    else:
        b_idle_since = None
    b_done = robot_b_task is None or (b_idle_since is not None and line.now - b_idle_since > 2.0)
    # 14: 작업이 끝났거나 AMR 자리가 다 차면 반출을 요청한다. 순회에서 돌아온 뒤에 끝난 것으로 본다
    job_done = bool(args.panels) and len(line.history) >= args.panels and robot_done and b_done
    if job_done and conveyor is not None:                        # v4 3 차: 컨베이어가 비고, 스카라 B 가 쉬고, 레인 끝 트레이를 로봇 B 가 다 쓸 때까지
        _pick_t = tray_lane.at.get("pick")
        _fill_t = tray_lane.at.get("fill")
        if not conveyor.boards and _fill_t and sb_status.get("state") in (None, "idle", "wait", "ready") and not tray_lane.moving:
            tray_lane.flush()                                    # 4 차: 덜 찬 트레이도 로봇 B 에게
            _fill_t = tray_lane.at.get("fill")
        job_done = (not conveyor.boards and not tray_lane.moving and sb_status.get("state") in (None, "idle", "wait", "ready")
                    and not (_fill_t and tray_lane.full(_fill_t))
                    and ("로봇 B" not in scara_tasks or ((not _pick_t or not book.filled(_pick_t)) and b_status.get("state") in (None, "wait", "idle"))))
    if job_done and job_done_t is None:
        job_done_t = line.now
    for _st in stations.values():
        _st.step(dt)
    unloader.step(dt)                                            # 구역 하역 갠트리 (두 구역이 따로 돈다)
    tray_lane.step(dt)
    if conveyor is not None:
        conveyor.step(dt, line.now)
    if _DBG_B and arm_b is not None and int(round(line.now / dt)) % 150 == 0:
        _qb = np.degrees(np.array(arm_b.robot.get_joint_positions())[arm_b.arm_idx])
        log(f"(확인) 로봇 B q 실제 {np.round(_qb, 1).tolist()} 명령 {np.round(np.degrees(arm_b.q_cmd), 1).tolist()}")
    if _sb_ref and getattr(_sb_ref[0], "tracker", None) is not None:
        _sb_ref[0].tracker.step()                                # 컨베이어 카메라 0.1 s 마다 (스카라 B 가 움직이는 동안에도)
    if _sa_ref and int(round(line.now / dt)) % 6 == 0:
        _sa_ref[0].watch_keepout()
    if not estop:
        for _name, _task in list(scara_tasks.items()):
            try:
                next(_task)
            except Exception as e:                               # IK 실패 등: 그 로봇만 세우고 나머지는 계속
                log(f"{_name} 가 멈췄습니다: {type(e).__name__}: {e}" + (f" [단계: {b_status.get('phase')}]" if _name == "로봇 B" else ""))
                if not isinstance(e, RuntimeError):
                    traceback.print_exc()
                report.setdefault("stopped", []).append(dict(robot=_name, reason=str(e)[:300], sim_time=round(line.now, 2)))
                del scara_tasks[_name]
                if _name == "스카라 A":
                    robot_stopped = True
                elif _name == "로봇 B":
                    robot_b_stopped = True
    traffic.step(int(round(line.now / dt)))
    if lift_ui is not None:
        if lift_ui["req"] is not None:
            req, lift_ui["req"] = lift_ui["req"], None
            if station.state != "docked":
                log(f"리프트 조작: AMR 이 {station.state} 라 움직이지 않는다 (도킹해 있을 때만)")
            elif abs(req - station.lift.work) > 1e-6 and not lift_ui["held"] and not zones.acquire(station.zone_key, "AMR"):
                log(f"리프트 조작: 로봇 {zones.owner.get(station.zone_key)} 가 AMR 위에 있어 움직이지 않는다. 물러난 뒤 다시 누른다")
            else:
                lift_ui["held"] = lift_ui["held"] or abs(req - station.lift.work) > 1e-6
                station.lift.go_to(req, line.now)
        if lift_ui["held"] and station.lift.at_work():           # 작업 높이로 돌아왔으면 로봇에게 다시 연다
            zones.release(station.zone_key, "AMR")
            lift_ui["held"] = False
        lift_ui["t"] += dt
        if lift_ui["t"] >= 0.2:
            lift_ui["t"] = 0.0
            lift_status.text = (f"height now {station.lift.height() * 1000:5.1f} mm, target {station.lift.target * 1000:.0f} mm"
                                + ("  (moving)" if station.lift.busy() else ""))
    supplier.step()
    if depart_enabled and not (robot_stopped or robot_b_stopped):
        for _n in depart_amrs:
            if args.wait_amr and not stations[_n].driver_ready:    # --wait-amr: 그 AMR 의 순회 노드가 켜질 때까지 떠나지 않는다
                continue
            stations[_n].auto_depart(job_done and not args.ros)   # 트레이가 다 차면 스스로 떠난다
    amr_done = all(not depart_enabled or st.state == "no_driver"
                   or (st.state == "docked" and (not st.new_load() or (job_done_t is not None and line.now - job_done_t > 10.0))) for st in stations.values())
    if args.quit_after_trips and done_t is None and all(
            len([t for t in stations[n].trips if t.get("returned") is not None]) >= args.quit_after_trips and stations[n].state == "docked" for n in depart_amrs):
        done_t = line.now
        log(f"AMR 반출 {args.quit_after_trips} 번씩 끝: 시뮬레이션 {line.now:.1f} 초, 실제 {time.time() - wall0:.0f} 초")
    if args.quit_after_trips and done_t is None and any(stations[n].state == "no_driver" for n in depart_amrs):
        done_t = line.now
        log("순회 노드가 없어 AMR 이 떠나지 못함 -> 끝낸다")
    if args.panels and ((job_done and amr_done) or robot_stopped or robot_b_stopped) and done_t is None:
        done_t = line.now
        if job_done and amr_done:
            log(f"패널 {args.panels} 장 처리 끝: 시뮬레이션 {line.now:.1f} 초, 실제 {time.time() - wall0:.0f} 초")
        else:                                                    # 로봇이 멈춰서 끝난 것 (일을 다 하지 못했다)
            who = " / ".join(n for n, s in (("로봇 A", robot_stopped), ("로봇 B", robot_b_stopped)) if s)
            done_panels = sum(e["kind"] == "panel_done" for e in report["robot_a"])
            log(f"{who} 가 멈춰 여기서 끝냄 (일을 다 하지 못함): 패널 {args.panels} 장 중 로봇 A 가 끝낸 패널 {done_panels} 장, "
                f"시뮬레이션 {line.now:.1f} 초, 실제 {time.time() - wall0:.0f} 초. 멈춘 까닭은 위 로그")
    if done_t is not None and line.now - done_t > 3.0 and (args.quit_when_done or args.report or args.quit_after_trips):
        break

# 끝: 놓인 자리 확인 (포켓 중심에서 얼마나 벗어났나). 로봇이 놓은 것도 끝난 뒤의 자리로 다시 잰다
if not args.no_robot:
    report["placed"] = [dict(e) for e in report["robot_a"] if e["kind"] == "placed"]
for item in report["placed"]:
    if not item["tray"]:
        continue
    if book.used.get((item["tray"], item["pocket"])) != item["board_id"]:        # 로봇 B 가 가져간 보드: 지금은 Tripler 위에 있다
        item["taken"] = True
        continue
    pos, yaw = smt_robot.pose_of(stage, item["prim"])
    asset = {"OK": "ok_buffer", "NG": "amr_ng_tray", "REPAIR": "amr_repair_tray"}[item["disposition"]]   # 트레이가 구역 하역대로 옮겨졌어도 그 트레이 기준으로 잰다
    want, tray_yaw = book.seat(item["tray"], asset, item["pocket"])
    item["offset_mm"] = [round(float(pos[i] - want[i]) * 1000.0, 3) for i in range(3)]
    item["yaw_err_deg"] = round(smt_robot.half_turn(yaw - tray_yaw), 2)
if report["placed"]:
    still = [it for it in report["placed"] if not it.get("taken") and "offset_mm" in it]   # 자리가 없어 놓지 못한 것은 뺀다
    worst = max([max(abs(v) for v in it["offset_mm"][:2]) for it in still] or [0.0])
    log(f"포켓에 남은 유닛 {len(still)} 장: 포켓 중심에서 최대 {worst:.2f} mm (수평), 높이 " +
        ", ".join(f"{it['board_id']} {it['offset_mm'][2]:+.2f}" for it in still))
    counts = {}
    for it in still:
        counts[it["tray"].split("/")[-1]] = counts.get(it["tray"].split("/")[-1], 0) + 1
    log("트레이별 남은 수량: " + ", ".join(f"{k} {v}" for k, v in sorted(counts.items())))
# 조립체: 끝난 뒤의 자리와 이력 (조립체 ID - 슬롯 - 보드 ID)
report["assemblies"] = []
for e in report["robot_b"]:
    if e["kind"] != "product" or "prim" not in e:
        continue
    pos, yaw = smt_robot.pose_of(stage, e["prim"])
    seat = omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(e["tray"])).Transform(
        Gf.Vec3d(*[v * MM for v in FRAMES["product_tray"]["tripler_seats"][e["pocket"]]]))
    final = [round(float(pos[i] - seat[i]) * 1000.0, 3) for i in range(3)]
    # 꽂힌 보드가 끝까지 제 슬롯에 붙어 있는가 (Tripler 좌표에서 본 자리)
    inv = omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(e["prim"])).GetInverse()
    held = {}
    for k, unit in e["units"].items():
        local = (omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(unit)) * inv).ExtractTranslation()
        want = FRAMES["tripler"]["slots"][f"slot_{k}"]["pico_origin"]
        held[k] = round(max(abs(local[i] - want[i] * MM) for i in range(3)) * 1000.0, 3)
    report["assemblies"].append(dict(assembly_id=e["assembly_id"], boards=e["boards"], amr_slot=e["amr_slot"], pocket=e["pocket"], final_offset_mm=final,
                                     board_offset_in_slot_mm=held))
    log(f"조립체 {e['assembly_id']}: 꽂힌 보드가 슬롯에서 벗어난 거리 (mm) {held}")
    log(f"조립체 {e['assembly_id']}: 슬롯 0 / 1 / 2 = {e['boards']['0']} / {e['boards']['1']} / {e['boards']['2']}, AMR {e['amr_slot']} {e['pocket']}, "
        f"끝난 뒤 자리에서 x {final[0]:+.2f} y {final[1]:+.2f} z {final[2]:+.2f} mm")
# 미리 채운 것: 끝난 뒤에도 실린 트레이의 제자리에 있는가 (구역에서 트레이째 하역대로 옮겨졌으면 그 트레이 기준)
if report.get("prefill"):
    worst_r, worst_p, worst_b = 0.0, 0.0, 0.0
    for it in report["prefill"]["repair"]:
        tray = it.get("tray") or smt_robot.amr_tray_path(it["slot"])
        prim = it.get("prim") or f"{cfg.SMT_PANELS_PRIM}/Unit_{it['board_id'].replace('-', '_')}"
        pos, _ = smt_robot.pose_of(stage, prim)
        want, _ = book.seat(tray, "amr_repair_tray", it["pocket"])
        it["final_offset_mm"] = [round(float(pos[i] - want[i]) * 1000.0, 3) for i in range(3)]
        worst_r = max(worst_r, max(abs(v) for v in it["final_offset_mm"]))
    for it in report["prefill"]["product"]:
        tray = it.get("tray") or smt_robot.amr_tray_path(it["slot"])
        pos, _ = smt_robot.pose_of(stage, it["tripler"])
        seat = omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(tray)).Transform(
            Gf.Vec3d(*[v * MM for v in FRAMES["product_tray"]["tripler_seats"][it["pocket"]]]))
        it["final_offset_mm"] = [round(float(pos[i] - seat[i]) * 1000.0, 3) for i in range(3)]
        worst_p = max(worst_p, max(abs(v) for v in it["final_offset_mm"]))
        inv = omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(it["tripler"])).GetInverse()
        for k, bid in enumerate(it["boards"]):
            local = (omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(f"{cfg.SMT_PANELS_PRIM}/Unit_{bid.replace('-', '_')}")) * inv).ExtractTranslation()
            want = FRAMES["tripler"]["slots"][f"slot_{k}"]["pico_origin"]
            worst_b = max(worst_b, max(abs(local[i] - want[i] * MM) for i in range(3)) * 1000.0)
    log(f"미리 채운 것 끝난 뒤 자리: 수리 보드 {len(report['prefill']['repair'])} 장 포켓에서 최대 {worst_r:.2f} mm, "
        f"Tripler {len(report['prefill']['product'])} 개 자리에서 최대 {worst_p:.2f} mm, 꽂힌 보드 슬롯에서 최대 {worst_b:.3f} mm")
report["zones"] = zones.log
if ssm is not None:
    report["ssm"] = dict(ssm.stats, min_gap_mm=round(ssm.stats["min_gap"] * 1000, 1), slow_dist=smt_robot.SSM_SLOW_DIST, stop_dist=smt_robot.SSM_STOP_DIST)
    log(f"거리 감시: 가장 가까웠던 거리 {ssm.stats['min_gap'] * 1000:.0f} mm, 감속 시간 A {ssm.stats['slow_s']['A']:.1f} / B {ssm.stats['slow_s']['B']:.1f} 초, "
        f"멈춘 시간 A {ssm.stats['stop_s']['A']:.1f} / B {ssm.stats['stop_s']['B']:.1f} 초 (멈춘 횟수 {ssm.stats['stops']}, 우선 까닭별 {ssm.stats['stop_reasons']})")
    report["ssm"]["together_s"] = round(together["t"], 1)
    log(f"두 팔이 AMR 블록에 함께 있었던 시간: {together['t']:.1f} 초")
if clearance["min"] < 9.0:
    report["arm_clearance"] = dict(clearance, min_mm=round(clearance["min"] * 1000, 1))
    log(f"두 팔 사이 가장 가까웠던 거리: {clearance['min'] * 1000:.0f} mm (시뮬레이션 {clearance.get('sim_time')} 초, A {clearance.get('a')}, B {clearance.get('b')})")
report["amr_trips"] = {n: st.trips for n, st in stations.items()}
report["zone_unload"] = unloader.history
report["traffic"] = traffic.summary()
report["tray_lane"] = dict(history=tray_lane.history, stock=tray_lane.stock())
log(f"정상 트레이 레인: 옮김 {len(tray_lane.history)} 번, 지금 {tray_lane.stock()}")
report["lift"] = {n: st.lift.history for n, st in stations.items()}
_ts = report["traffic"]
log(f"교차점: 허락 {_ts['grants']} 번, 기다린 것 {_ts['waited']} 초, 두 AMR 차체 (축 정렬 상자) 사이 가장 가까운 거리 {_ts['min_gap_m']} m (시뮬레이션 {_ts['min_gap_t']} 초)")
report["tripler_supply"] = supplier.history
report["amr_tray_id"] = dict(smt_robot.AMR["tray_id"])
if bridge:
    report["smt_events"] = bridge.sent_events
    report["smt_contract_problems"] = bridge.problems
    log(f"ROS 연결: 낸 사건 {len(bridge.sent_events)} 건 ({dict(bridge.seq)}), 약속과 다른 JSON {len(bridge.problems)} 건")
    bridge.shutdown()
for _n, _st in stations.items():
    for trip in _st.trips:
        _dur = (trip["returned"] - trip["requested"]) if trip.get("returned") is not None else None
        log(f"{_st.label} 순회 {trip['trip']} ({trip['reason']}): 상태 {trip['state']}, 구역 {trip['zones']}, 들른 곳 {[v['zone'] for v in trip['visited']]}"
            + (f", 돌아온 자리 오차 {trip['dock_error_mm']} mm {trip['dock_yaw_deg']} deg" if "dock_error_mm" in trip else "")
            + (f", 요청 ~ 도킹 {_dur:.1f} 초" if _dur is not None else ""))
        for v in trip["visited"]:
            if "done" in v:
                log(f"  {v['zone']}: 하역 {v['done'] - v['sim_time']:.1f} 초, 바꾼 트레이 {[(x['slot'], x['out'], x['in']) for x in v['swapped']]}, 실패 {[f['reason'] for f in v['failed']]}")
    _st.shutdown()
traffic.shutdown()
if recorder is not None:
    recorder["ff"].stdin.close()
    recorder["ff"].wait()
    log(f"녹화 끝: {recorder['out']} ({recorder['frames']} 장, {recorder['frames'] / args.record_fps:.1f} 초)")
report["history"] = line.history
if conveyor is not None and conveyor.boards:
    for _pr, _b in conveyor.boards.items():
        _pp = conveyor.pose(_pr)
        log(f"컨베이어 남은 보드: {_b['id']} 상태 {_b['state']} 자리 {np.round(_pp[:3], 4).tolist()} (셀 x {(_pp[0] - cfg.SMT_ORIGIN[0]) * 1000:.0f} mm)")
if _sb_ref and getattr(_sb_ref[0], "stats", None):
    _st = dict(_sb_ref[0].stats)
    _tk = _sb_ref[0].tracker
    _ve = [e[0] for e in _tk.vis_err]
    _vl = [(e[2], e[3], e[1]) for e in _tk.vis_err if e[0] < 5.0]
    _st.update(vis_local_mean_mm=[round(float(np.mean([v[0] for v in _vl])), 2), round(float(np.mean([v[1] for v in _vl])), 2),
                                  round(float(np.mean([v[2] for v in _vl])), 2)] if _vl else None,
               vis_flip=sum(1 for e in _tk.vis_err if abs(e[1]) > 90))
    _st.update(gated=_tk.gated, shots=_tk.shots, dets=_tk.dets, tracks=_tk.next_id, vis_err_mm_mean=round(float(np.mean(_ve)), 2) if _ve else None,
               vis_err_mm_max=round(float(np.max(_ve)), 2) if _ve else None,
               cam_ms_mean=round(float(np.mean(_tk.cam.ms)), 1) if _tk.cam is not None and _tk.cam.ms else None)
    for _k in ("vision_err_mm", "grip_err_mm"):
        _v = _st.pop(_k)
        _st[_k + "_mean"] = round(float(np.mean(_v)), 2) if _v else None
        _st[_k + "_max"] = round(float(np.max(_v)), 2) if _v else None
    _st["cycle"] = [c for c in _st["cycle"] if c is not None]
    report["scara_b_stats"] = _st
    log(f"스카라 B 통계: {json.dumps(_st, ensure_ascii=False)}")
if _sa_ref:
    report["scara_a_keepout"] = dict(checks=getattr(_sa_ref[0], "watch_n", 0), inside=getattr(_sa_ref[0], "watch_bad", 0), detours=_sa_ref[0].detours)
    log(f"스카라 A 커팅 박스 감시: 실제 관절 {report['scara_a_keepout']['checks']} 번 검사, 금지 구역 안 {report['scara_a_keepout']['inside']} 번, 우회 {_sa_ref[0].detours} 번")
if args.perf_tag:
    import smt_bus
    _nb = smt_bus.dump(cfg.CELL_DIR / "docs" / "perf" / f"{args.perf_tag}_bus.jsonl")
    report["bus"] = smt_bus.counts()
    log(f"셀 메시지 {_nb} 개: {smt_bus.counts()} -> docs/perf/{args.perf_tag}_bus.jsonl")
    if conveyor is not None:
        report["conveyor"] = dict(missed=conveyor.missed, encoder_m=round(conveyor.encoder, 3))
    _ps = smt_perf.write(args.perf_tag, cfg.CELL_DIR, args.perf_note)
    report["perf"] = _ps
    log(f"속도 기록 ({args.perf_tag}): " + json.dumps(_ps, ensure_ascii=False))
if args.report:
    Path(args.report).write_text(json.dumps(report, ensure_ascii=False, indent=1, default=str), encoding="utf-8")   # 한글이 들어간다 (로캘이 ASCII 여도 써지게)
    log(f"측정값 저장: {args.report}")
simulation_app.close()
