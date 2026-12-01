"""[PCB 공장 v4] 미니 SMT 셀 실행 (씬: scenes/pcb_factory_v4.usd)

(2026-12-01 에 다시 썼다. 그 전에는 run_scene.py 를 v4 값으로 돌리는 껍데기였다: backup/v4_line_20261201/)

실행 (새 터미널, ros_set 하지 말 것):
    source ~/pcb_ws/isaac/isaac_env.sh
    cd ~/pcb_ws/isaac/picow_cell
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
parser.add_argument("--team", action="store_true", help="패널 없이 씬만 (예전 명령과 맞추려고 둔 이름. --panels 0 과 같다)")
parser.add_argument("--panels", type=int, default=1, help="흘릴 데모 패널 수")
parser.add_argument("--save-images", type=str, default="", help="AOI 사진 + 정답(.json) + 깊이(.npy) 를 이 폴더에")
parser.add_argument("--no-depth", action="store_true", help="깊이를 읽지 않는다 (--save-images 와 같이 쓸 때 .npy 를 안 남긴다)")
parser.add_argument("--random", action="store_true", help="패널마다 유닛 6 장의 보드를 무작위로 (정상 / 파손 / 누락 / 조립 불량)")
parser.add_argument("--defect-rate", type=float, default=0.5, help="--random: 유닛 하나가 불량일 확률 (불량 종류는 고르게)")
parser.add_argument("--seed", type=int, default=None, help="--random: 난수 씨앗 (같은 값이면 같은 순서)")
parser.add_argument("--aoi-only", action="store_true", help="AOI 촬영만 하고 패널을 치운 뒤 다음 패널 (학습 사진을 빨리 모을 때. 로봇 없음)")
parser.add_argument("--quit-when-done", action="store_true")
parser.add_argument("--report", type=str, default="")
args, _ = parser.parse_known_args()
if args.team:
    args.panels = 0
if args.aoi_only:
    args.no_robot = True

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
import smt_line
import smt_robot

smt, smt_d = cfg.smt, cfg.smt_d
PHYSICS_DT = 1.0 / 60.0
MM = 0.001


def log(msg):
    print(f"[smt_cell] {msg}", flush=True)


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
line = smt_line.SmtLine(world, save_dir=save_dir, camera=not args.no_aoi_camera, depth=bool(args.save_images) and not args.no_depth)

# --random: 보드 목록 (assets/pcb/<종류>/*.usd). incline 은 보드가 아니라 보드 위 부품이 기울어진 것이라 패널에도 쓴다 (라벨 3)
rng = np.random.default_rng(args.seed)
BOARDS = {}
for usd in sorted(cfg.PCB_USD_DIR.glob("*/*.usd")):
    if usd.stem.endswith("_raw"):
        continue
    label = next((lab for prefix, lab in smt_d.LABEL_OF_BOARD_PREFIX.items() if usd.stem.startswith(prefix)), None)
    if label is not None:
        BOARDS.setdefault(label, []).append(usd.stem)


def random_units():
    """유닛 번호 -> 보드 이름. 유닛마다 defect-rate 확률로 불량 (라벨 1 / 2 / 3 가운데 고르게, 그 안에서 보드를 고르게)"""
    units = {}
    defects = [lab for lab in sorted(BOARDS) if lab != 0]
    for i in range(6):
        label = int(rng.choice(defects)) if defects and rng.random() < args.defect_rate else 0
        units[i] = str(rng.choice(BOARDS[label]))
    return units


FRAMES = line.frames
log(f"씬 실행: {cfg.SCENE_USD.name} (ROS {'off' if args.no_ros else 'on'}, 패널 {args.panels} 장, "
    f"{'로봇 동작 없음: 유닛은 순간 이동으로 놓는다' if args.no_robot else '로봇 A 가 분류한다' + ('' if args.no_robot_b else ', 로봇 B 가 Tripler 에 조립한다')})")


# ============================================================
# 포켓 점유 (로봇 A 와 순간 이동 방식이 같이 쓴다) + 순간 이동 방식 (--no-robot)
# ============================================================
book = smt_robot.PocketBook(stage, FRAMES)


class Placer:
    """--no-robot: OK -> OK 버퍼, NG / REPAIR -> AMR 트레이, 프레임 -> 스크랩함 으로 순간 이동"""

    def __init__(self):
        self.bodies = {}

    def place_unit(self, prim_path, disposition, board_id):
        seat = book.free_seat(disposition)
        if seat is None:
            return None, None
        tray, asset, slot, pocket = seat
        pos, _ = book.seat(tray, asset, pocket)
        book.fill(tray, pocket, board_id, prim_path)
        self._teleport(prim_path, (pos[0], pos[1], pos[2] + 0.004))               # 포켓 위 4 mm 에서 떨어뜨린다
        return tray, pocket

    def _teleport(self, prim_path, pos):
        body = self.bodies.get(prim_path)
        if body is None:
            body = SingleRigidPrim(prim_path, name="placed_" + prim_path.split("/")[-1])
            body.initialize()
            self.bodies[prim_path] = body
        body.set_world_pose(position=np.array(pos), orientation=np.array([1.0, 0.0, 0.0, 0.0]))
        body.set_linear_velocity(np.zeros(3))
        body.set_angular_velocity(np.zeros(3))

    def scrap_frame(self, prim_path, index):
        x, y, z = cfg.smt_world(*smt.PLACEMENTS["scrap_bin"][1:4])
        self._teleport(prim_path, (x, y, z + 0.03 + 0.004 * index))               # 스크랩함 바닥 위에 눕혀 쌓는다


placer = Placer()
report = {"panels": [], "placed": [], "robot_a": [], "robot_b": []}
robot_task, robot_b_task = None, None
zones = smt_robot.Zones()                                        # 공유 구역 (OK 버퍼, AMR 트레이 블록): 한 번에 한 팔만
b_status = {"waiting": None}
b_idle_since = None
if not args.no_robot:
    arm_a = smt_robot.SuctionArm(cfg.ROBOT_A_PRIM, "robot_a")
    robot_task = smt_robot.robot_a_task(arm_a, line, book, log, report["robot_a"], zones)
    if not args.no_robot_b:
        arm_b = smt_robot.GripperArm(cfg.ROBOT_B_PRIM, "robot_b")
        robot_b_task = smt_robot.robot_b_task(arm_b, book, log, report["robot_b"], zones, b_status,
                                              ok_incoming=lambda: sum(line.unit_result(i)["disposition"] == "OK" for i in line.units_left()))
spawned, spawn_wait = 0, 0.0
ready_t, picks, watch = None, 0.0, None
done_t = None
robot_stopped, robot_b_stopped = False, False
wall0 = time.time()

while simulation_app.is_running():
    world.step(render=True)
    if not world.is_playing():
        continue
    dt = PHYSICS_DT
    line.step(dt)

    # 패널 투입: 스폰 자리와 AOI 레인이 비면 다음 패널
    spawn_wait -= dt
    if spawned < args.panels and spawn_wait <= 0.0:
        if line.spawn_panel(random_units() if args.random else None) is not None:
            spawned += 1
        spawn_wait = 1.0

    if args.aoi_only:                                            # 촬영이 끝난 패널은 바로 치운다
        line.discard_aoi_panel()
    # 로봇 A: 픽업 가능해지면 06 ~ 09 를 한다
    if robot_task is not None:
        try:
            next(robot_task)
        except Exception as e:                                   # IK 실패 등: 팔을 세우고 라인은 계속 돌린다
            log(f"로봇 A 가 멈췄습니다: {type(e).__name__}: {e}")
            if not isinstance(e, RuntimeError):
                traceback.print_exc()
            report["robot_a"].append(dict(kind="stopped", reason=str(e), sim_time=round(line.now, 2)))
            robot_task, robot_stopped = None, True
    # 로봇 B: OK 버퍼에 보드가 놓이면 10 ~ 13 을 한다
    if robot_b_task is not None:
        try:
            next(robot_b_task)
        except Exception as e:
            log(f"로봇 B 가 멈췄습니다: {type(e).__name__}: {e}")
            if not isinstance(e, RuntimeError):
                traceback.print_exc()
            report["robot_b"].append(dict(kind="stopped", reason=str(e), sim_time=round(line.now, 2)))
            robot_b_task, robot_b_stopped = None, True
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
                if line.mark_frame_removed():
                    placer.scrap_frame(frame, len(line.history))
                    log(f"프레임 -> 스크랩함 ({frame.split('/')[-1]})")
                ready_t = None
    robot_done = args.no_robot or robot_stopped or sum(e["kind"] == "panel_done" for e in report["robot_a"]) >= args.panels
    # 로봇 B 는 할 일이 없어 기다리기 시작한 지 2 초가 지나면 끝난 것으로 본다 (로봇 A 가 끝난 뒤에)
    if robot_b_task is not None and b_status["waiting"] and robot_done:
        b_idle_since = line.now if b_idle_since is None else b_idle_since
    else:
        b_idle_since = None
    b_done = robot_b_task is None or (b_idle_since is not None and line.now - b_idle_since > 2.0)
    if args.panels and ((len(line.history) >= args.panels and robot_done and b_done) or robot_stopped or robot_b_stopped) and done_t is None:
        done_t = line.now
        log(f"패널 {args.panels} 장 처리 끝: 시뮬레이션 {line.now:.1f} 초, 실제 {time.time() - wall0:.0f} 초")
    if done_t is not None and line.now - done_t > 3.0 and (args.quit_when_done or args.report):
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
    asset = [a for tr, a, slot, pk in book.candidates(item["disposition"]) if tr == item["tray"]][0]
    want, tray_yaw = book.seat(item["tray"], asset, item["pocket"])
    item["offset_mm"] = [round(float(pos[i] - want[i]) * 1000.0, 3) for i in range(3)]
    item["yaw_err_deg"] = round(smt_robot.half_turn(yaw - tray_yaw), 2)
if report["placed"]:
    still = [it for it in report["placed"] if not it.get("taken")]
    worst = max(max(abs(v) for v in it["offset_mm"][:2]) for it in still)
    log(f"포켓에 남은 유닛 {len(still)} 장: 포켓 중심에서 최대 {worst:.2f} mm (수평), 높이 " +
        ", ".join(f"{it['board_id']} {it['offset_mm'][2]:+.2f}" for it in still))
    counts = {}
    for it in still:
        counts[it["tray"].split("/")[-1]] = counts.get(it["tray"].split("/")[-1], 0) + 1
    log("트레이별 남은 수량: " + ", ".join(f"{k} {v}" for k, v in sorted(counts.items())))
# 조립체: 끝난 뒤의 자리와 이력 (조립체 ID - 슬롯 - 보드 ID)
report["assemblies"] = []
for e in report["robot_b"]:
    if e["kind"] != "product":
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
report["zones"] = zones.log
report["history"] = line.history
if args.report:
    Path(args.report).write_text(json.dumps(report, ensure_ascii=False, indent=1, default=str))
    log(f"측정값 저장: {args.report}")
simulation_app.close()
