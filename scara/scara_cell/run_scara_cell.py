"""SCARA 단위 시험 셀 (컨베이어 트래킹)

PCB 가 무작위 자세로 연달아 컨베이어에 올라오고 벨트는 멈추지 않는다.
벨트 상류에 고정한 RealSense D455 (컬러) 영상으로 PCB 위치/방향을 찾고, 벨트 엔코더로 위치를 앞으로 계산해서
SCARA 가 움직이는 PCB 를 따라가며 집는다 -> 올바른 방향으로 돌려 트레이 6 칸에 놓는다 -> 다 차면 컨테이너 교체.

실행:
    ~/isaacsim/python.sh ~/scara_cell/run_scara_cell.py                       # 화면으로 보기 (계속 돈다)
    ~/isaacsim/python.sh ~/scara_cell/run_scara_cell.py --headless --duration 60 --report ~/scara_cell/out/report.json
옵션:
    --duration S        시뮬레이션 S 초 돌리고 멈춘다 (화면 없이 돌릴 때 기본 60)
    --belt-speed V      컨베이어 속도 m/s (기본 cell_config.BELT_SPEED)
    --interval A B      PCB 투입 간격 범위 s (기본 cell_config.SPAWN_INTERVAL)
    --speed S           로봇 궤적 속도/가속도 배율
    --vision MODE       camera (기본: 카메라 영상 검출) | gt (정답값 + 잡음, 렌더링 없이 빠르게)
    --vision-debug DIR  검출 결과를 그린 카메라 사진을 저장 (처음 몇 장)
    --snapshot DIR      장면 사진 (옮기는 중, 컨테이너가 찼을 때, 끝)
    --seed N            난수 씨앗
    --quit-when-done    화면 모드에서도 --duration 이 지나면 종료

그리퍼: 지금은 '가상 흡착' (집는 자리에 TCP 가 들어오면 보드를 TCP 에 고정). 개발 중인 그리퍼가 나오면 VirtualSuction 만 바꾼다.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.stdout.reconfigure(line_buffering=True)

ap = argparse.ArgumentParser()
ap.add_argument("--headless", action="store_true")
ap.add_argument("--duration", type=float, default=0.0)
ap.add_argument("--belt-speed", type=float, default=None)
ap.add_argument("--interval", type=float, nargs=2, default=None)
ap.add_argument("--speed", type=float, default=1.0)
ap.add_argument("--vision", choices=["camera", "gt"], default="camera")
ap.add_argument("--vision-debug", type=str, default="")
ap.add_argument("--snapshot", type=str, default="")
ap.add_argument("--seed", type=int, default=None)
ap.add_argument("--gripper", choices=["vacuum", "virtual"], default=None, help="흡착 방식 (기본 cell_config.GRIPPER_MODE)")
ap.add_argument("--vacuum-kpa", type=float, default=None)
ap.add_argument("--j4-margin", type=float, default=None, help="J4 소프트 한계 여유 rad (0 = 고치기 전 동작 재현)")
ap.add_argument("--no-sag-measure", action="store_true", help="J3 처짐 측정 보정을 끄고 계산값만 쓴다 (고치기 전 동작 재현)")
ap.add_argument("--no-jump-guard", action="store_true", help="따라가기 중 관절 튐 검사를 끈다 (고치기 전 동작 재현)")
ap.add_argument("--capture-failures", action="store_true", help="가까운 카메라로 계속 찍어 두었다가 실패(흡착 실패, 보드 밀림, 놓은 오차) 앞뒤를 사진+GIF 로 남긴다")
ap.add_argument("--capture-success", type=int, default=0, help="성공 장면도 처음 N 번 기록 (놓기 끝난 순간 기준 앞 2.5 s + 뒤 0.5 s: 집기~옮기기~놓기). --capture-failures 와 같이 쓴다")
ap.add_argument("--capture-window", type=float, nargs="+", default=None, help="이 시뮬레이션 시각 구간(들)을 가까이서 찍어 GIF 로. 시작 끝 쌍을 여러 개 줄 수 있다 (예: 33.5 34.9 47.5 48.5)")
ap.add_argument("--capture-dir", type=str, default="", help="프레임/GIF 저장 폴더 (기본: --report 옆 capture/)")
ap.add_argument("--capture-every", type=int, default=6, help="몇 물리 스텝마다 한 장 (6 = 20 장/s. 3 이면 더 부드럽지만 시험이 두 배 느리다)")
ap.add_argument("--capture-look", type=float, nargs=3, default=None, help="가까운 카메라가 볼 점 x y z (기본: 집는 구간 시작)")
ap.add_argument("--quit-when-done", action="store_true")
ap.add_argument("--pick-window", type=float, nargs=2, default=None, help="집는 구역 x 범위 (상류 한계, 하류 한계) m. 기본 cell_config.PICK_WINDOW_X")
ap.add_argument("--no-release-guard", action="store_true", help="놓기 확인을 끈다 (고치기 전 동작 재현)")
ap.add_argument("--release-trace", type=str, default="", help="놓기 진단: 진공 끄기 앞 1.5 s ~ 뒤 0.6 s 를 매 스텝 기록 (컵 상태, 잡은 물체, 부착 관절, 보드·TCP 높이) -> JSON")
ap.add_argument("--report", type=str, default="")
args, _ = ap.parse_known_args()
if args.headless and args.duration <= 0:
    args.duration = 60.0
if args.release_trace == "auto":
    args.release_trace = str(Path(args.report).parent / "release_trace.json") if args.report else "release_trace.json"

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": args.headless})

from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension("isaacsim.robot.surface_gripper")
app.update()

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim, SingleXFormPrim  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from pxr import UsdGeom  # noqa: E402

import cell_config as C  # noqa: E402
import cell_scene  # noqa: E402
import scara_kin as K  # noqa: E402
import vision  # noqa: E402

DT = C.PHYSICS_DT
if args.belt_speed:
    C.BELT_SPEED = args.belt_speed
if args.speed != 1.0:
    C.PHYSX_VMAX_MARGIN *= args.speed     # 물리 쪽 관절 속도 상한도 같이 올린다 (안 그러면 1.3 배에서 막힌다)
if args.interval:
    C.SPAWN_INTERVAL = tuple(args.interval)
if args.pick_window:
    C.PICK_WINDOW_X = tuple(args.pick_window)
if args.vacuum_kpa:
    C.VACUUM_KPA = args.vacuum_kpa
if args.j4_margin is not None:
    C.J4_SOFT_MARGIN = args.j4_margin
rng = np.random.default_rng(args.seed)
PCB_Z = C.BELT_TOP_Z + C.PCB_BOTTOM_BELOW_ORIGIN          # 벨트 위 보드 원점 높이
import os
DEBUG = bool(os.environ.get("CELL_DEBUG"))


class Clock:
    t = 0.0


def yaw_of(quat):
    w, x, y, z = [float(v) for v in quat]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def quat_z(yaw):
    return np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])


def pose4(rigid):
    p, q = rigid.get_world_pose()
    return np.array([p[0], p[1], p[2], yaw_of(q)])


def wait(seconds):
    for _ in range(max(1, int(round(seconds / DT)))):
        yield


import os
TRACE = [] if os.environ.get("CELL_TRACE") else None
CAPTURE = [None]                 # 실패 자동 기록기 (main 에서 넣는다)


def fail_trigger(name):
    if CAPTURE[0] is not None:
        CAPTURE[0].trigger(name)
SAG = dict(comp=C.J3_SAG_COMP, n=0, last=None)   # J3 처짐 보정값 (m). 처음엔 계산값, 로봇이 멈춰 있을 때마다 측정으로 갱신


def ik_c(pose, near):
    """J3 처짐 보정을 넣은 IK (명령 높이를 처짐만큼 올린다). 보정값은 측정으로 갱신된다 (Scara.observe_sag)"""
    p = np.array(pose, float)
    p[2] += SAG["comp"]
    return K.ik(p, near)


def up(pose, dz=C.TRAVEL_CLEAR):
    p = np.array(pose, float)
    p[2] += dz
    return p


_parked = [0]


def park(stage, pcb):
    """실행 중에 강체 prim 을 지우면 물리 뷰가 깨진다 (2026-12-03 확인). 대신 화면 밖 바닥으로 옮기고 숨긴다"""
    r = pcb.get("rigid")
    if r is not None:
        k = _parked[0]
        _parked[0] += 1
        r.set_world_pose(position=np.array([3.0 + 0.06 * (k % 30), 3.0 + 0.08 * (k // 30), C.FLOOR_Z + 0.01]),
                         orientation=np.array([1.0, 0, 0, 0]))
        r.set_linear_velocity(np.zeros(3))
        r.set_angular_velocity(np.zeros(3))
    UsdGeom.Imageable(stage.GetPrimAtPath(pcb["path"])).MakeInvisible()
    pcb["rigid"] = None


# ============================================================
# 컨베이어: 계속 돈다. PCB 를 무작위 간격/자세로 올린다. 벨트 엔코더 = 벨트가 움직인 거리
# ============================================================
class Feeder:
    def __init__(self, stage):
        self.stage, self.n = stage, 0
        self.pcbs = []               # dict(id, path, rigid, state: belt|held|placed|missed, ...)
        self.next_spawn = 0.2
        self.encoder = 0.0
        self.missed = 0

    def on_belt(self):
        return [p for p in self.pcbs if p["state"] == "belt" and p["rigid"] is not None]

    def step(self):
        if Clock.t >= self.next_spawn:
            last = self.pcbs[-1] if self.pcbs else None
            if last is None or last["rigid"] is None or last["state"] != "belt" or \
                    last["rigid"].get_world_pose()[0][0] - C.SPAWN_X >= C.SPAWN_MIN_GAP:
                self.spawn()
                self.next_spawn = Clock.t + rng.uniform(*C.SPAWN_INTERVAL)
        end_x = C.BELT_X[1] - C.BELT_END_MARGIN
        for p in self.pcbs:
            if p["state"] != "belt":
                continue
            if p["rigid"] is None:   # 만든 다음 스텝에 물리 쪽 핸들을 잡는다
                p["rigid"] = SingleRigidPrim(p["path"], name=p["path"].split("/")[-1])
                p["rigid"].initialize()
                continue
            r = p["rigid"]
            if r.get_world_pose()[0][0] > end_x:
                p["state"] = "missed"
                self.missed += 1
                park(self.stage, p)
                print(f"[cell] PCB {p['id']} 놓침 (벨트 끝, t={Clock.t:.2f} s)")
                continue
            # 벨트가 표면 속도로 보드를 실어 나른다 (cell_scene: PhysxSurfaceVelocityAPI)
            if DEBUG and int(Clock.t / DT) % 120 == 0:
                print(f"[dbg] t={Clock.t:.2f} PCB {p['id']} pos {np.round(r.get_world_pose()[0], 4)} v {np.round(r.get_linear_velocity(), 3)}")

    def spawn(self):
        yaw = math.radians(rng.choice(C.SPAWN_YAW_BASES_DEG) + rng.uniform(-C.SPAWN_YAW_JITTER_DEG, C.SPAWN_YAW_JITTER_DEG))
        y0 = (C.BELT_Y[0] + C.BELT_Y[1]) / 2
        pos = (C.SPAWN_X, y0 + rng.uniform(-C.SPAWN_JITTER_Y, C.SPAWN_JITTER_Y), PCB_Z + 0.0015)
        path = f"/World/PCBs/pcb_{self.n:04d}"
        cell_scene.add_pcb(self.stage, path, pos, yaw)
        self.pcbs.append(dict(id=self.n, path=path, rigid=None, state="belt", t_spawn=Clock.t, spawn_yaw=math.degrees(yaw)))
        self.n += 1

    def nearest(self, x, y):
        """(x, y) 에 가장 가까운 벨트 위 PCB (흡착 대상 찾기 / 정답 비교용)"""
        best = None
        for p in self.on_belt():
            q = p["rigid"].get_world_pose()[0]
            d = math.hypot(q[0] - x, q[1] - y)
            if best is None or d < best[0]:
                best = (d, p)
        return best


# ============================================================
# 비전 + 추적: 카메라 검출을 벨트 좌표 (s = x - 엔코더) 로 바꿔 쌓는다
# ============================================================
class Tracker:
    def __init__(self, feeder, mode, debug_dir=""):
        self.feeder, self.mode = feeder, mode
        self.tracks, self.next_id = [], 0
        self.next_shot = 0.0
        self.shots = 0
        self.debug_dir = Path(debug_dir) if debug_dir else None
        self.debug_saved = 0
        self.vis_ms = []
        if mode == "camera":
            import omni.replicator.core as rep
            self.rep = rep
            self.rp = rep.create.render_product(C.VISION_CAM_PRIM, C.CAM_RES)
            self.ann = rep.AnnotatorRegistry.get_annotator("rgb")
            self.ann.attach(self.rp)
        if self.debug_dir:
            self.debug_dir.mkdir(parents=True, exist_ok=True)

    def predict(self, tr, t):
        """추적 tr 의 시각 t 보드 자세 (x, y, z, yaw). 벨트는 일정 속도"""
        enc = self.feeder.encoder + C.BELT_SPEED * (t - Clock.t)
        return np.array([tr["s"] + enc, tr["y"], PCB_Z, tr["yaw"]])

    def step(self):
        self.tracks = [tr for tr in self.tracks if tr["s"] + self.feeder.encoder < C.BELT_X[1] and not tr.get("done")]
        if Clock.t < self.next_shot:
            return
        self.next_shot = Clock.t + C.CAM_PERIOD
        dets = self.capture()
        self.shots += 1
        for d in dets:
            s = d["x"] - self.feeder.encoder
            best = None
            for tr in self.tracks:
                dist = math.hypot(tr["s"] - s, tr["y"] - d["y"])
                if dist < C.TRACK_MATCH_DIST and (best is None or dist < best[0]):
                    best = (dist, tr)
            if best is None:
                self.tracks.append(dict(id=self.next_id, s=s, y=d["y"], yaw=d["yaw"], n=1, t_first=Clock.t, claimed=False))
                self.next_id += 1
            else:
                tr = best[1]
                n = tr["n"]
                tr["s"] = (tr["s"] * n + s) / (n + 1)
                tr["y"] = (tr["y"] * n + d["y"]) / (n + 1)
                tr["yaw"] = tr["yaw"] + K.wrap(d["yaw"] - tr["yaw"]) / (n + 1)
                tr["n"] = n + 1

    def capture(self):
        t0 = time.time()
        if self.mode == "gt":
            out = []
            for p in self.feeder.on_belt():
                b = pose4(p["rigid"])
                if C.VIS_ROI_X[0] <= b[0] <= C.VIS_ROI_X[1] and C.VIS_ROI_Y[0] <= b[1] <= C.VIS_ROI_Y[1]:
                    out.append(dict(x=b[0] + rng.normal(0, 0.0003), y=b[1] + rng.normal(0, 0.0003),
                                    yaw=b[3] + math.radians(rng.normal(0, 0.1)), full=True))
            return out
        self.rep.orchestrator.step(rt_subframes=2, pause_timeline=False, delta_time=0.0)
        img = np.asarray(self.ann.get_data())[:, :, :3]
        dbg = img.copy() if self.debug_dir and self.debug_saved < 12 else None
        if getattr(self, "cam", None) is None:
            self.cam = vision.CameraModel.from_calib()
        dets = [d for d in vision.detect(img, PCB_Z + 0.0011, self.cam, debug=dbg) if d["full"]]
        self.vis_ms.append((time.time() - t0) * 1000)
        if dbg is not None and dets:
            from PIL import Image
            Image.fromarray(dbg).save(self.debug_dir / f"vision_{self.debug_saved:02d}.png")
            self.debug_saved += 1
        return dets

    def candidates(self):
        """집을 후보: 두 번 이상 본 것, 아직 아무도 집으러 가지 않은 것. 하류(먼저 빠져나갈 것)부터"""
        c = [tr for tr in self.tracks if tr["n"] >= 2 and not tr["claimed"]]
        return sorted(c, key=lambda tr: -tr["s"])


# ============================================================
# 트레이 컨테이너
# ============================================================
class Container:
    def __init__(self, stage, slots):
        self.stage, self.slots = stage, slots
        self.usd = SingleXFormPrim("/World/Container", name="container_usd")
        self.rigid = SingleRigidPrim("/World/Container", name="container")
        self.rigid.initialize()
        self.offset = 0.0
        self.filled, self.reserved = {}, set()
        self.ready, self.exchanges, self.mover = True, 0, None

    def free_slot(self):
        for i in range(len(self.slots)):
            if i not in self.filled and i not in self.reserved:
                return i
        return None

    def target(self, i):
        tx, ty, floor_top, yaw = self.slots[i]
        return np.array([tx + self.offset, ty, floor_top + C.PCB_BOTTOM_BELOW_ORIGIN, yaw])

    def full(self):
        return len(self.filled) == len(self.slots)

    def _place(self, offset):
        delta = offset - self.offset
        self.offset = offset
        pos = np.array([offset, 0.0, 0.0])
        self.rigid.set_world_pose(position=pos, orientation=np.array([1.0, 0, 0, 0]))
        self.usd.set_world_pose(position=pos, orientation=np.array([1.0, 0, 0, 0]))
        for p in self.filled.values():
            r = p["rigid"]
            q, o = r.get_world_pose()
            r.set_world_pose(position=np.array([q[0] + delta, q[1], q[2]]), orientation=o)
            r.set_linear_velocity(np.zeros(3))
            r.set_angular_velocity(np.zeros(3))

    def exchange(self, delay=0.0):
        """가득 찬 컨테이너를 빼고 빈 컨테이너를 들인다 (제너레이터). delay: 마지막 보드 자세를 잴 시간"""
        self.ready = False
        yield from wait(delay)
        while abs(self.offset - C.EXCHANGE_DX) > 1e-6:
            step = math.copysign(min(abs(C.EXCHANGE_DX - self.offset), C.EXCHANGE_SPEED * DT), C.EXCHANGE_DX - self.offset)
            self._place(self.offset + step)
            yield
        for p in self.filled.values():
            park(self.stage, p)
        self.filled.clear()
        yield
        while abs(self.offset) > 1e-6:
            step = math.copysign(min(abs(self.offset), C.EXCHANGE_SPEED * DT), -self.offset)
            self._place(self.offset + step)
            yield
        self.exchanges += 1
        self.ready = True


# ============================================================
# 그리퍼 (임시): 가상 흡착
# ============================================================
class VirtualSuction:
    mode = "virtual"

    def release_log(self, goal):
        p = self.held
        b = pose4(p["rigid"])
        p["release"] = dict(board_err_xy_mm=round(float(np.hypot(*(b[:2] - goal[:2]))) * 1000, 3),
                            gap_mm=round((b[2] - goal[2]) * 1000, 3), j3_comp_mm=round(SAG["comp"] * 1000, 4))
    """try_grip(): TCP 가 보드의 집는 자리 (GRIP_TOL 안) 에 있으면 지금 상대 자세 그대로 보드를 TCP 에 고정한다.
    step(): 매 스텝 보드를 TCP 자세로 옮긴다.  release(): 놓는다 (보드는 물리로 떨어진다)"""

    def __init__(self, robot):
        self.robot, self.held, self.rel = robot, None, None

    def try_grip(self, pcb):
        tcp = self.robot.tcp_actual()
        board = pose4(pcb["rigid"])
        want = K.tcp_for_board(board, K.ideal_rel())
        exy, ez = float(np.hypot(*(tcp[:2] - want[:2]))), abs(float(tcp[2] - want[2]))
        if exy > C.GRIP_TOL_XY or ez > C.GRIP_TOL_Z:
            return False, (exy, ez)
        c, s = math.cos(tcp[3]), math.sin(tcp[3])
        d = board[:2] - tcp[:2]
        self.rel = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], board[2] - tcp[2], K.wrap(board[3] - tcp[3])])
        self.held = pcb
        return True, (exy, ez)

    def release(self):
        p, self.held = self.held, None
        return p

    def step(self):
        if self.held is None:
            return
        b = K.board_from_tcp(self.robot.tcp_actual(), self.rel)
        r = self.held["rigid"]
        r.set_world_pose(position=b[:3], orientation=quat_z(b[3]))
        r.set_linear_velocity(np.zeros(3))
        r.set_angular_velocity(np.zeros(3))


class VacuumSuction:
    """그리퍼 세션의 VacuumGripper (컵 A/B Surface Gripper). VirtualSuction 과 같은 겉 인터페이스: try_grip / release / step / held / rel
    try_grip(): 흡착을 켜 두고 두 컵이 모두 붙었고 (judge == ok) 밀봉 검사를 통과하면 성공. 보드는 물리로 붙어 따라온다"""
    mode = "vacuum"

    def __init__(self, robot, robot_path="/World/scara"):
        sys.path.insert(0, str(C.GRIPPER_TOOLS))
        from vacuum_gripper import VacuumGripper
        self.robot, self.held, self.rel, self.on = robot, None, None, False
        self.vac = VacuumGripper(robot_path)
        self.vac.set_vacuum(C.VACUUM_KPA)
        self.rt_events = []
        self.vac.off()
        self.last = None

    def try_grip(self, pcb):
        if not self.on:
            self.vac.on()
            self.on = True
            self.rt_event("on")
        tcp = self.robot.tcp_actual()
        board = pose4(pcb["rigid"])
        want = K.tcp_for_board(board, K.ideal_rel())
        err = (float(np.hypot(*(tcp[:2] - want[:2]))), abs(float(tcp[2] - want[2])))
        j = self.vac.judge(pcb["path"])
        self.last = j
        if j != "ok":
            return False, err
        seal_ok, seal = K.seal_check(tcp, board)
        pcb["seal"] = seal
        if not seal_ok:                                  # 컵이 칩 밖에 걸침 -> 실제로는 샌다
            self.abort()
            pcb["seal_fail"] = True
            return False, err
        c, s = math.cos(tcp[3]), math.sin(tcp[3])
        d = board[:2] - tcp[:2]
        self.rel = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], board[2] - tcp[2], K.wrap(board[3] - tcp[3])])
        pcb["lip_gap_mm"] = round((tcp[2] - (board[2] + C.TCP_Z_ABOVE_BOARD)) * 1000, 3)
        pcb["j3_sag_mm"] = round(float(self.robot.q_meas()[2] - self.robot.q_cmd[2]) * 1000, 3)   # 실제 처짐 (측정 - 명령)
        self.held = pcb
        return True, err

    def abort(self):
        self.vac.off()
        self.on = False
        self.rt_event("off")

    # ---- 놓기 진단 (--release-trace) ----
    def rt_event(self, what):
        if not args.release_trace:
            return
        import traceback
        who = [f"{f.name}:{f.lineno}" for f in traceback.extract_stack()[-5:-2]]
        self.rt_events.append(dict(t=round(Clock.t, 4), what=what, by=who, held=None if self.held is None else self.held["id"]))

    def rt_step(self):
        if not args.release_trace:
            return
        if not hasattr(self, "rt_ring"):
            from collections import deque
            self.rt_ring, self.rt_cases, self.rt_open = deque(maxlen=int(1.5 / DT)), [], []
        p = self.held or getattr(self, "rt_focus", None)
        tcp = self.robot.tcp_actual()
        snap = dict(t=round(Clock.t, 4), on=self.on, held=None if self.held is None else self.held["id"],
                    status=self.vac.cup_status(), gripped={c: [g.split("/")[-1] for g in v] for c, v in self.vac.gripped().items()},
                    joints=self.vac.debug_state(omni.usd.get_context().get_stage())["joints"],
                    tcp_z_mm=round(float(tcp[2]) * 1000, 3), q3_mm=round(float(self.robot.q_meas()[2]) * 1000, 3),
                    q3_cmd_mm=round(float(self.robot.q_cmd[2]) * 1000, 3))
        if p is not None and p.get("rigid") is not None:
            b = pose4(p["rigid"]); v = p["rigid"].get_linear_velocity()
            snap.update(pcb=p["id"], board_z_mm=round(float(b[2]) * 1000, 3), board_minus_tcp_z_mm=round(float(b[2] - tcp[2]) * 1000, 3),
                        board_xy_from_tcp_mm=round(float(np.hypot(*(b[:2] - tcp[:2]))) * 1000, 3), board_vz_mmps=round(float(v[2]) * 1000, 2))
        for c in self.rt_open:
            c["after"].append(snap)
        done = [c for c in self.rt_open if Clock.t >= c["t_off"] + 0.6]
        for c in done:
            self.rt_open.remove(c)
            last = c["after"][-1]
            c["followed"] = bool(last.get("board_z_mm", 0) - c["before"][-1].get("board_z_mm", 0) > 5.0) if c["before"] else None
        self.rt_ring.append(snap)

    def rt_release(self, pcb):
        if not args.release_trace:
            return
        self.rt_focus = pcb
        self.rt_cases.append(dict(pcb=pcb["id"], t_off=Clock.t, before=list(self.rt_ring), after=[]))
        self.rt_open.append(self.rt_cases[-1])

    def release(self):
        p, self.held = self.held, None
        if args.release_trace:
            self.rt_release(p)
        self.abort()
        return p

    def release_safe(self, place):
        """진공 끄기 + 확인 (놓기 진단 2026-12-04, test_logs/*_release_diag_ref*).
        원인: 옮기는 동안 컵 하나가 떨어졌다 다시 붙기를 반복하고, 다시 붙는 순간(Closing)에 진공을 끄면
              상태는 Open 인데 보드가 컵에 붙은 채 남아 그리퍼를 따라 올라간다.
        1) 컵이 Closing 이면 끝날 때까지 (최대 0.12 s) 기다렸다가 끈다
        2) 끈 뒤 2 mm 천천히 올려 보드가 포켓에 남았는지 본다. 따라오면 다시 내려가 켰다 끄기 (다시 끄기만으로는 안 떨어졌다)"""
        p = self.held
        t0 = Clock.t
        while any(v == "Closing" for v in self.vac.cup_status().values()) and Clock.t - t0 < 0.12:
            yield
        waited = round(Clock.t - t0, 3)
        self.release()
        yield from wait(C.RELEASE_DWELL)
        z0 = float(pose4(p["rigid"])[2])
        q_place = self.robot.q_cmd.copy()
        q_up = ik_c(up(place, 0.002), q_place)
        tries = []
        for attempt in range(3):
            yield from self.robot.move_q(q_up, T=0.06)
            yield from wait(0.02)
            dz = float(pose4(p["rigid"])[2]) - z0
            tries.append(round(dz * 1000, 3))
            if dz < 0.0007:
                p["release_check"] = dict(ok=True, waited_closing_s=waited, retries=attempt, dz_mm=tries)
                if attempt:
                    print(f"[cell] 놓기 확인: PCB {p['id']} {attempt} 번 다시 해서 떨어짐 (들린 높이 {tries} mm)")
                return True
            print(f"[cell] 놓기 확인: PCB {p['id']} 가 컵에 붙어 따라옴 ({dz * 1000:.2f} mm), 다시 시도 {attempt + 1}")
            fail_trigger(f"release_stuck_pcb{p['id']}")
            yield from self.robot.move_q(q_place, T=0.06)
            if attempt == 1:                                  # 시험 결과: 다시 끄기만으로는 안 떨어지고, 켰다 끄면 떨어진다 -> 켰다 끄기를 먼저
                self.vac.off()
            else:
                self.vac.on()
                yield from wait(2 * DT)
                self.vac.off()
            self.rt_event(f"retry{attempt + 1}")
            yield from wait(0.05)
        p["release_check"] = dict(ok=False, waited_closing_s=waited, retries=3, dz_mm=tries)
        print(f"[cell] 놓기 확인 실패: PCB {p['id']} 가 계속 붙어 있음 {tries}")
        return False

    def board_in_tcp(self, pcb):
        tcp = self.robot.tcp_actual()
        b = pose4(pcb["rigid"])
        c, s = math.cos(tcp[3]), math.sin(tcp[3])
        d = b[:2] - tcp[:2]
        return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], b[2] - tcp[2], K.wrap(b[3] - tcp[3])])

    def step(self):
        """물리 (Surface Gripper 조인트) 가 들고 간다. 들고 있는 동안 보드-TCP 상대 자세 변화의 최대를 기록"""
        if self.held is None or self.rel is None:
            return
        d = self.board_in_tcp(self.held) - self.rel
        p = self.held
        if TRACE is not None and int(Clock.t / DT) % 10 == 0:        # 진단: 들고 있는 동안 상태 (CELL_TRACE=파일)
            q = self.robot.q_meas()
            TRACE.append(dict(t=round(Clock.t, 3), pcb=p["id"], d_mm=[round(float(v) * 1000, 3) for v in d[:3]], d_deg=round(math.degrees(d[3]), 3),
                              cups=self.vac.cup_status(), judge=self.vac.judge(p["path"]), q_cmd=[round(float(v), 5) for v in self.robot.q_cmd],
                              q=[round(float(v), 5) for v in q], qd_cmd=[round(float(v), 4) for v in self.robot.qd_cmd],
                              board=[round(float(v), 4) for v in pose4(p["rigid"])]))
        if float(np.hypot(d[0], d[1])) * 1000 > 2.0 and not p.get("drift_triggered"):
            p["drift_triggered"] = True
            fail_trigger(f"hold_drift_pcb{p['id']}")
        p["hold_drift_mm"] = max(p.get("hold_drift_mm", 0.0), float(np.hypot(d[0], d[1])) * 1000)
        p["hold_drift_z_mm"] = max(p.get("hold_drift_z_mm", 0.0), abs(float(d[2])) * 1000)
        p["hold_drift_deg"] = max(p.get("hold_drift_deg", 0.0), abs(math.degrees(d[3])))

    def release_log(self, goal):
        """진공을 끄기 직전: 보드 위치 오차 (목표 대비), 보드 아랫면 - 놓는 면 간격, TCP 속도, 관절 오차"""
        p = self.held
        b = pose4(p["rigid"])
        q, qd = self.robot.q_meas(), np.array(self.robot.art.get_joint_velocities())[self.robot.idx]
        J = (K.fk(q + qd * 1e-3) - K.fk(q)) / 1e-3
        p["release"] = dict(board_err_xy_mm=round(float(np.hypot(*(b[:2] - goal[:2]))) * 1000, 3),
                            board_err_yaw_deg=round(math.degrees(K.wrap(b[3] - goal[3])), 3),
                            gap_mm=round((b[2] - goal[2]) * 1000, 3),
                            tcp_speed_mmps=round(float(np.hypot(J[0], J[1])) * 1000, 3), tcp_vz_mmps=round(float(J[2]) * 1000, 3),
                            joint_err=[round(float(v), 5) for v in (q - self.robot.q_cmd)],
                            hold_drift_mm=round(p.get("hold_drift_mm", 0.0), 4), hold_drift_z_mm=round(p.get("hold_drift_z_mm", 0.0), 4),
                            hold_drift_deg=round(p.get("hold_drift_deg", 0.0), 4), j3_comp_mm=round(SAG["comp"] * 1000, 4))


# ============================================================
# SCARA
# ============================================================
class Scara:
    def __init__(self, world):
        self.art = world.scene.add(SingleArticulation("/World/scara", name="scara"))
        self._still_t, self._last_cmd, self._last_meas = 0.0, None, None
        self.idx, self.q_cmd, self.qd_cmd = None, None, np.zeros(4)

    def setup(self):
        self.idx = np.array([self.art.get_dof_index(n) for n in K.NAMES])
        self.q_cmd = np.array(self.art.get_joint_positions())[self.idx]

    def observe_sag(self):
        """측정 보정 (그리퍼 세션 권고): J3 명령이 0.15 s 넘게 그대로이고 측정 J3 도 움직이지 않을 때 (측정 - 명령) = 실제 처짐.
        수평 관절은 움직여도 된다 (J3 만 본다). 속도 측정값은 정지해도 0 이 아니게 나와서 위치 변화로 판단한다"""
        q = self.q_meas()
        if self.q_cmd is None or args.no_sag_measure:
            return
        same = self._last_cmd is not None and abs(self._last_cmd - self.q_cmd[2]) < 1e-9 and abs(self.qd_cmd[2]) < 1e-9
        still = self._last_meas is not None and abs(q[2] - self._last_meas) < 2e-7          # 한 스텝에 0.2 um 이하
        self._still_t = self._still_t + DT if (same and still) else 0.0
        self._last_cmd, self._last_meas = float(self.q_cmd[2]), float(q[2])
        if self._still_t >= 0.15:
            sag = float(q[2] - self.q_cmd[2])
            SAG["comp"] = sag if SAG["n"] == 0 else 0.95 * SAG["comp"] + 0.05 * sag
            SAG["n"] += 1
            SAG["last"] = sag

    def q_meas(self):
        return np.array(self.art.get_joint_positions())[self.idx]

    def tcp_actual(self):
        return K.fk(self.q_meas())

    def send(self, q, qd):
        self.q_cmd, self.qd_cmd = np.asarray(q, float), np.asarray(qd, float)
        self.art.apply_action(ArticulationAction(joint_positions=self.q_cmd, joint_velocities=self.qd_cmd, joint_indices=self.idx))

    def teleport(self, q):
        self.art.set_joint_positions(np.asarray(q, float), joint_indices=self.idx)
        self.art.set_joint_velocities(np.zeros(4), joint_indices=self.idx)
        self.send(q, np.zeros(4))

    def duration(self, q_goal):
        return K.min_jerk_duration(self.q_cmd, q_goal, args.speed)

    def move_q(self, q_goal, qd_goal=None, T=None):
        """지금 명령 (위치, 속도) 에서 q_goal (끝 속도 qd_goal) 까지 5차 궤적"""
        qd_goal = np.zeros(4) if qd_goal is None else np.asarray(qd_goal, float)
        if T is None:
            T = self.duration(q_goal) * (1.15 if np.any(np.abs(self.qd_cmd) > 1e-6) else 1.0)
        T = max(T, DT)
        traj = K.quintic(self.q_cmd, self.qd_cmd, q_goal, qd_goal, T)
        t = 0.0
        while t < T - 1e-9:
            t = min(t + DT, T)
            self.send(*traj(t))
            yield

    def move(self, pose):
        q = ik_c(pose, self.q_cmd)
        if q is None:
            raise RuntimeError(f"IK 실패: {np.round(pose, 4)}")
        yield from self.move_q(q)

    def settle(self, pose):
        t = 0.0
        while True:
            a = self.tcp_actual()
            e = (float(np.hypot(*(a[:2] - pose[:2]))), abs(float(a[2] - pose[2])), abs(math.degrees(K.wrap(a[3] - pose[3]))))
            if (e[0] < C.SETTLE_TOL_XY and e[1] < C.SETTLE_TOL_Z and e[2] < C.SETTLE_TOL_YAW_DEG) or t >= C.SETTLE_TIMEOUT:
                return e
            t += DT
            yield


# ============================================================
# 움직이는 PCB 집기
# ============================================================
T_DOWN, T_UP = 0.14, 0.12          # 벨트를 따라가며 내려가기 / 올라오기 (s)
GRIP_WINDOW = 0.15                 # 내려간 뒤 이 시간 안에 흡착이 돼야 한다 (s)
GRIP_ON_EARLY = -0.03              # 실제 흡착: 바닥 도착 0.03 s 뒤에 켠다 (내려가는 도중 1 mm 떨어져서 붙지 않게, 그리퍼 세션 권고).
                                   # 창 = 0.15 - 0.03 = 0.12 s 안에 재시도 간격 0.1 s 가 한 번 들어온다


def track_continuous(tracker, tr, t_i, q_i, step=0.02):
    """따라가는 구간(내려가기·흡착·올라오기) 동안 관절이 끊기지 않는지 미리 본다 (2026-12-04).
    J4 가 소프트 한계 근처에서 따라가기를 시작하면, 다음 스텝 IK 가 2π 넘어간 해를 골라 관절 튐 검사에 걸렸다
    (test_logs/20261204_083512_limits_new_v0.12, 추적 8)"""
    rel0 = K.ideal_rel()
    prev = q_i
    for tau in np.arange(step, T_DOWN + GRIP_WINDOW + T_UP + 1e-9, step):
        q = ik_c(K.tcp_for_board(tracker.predict(tr, t_i + tau), rel0), prev)
        if q is None or np.max(np.abs(q - prev)) > 0.3:
            return False
        prev = q
    return True


def plan_intercept(robot, tracker, tr):
    """추적 tr 을 만날 시각과 그때의 관절 (q, qd). 집기를 마치기 전에 집는 구간을 벗어나거나 관절이 끊기면 None.
    J4 는 같은 방향을 2π 다른 값으로도 낼 수 있어서, 지금 J4 기준 해가 따라가는 도중 한계에 걸리면 ±2π 해로 다시 계획한다"""
    for k in (0, -1, 1):
        seed = robot.q_cmd + np.array([0.0, 0.0, 0.0, 2 * math.pi * k])
        plan = _plan_intercept(robot, tracker, tr, seed)
        if plan is not None and track_continuous(tracker, tr, plan[0], plan[1]):
            return plan
    return None


def _plan_intercept(robot, tracker, tr, seed):
    rel0 = K.ideal_rel()
    x_now = tracker.predict(tr, Clock.t)[0]
    t_enter = Clock.t + max(0.0, (C.PICK_WINDOW_X[0] - x_now) / C.BELT_SPEED)
    T, t_i, q_i = 0.4, None, None
    for _ in range(6):
        t_i = max(Clock.t + T, t_enter)
        q_i = ik_c(up(K.tcp_for_board(tracker.predict(tr, t_i), rel0)), seed)
        if q_i is None:
            return None
        T_need = robot.duration(q_i) * 1.15 + 0.03
        if t_i - Clock.t >= T_need - 1e-3:
            break
        T = T_need
    t_end = t_i + T_DOWN + GRIP_WINDOW + T_UP
    if tracker.predict(tr, t_end)[0] > C.PICK_WINDOW_X[1]:
        return None
    q_h = ik_c(up(K.tcp_for_board(tracker.predict(tr, t_i + 0.01), rel0)), q_i)
    if q_h is None or ik_c(K.tcp_for_board(tracker.predict(tr, t_end), rel0), q_i) is None:
        return None
    return t_i, q_i, (q_h - q_i) / 0.01          # 만나는 순간의 관절 속도 = 벨트를 따라가는 속도


def track_pick(robot, tracker, gripper, feeder, tr, stats):
    """벨트를 따라가며 내려가서 흡착 -> 따라가며 올라온다 (제너레이터). 결과: 집은 PCB dict 또는 None"""
    rel0 = K.ideal_rel()
    t0 = Clock.t
    q_prev = robot.q_cmd.copy()
    got, gerr, t_lift = None, None, None
    while True:
        tau = Clock.t - t0 + DT
        if tau <= T_DOWN:
            s = tau / T_DOWN
            dz = C.TRAVEL_CLEAR * (1 - (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5))
        elif got is None and tau <= T_DOWN + GRIP_WINDOW:
            dz = 0.0
        else:
            if t_lift is None:
                t_lift = Clock.t
            s = min((Clock.t - t_lift + DT) / T_UP, 1.0)
            dz = C.TRAVEL_CLEAR * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)
        pose = up(K.tcp_for_board(tracker.predict(tr, Clock.t + DT), rel0), dz)
        q = ik_c(pose, q_prev)
        if q is None or (not args.no_jump_guard and np.max(np.abs(q - q_prev)) > 0.3):   # 한 스텝에 관절이 크게 튀면 (J4 뒤집힘 등) 그만둔다
            print(f"[cell] 따라가기 중단: 관절이 튐 {None if q is None else np.round(q - q_prev, 3)}")
            break
        robot.send(q, (q - q_prev) / DT)
        q_prev = q
        yield
        early = GRIP_ON_EARLY if gripper.mode == "vacuum" else DT
        if got is None and T_DOWN - early <= tau <= T_DOWN + GRIP_WINDOW + DT:
            b = tracker.predict(tr, Clock.t)
            near = feeder.nearest(b[0], b[1])
            if near is not None and near[0] < 0.01:
                ok, gerr = gripper.try_grip(near[1])
                if ok:
                    got = near[1]
                    got["state"] = "held"
                    got["t_grip"] = Clock.t
                    got["vision_err_mm"] = round(near[0] * 1000, 2)
                    got["vision_yaw_err_deg"] = round(math.degrees(K.wrap(tr["yaw"] - pose4(got["rigid"])[3])), 2)
                    got["grip_err_mm"] = round(gerr[0] * 1000, 2)
        if t_lift is not None and Clock.t - t_lift >= T_UP - 1e-9:
            break
    if got is None:
        if gripper.mode == "vacuum":
            gripper.abort()
            near = feeder.nearest(*tracker.predict(tr, Clock.t)[:2])
            if near is not None and near[1].get("seal_fail"):
                print(f"[cell] 밀봉 실패: 컵이 칩 밖에 걸침 {near[1].get('seal')}")
            elif gripper.last == "partial":
                print("[cell] 부분 흡착 (한 컵만 붙음): 불량 의심")
        e = None if gerr is None else [round(v * 1000, 2) for v in gerr]
        fail_trigger(f"grip_fail_track{tr['id']}")
        stats.events.append(dict(event="grip_fail", t=round(Clock.t, 3), t_start=round(t0, 3), track=tr["id"], err=e,
                                 why=("seal" if (gripper.mode == "vacuum" and near is not None and near[1].get("seal_fail")) else
                                      "partial" if (gripper.mode == "vacuum" and gripper.last == "partial") else "no_grip")))
        print(f"[cell] 흡착 실패 (추적 {tr['id']}, 오차 xy/z {e} mm)")
    return got


class Stats:
    def __init__(self):
        self.rows, self.events = [], []


def task(robot, gripper, feeder, tracker, container, stats, snap):
    rel0 = K.ideal_rel()
    y0 = (C.BELT_Y[0] + C.BELT_Y[1]) / 2
    ready = up(K.tcp_for_board(np.array([C.PICK_WINDOW_X[0] + 0.02, y0, PCB_Z, math.pi / 2]), rel0))
    yield from robot.move(ready)
    last_release = None
    while True:
        # ---- 집을 PCB 고르기: 하류부터, 집는 구간 안에서 만날 수 있는 것 ----
        plan, tr = None, None
        while plan is None:
            for c in tracker.candidates():
                plan = plan_intercept(robot, tracker, c)
                if plan is not None:
                    tr = c
                    break
            if plan is None:
                yield
        tr["claimed"] = True
        t_i, q_i, qd_i = plan
        t_start = Clock.t
        yield from robot.move_q(q_i, qd_i, T=t_i - Clock.t)          # 만나는 자리로 (벨트 속도로 도착)
        pcb = yield from track_pick(robot, tracker, gripper, feeder, tr, stats)
        tr["done"] = True
        if pcb is None:
            continue
        t_picked = Clock.t
        # ---- 놓기 ----
        slot = None
        while slot is None:
            slot = container.free_slot() if container.ready else None
            if slot is None:
                if np.any(np.abs(robot.qd_cmd) > 1e-6):
                    yield from robot.move_q(robot.q_cmd + robot.qd_cmd * 0.05, np.zeros(4), T=0.1)   # 멈춰서 기다린다
                else:
                    yield
        container.reserved.add(slot)
        goal = container.target(slot)
        goal[2] += C.PLACE_GAP
        place = K.tcp_for_board(goal, gripper.rel)
        snap.maybe("carry")
        q_above = ik_c(up(place), robot.q_cmd)
        yield from robot.move_q(q_above)
        yield from robot.move(place)
        err_place = yield from robot.settle(place)
        gripper.release_log(container.target(slot))
        if gripper.mode == "vacuum" and not args.no_release_guard:
            yield from gripper.release_safe(place)                   # 컵이 다시 붙는 중이면 기다렸다 끄고, 보드가 떨어졌는지 확인
        else:
            gripper.release()
            yield from wait(C.RELEASE_DWELL)
        t_release = Clock.t
        container.reserved.discard(slot)
        container.filled[slot] = pcb
        pcb["state"] = "placed"
        yield from robot.move(up(place))
        cycle = None if last_release is None else t_release - last_release
        last_release = t_release
        row = dict(pcb=pcb["id"], slot=slot, spawn_yaw_deg=round(pcb["spawn_yaw"], 1),
                   vision_err_mm=pcb.get("vision_err_mm"), vision_yaw_err_deg=pcb.get("vision_yaw_err_deg"), grip_err_mm=pcb.get("grip_err_mm"),
                   lip_gap_mm=pcb.get("lip_gap_mm"), j3_sag_mm=pcb.get("j3_sag_mm"),
                   pick_s=round(t_picked - t_start, 3), pick_to_release_s=round(t_release - t_start, 3),
                   cycle_s=None if cycle is None else round(cycle, 3), settle_err_place_mm=round(err_place[0] * 1000, 2), release=pcb.get("release"), release_check=pcb.get("release_check"), t_grip=round(pcb.get("t_grip", float("nan")), 3), t_release=round(t_release, 3), check=None)
        stats.rows.append(row)
        stats.events.append(dict(kind="check", at=t_release + C.CHECK_DELAY, row=row, rigid=pcb["rigid"], goal=container.target(slot)))
        if container.full():
            snap.maybe("container_full")
            container.mover = container.exchange(delay=C.CHECK_DELAY + 0.05)


def run_checks(stats):
    keep = []
    for e in stats.events:
        if e.get("kind") == "check" and Clock.t >= e["at"]:
            r = e["rigid"]
            if r is not None:
                b, g = pose4(r), e["goal"]
                row = e["row"]
                row["check"] = dict(xy_err_mm=round(float(np.hypot(*(b[:2] - g[:2]))) * 1000, 2),
                                    yaw_err_deg=round(math.degrees(K.wrap(b[3] - g[3])), 2), z_err_mm=round(float(b[2] - g[2]) * 1000, 2))
                if row["check"]["xy_err_mm"] > 0.3 or abs(row["check"]["z_err_mm"]) > 1.0:
                    fail_trigger(f"place_err_pcb{row['pcb']}")
                elif args.capture_success:
                    fail_trigger(f"ok_place_pcb{row['pcb']}")
                print(f"[cell] PCB {row['pcb']:3d} -> 칸 {row['slot']}  스폰 yaw {row['spawn_yaw_deg']:7.1f}  "
                      f"비전 오차 {row['vision_err_mm']} mm / {row['vision_yaw_err_deg']} deg  흡착 오차 {row['grip_err_mm']} mm  "
                      f"집기 {row['pick_s']:.2f} s  집기~놓기 {row['pick_to_release_s']:.2f} s  "
                      f"사이클 {row['cycle_s'] if row['cycle_s'] is not None else '-'} s  "
                      f"놓은 오차 {row['check']['xy_err_mm']:.2f} mm / {row['check']['yaw_err_deg']:+.2f} deg" + (f"  [놓기 직전 보드 오차 {row['release']['board_err_xy_mm']} mm, 간격 {row['release']['gap_mm']} mm]" if row.get('release') else ""))
        else:
            keep.append(e)
    stats.events = keep


class Capture:
    """문제 장면 기록: 정해진 시각 구간을 가까운 카메라로 찍어 프레임 PNG + GIF (재생은 0.5 배속). 시드가 같으면 같은 장면이 재현된다"""

    def __init__(self, window, folder, every, look, gripper, robot):
        self.windows = [] if not window else [(window[i], window[i + 1]) for i in range(0, len(window) - 1, 2)]
        self.window = bool(self.windows)
        self.every, self.gripper, self.robot = every, gripper, robot
        self.folder = Path(folder)
        self.frames, self.n, self.cur = {}, 0, None
        if not window:
            return
        import omni.replicator.core as rep
        self.rep = rep
        self.folder.mkdir(parents=True, exist_ok=True)
        lx, ly, lz = look or (C.PICK_WINDOW_X[0] + 0.05, (C.BELT_Y[0] + C.BELT_Y[1]) / 2, 0.03)
        cam = rep.create.camera(position=(lx + 0.20, ly - 0.32, lz + 0.20), look_at=(lx, ly, lz), focal_length=24.0,
                                clipping_range=(0.01, 100.0))
        self.rp = rep.create.render_product(cam, (960, 600))
        self.ann = rep.AnnotatorRegistry.get_annotator("rgb")
        self.ann.attach(self.rp)

    def enable_failures(self, pre=1.2, post=0.5):
        if args.capture_success:                                    # 성공 장면은 집기부터 놓기까지 보이게 더 길게
            pre = max(pre, 2.5)
        """실패 자동 기록 모드: 계속 찍어 최근 pre 초를 들고 있다가, trigger() 가 오면 post 초 더 찍고 앞뒤를 저장"""
        from collections import deque
        self.fail_mode, self.pre, self.post = True, pre, post
        self.ring = deque(maxlen=int(pre / (self.every * DT)) + 2)
        self.pending, self.saved = [], 0
        if not self.window:                                         # 카메라 준비 (구간 모드와 같은 것)
            self.windows, self.window = [], True
            import omni.replicator.core as rep
            self.rep = rep
            self.folder.mkdir(parents=True, exist_ok=True)
            lx, ly, lz = (C.PICK_WINDOW_X[0] + 0.05, (C.BELT_Y[0] + C.BELT_Y[1]) / 2, 0.03)
            cam = rep.create.camera(position=(lx + 0.20, ly - 0.32, lz + 0.20), look_at=(lx - 0.02, ly + 0.12, lz), focal_length=18.0,
                                    clipping_range=(0.01, 100.0))
            self.ann = rep.AnnotatorRegistry.get_annotator("rgb")
            self.ann.attach(rep.create.render_product(cam, (960, 600)))

    def trigger(self, name):
        if getattr(self, "fail_mode", False):
            if name.startswith("ok_"):
                self.ok_n = getattr(self, "ok_n", 0) + 1
                if self.ok_n > args.capture_success:
                    return
            self.pending.append(dict(name=name, t=Clock.t, frames=list(self.ring)))
            print(f"[cell] 장면 기록 시작: {name} (t={Clock.t:.2f} s)")

    def step(self, step_i):
        fail = getattr(self, "fail_mode", False)
        win = next((w for w in self.windows if w[0] <= Clock.t <= w[1]), None) if self.windows else None
        if (win is None and not fail) or step_i % self.every:
            return
        from PIL import Image, ImageDraw
        self.rep.orchestrator.step(rt_subframes=2, pause_timeline=False, delta_time=0.0)
        img = Image.fromarray(np.asarray(self.ann.get_data())[:, :, :3])
        q = self.robot.q_meas()
        cups = self.gripper.vac.cup_status() if getattr(self.gripper, "vac", None) is not None else {}
        held = self.gripper.held["id"] if self.gripper.held is not None else "-"
        txt = (f"t = {Clock.t:6.3f} s   J4 = {math.degrees(q[3]):7.1f} deg   J3 = {q[2] * 1000:5.1f} mm   "
               f"흡착 {self.gripper.mode}  컵 {cups}  들고 있는 PCB {held}")
        d = ImageDraw.Draw(img)
        d.rectangle([0, 0, 960, 26], fill=(0, 0, 0))
        try:
            from PIL import ImageFont
            font = ImageFont.truetype("/usr/share/fonts/truetype/nanum/NanumGothic.ttf", 15)
        except Exception:
            font = None
        d.text((8, 5), txt, fill=(255, 255, 255), font=font)
        if win is not None:
            out = self.folder / f"frame_{self.n:04d}_t{Clock.t:07.3f}.png"
            img.save(out)
            self.frames.setdefault(win, []).append(img)
            self.n += 1
        if fail:
            self.ring.append((Clock.t, img))
            for pnd in self.pending:
                pnd["frames"].append((Clock.t, img))
            for pnd in [x for x in self.pending if Clock.t >= x["t"] + self.post]:
                self.pending.remove(pnd)
                self._save(pnd)

    def _save(self, pnd):
        d = self.folder / f"{'ok' if pnd['name'].startswith('ok_') else 'fail'}_{self.saved:02d}_{pnd['name']}_t{pnd['t']:06.2f}"
        d.mkdir(parents=True, exist_ok=True)
        frames = pnd["frames"]
        for k, (t, im) in enumerate(frames):
            im.save(d / f"frame_{k:03d}_t{t:07.3f}.png")
        small = [im.resize((640, 400)) for _, im in frames]
        gif = "ok.gif" if pnd["name"].startswith("ok_") else "fail.gif"
        small[0].save(d / gif, save_all=True, append_images=small[1:], duration=int(self.every * DT * 1000 * 2), loop=0)
        sheet = [im.resize((320, 200)) for _, im in frames[::max(1, len(frames) // 12)]][:12]      # 한눈에 보는 낱장 (4 x 3)
        cs = __import__("PIL.Image", fromlist=["Image"]).new("RGB", (320 * 4, 200 * ((len(sheet) + 3) // 4)), "white")
        for k, im in enumerate(sheet):
            cs.paste(im, ((k % 4) * 320, (k // 4) * 200))
        cs.save(d / "contact_sheet.jpg", quality=85)
        self.saved += 1
        print(f"[cell] 장면 저장 {d} ({len(frames)} 장, 0.5 배속)")

    def finish(self):
        for pnd in list(getattr(self, "pending", [])):
            self._save(pnd)
        ms = int(self.every * DT * 1000 * 2)                       # 0.5 배속
        for (a, b), frames in self.frames.items():
            gif = self.folder / f"capture_t{a:05.1f}-{b:05.1f}.gif"
            small = [f.resize((640, 400)) for f in frames]
            small[0].save(gif, save_all=True, append_images=small[1:], duration=ms, loop=0)
            print(f"[cell] 장면 기록 {gif} ({len(frames)} 장, 0.5 배속)")


class Snap:
    def __init__(self, folder):
        self.folder = Path(folder) if folder else None
        self.done, self.pending = set(), []
        if self.folder:
            import omni.replicator.core as rep
            self.rep = rep
            self.folder.mkdir(parents=True, exist_ok=True)
            cam = rep.create.camera(position=(0.70, -1.15, 0.85), look_at=(-0.25, -0.06, 0.10))
            self.rp = rep.create.render_product(cam, (1280, 800))
            self.ann = rep.AnnotatorRegistry.get_annotator("rgb")
            self.ann.attach(self.rp)

    def maybe(self, name):
        if self.folder and name not in self.done:
            self.done.add(name)
            self.pending.append((Clock.t + (0.15 if name == "carry" else 0.0), name))

    def step(self, force=None):
        if not self.folder:
            return
        names = [n for t, n in self.pending if Clock.t >= t] + ([force] if force else [])
        self.pending = [(t, n) for t, n in self.pending if Clock.t < t]
        for n in names:
            self.rep.orchestrator.step(rt_subframes=24, pause_timeline=False, delta_time=0.0)
            from PIL import Image
            out = self.folder / f"{n}.png"
            Image.fromarray(np.asarray(self.ann.get_data())[:, :, :3]).save(out)
            print(f"[cell] 사진 {out}")


def main():
    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=DT)   # 화면 모드에서도 한 번에 물리 1 스텝 (렌더링 주기 = 물리 주기)
    stage = omni.usd.get_context().get_stage()
    world.scene.add_default_ground_plane(z_position=C.FLOOR_Z)
    slots = cell_scene.build_all(stage)
    robot = Scara(world)
    if not args.headless:
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=[0.70, -1.15, 0.85], target=[-0.25, -0.06, 0.10])
    world.reset()
    robot.setup()
    container = Container(stage, slots)
    feeder = Feeder(stage)
    tracker = Tracker(feeder, args.vision, args.vision_debug)
    gripper = VacuumSuction(robot) if (args.gripper or C.GRIPPER_MODE) == "vacuum" else VirtualSuction(robot)
    stats = Stats()
    snap = Snap(args.snapshot)
    y0 = (C.BELT_Y[0] + C.BELT_Y[1]) / 2
    q0 = ik_c(up(K.tcp_for_board(np.array([C.PICK_WINDOW_X[0] + 0.02, y0, PCB_Z, math.pi / 2]), K.ideal_rel())),
              np.array([0.6, 1.0, 0.0, 0.0]))
    robot.teleport(q0)
    job = task(robot, gripper, feeder, tracker, container, stats, snap)
    cap_dir = args.capture_dir or (str(Path(args.report).parent / "capture") if args.report else str(C.CELL_DIR / "out" / "capture"))
    capture = Capture(args.capture_window, cap_dir, args.capture_every, args.capture_look, gripper, robot)
    if args.capture_failures or args.capture_success:
        capture.enable_failures()
    CAPTURE[0] = capture
    step_i = 0
    wall0 = time.time()
    print(f"[cell] 시작: 흡착 {gripper.mode}, 로봇 {C.ROBOT_USD.name}, 벨트 {C.BELT_SPEED} m/s, 투입 간격 {C.SPAWN_INTERVAL} s, 비전 {args.vision}, 물리 {1 / DT:.0f} Hz")
    while app.is_running():
        feeder.step()
        tracker.step()
        if container.mover is not None:
            try:
                next(container.mover)
            except StopIteration:
                container.mover = None
                print(f"[cell] 컨테이너 교체 {container.exchanges} 회 완료 (t={Clock.t:.2f} s)")
        next(job)
        gripper.step()
        if hasattr(gripper, "rt_step"):
            gripper.rt_step()
        robot.observe_sag()
        step_i += 1
        capture.step(step_i)
        world.step(render=not args.headless)
        Clock.t = float(world.current_time)
        feeder.encoder = C.BELT_SPEED * Clock.t
        run_checks(stats)
        snap.step()
        if args.duration and Clock.t >= args.duration and (args.headless or args.quit_when_done):
            break
    snap.step(force="end")
    capture.finish()
    if args.release_trace and hasattr(gripper, "rt_cases"):
        Path(args.release_trace).write_text(json.dumps(dict(events=gripper.rt_events, cases=gripper.rt_cases), ensure_ascii=False, default=str))
        print(f"[cell] 놓기 진단 기록 {args.release_trace} (놓기 {len(gripper.rt_cases)} 번, 따라 올라감 {sum(1 for c in gripper.rt_cases if c.get('followed'))} 번)")
    if TRACE is not None:
        Path(os.environ["CELL_TRACE"]).write_text(json.dumps(TRACE, ensure_ascii=False))
        print(f"[cell] 진단 기록 {os.environ['CELL_TRACE']} ({len(TRACE)} 줄)")
    summary(stats, feeder, tracker, container, time.time() - wall0)
    app.close()


def summary(stats, feeder, tracker, container, wall):
    rows = [r for r in stats.rows if r["check"]]
    cyc = [r["cycle_s"] for r in rows if r["cycle_s"] is not None]
    s = dict(sim_time_s=round(Clock.t, 2), wall_time_s=round(wall, 1),
             spawned=feeder.n, placed=len(rows), missed=feeder.missed,
             grip_fail=sum(1 for e in stats.events if e.get("event") == "grip_fail"),
             exchanges=container.exchanges,
             throughput_per_min=round(len(rows) / Clock.t * 60, 1) if Clock.t else None,
             cycle_mean_s=round(float(np.mean(cyc)), 3) if cyc else None,
             pick_mean_s=round(float(np.mean([r["pick_s"] for r in rows])), 3) if rows else None,
             vision_err_max_mm=max((r["vision_err_mm"] or 0) for r in rows) if rows else None,
             vision_yaw_err_max_deg=max(abs(r["vision_yaw_err_deg"] or 0) for r in rows) if rows else None,
             place_xy_err_max_mm=max(r["check"]["xy_err_mm"] for r in rows) if rows else None,
             place_yaw_err_max_deg=max(abs(r["check"]["yaw_err_deg"]) for r in rows) if rows else None,
             gripper=args.gripper or C.GRIPPER_MODE, vacuum_kpa=C.VACUUM_KPA,
             lip_gap_mm_range=[min((r["lip_gap_mm"] for r in rows if r.get("lip_gap_mm") is not None), default=None), max((r["lip_gap_mm"] for r in rows if r.get("lip_gap_mm") is not None), default=None)],
             j3_comp_final_mm=round(SAG["comp"] * 1000, 4), j3_sag_samples=SAG["n"],
             release_gap_mm_range=[min((r["release"]["gap_mm"] for r in rows if r.get("release")), default=None), max((r["release"]["gap_mm"] for r in rows if r.get("release")), default=None)],
             release_board_err_max_mm=max((r["release"]["board_err_xy_mm"] for r in rows if r.get("release")), default=None),
             hold_drift_max_mm=max((r["release"].get("hold_drift_mm", 0) for r in rows if r.get("release")), default=None),
             camera_shots=tracker.shots, vision_ms_mean=round(float(np.mean(tracker.vis_ms)), 1) if tracker.vis_ms else None)
    print("[cell] 요약", json.dumps(s, ensure_ascii=False))
    if args.report:
        out = Path(args.report)
        out.parent.mkdir(parents=True, exist_ok=True)
        fails = [e for e in stats.events if e.get("event") == "grip_fail"]
        out.write_text(json.dumps(dict(summary=s, rows=stats.rows, grip_fails=fails), ensure_ascii=False, indent=2, default=str), encoding="utf-8")
        print(f"[cell] 보고서 {out}")


if __name__ == "__main__":
    main()
