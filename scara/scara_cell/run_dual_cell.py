"""4단계: 2모듈 그리퍼 셀 (run_scara_cell.py 를 바탕으로. 한 장 그리퍼 셀은 그대로 두고 비교 기준으로 쓴다)

벨트 위에 패널 배치대로 보드가 온다: 3 줄 x 2 열 (열 간격 31 mm, 줄 간격 58.7 mm, 불량 자리는 비움), 장마다 무작위로 틀어짐.
그리퍼: 샤프트 아래 브래킷 양 끝에 모듈 A / B (간격 31 mm 고정, 좁은 헤드), 모듈마다 승강·회전 (robot/scara_dual_gripper.usd).
- 옆 열 두 장의 집는 점 거리가 모듈 간격과 --pair-tol-mm 안이면 두 모듈로 동시에 집는다
- 아니면 한 모듈씩 집는다 (집지 않는 모듈은 15 mm 올린다). 놓기는 한 장씩 (놓지 않는 모듈은 올림)
실행 (항상 tools/run_test.sh 로): tools/run_test.sh 이름 dual --duration 30 --seed 1 --vision gt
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
ap.add_argument("--pick-window", type=float, nargs=2, default=None, help="집는 구역 x 범위 (상류 한계, 하류 한계) m. 기본 cell_config.PICK_WINDOW_X (벨트 위 표시도 따라감)")
ap.add_argument("--panel-interval", type=float, default=10.0, help="패널(최대 6 장) 투입 간격 s")
ap.add_argument("--defect", type=float, default=0.15, help="불량으로 빠진 자리 확률")
ap.add_argument("--tilt-deg", type=float, default=10.0, help="보드가 틀어지는 최대 각 (+-, 무작위)")
ap.add_argument("--jitter-mm", type=float, default=0.5, help="보드 위치 흐트러짐 (+-, x y 각각)")
ap.add_argument("--lane-pitch-mm", type=float, default=31.0)
ap.add_argument("--row-pitch-mm", type=float, default=58.7)
ap.add_argument("--pair-tol-mm", type=float, default=1.6, help="두 집는 점 거리 - 모듈 간격 이 안이면 동시에 집는다 (두 모듈이 반씩 나눔. 컵 A Ø5 여유 ±1.0 mm 에서 비전 오차 몫 0.2 mm 를 남긴 값)")
ap.add_argument("--cup-a-mm", type=float, default=None, help="컵 A 지름 mm (기본: robot/dual_gripper_params.json, Ø5). 6 이면 예전 Ø6 과 비교")
ap.add_argument("--no-pair", action="store_true", help="동시 집기를 끈다 (언제나 한 모듈씩)")
ap.add_argument("--no-release-guard", action="store_true", help="놓기 확인을 끈다 (고치기 전 동작 재현)")
ap.add_argument("--tray", choices=["pair", "old"], default="pair", help="pair: 2 열 x 3 줄, 열 간격 31 mm (= 모듈 간격, 두 장 동시 놓기). old: 예전 3 열 x 2 줄 (열 42 mm)")
ap.add_argument("--pair-place-tol-mm", type=float, default=1.0, help="두 장 동시 놓기 허용: 두 TCP 목표 거리 - 모듈 간격. 놓은 위치 오차는 이 값의 절반 정도 (포켓 여유 2 mm)")
ap.add_argument("--no-pair-place", action="store_true", help="두 장을 들고 있어도 한 장씩 놓는다 (비교용)")
ap.add_argument("--hold-wait", type=float, default=0.6, help="한 장만 들었을 때 다음 보드를 기다리는 최대 시간 s")
ap.add_argument("--second-max-wait", type=float, default=1.0, help="한 장을 든 채 두 번째 보드를 만나기까지 이보다 오래 걸리면 먼저 놓으러 간다 s")
ap.add_argument("--commit-ahead", type=float, default=1.0, help="두 모듈이 비어 있을 때 만날 시각이 이보다 멀면 아직 정하지 않는다 (짝 보드를 기다림) s")
ap.add_argument("--one-module", action="store_true", help="비교용: 모듈 A 하나만 쓴다 (집으면 바로 놓으러 감 = 한 장 그리퍼와 같은 방식)")
ap.add_argument("--alpha-max-deg", type=float, default=25.0, help="집기·놓기 때 모듈 회전 한도 (두 보드가 나란해야 31 mm 간격에서 안 부딪힌다)")
ap.add_argument("--report", type=str, default="")
args, _ = ap.parse_known_args()
if args.headless and args.duration <= 0:
    args.duration = 60.0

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

# ---------------- 2모듈 그리퍼 (4단계) ----------------
DP = json.loads((C.CELL_DIR / "robot" / "dual_gripper_params.json").read_text(encoding="utf-8"))
C.ROBOT_USD = C.CELL_DIR / "robot" / "scara_dual_gripper" / "scara_dual_gripper.usd"
ROBOT_RAISE = DP["robot_raise_m"]                       # 로봇 받침 (URDF 의 world_fixed 에 들어 있다)
C.TOOL_LENGTH = DP["tool_length_mm"] * 1e-3 - ROBOT_RAISE   # 기구학에서는 받침만큼 도구가 짧은 것과 같다
C.J3_SAG_COMP = (0.349 + DP["mass_tool_kg"]) * 9.81 / 20000.0
HALF = DP["pitch_m"] / 2
MOD_X = {"a": -HALF, "b": HALF}                         # 브래킷 x 위의 모듈 위치
HEAD_YAW = DP["head_yaw_rad"]                           # 모듈 TCP yaw = 브래킷 yaw + HEAD_YAW + 모듈 회전
LIFT_UP = DP["lift_m"][1]
GNAMES = ["lift_a", "lift_b", "mod_a_rot", "mod_b_rot"]
LI, RI = {"a": 4, "b": 5}, {"a": 6, "b": 7}             # q8 안의 승강 / 회전 위치
G_VMAX = np.array([0.2, 0.2, 10.0, 10.0])               # 그리퍼 축 최대 속도 (m/s, rad/s) - 가정값
G_AMAX = np.array([4.0, 4.0, 100.0, 100.0])             # 그리퍼 축 최대 가속도 - 가정값
PANEL = dict(rows=3, lanes=2, lane_pitch=args.lane_pitch_mm * 1e-3, row_pitch=args.row_pitch_mm * 1e-3,
             defect=args.defect, tilt=math.radians(args.tilt_deg), jitter=args.jitter_mm * 1e-3, interval=args.panel_interval)
ALPHA_MAX = math.radians(args.alpha_max_deg)
PAIR_TOL = args.pair_tol_mm * 1e-3
if args.tray == "pair":                                 # 트레이를 모듈 간격(31 mm)에 맞춰 2 열 x 3 줄로 (2026-12-04): 한 줄 두 칸에 두 장을 한 번에 놓는다
    C.TRAY_COLS_X = (C.CONTAINER_CENTER[0] - HALF, C.CONTAINER_CENTER[0] + HALF)     # 열 간격 = 모듈 간격 31 mm
    C.TRAY_WALL = 0.003                                 # 포켓 25 mm + 벽 3 mm x 2 = 31 mm (이웃 트레이 벽이 맞닿음)
    C.TRAY_ROWS_Y = (0.060, 0.1225, 0.185)              # 줄 간격 62.5 mm (포켓 57 + 벽 6)
    C.PLATE_SIZE = (0.090, 0.205, 0.010)
CUP_A_MM = args.cup_a_mm or DP["design"].get("cup_d_mm", {}).get("a", 5.996)
_ch, _half, _r, _cx = C.CUP_SEAL["a"]
C.CUP_SEAL = dict(C.CUP_SEAL, a=(_ch, _half, CUP_A_MM / 2, _cx))   # 밀봉 검사: 컵 A 반지름 (Ø5 -> RP2040 7 mm 안 여유 ±1.0 mm)                      # 두 보드 집는 점 거리 - 모듈 간격 이 안이면 동시에 집는다 (두 모듈이 반씩 나눠 가짐)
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
CAPTURE = [None]
DRIFT = [0]                      # 들고 가다 보드가 2 mm 넘게 밀린 횟수                 # 실패 자동 기록기 (main 에서 넣는다)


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
        self.rows, self.panels, self.defects, self.next_panel, self.next_row_enc = [], 0, 0, 0.2, 0.0

    def on_belt(self):
        return [p for p in self.pcbs if p["state"] == "belt" and p["rigid"] is not None]

    def step(self):
        # 패널 투입: 3 줄 x 2 열 (불량 자리는 비움). 줄 간격은 엔코더(벨트 이동 거리)로 정확히 맞춘다
        if not self.rows and Clock.t >= self.next_panel:
            for r in range(PANEL["rows"]):
                self.rows.append([lane for lane in range(PANEL["lanes"]) if rng.random() >= PANEL["defect"]])
                self.defects += PANEL["lanes"] - len(self.rows[-1])
            self.panels += 1
            self.next_panel = Clock.t + PANEL["interval"]
            self.next_row_enc = max(self.next_row_enc, self.encoder)
        if self.rows and self.encoder >= self.next_row_enc:
            lanes = self.rows.pop(0)
            y0 = (C.BELT_Y[0] + C.BELT_Y[1]) / 2
            for lane in lanes:
                j = PANEL["jitter"]
                y = y0 + (lane - (PANEL["lanes"] - 1) / 2) * PANEL["lane_pitch"] + rng.uniform(-j, j)
                yaw = -math.pi / 2 + rng.uniform(-PANEL["tilt"], PANEL["tilt"])     # 보드 +y (USB) 가 벨트 진행 방향 (+x)
                self.spawn_at(C.SPAWN_X + rng.uniform(-j, j), y, yaw)
            self.next_row_enc = self.encoder + PANEL["row_pitch"]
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

    def spawn_at(self, x, y, yaw):
        pos = (x, y, PCB_Z + 0.0015)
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
# 2모듈 흡착: 모듈 A / B 마다 컵 a(RP2040) + 컵 b(RF 실드) Surface Gripper. 모듈마다 진공을 따로 켜고 끈다
# ============================================================
class DualVacuum:
    mode = "dual"
    CUP_D = {"a": 5.0, "b": 7.995}          # main 에서 설계값·옵션으로 다시 정한다

    def __init__(self, robot, robot_path="/World/scara"):
        sys.path.insert(0, str(C.GRIPPER_TOOLS))
        import suction_configs as sc
        from isaacsim.robot.surface_gripper import GripperView
        from isaacsim.robot.surface_gripper._surface_gripper import GripperStatus
        self.GS = GripperStatus
        self.robot = robot
        self.views = {(m, c): GripperView(paths=f"{robot_path}/SurfaceGripper_{m.upper()}{c}") for m in "ab" for c in "ab"}
        coax = sum(sc.cup_limits(C.VACUUM_KPA, d_, mode="total")[0] for d_ in self.CUP_D.values())   # 컵마다 두 컵 흡착력의 합 (그리퍼 세션 set_vacuum(share=True) 와 같음)
        shear = sum(sc.cup_limits(C.VACUUM_KPA, d_, mode="total")[1] for d_ in self.CUP_D.values())
        for (m, c), v in self.views.items():
            v.set_surface_gripper_properties(coaxial_force_limit=[coax], shear_force_limit=[shear])
        self.held, self.rel, self.on, self.last = {"a": None, "b": None}, {"a": None, "b": None}, {"a": False, "b": False}, {"a": None, "b": None}
        self.vac = self                       # Capture 가 cup_status() 를 부른다
        for m in "ab":
            self.set(m, False)

    def set(self, m, on):
        for c in "ab":
            self.views[(m, c)].apply_gripper_action([1.0 if on else -1.0])
        self.on[m] = on

    def cup_status(self):
        return {f"{m.upper()}{c}": self.GS(v.get_surface_gripper_status()[0]).name for (m, c), v in self.views.items()}

    def held_txt(self):
        return " ".join(f"{m.upper()}:{p['id'] if p else '-'}" for m, p in self.held.items())

    def judge(self, m, path):
        hit = [path in list(self.views[(m, c)].get_gripped_objects()[0]) for c in "ab"]
        return "ok" if all(hit) else "partial" if any(hit) else "none"

    def try_grip(self, m, pcb):
        if not self.on[m]:
            self.set(m, True)
        tcp = self.robot.tcp_mod(m)
        board = pose4(pcb["rigid"])
        want = K.tcp_for_board(board, K.ideal_rel())
        err = (float(np.hypot(*(tcp[:2] - want[:2]))), abs(float(tcp[2] - want[2])))
        j = self.judge(m, pcb["path"])
        self.last[m] = j
        if j != "ok":
            return False, err
        seal_ok, seal = K.seal_check(tcp, board)
        pcb["seal"] = seal
        if not seal_ok:
            self.abort(m)
            pcb["seal_fail"] = True
            return False, err
        self.rel[m] = self.board_in_tcp(m, pcb)
        pcb["lip_gap_mm"] = round((tcp[2] - (board[2] + C.TCP_Z_ABOVE_BOARD)) * 1000, 3)
        pcb["module"] = m
        self.held[m] = pcb
        return True, err

    def abort(self, m):
        self.set(m, False)

    def release(self, m):
        p, self.held[m] = self.held[m], None
        self.abort(m)
        return p

    def board_in_tcp(self, m, pcb):
        tcp = self.robot.tcp_mod(m)
        b = pose4(pcb["rigid"])
        c, s = math.cos(tcp[3]), math.sin(tcp[3])
        d = b[:2] - tcp[:2]
        return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], b[2] - tcp[2], K.wrap(b[3] - tcp[3])])

    def step(self):
        for m, p in self.held.items():
            if p is None or self.rel[m] is None:
                continue
            d = self.board_in_tcp(m, p) - self.rel[m]
            if float(np.hypot(d[0], d[1])) * 1000 > 2.0 and not p.get("drift_triggered"):
                p["drift_triggered"] = True
                q = self.robot.q_meas()
                print(f"[cell] 들고 있던 보드가 밀림: 모듈 {m.upper()} PCB {p['id']} t={Clock.t:.3f} 밀림 {np.round(d[:3] * 1000, 1)} mm, "
                      f"컵 {self.cup_status()}, 다른 모듈 {self.held_txt()}, q {np.round(q, 4)}, q_cmd {np.round(self.robot.q_cmd, 4)}")
                fail_trigger(f"hold_drift_pcb{p['id']}")
                DRIFT[0] += 1
            p["hold_drift_mm"] = max(p.get("hold_drift_mm", 0.0), float(np.hypot(d[0], d[1])) * 1000)
            p["hold_drift_z_mm"] = max(p.get("hold_drift_z_mm", 0.0), abs(float(d[2])) * 1000)

    def release_log(self, m, goal):
        p = self.held[m]
        b = pose4(p["rigid"])
        p["release"] = dict(board_err_xy_mm=round(float(np.hypot(*(b[:2] - goal[:2]))) * 1000, 3),
                            board_err_yaw_deg=round(math.degrees(K.wrap(b[3] - goal[3])), 3),
                            gap_mm=round((b[2] - goal[2]) * 1000, 3), hold_drift_mm=round(p.get("hold_drift_mm", 0.0), 4),
                            j3_comp_mm=round(SAG["comp"] * 1000, 4))


# ============================================================
# SCARA + 2모듈 그리퍼 관절 (q8 = J1..J4, lift_a, lift_b, mod_a_rot, mod_b_rot)
# ============================================================
def mod_pose(q, m):
    """모듈 m 의 TCP 자세 (x, y, z, yaw). 브래킷 yaw = J1 + J2 + J4"""
    s = K.fk(q[:4])
    c, sn = math.cos(s[3]), math.sin(s[3])
    return np.array([s[0] + c * MOD_X[m], s[1] + sn * MOD_X[m], s[2] + q[LI[m]], s[3] + HEAD_YAW + q[RI[m]]])


def ik_job(targets, near, phi=None):
    """targets: {모듈: TCP 목표 (x, y, z, yaw)} 1 개 또는 2 개. 2 개면 샤프트 = 두 목표의 가운데, 브래킷 방향 = A -> B.
    1 개면 브래킷 yaw = phi. 목표에 없는 모듈은 올린다 (회전은 그대로). 결과 q8 또는 None"""
    if len(targets) == 2:
        pa, pb = targets["a"], targets["b"]
        d = pb[:2] - pa[:2]
        phi = math.atan2(d[1], d[0])
        sxy, z = (pa[:2] + pb[:2]) / 2, (pa[2] + pb[2]) / 2
    else:
        (m, p), = targets.items()
        sxy = p[:2] - MOD_X[m] * np.array([math.cos(phi), math.sin(phi)])
        z = p[2]
    q4 = ik_c(np.array([sxy[0], sxy[1], z, phi]), near[:4])
    if q4 is None:
        return None
    g = np.array(near[4:], float)
    for m in "ab":
        if m in targets:
            g[LI[m] - 4] = 0.0
            a = K.wrap(targets[m][3] - HEAD_YAW - phi)
            if abs(a) > ALPHA_MAX:                            # 든 보드는 브래킷과 직각(나란히)이어야 한다. 크게 돌리면 옆 모듈 보드와 겹친다
                return None
            g[RI[m] - 4] = a
        else:
            g[LI[m] - 4] = LIFT_UP
    return np.r_[q4, g]


def dur8(q0, q1, speed):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    t4 = K.min_jerk_duration(q0[:4], q1[:4], speed)
    d = np.abs(q1[4:] - q0[4:])
    tg = max(float(np.max(1.875 * d / (G_VMAX * speed))), float(np.max(np.sqrt(5.7735 * d / (G_AMAX * speed)))))
    return max(t4, tg)


class Scara:
    NAMES8 = list(K.NAMES) + GNAMES

    def __init__(self, world):
        self.art = world.scene.add(SingleArticulation("/World/scara", name="scara"))
        self._still_t, self._last_cmd, self._last_meas = 0.0, None, None
        self.idx, self.q_cmd, self.qd_cmd = None, None, np.zeros(8)

    def setup(self):
        self.idx = np.array([self.art.get_dof_index(n) for n in self.NAMES8])
        self.q_cmd = np.array(self.art.get_joint_positions())[self.idx]

    def observe_sag(self):
        q = self.q_meas()
        if self.q_cmd is None or args.no_sag_measure:
            return
        same = self._last_cmd is not None and abs(self._last_cmd - self.q_cmd[2]) < 1e-9 and abs(self.qd_cmd[2]) < 1e-9
        still = self._last_meas is not None and abs(q[2] - self._last_meas) < 2e-7
        self._still_t = self._still_t + DT if (same and still) else 0.0
        self._last_cmd, self._last_meas = float(self.q_cmd[2]), float(q[2])
        if self._still_t >= 0.15:
            sag = float(q[2] - self.q_cmd[2])
            SAG["comp"] = sag if SAG["n"] == 0 else 0.95 * SAG["comp"] + 0.05 * sag
            SAG["n"] += 1
            SAG["last"] = sag

    def q_meas(self):
        return np.array(self.art.get_joint_positions())[self.idx]

    def tcp_mod(self, m):
        return mod_pose(self.q_meas(), m)

    def send(self, q, qd):
        self.q_cmd, self.qd_cmd = np.asarray(q, float), np.asarray(qd, float)
        self.art.apply_action(ArticulationAction(joint_positions=self.q_cmd, joint_velocities=self.qd_cmd, joint_indices=self.idx))

    def teleport(self, q):
        self.art.set_joint_positions(np.asarray(q, float), joint_indices=self.idx)
        self.art.set_joint_velocities(np.zeros(8), joint_indices=self.idx)
        self.send(q, np.zeros(8))

    def duration(self, q_goal):
        return dur8(self.q_cmd, q_goal, args.speed)

    def move_q(self, q_goal, qd_goal=None, T=None):
        qd_goal = np.zeros(8) if qd_goal is None else np.asarray(qd_goal, float)
        if T is None:
            T = self.duration(q_goal) * (1.15 if np.any(np.abs(self.qd_cmd) > 1e-6) else 1.0)
        T = max(T, DT)
        traj = K.quintic(self.q_cmd, self.qd_cmd, q_goal, qd_goal, T)
        t = 0.0
        while t < T - 1e-9:
            t = min(t + DT, T)
            self.send(*traj(t))
            yield

    def settle_mod(self, m, pose):
        t = 0.0
        while True:
            a = self.tcp_mod(m)
            e = (float(np.hypot(*(a[:2] - pose[:2]))), abs(float(a[2] - pose[2])), abs(math.degrees(K.wrap(a[3] - pose[3]))))
            if (e[0] < C.SETTLE_TOL_XY and e[1] < C.SETTLE_TOL_Z and e[2] < C.SETTLE_TOL_YAW_DEG) or t >= C.SETTLE_TIMEOUT:
                return e
            t += DT
            yield


# ============================================================
# 움직이는 PCB 집기 (2모듈): 옆 열 두 장이 모듈 간격에 맞으면 동시에, 아니면 한 모듈씩 (나머지 모듈은 올림)
# ============================================================
T_DOWN, T_UP = 0.14, 0.12          # 벨트를 따라가며 내려가기 / 올라오기 (s)
GRIP_WINDOW = 0.15                 # 내려간 뒤 이 시간 안에 흡착이 돼야 한다 (s)
GRIP_ON_EARLY = -0.03              # 바닥 도착 0.03 s 뒤에 켠다 (그리퍼 세션 권고)


def smooth(s):
    s = min(max(s, 0.0), 1.0)
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


def job_targets(tracker, job, t, dz=0.0):
    rel0 = K.ideal_rel()
    return {m: up(K.tcp_for_board(tracker.predict(tr, t), rel0), dz) for m, tr in job["mods"].items()}


def job_x(tracker, job, t):
    return float(np.mean([tracker.predict(tr, t)[0] for tr in job["mods"].values()]))


def track_continuous(tracker, job, t_i, q_i, step=0.02):
    """따라가는 구간 동안 관절(J4 포함)이 끊기지 않는지 미리 본다 (한 장 셀과 같은 수정, 2026-12-04)"""
    prev = q_i
    for tau in np.arange(step, T_DOWN + GRIP_WINDOW + T_UP + 1e-9, step):
        q = ik_job(job_targets(tracker, job, t_i + tau), prev, job.get("phi"))
        if q is None or np.max(np.abs(q[:4] - prev[:4])) > 0.3 or np.max(np.abs(q[6:] - prev[6:])) > 0.3:
            return False
        prev = q
    return True


def plan_intercept(robot, tracker, job):
    """job 을 만날 시각과 그때의 q8, qd8. 구간을 벗어나거나 IK 가 안 되거나 따라가는 도중 관절이 끊기면 None.
    J4 는 2π 다른 해도 있어서, 지금 J4 기준 해가 도중에 한계에 걸리면 ±2π 해로 다시 계획한다"""
    for k in (0, -1, 1):
        seed = robot.q_cmd.copy()
        seed[3] += 2 * math.pi * k
        plan = _plan_intercept(robot, tracker, job, seed)
        if plan is not None and track_continuous(tracker, job, plan[0], plan[1]):
            return plan
    return None


def _plan_intercept(robot, tracker, job, seed):
    x_now = job_x(tracker, job, Clock.t)
    if x_now > C.PICK_WINDOW_X[1]:
        return None
    t_enter = Clock.t + max(0.0, (C.PICK_WINDOW_X[0] - x_now) / C.BELT_SPEED)
    T, t_i, q_i = 0.4, None, None
    for _ in range(6):
        t_i = max(Clock.t + T, t_enter)
        q_i = ik_job(job_targets(tracker, job, t_i, C.TRAVEL_CLEAR), seed, job.get("phi"))
        if q_i is None:
            return None
        T_need = robot.duration(q_i) * 1.15 + 0.03
        if t_i - Clock.t >= T_need - 1e-3:
            break
        T = T_need
    t_end = t_i + T_DOWN + GRIP_WINDOW + T_UP
    if job_x(tracker, job, t_end) > C.PICK_WINDOW_X[1]:
        return None
    q_h = ik_job(job_targets(tracker, job, t_i + 0.01, C.TRAVEL_CLEAR), q_i, job.get("phi"))
    if q_h is None or ik_job(job_targets(tracker, job, t_end), q_i, job.get("phi")) is None:
        return None
    qd = (q_h - q_i) / 0.01
    qd[4:] = 0.0                                   # 그리퍼 축은 따라가는 동안 그대로
    return t_i, q_i, qd


def grasp_xy(tracker, tr, t):
    return K.tcp_for_board(tracker.predict(tr, t), K.ideal_rel())[:2]


def single_plan(robot, tracker, tr, m):
    """모듈 m 하나로 집기: 브래킷 방향 후보 (모듈 회전 0, 반대, 지금 방향) 중 가장 빨리 만나는 것"""
    tgt = K.tcp_for_board(tracker.predict(tr, Clock.t), K.ideal_rel())
    base = tgt[3] - HEAD_YAW
    best = None
    for phi in (base, K.fk(robot.q_cmd[:4])[3]):                 # 모듈 회전 0, 또는 지금 브래킷 방향 (회전이 ALPHA_MAX 안일 때만 IK 가 된다)
        job = dict(mods={m: tr}, phi=K.wrap(phi))
        plan = plan_intercept(robot, tracker, job)
        if plan is not None and (best is None or plan[0] < best[1][0]):
            best = (job, plan)
    return best


def choose_job(robot, tracker, gripper, stats):
    free = [m for m in ("a",) if gripper.held[m] is None] if args.one_module else [m for m in "ab" if gripper.held[m] is None]
    cands = tracker.candidates()
    for c in cands:
        if len(free) == 2 and not args.no_pair:
            seen = [o for o in tracker.tracks if o is not c and not o.get("claimed") and not o.get("done")]
            partner = next((o for o in seen if abs(o["s"] - c["s"]) < 0.015 and 0.015 < abs(o["y"] - c["y"]) < 0.05), None)
            if partner is not None and partner["n"] < 2:
                return None, None                         # 짝 보드를 한 번만 봤다: 한 번 더 볼 때까지 기다린다
            if partner is not None:
                d = float(np.hypot(*(grasp_xy(tracker, partner, Clock.t) - grasp_xy(tracker, c, Clock.t))))
                mism = abs(d - 2 * HALF)
                if "pair_mism_mm" not in c:
                    c["pair_mism_mm"] = partner["pair_mism_mm"] = round(mism * 1000, 2)
                    stats.pair_seen.append(c["pair_mism_mm"])
                if mism <= PAIR_TOL:
                    for ta, tb in ((c, partner), (partner, c)):
                        job = dict(mods={"a": ta, "b": tb}, phi=None)
                        plan = plan_intercept(robot, tracker, job)
                        if plan is not None:
                            return (job, plan) if plan[0] - Clock.t <= args.commit_ahead else (None, None)
        for m in free:
            best = single_plan(robot, tracker, c, m)
            if best is None:
                continue
            wait_s = best[1][0] - Clock.t
            if len(free) == 2 and not args.one_module and wait_s > args.commit_ahead:
                return None, None                         # 아직 멀다: 짝이 생길 수 있으니 정하지 않는다
            if len(free) == 2 or args.one_module or wait_s <= args.second_max_wait:
                return best
    return None, None


def track_pick(robot, tracker, gripper, feeder, job, stats):
    """벨트를 따라가며 내려가서 흡착 -> 따라가며 올라온다 (제너레이터). 결과: {모듈: 집은 PCB 또는 None}"""
    t0 = Clock.t
    q_prev = robot.q_cmd.copy()
    got = {m: None for m in job["mods"]}
    gerr, t_lift = {}, None
    while True:
        tau = Clock.t - t0 + DT
        all_got = all(v is not None for v in got.values())
        if tau <= T_DOWN:
            dz = C.TRAVEL_CLEAR * (1 - smooth(tau / T_DOWN))
        elif not all_got and tau <= T_DOWN + GRIP_WINDOW:
            dz = 0.0
        else:
            if t_lift is None:
                t_lift = Clock.t
            dz = C.TRAVEL_CLEAR * smooth((Clock.t - t_lift + DT) / T_UP)
        q = ik_job(job_targets(tracker, job, Clock.t + DT, dz), q_prev, job.get("phi"))
        if q is None or (not args.no_jump_guard and (np.max(np.abs(q[:4] - q_prev[:4])) > 0.3 or np.max(np.abs(q[6:] - q_prev[6:])) > 0.3)):
            print(f"[cell] 따라가기 중단: 관절이 튐 {None if q is None else np.round(q - q_prev, 3)}")
            break
        robot.send(q, (q - q_prev) / DT)
        q_prev = q
        yield
        if T_DOWN - GRIP_ON_EARLY <= tau <= T_DOWN + GRIP_WINDOW + DT:
            for m, tr in job["mods"].items():
                if got[m] is not None:
                    continue
                b = tracker.predict(tr, Clock.t)
                near = feeder.nearest(b[0], b[1])
                if near is not None and near[0] < 0.01:
                    ok, gerr[m] = gripper.try_grip(m, near[1])
                    if ok:
                        p = got[m] = near[1]
                        p["state"] = "held"
                        p["t_grip"] = Clock.t
                        p["vision_err_mm"] = round(near[0] * 1000, 2)
                        p["vision_yaw_err_deg"] = round(math.degrees(K.wrap(tr["yaw"] - pose4(p["rigid"])[3])), 2)
                        p["grip_err_mm"] = round(gerr[m][0] * 1000, 2)
        if t_lift is not None and Clock.t - t_lift >= T_UP - 1e-9:
            break
    for m, tr in job["mods"].items():
        if got[m] is not None:
            continue
        gripper.abort(m)
        near = feeder.nearest(*tracker.predict(tr, Clock.t)[:2])
        why = ("seal" if near is not None and near[1].get("seal_fail") else "partial" if gripper.last[m] == "partial" else "no_grip")
        e = None if m not in gerr else [round(v * 1000, 2) for v in gerr[m]]
        fail_trigger(f"grip_fail_{m}_track{tr['id']}")
        stats.events.append(dict(event="grip_fail", t=round(Clock.t, 3), t_start=round(t0, 3), track=tr["id"], module=m, err=e, why=why,
                                 pair=len(job["mods"]) == 2))
        print(f"[cell] 흡착 실패 (모듈 {m.upper()}, 추적 {tr['id']}, {why}, 오차 xy/z {e} mm)")
    return got


class Stats:
    def __init__(self):
        self.rows, self.events, self.jobs, self.pair_seen = [], [], [], []
        self.last_release = None


def release_safe(robot, gripper, m, pcb, tp, phi, q_place):
    """모듈 m 의 진공을 끄고 보드가 포켓에 남았는지 확인 (한 장 셀 VacuumSuction.release_safe 와 같은 방법).
    1) 그 모듈 컵이 Closing(다시 붙는 중)이면 최대 0.12 s 기다렸다 끈다
    2) 끈 뒤 2 mm 천천히 올려 보드가 남았는지 본다. 따라오면 다시 내려가 켰다 끄기 -> 다시 끄기 -> 켰다 끄기"""
    t0 = Clock.t
    while any(v == "Closing" for k, v in gripper.cup_status().items() if k[0] == m.upper()) and Clock.t - t0 < 0.12:
        yield
    waited = round(Clock.t - t0, 3)
    gripper.release(m)
    yield from wait(C.RELEASE_DWELL)
    z0 = float(pose4(pcb["rigid"])[2])
    q_up = ik_job({m: up(tp, 0.002)}, q_place, phi)
    tries = []
    for attempt in range(3):
        yield from robot.move_q(q_up, T=0.06)
        yield from wait(0.02)
        dz = float(pose4(pcb["rigid"])[2]) - z0
        tries.append(round(dz * 1000, 3))
        if dz < 0.0007:
            pcb["release_check"] = dict(ok=True, waited_closing_s=waited, retries=attempt, dz_mm=tries)
            if attempt:
                print(f"[cell] 놓기 확인: 모듈 {m.upper()} PCB {pcb['id']} {attempt} 번 다시 해서 떨어짐 (들린 높이 {tries} mm)")
            return True
        print(f"[cell] 놓기 확인: 모듈 {m.upper()} PCB {pcb['id']} 가 컵에 붙어 따라옴 ({dz * 1000:.2f} mm), 다시 시도 {attempt + 1}")
        fail_trigger(f"release_stuck_pcb{pcb['id']}")
        yield from robot.move_q(q_place, T=0.06)
        if attempt == 1:
            gripper.set(m, False)
        else:
            gripper.set(m, True)
            yield from wait(2 * DT)
            gripper.set(m, False)
        yield from wait(0.05)
    pcb["release_check"] = dict(ok=False, waited_closing_s=waited, retries=3, dz_mm=tries)
    print(f"[cell] 놓기 확인 실패: 모듈 {m.upper()} PCB {pcb['id']} 가 계속 붙어 있음 {tries}")
    return False


def wait_slot_free(robot, container, want):
    """want(container) 가 None 이 아닐 때까지 (컨테이너 교체 중이면) 들고 기다린다"""
    while True:
        got = want(container) if container.ready else None
        if got is not None:
            return got
        if np.any(np.abs(robot.qd_cmd) > 1e-6):
            yield from robot.move_q(robot.q_cmd + robot.qd_cmd * 0.05, np.zeros(8), T=0.1)
        else:
            yield


def free_pair(container):
    """한 줄에서 나란한 두 칸 (열 간격 = 모듈 간격). 2 열 트레이에서만"""
    if len(C.TRAY_COLS_X) != 2:
        return None
    for i in range(0, len(container.slots), 2):
        if all(j not in container.filled and j not in container.reserved for j in (i, i + 1)):
            return (i, i + 1)
    return None


def free_single(container):
    """한 장만 놓을 때: 짝이 이미 찬 칸을 먼저 채워 나란한 빈 두 칸을 남긴다"""
    free = [i for i in range(len(container.slots)) if i not in container.filled and i not in container.reserved]
    if not free:
        return None
    if len(C.TRAY_COLS_X) == 2:
        for i in free:
            if (i ^ 1) in container.filled or (i ^ 1) in container.reserved:
                return i
    return free[0]


def record_place(stats, container, snap, m, pcb, slot, t_release, err_place):
    container.reserved.discard(slot)
    container.filled[slot] = pcb
    pcb["state"] = "placed"
    cycle = None if stats.last_release is None else t_release - stats.last_release
    stats.last_release = t_release
    row = dict(pcb=pcb["id"], slot=slot, module=m, pick_kind=pcb.get("pick_kind"), place_kind=pcb.get("place_kind"), spawn_yaw_deg=round(pcb["spawn_yaw"], 1),
               vision_err_mm=pcb.get("vision_err_mm"), vision_yaw_err_deg=pcb.get("vision_yaw_err_deg"), grip_err_mm=pcb.get("grip_err_mm"),
               lip_gap_mm=pcb.get("lip_gap_mm"), seal=pcb.get("seal"),
               pick_s=round(pcb["t_picked"] - pcb["t_start"], 3), pick_to_release_s=round(t_release - pcb["t_start"], 3),
               cycle_s=None if cycle is None else round(cycle, 3), settle_err_place_mm=round(err_place[0] * 1000, 2), release=pcb.get("release"), release_check=pcb.get("release_check"),
               t_grip=round(pcb.get("t_grip", float("nan")), 3), t_release=round(t_release, 3), check=None)
    stats.rows.append(row)
    stats.events.append(dict(kind="check", at=t_release + C.CHECK_DELAY, row=row, rigid=pcb["rigid"], goal=container.target(slot)))


def place_pair(robot, gripper, container, stats, snap):
    """두 장을 한 줄 두 칸에 한 번에 놓는다. 못 하면 False (한 장씩 놓기로)"""
    pair = free_pair(container) if container.ready else None
    if pair is None:
        return False
    sa, sb = pair                                        # 모듈 A -> 왼쪽 열(작은 x), B -> 오른쪽 열: 브래킷 방향 0, 모듈 회전 0 근처
    goals = {m: container.target(sl) for m, sl in (("a", sa), ("b", sb))}
    for g in goals.values():
        g[2] += C.PLACE_GAP
    tps = {m: K.tcp_for_board(goals[m], gripper.rel[m]) for m in "ab"}
    mism = abs(float(np.hypot(*(tps["b"][:2] - tps["a"][:2]))) - 2 * HALF)
    if mism > args.pair_place_tol_mm * 1e-3:            # 두 보드가 컵에 붙은 자리가 서로 많이 다르면 한 장씩 (놓은 오차 = 약 절반)
        print(f"[cell] 동시 놓기 안 함: 두 TCP 목표 거리 오차 {mism * 1000:.2f} mm")
        return False
    q_above = ik_job({m: up(tps[m]) for m in "ab"}, robot.q_cmd)
    if q_above is None:
        return False
    container.reserved.update(pair)
    for m in "ab":
        gripper.held[m]["place_kind"] = "pair"
        gripper.held[m]["place_mismatch_mm"] = round(mism * 1000, 3)
    snap.maybe("carry")
    yield from robot.move_q(q_above)
    q_place = ik_job(tps, q_above)
    yield from robot.move_q(q_place)
    # 안착 확인: 두 모듈이 각자 목표에 정확히 갈 수는 없다 (간격 오차를 반씩 나눔) -> 명령한 자세에 멈췄는지를 같이 본다
    cmd = {m: mod_pose(q_place, m) for m in "ab"}
    t_s = 0.0
    while True:
        e = {}
        for m in "ab":
            a = robot.tcp_mod(m)
            e[m] = (float(np.hypot(*(a[:2] - cmd[m][:2]))), abs(float(a[2] - cmd[m][2]) - SAG["comp"]), abs(math.degrees(K.wrap(a[3] - cmd[m][3]))))
        if all(v[0] < C.SETTLE_TOL_XY and v[1] < C.SETTLE_TOL_Z and v[2] < C.SETTLE_TOL_YAW_DEG for v in e.values()) or t_s >= C.SETTLE_TIMEOUT:
            break
        t_s += DT
        yield
    err = {m: (float(np.hypot(*(cmd[m][:2] - tps[m][:2]))) + e[m][0], e[m][1], e[m][2]) for m in "ab"}
    pcbs = {m: gripper.held[m] for m in "ab"}
    for m in "ab":
        gripper.release_log(m, container.target(pair[0] if m == "a" else pair[1]))
    if args.no_release_guard:
        for m in "ab":
            gripper.release(m)
        yield from wait(C.RELEASE_DWELL)
    else:
        yield from release_safe_multi(robot, gripper, pcbs, tps, q_place)
    t_release = Clock.t
    for m, sl in (("a", sa), ("b", sb)):
        record_place(stats, container, snap, m, pcbs[m], sl, t_release, err[m])
    yield from robot.move_q(q_above)
    if container.full():
        snap.maybe("container_full")
        container.mover = container.exchange(delay=C.CHECK_DELAY + 0.05)
    return True


def release_safe_multi(robot, gripper, pcbs, tps, q_place):
    """두 모듈을 함께 끄고, 2 mm 들어 두 보드가 모두 남았는지 확인. 따라온 모듈만 다시 (release_safe 와 같은 순서)"""
    t0 = Clock.t
    while any(v == "Closing" for v in gripper.cup_status().values()) and Clock.t - t0 < 0.12:
        yield
    waited = round(Clock.t - t0, 3)
    for m in pcbs:
        gripper.release(m)
    yield from wait(C.RELEASE_DWELL)
    z0 = {m: float(pose4(p["rigid"])[2]) for m, p in pcbs.items()}
    q_up = ik_job({m: up(tps[m], 0.002) for m in pcbs}, q_place)
    tries = {m: [] for m in pcbs}
    stuck = list(pcbs)
    for attempt in range(3):
        yield from robot.move_q(q_up, T=0.06)
        yield from wait(0.02)
        for m in list(stuck):
            dz = float(pose4(pcbs[m]["rigid"])[2]) - z0[m]
            tries[m].append(round(dz * 1000, 3))
            if dz < 0.0007:
                stuck.remove(m)
                pcbs[m]["release_check"] = dict(ok=True, waited_closing_s=waited, retries=attempt, dz_mm=tries[m])
        if not stuck:
            return True
        print(f"[cell] 놓기 확인: 모듈 {[m.upper() for m in stuck]} 보드가 컵에 붙어 따라옴, 다시 시도 {attempt + 1}")
        fail_trigger("release_stuck_pair")
        yield from robot.move_q(q_place, T=0.06)
        for m in stuck:
            if attempt == 1:
                gripper.set(m, False)
            else:
                gripper.set(m, True)
        if attempt != 1:
            yield from wait(2 * DT)
            for m in stuck:
                gripper.set(m, False)
        yield from wait(0.05)
    for m in stuck:
        pcbs[m]["release_check"] = dict(ok=False, waited_closing_s=waited, retries=3, dz_mm=tries[m])
    return False


def place_all(robot, gripper, container, stats, snap):
    """들고 있는 보드를 트레이에 놓는다. 두 장이면 나란한 두 칸에 한 번에 (트레이 열 간격 = 모듈 간격), 안 되면 한 장씩 (놓지 않는 모듈은 올린 채)"""
    if all(gripper.held[m] is not None for m in "ab") and not args.no_pair_place:
        while not container.ready:                       # 교체 중이면 기다렸다가 동시 놓기를 시도
            if np.any(np.abs(robot.qd_cmd) > 1e-6):
                yield from robot.move_q(robot.q_cmd + robot.qd_cmd * 0.05, np.zeros(8), T=0.1)
            else:
                yield
        done = yield from place_pair(robot, gripper, container, stats, snap)
        if done:
            return
    for m in "ab":
        pcb = gripper.held[m]
        if pcb is None:
            continue
        pcb["place_kind"] = "single"
        slot = yield from wait_slot_free(robot, container, free_single)
        container.reserved.add(slot)
        goal = container.target(slot)
        goal[2] += C.PLACE_GAP
        tp = K.tcp_for_board(goal, gripper.rel[m])
        best = None
        for phi in (tp[3] - HEAD_YAW, K.fk(robot.q_cmd[:4])[3]):
            qa = ik_job({m: up(tp)}, robot.q_cmd, K.wrap(phi))
            if qa is not None:
                T = robot.duration(qa)
                if best is None or T < best[0]:
                    best = (T, K.wrap(phi), qa)
        if best is None:
            raise RuntimeError(f"놓기 IK 실패: 모듈 {m}, 칸 {slot}")
        _, phi, q_above = best
        snap.maybe("carry")
        yield from robot.move_q(q_above)
        q_place = ik_job({m: tp}, q_above, phi)
        yield from robot.move_q(q_place)
        err_place = yield from robot.settle_mod(m, tp)
        gripper.release_log(m, container.target(slot))
        if args.no_release_guard:
            gripper.release(m)
            yield from wait(C.RELEASE_DWELL)
        else:
            yield from release_safe(robot, gripper, m, pcb, tp, phi, q_place)   # 한 장 셀과 같은 놓기 확인 (2026-12-04)
        t_release = Clock.t
        record_place(stats, container, snap, m, pcb, slot, t_release, err_place)
        yield from robot.move_q(q_above)
        if container.full():
            snap.maybe("container_full")
            container.mover = container.exchange(delay=C.CHECK_DELAY + 0.05)


def task(robot, gripper, feeder, tracker, container, stats, snap):
    t_hold = None
    while True:
        free = [m for m in "ab" if gripper.held[m] is None]
        if not free or (args.one_module and gripper.held["a"] is not None):
            yield from place_all(robot, gripper, container, stats, snap)
            t_hold = None
            continue
        job, plan = choose_job(robot, tracker, gripper, stats)
        if job is None:
            if len(free) == 1 and t_hold is not None and Clock.t - t_hold > args.hold_wait:
                yield from place_all(robot, gripper, container, stats, snap)      # 다음 보드가 안 오면 한 장만 들고 간다
                t_hold = None
                continue
            yield
            continue
        kind = "pair" if len(job["mods"]) == 2 else "single"
        for tr in job["mods"].values():
            tr["claimed"] = True
        t_i, q_i, qd_i = plan
        t_start = Clock.t
        stats.jobs.append(dict(t=round(Clock.t, 3), kind=kind, mods=list(job["mods"]), tracks=[tr["id"] for tr in job["mods"].values()]))
        yield from robot.move_q(q_i, qd_i, T=t_i - Clock.t)          # 만나는 자리로 (벨트 속도로 도착, 쓰지 않는 모듈은 올리면서)
        got = yield from track_pick(robot, tracker, gripper, feeder, job, stats)
        for tr in job["mods"].values():
            tr["done"] = True
        stats.jobs[-1]["got"] = [m for m, p in got.items() if p is not None]
        for m, p in got.items():
            if p is not None:
                p["t_start"], p["t_picked"], p["pick_kind"] = t_start, Clock.t, kind
        n_held = sum(1 for p in gripper.held.values() if p is not None)
        if n_held == 1 and t_hold is None:
            t_hold = Clock.t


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
        held = self.gripper.held_txt()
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
    cell_scene.box(stage, "/World/robot_pedestal", (0.03, 0.0, C.TABLE_TOP_Z + ROBOT_RAISE / 2), (0.20, 0.17, ROBOT_RAISE), cell_scene.STEEL, collide=False)
    robot = Scara(world)
    if not args.headless:
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=[0.70, -1.15, 0.85], target=[-0.25, -0.06, 0.10])
    world.reset()
    robot.setup()
    container = Container(stage, slots)
    feeder = Feeder(stage)
    tracker = Tracker(feeder, args.vision, args.vision_debug)
    DualVacuum.CUP_D["a"] = CUP_A_MM
    gripper = DualVacuum(robot)
    stats = Stats()
    snap = Snap(args.snapshot)
    y0 = (C.BELT_Y[0] + C.BELT_Y[1]) / 2
    b0 = np.array([C.PICK_WINDOW_X[0] + 0.02, y0, PCB_Z, -math.pi / 2])
    t0_ = up(K.tcp_for_board(b0, K.ideal_rel()))
    q0 = ik_job({"a": t0_}, np.r_[0.6, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], phi=t0_[3] - HEAD_YAW)
    robot.teleport(q0)
    job = task(robot, gripper, feeder, tracker, container, stats, snap)
    cap_dir = args.capture_dir or (str(Path(args.report).parent / "capture") if args.report else str(C.CELL_DIR / "out" / "capture"))
    capture = Capture(args.capture_window, cap_dir, args.capture_every, args.capture_look, gripper, robot)
    if args.capture_failures or args.capture_success:
        capture.enable_failures()
    CAPTURE[0] = capture
    step_i = 0
    wall0 = time.time()
    print(f"[cell] 시작: 2모듈 그리퍼 (간격 {2 * HALF * 1000:.1f} mm), 로봇 {C.ROBOT_USD.name}, 벨트 {C.BELT_SPEED} m/s, 패널 {PANEL}, 동시 집기 {not args.no_pair and not args.one_module} (허용 {args.pair_tol_mm} mm), 컵 A Ø{CUP_A_MM:g} (밀봉 여유 ±{3.5 - CUP_A_MM / 2:.2f} mm), 모듈 하나만 {args.one_module}, 비전 {args.vision}, 물리 {1 / DT:.0f} Hz")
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
             camera_shots=tracker.shots, vision_ms_mean=round(float(np.mean(tracker.vis_ms)), 1) if tracker.vis_ms else None,
             panels=feeder.panels, defect_slots=feeder.defects,
             jobs_pair=sum(1 for j in stats.jobs if j["kind"] == "pair"), jobs_single=sum(1 for j in stats.jobs if j["kind"] == "single"),
             pair_both_ok=sum(1 for j in stats.jobs if j["kind"] == "pair" and len(j.get("got", [])) == 2),
             pairs_seen=len(stats.pair_seen), pairs_within_tol=sum(1 for v in stats.pair_seen if v <= args.pair_tol_mm),
             pair_mismatch_mm_mean=round(float(np.mean(stats.pair_seen)), 2) if stats.pair_seen else None,
             picked_pair=sum(1 for r in rows if r.get("pick_kind") == "pair"), picked_single=sum(1 for r in rows if r.get("pick_kind") == "single"),
             hold_drift_events=DRIFT[0], held_lost=sum(1 for p in feeder.pcbs if p.get("drift_triggered") and p["state"] != "placed"),
             release_retries=sum(1 for r in rows if (r.get("release_check") or {}).get("retries")),
             place_stuck=sum(1 for r in rows if r.get("check") and abs(r["check"]["z_err_mm"]) > 1.0),
             grip_fail_why={w: sum(1 for e in stats.events if e.get("event") == "grip_fail" and e.get("why") == w) for w in ("no_grip", "partial", "seal")},
             robot_speed=args.speed, belt_speed=C.BELT_SPEED, tray=args.tray,
             placed_pair=sum(1 for r in rows if r.get("place_kind") == "pair"), placed_single=sum(1 for r in rows if r.get("place_kind") == "single"))
    print("[cell] 요약", json.dumps(s, ensure_ascii=False))
    if args.report:
        out = Path(args.report)
        out.parent.mkdir(parents=True, exist_ok=True)
        fails = [e for e in stats.events if e.get("event") == "grip_fail"]
        out.write_text(json.dumps(dict(summary=s, rows=stats.rows, grip_fails=fails, jobs=stats.jobs, pair_mismatch_mm=stats.pair_seen), ensure_ascii=False, indent=2, default=str), encoding="utf-8")
        print(f"[cell] 보고서 {out}")


if __name__ == "__main__":
    main()
