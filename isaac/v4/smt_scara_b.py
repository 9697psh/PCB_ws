"""[미니 SMT 셀] 스카라 B (4 차, 2026-12-04): 멈추지 않는 벨트 (0.12 m/s) 에서 2 모듈 흡착 그리퍼로 따라가며 집기

사용자: "컨베이어 벨트는 계속 멈춤 없이 0.12m/s 로 이동하고, 로봇 b 는 빠르게 집을 수 있도록 해야 해. 그리고 그리퍼도 2 개 흡착 모듈로"
        "스카라 b 는 컨베이어와 엔코더 값, 그리고 각 pcb 판의 위치 정보를 바탕으로 픽앤 플레이스를 빠르게"

스카라 번들 (~/scara_cell/run_dual_cell.py) 을 우리 셀 좌표로 옮긴 것:
    로봇       scara_dual_gripper.usd (Epson GX4-A351 + 브래킷 양 끝 모듈 A / B, 간격 31 mm, 모듈마다 승강 15 mm + 회전)
    관절       q8 = J1..J4, lift_a, lift_b, mod_a_rot, mod_b_rot.  모듈 TCP yaw = 브래킷 yaw (J1+J2+J4) + HEAD_YAW + 모듈 회전
    추적기     컨베이어 카메라 (D455 컬러 자리, 0.1 s 마다) 검출 -> 벨트 좌표 s = x - 엔코더 로 바꿔 평균. 두 번 이상 본 것만 후보
    만나기     plan_intercept: 보드가 집는 구간 (SB_PICK_WINDOW_X) 에 있을 미래 시각에 벨트 속도로 도착하는 궤적 (5 차, 끝 속도 = 벨트)
    집기       track_pick: 벨트를 따라가며 내려가고 (0.14 s) 흡착 창 (0.15 s) 안에서 붙으면 따라가며 올라온다 (0.12 s)
    동시 집기  옆 보드가 모듈 간격 (31 mm) +- 1 mm 이면 두 모듈로 한 번에. 아니면 한 장씩 집어 두 장을 들고 트레이로 (왕복 절반)
    흡착       가상 (모듈 TCP 가 보드 위 허용 범위에 오면 FixedJoint). 번들의 Surface Gripper 는 씬에서 끈다
놓는 곳: 정상 트레이 레인의 채우는 자리 트레이 (6 칸). 다 차면 레인이 옮기고 새 트레이가 들어온다 (smt_tray_lane)
협동: 스카라 A 의 ok_drop 메시지를 받으면 집는 구간 입구 위에서 기다린다 (smt_bus). 집기 / 놓기 / 놓침을 버스에 낸다
"""

import json
import math

import numpy as np
import omni.usd
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.types import ArticulationAction

import cell_config_v4 as cfg
import smt_bus
import smt_perf
import smt_robot
import smt_scara
import smt_vision
from smt_scara import SC, wrap

smt, smt_d = cfg.smt, cfg.smt_d
MM = 0.001
DP = json.loads((smt_scara.SCARA_CELL / "robot" / "dual_gripper_params.json").read_text(encoding="utf-8"))
HALF = DP["pitch_m"] / 2
MOD_X = {"a": -HALF, "b": HALF}
HEAD_YAW = DP["head_yaw_rad"]
LIFT_UP = DP["lift_m"][1]
GNAMES = ["lift_a", "lift_b", "mod_a_rot", "mod_b_rot"]
LI, RI = {"a": 4, "b": 5}, {"a": 6, "b": 7}
G_VMAX = np.array([0.2, 0.2, 10.0, 10.0])               # 번들 가정값
G_AMAX = np.array([4.0, 4.0, 100.0, 100.0])
TOOL_LEN = DP["tool_length_mm"] * MM - DP["robot_raise_m"]   # 기구학 도구 길이 (받침 = 로봇 받침판 윗면, 번들과 같다)
SPEED = 2.0                  # 궤적 속도 / 가속도 배율 = 번들 한계 (계획 최대값 x 물리 상한 1.3)
TRAVEL_CLEAR = 0.022                                    # 옮길 때 / 따라가며 내려가기 전 높이 (번들 0.030)
T_DOWN, GRIP_WINDOW, T_UP = 0.28, 0.30, 0.24            # 번들 값
GRIP_ON_EARLY = -0.03
ALPHA_MAX = math.radians(25.0)                          # 모듈 회전 한도 (번들 기본)
PAIR_TOL = 0.0016                                       # 동시 집기 허용 (번들 최적값 1.6 mm, 2026-12-04 번들)
PAIR_PLACE_TOL = 0.0010                                 # 두 장 동시 놓기 허용: 두 TCP 목표 거리 - 모듈 간격 (번들 최적값 1.0 mm)
COMMIT_AHEAD, SECOND_MAX_WAIT, HOLD_WAIT = 1.0, 1.2, 0.8
CAM_PERIOD = 0.15                                       # 촬영 주기 (번들 0.10). 카메라 한 장 렌더 약 200 ms 라 늘렸다. 관심 구역 1.8 초에 12 장
TRACK_MATCH = 0.012
TRACK_GATE = 0.004
GRAB_TOL_XY, GRAB_TOL_Z = 0.005, 0.003                    # 4 차: 4 -> 5 mm (지름 6 ~ 8 mm 컵이 21 mm 폭 보드 위에서 5 mm 치우쳐도 붙는다고 본다. 놓을 때는 잡힌 상대 자세로 보정)
PICK_GAP, PLACE_GAP = 0.0005, 0.0012
SETTLE_XY, SETTLE_MAX = 0.0007, 0.25


def smooth(s):
    s = min(max(s, 0.0), 1.0)
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


def quintic(q0, v0, q1, v1, T):
    q0, v0, q1, v1 = [np.asarray(a, float) for a in (q0, v0, q1, v1)]
    a3 = (20 * (q1 - q0) - (8 * v1 + 12 * v0) * T) / (2 * T ** 3)
    a4 = (30 * (q0 - q1) + (14 * v1 + 16 * v0) * T) / (2 * T ** 4)
    a5 = (12 * (q1 - q0) - 6 * (v1 + v0) * T) / (2 * T ** 5)

    def at(t):
        t = min(max(t, 0.0), T)
        return (q0 + v0 * t + a3 * t ** 3 + a4 * t ** 4 + a5 * t ** 5,
                v0 + 3 * a3 * t ** 2 + 4 * a4 * t ** 3 + 5 * a5 * t ** 4)
    return at


def tcp_for_board(board, rel):
    bx, by, bz, byaw = board
    dx, dy, dz, dyaw = rel
    yaw = byaw - dyaw
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([bx - (c * dx - s * dy), by - (s * dx + c * dy), bz - dz, yaw])


class DualScara:
    NAMES8 = list(smt_scara.NAMES) + GNAMES

    def __init__(self, stage, prim, base, log=print, dt=1.0 / 60.0):
        self.stage, self.prim, self.log, self.dt = stage, prim, log, dt
        self.base = np.array(base, float)
        self.art = SingleArticulation(prim, name="scara_b")
        self.art.initialize()
        self.idx = np.array([self.art.get_dof_index(n) for n in self.NAMES8])
        self.q_cmd = np.array(self.art.get_joint_positions())[self.idx]
        self.qd_cmd = np.zeros(8)
        self.tcp_prim = {m: f"{prim}/mod_{m}_tcp" for m in "ab"}
        self.held = {"a": None, "b": None}
        self.joint = {"a": None, "b": None}
        self.rel = {"a": None, "b": None}
        self.n = 0
        self.alpha_margin = 0.0                                  # 계획할 때만 5 deg 여유 (Planner 가 바꾼다)
        self.dz, self.dyaw = 0.0, 0.0
        errs = []
        for m in "ab":
            p, yaw = self.tcp_actual(m)
            f = self.mod_pose(self.q_cmd, m)
            errs.append((float(np.hypot(*(p[:2] - f[:2]))), float(p[2] - f[2]), float(wrap(yaw - f[3]))))
        self.dz = float(np.mean([e[1] for e in errs]))
        self.dyaw = float(np.mean([e[2] for e in errs]))
        self.log(f"scara_b: 받침 {np.round(self.base, 3)}, 2 모듈 (간격 {2 * HALF * 1000:.1f} mm, 도구 {TOOL_LEN * 1000:.0f} mm), "
                 f"모듈 TCP 실제 - FK: xy {[round(e[0] * 1000, 1) for e in errs]} mm, z 보정 {self.dz * 1000:+.1f} mm, yaw 보정 {math.degrees(self.dyaw):+.1f} deg")

    # ---------- 기구학 (월드)
    def fk4(self, q):
        j1, j2, j3, j4 = [float(v) for v in q[:4]]
        x = -(SC.L1 * math.cos(j1) + SC.L2 * math.cos(j1 + j2))
        y = -(SC.L1 * math.sin(j1) + SC.L2 * math.sin(j1 + j2))
        return np.array([self.base[0] + x, self.base[1] + y, self.base[2] + SC.SHAFT_Z0 - j3 - TOOL_LEN, j1 + j2 + j4])

    def mod_pose(self, q, m):
        s = self.fk4(q)
        c, sn = math.cos(s[3]), math.sin(s[3])
        return np.array([s[0] + c * MOD_X[m], s[1] + sn * MOD_X[m], s[2] + q[LI[m]] + self.dz, s[3] + HEAD_YAW + q[RI[m]] + self.dyaw])

    def ik4(self, pose, near):
        x, y, z, yaw = [float(v) for v in pose]
        xa, ya = -(x - self.base[0]), -(y - self.base[1])
        c2 = (xa * xa + ya * ya - SC.L1 ** 2 - SC.L2 ** 2) / (2 * SC.L1 * SC.L2)
        if abs(c2) > 1.0:
            return None
        j3 = SC.SHAFT_Z0 - TOOL_LEN - (z - self.base[2])
        best = None
        for s in (1.0, -1.0):
            j2 = math.atan2(s * math.sqrt(max(0.0, 1 - c2 * c2)), c2)
            j1 = wrap(math.atan2(ya, xa) - math.atan2(SC.L2 * math.sin(j2), SC.L1 + SC.L2 * math.cos(j2)))
            base4 = wrap(yaw - j1 - j2)
            for k in range(-2, 3):
                j4 = base4 + 2 * math.pi * k
                q = np.array([j1, j2, j3, j4])
                if np.any(q < smt_scara.LO - 1e-9) or np.any(q > smt_scara.HI + 1e-9) or abs(j4) > smt_scara.HI[3] - SC.J4_SOFT_MARGIN:
                    continue
                cost = float(np.sum(np.abs(q - near[:4]) * np.array([1.0, 1.0, 0.0, 0.3])))
                if best is None or cost < best[0]:
                    best = (cost, q)
        return None if best is None else best[1]

    def ik_job(self, targets, near, phi=None):
        """targets: {모듈: TCP 목표 (x, y, z, yaw)} (번들 ik_job 과 같다). 결과 q8 또는 None"""
        targets = {m: np.array(p, float) for m, p in targets.items()}
        for p in targets.values():
            p[2] -= self.dz
            p[3] -= self.dyaw
        if len(targets) == 2:
            pa, pb = targets["a"], targets["b"]
            d = pb[:2] - pa[:2]
            phi = math.atan2(d[1], d[0])
            sxy, z = (pa[:2] + pb[:2]) / 2, (pa[2] + pb[2]) / 2
        else:
            (m, p), = targets.items()
            sxy = p[:2] - MOD_X[m] * np.array([math.cos(phi), math.sin(phi)])
            z = p[2]
        q4 = self.ik4(np.array([sxy[0], sxy[1], z, phi]), near[:4])
        if q4 is None:
            return None
        g = np.array(near[4:], float)
        for m in "ab":
            if m in targets:
                g[LI[m] - 4] = 0.0
                a = wrap(targets[m][3] - HEAD_YAW - phi)
                if abs(a) > ALPHA_MAX - self.alpha_margin:
                    return None
                g[RI[m] - 4] = a
            else:
                g[LI[m] - 4] = LIFT_UP
        return np.r_[q4, g]

    def duration(self, q_goal, speed=SPEED):
        d = np.abs(np.asarray(q_goal) - self.q_cmd)
        t4 = max(np.max(1.875 * d[:4] / (smt_scara.VMAX * speed)), np.max(np.sqrt(5.7735 * d[:4] / (smt_scara.AMAX * speed))), 0.02)
        tg = max(float(np.max(1.875 * d[4:] / (G_VMAX * speed))), float(np.max(np.sqrt(5.7735 * d[4:] / (G_AMAX * speed)))))
        return float(max(t4, tg))

    # ---------- 명령
    def q_meas(self):
        return np.array(self.art.get_joint_positions())[self.idx]

    def send(self, q, qd):
        self.q_cmd, self.qd_cmd = np.asarray(q, float), np.asarray(qd, float)
        self.art.apply_action(ArticulationAction(joint_positions=self.q_cmd, joint_velocities=self.qd_cmd, joint_indices=self.idx))

    def move_q(self, q_goal, qd_goal=None, T=None):
        qd_goal = np.zeros(8) if qd_goal is None else np.asarray(qd_goal, float)
        if T is None:
            T = self.duration(q_goal) * (1.15 if np.any(np.abs(self.qd_cmd) > 1e-6) else 1.0)
        T = max(T, self.dt)
        traj = quintic(self.q_cmd, self.qd_cmd, q_goal, qd_goal, T)
        t = 0.0
        while t < T - 1e-9:
            t = min(t + self.dt, T)
            self.send(*traj(t))
            yield

    def tcp_actual(self, m):
        mtx = omni.usd.get_world_transform_matrix(self.stage.GetPrimAtPath(self.tcp_prim[m]))
        t, r = mtx.ExtractTranslation(), mtx.ExtractRotationMatrix()
        return np.array([t[0], t[1], t[2]]), float(math.atan2(r[0][1], r[0][0]))

    def settle(self, m, pose):
        t = 0.0
        while t < SETTLE_MAX:
            p, _ = self.tcp_actual(m)
            if np.hypot(*(p[:2] - pose[:2])) < SETTLE_XY and abs(p[2] - pose[2]) < 0.0012:
                return t
            t += self.dt
            yield
        return t

    # ---------- 가상 흡착
    def attach(self, m, prim):
        self.n += 1
        self.joint[m] = f"{cfg.SMT_PRIM}_Joints/scara_b_{m}_{self.n}"
        rel = smt_robot.world_matrix(self.stage, prim) * smt_robot.world_matrix(self.stage, self.tcp_prim[m]).GetInverse()
        smt_robot.make_fixed_joint(self.stage, self.joint[m], self.tcp_prim[m], prim, rel)
        self.held[m] = prim
        p, yaw = self.tcp_actual(m)
        bp, byaw = smt_robot.pose_of(self.stage, prim)
        c, s = math.cos(yaw), math.sin(yaw)
        d = np.array(bp[:2]) - p[:2]
        self.rel[m] = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], bp[2] - p[2], wrap(math.radians(byaw) - yaw)])

    def detach(self, m):
        if self.joint[m] and self.stage.GetPrimAtPath(self.joint[m]):
            self.stage.RemovePrim(self.joint[m])
        prim, self.held[m], self.joint[m], self.rel[m] = self.held[m], None, None, None
        return prim


# ============================================================
# 추적기: 컨베이어 카메라 검출 -> 벨트 좌표 (s = x - 엔코더)
# ============================================================
class Tracker:
    def __init__(self, conveyor, cam, log, now, gt_noise=0.0003):
        self.cv, self.cam, self.log, self.now = conveyor, cam, log, now
        self.tracks, self.next_id = [], 0
        self.next_shot = 0.0
        self.shots, self.dets = 0, 0
        self.z_board = conveyor.top + smt_d.PICO_T * MM / 2        # 벨트 위 보드 원점 (판 두께 가운데)
        self.plane_z = conveyor.top + smt_d.PICO_T * MM             # 검출 면 (기판 윗면)
        self.rng = np.random.default_rng(5)
        self.gt_noise = gt_noise
        self.roi_x = (cfg.smt_world(smt.SB_CAM_ROI_X[0], 0)[0], cfg.smt_world(smt.SB_CAM_ROI_X[1], 0)[0])
        self.vis_err = []
        self.gated = 0
        self.lost = []
        self.saved = False

    def predict(self, tr, t):
        enc = self.cv.encoder + self.cv.speed * (t - self.now())
        return np.array([tr["s"] + enc, tr["y"], self.z_board, tr["yaw"]])

    def capture(self):
        if self.cam is None:                                    # 카메라 없이 (--no-camera): 실제 자세 + 잡음 0.3 mm / 0.1 deg (번들 gt 모드)
            out = []
            for b in self.cv.on_belt():
                p = b["pose"]
                if b["state"] == "belt" and self.roi_x[0] <= p[0] <= self.roi_x[1]:
                    out.append(dict(x=p[0] + self.rng.normal(0, self.gt_noise), y=p[1] + self.rng.normal(0, self.gt_noise),
                                    yaw=p[3] + math.radians(self.rng.normal(0, 0.1)), full=True))
            return out
        img = self.cam.capture()
        if img is None:
            return []
        dets = [d for d in smt_vision.detect_boards(img, self.cam, self.plane_z) if d["full"]]
        if not self.saved and dets:
            self.saved = True
            try:
                from PIL import Image
                out = cfg.CELL_DIR / "docs" / "media" / "cam_conveyor.png"
                dbg = img.copy()
                smt_vision.detect_boards(img, self.cam, self.plane_z, debug=dbg)
                Image.fromarray(dbg).save(out)
            except Exception:  # noqa: BLE001
                pass
        for d in dets:                                          # 판독 오차 (실제 보드와) 기록. 보드 좌표 차이는 원점 보정값을 정하려고
            near = self.cv.nearest(d["x"], d["y"])
            if near is not None and near[0] < 0.02:
                p = self.cv.pose(near[1])
                c, s_ = math.cos(p[3]), math.sin(p[3])
                dx, dy = d["x"] - p[0], d["y"] - p[1]
                self.vis_err.append((near[0] * 1000, math.degrees(wrap(d["yaw"] - p[3])), (c * dx + s_ * dy) * 1000, (-s_ * dx + c * dy) * 1000))
        return dets

    def step(self):
        now = self.now()
        enc = self.cv.encoder
        for tr in self.tracks:
            if tr["s"] + enc >= self.cv.end_x and not tr.get("done") and not tr.get("why_logged"):
                tr["why_logged"] = True
                self.lost.append(dict(track=tr["id"], n=tr["n"], claimed=tr["claimed"], why=tr.get("why", {})))
                self.log(f"스카라 B: 추적 {tr['id']} 를 집지 못하고 보냄 (본 횟수 {tr['n']}, 집으러 감 {tr['claimed']}, 계획 거절 {tr.get('why', {})})")
        self.tracks = [tr for tr in self.tracks if tr["s"] + enc < self.cv.end_x and not tr.get("done")]
        if now < self.next_shot:
            return
        self.next_shot = now + CAM_PERIOD
        dets = self.capture()
        self.shots += 1
        self.dets += len(dets)
        for d in dets:
            s = d["x"] - enc
            best = None
            for tr in self.tracks:
                dist = math.hypot(tr["s"] - s, tr["y"] - d["y"])
                if dist < TRACK_MATCH and (best is None or dist < best[0]):
                    best = (dist, tr)
            if best is None:
                tr = dict(id=self.next_id, s=s, y=d["y"], yaw=d["yaw"], n=1, t_first=now, claimed=False)
                self.tracks.append(tr)
                self.next_id += 1
                smt_bus.publish("conveyor_cam", "track_new", track=tr["id"], s=round(s, 4), y=round(d["y"], 4), yaw_deg=round(math.degrees(d["yaw"]), 1),
                                encoder=round(enc, 4))
            else:
                tr = best[1]
                if tr["claimed"]:                                   # 4 차: 집으러 간 보드는 고정 (팔이 가려 판독이 흔들리면 따라가던 목표가 바뀌어 IK 가 풀리지 않았다)
                    continue
                if tr["n"] >= 2 and best[0] > TRACK_GATE:            # 4 차: 두 번 이상 본 뒤에는 4 mm 넘게 벗어난 검출을 평균에 넣지 않는다 (최대 10 mm 오검출이 섞여 흡착이 5.9 mm 빗나갔다)
                    self.gated += 1
                    continue
                n = tr["n"]
                tr["s"] = (tr["s"] * n + s) / (n + 1)
                tr["y"] = (tr["y"] * n + d["y"]) / (n + 1)
                tr["yaw"] = tr["yaw"] + wrap(d["yaw"] - tr["yaw"]) / (n + 1)
                tr["n"] = n + 1

    def candidates(self):
        c = [tr for tr in self.tracks if tr["n"] >= 2 and not tr["claimed"]]
        return sorted(c, key=lambda tr: -tr["s"])


# ============================================================
# 계획: 만나기 / 집기 (번들 plan_intercept / single_plan / choose_job / track_pick)
# ============================================================
def grasp_rel(board_top_dz):
    """보드 원점의 모듈 TCP 좌표 (설계): TCP 가 보드 가운데 위 (윗면 + PICK_GAP), 보드 yaw = TCP yaw - 90 deg"""
    return np.array([0.0, 0.0, -(board_top_dz + PICK_GAP), -math.pi / 2])


class Planner:
    def __init__(self, robot, tracker, conveyor, top_dz):
        self.r, self.tk, self.cv = robot, tracker, conveyor
        self.rel0 = grasp_rel(top_dz)
        self.win = (cfg.smt_world(smt.SB_PICK_WINDOW_X[0], 0)[0], cfg.smt_world(smt.SB_PICK_WINDOW_X[1], 0)[0])

    def targets(self, job, t, dz=0.0):
        out = {}
        for m, tr in job["mods"].items():
            p = tcp_for_board(self.tk.predict(tr, t), self.rel0)
            p[2] += dz
            out[m] = p
        return out

    def job_x(self, job, t):
        return float(np.mean([self.tk.predict(tr, t)[0] for tr in job["mods"].values()]))

    def intercept(self, job, now):
        """5 차 (번들 2026-12-04 최적화): J4 는 2 pi 다른 해도 있어서 지금 J4 기준 해가 도중에 한계에 걸리면 +-2 pi 해로 다시 계획한다"""
        self.r.alpha_margin = math.radians(5.0)
        try:
            for k in (0, -1, 1):
                seed = self.r.q_cmd.copy()
                seed[3] += 2 * math.pi * k
                plan = self._intercept(job, now, seed)
                if plan is not None:
                    return plan
            return None
        finally:
            self.r.alpha_margin = 0.0

    def _why(self, job, reason):
        for tr in job["mods"].values():
            tr.setdefault("why", {})
            tr["why"][reason] = tr["why"].get(reason, 0) + 1
        return None

    def _intercept(self, job, now, seed):
        x_now = self.job_x(job, now)
        if x_now > self.win[1]:
            return self._why(job, "구간 지남")
        t_enter = now + max(0.0, (self.win[0] - x_now) / self.cv.speed)
        T, t_i, q_i = 0.35, None, None
        for _ in range(6):
            t_i = max(now + T, t_enter)
            q_i = self.r.ik_job(self.targets(job, t_i, TRAVEL_CLEAR), seed, job.get("phi"))
            while q_i is None and self.job_x(job, t_i + T_DOWN + GRIP_WINDOW + T_UP) <= self.win[1]:
                t_i += 0.1                                          # 5 차: 그 시각에 못 닿으면 (받침 바로 앞 최소 도달 안 / 구간 입구 끝) 더 늦은 시각을 찾는다
                q_i = self.r.ik_job(self.targets(job, t_i, TRAVEL_CLEAR), seed, job.get("phi"))
            if q_i is None:
                return self._why(job, "만나는 자리 IK")
            T_need = self.r.duration(q_i) * 1.15 + 0.03
            if t_i - now >= T_need - 1e-3:
                break
            T = max(T_need, t_i - now + 0.05)
        t_end = t_i + T_DOWN + GRIP_WINDOW + T_UP
        if self.job_x(job, t_end) > self.win[1]:
            return self._why(job, "끝나기 전 구간 지남")
        q_h = self.r.ik_job(self.targets(job, t_i + 0.01, TRAVEL_CLEAR), q_i, job.get("phi"))
        if q_h is None:
            return self._why(job, "따라가기 IK")
        q_prev = q_i                                                # 따라가는 동안 IK 해가 이어지는지 (팔꿈치 / J4 해가 바뀌면 관절이 튄다). 번들 track_continuous: 0.02 s 간격, 0.3 rad
        for tk in np.arange(t_i + 0.02, t_end + 1e-9, 0.02):
            qk = self.r.ik_job(self.targets(job, tk, 0.0), q_prev, job.get("phi"))
            if qk is None or np.max(np.abs(qk[:4] - q_prev[:4])) > 0.3 or np.max(np.abs(qk[6:] - q_prev[6:])) > 0.3:
                return self._why(job, "따라가는 중 IK" if qk is None else "팔꿈치 해 바뀜")
            q_prev = qk
        qd = (q_h - q_i) / 0.01
        qd[4:] = 0.0
        return t_i, q_i, qd

    def single(self, tr, m, now):
        tgt = tcp_for_board(self.tk.predict(tr, now), self.rel0)
        best = None
        for phi in (tgt[3] - HEAD_YAW, self.r.fk4(self.r.q_cmd)[3]):
            job = dict(mods={m: tr}, phi=wrap(phi))
            plan = self.intercept(job, now)
            if plan is not None and (best is None or plan[0] < best[1][0]):
                best = (job, plan)
        return best

    def choose(self, now, stats):
        free = [m for m in "ab" if self.r.held[m] is None]
        for c in self.tk.candidates():
            if len(free) == 2:
                seen = [o for o in self.tk.tracks if o is not c and not o.get("claimed") and not o.get("done")]
                partner = next((o for o in seen if abs(o["s"] - c["s"]) < 0.015 and 0.015 < abs(o["y"] - c["y"]) < 0.05), None)
                if partner is not None and partner["n"] >= 2:
                    ga = tcp_for_board(self.tk.predict(c, now), self.rel0)[:2]
                    gb = tcp_for_board(self.tk.predict(partner, now), self.rel0)[:2]
                    mism = abs(float(np.hypot(*(ga - gb))) - 2 * HALF)
                    stats["pair_seen"] += 1
                    if mism <= PAIR_TOL:
                        for ta, tb in ((c, partner), (partner, c)):
                            job = dict(mods={"a": ta, "b": tb}, phi=None)
                            plan = self.intercept(job, now)
                            if plan is not None:
                                return (job, plan) if plan[0] - now <= COMMIT_AHEAD else (None, None)
            for m in free:
                best = self.single(c, m, now)
                if best is None:
                    continue
                wait_s = best[1][0] - now
                if len(free) == 2 or wait_s <= SECOND_MAX_WAIT:
                    return best
        return None, None


def track_pick(robot, planner, conveyor, job, now, stats, log):
    """벨트를 따라가며 내려가서 흡착 -> 따라가며 올라온다 (제너레이터). 결과 {모듈: prim 또는 None}"""
    t0 = now()
    q_prev = robot.q_cmd.copy()
    got = {m: None for m in job["mods"]}
    closest = {}
    t_lift = None
    while True:
        tau = now() - t0 + robot.dt
        all_got = all(v is not None for v in got.values())
        if tau <= T_DOWN:
            dz = TRAVEL_CLEAR * (1 - smooth(tau / T_DOWN))
        elif not all_got and tau <= T_DOWN + GRIP_WINDOW:
            dz = 0.0
        else:
            if t_lift is None:
                t_lift = now()
            dz = TRAVEL_CLEAR * smooth((now() - t_lift + robot.dt) / T_UP)
        q = robot.ik_job(planner.targets(job, now() + robot.dt, dz), q_prev, job.get("phi"))
        if q is None or np.max(np.abs(q[:4] - q_prev[:4])) > 0.3 or np.max(np.abs(q[6:] - q_prev[6:])) > 0.3:
            log(f"스카라 B: 따라가기 중단 (관절이 튐 {None if q is None else np.round(q - q_prev, 3)})")
            break
        robot.send(q, (q - q_prev) / robot.dt)
        q_prev = q
        yield
        if T_DOWN - GRIP_ON_EARLY <= tau <= T_DOWN + GRIP_WINDOW + robot.dt:
            for m, tr in job["mods"].items():
                if got[m] is not None:
                    continue
                tcp, _ = robot.tcp_actual(m)
                near = conveyor.nearest(tcp[0], tcp[1])
                if near is None:
                    continue
                bp = conveyor.pose(near[1])
                want_z = bp[2] - planner.rel0[2]
                bestg = closest.get(m)
                if bestg is None or near[0] + abs(tcp[2] - want_z) < bestg[0] + abs(bestg[1]):
                    closest[m] = (near[0], tcp[2] - want_z, near[2]["id"])
                if near[0] < GRAB_TOL_XY and abs(tcp[2] - want_z) < GRAB_TOL_Z:
                    robot.attach(m, near[1])
                    got[m] = near[1]
                    near[2]["state"] = "held"
                    pr = planner.tk.predict(tr, now())
                    stats["vision_err_mm"].append(round(float(np.hypot(pr[0] - bp[0], pr[1] - bp[1])) * 1000, 2))
                    stats["grip_err_mm"].append(round(near[0] * 1000, 2))
        if t_lift is not None and now() - t_lift >= T_UP - 1e-9:
            break
    for m, tr in job["mods"].items():
        if got[m] is None:
            stats["grip_fail"] += 1
            c = closest.get(m)
            log(f"스카라 B: 흡착 실패 (모듈 {m.upper()}, 추적 {tr['id']}" + (f", 가장 가까웠던 보드 {c[2]}: xy {c[0] * 1000:.1f} mm, z {c[1] * 1000:+.1f} mm)" if c else ", 가까운 보드 없음)"))
    return got


# ============================================================
# 작업
# ============================================================
def scara_b_task(robot, conveyor, cam, book, lane, log, events, status=None, now=None):
    status = status if status is not None else {}
    stage = robot.stage
    tracker = Tracker(conveyor, cam, log, now)
    robot.tracker = tracker
    stats = dict(pair_seen=0, pairs=0, singles=0, grip_fail=0, vision_err_mm=[], grip_err_mm=[], cycle=[])
    robot.stats = stats
    expect = {"t": -1e9}
    smt_bus.subscribe("ok_drop", lambda m: expect.update(t=m["t"]))
    tray_z = cfg.smt_world(0, 0, smt.TRAY_LANE["z"][1] + smt.T_PICO)[2]
    planner = None
    t_hold = None
    win = (cfg.smt_world(smt.SB_PICK_WINDOW_X[0], 0)[0], cfg.smt_world(smt.SB_PICK_WINDOW_X[1], 0)[0])
    ready_xy = np.array([win[0] + 0.05, cfg.smt_world(0, (smt.CONVEYOR["y"][0] + smt.CONVEYOR["y"][1]) / 2)[1]])
    last_release = [None]
    held_t = {}

    def q_safe_z(m):
        """보드를 든 모듈 TCP 가 테이블 / 트레이 위를 지날 최저 높이: 트레이 윗면 + 12 mm + (TCP - 보드 아랫면)"""
        rel = robot.rel[m] if robot.rel[m] is not None else np.array([0, 0, -0.0065, 0])
        return tray_z + 0.012 - rel[2] + smt_d.PICO_T * MM / 2

    def place_pair():
        """5 차 (번들 place_pair): 두 모듈이 모두 들고 있으면 정상 트레이의 붙은 두 칸 (열 간격 30 mm) 에 한 번에 놓는다.
        두 TCP 목표 거리 - 모듈 간격 (31 mm) 이 PAIR_PLACE_TOL 을 넘거나 IK 가 안 되면 False (한 장씩 놓는다)"""
        if robot.held["a"] is None or robot.held["b"] is None:
            return False
        free = []
        for tray, asset, slot, pocket in book.candidates("OK"):
            if (tray, pocket) in book.used or (tray, pocket) in book.reserved:
                continue
            pos, yaw = book.seat(tray, asset, pocket)
            free.append((tray, asset, slot, pocket, np.array(pos, float), float(yaw)))
        best = None
        for fa in free:
            for fb in free:
                if fa is fb or fa[0] != fb[0] or abs(float(np.hypot(*(fa[4][:2] - fb[4][:2]))) - 0.030) > 0.004:
                    continue
                tps = {}
                for m, f in (("a", fa), ("b", fb)):
                    g = np.array([f[4][0], f[4][1], f[4][2] + PLACE_GAP, math.radians(f[5])])
                    tps[m] = tcp_for_board(g, robot.rel[m])
                mism = abs(float(np.hypot(*(tps["b"][:2] - tps["a"][:2]))) - 2 * HALF)
                if mism <= PAIR_PLACE_TOL and (best is None or mism < best[0]):
                    best = (mism, fa, fb, tps)
        if best is None:
            return False
        mism, fa, fb, tps = best
        q_above = robot.ik_job({m: tps[m] + np.array([0.0, 0.0, TRAVEL_CLEAR, 0.0]) for m in "ab"}, robot.q_cmd)
        q_place = robot.ik_job(tps, q_above) if q_above is not None else None
        if q_above is None or q_place is None:
            return False
        prims = {m: robot.held[m] for m in "ab"}
        bids = {m: conveyor.boards.get(prims[m], {}).get("id") or prims[m].split("/")[-1] for m in "ab"}
        for m, f in (("a", fa), ("b", fb)):
            book.reserve(f[0], f[3], bids[m])
        status.update(state="busy", task=f"{bids['a']}, {bids['b']} -> 정상 트레이 두 칸 한 번에")
        low = min(robot.mod_pose(robot.q_cmd, m)[2] - q_safe_z(m) for m in "ab")
        if low < 0:                                                   # 벨트에서 바로 대각선으로 가면 든 보드가 테이블 모서리에 걸린다: 곧게 먼저 올린다
            q_up = robot.q_cmd.copy()
            q_up[2] = max(0.0, q_up[2] + low)
            yield from robot.move_q(q_up)
        yield from robot.move_q(q_above)
        yield from robot.move_q(q_place)
        for m in "ab":
            yield from robot.settle(m, robot.mod_pose(robot.q_cmd, m))
        t_jobs = {m: conveyor.boards.get(prims[m], {}).get("t_job") for m in "ab"}
        for m in "ab":
            robot.detach(m)
            conveyor.remove(prims[m])
        yield from robot.move_q(robot.q_cmd, T=0.04)
        t_rel = now()
        for m, f in (("a", fa), ("b", fb)):
            tray, asset, slot, pocket, pos, yaw = f
            book.fill(tray, pocket, bids[m], prims[m])
            upos, _ = smt_robot.pose_of(stage, prims[m])
            err = np.array(upos) - pos
            ok = bool(np.hypot(err[0], err[1]) < 0.002 and abs(err[2]) < 0.004)
            cyc = None if last_release[0] is None else round(t_rel - last_release[0], 2)
            last_release[0] = t_rel
            stats["cycle"].append(cyc)
            stats["pair_place"] = stats.get("pair_place", 0) + 1
            events.append(dict(kind="placed", board_id=bids[m], disposition="OK", tray=tray, pocket=pocket, prim=prims[m], ok=ok, module=m, place_kind="pair",
                               offset_mm=[round(float(v) * 1000, 2) for v in err], sim_time=round(t_rel, 2)))
            smt_perf.mark("sb_place", board=bids[m], seconds=round(t_rel - t_jobs[m], 2) if t_jobs[m] is not None else None, interval=cyc)
            smt_bus.publish("scara_b", "sb_place", board_id=bids[m], module=m, pocket=pocket, tray=tray.split("/")[-1], ok=ok, place_kind="pair")
            log(f"스카라 B: {bids[m]} (모듈 {m.upper()}, 두 장 한 번에) -> 정상 트레이 {tray.split('/')[-1]} {pocket}: {'성공' if ok else '실패'} "
                f"(x {err[0] * 1000:+.1f} y {err[1] * 1000:+.1f} z {err[2] * 1000:+.1f} mm), 간격 차 {mism * 1000:.2f} mm")
        yield from robot.move_q(q_above)
        return True

    def place_all():
        if robot.held["a"] is not None and robot.held["b"] is not None:
            done = yield from place_pair()
            if done:
                return
        for m in "ab":
            prim = robot.held[m]
            if prim is None:
                continue
            seat = None
            while seat is None:
                seat = book.free_seat("OK")
                if seat is None:
                    status.update(state="wait", task="정상 트레이 (채우는 자리) 가 없다")
                    yield
            tray, asset, slot, pocket = seat
            bid = conveyor.boards.get(prim, {}).get("id") or prim.split("/")[-1]
            book.reserve(tray, pocket, bid)
            status.update(state="busy", task=f"{bid} -> 정상 트레이 {pocket}")
            pos, yaw = book.seat(tray, asset, pocket)
            goal = np.array([pos[0], pos[1], pos[2] + PLACE_GAP, math.radians(yaw)])
            tp = tcp_for_board(goal, robot.rel[m])
            best = None
            for phi in (tp[3] - HEAD_YAW, robot.fk4(robot.q_cmd)[3]):
                up_t = tp.copy()
                up_t[2] = max(tp[2] + TRAVEL_CLEAR, tray_z + 0.015 - robot.rel[m][2])
                qa = robot.ik_job({m: up_t}, robot.q_cmd, wrap(phi))
                if qa is not None:
                    T = robot.duration(qa)
                    if best is None or T < best[0]:
                        best = (T, wrap(phi), qa)
            if best is None:
                book.cancel(tray, pocket)
                raise RuntimeError(f"스카라 B: 놓기 IK 실패 (모듈 {m}, {pocket})")
            _, phi, q_above = best
            here = robot.mod_pose(robot.q_cmd, m)
            if here[2] < q_safe_z(m):                                     # 4 차: 벨트에서 바로 대각선으로 가면 든 보드가 테이블 모서리 (0.97 m) 에 걸려 팔이 끌려 내려갔다
                q_up = robot.q_cmd.copy()
                q_up[2] = max(0.0, q_up[2] - (q_safe_z(m) - here[2]))     # 그 자리에서 곧게 올린다 (J3 는 아래가 +)
                yield from robot.move_q(q_up)
            yield from robot.move_q(q_above)
            q_place = robot.ik_job({m: tp}, q_above, phi)
            yield from robot.move_q(q_place)
            yield from robot.settle(m, robot.mod_pose(robot.q_cmd, m))
            held_t[prim] = conveyor.boards.get(prim, {}).get("t_job")
            robot.detach(m)
            conveyor.remove(prim)
            yield from robot.move_q(robot.q_cmd, T=0.04)
            book.fill(tray, pocket, bid, prim)
            t_rel = now()
            upos, _ = smt_robot.pose_of(stage, prim)
            err = np.array(upos) - np.array(pos)
            ok = bool(np.hypot(err[0], err[1]) < 0.002 and abs(err[2]) < 0.004)
            cyc = None if last_release[0] is None else round(t_rel - last_release[0], 2)
            last_release[0] = t_rel
            stats["cycle"].append(cyc)
            events.append(dict(kind="placed", board_id=bid, disposition="OK", tray=tray, pocket=pocket, prim=prim, ok=ok, module=m,
                               offset_mm=[round(float(v) * 1000, 2) for v in err], sim_time=round(t_rel, 2)))
            t_job = conveyor.boards.get(prim, {}).get("t_job") if prim in conveyor.boards else held_t.pop(prim, None)
            smt_perf.mark("sb_place", board=bid, seconds=round(t_rel - t_job, 2) if t_job is not None else None, interval=cyc)   # 집으러 가기 시작 ~ 놓기 (수정 전과 같은 뜻)
            smt_bus.publish("scara_b", "sb_place", board_id=bid, module=m, pocket=pocket, tray=tray.split("/")[-1], ok=ok)
            log(f"스카라 B: {bid} (모듈 {m.upper()}) -> 정상 트레이 {tray.split('/')[-1]} {pocket}: {'성공' if ok else '실패'} "
                f"(x {err[0] * 1000:+.1f} y {err[1] * 1000:+.1f} z {err[2] * 1000:+.1f} mm)" + (f", 앞 장과 {cyc:.2f} 초" if cyc else ""))
            yield from robot.move_q(q_above)

    while True:
        if planner is None:                                         # 보드 높이 (부품 포함 윗면 - 원점) 는 첫 보드에서 잰다 (CAD 값과 같다)
            b = next((pr for pr, r in conveyor.boards.items() if r["state"] == "belt"), None)   # 내리막 위 (기울어 있음) 말고 벨트에 놓인 보드로
            if b is None:
                status.update(state="idle", task="보드 기다림")
                yield
                continue
            top_dz = smt_scara.top_of(stage, b) - smt_robot.pose_of(stage, b)[0][2]
            planner = Planner(robot, tracker, conveyor, top_dz)
            log(f"스카라 B: 보드 윗면 - 원점 {top_dz * 1000:.2f} mm, 집는 구간 x {win[0]:.3f} ~ {win[1]:.3f}, 벨트 {conveyor.speed} m/s")
        free = [m for m in "ab" if robot.held[m] is None]
        if not free:
            yield from place_all()
            t_hold = None
            continue
        job, plan = planner.choose(now(), stats)
        if job is None:
            if len(free) == 1 and t_hold is not None and now() - t_hold > HOLD_WAIT:
                yield from place_all()                                  # 다음 보드가 안 오면 한 장만 들고 간다
                t_hold = None
                continue
            if len(free) == 2 and now() - expect["t"] < 4.0:          # 스카라 A 가 보드를 놓았다: 집는 구간 입구 위에서 기다린다
                here = robot.fk4(robot.q_cmd)
                if np.hypot(here[0] - ready_xy[0], here[1] - ready_xy[1]) > 0.01:
                    tgt = {"a": np.array([ready_xy[0] - HALF, ready_xy[1], tray_z + 0.01, -math.pi / 2 + HEAD_YAW])}
                    qr = robot.ik_job(tgt, robot.q_cmd, -math.pi / 2)
                    if qr is not None:
                        status.update(state="ready", task="스카라 A 가 보낸 보드를 기다림")
                        yield from robot.move_q(qr)
                        continue
            status.update(state="idle", task="보드 기다림")
            yield
            continue
        kind = "pair" if len(job["mods"]) == 2 else "single"
        for tr in job["mods"].values():
            tr["claimed"] = True
        t_i, q_i, qd_i = plan
        status.update(state="busy", task=f"따라가며 집기 ({kind})")
        t_job = now()
        yield from robot.move_q(q_i, qd_i, T=t_i - now())
        got = yield from track_pick(robot, planner, conveyor, job, now, stats, log)
        for tr in job["mods"].values():
            tr["done"] = True
        stats["pairs" if kind == "pair" else "singles"] += 1
        for _m, _p in got.items():
            if _p and _p in conveyor.boards:
                conveyor.boards[_p]["t_job"] = t_job
        names = [conveyor.boards.get(p, {}).get("id", "?") for p in got.values() if p]
        smt_bus.publish("scara_b", "sb_pick", pick_kind=kind, modules=[m for m, p in got.items() if p], boards=names,
                        tracks=[tr["id"] for tr in job["mods"].values()])
        if sum(1 for p in robot.held.values() if p is not None) == 1 and t_hold is None:
            t_hold = now()
