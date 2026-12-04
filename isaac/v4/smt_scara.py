"""[미니 SMT 셀] 스카라 A / B (v4 3 차, 2026-12-03 밤. 1203 업데이트 3, 4, 5, 7 번)

로봇과 기구학은 스카라 번들 (scara_bundle_20261203: ~/scara_cell, ~/scara_description) 을 그대로 쓴다
    로봇 USD   ~/scara_description/urdf/scara_gripper/scara_gripper.usd  (Epson GX4-A351 + 흡착 그리퍼, 링크 충돌 없음)
    치수       ~/scara_cell/cell_config.py 의 L1 0.22, L2 0.13, SHAFT_Z0, TOOL_LENGTH (그리퍼 설계값), 관절 한도 / 속도 / 가속도
    IK / 궤적  ~/scara_cell/scara_kin.py 와 같은 식 (팔이 관절 0 에서 -x 로 뻗는다, 도구 yaw = j1 + j2 + j4, J4 는 지금 값에 가까운 같은 각)
    흡착       번들의 가상 흡착 방식 (TCP 가 물체 위 허용 범위에 오면 FixedJoint). 번들의 Surface Gripper 는 쓰지 않는다 (씬에서 끈다)

스카라 A (레일 위, 4 차 2026-12-04): 픽업 스테이션 카메라로 패널 자세를 읽고 (smt_vision) -> 정상 유닛을 바로 옆 내리막 위쪽에 놓는다
    (미끄러져 컨베이어에 무작위로) -> 수리 유닛을 AMR 1 에 -> 프레임 (NG 유닛이 붙은 채) 을 바로 옆 폐기함에. 프레임을 들자마자 스테이션을 비운다.
    팔 링크가 커팅 박스 위에 오지 않게 IK 해와 경로를 검사하고, 막히면 팔을 접고 동쪽으로 옮겨 돌린다 (ScaraArm.go_q)
스카라 B: smt_scara_b.py (2 모듈 그리퍼, 움직이는 벨트에서 추적 집기)
"""

import importlib.util
import math
from pathlib import Path

import numpy as np
import omni.usd
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim, SingleXFormPrim
from isaacsim.core.utils.types import ArticulationAction
from pxr import Gf, Usd, UsdGeom

import cell_config_v4 as cfg
import smt_perf
import smt_robot
import smt_zone

smt, smt_d = cfg.smt, cfg.smt_d
MM = 0.001

# ---------------- 스카라 번들의 설정값 (파일 이름이 우리 cell_config 와 같아서 경로로 읽는다)
SCARA_CELL = Path.home() / "scara_cell"
_spec = importlib.util.spec_from_file_location("scara_cell_config", SCARA_CELL / "cell_config.py")
SC = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(SC)
ROBOT_USD = SC.ROBOT_USD
ROBOT_USD_DUAL = SCARA_CELL / "robot" / "scara_dual_gripper" / "scara_dual_gripper.usd"   # 4 차: 스카라 B 2 모듈 그리퍼 (번들 run_dual_cell 과 같은 것)
GNAMES = ("lift_a", "lift_b", "mod_a_rot", "mod_b_rot")
import json as _json  # noqa: E402
DP = _json.loads((SCARA_CELL / "robot" / "dual_gripper_params.json").read_text(encoding="utf-8"))
MOD_X = {"a": -DP["pitch_m"] / 2, "b": DP["pitch_m"] / 2}   # 브래킷 x 위 모듈 자리 (번들 run_dual_cell 과 같다)
HEAD_YAW = DP["head_yaw_rad"]
LIFT_UP = DP["lift_m"][1]
ROBOT_RAISE = DP["robot_raise_m"]
TOOL_LEN_DUAL = DP["tool_length_mm"] * 0.001 - ROBOT_RAISE   # 기구학 도구 길이 (받침 = 받침판 윗면, 로봇은 30 mm 들려 있다)
NAMES = ("joint1", "joint2", "joint3", "joint4")
LO = np.array([SC.J_LIMIT[n][0] for n in NAMES])
HI = np.array([SC.J_LIMIT[n][1] for n in NAMES])
VMAX = np.array([SC.J_VMAX[n] for n in NAMES])
AMAX = np.array([SC.J_AMAX[n] for n in NAMES])
RAIL_VMAX, RAIL_AMAX = 1.5, 6.0          # 레일 (가정값, m/s, m/s^2). 4 차: 0.8 / 3.0 -> 1.5 / 6.0
SPEED = 4.0             # 궤적 속도 / 가속도 배율 = 번들 한계 (J_VMAX / J_AMAX 는 계획 최대값, 물리 쪽 관절 속도 상한 = 그 x 1.3).
#   5 차 (2026-12-04, 사용자 "스카라 한계값 참고해서 속도 올려"): 1.6 은 물리 상한 1.3 을 넘어 팔이 명령을 못 따라가 정착 대기로 시간을 잃었다 -> 상한 1.3 에 맞춘다.
#   (GX4 카탈로그 값은 확인하지 못했다: 매뉴얼 PDF 를 읽지 못함. 번들의 가정값을 상한으로 쓴다)
TRAVEL_UP = 0.022                        # 옮길 때 TCP 를 물건 윗면보다 이만큼 위로 (J3 0.15 m 안). 4 차: 0.045 -> 0.022 (오르내림 시간)
PICK_GAP = 0.0005                        # 집을 때 TCP 가 물건 윗면 위 이만큼
PLACE_GAP = 0.0015                       # 놓을 때 물건 아랫면이 자리 위 이만큼에서 흡착을 끊는다
GRAB_TOL = 0.004                         # TCP 가 집는 점에서 이 안이어야 붙는다 (번들 가상 흡착 3 mm + 처짐 여유)
SETTLE_XY, SETTLE_MAX = 0.0005, 0.3      # 4 차: 집기 전 TCP 정착 (번들 SETTLE_TOL_XY 0.5 mm, 최대 0.3 초)
DWELL = 0.03                             # 4 차: 0.08 -> 0.03 (번들 GRIP_DWELL / RELEASE_DWELL 0.05 보다 짧게: 가상 흡착)
# 4 차: 커팅 박스 금지 구역 (셀 mm, 바닥 면적 + 링크 반폭 45 mm). 팔 링크 위의 점이 여기 들어가면 그 자세 / 경로는 쓰지 않는다 (사용자 1 번: "검출기를 통과")
CUTBOX_KEEPOUT = (smt.X_CUT_BOX - smt_d.CB_SIZE[0] / 2 - 45.0, smt.X_CUT_BOX + smt_d.CB_SIZE[0] / 2 + 45.0,
                  smt.Y_LINE - smt_d.CB_SIZE[1] / 2 - 45.0, smt.Y_LINE + smt_d.CB_SIZE[1] / 2 + 45.0)
SAFE_TURN_X = smt.X_CUT_BOX + smt_d.CB_SIZE[0] / 2 + 45.0 + SC.L1 * 1000 + 10.0   # 이 x (셀 mm) 보다 동쪽에서는 팔꿈치 원 (반지름 L1) 이 금지 구역에 닿지 않는다


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def min_jerk_T(d, vmax, amax):
    d = np.abs(d)
    return float(max(np.max(1.875 * d / vmax), np.max(np.sqrt(5.7735 * d / amax)), 0.05))


class ScaraArm:
    """스카라 한 대. base: J1 축 아래 받침 윗면의 월드 자리 (레일이면 캐리지 0 자리), rail: (하한, 상한) m (x 방향) 또는 None
    움직이는 함수는 모두 제너레이터 (물리 한 스텝에 한 번 yield)"""

    def __init__(self, stage, prim, name, base, rail=None, log=print, dt=1.0 / 60.0, keepout=(), dual=False):
        self.stage, self.prim, self.name, self.log, self.dt = stage, prim, name, log, dt
        self.dual = bool(dual)                                    # 5 차: 2 모듈 그리퍼 (모듈 a / b, 쓰는 모듈만 내리고 다른 모듈은 15 mm 올린다)
        self.tool_len = TOOL_LEN_DUAL if self.dual else SC.TOOL_LENGTH
        self.mod = "a"
        self.held_m, self.joint_m = {"a": None, "b": None}, {"a": None, "b": None}
        self.keepout = [tuple(cfg.smt_world(k[0], k[2])[:2]) + tuple(cfg.smt_world(k[1], k[3])[:2]) for k in keepout]   # (x0, y0, x1, y1) 월드
        self.detours = 0
        self.base = np.array(base, dtype=float)
        self.rail = rail
        self.art = SingleArticulation(prim, name=name)
        self.art.initialize()
        names = list(NAMES) + (["rail"] if rail else [])
        self.idx = np.array([self.art.get_dof_index(n) for n in names])
        q = np.array(self.art.get_joint_positions())[self.idx]
        self.q = q.copy()                                         # 마지막 명령 (rad / m)
        self.n = 0
        if self.dual:
            self.gidx = np.array([self.art.get_dof_index(n) for n in GNAMES])
            self.g = np.array(self.art.get_joint_positions())[self.gidx]
        # 보정: 실제 TCP prim 자리와 FK 의 차이 (z, yaw) 를 잰다 (USD 원점 / 도구 길이 차이를 맞춘다)
        p, yaw = self.tcp_actual()
        f = self.fk(self.q)
        self.dz, self.dyaw = float(p[2] - f[2]), float(wrap(math.radians(yaw) - f[3]))
        self.log(f"{name}: 받침 {np.round(self.base, 3)}, 레일 {rail}, TCP 실제 {np.round(p, 4)} / FK {np.round(f[:3], 4)} "
                 f"(xy 차 {np.hypot(*(p[:2] - f[:2])) * 1000:.1f} mm, z 보정 {self.dz * 1000:+.1f} mm, yaw 보정 {math.degrees(self.dyaw):+.1f} deg)")

    # ---------- 기구학 (월드)
    def base_at(self, rail_q):
        return self.base + np.array([rail_q, 0.0, 0.0])

    def fk(self, q):
        j1, j2, j3, j4 = [float(v) for v in q[:4]]
        b = self.base_at(float(q[4]) if self.rail else 0.0)
        x = -(SC.L1 * math.cos(j1) + SC.L2 * math.cos(j1 + j2))
        y = -(SC.L1 * math.sin(j1) + SC.L2 * math.sin(j1 + j2))
        z = SC.SHAFT_Z0 - j3 - self.tool_len
        br = j1 + j2 + j4                                         # 브래킷 / 도구 방향
        if self.dual:                                             # 쓰는 모듈의 TCP: 브래킷 방향으로 MOD_X 만큼, 방향 + HEAD_YAW (모듈 회전 0)
            x += math.cos(br) * MOD_X[self.mod]
            y += math.sin(br) * MOD_X[self.mod]
            br += HEAD_YAW
        return np.array([b[0] + x, b[1] + y, b[2] + z + getattr(self, "dz", 0.0), br + getattr(self, "dyaw", 0.0)])

    def link_points(self, q, n=6):
        """링크 1 (받침 -> 팔꿈치), 링크 2 (팔꿈치 -> 샤프트) 위의 점 (월드 xy)"""
        j1, j2 = float(q[0]), float(q[1])
        b = self.base_at(float(q[4]) if self.rail else 0.0)
        e = b[:2] - SC.L1 * np.array([math.cos(j1), math.sin(j1)])
        t = e - SC.L2 * np.array([math.cos(j1 + j2), math.sin(j1 + j2)])
        ks = np.linspace(0.0, 1.0, n)
        return np.vstack([b[:2] + (e - b[:2]) * k for k in ks] + [e + (t - e) * k for k in ks])

    def q_clear(self, q):
        if not self.keepout:
            return True
        pts = self.link_points(q)
        for x0, y0, x1, y1 in self.keepout:
            if np.any((pts[:, 0] > x0) & (pts[:, 0] < x1) & (pts[:, 1] > y0) & (pts[:, 1] < y1)):
                return False
        return True

    def watch_keepout(self):
        """실제 (측정) 관절로 링크가 금지 구역에 들어갔는지 센다 (시험 기록용)"""
        q = np.array(self.art.get_joint_positions())[self.idx]
        self.watch_n = getattr(self, "watch_n", 0) + 1
        if not self.q_clear(q):
            self.watch_bad = getattr(self, "watch_bad", 0) + 1
        return getattr(self, "watch_bad", 0)

    def path_clear(self, q0, q1, n=16):
        return all(self.q_clear(q0 + (q1 - q0) * k) for k in np.linspace(0.0, 1.0, n))

    def ik(self, pose, q_near, rail_q=0.0):
        """pose (x, y, z, 도구 yaw rad) -> 관절 (4 개 + 레일). 못 닿으면 None"""
        x, y, z, yaw = [float(v) for v in pose]
        if self.dual:                                             # 모듈 TCP 목표 -> 샤프트 목표 (브래킷 방향 = 도구 방향 - HEAD_YAW)
            yaw = yaw - HEAD_YAW
            phi = yaw - self.dyaw
            x, y = x - MOD_X[self.mod] * math.cos(phi), y - MOD_X[self.mod] * math.sin(phi)
        b = self.base_at(rail_q)
        xa, ya = -(x - b[0]), -(y - b[1])
        c2 = (xa * xa + ya * ya - SC.L1 ** 2 - SC.L2 ** 2) / (2 * SC.L1 * SC.L2)
        if abs(c2) > 1.0:
            return None
        j3 = SC.SHAFT_Z0 - self.tool_len - (z - b[2] - self.dz)
        best = None
        for s in (1.0, -1.0):
            j2 = math.atan2(s * math.sqrt(max(0.0, 1 - c2 * c2)), c2)
            j1 = wrap(math.atan2(ya, xa) - math.atan2(SC.L2 * math.sin(j2), SC.L1 + SC.L2 * math.cos(j2)))
            base4 = wrap(yaw - self.dyaw - j1 - j2)
            for k in range(-2, 3):
                j4 = base4 + 2 * math.pi * k
                q = np.array([j1, j2, j3, j4])
                if np.any(q < LO - 1e-9) or np.any(q > HI + 1e-9) or abs(j4) > HI[3] - SC.J4_SOFT_MARGIN:
                    continue
                if self.keepout and not self.q_clear(np.append(q, rail_q) if self.rail else q):
                    continue                                       # 팔 링크가 커팅 박스 위에 오는 해는 쓰지 않는다
                cost = float(np.sum(np.abs(q - q_near[:4]) * np.array([1.0, 1.0, 0.0, 0.3])))
                if best is None or cost < best[0]:
                    best = (cost, q)
        if best is None:
            return None
        return np.append(best[1], rail_q) if self.rail else best[1]

    def solve(self, pose):
        """레일이 있으면 목표 x 에 캐리지를 맞추고 (닿지 않으면 조금씩 옮겨 본다)"""
        if not self.rail:
            return self.ik(pose, self.q)
        # 5 차 (사용자: "스카라만으로 갈 수 있는 곳은 레일을 쓰지 말고, 한계를 넘을 때만 레일로"): 지금 캐리지 자리부터, 가까운 자리 순으로 본다
        cur = float(self.q[4])
        ds = sorted({round(k * 0.025, 3) for k in range(-48, 49)}, key=abs)
        for d in ds:
            r = cur + d
            if r < self.rail[0] - 1e-9 or r > self.rail[1] + 1e-9:
                continue
            q = self.ik(pose, self.q, r)
            if q is not None:
                if abs(d) > 1e-9:
                    self.rail_moves = getattr(self, "rail_moves", 0) + 1
                return q
        return None

    # ---------- 실제 자세
    def tcp_actual(self):
        m = omni.usd.get_world_transform_matrix(self.stage.GetPrimAtPath(self.tcp_prim))
        t, r = m.ExtractTranslation(), m.ExtractRotationMatrix()
        return np.array([t[0], t[1], t[2]]), float(math.degrees(math.atan2(r[0][1], r[0][0])))

    # ---------- 움직임
    @property
    def tcp_prim(self):
        return f"{self.prim}/mod_{self.mod}_tcp" if self.dual else self.prim + "/suction_tcp"

    @property
    def held(self):
        return self.held_m[self.mod]

    def _send(self, q):
        self.q = np.asarray(q, float)
        if self.dual:
            self.art.apply_action(ArticulationAction(joint_positions=np.r_[self.q, self.g], joint_indices=np.r_[self.idx, self.gidx]))
        else:
            self.art.apply_action(ArticulationAction(joint_positions=self.q, joint_indices=self.idx))

    def set_module(self, m):
        """쓸 모듈을 바꾼다 (제너레이터): 그 모듈은 내리고 다른 모듈은 LIFT_UP 만큼 올린다"""
        if not self.dual:
            return
        want = np.array([0.0 if m == "a" else LIFT_UP, 0.0 if m == "b" else LIFT_UP, 0.0, 0.0])
        changed = m != self.mod or np.max(np.abs(want - self.g)) > 1e-6
        self.mod, self.g = m, want
        self._send(self.q)
        if changed:
            yield from self.wait(0.10)                            # 승강 15 mm (번들 승강 속도 0.2 m/s)

    def move_q(self, q_goal, speed=SPEED):
        q0 = self.q.copy()
        d = np.asarray(q_goal) - q0
        vmax = np.append(VMAX, RAIL_VMAX) if self.rail else VMAX
        amax = np.append(AMAX, RAIL_AMAX) if self.rail else AMAX
        T = min_jerk_T(d, vmax * speed, amax * speed)
        t = 0.0
        while t < T:
            t += self.dt
            s = min(t / T, 1.0)
            self._send(q0 + d * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5))
            yield
        self._send(q_goal)

    def move(self, pose, speed=SPEED):
        q = self.solve(pose)
        if q is None:
            raise RuntimeError(f"{self.name}: 닿지 않는 자리 {np.round(pose[:3], 3)} (받침 {np.round(self.base, 3)}, 레일 {self.rail})")
        yield from self.go_q(q, speed)

    def go_q(self, q, speed=SPEED):
        """4 차: 경로가 커팅 박스 금지 구역을 지나면 우회한다 (팔을 접고 -> 레일을 SAFE_TURN_X 동쪽으로 -> J1 을 돌리고 -> 목표)"""
        q = np.asarray(q, float)
        if not self.keepout or self.path_clear(self.q, q):
            yield from self.move_q(q, speed)
            return
        self.detours += 1
        safe_r = cfg.smt_world(SAFE_TURN_X, 0)[0] - self.base[0]
        if self.rail and safe_r > self.rail[1]:
            raise RuntimeError(f"{self.name}: 우회할 레일 자리가 없다 ({safe_r:.3f} > {self.rail[1]:.3f})")
        plans = None
        for sign in (math.copysign(1.0, q[1] if abs(q[1]) > 1e-3 else 1.0), -math.copysign(1.0, q[1] if abs(q[1]) > 1e-3 else 1.0)):
            ab = self.q.copy()
            ab[1] = sign * 2.3                                           # 접으면서 (J2 +-2.3 rad: 샤프트가 받침 0.15 m 안) 레일을 동쪽으로 (한 구간)
            ab[2] = min(ab[2], q[2])
            if self.rail:
                ab[4] = max(ab[4], safe_r)
            c = ab.copy()
            c[0] = q[0]                                                  # 접은 채 J1 을 돌린다
            d = q.copy()
            if self.rail:
                d[4] = ab[4]
            # 구간이 적은 것부터: [접기+레일, 돌리기+펴기+레일], [접기+레일, 돌리기, 펴기+레일], [접기+레일, 돌리기, 펴기, 레일]
            for cand in ([ab, q], [ab, c, q], [ab, c, d, q]):
                prev, ok = self.q, True
                for stp in cand:
                    if not self.path_clear(prev, stp):
                        ok = False
                        break
                    prev = stp
                if ok:
                    plans = cand
                    break
            if plans:
                break
        if not plans:
            raise RuntimeError(f"{self.name}: 커팅 박스를 피하는 경로를 못 찾음 (q {np.round(self.q, 3)} -> {np.round(q, 3)})")
        self.detour_steps = getattr(self, "detour_steps", 0) + len(plans)
        for step in plans:
            yield from self.move_q(step, speed)

    def z_to_j3(self, z, rail_q):
        return SC.SHAFT_Z0 - self.tool_len - (z - self.base_at(rail_q)[2] - self.dz)

    def jump(self, pose_low, z_clear, speed=SPEED):
        """4 차: 스카라 점프 (아치) 동작. 들어 올리기 -> 옮기기 -> 내리기를 한 궤적으로 (중간에 서지 않는다).
        xy 관절은 전체 시간 동안 최소 저크, J3 는 앞 30 % 안에 z_clear 로 올라가고 뒤 40 % 안에 pose_low 로 내려간다.
        경로가 커팅 박스를 지나면 예전처럼 (go_q 우회 -> 곧게 내리기)"""
        q_low = self.solve(pose_low)
        if q_low is None:
            raise RuntimeError(f"{self.name}: 닿지 않는 자리 {np.round(pose_low[:3], 3)} (받침 {np.round(self.base, 3)}, 레일 {self.rail})")
        rq = float(q_low[4]) if self.rail else 0.0
        j3c = min(self.z_to_j3(z_clear, rq), float(self.q[2]), float(q_low[2]))   # 높은 쪽 (J3 는 아래가 +)
        q_up = q_low.copy()
        q_up[2] = j3c
        if self.keepout and not self.path_clear(self.q, q_up):
            yield from self.go_q(q_up, speed)
            yield from self.move_q(q_low, speed)
            return
        q0 = self.q.copy()
        d = q_low - q0
        vmax = (np.append(VMAX, RAIL_VMAX) if self.rail else VMAX) * speed
        amax = (np.append(AMAX, RAIL_AMAX) if self.rail else AMAX) * speed
        dxy = d.copy()
        dxy[2] = 0.0
        T_xy = min_jerk_T(dxy, vmax, amax)
        T_up = min_jerk_T(np.array([q0[2] - j3c]), vmax[2:3], amax[2:3]) if q0[2] > j3c else 0.0
        T_dn = min_jerk_T(np.array([q_low[2] - j3c]), vmax[2:3], amax[2:3])
        T = max(T_xy, T_up / 0.3 if T_up else 0.0, T_dn / 0.4)
        t = 0.0
        while t < T:
            t += self.dt
            s_ = min(t / T, 1.0)
            q = q0 + dxy * (10 * s_ ** 3 - 15 * s_ ** 4 + 6 * s_ ** 5)
            if s_ <= 0.3 and T_up:
                a = s_ / 0.3
                q[2] = q0[2] + (j3c - q0[2]) * (10 * a ** 3 - 15 * a ** 4 + 6 * a ** 5)
            elif s_ < 0.6:
                q[2] = j3c if (T_up or q0[2] >= j3c) else q0[2] + (j3c - q0[2]) * min(1.0, s_ / 0.3)
            else:
                a = (s_ - 0.6) / 0.4
                q[2] = j3c + (q_low[2] - j3c) * (10 * a ** 3 - 15 * a ** 4 + 6 * a ** 5)
            self._send(q)
            yield
        self._send(q_low)

    def vertical(self, z, speed=0.5):
        """J3 만 움직여 곧게 오르내린다"""
        q = self.q.copy()
        q[2] = SC.SHAFT_Z0 - self.tool_len - (z - self.base_at(float(q[4]) if self.rail else 0.0)[2] - self.dz)
        if q[2] < LO[2] - 1e-6 or q[2] > HI[2] + 1e-6:
            raise RuntimeError(f"{self.name}: J3 범위 밖 (z {z:.3f} m, J3 {q[2] * 1000:.1f} mm)")
        yield from self.move_q(q, speed)

    def wait(self, seconds):
        t = 0.0
        while t < seconds:
            t += self.dt
            yield

    # ---------- 흡착 (가상)
    def attach(self, prim):
        p, _ = self.tcp_actual()
        self.n += 1
        j = f"{cfg.SMT_PRIM}_Joints/{self.name}_suction_{self.n}"
        body = f"{self.prim}/mod_{self.mod}_head" if self.dual else self.tcp_prim   # 5 차: 2 모듈은 헤드 (90 g) 에 건다. TCP 링크 (1 g) 에 걸면 무거운 프레임이 빠르게 돌 때 6 ~ 9 cm 밀렸다
        rel = smt_robot.world_matrix(self.stage, prim) * smt_robot.world_matrix(self.stage, body).GetInverse()
        smt_robot.make_fixed_joint(self.stage, j, body, prim, rel)
        self.held_m[self.mod], self.joint_m[self.mod] = prim, j

    def detach(self):
        j = self.joint_m[self.mod]
        if j and self.stage.GetPrimAtPath(j):
            self.stage.RemovePrim(j)
        self.held_m[self.mod], self.joint_m[self.mod] = None, None

    def tcp_for(self, prim, want_pos, want_yaw_deg):
        """잡은 prim 이 want_pos / want_yaw 에 오려면 TCP 가 있어야 할 (x, y, z, yaw rad). 잡은 상대 자세는 지금 실제 값"""
        rel = smt_robot.world_matrix(self.stage, prim) * smt_robot.world_matrix(self.stage, self.tcp_prim).GetInverse()
        want = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), want_yaw_deg)) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(*[float(v) for v in want_pos]))
        tcp = rel.GetInverse() * want
        t, r = tcp.ExtractTranslation(), tcp.ExtractRotationMatrix()
        return np.array([t[0], t[1], t[2], math.atan2(r[0][1], r[0][0])])


def top_of(stage, prim):
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    return float(cache.ComputeWorldBound(stage.GetPrimAtPath(prim)).ComputeAlignedRange().GetMax()[2])


def settle(arm):
    """TCP 가 명령 자리 SETTLE_XY 안에 들 때까지 (최대 SETTLE_MAX)"""
    want = arm.fk(arm.q)
    t_s = 0.0
    while t_s < SETTLE_MAX:
        p, _ = arm.tcp_actual()
        if np.hypot(*(p[:2] - want[:2])) < SETTLE_XY and abs(p[2] - want[2]) < 0.001:
            return t_s
        t_s += arm.dt
        yield
    return t_s


def pick(arm, prim, at=None, yaw_deg=None, top_z=None, truth_at=None):
    """prim 을 위에서 흡착해 들어 올린다. at / yaw_deg / top_z: 카메라 판독 값 (없으면 prim 의 실제 자세).
    흡착이 붙는지는 실제 prim (truth_at, 기본 prim 원점) 과 TCP 의 거리로 판단한다 (카메라가 틀리면 실제로 실패한다). 결과: (성공, 까닭)"""
    pos, pyaw = smt_robot.pose_of(arm.stage, prim)
    at = pos[:2] if at is None else np.asarray(at)
    truth = pos[:2] if truth_at is None else np.asarray(truth_at)
    top = top_of(arm.stage, prim) if top_z is None else top_z
    yaw = math.radians((pyaw if yaw_deg is None else yaw_deg) + 90.0)   # 번들: 도구 x = 보드 +y (도구 yaw = 보드 yaw + 90)
    hz = top + TRAVEL_UP
    yield from arm.jump(np.array([at[0], at[1], top + PICK_GAP, yaw]), hz)   # 4 차: 점프 동작 (들기 -> 옮기기 -> 내리기 한 궤적)
    want = arm.fk(arm.q)
    t_s = 0.0
    while t_s < SETTLE_MAX:                                         # 4 차: 고정 대기 대신 TCP 가 명령 자리 0.5 mm 안에 들 때까지 (속도를 올려 팔이 덜 선 채로 판정하던 것)
        p, _ = arm.tcp_actual()
        if np.hypot(*(p[:2] - want[:2])) < SETTLE_XY and abs(p[2] - want[2]) < 0.001:
            break
        t_s += arm.dt
        yield
    yield from arm.wait(DWELL)
    p, _ = arm.tcp_actual()
    miss = float(np.hypot(*(p[:2] - truth)))
    true_top = top_of(arm.stage, prim)
    if miss > GRAB_TOL or abs(p[2] - (true_top + PICK_GAP)) > GRAB_TOL:
        yield from arm.vertical(hz)
        return False, f"TCP 가 실제 집는 점에서 xy {miss * 1000:.1f} mm, z {(p[2] - true_top - PICK_GAP) * 1000:+.1f} mm"
    arm.attach(prim)
    yield from arm.wait(DWELL)
    yield from arm.vertical(hz)
    return True, f"xy {miss * 1000:.2f} mm"


def place(arm, prim, seat_pos, seat_yaw_deg, clear_z):
    """잡은 prim 의 원점을 seat (포켓에 놓였을 때의 원점 자리) 위 PLACE_GAP 에서 놓는다. clear_z: 옆으로 갈 때 TCP 최저 높이"""
    want = np.array([seat_pos[0], seat_pos[1], seat_pos[2] + PLACE_GAP])
    tcp = arm.tcp_for(prim, want, seat_yaw_deg)
    up = max(tcp[2] + 0.02, clear_z)
    yield from arm.jump(np.array([tcp[0], tcp[1], tcp[2] + 0.002, tcp[3]]), up)   # 4 차: 점프 동작
    yield from arm.vertical(tcp[2], speed=0.4)
    yield from settle(arm)                                          # 4 차: 팔이 선 뒤에 놓는다 (속도를 올린 뒤 4.6 mm 어긋나 놓인 적이 있다)
    yield from arm.wait(DWELL)
    arm.detach()
    yield from arm.wait(DWELL)
    yield from arm.vertical(up)


# ============================================================
# 정상 PCB 컨베이어 (4 차): 멈추지 않고 CONVEYOR_SPEED (0.12 m/s) 로 돈다. 엔코더 = 벨트가 간 거리 (m)
#   보드는 스카라 A 가 내리막 위쪽에 놓으면 미끄러져 들어온다. 끝까지 간 보드 (스카라 B 가 놓침) 는 끝의 놓침 통으로 떨어진다
# ============================================================
class Conveyor:
    def __init__(self, stage, log, speed=None):
        self.stage, self.log = stage, log
        self.belt = f"{cfg.SMT_PRIM}/conveyor"
        self.speed = float(smt.CONVEYOR_SPEED if speed is None else speed)
        self.encoder = 0.0
        self.end_x = cfg.smt_world(smt.CONVEYOR["x"][1] - 15.0, 0)[0]
        self.top = cfg.smt_world(0, 0, smt.CONVEYOR["top"])[2]
        self.boards = {}                     # prim -> dict(id, t_drop, state)
        self.missed = []
        self._rigid = {}
        self.stage.GetPrimAtPath(self.belt).GetAttribute("physxSurfaceVelocity:surfaceVelocity").Set(Gf.Vec3f(self.speed, 0, 0))

    def add(self, prim, board_id, t):
        self.boards[prim] = dict(id=board_id, t_drop=t, state="chute", path=prim)

    def remove(self, prim):
        self.boards.pop(prim, None)

    def rigid(self, prim):
        r = self._rigid.get(prim)
        if r is None:
            r = SingleRigidPrim(prim, name="cv_" + prim.split("/")[-1])
            r.initialize()
            self._rigid[prim] = r
        return r

    def pose(self, prim):
        pos, yaw = smt_robot.pose_of(self.stage, prim)
        return np.array([pos[0], pos[1], pos[2], math.radians(yaw)])

    def on_belt(self):
        out = []
        for prim, b in self.boards.items():
            if b["state"] in ("chute", "belt"):
                out.append(dict(b, pose=self.pose(prim)))
        return out

    def nearest(self, x, y):
        best = None
        for prim, b in self.boards.items():
            if b["state"] not in ("chute", "belt"):
                continue
            p = self.pose(prim)
            d = math.hypot(p[0] - x, p[1] - y)
            if best is None or d < best[0]:
                best = (d, prim, b)
        return best

    def step(self, dt, now):
        self.encoder += self.speed * dt
        for prim, b in list(self.boards.items()):
            p = self.pose(prim)
            if b["state"] == "chute" and abs(p[2] - (self.top + smt_d.PICO_T * MM / 2)) < 0.003 and p[0] > cfg.smt_world(smt.CHUTE["x"][1], 0)[0]:
                b["state"] = "belt"
                b["t_belt"] = now
                smt_perf.mark("chute_to_belt", board=b["id"], seconds=round(now - b["t_drop"], 2), yaw=round(math.degrees(p[3]), 1))
            if b["state"] == "chute" and now - b["t_drop"] > 2.5 and not b.get("stuck_logged"):
                b["stuck_logged"] = True
                m = smt_robot.world_matrix(self.stage, prim)
                zax = m.ExtractRotationMatrix()[2]
                self.log(f"컨베이어 (확인): {b['id']} 가 놓은 지 2.5 초인데 벨트에 납작하게 놓이지 않음: 자리 {np.round(p[:3], 4).tolist()} "
                         f"(셀 x {(p[0] - cfg.SMT_ORIGIN[0]) * 1000:.0f}), yaw {math.degrees(p[3]):+.1f}, 기울기 z 축 {[round(zax[0], 3), round(zax[1], 3), round(zax[2], 3)]}")
            if p[0] > self.end_x or p[2] < self.top - 0.05:
                b["state"] = "missed"
                self.missed.append(dict(id=b["id"], t=round(now, 2), pose=np.round(p, 3).tolist()))
                self.boards.pop(prim)
                smt_perf.mark("sb_miss", board=b["id"])
                self.log(f"컨베이어: {b['id']} 를 스카라 B 가 놓쳐 벨트 끝을 지남 (x {p[0]:.3f}, z {p[2]:.3f})")


# ============================================================
# 작업: 스카라 A (4 차): 카메라로 패널을 읽고 -> 정상 유닛 내리막 -> 수리 유닛 AMR 1 -> 프레임 (NG 포함) 폐기함
# ============================================================
CHUTE_DROP_GAP = 0.006                    # 정상 유닛을 내리막 면 위 이만큼에서 놓는다
CHUTE_DROP_X = 1398.0                     # 놓는 x (셀 mm): 내리막 시작 1368 + 30 (보드 51 mm 가 클램프에 걸리지 않게)
CHUTE_DROP_DY = -0.015                    # 놓는 y: 라인 가운데에서 남쪽으로 (m). 벨트 위 보드가 스카라 B 받침에서 0.18 m 넘게 떨어진다


def calm_drop(stage, prim, lin=3.0, ang=10.0):
    """7 차: 폐기함에 떨어뜨리는 프레임에 감쇠를 준다 (회전 감쇠가 커서 뒤집히며 통 벽을 넘지 않는다). 다시 쓰지 않는 물체라 되돌리지 않는다"""
    from pxr import PhysxSchema
    api = PhysxSchema.PhysxRigidBodyAPI.Apply(stage.GetPrimAtPath(prim))
    api.CreateLinearDampingAttr().Set(float(lin))
    api.CreateAngularDampingAttr().Set(float(ang))


def stop_body(prim):
    """7 차: 놓는 순간 팔을 따라 남은 속도를 없앤다"""
    try:
        r = SingleRigidPrim(prim, name="drop_" + prim.split("/")[-1])
        r.initialize()
        r.set_linear_velocity(np.zeros(3))
        r.set_angular_velocity(np.zeros(3))
    except Exception:  # noqa: BLE001
        pass


def chute_z_at(x_world):
    x0, x1 = cfg.smt_world(smt.CHUTE["x"][0], 0)[0], cfg.smt_world(smt.CHUTE["x"][1], 0)[0]
    z0, z1 = smt.CHUTE["z"][0] * MM, smt.CHUTE["z"][1] * MM
    return z0 + (z1 - z0) * (x_world - x0) / (x1 - x0)


def scara_a_task(arm, line, book, log, events, zones, conveyor, cam=None, emit=None, status=None, rng=None):
    import smt_bus
    import smt_vision
    stage = arm.stage
    status = status if status is not None else {}
    rng = rng if rng is not None else np.random.default_rng(11)
    scrap = np.array(cfg.smt_world(*smt.PLACEMENTS["scrap_bin"][1:4]))
    scrap_top = scrap[2] + smt_d.SCRAP_BIN[2] * MM
    zone_key = cfg.AMR_UNITS["amr1"]["zone_key"]
    unit_top = cfg.smt_world(0, 0, smt_d.PASS_LINE_H + smt_d.PICO_T)[2]       # 유닛 / 프레임 윗면 (지지 지그 위, 고정 높이)
    line_top = cfg.smt_world(0, 0, smt_d.PASS_LINE_H + smt_d.RL_GUIDE_H)[2]  # 레일 가이드 윗면
    pick_xy = np.array([line.x_pick, line.y_cut])
    det_err = []

    def ev(kind, **data):
        if emit:
            emit("robot", kind, **data)

    def st(state, task=""):
        status.update(state=state, task=task)

    def clear_z():
        return line_top + TRAVEL_UP

    while True:
        st("idle", "패널 기다림")
        p = line._pick_panel()
        if p is None or p.state != "pick_ready" or not p.disposed or not getattr(p, "scrap_marked", False) or getattr(p, "frame_off", False):
            yield
            continue
        t0 = line.now
        panel_id = p.id
        # ---- 카메라로 패널 자세를 읽는다 (픽업 스테이션 위 카메라). 유닛 자리 = 패널 자세 + 도면 (3 x 2)
        tpos, tyaw = smt_robot.pose_of(stage, p.path)
        truth = dict(x=float(tpos[0]), y=float(tpos[1]), yaw=math.radians(tyaw))
        det, how = None, "픽업 지그 공칭 자리"
        nominal = dict(x=float(line.x_pick), y=float(line.y_cut), yaw=0.0)   # 5 차: 카메라 없이. 패널은 클램프로 고정 (정지 오차 0.00 mm)
        if cam is not None:
            img = cam.capture()
            det = smt_vision.detect_panel(img, cam, unit_top, pick_xy) if img is not None else None
            how = "카메라" if det is not None else "실제 값 (카메라 검출 실패)"
            if not getattr(scara_a_task, "_saved", False) and img is not None:
                scara_a_task._saved = True
                try:
                    from PIL import Image
                    out = cfg.CELL_DIR / "docs" / "media" / "cam_scara_a.png"
                    out.parent.mkdir(parents=True, exist_ok=True)
                    Image.fromarray(img).save(out)
                except Exception:  # noqa: BLE001
                    pass
        panel = det if det is not None else nominal
        err = (math.hypot(panel["x"] - truth["x"], panel["y"] - truth["y"]) * 1000, math.degrees(wrap(panel["yaw"] - truth["yaw"])))
        _c, _s = math.cos(truth["yaw"]), math.sin(truth["yaw"])
        _dx, _dy = panel["x"] - truth["x"], panel["y"] - truth["y"]
        err_local = ((_c * _dx + _s * _dy) * 1000, (-_s * _dx + _c * _dy) * 1000)      # 패널 좌표 차이 (보정값을 정하려고)
        det_err.append(err)
        smt_bus.publish("scara_a", "panel_seen", panel_id=panel_id, src=how, x=round(panel["x"], 4), y=round(panel["y"], 4),
                        yaw_deg=round(math.degrees(panel["yaw"]), 2), err_mm=round(err[0], 2), err_deg=round(err[1], 2),
                        size_mm=[round(det["w_mm"], 1), round(det["l_mm"], 1)] if det else None)
        log(f"스카라 A: 패널 {panel_id} 자세 ({how}) x {panel['x']:.4f} y {panel['y']:.4f} yaw {math.degrees(panel['yaw']):+.2f} deg, "
            f"실제와 차이 {err[0]:.2f} mm (패널 x {err_local[0]:+.2f}, y {err_local[1]:+.2f}) / {err[1]:+.2f} deg" + (f", 크기 {det['w_mm']:.1f} x {det['l_mm']:.1f} mm" if det else ""))
        yaw_deg = math.degrees(panel["yaw"])
        n_ok = n_rep = 0
        tm = {}
        _tk = [line.now]

        def lap(name):
            tm[name] = round(tm.get(name, 0.0) + line.now - _tk[0], 2)
            _tk[0] = line.now
        # ---- 정상 유닛 -> 내리막 위쪽 (미끄러져 컨베이어에 무작위로). 5 차: 2 모듈로 두 장을 집고 차례로 내려놓는다
        mods = ("a", "b") if arm.dual else ("a",)
        oks = [i for i, u in sorted(p.units.items()) if u["disposition"] == "OK" and not u["picked"]]
        groups = [oks[k:k + len(mods)] for k in range(0, len(oks), len(mods))]
        late = groups.pop() if len(groups) > 1 and len(groups[-1]) < len(mods) else None   # 5 차: 남는 한 장은 프레임 뒤에 (벨트 0.20 에서 스카라 B 가 앞 두 장을 놓고 올 시간)

        def drop_ok(groups):
            nonlocal n_ok
            for grp in groups:
                held = []
                for m, i in zip(mods, grp):
                    u = p.units[i]
                    st("busy", f"{u['board_id']} (정상) -> 모듈 {m.upper()}")
                    yield from arm.set_module(m)
                    prim = line.unit_prim(i)
                    xy = smt_vision.unit_world(panel, i)
                    _pp0, _ = smt_robot.pose_of(stage, prim)
                    ok, why = yield from pick(arm, prim, at=xy, yaw_deg=yaw_deg, top_z=unit_top)
                    if not ok:
                        raise RuntimeError(f"스카라 A: {u['board_id']} 를 집지 못했다: {why} (카메라 {np.round(xy, 4)}, 실제 {np.round(_pp0, 4)})")
                    lap("ok_pick")
                    line.mark_unit_picked(i)
                    held.append((m, i, prim, xy))
                for m, i, prim, xy in held:
                    u = p.units[i]
                    yield from arm.set_module(m)
                    dx = cfg.smt_world(CHUTE_DROP_X, 0)[0]
                    dy = line.y_cut + CHUTE_DROP_DY + float(rng.uniform(-0.008, 0.008))   # 5 차: 남쪽으로 모은다 (북쪽 -240 으로 오면 스카라 B 받침 앞 0.15 m 를 지나 닿지 않았다)
                    dyaw = 90.0 + float(rng.uniform(-25.0, 25.0))
                    want = np.array([dx, dy, chute_z_at(dx) + CHUTE_DROP_GAP + smt_d.PICO_T * MM / 2])
                    tcp = arm.tcp_for(prim, want, dyaw)
                    yield from arm.jump(np.array([tcp[0], tcp[1], tcp[2], tcp[3]]), clear_z())   # 점프 동작으로 바로 내리막 위
                    yield from settle(arm)                               # 팔이 선 뒤에 놓는다 (덜 선 채 놓아 출구 클램프에 걸린 보드에 다음 보드가 겹쳤다)
                    arm.detach()
                    conveyor.add(prim, u["board_id"], line.now)
                    n_ok += 1
                    smt_bus.publish("scara_a", "ok_drop", board_id=u["board_id"], x=round(dx, 4), y=round(dy, 4), yaw_deg=round(dyaw, 1), panel_id=panel_id, module=m)
                    yield from arm.wait(DWELL)
                    lap("ok_drop")
                    if len(held) > 1:
                        yield from arm.wait(0.25)                        # 두 번째 보드가 앞 보드와 내리막에서 겹치지 않게 (0.25 s x 0.9 m/s^2)
        yield from drop_ok(groups)
        # ---- 프레임 (NG 유닛이 붙은 채) -> 바로 옆 폐기함. 들어 올리자마자 스테이션을 비워 다음 패널이 들어온다
        st("busy", "프레임 (NG 유닛 포함) 을 폐기함에")
        lap("before_frame")
        yield from arm.set_module("a")
        frame = line.frame_prim()
        line.release_frame(force=True)                               # 4 차: 수리 유닛이 남아 있어도 프레임을 먼저 (유닛은 지지 지그 위에 그대로)
        while not line.frame_released():
            yield
        ng = [u["board_id"] for i, u in sorted(p.units.items()) if u.get("scrap")]
        fx, fy = smt_d.PN_FRAME_PICK[1]
        c, s_ = math.cos(panel["yaw"]), math.sin(panel["yaw"])
        at = (panel["x"] + (c * fx - s_ * fy) * MM, panel["y"] + (s_ * fx + c * fy) * MM)
        ct, stt = math.cos(truth["yaw"]), math.sin(truth["yaw"])
        truth_at = (truth["x"] + (ct * fx - stt * fy) * MM, truth["y"] + (stt * fx + ct * fy) * MM)
        ok, why = yield from pick(arm, frame, at=at, yaw_deg=yaw_deg, top_z=unit_top, truth_at=truth_at)
        if not ok:
            raise RuntimeError(f"스카라 A: 패널 {panel_id} 프레임을 집지 못했다: {why}")
        lap("frame_pick")
        line.frame_off()
        t_clear = None
        if line.station_clear():                                     # 수리 유닛이 없으면 프레임을 들자마자 스테이션을 비운다
            t_clear = line.now
        z_lo = arm.base[2] + SC.SHAFT_Z0 - HI[2] - arm.tool_len + arm.dz + 0.006   # 손끝이 내려갈 수 있는 가장 낮은 곳 (+6 mm)
        want = np.array([scrap[0], scrap[1], max(scrap_top + 0.012, z_lo)])   # 5 차: 통 윗면이 0.75 m 로 낮아져 손끝 최저 높이에서 놓아 떨어뜨린다
        tcp = arm.tcp_for(frame, want, 90.0)                          # 긴 변 (126) 을 통의 긴 쪽 (x) 으로
        yield from arm.jump(np.array([tcp[0], tcp[1], tcp[2], tcp[3]]), clear_z())
        yield from settle(arm)                                       # 5 차: 선 뒤에 놓는다 (덜 선 채 놓아 프레임이 통 밖으로 10 cm 튀었다)
        calm_drop(stage, frame)                                      # 7 차 (사용자: 빈 패널을 가끔 놓침): 떨어질 때 튀거나 굴러 통 밖으로 나가지 않게
        arm.detach()
        stop_body(frame)
        yield from arm.wait(0.25)
        fpos, _ = smt_robot.pose_of(stage, frame)
        inside = abs(fpos[0] - scrap[0]) < smt_d.SCRAP_BIN[0] * MM / 2 and abs(fpos[1] - scrap[1]) < smt_d.SCRAP_BIN[1] * MM / 2
        if not inside:
            log(f"스카라 A (확인): 프레임이 폐기함 밖 {np.round(fpos, 4).tolist()} (통 가운데 {np.round(scrap[:2], 4).tolist()}, 놓기 TCP {np.round(tcp[:3], 4).tolist()})")
        lap("frame_drop")
        if late:
            yield from drop_ok([late])
        # ---- 수리 가능 유닛 -> AMR 1. 5 차: 2 모듈로 두 장을 집어 한 번에 가서 연달아 놓는다 (AMR 왕복 절반)
        reps = [i for i, u in sorted(p.units.items()) if u["disposition"] == "REPAIR" and not u["picked"]]
        for grp in [reps[k:k + len(mods)] for k in range(0, len(reps), len(mods))]:
            seats = []
            while len(seats) < len(grp):
                seat = book.free_seat("REPAIR", tray_ok=lambda tray, slot: smt_robot.amr_tray_ready(stage, tray, slot)[0])
                if seat is None:
                    if seats:
                        grp = grp[:len(seats)]                       # 빈칸이 한 개뿐이면 한 장만
                        break
                    st("wait", "AMR 1 이 없거나 트레이가 다 찼다 / AMR 이 떠나는 중")
                    yield
                    continue
                book.reserve(seat[0], seat[3], p.units[grp[len(seats)]]["board_id"])
                seats.append(seat)
            while not zones.acquire(zone_key, "A"):
                st("wait", "AMR 1 이 떠나는 중")
                yield
            held = []
            for m, i, seat in zip(mods, grp, seats):
                u = p.units[i]
                st("busy", f"{u['board_id']} (수리) -> 모듈 {m.upper()}")
                yield from arm.set_module(m)
                prim = line.unit_prim(i)
                ok, why = yield from pick(arm, prim, at=smt_vision.unit_world(panel, i), yaw_deg=yaw_deg, top_z=unit_top)
                if not ok:
                    for sx in seats:
                        book.cancel(sx[0], sx[3])
                    zones.release(zone_key, "A")
                    raise RuntimeError(f"스카라 A: {u['board_id']} 를 집지 못했다: {why}")
                lap("rep_pick")
                line.mark_unit_picked(i)
                if t_clear is None and line.station_clear():            # 마지막 유닛을 집었다: AMR 로 가는 동안 다음 패널이 들어온다
                    t_clear = line.now
                held.append((m, i, prim, seat))
            for m, i, prim, (tray, asset, slot, pocket) in held:
                u = p.units[i]
                st("busy", f"{u['board_id']} (수리, 모듈 {m.upper()}) -> AMR 1 {slot}")
                yield from arm.set_module(m)
                pos, yaw = book.seat(tray, asset, pocket)
                yield from place(arm, prim, pos, yaw, clear_z())
                yield from arm.wait(0.10)
                upos, uyaw = smt_robot.pose_of(stage, prim)
                err_p = upos - pos
                lap("rep_place")
                book.fill(tray, pocket, u["board_id"], prim)
                placed = np.hypot(err_p[0], err_p[1]) < 0.002 and abs(err_p[2]) < 0.004
                n_rep += 1
                ev("unit_placed", robot="A", board_id=u["board_id"], disposition="REPAIR", dest="amr", slot=slot,
                   pocket=smt_robot.pocket_index(book.frames, asset, pocket))
                events.append(dict(kind="placed", board_id=u["board_id"], disposition="REPAIR", tray=tray, pocket=pocket, prim=prim, ok=bool(placed),
                                   offset_mm=[round(float(v) * 1000, 2) for v in err_p], sim_time=round(line.now, 2)))
                log(f"스카라 A: {u['board_id']} (수리, 모듈 {m.upper()}) -> AMR 1 {slot} {pocket}: {'성공' if placed else '실패'} "
                    f"(x {err_p[0] * 1000:+.1f} y {err_p[1] * 1000:+.1f} z {err_p[2] * 1000:+.1f} mm)")
            zones.release(zone_key, "A")                             # 잰 뒤에 잠금을 푼다 (마지막 칸을 채우면 AMR 이 바로 리프트를 내린다)
        yield from arm.set_module("a")
        if t_clear is None and line.station_clear():
            t_clear = line.now
        t_clear = line.now if t_clear is None else t_clear
        ev("frame_scrapped", robot="A", panel_id=panel_id, ng_units=ng)
        events.append(dict(kind="frame", panel_id=panel_id, ok=bool(inside), ng_units=ng, sim_time=round(line.now, 2)))
        events.append(dict(kind="panel_done", panel_id=panel_id, sim_time=round(line.now, 2), seconds=round(line.now - t0, 2),
                           to_clear=round(t_clear - t0, 2)))
        smt_perf.mark("sa_panel", panel=panel_id, seconds=round(t_clear - t0, 2), total=round(line.now - t0, 2), ok=n_ok, repair=n_rep, timing=tm)
        log(f"스카라 A: 패널 {panel_id} 끝: 스테이션 비움까지 {t_clear - t0:.1f} 초 (정상 {n_ok} -> 내리막, 수리 {n_rep} -> AMR 1, "
            f"프레임 + NG {len(ng)} -> 폐기함 {'성공' if inside else '실패'}), 모두 끝 {line.now - t0:.1f} 초, 우회 {arm.detours} 번 (구간 {getattr(arm, 'detour_steps', 0)}), 레일 이동 {getattr(arm, 'rail_moves', 0)} 번, 동작별 {tm}")
