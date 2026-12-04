"""SCARA 기구학 (Isaac Sim 없이도 돈다): FK, IK, 최소 저크 궤적

관절 벡터 q = [j1, j2, j3, j4]  (rad, rad, m(아래가 +), rad)
TCP 자세 = (x, y, z, yaw)       yaw = 도구 x 축의 월드 방향 = j1 + j2 + j4
"""
import math
import numpy as np

import cell_config as C

NAMES = ("joint1", "joint2", "joint3", "joint4")
LO = np.array([C.J_LIMIT[n][0] for n in NAMES])
HI = np.array([C.J_LIMIT[n][1] for n in NAMES])
VMAX = np.array([C.J_VMAX[n] for n in NAMES])
AMAX = np.array([C.J_AMAX[n] for n in NAMES])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def fk(q):
    j1, j2, j3, j4 = [float(v) for v in q]
    x = -(C.L1 * math.cos(j1) + C.L2 * math.cos(j1 + j2))
    y = -(C.L1 * math.sin(j1) + C.L2 * math.sin(j1 + j2))
    z = C.TABLE_TOP_Z + C.SHAFT_Z0 - j3 - C.TOOL_LENGTH
    return np.array([x, y, z, j1 + j2 + j4])


def ik(pose, q_near):
    """TCP 자세 -> 관절. 팔꿈치 두 해 중 한도 안이고 q_near 에 가까운 것. 못 닿으면 None"""
    x, y, z, yaw = [float(v) for v in pose]
    xa, ya = -x, -y                                   # 팔이 -x 로 뻗는 좌표를 표준(+x) 으로
    c2 = (xa * xa + ya * ya - C.L1 ** 2 - C.L2 ** 2) / (2 * C.L1 * C.L2)
    if abs(c2) > 1.0:
        return None
    j3 = C.TABLE_TOP_Z + C.SHAFT_Z0 - C.TOOL_LENGTH - z
    best = None
    for s in (1.0, -1.0):
        j2 = math.atan2(s * math.sqrt(max(0.0, 1 - c2 * c2)), c2)
        j1 = math.atan2(ya, xa) - math.atan2(C.L2 * math.sin(j2), C.L1 + C.L2 * math.cos(j2))
        j1 = wrap(j1)
        base4 = wrap(yaw - j1 - j2)
        for k in range(-2, 3):                        # J4 는 +-360 deg: 지금 값에 가장 가까운 같은 각
            j4 = base4 + 2 * math.pi * k
            q = np.array([j1, j2, j3, j4])
            if np.any(q < LO - 1e-9) or np.any(q > HI + 1e-9):
                continue
            if abs(j4) > HI[3] - C.J4_SOFT_MARGIN:   # 한계 근처는 쓰지 않는다 (계속 감기다 한계에서 뒤집히는 것 방지)
                continue
            cost = float(np.sum(np.abs(q - q_near) * np.array([1.0, 1.0, 0.0, 0.3])))
            if best is None or cost < best[0]:
                best = (cost, q)
    return None if best is None else best[1]


def min_jerk_duration(q0, q1, scale=1.0):
    """모든 관절이 속도/가속도 한도 안에 들도록 하는 최소 저크 궤적 시간"""
    d = np.abs(np.asarray(q1) - np.asarray(q0))
    t_v = 1.875 * d / (VMAX * scale)
    t_a = np.sqrt(5.7735 * d / (AMAX * scale))
    return float(max(np.max(t_v), np.max(t_a), 0.02))


def min_jerk(q0, q1, T):
    """t -> (q, qd) 를 내주는 함수"""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    dq = q1 - q0

    def at(t):
        s = min(max(t / T, 0.0), 1.0)
        p = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
        v = (30 * s ** 2 - 60 * s ** 3 + 30 * s ** 4) / T
        return q0 + dq * p, dq * v
    return at


def quintic(q0, v0, q1, v1, T):
    """시작/끝 위치와 속도를 맞추는 5차 궤적 (가속도는 양 끝 0). t -> (q, qd)"""
    q0, v0, q1, v1 = [np.asarray(a, float) for a in (q0, v0, q1, v1)]
    a0, a1, a2 = q0, v0, np.zeros_like(q0)
    a3 = (20 * (q1 - q0) - (8 * v1 + 12 * v0) * T) / (2 * T ** 3)
    a4 = (30 * (q0 - q1) + (14 * v1 + 16 * v0) * T) / (2 * T ** 4)
    a5 = (12 * (q1 - q0) - 6 * (v1 + v0) * T) / (2 * T ** 5)

    def at(t):
        t = min(max(t, 0.0), T)
        q = a0 + a1 * t + a2 * t ** 2 + a3 * t ** 3 + a4 * t ** 4 + a5 * t ** 5
        qd = a1 + 2 * a2 * t + 3 * a3 * t ** 2 + 4 * a4 * t ** 3 + 5 * a5 * t ** 4
        return q, qd
    return at


def board_from_tcp(tcp_pose, rel):
    """TCP 자세 + (보드 원점의 TCP 좌표 dx, dy, dz, dyaw) -> 보드 자세 (x, y, z, yaw)"""
    x, y, z, yaw = tcp_pose
    dx, dy, dz, dyaw = rel
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([x + c * dx - s * dy, y + s * dx + c * dy, z + dz, yaw + dyaw])


def tcp_for_board(board_pose, rel):
    """보드를 board_pose 에 두려면 TCP 가 있어야 할 자세 (board_from_tcp 의 역)"""
    bx, by, bz, byaw = board_pose
    dx, dy, dz, dyaw = rel
    yaw = byaw - dyaw
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([bx - (c * dx - s * dy), by - (s * dx + c * dy), bz - dz, yaw])


def ideal_rel():
    """설계상 보드 원점의 TCP 좌표: 보드 yaw = TCP yaw - 90 deg, TCP 는 보드 (TCP_IN_BOARD) 위 TCP_Z_ABOVE_BOARD + PICK_GAP"""
    dyaw = math.radians(C.TOOL_YAW_TO_BOARD_DEG)
    # TCP = 보드 원점 + R(board_yaw) * tcp_in_board  ->  보드 원점 = TCP - R(board_yaw) * tcp_in_board
    bx, by = C.TCP_IN_BOARD
    c, s = math.cos(dyaw), math.sin(dyaw)                  # TCP 좌표에서 본 보드 축 회전
    dx, dy = -(c * bx - s * by), -(s * bx + c * by)
    return np.array([dx, dy, -(C.TCP_Z_ABOVE_BOARD + C.PICK_GAP), dyaw])   # 컵 A 입술은 RP2040 윗면 위 PICK_GAP


class TrajBuffer:
    """시각이 찍힌 관절 궤적들 (JointTrajectory 와 같은 내용). 시뮬레이터 컨트롤러와 로봇 노드가 같이 쓴다

    add(t0, ts, Q, QD): t0 부터 시작하는 궤적. t0 이후에 시작하던 예전 궤적은 버린다 (새 궤적이 t0 에 이어받는다)
    sample(t): 그 시각의 (q, qd). 궤적이 끝났으면 마지막 자리에 정지. 아무 궤적도 없으면 None
    """

    def __init__(self):
        self.trajs = []

    def add(self, t0, ts, Q, QD):
        self.trajs = [tr for tr in self.trajs if tr[0] < t0 - 1e-9]
        self.trajs.append((float(t0), np.asarray(ts, float), np.asarray(Q, float), np.asarray(QD, float)))

    def sample(self, t):
        act, k = None, -1
        for i, tr in enumerate(self.trajs):
            if tr[0] <= t + 1e-9:
                act, k = tr, i
        if act is None:
            return None
        if k > 0:
            self.trajs = self.trajs[k:]           # 이미 넘겨받은 예전 궤적은 버린다
        t0, ts, Q, QD = act
        tau = t - t0
        if tau >= ts[-1]:
            return Q[-1].copy(), np.zeros_like(QD[-1])
        if tau <= ts[0]:
            return Q[0].copy(), QD[0].copy()
        i = int(np.searchsorted(ts, tau))
        h = ts[i] - ts[i - 1]
        s = (tau - ts[i - 1]) / h
        h00, h10, h01, h11 = 2 * s ** 3 - 3 * s ** 2 + 1, s ** 3 - 2 * s ** 2 + s, -2 * s ** 3 + 3 * s ** 2, s ** 3 - s ** 2
        q = h00 * Q[i - 1] + h10 * h * QD[i - 1] + h01 * Q[i] + h11 * h * QD[i]
        d00, d10, d01, d11 = (6 * s ** 2 - 6 * s) / h, 3 * s ** 2 - 4 * s + 1, (-6 * s ** 2 + 6 * s) / h, 3 * s ** 2 - 2 * s
        qd = d00 * Q[i - 1] + d10 * QD[i - 1] + d01 * Q[i] + d11 * QD[i]
        return q, qd

    def end_time(self):
        return None if not self.trajs else self.trajs[-1][0] + float(self.trajs[-1][1][-1])


def sample_segment(f, T, dt=0.01):
    """궤적 함수 f(t) -> (q, qd) 를 dt 간격 점으로 (끝점 포함)"""
    ts = list(np.arange(0.0, T, dt)) + [T]
    Q, QD = zip(*[f(t) for t in ts])
    return np.array(ts), np.array(Q), np.array(QD)


def seal_check(tcp_pose, board_pose):
    """컵마다 컵 중심이 칩 안에서 밀봉될 자리인가 (Surface Gripper 는 광선이 칩에 닿기만 하면 붙어서 관대하다).
    결과: (모두 통과?, {컵: dict(dx_mm, dy_mm, margin_x_mm, margin_y_mm, ok)})  — dx, dy 는 보드 좌표에서 칩 중심 대비 컵 중심"""
    tx, ty, _, tyaw = tcp_pose
    bx, by, _, byaw = board_pose
    out, all_ok = {}, True
    cb, sb = math.cos(-byaw), math.sin(-byaw)
    for cup, ((chx, chy), (hx, hy), r, cup_x) in C.CUP_SEAL.items():
        wx = tx + math.cos(tyaw) * cup_x * 1e-3                   # 컵은 그리퍼 x 축 위에 있다
        wy = ty + math.sin(tyaw) * cup_x * 1e-3
        dxw, dyw = wx - bx, wy - by
        lx, ly = (cb * dxw - sb * dyw) * 1000, (sb * dxw + cb * dyw) * 1000   # 보드 좌표 (mm)
        mx, my = hx - r, hy - r
        ok = abs(lx - chx) <= mx + 1e-9 and abs(ly - chy) <= my + 1e-9
        out[cup] = dict(dx_mm=round(lx - chx, 2), dy_mm=round(ly - chy, 2), margin_x_mm=mx, margin_y_mm=my, ok=bool(ok))
        all_ok = all_ok and ok
    return bool(all_ok), out
