"""[ROS 2 노드] SCARA 컨베이어 트래킹 집기 -> 방향 맞춰 트레이에 놓기

받는 것
    /vision/pcb_poses           geometry_msgs/PoseArray    비전 검출 (촬영 시각, 월드 좌표)
    /conveyor/joint_states      sensor_msgs/JointState     엔코더 (벨트 이동 거리 m, 속도 m/s)
    /scara/joint_states         sensor_msgs/JointState     관절 측정값
    /scara/gripper/state        std_msgs/Bool              흡착 중인가
    /container/state            std_msgs/Int32MultiArray   [준비됨, 찬 칸 비트마스크, 교체 횟수]
내는 것
    /scara/joint_trajectory     trajectory_msgs/JointTrajectory   header.stamp = 시작 시각 (미리 계산한 시각 지정 궤적)
    /scara/gripper/command      std_msgs/Bool
    /scara/pick_target          geometry_msgs/PoseStamped  (평가용) 집으려는 보드 자세와 그 시각

순서: 추적 쌓기 -> 하류부터 만날 수 있는 PCB 고르기 -> 만날 시각/관절 계산 -> [접근 + 따라가며 내려가기 + 흡착 + 따라가며 올라오기] 궤적 한 번에 전송
      -> 흡착 확인 -> 트레이 빈 칸 위로 (보드 방향 = 트레이 방향이 되게 J4 회전) -> 내려가기 -> 놓기 -> 올라오기
실행: ros/run_nodes.sh.  python3 ros/scara_picker_node.py --ros-args -p use_sim_time:=true
"""
import json
import math
import sys
from collections import deque
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from builtin_interfaces.msg import Duration, Time as TimeMsg  # noqa: E402
from geometry_msgs.msg import PoseArray, PoseStamped  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Bool, Int32MultiArray, String  # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402

import cell_config as C  # noqa: E402
import scara_kin as K  # noqa: E402

PCB_Z = C.BELT_TOP_Z + C.PCB_BOTTOM_BELOW_ORIGIN
LEAD = 0.06                    # 궤적을 시작 시각보다 이만큼 먼저 보낸다 (전송 지연 여유, s)
T_DOWN, T_HOLD, T_UP = 0.14, 0.15, 0.12   # 벨트를 따라가며 내려가기 / 흡착 대기 / 올라오기 (s)
# 흡착 창 = GRIP_ON_EARLY + T_HOLD = 0.18 s: Surface Gripper 재시도 간격 0.1 s 가 한 번은 들어오게 (그리퍼 세션 안내)
GRIP_ON_EARLY = -0.03          # 흡착을 켜는 시각 = 바닥 도착 - 이 값. 음수 = 도착 0.03 s 뒤 (내려가는 도중 1 mm 떨어져 붙지 않게, 그리퍼 세션 권고)
SLOTS = [(tx, ty, C.TABLE_TOP_Z + C.PLATE_SIZE[2] + C.TRAY_FLOOR + C.PCB_BOTTOM_BELOW_ORIGIN, math.radians(C.TRAY_YAW_DEG))
         for ty in C.TRAY_ROWS_Y for tx in C.TRAY_COLS_X]          # 시뮬레이터의 칸 번호와 같은 순서


def up(pose, dz=C.TRAVEL_CLEAR):
    p = np.array(pose, float)
    p[2] += dz
    return p


def time_msg(t):
    ns = int(round(t * 1e9))
    return TimeMsg(sec=ns // 1000000000, nanosec=ns % 1000000000)


def duration_msg(t):
    ns = int(round(t * 1e9))
    return Duration(sec=ns // 1000000000, nanosec=ns % 1000000000)


def smooth(s):
    s = min(max(s, 0.0), 1.0)
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


class Picker(Node):
    def __init__(self):
        super().__init__(getattr(self, "NODE_NAME", "scara_picker"))
        self.declare_parameter("speed", 1.0)
        self.speed = float(self.get_parameter("speed").value)
        self.declare_parameter("debug", False)
        self.debug = bool(self.get_parameter("debug").value)
        self.q_meas, self.held, self.cont = None, False, (0, 0, 0)
        self.enc = deque(maxlen=600)          # (시각, 엔코더 m)
        self.v_belt = C.BELT_SPEED
        self.tracks, self.next_id = [], 0
        self.cmd = K.TrajBuffer()             # 보낸 궤적 (지금 명령 상태를 알려고 같은 것을 들고 있다)
        self.pending_slots = {}               # 내가 놓았지만 아직 컨테이너 상태에 안 보인 칸 -> 놓은 시각
        self.stats = dict(picked=0, placed=0, grip_fail=0, partial=0, skipped=0)
        self.last_release = None
        self.create_subscription(PoseArray, "/vision/pcb_poses", self.on_poses, 10)
        self.create_subscription(JointState, "/conveyor/joint_states", self.on_belt, 50)
        self.create_subscription(JointState, "/scara/joint_states", self.on_js, 50)
        self.create_subscription(Bool, "/scara/gripper/state", lambda m: setattr(self, "held", m.data), 10)
        self.create_subscription(Int32MultiArray, "/container/state", lambda m: setattr(self, "cont", tuple(m.data)), 10)
        self.cups = {}
        self.sag, self.sag_n, self._last_q3 = C.J3_SAG_COMP, 0, None   # J3 처짐 보정값 (처음엔 계산값, 측정으로 갱신)
        self.create_subscription(String, "/scara/gripper/cups", lambda m: setattr(self, "cups", json.loads(m.data or "{}")), 10)
        self.pub_traj = self.create_publisher(JointTrajectory, "/scara/joint_trajectory", 10)
        self.pub_grip = self.create_publisher(Bool, "/scara/gripper/command", 10)
        self.pub_target = self.create_publisher(PoseStamped, "/scara/pick_target", 10)
        self.job = self.run()
        self.create_timer(0.005, self.tick)
        self.get_logger().info("SCARA 피커 시작: 관절 상태 / 엔코더 / 비전을 기다린다")

    # ---------------- 입력 ----------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_js(self, m):
        order = [list(m.name).index(n) for n in K.NAMES]
        self.q_meas = np.array([m.position[i] for i in order])
        # 처짐 측정 보정: J3 명령이 0.15 s 넘게 그대로이고 측정 J3 가 멈춰 있으면 (측정 - 명령) = 실제 처짐
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.cmd.trajs:
            c, c0 = self.cmd.sample(t), self.cmd.sample(t - 0.15)
            if c is not None and c0 is not None and abs(c[0][2] - c0[0][2]) < 1e-9 and abs(c[1][2]) < 1e-9 \
                    and self._last_q3 is not None and abs(self.q_meas[2] - self._last_q3) < 1e-6:
                sag = float(self.q_meas[2] - c[0][2])
                self.sag = sag if self.sag_n == 0 else 0.95 * self.sag + 0.05 * sag
                self.sag_n += 1
        self._last_q3 = float(self.q_meas[2])

    def on_belt(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.enc and t <= self.enc[-1][0]:
            return                                   # 순서가 뒤바뀐 기록은 버린다 (보간은 시각이 늘어나야 맞다)
        self.enc.append((t, m.position[0]))
        if m.velocity:
            self.v_belt = m.velocity[0]

    def enc_at(self, t):
        """시각 t 의 엔코더 값: 기록 안이면 선형 보간, 마지막 기록 뒤면 벨트 속도로 늘린다"""
        if not self.enc:
            return None
        ts = [e[0] for e in self.enc]
        if t >= ts[-1]:
            return self.enc[-1][1] + self.v_belt * (t - ts[-1])
        if t <= ts[0]:
            return self.enc[0][1] - self.v_belt * (ts[0] - t)
        return float(np.interp(t, ts, [e[1] for e in self.enc]))

    def on_poses(self, msg):
        """검출을 벨트 좌표 s = x - 엔코더(촬영 시각) 로 바꿔 추적에 쌓는다"""
        t_img = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        e = self.enc_at(t_img)
        if e is None:
            return
        for p in msg.poses:
            yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
            s, y = p.position.x - e, p.position.y
            best = None
            for tr in self.tracks:
                d = math.hypot(tr["s"] - s, tr["y"] - y)
                if d < C.TRACK_MATCH_DIST and (best is None or d < best[0]):
                    best = (d, tr)
            if best is None:
                self.tracks.append(dict(id=self.next_id, s=s, y=y, yaw=yaw, n=1, claimed=False, done=False))
                if self.debug:
                    self.get_logger().info(f"[새 추적 {self.next_id}] 촬영 {t_img:.3f} 지금 {self.now():.3f} x {p.position.x:.4f} y {y:.4f} "
                                           f"엔코더 {e:.4f} s {s:.4f} 이 사진 검출 {len(msg.poses)}")
                self.next_id += 1
            else:
                tr, n = best[1], best[1]["n"]
                tr["s"], tr["y"] = (tr["s"] * n + s) / (n + 1), (tr["y"] * n + y) / (n + 1)
                tr["yaw"] += K.wrap(yaw - tr["yaw"]) / (n + 1)
                tr["n"] = n + 1

    def predict(self, tr, t):
        """추적 tr 의 시각 t 보드 자세 = 벨트 좌표 + 그 시각 엔코더"""
        return np.array([tr["s"] + self.enc_at(t), tr["y"], PCB_Z, tr["yaw"]])

    # ---------------- 출력 ----------------
    def cmd_state(self, t):
        s = self.cmd.sample(t)
        return (self.q_meas.copy(), np.zeros(4)) if s is None else s

    def send(self, t0, ts, Q, QD):
        m = JointTrajectory()
        m.header.stamp = time_msg(t0)
        m.joint_names = list(K.NAMES)
        for t, q, qd in zip(ts, Q, QD):
            pt = JointTrajectoryPoint()
            pt.positions, pt.velocities = [float(v) for v in q], [float(v) for v in qd]
            pt.time_from_start = duration_msg(t)
            m.points.append(pt)
        self.pub_traj.publish(m)
        self.cmd.add(t0, ts, Q, QD)

    def grip(self, on):
        self.pub_grip.publish(Bool(data=bool(on)))

    def reset(self, why):
        self.get_logger().warn(f"상태 초기화: {why}")
        self.enc.clear()
        self.tracks, self.pending_slots = [], {}
        self.cmd = K.TrajBuffer()
        self.q_meas, self.held, self.last_release = None, False, None
        self.job = self.run()

    def tick(self):
        now = self.now()
        if now + 0.5 < getattr(self, "_last_now", 0.0):
            self.reset(f"시각이 뒤로 감 ({self._last_now:.2f} -> {now:.2f} s): 시뮬레이터가 다시 시작된 것으로 본다")
        self._last_now = now
        try:
            next(self.job)
        except StopIteration:
            pass
        except Exception as e:                      # 한 사이클이 실패해도 노드는 계속
            self.get_logger().error(f"작업 오류: {e}")
            self.job = self.run()

    def wait_until(self, t, cond=None):
        while self.now() < t:
            if cond is not None and cond():
                return True
            yield
        return cond() if cond is not None else True

    # ---------------- 계획 ----------------
    def ik(self, pose, near):
        """J3 처짐 보정을 넣은 IK: 명령 높이를 처짐만큼 올려서 실제 TCP 가 목표 높이에 오게 한다 (보정값은 측정으로 갱신)"""
        p = np.array(pose, float)
        p[2] += self.sag
        return K.ik(p, near)

    def duration(self, q0, q1):
        return K.min_jerk_duration(q0, q1, self.speed)

    def track_continuous(self, tr, t_i, q_i, step=0.02):
        """따라가는 구간 동안 관절(J4 포함)이 끊기지 않는지 미리 본다 (한 장 셀과 같은 수정, 2026-12-04)"""
        rel0 = K.ideal_rel()
        prev = q_i
        for tau in np.arange(step, T_DOWN + T_HOLD + T_UP + 1e-9, step):
            q = self.ik(K.tcp_for_board(self.predict(tr, t_i + tau), rel0), prev)
            if q is None or np.max(np.abs(q - prev)) > 0.3:
                return False
            prev = q
        return True

    def plan_intercept(self, tr, t_s, q_s):
        """(만나는 시각 t_i, 그때 관절 q_i, 관절 속도 qd_i). 구간을 벗어나거나 따라가는 도중 관절이 끊기면 None.
        J4 는 2π 다른 해도 있어서, 지금 J4 기준 해가 도중에 한계에 걸리면 ±2π 해로 다시 계획한다"""
        for k in (0, -1, 1):
            seed = np.array(q_s, float) + np.array([0.0, 0.0, 0.0, 2 * math.pi * k])
            plan = self._plan_intercept(tr, t_s, q_s, seed)
            if plan is not None and self.track_continuous(tr, plan[0], plan[1]):
                return plan
        return None

    def _plan_intercept(self, tr, t_s, q_s, seed):
        rel0 = K.ideal_rel()
        x_now = self.predict(tr, t_s)[0]
        if x_now > C.PICK_WINDOW_X[1]:
            return None
        t_enter = t_s + max(0.0, (C.PICK_WINDOW_X[0] - x_now) / max(self.v_belt, 1e-6))
        T, t_i, q_i = 0.4, None, None
        for _ in range(6):
            t_i = max(t_s + T, t_enter)
            q_i = self.ik(up(K.tcp_for_board(self.predict(tr, t_i), rel0)), seed)
            if q_i is None:
                return None
            T_need = self.duration(q_s, q_i) * 1.15 + 0.03
            if t_i - t_s >= T_need - 1e-3:
                break
            T = T_need
        t_end = t_i + T_DOWN + T_HOLD + T_UP
        if self.predict(tr, t_end)[0] > C.PICK_WINDOW_X[1]:
            return None
        q_h = self.ik(up(K.tcp_for_board(self.predict(tr, t_i + 0.01), rel0)), q_i)
        if q_h is None or self.ik(K.tcp_for_board(self.predict(tr, t_end), rel0), q_i) is None:
            return None
        return t_i, q_i, (q_h - q_i) / 0.01

    def tracking_segment(self, tr, t_i, q_i):
        """벨트를 따라가며 내려가기 / 흡착 대기 / 올라오기. 시각 t_i 기준 상대 시간 점들"""
        rel0 = K.ideal_rel()
        T = T_DOWN + T_HOLD + T_UP

        def dz(tau):
            if tau <= T_DOWN:
                return C.TRAVEL_CLEAR * (1 - smooth(tau / T_DOWN))
            if tau <= T_DOWN + T_HOLD:
                return 0.0
            return C.TRAVEL_CLEAR * smooth((tau - T_DOWN - T_HOLD) / T_UP)

        def q_at(tau, near):
            return self.ik(up(K.tcp_for_board(self.predict(tr, t_i + tau), rel0), dz(tau)), near)

        ts = list(np.arange(0.0, T, 0.01)) + [T]
        Q, QD, prev = [], [], q_i
        for tau in ts:
            q = q_at(tau, prev)
            h = 1e-3
            qd = (q_at(tau + h, q) - q_at(max(tau - h, 0.0), q)) / (h + min(h, tau))
            Q.append(q)
            QD.append(qd)
            prev = q
        Q = np.array(Q)
        if np.max(np.abs(np.diff(Q, axis=0))) > 0.3:      # 0.01 s 사이에 관절이 크게 튀면 (J4 뒤집힘 등) 이 계획은 쓰지 않는다
            self.get_logger().warn(f"따라가기 궤적에 관절 튐: {np.round(np.max(np.abs(np.diff(Q, axis=0)), axis=0), 3)}")
            return None
        return np.array(ts), Q, np.array(QD)

    def free_slot(self):
        ready, mask, _ = self.cont
        if not ready:
            return None
        now = self.now()
        for i, t in list(self.pending_slots.items()):           # 시뮬레이터가 반영했거나 오래됐으면 지운다
            if mask & (1 << i) or now - t > 1.0:
                del self.pending_slots[i]
        for i in range(len(SLOTS)):
            if not mask & (1 << i) and i not in self.pending_slots:
                return i
        return None

    # ---------------- 작업 ----------------
    # ---------------- 동작 단위 (Epson SPEL+ 명령에 대응. Epson 에뮬레이터 노드도 같은 것을 쓴다) ----------------
    def jump_track(self, tr, plan, t_s, q_s, qd_s):
        """= Jump Cnv_QueGet(1) : On vacuum : Wait.  만나는 자리로 가서 (벨트 속도로 도착) 따라가며 내려가 흡착하고 올라온다.
        결과: dict(ok, t_g, rel, bg, t_lift_end)   (ok=False 면 흡착 실패, 진공은 껐다)"""
        t_i, q_i, qd_i = plan
        ts1, Q1, QD1 = K.sample_segment(K.quintic(q_s, qd_s, q_i, qd_i, t_i - t_s), t_i - t_s)
        seg = self.tracking_segment(tr, t_i, q_i)
        if seg is None:
            return dict(ok=False, skipped=True)
        ts2, Q2, QD2 = seg
        off = t_i - t_s
        self.send(t_s, np.concatenate([ts1, off + ts2[1:]]), np.vstack([Q1, Q2[1:]]), np.vstack([QD1, QD2[1:]]))
        t_touch = t_i + T_DOWN
        t_lift_end = t_i + T_DOWN + T_HOLD + T_UP
        b = self.predict(tr, t_touch)
        ps = PoseStamped()
        ps.header.stamp = time_msg(t_touch)
        ps.header.frame_id = "world"
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = float(b[0]), float(b[1]), float(b[2])
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(b[3] / 2), math.cos(b[3] / 2)
        self.pub_target.publish(ps)
        yield from self.wait_until(t_touch - GRIP_ON_EARLY)
        self.grip(True)
        ok = yield from self.wait_until(t_touch + T_HOLD, cond=lambda: self.held)
        if not ok:
            partial = sum(1 for v in self.cups.values() if v == "Closed")
            self.grip(False)
            if partial:                                   # 한 컵만 붙음 = 부품 누락·위치 어긋남 의심 (불량 의심으로 따로 센다)
                self.stats["partial"] += 1
                self.get_logger().warn(f"부분 흡착 (불량 의심): 추적 {tr['id']}, 컵 {self.cups}")
            self.stats["grip_fail"] += 1
            bx = self.predict(tr, t_touch)
            others = sorted((math.hypot(o["s"] - tr["s"], o["y"] - tr["y"]) * 1000, o["id"], o["n"], o["done"]) for o in self.tracks if o is not tr)[:2]
            self.get_logger().warn(f"흡착 실패 (추적 {tr['id']}, 관측 {tr['n']} 회, 예측 x {bx[0]:.3f} y {bx[1]:.3f}, "
                                   f"가까운 추적 (mm, id, 관측, 끝남) {[(round(a, 1), b_, c, d) for a, b_, c, d in others]})")
            yield from self.wait_until(t_lift_end - LEAD)
            return dict(ok=False, skipped=False)
        t_g = self.now()
        self.stats["picked"] += 1
        # 보드가 TCP 에 어떻게 붙었는가 (비전 예측 기준): 놓을 때 보드 방향을 트레이에 맞추는 데 쓴다
        tcp_g = K.fk(self.cmd_state(t_g)[0])
        bg = self.predict(tr, t_g)
        c_, s_ = math.cos(tcp_g[3]), math.sin(tcp_g[3])
        d = bg[:2] - tcp_g[:2]
        rel = np.array([c_ * d[0] + s_ * d[1], -s_ * d[0] + c_ * d[1], -(C.TCP_Z_ABOVE_BOARD + C.PICK_GAP), K.wrap(bg[3] - tcp_g[3])])
        return dict(ok=True, t_g=t_g, rel=rel, bg=bg, t_lift_end=t_lift_end)

    def jump_place(self, slot, rel, bg, t_from, tr_id):
        """= Jump P(칸) : Off vacuum : Wait : 올라오기.  보드 방향 = 트레이 방향이 되는 TCP 자세로 내려가 놓는다. 결과: 놓은 시각"""
        goal = np.array(SLOTS[slot], float)
        goal[2] += C.PLACE_GAP
        place = K.tcp_for_board(goal, rel)
        t_p = max(self.now() + LEAD, t_from)
        q_p, qd_p = self.cmd_state(t_p)
        q_above = self.ik(up(place), q_p)
        q_place = self.ik(place, q_above)
        T1 = self.duration(q_p, q_above) * (1.15 if np.any(np.abs(qd_p) > 1e-6) else 1.0)
        T2 = self.duration(q_above, q_place)
        ta, Qa, QDa = K.sample_segment(K.quintic(q_p, qd_p, q_above, np.zeros(4), T1), T1)
        tb, Qb, QDb = K.sample_segment(K.quintic(q_above, np.zeros(4), q_place, np.zeros(4), T2), T2)
        self.send(t_p, np.concatenate([ta, T1 + tb[1:]]), np.vstack([Qa, Qb[1:]]), np.vstack([QDa, QDb[1:]]))
        yield from self.wait_until(t_p + T1 + T2)
        t_settle = self.now() + C.SETTLE_TIMEOUT

        def settled():
            a = K.fk(self.q_meas)
            return (np.hypot(*(a[:2] - place[:2])) < C.SETTLE_TOL_XY and abs(a[2] - place[2]) < C.SETTLE_TOL_Z
                    and abs(math.degrees(K.wrap(a[3] - place[3]))) < C.SETTLE_TOL_YAW_DEG)
        yield from self.wait_until(t_settle, cond=settled)
        self.grip(False)
        yield from self.wait_until(self.now() + C.RELEASE_DWELL)
        t_r = self.now()
        self.pending_slots[slot] = t_r
        self.stats["placed"] += 1
        cyc = None if self.last_release is None else t_r - self.last_release
        self.last_release = t_r
        self.get_logger().info(f"놓음: 칸 {slot}, 추적 {tr_id}, 돌린 각 {math.degrees(K.wrap(goal[3] - bg[3])):+.1f} deg, "
                               f"사이클 {'-' if cyc is None else f'{cyc:.2f}'} s, J3 처짐 보정 {self.sag * 1000:.3f} mm (측정 {self.sag_n} 회), 누적 {self.stats}")
        # 올라오기 (다음 계획은 올라오는 도중에 이어받는다)
        t_u = self.now() + LEAD
        q_u, _ = self.cmd_state(t_u)
        Tu = self.duration(q_u, q_above)
        tu, Qu, QDu = K.sample_segment(K.quintic(q_u, np.zeros(4), q_above, np.zeros(4), Tu), Tu)
        self.send(t_u, tu, Qu, QDu)
        yield from self.wait_until(t_u + Tu * 0.5 - LEAD)
        return t_r

    def wait_slot(self):
        slot = self.free_slot()
        while slot is None:                           # 컨테이너 교체 중이면 들고 기다린다
            yield
            slot = self.free_slot()
        return slot

    # ---------------- 작업 (이 노드의 판단: 추적을 평균해 쌓고, 하류부터 만날 수 있는 것을 미리 계획) ----------------
    def run(self):
        while self.q_meas is None or not self.enc or self.now() <= 0.0:
            yield
        self.get_logger().info("준비 완료: 추적 집기 시작")
        while True:
            now = self.now()
            self.tracks = [tr for tr in self.tracks if not tr["done"] and self.predict(tr, now)[0] < C.BELT_X[1]]
            t_s = now + LEAD
            q_s, qd_s = self.cmd_state(t_s)
            plan, tr = None, None
            for c in sorted([t for t in self.tracks if t["n"] >= 2 and not t["claimed"]], key=lambda t: -t["s"]):
                plan = self.plan_intercept(c, t_s, q_s)
                if plan is not None:
                    tr = c
                    break
                if self.predict(c, t_s)[0] > C.PICK_WINDOW_X[1]:
                    c["done"] = True
                    self.stats["skipped"] += 1
            if plan is None:
                yield
                continue
            tr["claimed"] = True
            res = yield from self.jump_track(tr, plan, t_s, q_s, qd_s)
            tr["done"] = True
            if not res["ok"]:
                if res.get("skipped"):
                    self.stats["skipped"] += 1
                continue
            yield from self.wait_until(res["t_lift_end"] - LEAD)
            slot = yield from self.wait_slot()
            yield from self.jump_place(slot, res["rel"], res["bg"], res["t_lift_end"], tr["id"])


def main():
    rclpy.init()
    node = Picker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.get_logger().info(f"끝: {node.stats}")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
