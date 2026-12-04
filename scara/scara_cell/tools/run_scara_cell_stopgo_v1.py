"""SCARA 단위 시험 셀: 컨베이어로 무작위 자세의 PCB 가 들어오면 집어서 올바른 방향으로 돌려 트레이 6 칸에 놓는다.
6 칸이 차면 컨테이너가 빠지고 빈 컨테이너가 들어온다. 사이클 시간과 놓은 정확도를 잰다.

실행:
    ~/isaacsim/python.sh ~/scara_cell/run_scara_cell.py                       # 화면으로 보기 (계속 돈다)
    ~/isaacsim/python.sh ~/scara_cell/run_scara_cell.py --headless --pcbs 12 --quit-when-done --report out/report.json
옵션:
    --pcbs N            N 장 처리하고 멈춘다 (0 = 끝없이)
    --speed S           궤적 속도/가속도 배율 (기본 1.0)
    --seed N            스폰 난수 씨앗
    --belt-speed V      컨베이어 속도 m/s (기본 0.25). 올리면 로봇이 PCB 를 덜 기다린다
    --snapshot DIR      장면 사진 저장 (집어서 옮기는 중, 컨테이너가 찼을 때, 끝)
    --quit-when-done    다 하면 종료

그리퍼: 지금은 '가상 흡착' (집는 자리에 TCP 가 들어오면 보드를 TCP 에 고정해서 따라가게 한다).
        치수와 보드-TCP 관계는 개발 중인 그리퍼의 gripper_params.json 을 따른다. 실제 그리퍼가 나오면 VirtualSuction 만 바꾼다.
보드 자세: 지금은 시뮬레이션 정답값을 쓴다 (나중에 비전으로 바꿀 자리: Feeder.detect()).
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
ap.add_argument("--pcbs", type=int, default=0)
ap.add_argument("--speed", type=float, default=1.0)
ap.add_argument("--seed", type=int, default=None)
ap.add_argument("--belt-speed", type=float, default=None, help="컨베이어 속도 m/s (기본 cell_config.BELT_SPEED)")
ap.add_argument("--snapshot", type=str, default="")
ap.add_argument("--quit-when-done", action="store_true")
ap.add_argument("--report", type=str, default="")
args, _ = ap.parse_known_args()
if args.headless and args.pcbs == 0:
    args.pcbs = 12                                  # 화면 없이 끝없이 돌지 않게

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": args.headless})

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim, SingleXFormPrim  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402

import cell_config as C  # noqa: E402
import cell_scene  # noqa: E402
import scara_kin as K  # noqa: E402

DT = C.PHYSICS_DT
if args.belt_speed:
    C.BELT_SPEED = args.belt_speed
rng = np.random.default_rng(args.seed)


def yaw_of(quat):
    w, x, y, z = [float(v) for v in quat]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def quat_z(yaw):
    return np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])


def pose4(rigid):
    p, q = rigid.get_world_pose()
    return np.array([p[0], p[1], p[2], yaw_of(q)])


_parked = [0]


def park(stage, pcb):
    """실행 중에는 강체 prim 을 지우면 물리 뷰가 깨진다 (2026-12-03 확인). 대신 화면 밖 바닥으로 옮기고 숨긴다"""
    r = pcb.get("rigid")
    if r is not None:
        k = _parked[0]
        _parked[0] += 1
        r.set_world_pose(position=np.array([3.0 + 0.06 * (k % 30), 3.0 + 0.08 * (k // 30), C.FLOOR_Z + 0.01]),
                         orientation=np.array([1.0, 0, 0, 0]))
        r.set_linear_velocity(np.zeros(3))
        r.set_angular_velocity(np.zeros(3))
    from pxr import UsdGeom
    UsdGeom.Imageable(stage.GetPrimAtPath(pcb["path"])).MakeInvisible()
    pcb["rigid"] = None


def wait(seconds):
    for _ in range(max(1, int(round(seconds / DT)))):
        yield


class Clock:
    t = 0.0


# ============================================================
# 컨베이어: PCB 스폰 -> 이동 -> 집는 자리에서 정지
# ============================================================
class Feeder:
    def __init__(self, stage):
        self.stage, self.n = stage, 0
        self.pcb = None              # dict(path, rigid, state: new|moving|ready, t_spawn, t_ready)
        self.next_spawn = 0.3

    def step(self):
        if self.pcb is None:
            if Clock.t >= self.next_spawn:
                self.spawn()
            return
        p = self.pcb
        if p["rigid"] is None:       # 만든 다음 스텝에 물리 쪽 핸들을 잡는다
            p["rigid"] = SingleRigidPrim(p["path"], name=p["path"].split("/")[-1])
            p["rigid"].initialize()
            p["state"] = "moving"
            return
        if p["state"] == "moving":
            if p["rigid"].get_world_pose()[0][0] >= C.PICK_SENSOR_X:
                p["rigid"].set_linear_velocity(np.zeros(3))
                p["state"], p["t_ready"] = "ready", Clock.t
            else:
                v = p["rigid"].get_linear_velocity()
                p["rigid"].set_linear_velocity(np.array([C.BELT_SPEED, 0.0, min(float(v[2]), 0.0)]))

    def spawn(self):
        yaw = math.radians(rng.choice(C.SPAWN_YAW_BASES_DEG) + rng.uniform(-C.SPAWN_YAW_JITTER_DEG, C.SPAWN_YAW_JITTER_DEG))
        y0 = (C.BELT_Y[0] + C.BELT_Y[1]) / 2
        pos = (C.SPAWN_X + rng.uniform(-C.SPAWN_JITTER_X, C.SPAWN_JITTER_X), y0 + rng.uniform(-C.SPAWN_JITTER_Y, C.SPAWN_JITTER_Y),
               C.BELT_TOP_Z + C.PCB_BOTTOM_BELOW_ORIGIN + 0.002)
        path = f"/World/PCBs/pcb_{self.n:04d}"
        cell_scene.add_pcb(self.stage, path, pos, yaw)
        self.pcb = dict(path=path, rigid=None, state="new", t_spawn=Clock.t, t_ready=None, spawn_yaw=math.degrees(yaw), id=self.n)
        self.n += 1

    def detect(self):
        """집을 수 있는 PCB 의 자세 (x, y, z, yaw). 지금은 정답값 (나중에 비전 결과로 바꾼다)"""
        if self.pcb is None or self.pcb["state"] != "ready":
            return None
        return pose4(self.pcb["rigid"])

    def taken(self):
        """로봇이 집어 올렸다: 다음 PCB 예약"""
        p, self.pcb = self.pcb, None
        self.next_spawn = Clock.t + rng.uniform(*C.SPAWN_DELAY)
        return p


# ============================================================
# 트레이 컨테이너: 빈 칸 관리 + 교체 동작
# ============================================================
class Container:
    def __init__(self, stage, slots):
        self.stage, self.slots = stage, slots
        self.usd = SingleXFormPrim("/World/Container", name="container_usd")
        self.rigid = SingleRigidPrim("/World/Container", name="container")
        self.rigid.initialize()
        self.offset = 0.0
        self.filled = {}            # 칸 번호 -> PCB dict
        self.reserved = set()
        self.ready = True
        self.exchanges = 0
        self.mover = None

    def free_slot(self):
        for i in range(len(self.slots)):
            if i not in self.filled and i not in self.reserved:
                return i
        return None

    def target(self, i):
        """칸 i 에 놓인 보드 원점의 목표 자세 (x, y, z, yaw)"""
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
        """가득 찬 컨테이너를 빼고 빈 컨테이너를 들인다 (제너레이터). delay: 마지막 보드 자세를 잴 시간을 준다"""
        self.ready = False
        yield from wait(delay)
        for goal in (C.EXCHANGE_DX,):
            while abs(self.offset - goal) > 1e-6:
                step = math.copysign(min(abs(goal - self.offset), C.EXCHANGE_SPEED * DT), goal - self.offset)
                self._place(self.offset + step)
                yield
        for p in self.filled.values():          # 다 찬 트레이의 보드를 치운다 (= 컨테이너 반출)
            park(self.stage, p)
        self.filled.clear()
        yield
        while abs(self.offset) > 1e-6:          # 빈 컨테이너 들어옴
            step = math.copysign(min(abs(self.offset), C.EXCHANGE_SPEED * DT), -self.offset)
            self._place(self.offset + step)
            yield
        self.exchanges += 1
        self.ready = True


# ============================================================
# 그리퍼 (임시): 가상 흡착
# ============================================================
class VirtualSuction:
    """grip(): TCP 가 보드의 집는 자리에 충분히 가까우면 지금 상대 자세 그대로 보드를 TCP 에 고정한다.
    step(): 매 스텝 보드를 TCP 자세로 옮긴다.  release(): 놓는다 (보드는 물리로 떨어진다)"""

    def __init__(self, robot):
        self.robot, self.held, self.rel = robot, None, None

    def grip(self, pcb):
        tcp = self.robot.tcp_actual()
        board = pose4(pcb["rigid"])
        want = K.tcp_for_board(board, K.ideal_rel())
        exy, ez = float(np.hypot(*(tcp[:2] - want[:2]))), abs(float(tcp[2] - want[2]))
        if exy > C.GRIP_TOL_XY or ez > C.GRIP_TOL_Z:
            return False, f"흡착 실패: 집는 자리와 xy {exy * 1000:.2f} mm, z {ez * 1000:.2f} mm 떨어짐"
        # 보드 원점을 TCP 좌표로 (지금 상대 자세 그대로 붙인다)
        c, s = math.cos(tcp[3]), math.sin(tcp[3])
        d = board[:2] - tcp[:2]
        self.rel = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], board[2] - tcp[2], K.wrap(board[3] - tcp[3])])
        self.held = pcb
        return True, ""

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


# ============================================================
# SCARA
# ============================================================
class Scara:
    def __init__(self, world):
        self.art = world.scene.add(SingleArticulation("/World/scara", name="scara"))
        self.idx = None
        self.q_cmd = None

    def setup(self):
        self.idx = np.array([self.art.get_dof_index(n) for n in K.NAMES])
        self.q_cmd = self.q_meas()

    def q_meas(self):
        return np.array(self.art.get_joint_positions())[self.idx]

    def tcp_actual(self):
        return K.fk(self.q_meas())

    def send(self, q, qd=None):
        self.art.apply_action(ArticulationAction(joint_positions=np.asarray(q, float),
                                                 joint_velocities=None if qd is None else np.asarray(qd, float),
                                                 joint_indices=self.idx))

    def teleport(self, q):
        self.art.set_joint_positions(np.asarray(q, float), joint_indices=self.idx)
        self.art.set_joint_velocities(np.zeros(4), joint_indices=self.idx)
        self.q_cmd = np.asarray(q, float)
        self.send(q, np.zeros(4))

    def move_q(self, q_goal):
        T = K.min_jerk_duration(self.q_cmd, q_goal, args.speed)
        traj = K.min_jerk(self.q_cmd, q_goal, T)
        t = 0.0
        while t < T:
            t += DT
            q, qd = traj(t)
            self.send(q, qd)
            yield
        self.q_cmd = np.asarray(q_goal, float)
        self.send(self.q_cmd, np.zeros(4))

    def move(self, pose):
        q = K.ik(pose, self.q_cmd)
        if q is None:
            raise RuntimeError(f"IK 실패: {np.round(pose, 4)}")
        yield from self.move_q(q)

    def settle(self, pose):
        """실제 TCP 가 목표 안에 들어올 때까지 (최대 SETTLE_TIMEOUT). 결과: 남은 오차 (xy m, z m, yaw deg)"""
        t = 0.0
        while True:
            a = self.tcp_actual()
            e = (float(np.hypot(*(a[:2] - pose[:2]))), abs(float(a[2] - pose[2])), abs(math.degrees(K.wrap(a[3] - pose[3]))))
            if (e[0] < C.SETTLE_TOL_XY and e[1] < C.SETTLE_TOL_Z and e[2] < C.SETTLE_TOL_YAW_DEG) or t >= C.SETTLE_TIMEOUT:
                return e
            t += DT
            yield


def up(pose, dz=C.TRAVEL_CLEAR):
    p = np.array(pose, float)
    p[2] += dz
    return p


# ============================================================
# 작업 순서
# ============================================================
class Stats:
    def __init__(self):
        self.rows, self.events = [], []


def task(robot, gripper, feeder, container, stats, snap):
    rel0 = K.ideal_rel()
    # 대기 자세: 집는 자리 위
    y0 = (C.BELT_Y[0] + C.BELT_Y[1]) / 2
    ready_board = np.array([C.PICK_SENSOR_X, y0, C.BELT_TOP_Z + C.PCB_BOTTOM_BELOW_ORIGIN, 0.0])
    yield from robot.move(up(K.tcp_for_board(ready_board, rel0)))
    last_release = None
    t_free = Clock.t
    done = 0
    while args.pcbs == 0 or done < args.pcbs:
        # ---- 집기 ----
        while feeder.detect() is None:
            yield
        t_start = Clock.t
        board = feeder.detect()
        pick = K.tcp_for_board(board, rel0)
        yield from robot.move(up(pick))
        yield from robot.move(pick)
        err_pick = yield from robot.settle(pick)
        ok, why = gripper.grip(feeder.pcb)
        if not ok:
            stats.events.append(dict(t=Clock.t, pcb=feeder.pcb["id"], event="grip_fail", why=why))
            print(f"[cell] {why}")
            feeder.pcb["fails"] = feeder.pcb.get("fails", 0) + 1
            yield from robot.move(up(pick))
            if feeder.pcb["fails"] >= 3:                  # 세 번 못 집으면 버린다
                bad = feeder.taken()
                park(feeder.stage, bad)
                print(f"[cell] PCB {bad['id']} 버림 (흡착 3 회 실패)")
            yield from wait(0.2)
            continue
        yield from wait(C.GRIP_DWELL)
        t_grip = Clock.t
        yield from robot.move(up(pick))
        pcb = feeder.taken()
        # ---- 놓기 ----
        slot = None
        while slot is None or not container.ready:
            slot = container.free_slot() if container.ready else None
            if slot is None:
                yield
        container.reserved.add(slot)
        goal = container.target(slot)
        goal[2] += C.PLACE_GAP
        place = K.tcp_for_board(goal, gripper.rel)
        snap.maybe("carry")
        yield from robot.move(up(place))
        yield from robot.move(place)
        err_place = yield from robot.settle(place)
        gripper.release()
        yield from wait(C.RELEASE_DWELL)
        t_release = Clock.t
        container.reserved.discard(slot)
        container.filled[slot] = pcb
        yield from robot.move(up(place))
        cycle = None if last_release is None else t_release - last_release
        last_release = t_release
        row = dict(pcb=pcb["id"], slot=slot, spawn_yaw_deg=round(pcb["spawn_yaw"], 1),
                   robot_wait_s=round(t_start - t_free, 3),
                   pick_to_release_s=round(t_release - t_start, 3), cycle_s=None if cycle is None else round(cycle, 3),
                   settle_err_pick_mm=round(err_pick[0] * 1000, 2), settle_err_place_mm=round(err_place[0] * 1000, 2),
                   turn_deg=round(math.degrees(K.wrap(goal[3] - board[3])), 1), t_release=t_release, check=None)
        stats.rows.append(row)
        done += 1
        # 놓은 뒤 CHECK_DELAY 에 보드 자세 측정 (다음 동작과 겹쳐서)
        stats.events.append(dict(kind="check", at=t_release + C.CHECK_DELAY, row=row, rigid=pcb["rigid"], goal=container.target(slot)))
        if container.full():
            snap.maybe("container_full")
            stats.events.append(dict(kind="exchange_start", t=Clock.t))
            container.mover = container.exchange(delay=C.CHECK_DELAY + 0.05)
        # 다음 PCB 가 이미 있으면 그 위로, 없으면 대기 자세로
        nxt = feeder.detect()
        target = K.tcp_for_board(nxt, rel0) if nxt is not None else K.tcp_for_board(ready_board, rel0)
        yield from robot.move(up(target))
        t_free = Clock.t


def run_checks(stats):
    keep = []
    for e in stats.events:
        if e.get("kind") == "check" and Clock.t >= e["at"]:
            r = e["rigid"]
            if r is not None:
                b, g = pose4(r), e["goal"]
                e["row"]["check"] = dict(xy_err_mm=round(float(np.hypot(*(b[:2] - g[:2]))) * 1000, 2),
                                         yaw_err_deg=round(math.degrees(K.wrap(b[3] - g[3])), 2),
                                         z_err_mm=round(float(b[2] - g[2]) * 1000, 2))
                row = e["row"]
                print(f"[cell] PCB {row['pcb']:3d} -> 칸 {row['slot']}  스폰 yaw {row['spawn_yaw_deg']:7.1f}  회전 {row['turn_deg']:7.1f} deg  "
                      f"PCB 기다림 {row['robot_wait_s']:.2f} s  집기~놓기 {row['pick_to_release_s']:.2f} s  사이클 {row['cycle_s'] if row['cycle_s'] is not None else '-'} s  "
                      f"놓은 오차 xy {row['check']['xy_err_mm']:.2f} mm, yaw {row['check']['yaw_err_deg']:+.2f} deg")
        else:
            keep.append(e)
    stats.events = keep


# ============================================================
# 사진 (선택)
# ============================================================
class Snap:
    def __init__(self, folder):
        self.folder = Path(folder) if folder else None
        self.done, self.pending = set(), []
        if self.folder:
            import omni.replicator.core as rep
            self.rep = rep
            self.folder.mkdir(parents=True, exist_ok=True)
            cam = rep.create.camera(position=(0.70, -1.15, 0.85), look_at=(-0.22, -0.02, 0.10))
            self.rp = rep.create.render_product(cam, (1280, 800))
            self.ann = rep.AnnotatorRegistry.get_annotator("rgb")
            self.ann.attach(self.rp)

    def maybe(self, name):
        if self.folder and name not in self.done:
            self.done.add(name)
            delay = 0.18 if name == "carry" else 0.0
            self.pending.append((Clock.t + delay, name))

    def step(self, force=None):
        if not self.folder:
            return
        names = [n for t, n in self.pending if Clock.t >= t] + ([force] if force else [])
        self.pending = [(t, n) for t, n in self.pending if Clock.t < t]
        for n in names:
            self.rep.orchestrator.step(rt_subframes=24, pause_timeline=False, delta_time=0.0)
            img = self.ann.get_data()
            from PIL import Image
            out = self.folder / f"{n}.png"
            Image.fromarray(np.asarray(img)[:, :, :3]).save(out)
            print(f"[cell] 사진 {out}")


# ============================================================
# 실행
# ============================================================
def main():
    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=C.RENDER_DT)
    stage = omni.usd.get_context().get_stage()
    world.scene.add_default_ground_plane(z_position=C.FLOOR_Z)
    slots = cell_scene.build_all(stage)
    robot = Scara(world)
    if not args.headless:
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=[0.70, -1.15, 0.85], target=[-0.22, -0.02, 0.10])
    world.reset()
    robot.setup()
    container = Container(stage, slots)
    feeder = Feeder(stage)
    gripper = VirtualSuction(robot)
    stats = Stats()
    snap = Snap(args.snapshot)
    # 시작 자세: 대기 자세로 바로 놓는다
    y0 = (C.BELT_Y[0] + C.BELT_Y[1]) / 2
    q0 = K.ik(up(K.tcp_for_board(np.array([C.PICK_SENSOR_X, y0, C.BELT_TOP_Z, 0.0]), K.ideal_rel())), np.array([0.6, 1.0, 0.0, 0.0]))
    robot.teleport(q0)
    job = task(robot, gripper, feeder, container, stats, snap)
    wall0 = time.time()
    finished = False
    print(f"[cell] 시작: 관절 {list(robot.art.dof_names)}, 물리 {1 / DT:.0f} Hz, 속도 배율 {args.speed}, 벨트 {C.BELT_SPEED} m/s")
    while app.is_running():
        feeder.step()
        if container.mover is not None:
            try:
                next(container.mover)
            except StopIteration:
                container.mover = None
                print(f"[cell] 컨테이너 교체 {container.exchanges} 회 완료 (t={Clock.t:.2f} s)")
        if not finished:
            try:
                next(job)
            except StopIteration:
                finished = True
                print(f"[cell] {args.pcbs} 장 처리 완료 (t={Clock.t:.2f} s)")
        gripper.step()
        world.step(render=not args.headless)
        Clock.t += DT
        run_checks(stats)
        snap.step()
        if finished and container.mover is None and not any(e.get("kind") == "check" for e in stats.events):
            if args.quit_when_done or args.headless:
                break
    snap.step(force="end")
    summary(stats, container, time.time() - wall0)
    app.close()


def summary(stats, container, wall):
    rows = [r for r in stats.rows if r["check"]]
    cyc = [r["cycle_s"] for r in rows if r["cycle_s"] is not None]
    p2r = [r["pick_to_release_s"] for r in rows]
    xy = [r["check"]["xy_err_mm"] for r in rows]
    yaw = [abs(r["check"]["yaw_err_deg"]) for r in rows]
    s = dict(pcbs=len(rows), exchanges=container.exchanges, sim_time_s=round(Clock.t, 2), wall_time_s=round(wall, 1),
             cycle_mean_s=round(float(np.mean(cyc)), 3) if cyc else None, cycle_max_s=round(float(np.max(cyc)), 3) if cyc else None,
             pick_to_release_mean_s=round(float(np.mean(p2r)), 3) if p2r else None,
             robot_wait_mean_s=round(float(np.mean([r["robot_wait_s"] for r in rows])), 3) if rows else None,
             throughput_per_min=round(60.0 / float(np.mean(cyc)), 1) if cyc else None,
             place_xy_err_max_mm=round(float(np.max(xy)), 2) if xy else None, place_yaw_err_max_deg=round(float(np.max(yaw)), 2) if yaw else None,
             grip_fail=sum(1 for e in stats.events if e.get("event") == "grip_fail"))
    print("[cell] 요약", json.dumps(s, ensure_ascii=False))
    if args.report:
        out = Path(args.report)
        out.parent.mkdir(parents=True, exist_ok=True)
        clean = [{k: v for k, v in r.items() if k not in ("t_release",)} for r in stats.rows]
        out.write_text(json.dumps(dict(summary=s, rows=clean), ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"[cell] 보고서 {out}")


if __name__ == "__main__":
    main()
