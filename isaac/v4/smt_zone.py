"""[미니 SMT 셀] 구역 하역 (트레이째 교체, 문형 갠트리) 과 Tripler 보충 (가상 작업자). v3, 2026-12-02 사용자 승인

구역 하역 (도면: docs/smt_v3_zone_swap_plan.png)
    AMR 이 구역 정차 자리에 서면 그 구역의 문형 갠트리가 그 구역 종류의 트레이를 블록에서 들어 하역대에 놓고,
    하역대의 빈 트레이를 같은 자리에 꽂는다. 보드와 조립체는 포켓에 담긴 채 트레이와 함께 구역에 남는다.
        scrap (불량)       NG 트레이     r0c0, r1c0
        shipping (조립 완료) 완제품 트레이 r0c2, r0c3, r1c2, r1c3
        repair (수리 가능)  REPAIR 트레이  r0c1, r1c1
    트레이 하나: 그리퍼를 트레이 위로 -> 손가락을 닫고 FixedJoint 로 잡는다 -> 블록 잠금(Lock) 을 푼다 -> 들어 하역대의 빈 칸에 놓는다
              -> 하역대의 빈 트레이를 잡아 그 자리 방향으로 돌린 뒤 거치판 위에 놓고 블록에 다시 잠근다 (설계 자리로 묶는다)
    갠트리 축: 다리(x), 캐리지(y), z 축, 그리퍼 회전 (r1 줄 트레이는 180 deg 돌아 있다). 축은 kinematic 으로 움직이고 잡는 힘은 계산하지 않는다
    실패: 하역대에 빈 칸이 없으면 zone_full, 빈 트레이가 모자라면 no_empty_tray, 트레이를 그리퍼 아래에 맞추지 못하면 grip_failed

Tripler 보충 (가상 작업자, 몸체 없음. 2026-12-02 사용자 결정: 셀 옆 재고에서)
    셀 옆에 빈 Tripler 재고가 있다 (씬에는 그리지 않는다. 수량은 cfg.TRIPLER_STOCK). 조립체를 AMR 에 실어 네스트 자리가 비면,
    가상 작업자가 재고에서 하나를 꺼내 그 자리 (네스트 트레이의 핀) 에 놓는다. AMR 반출과는 상관없다.
    로봇 B 가 일하는 동안은 기다렸다가 기다림 상태일 때 놓는다. 로봇 B 의 동작은 바뀌지 않는다. 재고가 떨어지면 더 놓지 않고 한 번 알린다
"""

import numpy as np
import omni.usd
from isaacsim.core.prims import SingleRigidPrim, SingleXFormPrim
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics

import cell_config_v4 as cfg
import smt_robot

smt = cfg.smt
MM = 0.001
GRIP_ABOVE = 0.005              # 잡을 때 그리퍼 원점(손가락 위쪽 판) 이 트레이 윗면 위 이만큼
CARRY_Z = 0.56                  # 트레이를 들고 옆으로 움직이는 그리퍼 높이 (트레이 바닥 약 0.54: 블록 윗면 0.442, 하역대 위 트레이 0.446 위)
PLACE_GAP = 0.001               # 놓을 때 트레이 바닥이 자리 위 이만큼
GRIP_TOL = 0.006                # 그리퍼 가운데와 트레이 가운데가 이보다 멀면 잡지 않는다 (m)
SLOW = 0.10                     # 들고 내릴 때 z 속도 (m/s). 0.05 -> 0.10 (2026-12-03 시연용 최대 속도)
APPROACH = 0.025                # 5 차: 잡기 / 놓기 목표 위 이만큼부터만 SLOW (그 위는 빠르게)


def world_matrix(stage, path):
    return omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(path))


def fix_here(stage, path, body0, body1):
    """body1 을 지금 자리 그대로 body0 에 FixedJoint 로 묶는다"""
    rel = world_matrix(stage, body1) * world_matrix(stage, body0).GetInverse()
    return smt_robot.make_fixed_joint(stage, path, body0, body1, rel)


def yaw_quat(yaw_deg):
    h = np.radians(yaw_deg) / 2.0
    return np.array([np.cos(h), 0.0, 0.0, np.sin(h)])


class Gantry:
    """구역 하나의 문형 갠트리. 위치 = 그리퍼 원점 (x, y, z), yaw. step(dt) 로 목표까지 축마다 정한 속도로 간다"""

    def __init__(self, stage, zone):
        self.stage, self.zone = stage, zone
        self.root = f"{cfg.ZONE_PRIM}/{zone}/Gantry"
        g = stage.GetPrimAtPath(self.root + "/Gripper")
        t = g.GetAttribute("xformOp:translate").Get()
        self.pos = np.array([t[0], t[1], t[2]], dtype=float)
        self.zyaw = float(cfg.zone_yaw(zone))                     # 5 차: 구역 방향 (조립 완료 구역은 -90: 남쪽을 본다)
        self.yaw = self.zyaw
        self.target, self.target_yaw = self.pos.copy(), self.zyaw
        self.speed = np.array(cfg.GANTRY_SPEED, dtype=float)
        self.vel = np.zeros(3)
        self.yaw_speed = 360.0                                    # deg/s (5 차 180 -> 360)
        self.stop_xy = np.array(cfg.unload_stop(zone)[:2], dtype=float)
        self.ax_u = np.array([np.cos(np.radians(self.zyaw)), np.sin(np.radians(self.zyaw))])   # 구역 앞 방향 (브리지가 이 방향으로 움직인다)
        b = stage.GetPrimAtPath(self.root + "/Bridge").GetAttribute("xformOp:translate").Get()
        self.bridge_off = np.array([b[0], b[1]]) - self.stop_xy - self.ax_u * float(np.dot(np.array([b[0], b[1]]) - self.stop_xy, self.ax_u))   # 레일 사이 가운데 (앞 방향 성분 뺀 것)
        self.zs = {n: stage.GetPrimAtPath(f"{self.root}/{n}").GetAttribute("xformOp:translate").Get()[2] for n in ("Bridge", "Carriage")}
        self.rigid = SingleRigidPrim(self.root + "/Gripper", name=f"gantry_{zone}")
        self.rigid.initialize()
        self.usd = SingleXFormPrim(self.root + "/Gripper", name=f"gantry_{zone}_usd")
        self.finger_x = cfg.GANTRY_FINGER_OPEN
        self.home = self.pos.copy()
        self._apply()

    def go(self, x=None, y=None, z=None, yaw=None, z_speed=None):
        if x is not None:
            self.target[0] = x
        if y is not None:
            self.target[1] = y
        if z is not None:
            self.target[2] = z
        if yaw is not None:
            self.target_yaw = float(yaw)
        self.speed[2] = z_speed or cfg.GANTRY_SPEED[2]

    @property
    def arrived(self):
        return float(np.max(np.abs(self.target - self.pos))) < 1e-5 and abs(smt_robot.half_turn(self.target_yaw - self.yaw)) < 1e-3

    def step(self, dt):
        moved = False
        for i in range(3):                                        # 5 차: 축마다 가감속 (GANTRY_ACCEL) 이 있는 이동. 남은 거리에서 설 수 있는 속도 이하
            d = self.target[i] - self.pos[i]
            if abs(d) > 1e-9:
                a = cfg.GANTRY_ACCEL[i]
                v_stop = np.sqrt(2 * a * abs(d))
                v = min(self.speed[i], abs(self.vel[i]) + a * dt, v_stop + 1e-4)
                step = min(abs(d), v * dt)
                self.pos[i] += np.sign(d) * step
                self.vel[i] = np.sign(d) * v if step < abs(d) else 0.0
                moved = True
            else:
                self.vel[i] = 0.0
        dy = smt_robot.half_turn(self.target_yaw - self.yaw)
        if abs(dy) > 1e-6:
            self.yaw += np.sign(dy) * min(abs(dy), self.yaw_speed * dt)
            moved = True
        if moved:
            self._apply()

    def fingers(self, closed):
        self.finger_x = cfg.GANTRY_FINGER_CLOSE if closed else cfg.GANTRY_FINGER_OPEN
        for name, side in (("finger_w", -1), ("finger_e", 1)):
            self.stage.GetPrimAtPath(f"{self.root}/Gripper/{name}").GetAttribute("xformOp:translate").Set(Gf.Vec3d(side * self.finger_x, 0, 0))

    def _apply(self):
        x, y, z = self.pos
        u = float(np.dot(np.array([x, y]) - self.stop_xy, self.ax_u))
        bx, by = self.stop_xy + self.ax_u * u + self.bridge_off
        self.stage.GetPrimAtPath(self.root + "/Bridge").GetAttribute("xformOp:translate").Set(Gf.Vec3d(bx, by, self.zs["Bridge"]))
        self.stage.GetPrimAtPath(self.root + "/Carriage").GetAttribute("xformOp:translate").Set(Gf.Vec3d(x, y, self.zs["Carriage"]))
        self.stage.GetPrimAtPath(self.root + "/Column").GetAttribute("xformOp:translate").Set(Gf.Vec3d(x, y, z))
        q = yaw_quat(self.yaw)
        self.rigid.set_world_pose(position=self.pos.copy(), orientation=q)       # kinematic 강체: 물리와 화면 양쪽에 넣는다
        self.usd.set_world_pose(position=self.pos.copy(), orientation=q)


class ZoneUnloader:
    """세 구역의 갠트리와 하역대. start(zone, slots) 로 시작하고 step(dt) 를 물리 한 스텝마다 부른다. 끝나면 result 가 채워진다"""

    def __init__(self, stage, book, log, frames):
        self.stage, self.book, self.log, self.frames = stage, book, log, frames
        self.gantry = {z: Gantry(stage, z) for z in cfg.UNLOAD_ZONES}
        self.spots = {z: cfg.unload_table_spots(z) for z in cfg.UNLOAD_ZONES}
        self.table = {}                                          # 구역 -> [칸마다 (트레이 prim, ID, "empty" / "full") 또는 None]
        for z in cfg.UNLOAD_ZONES:
            cells = [None] * len(self.spots[z])
            for prim in stage.GetPrimAtPath(f"{cfg.ZONE_PRIM}/{z}").GetChildren():
                tid = prim.GetCustomDataByKey("tray_id")
                if not tid:
                    continue
                t = world_matrix(stage, str(prim.GetPath())).ExtractTranslation()
                k = int(np.argmin([np.hypot(t[0] - sx, t[1] - sy) for sx, sy in self.spots[z]]))
                cells[k] = (str(prim.GetPath()), tid, "empty")
            self.table[z] = cells
        self.tasks = {}                                          # 구역 -> 하역 동작 (v4: 두 AMR 이 다른 구역에서 같이 내릴 수 있다)
        self.results = {}                                        # 구역 -> 마지막 결과
        self.zone = None
        self.result = None
        self.n_joint = 0
        self.history = []

    def busy(self, zone=None):
        return bool(self.tasks) if zone is None else zone in self.tasks

    def result_of(self, zone):
        return self.results.get(zone)

    def stock(self, zone):
        cells = self.table[zone]
        return dict(full=sum(1 for c in cells if c and c[2] == "full"), capacity=len(cells),
                    empty_left=sum(1 for c in cells if c and c[2] == "empty"), free=sum(1 for c in cells if c is None))

    def start(self, zone, slots):
        self.zone, self.result = zone, None
        self.results[zone] = None
        self.tasks[zone] = self._run(zone, list(slots))

    def step(self, dt):
        for g in self.gantry.values():
            g.step(dt)
        for zone, task in list(self.tasks.items()):
            try:
                next(task)
            except StopIteration:
                del self.tasks[zone]
            except Exception as e:                               # 갠트리 오류: 하역을 멈추고 실패로 알린다
                self.log(f"구역 하역 ({zone}): 오류로 멈춤 - {type(e).__name__}: {e}")
                self.results[zone] = self.result = dict(zone=zone, ok=False, swapped=[], failed=[dict(reason="gantry_error", message=str(e)[:200])])
                del self.tasks[zone]

    # ---------- 동작 ----------
    def _wait(self, g):
        while not g.arrived:
            yield

    def _move(self, g, x, y, z, yaw=None):
        """옆으로 갈 때는 먼저 위로 (지금 높이와 목표 높이 중 높은 쪽까지), 옆으로, 그다음 내려간다.
        5 차 (사용자 "트레이 올리거나 내릴 때만 천천히, 이동 시에는 빠르게"): 옆 / 위아래 이동은 빠르게, 목표 위 APPROACH 부터만 SLOW 로"""
        top = max(g.pos[2], z, CARRY_Z)
        g.go(z=top)
        yield from self._wait(g)
        g.go(x=x, y=y, yaw=yaw)
        yield from self._wait(g)
        if top - z > APPROACH:
            g.go(z=z + APPROACH)
            yield from self._wait(g)
        g.go(z=z, z_speed=SLOW)
        yield from self._wait(g)

    def _joint_path(self, name):
        self.n_joint += 1
        return f"{cfg.ZONE_PRIM}/Joints/{name}_{self.n_joint}"

    def _grip(self, g, tray, contents):
        """그리퍼 아래 트레이를 잡는다. 내용물은 트레이에 묶는다. 결과: 그리퍼 조인트 경로"""
        pos, _ = smt_robot.pose_of(self.stage, tray)
        miss = np.hypot(pos[0] - g.pos[0], pos[1] - g.pos[1])
        if miss > GRIP_TOL:
            raise RuntimeError(f"{tray.split('/')[-1]} 가 그리퍼 아래에서 {miss * 1000:.1f} mm 벗어남")
        g.fingers(True)
        for _ in range(10):
            yield
        for prim in contents:
            if self.stage.GetPrimAtPath(prim):
                fix_here(self.stage, self._joint_path("content"), tray, prim)
        joint = self._joint_path("grip")
        fix_here(self.stage, joint, f"{g.root}/Gripper", tray)
        for _ in range(5):
            yield
        return joint

    def _release(self, g, joint):
        self.stage.RemovePrim(joint)
        g.fingers(False)
        for _ in range(10):
            yield

    def _run(self, zone, slots):
        g = self.gantry[zone]
        asset = cfg.ZONE_TRAY_ASSET[zone]
        thick = (smt.T_PRODUCT if asset == "product_tray" else smt.T_PICO) * MM
        table_z = cfg.UNLOAD_TABLE_SIZE[2]
        st = self.stock(zone)
        swapped, failed = [], []
        if st["free"] == 0 and slots:
            self.log(f"구역 하역 ({zone}): 하역대에 빈 칸이 없다 (찬 트레이 {st['full']} 장) -> 하역하지 않는다")
            self.results[zone] = self.result = dict(zone=zone, ok=False, swapped=[], failed=[dict(reason="zone_full", slot=s) for s in slots])
            return
        for slot in slots:
            block = f"{cfg.tray_root_of(slot)}/Block"            # v4: 자리마다 그 AMR 의 블록
            cells = self.table[zone]
            free = [k for k, c in enumerate(cells) if c is None]
            empty = [k for k, c in enumerate(cells) if c and c[2] == "empty"]
            if not empty:
                failed.append(dict(reason="no_empty_tray", slot=slot))
                self.log(f"구역 하역 ({zone}): 빈 트레이가 없어 {slot} 는 내리지 않는다")
                continue
            if not free:
                failed.append(dict(reason="zone_full", slot=slot))
                self.log(f"구역 하역 ({zone}): 하역대에 빈 칸이 없어 {slot} 는 내리지 않는다")
                continue
            old = smt_robot.amr_tray_path(slot)
            old_id = smt_robot.AMR["tray_id"].get(slot)
            pos, yaw = smt_robot.pose_of(self.stage, old)
            # 1. 찬 트레이를 잡아 들어 올린다
            yield from self._move(g, pos[0], pos[1], pos[2] + GRIP_ABOVE, yaw)
            try:
                joint = yield from self._grip(g, old, smt_robot.AMR["tray_contents"].get(old, []))
            except RuntimeError as e:
                failed.append(dict(reason="grip_failed", slot=slot, message=str(e)))
                self.log(f"구역 하역 ({zone}): {slot} 를 잡지 못했다 ({e})")
                g.go(z=CARRY_Z)
                yield from self._wait(g)
                continue
            self.stage.GetPrimAtPath(smt_robot.AMR["lock"][slot]).GetAttribute("physics:jointEnabled").Set(False)
            g.go(z=g.pos[2] + cfg.GANTRY_LIFT, z_speed=SLOW)
            yield from self._wait(g)
            # 2. 하역대의 빈 칸 (서쪽부터) 에 방향 0 deg 로 놓는다
            k = free[0]
            sx, sy = self.spots[zone][k]
            yield from self._move(g, sx, sy, table_z + thick + PLACE_GAP + GRIP_ABOVE, g.zyaw)
            yield from self._release(g, joint)
            cells[k] = (old, old_id, "full")
            # 3. 빈 트레이 (동쪽부터) 를 잡아 그 자리 방향으로 돌려 거치판 위에 놓고 블록에 잠근다
            k2 = empty[-1]
            new, new_id, _ = cells[k2]
            ex, ey = self.spots[zone][k2]
            npos, _ = smt_robot.pose_of(self.stage, new)
            yield from self._move(g, npos[0], npos[1], npos[2] + GRIP_ABOVE, g.zyaw)
            try:
                joint = yield from self._grip(g, new, [])
            except RuntimeError as e:
                failed.append(dict(reason="grip_failed", slot=slot, message=str(e)))
                self.log(f"구역 하역 ({zone}): 빈 트레이를 잡지 못했다 ({e}). {slot} 는 빈 채로 둔다")
                continue
            cells[k2] = None
            g.go(z=g.pos[2] + cfg.GANTRY_LIFT, z_speed=SLOW)
            yield from self._wait(g)
            local = self._slot_local(slot)                       # 블록 좌표의 설계 자리
            want = local * world_matrix(self.stage, block)
            t = want.ExtractTranslation()
            r = want.ExtractRotationMatrix()
            want_yaw = float(np.degrees(np.arctan2(r[0][1], r[0][0])))
            yield from self._move(g, t[0], t[1], t[2] + PLACE_GAP + GRIP_ABOVE, want_yaw)
            lock = self._joint_path(f"lock_{slot}")
            smt_robot.make_fixed_joint(self.stage, lock, block, new, local)          # 설계 자리로 묶는다
            self.stage.RemovePrim(joint)                          # 같은 스텝에 그리퍼 쪽 조인트를 지운다
            g.fingers(False)
            for _ in range(10):
                yield
            smt_robot.AMR["tray"][slot], smt_robot.AMR["lock"][slot], smt_robot.AMR["tray_id"][slot] = new, lock, new_id
            swapped.append(dict(slot=slot, out=old_id, **{"in": new_id}, out_prim=old, in_prim=new, table_cell=k))
            self.log(f"구역 하역 ({zone}): {slot} 트레이 {old_id} -> 하역대 칸 {k}, 빈 트레이 {new_id} -> {slot}")
        g.go(z=cfg.GANTRY_PARK_Z)
        yield from self._wait(g)
        g.go(x=g.home[0], y=g.home[1], yaw=g.zyaw)
        yield from self._wait(g)
        self.results[zone] = self.result = dict(zone=zone, ok=not failed, swapped=swapped, failed=failed, stock=self.stock(zone))
        self.history.append(self.result)

    def _slot_local(self, slot):
        """자리 트레이의 블록 좌표 자세 (Gf.Matrix4d, m). 블록 원점 = 블록 바닥 한가운데 (v4: 한 줄 블록, 블록 x 축 = AMR 앞)
        트레이는 블록과 같은 방향으로 얹혀 있다 (블록 좌표 yaw 0)"""
        kind = [k for s, r, c, k, x, y in smt.amr_slots() if s == slot][0]
        amr = smt.amr_of(slot)
        _, x, y, z, yaw = smt.PLACEMENTS[f"{kind}_{slot}"]
        _, bx, by, bz, byaw = smt.PLACEMENTS[f"{amr}_tray"]
        c, s_ = np.cos(np.radians(byaw)), np.sin(np.radians(byaw))
        dx, dy = x - bx, y - by
        m = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw - byaw))
        m.SetTranslateOnly(Gf.Vec3d((c * dx + s_ * dy) * MM, (-s_ * dx + c * dy) * MM, (z - bz) * MM))
        return m


class TriplerSupply:
    """가상 작업자: 네스트 자리가 비면 (조립체를 AMR 에 실었다) 셀 옆 재고에서 새 Tripler 를 꺼내 놓는다. 물리 한 스텝마다 step()"""

    def __init__(self, stage, b_status, log, frames, emit=None, stock=None, now=None):
        self.stage, self.b, self.log, self.frames, self.emit, self.now = stage, b_status, log, frames, emit, now
        self.stock = cfg.TRIPLER_STOCK if stock is None else int(stock)   # 셀 옆 재고에 남은 빈 Tripler
        self.count = 0
        self.history = []
        self._empty_logged = False

    def _gone(self):
        """Tripler 를 AMR 에 실어 보낸 네스트 자리 [(자리 번호, 포켓 이름)]"""
        out = []
        asms = self.b.get("assemblies") or {}
        for i, key in sorted((self.b.get("nest_slots") or {}).items()):
            if asms.get(key, {}).get("state") == "shipped":
                out.append((i, self.b["tripler_pocket"][key]))
        return out

    def step(self):
        gone = self._gone()
        if not gone:
            return []
        if self.b.get("state") not in (None, "idle", "wait"):     # 로봇 B 가 일하는 동안은 기다린다 (네스트 위에 팔이 올 수 있다)
            return []
        if self.stock <= 0:
            if not self._empty_logged:
                self._empty_logged = True
                self.log(f"Tripler 보충: 셀 옆 재고가 없다 (빈 네스트 자리 {[i for i, _ in gone]}). 재고를 채울 때까지 보충하지 않는다")
            return []
        gone = gone[:self.stock]
        nest = f"{cfg.SMT_PRIM}/tripler_nest_tray"
        m = world_matrix(self.stage, nest)
        done = []
        for i, pocket in gone:
            self.count += 1
            key = f"tripler_s{self.count}"
            path = f"{cfg.SMT_PRIM}/{key}"
            p = m.Transform(Gf.Vec3d(*[v * MM for v in self.frames["tripler_nest_tray"]["tripler_seats"][pocket]]))
            x = UsdGeom.Xform.Define(self.stage, path)
            x.GetPrim().GetReferences().AddReference(str(cfg.SMT_ASSET_DIR / "tripler" / "tripler.usd"))
            x.ClearXformOpOrder()
            # 부모(/World/SMT)는 셀 원점으로 옮겨져 있다: 월드 좌표를 부모 좌표로 바꿔 넣는다 (2026-12-02 밤 고침: 그 전에는 셀 원점만큼 엉뚱한 곳에 생겼다)
            x.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(world_matrix(self.stage, cfg.SMT_PRIM).GetInverse().Transform(Gf.Vec3d(p[0], p[1], p[2])))
            x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(1, 0, 0, 0))
            prim = x.GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(prim)
            UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(cfg.SMT_MASS["tripler"])
            PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateSleepThresholdAttr(0.0)
            _world_lock(self.stage, f"{cfg.SMT_PRIM}_Joints/{key}_lock", path)   # 로봇 B 가 조립하는 동안 고정하는 조인트 (씬의 처음 2 장과 같다)
            self.b["nest_slots"][i] = key
            self.b["tripler_pocket"][key] = pocket
            self.stock -= 1
            done.append(i)
            self.history.append(dict(nest=i, tripler=key, sim_time=round(self.now(), 2) if self.now else None, stock_left=self.stock))
        if done:
            self.log(f"Tripler 보충 (가상 작업자, 셀 옆 재고): 네스트 자리 {done} 에 새 Tripler. 재고 {self.stock} 장 남음")
            if self.emit:
                self.emit("amr", "tripler_supplied", nest=done)   # 약속 v2 는 src = amr 로 정해 두었다 (보충은 AMR 과 상관없다: v3 요청 문서 A-7)
        return done


def _world_lock(stage, path, body1):
    """body1 을 지금 자리 그대로 월드에 고정 (build_scene_v4.fixed_joint 의 body0 = None 과 같다)"""
    joint = UsdPhysics.FixedJoint.Define(stage, path)
    m1 = world_matrix(stage, body1)
    joint.CreateBody1Rel().SetTargets([Sdf.Path(body1)])
    rot = m1.GetOrthonormalized().ExtractRotationQuat()
    joint.CreateLocalPos0Attr(Gf.Vec3f(m1.ExtractTranslation()))
    joint.CreateLocalRot0Attr(Gf.Quatf(float(rot.GetReal()), Gf.Vec3f(rot.GetImaginary())))
    joint.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    joint.CreateExcludeFromArticulationAttr(True)
    joint.CreateJointEnabledAttr(True)
    return joint
