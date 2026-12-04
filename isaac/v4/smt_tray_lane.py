"""[미니 SMT 셀] 정상 트레이 레인 (v4 2 차, 2026-12-03 밤. 1203 업데이트 8, 9 번)

    8. 정상 트레이 (6 칸) 가 다 차면 레인을 따라 아래로 (그림의 아래 = 동쪽, 로봇 B 쪽 끝) 옮긴다
    9. 채우는 자리가 비면 오른쪽 (그림의 오른쪽 = 북쪽) 공급대에서 빈 트레이를 빠르게 밀어 넣는다

    레인 자리 (셀 mm, 트레이 가운데, 트레이 긴 변 = 레인 방향 x):
        fill   (2583, 88.5)   채우는 자리 (STEP 12-03 의 정상 트레이 자리). 스카라 B 가 정상 PCB 를 놓는다 (7 번, 다른 PC. 지금은 순간 이동)
        buffer (2814, 88.5)   기다리는 자리 (pick 이 차 있을 때)
        pick   (3045, 88.5)   로봇 B 가 가져가는 자리 (10 번에서 쓴다). 레인 동쪽 끝 (3128.7) 안쪽 10 mm
    공급대: fill 의 북쪽 (2583, 350), 빈 트레이가 쌓여 있다 (맨 위 트레이 바닥 = 레인 윗면 높이). 하나를 밀어 넣으면 쌓인 것이 한 칸 올라온다
    트레이는 kinematic 강체 (스크립트가 옮긴다). 옮기기 전에 포켓의 보드를 트레이에 FixedJoint 로 묶는다 (로봇 B 가 집을 때 푼다: 10 번)
"""

import numpy as np

import cell_config_v4 as cfg
import smt_robot
import smt_zone

smt = cfg.smt
MM = 0.001
LANE_SPEED = 0.50               # 찬 트레이를 레인으로 옮기는 속도 (m/s). 보드가 실려 있다 (묶어서 옮긴다). 5 차 0.20 -> 0.50 (번들 컨테이너 교체 2.0 m/s 참고)
FEED_SPEED = 1.00               # 빈 트레이를 공급대에서 밀어 넣는 속도 (m/s, "빠르게"). 5 차 0.60 -> 1.00
ACCEL = 2.0                     # 가감속 (m/s^2). 5 차 1.0 -> 2.0
FULL_SETTLE = 0.15              # 마지막 보드를 놓고 이만큼 기다린 뒤 옮긴다 (s). 5 차 0.3 -> 0.15
_fx, _fy = smt.OK_TRAY                                          # 채우는 자리 (3 차: 테이블과 같이 서쪽으로 0.4 m -> 2183)
_px = smt.TRAY_LANE["x"][1] - 74.0 - 10.0                       # 로봇 B 가 집는 자리: 레인 동쪽 끝 안쪽 10 mm (트레이 반 길이 74)
SPOTS = {"fill": (_fx, _fy), "buffer": ((_fx + _px) / 2, _fy), "pick": (_px, _fy)}
FEEDER = (_fx, 350.0)           # 공급대 가운데 (셀 mm). 테이블 북쪽 끝 (288.5) 밖 (트레이 y 295 ~ 405)
RECYCLE_WAIT = 1.0              # 로봇 B 가 다 비운 트레이를 이만큼 뒤에 공급대 맨 아래로 돌려보낸다 (s)
TRAY_YAW = 90.0                 # 트레이 긴 변 (148 mm) 을 레인 방향 (x) 으로 (STEP 12-03)
FEED_STACK = 8                  # 공급대에 쌓아 두는 빈 트레이 수 (씬: build_scene_v4)


def _lift_xf():
    from pxr import UsdGeom
    import omni.usd
    prim = omni.usd.get_context().get_stage().GetPrimAtPath(f"{cfg.TRAY_LANE_PRIM}/Feeder/Lift")
    return prim if prim and prim.IsValid() else None


def lane_z():
    """트레이 원점 (윗면) 높이 (월드 m): 레인 윗면 + 트레이 두께"""
    return (smt.TRAY_LANE["z"][1] + smt.T_PICO) * MM


def spot_world(name):
    x, y = SPOTS[name] if name in SPOTS else FEEDER
    w = cfg.smt_world(x, y)
    return np.array([w[0], w[1], lane_z()])


class _Move:
    def __init__(self, start, goal, speed):
        self.start, self.goal, self.speed = np.array(start, float), np.array(goal, float), speed
        self.dist = float(np.linalg.norm(self.goal - self.start))
        self.s = 0.0
        self.v = 0.0

    def step(self, dt):
        left = self.dist - self.s
        self.v = min(self.speed, self.v + ACCEL * dt, np.sqrt(2 * ACCEL * max(left, 0.0)) + 0.01)
        self.s = min(self.dist, self.s + self.v * dt)
        k = self.s / self.dist if self.dist > 1e-9 else 1.0
        return self.start + (self.goal - self.start) * k, self.s >= self.dist


class TrayLane:
    def __init__(self, stage, book, log, now, emit=None):
        self.stage, self.book, self.log, self.now, self.emit = stage, book, log, now, emit
        self.at = {"fill": f"{cfg.SMT_PRIM}/ok_buffer", "buffer": None, "pick": None}   # 자리 -> 트레이 prim
        self.feed = [str(p.GetPath()) for p in sorted(stage.GetPrimAtPath(cfg.TRAY_LANE_PRIM).GetChildren(), key=lambda p: p.GetName())
                     if p.GetName().startswith("Tray_")] if stage.GetPrimAtPath(cfg.TRAY_LANE_PRIM) else []
        self.moving = {}                                   # 트레이 -> (_Move, 끝나면 갈 자리 이름)
        self.holds = {}                                    # 보드 prim -> 트레이에 묶은 조인트 (로봇 B 가 집을 때 unbind)
        self.loaded = set()                                # 한 번이라도 찼던 트레이 (비면 회수)
        self._empty_since = None
        self._h = {}
        self.full_since = None
        self.history = []
        self.n_joint = 0
        self.book.ok_tray = self.at["fill"]
        self.log(f"정상 트레이 레인: 채우는 자리 {self.at['fill'].split('/')[-1]}, 공급대 빈 트레이 {len(self.feed)} 장")

    # ---------- 도우미
    def _handles(self, tray):
        """kinematic 강체는 물리 쪽 자세가 USD 로 돌아오지 않는다 -> 물리 (SingleRigidPrim) 와 화면 (SingleXFormPrim) 둘 다 옮긴다 (smt_line.Mover 와 같다)"""
        h = self._h.get(tray)
        if h is None:
            from isaacsim.core.prims import SingleRigidPrim, SingleXFormPrim
            name = tray.strip("/").replace("/", "_")
            rigid = SingleRigidPrim(tray, name=name + "_lane")
            rigid.initialize()
            usd = SingleXFormPrim(tray, name=name + "_lane_usd")
            pos, quat = usd.get_world_pose()
            h = self._h[tray] = (rigid, usd, np.array(quat, dtype=float), np.array(pos, dtype=float))
        return h

    def _pos(self, tray):
        rigid, usd, quat, _ = self._handles(tray)
        return np.array(usd.get_world_pose()[0], dtype=float)

    def flush(self):
        """4 차: 보드가 더 오지 않을 때 덜 찬 채우는 자리 트레이를 레인 끝으로 보낸다 (스카라 B 가 한 장을 놓치면 6 칸이 안 차 로봇 B 가 일을 못 했다)"""
        fill = self.at["fill"]
        if not fill or fill in self.moving or not self.book.filled(fill) or self.full(fill):
            return False
        nxt = "pick" if not self.at["pick"] and not self.at["buffer"] else ("buffer" if not self.at["buffer"] else None)
        if not nxt:
            return False
        self._bind(fill)
        self.at["fill"] = None
        self.book.ok_tray = None
        self.log(f"정상 트레이 레인: 보드가 더 오지 않아 {fill.split('/')[-1]} ({len(self.book.filled(fill))} 칸) 를 {nxt} 로 보낸다")
        self._go(fill, nxt, LANE_SPEED)
        return True

    def _lift_plate(self):
        """4 차: 공급대 승강판을 쌓인 트레이 맨 아래 바로 밑으로 (그림만)"""
        prim = _lift_xf()
        if prim is None:
            return
        from pxr import Gf, UsdGeom
        if self.feed:
            z = min(float(self._pos(t)[2]) for t in self.feed) - smt.T_PICO * MM - 0.005
        else:
            z = lane_z() - smt.T_PICO * MM - 0.005
        op = UsdGeom.Xformable(prim).GetOrderedXformOps()[0]
        v = op.Get()
        op.Set(Gf.Vec3d(v[0], v[1], z))

    def _set(self, tray, pos):
        rigid, usd, quat, _ = self._handles(tray)
        rigid.set_world_pose(position=np.array(pos), orientation=quat)
        usd.set_world_pose(position=np.array(pos), orientation=quat)

    def _bind(self, tray):
        """트레이 위 보드를 트레이에 묶는다 (옮기는 동안 / 로봇 B 가 집을 때까지)"""
        for pk, bid, prim in self.book.filled(tray):
            if prim and self.stage.GetPrimAtPath(prim):
                self.n_joint += 1
                path = f"{cfg.TRAY_LANE_PRIM}/Joints/hold_{self.n_joint}"
                smt_zone.fix_here(self.stage, path, tray, prim)
                self.holds[prim] = path
        self.loaded.add(tray)

    def unbind(self, prim):
        """로봇 B 가 보드를 집기 직전: 트레이에 묶은 조인트를 지운다"""
        path = self.holds.pop(prim, None)
        if path and self.stage.GetPrimAtPath(path):
            self.stage.RemovePrim(path)

    def pick_tray(self):
        """로봇 B 가 집는 자리의 트레이 (움직이는 중이면 None)"""
        t = self.at["pick"]
        return t if t and t not in self.moving else None

    def full(self, tray):
        n = len(self.book.frames["ok_buffer"]["pico_seats"])
        return tray is not None and len(self.book.filled(tray)) >= n and not any(k[0] == tray for k in self.book.reserved)

    def stock(self):
        return dict(feeder=len(self.feed), fill=bool(self.at["fill"]), buffer=bool(self.at["buffer"]), pick=bool(self.at["pick"]),
                    moving=len(self.moving))

    def _go(self, tray, where, speed):
        start = self._pos(tray)
        self.moving[tray] = (_Move(start, spot_world(where), speed), where)

    # ---------- 물리 한 스텝마다
    def step(self, dt):
        for tray, (mv, where) in list(self.moving.items()):
            pos, done = mv.step(dt)
            self._set(tray, pos)
            if done:
                del self.moving[tray]
                self.at[where] = tray
                if where == "fill":
                    self.book.ok_tray = tray
                    import smt_bus
                    smt_bus.publish("tray_lane", "tray_ready", tray=tray.split("/")[-1], spot="fill")
                    self.log(f"정상 트레이 레인: 빈 트레이 {tray.split('/')[-1]} 가 채우는 자리에 들어옴 (공급대에서 {mv.dist:.2f} m, 남은 빈 트레이 {len(self.feed)} 장)")
                else:
                    self.log(f"정상 트레이 레인: {tray.split('/')[-1]} -> {where} ({mv.dist:.2f} m)")
                self.history.append(dict(tray=tray.split("/")[-1], to=where, t=round(self.now(), 2)))
        # 로봇 B 가 다 비운 트레이 -> 공급대 맨 아래로 (빈 트레이로 다시 쓴다)
        t = self.at["pick"]
        if t and t not in self.moving and t in self.loaded and not self.book.filled(t) and not any(k[0] == t for k in self.book.reserved):
            self._empty_since = self.now() if self._empty_since is None else self._empty_since
            if self.now() - self._empty_since >= RECYCLE_WAIT:
                self._empty_since = None
                self.at["pick"] = None
                self.loaded.discard(t)
                bottom = spot_world("feeder")
                bottom[2] -= smt.T_PICO * MM * len(self.feed)
                self._set(t, bottom)
                self.feed.append(t)
                self._lift_plate()
                self._empty_logged = False
                self.log(f"정상 트레이 레인: 로봇 B 가 비운 {t.split('/')[-1]} 를 공급대 맨 아래로 돌려보냄 (공급대 {len(self.feed)} 장)")
        else:
            self._empty_since = None
        # 기다리는 자리 -> 로봇 B 자리
        if self.at["buffer"] and not self.at["pick"] and self.at["buffer"] not in self.moving:
            tray, self.at["buffer"] = self.at["buffer"], None
            self._go(tray, "pick", LANE_SPEED)
        # 8: 채우는 자리가 다 찼다 -> 아래 (동쪽) 로
        fill = self.at["fill"]
        if fill and fill not in self.moving and self.full(fill):
            self.full_since = self.now() if self.full_since is None else self.full_since
            nxt = "pick" if not self.at["pick"] and not self.at["buffer"] else ("buffer" if not self.at["buffer"] else None)
            if nxt and self.now() - self.full_since >= FULL_SETTLE:
                self.full_since = None
                self._bind(fill)
                self.at["fill"] = None
                self.book.ok_tray = None                          # 채울 자리가 없다 (새 트레이가 들어올 때까지)
                self.log(f"정상 트레이 레인: {fill.split('/')[-1]} 가 다 참 (6 칸) -> {nxt} 로 옮긴다")
                import smt_bus
                smt_bus.publish("tray_lane", "tray_full", tray=fill.split("/")[-1], to=nxt)
                if self.emit:
                    self.emit("line", "ok_tray_full", tray=fill.split("/")[-1])
                self._go(fill, nxt, LANE_SPEED)
        else:
            self.full_since = None
        # 9: 채우는 자리가 비었다 -> 공급대 맨 위 빈 트레이를 밀어 넣고 쌓인 것을 한 칸 올린다
        if not self.at["fill"] and self.feed and not any(w == "fill" for _, w in self.moving.values()):
            busy = [t for t, (_, w) in self.moving.items() if w in ("pick", "buffer")]
            if not any(np.linalg.norm(self._pos(t)[:2] - spot_world("fill")[:2]) < 0.16 for t in busy):   # 나가는 트레이가 채우는 자리를 비운 뒤
                tray = self.feed.pop(0)
                self._go(tray, "fill", FEED_SPEED)
                step_up = smt.T_PICO * MM
                for t in self.feed:
                    p = self._pos(t)
                    p[2] += step_up
                    self._set(t, p)
                self._lift_plate()
        elif not self.at["fill"] and not self.feed and not getattr(self, "_empty_logged", False):
            self._empty_logged = True
            self.log("정상 트레이 레인: 공급대에 빈 트레이가 없다 (채우는 자리 비어 있음)")
