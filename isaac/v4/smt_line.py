"""[미니 SMT 셀] 라인 제어: 패널 이송 (시나리오 02 ~ 05)

run_scene_v4.py 가 world.reset() 뒤에 SmtLine 을 만들고, 물리 한 걸음마다 line.step(dt) 를 부른다.

    02  spawn_panel() 로 레일 시작 부분에 패널이 생긴다 -> 레일 벨트(표면 속도)로 AOI 스토퍼까지
    03  AOI 사진 한 장 + 피듀셜 3 개로 패널 위치 보정값 + 유닛 6 개의 판정 (지금은 데모 정답. 비전 모델은 나중에 붙인다)
    04  셔틀이 패널을 받아 y 로 260 mm 옮긴다. 절단 레인이 비어 있을 때만 넘긴다 (SMEMA 의 ready / available)
    05  커팅 박스에서 정해진 시간 머물며 탭을 숨긴다 -> 픽업 스테이션에서 출구 클램프에 멈춘다
        -> 리프트 상승 -> 입구 클램프 상승 -> 고정 완료 -> 패널을 "프레임 + 유닛 6 강체 + FixedJoint" 로 바꾸고
        탭 순서대로 조인트를 푼다 -> 픽업 가능

로봇 쪽이 쓰는 API (픽업 스테이션에 있는 패널 기준):
    line.spawn_panel(units=None) -> panel_id 또는 None (스폰 자리나 AOI 레인이 차 있으면 거부. 이유는 line.last_reject)
    line.state                    픽업 스테이션 쪽 패널의 단계 이름 (없으면 AOI 쪽, 그것도 없으면 "idle")
    line.pick_ready()             픽업 스테이션 고정 + 조인트 해제 완료
    line.unit_prim(i)             유닛 i 의 prim 경로 (떼어 낸 뒤. 이미 집었으면 None)
    line.unit_result(i)           {"disposition": "OK" / "REPAIR" / "NG", "label": 0 ~ 3, "board_id": "<panel_id>-<i>", "board": 보드 이름}
    line.mark_unit_picked(i)      같은 유닛 중복 픽업 금지: 이미 집은 유닛이면 False
    line.frame_prim()             빈 프레임 (패널 prim) 경로
    line.mark_frame_removed()     유닛 6 장을 모두 집은 뒤에만 True. 클램프와 리프트가 내려가고 다음 패널을 받을 수 있다

좌표: 셀 좌표 mm (cad/smt_layout.py) 를 cfg.smt_world 로 월드 m 로 바꿔 쓴다. 움직이는 부품은 kinematic 강체다.
"""

import json

import numpy as np
import omni.usd
from isaacsim.core.prims import SingleRigidPrim, SingleXFormPrim
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

import cell_config_v4 as cfg

smt, smt_d = cfg.smt, cfg.smt_d
MM = 0.001

# ---- 설정값 (속도 m/s, 시간 s, 거리 m)
BELT_SPEED = 1.0                # 레일 벨트 최고 속도 (1 번, 2026-12-04 시험: 멈춤 자리 앞 감속과 함께). 0.25 / 0.5 / 0.75 / 1.0 m/s: 정지 오차 0.01 mm, 탈선 없음.
                                #   1.5 / 2.0 m/s: 세 번째 패널이 AOI 스토퍼를 11 / 39 mm 지나쳐 섰다 (스토퍼가 앞 패널 뒤에서 다시 올라오기 전에 닿는다) -> 1.0
BELT_SLOW = 0.15                # (4 차 0.10 -> 0.15) 멈춤 자리 (AOI 스토퍼, 커팅 박스 한가운데, 픽업 클램프) 앞 SLOW_DIST 안과 누르기는 이 속도 (2026-12-03 밤, 1 번: 최고 속도를 올리려고)
SLOW_DIST = 0.06                # 멈춤 자리 앞 이 거리부터 BELT_SLOW (m). 0.12 -> 0.06 (4 차: 대기 자리 -> 픽업 0.121 m 가 모두 느린 구간이었다)
CUT_WAIT_MAX = 20.0             # 2 번: 처분이 아직 없으면 커팅 박스 안에서 이만큼 기다린다 (s). 넘으면 모두 자르고 (예전처럼) 픽업에서 NG 를 다시 붙인다
SHUTTLE_SPEED = 0.20            # 셔틀 캐리어가 옆으로 움직이는 속도 (0.10 -> 0.20. 2026-12-03 0.35 로 올렸더니 절단 레인에 내려놓은 직후 패널이 옆으로 넘어져 되돌렸다)
SHUTTLE_ACCEL = 0.4             # 셔틀 가속 / 감속 (m/s^2). 2026-12-03 0.8 로 올렸다가 되돌렸다 (위). 조인트 없이 0.20 m/s 로 바로 출발 / 정지했을 때도 패널이 떨어진 적이 있다 (2026-12-02)
MOVER_SPEED = 0.40              # 스토퍼 / 클램프 / 리프트가 오르내리는 속도 (0.05 -> 0.10 -> 0.20 -> 0.40, 2026-12-04 4 차: 대기 시간 줄이기)
STOPPER_DROP = 0.020            # 스토퍼 핀이 내려가는 거리 (핀 끝이 패스 라인 위 3 mm -> 아래 17 mm)
CLAMP_DROP = smt_d.CLAMP_DROP * MM   # 클램프가 내려가는 거리 (0.025)
NEST_DROP = 0.020               # 지지 지그가 내려가는 거리 (헤더 핀 끝 -9.5 mm 보다 낮게)
PRESS_TIME = 0.10               # 스토퍼 / 클램프에 닿은 뒤 벨트를 이만큼 더 돌려 패널을 붙인다 (0.4 -> 0.3 -> 0.2 -> 0.10, 4 차)
SETTLE_TIME = 0.08              # 벨트를 세운 뒤 패널이 가라앉기를 기다리는 시간 (0.3 -> 0.2 -> 0.15 -> 0.08, 4 차)
CUT_TIME = 0.30                 # 커팅 박스 안에 머무는 시간 (1.5 -> 0.8 -> 0.4 -> 0.30, 4 차)
TAB_INTERVAL = 0.01             # 탭 하나를 자르는 간격 (조인트를 푸는 순서) (2026-12-02 0.05 -> 0.02 -> 0.01, 4 차)
STALL_SPEED = 0.002             # 이보다 느리면 멈춘 것으로 본다
PASS_Z = smt.PL * MM            # 패스 라인 높이 (0.9)


def _perf(name, **data):
    try:
        import smt_perf
        smt_perf.mark(name, **data)
    except Exception:
        pass


def smt_perf_render(steps):
    try:
        import smt_perf
        smt_perf.request_render(steps)
    except ImportError:
        pass


def log(msg):
    print(f"[smt_line] {msg}", flush=True)


def world_matrix(prim):
    return omni.usd.get_world_transform_matrix(prim)


class Mover:
    """스크립트가 위치를 바꾸는 부품 (kinematic 강체). 물리와 화면 양쪽에 같은 자세를 넣는다

    kinematic 강체는 물리 쪽 자세가 USD 로 되돌아오지 않아서, 화면에 보이는 쪽(USD)도 따로 옮겨야 한다 (기존 셀의 분기 문에서 확인)
    """

    def __init__(self, path, name, rigid=True, speed=MOVER_SPEED, start=(0.0, 0.0, 0.0), accel=None):
        self.path = path
        self.usd = SingleXFormPrim(path, name=name + "_usd")
        self.rigid = None
        if rigid:
            self.rigid = SingleRigidPrim(path, name=name)
            self.rigid.initialize()
        pos, quat = self.usd.get_world_pose()
        self.home, self.quat = np.array(pos, dtype=float), np.array(quat, dtype=float)
        self.offset = np.array(start, dtype=float)
        self.target = self.offset.copy()
        self.speed = speed
        self.accel = accel                                       # None: 바로 그 속도로 (예전 방식). 값이 있으면 사다리꼴 속도 (가속 / 감속)
        self.v = 0.0
        self._apply()

    def go(self, offset):
        self.target = np.array(offset, dtype=float)

    @property
    def arrived(self):
        return float(np.linalg.norm(self.target - self.offset)) < 1e-6

    def step(self, dt):
        diff = self.target - self.offset
        dist = float(np.linalg.norm(diff))
        if dist < 1e-9:
            self.v = 0.0
            return
        if self.accel:
            v_stop = float(np.sqrt(2.0 * self.accel * dist))      # 이 속도보다 빠르면 남은 거리 안에 못 선다
            self.v = min(self.speed, self.v + self.accel * dt, v_stop)
            step = max(self.v * dt, 1e-5)
        else:
            step = self.speed * dt
        self.offset = self.offset + diff / dist * min(dist, step)
        self._apply()

    def _apply(self):
        pos = self.home + self.offset
        if self.rigid is not None:
            self.rigid.set_world_pose(position=pos, orientation=self.quat)
        self.usd.set_world_pose(position=pos, orientation=self.quat)


class Panel:
    def __init__(self, panel_id, path, units):
        self.id, self.path = panel_id, path
        self.state, self.t = "to_aoi", 0.0                       # 단계와 그 단계에 들어온 뒤 흐른 시간
        self.units = units                                       # 번호 -> dict(board, label, disposition, board_id, prim, picked, joint, released)
        self.split, self.frame_removed = False, False
        self.tabs_left, self.tab_t = [], 0.0
        self.aoi = None                                          # AOI 결과 (정지 위치, 피듀셜, 보정값, 사진 파일)
        self.last_x, self.speed, self.stall_t = None, 0.0, 0.0
        self.tabs_hidden = False
        self.log = []                                            # (시뮬레이션 시각, 단계)

    def set_state(self, state, now):
        self.state, self.t = state, 0.0
        self.log.append((round(now, 2), state))


class SmtLine:
    def __init__(self, world, save_dir=None, camera=True, depth=False):
        self.world = world
        self.stage = omni.usd.get_context().get_stage()
        self.on_aoi = []                                         # AOI 촬영이 끝났을 때 부르는 함수들 (패널을 받는다). ROS 연결 층이 쓴다
        self.paused = False                                      # True 면 레일, 셔틀, 리프트, 클램프가 그 자리에 선다 (긴급 정지)
        self.wait_disposition = False                            # True 면 유닛의 처분을 밖에서 (set_disposition) 받을 때까지 정하지 않는다
        self.frames = json.loads(cfg.SMT_FRAMES_JSON.read_text())
        self.save_dir = save_dir
        P = cfg.SMT_PRIM
        # 움직이는 부품. 처음 상태: AOI 스토퍼 올림, 출구 클램프 올림(= 픽업 스토퍼), 입구 클램프 내림, 지지 지그 내림, 셔틀은 AOI 레인 쪽
        self.stopper = Mover(f"{P}/aoi_stopper", "smt_aoi_stopper")
        self.wait_stopper = Mover(f"{P}/wait_stopper", "smt_wait_stopper")   # 4 차: 대기 자리 스토퍼 (처음 올림)
        self.clamp_out = Mover(f"{P}/pick_clamp_out", "smt_clamp_out")
        self.clamp_in = Mover(f"{P}/pick_clamp_in", "smt_clamp_in", start=(0, 0, -CLAMP_DROP))
        self.nest = Mover(f"{P}/pick_nest", "smt_pick_nest", start=(0, 0, -NEST_DROP))
        self.lift = Mover(f"{P}/pick_lift", "smt_pick_lift", rigid=False, start=(0, 0, -NEST_DROP))   # 보이기만 한다 (충돌 없음)
        # v4 (2026-12-03): 셔틀을 없앴다. AOI 레인 (740 mm) 끝이 바로 절단 레인이다 (일자 라인, y 하나)
        self.movers = [self.stopper, self.wait_stopper, self.clamp_out, self.clamp_in, self.nest, self.lift]
        self.belts = {"aoi": [f"{P}/lane_aoi/belt_L", f"{P}/lane_aoi/belt_R"], "cut": [f"{P}/lane_cut/belt_L", f"{P}/lane_cut/belt_R"]}
        self.belt_speed = {}
        for zone in self.belts:
            self._belt(zone, 0.0)
        # 자리 (월드 m)
        self.x_spawn, self.y_aoi, self.z_spawn = cfg.smt_world(*smt.PANEL_SPAWN)
        self.x_aoi = cfg.smt_world(smt.X_AOI, 0)[0]
        self.x_stopper = cfg.smt_world(smt.PLACEMENTS["aoi_stopper"][1], 0)[0]   # AOI 스토퍼 핀 x: 패널 꼬리가 이것을 지나면 스토퍼를 다시 올린다
        self.x_cutbox = cfg.smt_world(smt.X_CUT_BOX, 0)[0]
        self.x_pick, self.y_cut = cfg.smt_world(smt.X_PICK, smt.Y_CUT)[:2]
        self.x_wait = cfg.smt_world(smt.X_WAIT, 0)[0]                  # 4 차: 커팅 뒤 대기 자리
        self.x_wait_pin = cfg.smt_world(smt.X_WAIT_STOPPER, 0)[0]
        self.half_len = smt_d.PN_SIZE[0] / 2 * MM                # 패널 길이의 절반 (0.0455)
        UsdGeom.Xform.Define(self.stage, cfg.SMT_PANELS_PRIM)
        UsdGeom.Xform.Define(self.stage, cfg.SMT_PANELS_PRIM + "/Joints")
        self.panels = []                                         # 라인 위의 패널 (들어온 순서)
        self.aoi_panel = None                                    # AOI 레인에 있는 패널 (꼬리가 AOI 스토퍼를 지날 때까지)
        self.cut_panel = None                                    # 픽업 스테이션에 있는 패널 (대기 자리에서 넘기기로 한 때부터. 4 차 전에는 절단 레인 전체)
        self.box_panel = None                                    # 4 차: 커팅 박스로 가는 중 / 커팅 중인 패널 (AOI 에서 넘기기로 한 때부터)
        self.wait_panel = None                                   # 4 차: 대기 자리로 가는 중 / 기다리는 패널
        self.next_id = 1
        self.last_reject = ""
        self.now = 0.0
        self.history = []                                        # 끝난 패널의 기록
        self.camera = None
        self.depth = bool(depth and camera)
        if camera:
            from isaacsim.sensors.camera import Camera

            self.camera = Camera(prim_path=cfg.AOI_CAMERA_PRIM, resolution=cfg.AOI_CAMERA_RESOLUTION)
            self.camera.initialize()
            if depth:
                self.camera.add_distance_to_image_plane_to_frame()   # 깊이 (카메라 면에서 물체까지의 수직 거리, m)

    # ------------------------------------------------------------ 벨트
    def _belt(self, zone, speed):
        if self.belt_speed.get(zone) == speed:
            return
        self.belt_speed[zone] = speed
        for path in self.belts[zone]:
            self.stage.GetPrimAtPath(path).GetAttribute("physxSurfaceVelocity:surfaceVelocity").Set(Gf.Vec3f(speed, 0, 0))

    # ------------------------------------------------------------ 패널 만들기
    def spawn_panel(self, units=None):
        """레일 시작 부분에 패널을 만든다. units: 유닛 번호 -> 보드 이름 (기본 데모 패널). panel_id 를 돌려준다. 거부하면 None"""
        if self.aoi_panel is not None:
            self.last_reject = f"AOI 레인에 패널 {self.aoi_panel.id} 가 있다 ({self.aoi_panel.state})"
            return None
        for p in self.panels:
            x = self._pose(p)[0]
            if abs(x - self.x_spawn) < 2 * self.half_len + 0.01 and abs(self._pose(p)[1] - self.y_aoi) < 0.05:
                self.last_reject = f"스폰 자리에 패널 {p.id} 가 있다"
                return None
        units = dict(units or smt_d.DEMO_UNITS)
        pid = self.next_id
        self.next_id += 1
        path = f"{cfg.SMT_PANELS_PRIM}/Panel_{pid}"
        root = UsdGeom.Xform.Define(self.stage, path)
        root.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(self.x_spawn, self.y_aoi, self.z_spawn + 0.0005))
        root.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(1, 0, 0, 0))
        frame = UsdGeom.Xform.Define(self.stage, path + "/frame")
        frame.GetPrim().GetReferences().AddReference(str(cfg.SMT_ASSET_DIR / "panel_2x3" / "panel_2x3.usd"))
        info = {}
        origin = Gf.Vec3d(*cfg.PCB_STEP_ORIGIN_MM) * MM
        for i, spec in self.frames["panel"]["units"].items():
            i = int(i)
            board = units[i]
            label = next(lab for prefix, lab in smt_d.LABEL_OF_BOARD_PREFIX.items() if board.startswith(prefix))
            unit = UsdGeom.Xform.Define(self.stage, f"{path}/unit_{i}")
            unit.AddTranslateOp().Set(Gf.Vec3d(*[v * MM for v in spec["pico_origin"]]))
            self._board_visuals(f"{path}/unit_{i}", board, origin)
            info[i] = dict(board=board, label=label, disposition=smt_d.DISPOSITION_OF_LABEL[label], board_id=f"{pid}-{i}", truth=label,
                           prim=None, picked=False, joint=None, released=False)
        prim = root.GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(cfg.SMT_MASS["panel"])
        PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateSleepThresholdAttr(0.0)   # 잠들면 벨트가 다시 돌아도 따라가지 않는다
        prim.SetCustomDataByKey("smt_panel_id", pid)
        panel = Panel(pid, path, info)
        panel.disposed = not self.wait_disposition               # 처분이 정해졌는가 (밖에서 받는 방식이면 set_disposition 뒤에 True)
        panel.log.append((round(self.now, 2), "to_aoi"))
        self.panels.append(panel)
        self.aoi_panel = panel
        self.stopper.go((0, 0, 0))
        log(f"패널 {pid} 생성: " + ", ".join(f"{i}:{u['disposition']}" for i, u in sorted(info.items())))
        return pid

    def _board_visuals(self, parent, board, origin):
        """보드와 핀헤더의 보이는 모델만 붙인다 (충돌 / 강체는 안 가져온다). parent 의 원점 = Pico 판 한가운데"""
        kind = cfg.kind_of_label(board)
        b = UsdGeom.Xform.Define(self.stage, parent + "/board")
        b.GetPrim().GetReferences().AddReference(str(cfg.PCB_USD_DIR / kind / f"{board}.usd"), Sdf.Path("/picow/visual"))
        h = UsdGeom.Xform.Define(self.stage, parent + "/header")                 # 헤더 STEP 은 Pico STEP 좌표 그대로다
        h.AddTranslateOp().Set(-origin)
        hv = UsdGeom.Xform.Define(self.stage, parent + "/header/visual")
        hv.GetPrim().GetReferences().AddReference(str(cfg.SMT_ASSET_DIR / "picow_header" / "picow_header.usd"), Sdf.Path("/picow_header/visual"))

    def _hold_on_shuttle(self, p):
        """셔틀이 옆으로 움직이는 동안 패널을 셔틀 캐리어에 FixedJoint 로 묶는다 (지금 자리 그대로)
        캐리어는 매 스텝 위치를 옮기는 kinematic 강체라 물리 쪽에서는 움직이는 바닥으로 보이지 않는다: 패널을 마찰로 끌지 못하고 가이드가 밀어야 따라간다.
        0.10 m/s (한 스텝 1.7 mm) 에서는 따라갔지만 0.20 m/s 에서는 가이드(6 mm)를 타고 올라가 29 deg 기울어 떨어졌다 (2026-12-02 사용자 시험)"""
        path = f"{cfg.SMT_PANELS_PRIM}/Joints/Shuttle_{p.id}"
        body0 = self.carriage.path
        rel = world_matrix(self.stage.GetPrimAtPath(p.path)) * world_matrix(self.stage.GetPrimAtPath(body0)).GetInverse()
        rot = rel.GetOrthonormalized().ExtractRotationQuat()
        joint = UsdPhysics.FixedJoint.Define(self.stage, path)
        joint.CreateBody0Rel().SetTargets([Sdf.Path(body0)])
        joint.CreateBody1Rel().SetTargets([Sdf.Path(p.path)])
        joint.CreateLocalPos0Attr(Gf.Vec3f(rel.ExtractTranslation()))
        joint.CreateLocalRot0Attr(Gf.Quatf(float(rot.GetReal()), Gf.Vec3f(rot.GetImaginary())))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        joint.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        joint.CreateExcludeFromArticulationAttr(True)
        joint.CreateJointEnabledAttr(True)
        p.shuttle_joint = path

    def _release_from_shuttle(self, p):
        path = getattr(p, "shuttle_joint", None)
        if path and self.stage.GetPrimAtPath(path):
            self.stage.RemovePrim(path)
        p.shuttle_joint = None

    def _pose(self, panel):
        """패널 원점의 월드 자세 (x, y, z, yaw deg)"""
        m = world_matrix(self.stage.GetPrimAtPath(panel.path))
        t = m.ExtractTranslation()
        r = m.ExtractRotationMatrix()
        return t[0], t[1], t[2], float(np.degrees(np.arctan2(r[0][1], r[0][0])))

    # ------------------------------------------------------------ 한 걸음
    def step(self, dt):
        self.now += dt
        if self.paused:                                          # 긴급 정지: 벨트를 세우고 아무것도 진행하지 않는다
            for zone in self.belts:
                self._belt(zone, 0.0)
            return
        for mover in self.movers:
            mover.step(dt)
        want = {"aoi": 0.0, "cut": 0.0}
        for p in list(self.panels):
            pose = self._pose(p)
            x = pose[0]
            # 패널이 레일에서 떨어졌는가 (2026-12-02: 라인 속도를 올린 뒤 AOI -> 커팅 박스 사이에서 떨어졌다). 처음 한 번 단계와 자세를 남긴다
            #   기준: 패널 원점(윗면)이 패스 라인 + 판 두께보다 15 mm 넘게 낮거나, 레일 가이드 안쪽(패널 가운데에서 1 mm 틈)을 10 mm 넘게 벗어남
            if not getattr(p, "fall_logged", False) and p.state not in ("pick_ready", "reset", "picked", "done"):
                lane_y = self.y_aoi                              # v4: 일자 라인 (y 하나)
                low = pose[2] < PASS_Z + smt_d.PICO_T * MM - 0.015
                off = lane_y is not None and abs(pose[1] - lane_y) > 0.010
                if low or off:
                    p.fall_logged = True
                    tilt = world_matrix(self.stage.GetPrimAtPath(p.path)).ExtractRotationMatrix()[2]
                    log(f"패널 {p.id}: 레일에서 벗어남 (단계 {p.state}, 그 단계 {p.t:.2f} 초째) 위치 x {pose[0]:.4f} y {pose[1]:.4f} z {pose[2]:.4f} m, "
                        f"yaw {pose[3]:+.1f} deg, 기울기 (z 축) {tilt[0]:+.3f} {tilt[1]:+.3f} {tilt[2]:+.3f}")
            if p.last_x is not None and dt > 0:
                p.speed = abs(x - p.last_x) / dt
            p.last_x = x
            p.stall_t = p.stall_t + dt if p.speed < STALL_SPEED else 0.0
            p.t += dt
            for zone in self._step_panel(p, x, dt):
                speed = p.belt_now if getattr(p, "belt_now", None) else BELT_SPEED
                want[zone] = speed if want[zone] == 0.0 else min(want[zone], speed)   # 두 패널이 같은 벨트를 원하면 느린 쪽
        for zone, speed in want.items():
            self._belt(zone, speed)

    def _arrived(self, p, x, target):
        """멈춤 장치에 닿았나: 자리에 왔거나, 자리 근처에서 멈춰 있다"""
        return x >= target - 0.0003 or (x > target - 0.004 and p.stall_t > 0.1)

    def _slow_near(self, p, x, target):
        """1 번 (2026-12-03 밤): 멈춤 자리 앞 SLOW_DIST 안에서는 BELT_SLOW (높은 속도로 스토퍼 / 클램프에 부딪히지 않게)"""
        p.belt_now = BELT_SLOW if target - x < SLOW_DIST else BELT_SPEED

    def _step_panel(self, p, x, dt):
        """패널 하나의 단계를 진행한다. 돌려야 하는 벨트 구역 이름들을 돌려준다 (속도는 p.belt_now)"""
        s = p.state
        p.belt_now = BELT_SPEED
        if s == "to_aoi":                                        # 02: AOI 스토퍼까지
            self._slow_near(p, x, self.x_aoi)
            if self._arrived(p, x, self.x_aoi):
                p.set_state("aoi_press", self.now)
            return ("aoi",)
        if s == "aoi_press":
            p.belt_now = BELT_SLOW
            if self.camera is not None:
                smt_perf_render(3)                           # 촬영 직전 스텝들은 렌더 (헤드리스 --render-every)
            if p.t >= PRESS_TIME:
                p.set_state("aoi_settle", self.now)
            return ("aoi",)
        if s == "aoi_settle":
            if p.t >= SETTLE_TIME:
                self._aoi_inspect(p)                             # 03: 촬영, 피듀셜 보정, 판정 연결
                p.set_state("aoi_done", self.now)
            return ()
        if s == "aoi_done":                                      # 04: 절단 레인이 받을 준비가 됐을 때만 넘긴다 (v4: 셔틀 없이 그대로 앞으로)
            ready = self.box_panel is None                       # 4 차: 커팅 박스만 비면 넘긴다 (대기 / 픽업에 패널이 있어도)
            if ready:
                self.box_panel = p
                self.stopper.go((0, 0, -STOPPER_DROP))
                p.set_state("stopper_down", self.now)
            return ()
        if s == "stopper_down":
            if self.stopper.arrived:
                p.set_state("to_cutbox", self.now)
            return ()
        if s == "to_cutbox":                                     # 05: 커팅 박스 한가운데까지 (AOI 레인 -> 절단 레인을 그대로 건넌다)
            if self.aoi_panel is p and x - self.half_len > self.x_stopper + 0.005:
                self.aoi_panel = None                            # 꼬리가 AOI 스토퍼를 지났다: 스토퍼를 올리고 다음 패널을 받는다
                self.stopper.go((0, 0, 0))
            self._slow_near(p, x, self.x_cutbox)
            if x >= self.x_cutbox - 0.001:
                p.set_state("cutting", self.now)
                self._hold(p, "cut")                             # 4 차: 커팅 지그가 잡는다 (다른 패널을 옮기려고 같은 벨트가 돌아도 밀리지 않게)
                return ()
            return ("aoi", "cut")
        if s == "cutting":
            # 2 번 (2026-12-03 밤): 불량 (NG) 유닛의 탭은 자르지 않는다 -> 처분이 정해진 뒤에 자른다 (시스템 모니터의 S7 이 늦게 오면 박스 안에서 기다린다)
            if not p.disposed and self.wait_disposition and p.t < CUT_WAIT_MAX:
                if not getattr(p, "cut_wait_logged", False):
                    p.cut_wait_logged = True
                    log(f"패널 {p.id}: 처분이 아직 없어 커팅 박스에서 기다린다 (불량 유닛 탭은 자르지 않으려고, 최대 {CUT_WAIT_MAX:.0f} 초)")
                return ()
            if not p.disposed and not getattr(p, "cut_blind_logged", False):
                p.cut_blind_logged = True
                log(f"패널 {p.id}: {CUT_WAIT_MAX:.0f} 초 동안 처분이 오지 않아 탭을 모두 자른다 (NG 는 픽업에서 프레임에 다시 붙인다)")
            if getattr(p, "cut_wait_logged", False) and p.disposed and not getattr(p, "cut_go_logged", False):
                p.cut_go_logged = True
                p.t = 0.0                                        # 처분이 왔다: 지금부터 커팅
            if not p.tabs_hidden and p.t >= CUT_TIME / 2:
                self._hide_tabs(p)
            if p.t >= CUT_TIME:
                p.set_state("cut_done", self.now)
                _perf("cut_done", panel=p.id)
            return ()
        if s == "cut_done":                                      # 4 차: 대기 자리가 비면 그리로
            if self.wait_panel is None and self.wait_stopper.arrived and self.wait_stopper.offset[2] == 0.0:
                self.wait_panel = p
                self.box_panel = None
                self._unhold(p, "cut")
                p.set_state("to_wait", self.now)
            return ()
        if s == "to_wait":
            self._slow_near(p, x, self.x_wait)
            if self._arrived(p, x, self.x_wait):
                p.set_state("wait_press", self.now)
            return ("cut",)
        if s == "wait_press":
            p.belt_now = BELT_SLOW
            if p.t >= PRESS_TIME:
                p.set_state("waiting", self.now)
                _perf("wait_ready", panel=p.id)
                if self.cut_panel is not None:
                    log(f"패널 {p.id}: 커팅 뒤 대기 자리에서 기다림 (픽업 스테이션에 패널 {self.cut_panel.id})")
            return ("cut",)
        if s == "waiting":                                       # 픽업 스테이션이 비고 (리셋 끝) 출구 클램프가 올라와 있으면 넘긴다
            if self.cut_panel is None and self.clamp_out.arrived and self.nest.arrived:
                self.cut_panel = p
                self.wait_stopper.go((0, 0, -STOPPER_DROP))
                p.set_state("wait_release", self.now)
            return ()
        if s == "wait_release":
            if self.wait_stopper.arrived:
                p.set_state("to_pick", self.now)
            return ()
        if s == "to_pick":                                       # 출구 클램프(스토퍼 겸용)까지
            if self.wait_panel is p and x - self.half_len > self.x_wait_pin + 0.004:
                self.wait_panel = None                           # 꼬리가 대기 스토퍼를 지났다: 스토퍼를 올리고 다음 패널을 받는다
                self.wait_stopper.go((0, 0, 0))
            self._slow_near(p, x, self.x_pick)
            if self._arrived(p, x, self.x_pick):
                p.set_state("pick_press", self.now)
            return ("cut",)
        if s == "pick_press":
            p.belt_now = BELT_SLOW
            if p.t >= PRESS_TIME:
                p.set_state("pick_settle", self.now)
            return ("cut",)
        if s == "pick_settle":
            if p.t >= SETTLE_TIME:
                p.pick_stop = self._pose(p)
                self.nest.go((0, 0, 0))                          # 리프트 상승: 지지 지그가 패널 아래를 받친다
                self.lift.go((0, 0, 0))
                p.set_state("lift_up", self.now)
            return ()
        if s == "lift_up":
            if self.nest.arrived:
                self.clamp_in.go((0, 0, 0))                      # 입구 클램프 상승 = 닫힘
                p.set_state("clamp_close", self.now)
            return ()
        if s == "clamp_close":
            if self.clamp_in.arrived and p.t >= 0.2:
                self._split(p)                                   # 고정 완료 -> 프레임 + 유닛 6 강체 + FixedJoint
                self._hold(p, "nest")                            # 4 차: 지지 지그 흡착이 프레임을 잡는다 (뒤 패널을 옮기려고 벨트가 돌아도 밀리지 않게. 프레임을 집을 때 푼다)
                p.set_state("releasing", self.now)
            return ()
        if s == "releasing":                                     # 탭 순서대로 조인트 해제
            p.tab_t += dt
            while p.tabs_left and p.tab_t >= TAB_INTERVAL:
                p.tab_t -= TAB_INTERVAL
                tab = p.tabs_left.pop(0)
                unit = p.units[tab["unit"]]
                if not any(t["unit"] == tab["unit"] for t in p.tabs_left) and not unit["released"] and not self._is_scrap(p, tab["unit"]):
                    self.stage.GetPrimAtPath(unit["joint"]).GetAttribute("physics:jointEnabled").Set(False)
                    unit["released"] = True                      # 그 유닛의 마지막 탭이 잘렸다: 프레임에서 떨어진다 (NG 는 붙여 둔다)
            if not p.tabs_left:
                # 절단이 끝났다: 두 클램프를 내린다. 턱이 패스 라인 위 6 mm 까지 올라와 있어서, 그대로 두면 가장자리 열의 유닛을 집을 때
                #   흡착 그리퍼 몸통이 턱에 걸려 컵이 보드에 닿지 않는다 (2026-12-01 시험: 8 mm 떠서 붙었다). 유닛과 프레임은 지지 지그가 받친다
                self.clamp_in.go((0, 0, -CLAMP_DROP))
                self.clamp_out.go((0, 0, -CLAMP_DROP))
                p.set_state("unclamp", self.now)
            return ()
        if s == "unclamp":
            if self.clamp_in.arrived and self.clamp_out.arrived:
                p.set_state("pick_ready", self.now)
                _perf("pick_ready", panel=p.id)
                log(f"패널 {p.id}: 픽업 가능 (유닛 6 장 분리, 클램프 내림, 시뮬레이션 {self.now:.1f} 초)")
            return ()
        if s == "pick_ready":
            if p.disposed and not getattr(p, "scrap_marked", False):
                # NG 유닛: 집지 않고 프레임에 붙인 채 스크랩함으로. 처분이 커팅 뒤에 왔으면 (팀 연동 S7) 여기서 다시 프레임에 붙인다
                p.scrap_marked = True
                kept = []
                for i, u in sorted(p.units.items()):
                    if u["disposition"] == "NG":
                        u["scrap"] = True
                        if u["released"] and u.get("joint"):
                            self.stage.GetPrimAtPath(u["joint"]).GetAttribute("physics:jointEnabled").Set(True)
                            u["released"] = False
                        kept.append(u["board_id"])
                if kept:
                    log(f"패널 {p.id}: NG 유닛 {kept} 은 집지 않고 프레임에 붙인 채 스크랩함으로 (AMR 에 싣지 않는다)")
            return ()
        if s == "reset":                                         # 프레임까지 치워졌다: 클램프와 리프트를 내린다
            if self.clamp_in.arrived and self.nest.arrived and self.clamp_out.arrived:
                self._unhold(p, "nest")
                self.panels.remove(p)
                self.history.append(dict(panel_id=p.id, log=p.log, aoi=p.aoi,
                                         units={i: {k: u[k] for k in ("board", "label", "disposition", "board_id")} for i, u in p.units.items()}))
                self.cut_panel = None
                log(f"패널 {p.id}: 픽업 스테이션 비움. 다음 패널을 받을 수 있다")
            return ()
        return ()

    # ------------------------------------------------------------ 4 차: 패널 잡기 (월드에 FixedJoint. 커팅 지그 / 지지 지그 흡착)
    def _hold(self, p, why):
        path = f"{cfg.SMT_PANELS_PRIM}/Joints/hold_{why}_{p.id}"
        if self.stage.GetPrimAtPath(path):
            return
        m = world_matrix(self.stage.GetPrimAtPath(p.path))
        t, q = m.ExtractTranslation(), m.ExtractRotationQuat()
        j = UsdPhysics.FixedJoint.Define(self.stage, path)
        j.CreateBody1Rel().SetTargets([Sdf.Path(p.path)])
        j.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in t]))
        j.CreateLocalRot0Attr(Gf.Quatf(float(q.GetReal()), *[float(v) for v in q.GetImaginary()]))
        j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        j.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        j.CreateExcludeFromArticulationAttr(True)
        p.holds = getattr(p, "holds", set()) | {why}

    def _unhold(self, p, why):
        path = f"{cfg.SMT_PANELS_PRIM}/Joints/hold_{why}_{p.id}"
        if self.stage.GetPrimAtPath(path):
            self.stage.RemovePrim(path)
        p.holds = getattr(p, "holds", set()) - {why}

    # ------------------------------------------------------------ 03 AOI
    def _aoi_inspect(self, p):
        x, y, z, yaw = self._pose(p)
        c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
        fid = [[x + c * fx * MM - s * fy * MM, y + s * fx * MM + c * fy * MM] for fx, fy in self.frames["panel"]["fiducials"]]
        # 보정값: 패널이 촬영 위치(셀의 aoi_stop)에서 얼마나 어긋나 섰는가. 지금은 물리의 진짜 자세에서 구한다 (피듀셜 검출은 비전 쪽에 붙인다)
        p.aoi = dict(stop_world=[x, y, z], offset_mm=[(x - self.x_aoi) * 1000, (y - self.y_aoi) * 1000], yaw_deg=yaw,
                     fiducials_world=fid, source="ground_truth", image=None, sim_time=round(self.now, 2))
        if self.camera is not None:
            rgba = self.camera.get_rgba()
            if rgba is not None and len(rgba):
                p.aoi_rgb = np.asarray(rgba)[:, :, :3].astype(np.uint8).copy()
                if self.depth:
                    dep = self.camera.get_depth()
                    p.aoi_depth = np.asarray(dep, dtype=np.float32).copy() if dep is not None and len(dep) else None
                p.aoi["image_shape"] = list(np.asarray(rgba).shape[:2])
                if self.save_dir:
                    from PIL import Image

                    self.save_dir.mkdir(parents=True, exist_ok=True)
                    file = self.save_dir / f"aoi_panel_{p.id:03d}.png"
                    Image.fromarray(np.asarray(rgba)[:, :, :3].astype(np.uint8)).save(file)
                    p.aoi["image"] = str(file)
                    self._save_labels(p, file)
        log(f"패널 {p.id}: AOI 정지 위치 오차 x {p.aoi['offset_mm'][0]:+.2f} / y {p.aoi['offset_mm'][1]:+.2f} mm, yaw {yaw:+.2f} deg, "
            f"판정 " + " ".join(f"{i}:{u['disposition']}" for i, u in sorted(p.units.items()))
            + (f", 사진 {p.aoi['image']}" if p.aoi.get("image") else ""))
        for fn in self.on_aoi:
            fn(p)

    def _save_labels(self, p, image_file):
        """학습용: 사진 옆에 깊이 (.npy, float32, m) 와 정답 (.json: 유닛마다 보드, 라벨, 사진 속 상자) 을 남긴다"""
        w, h = cfg.AOI_CAMERA_RESOLUTION
        cam = world_matrix(self.stage.GetPrimAtPath(cfg.AOI_CAMERA_PRIM)).ExtractTranslation()
        aperture = cfg.INSPECT_CAMERA_APERTURE
        f_px = cfg.AOI_CAMERA_FOCAL / aperture * w                # 초점 거리 (픽셀)
        x, y, z, yaw = self._pose(p)
        dist = cam[2] - z                                        # 카메라에서 패널 윗면까지
        c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
        half = (smt_d.PICO_W / 2.0, smt_d.PICO_L / 2.0)
        units = []
        for i, spec in sorted((int(k), v) for k, v in self.frames["panel"]["units"].items()):
            ux, uy = spec["pico_origin"][0] * MM, spec["pico_origin"][1] * MM
            corners = []
            for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                lx, ly = ux + sx * half[0] * MM, uy + sy * half[1] * MM
                wx, wy = x + c * lx - s * ly, y + s * lx + c * ly
                corners.append((w / 2 + (wx - cam[0]) * f_px / dist, h / 2 - (wy - cam[1]) * f_px / dist))   # 사진: 오른쪽 = +x, 위 = +y
            us, vs = [q[0] for q in corners], [q[1] for q in corners]
            u = p.units[i]
            units.append(dict(unit=i, board_id=u["board_id"], board=u["board"], label=u["label"], disposition=u["disposition"],
                              bbox_px=[round(min(us), 1), round(min(vs), 1), round(max(us), 1), round(max(vs), 1)],
                              center_px=[round(sum(us) / 4, 1), round(sum(vs) / 4, 1)]))
        info = dict(panel_id=p.id, image=image_file.name, depth=None, image_size=[w, h], sim_time=round(self.now, 2),
                    label_names={"0": "normal", "1": "damaged", "2": "missing", "3": "misassembled"},
                    camera=dict(focal_px=round(f_px, 2), to_panel_top_m=round(float(dist), 5)),
                    panel=dict(offset_mm=p.aoi["offset_mm"], yaw_deg=p.aoi["yaw_deg"]), units=units)
        if self.depth:
            depth = self.camera.get_depth()
            if depth is not None and len(depth):
                depth = np.nan_to_num(np.asarray(depth, dtype=np.float32), nan=0.0, posinf=0.0, neginf=0.0)
                np.save(image_file.with_suffix(".npy"), depth)
                info["depth"] = image_file.with_suffix(".npy").name
                info["depth_note"] = "float32 (세로 x 가로), m. 카메라 면에서 물체까지의 수직 거리. 잡힌 것이 없는 픽셀은 0"
                p.aoi["depth"] = str(image_file.with_suffix(".npy"))
        image_file.with_suffix(".json").write_text(json.dumps(info, ensure_ascii=False, indent=1, default=float), encoding="utf-8")

    def discard_aoi_panel(self):
        """촬영만 하고 패널을 치운다 (학습 사진을 빨리 모을 때). AOI 촬영이 끝난 패널이 있을 때만"""
        p = self.aoi_panel
        if p is None or p.state != "aoi_done":
            return False
        self.stage.RemovePrim(p.path)
        self.panels.remove(p)
        self.aoi_panel = None
        self.history.append(dict(panel_id=p.id, log=p.log, aoi=p.aoi, discarded=True,
                                 units={i: {k: u[k] for k in ("board", "label", "disposition", "board_id")} for i, u in p.units.items()}))
        return True

    # ------------------------------------------------------------ 05 탭 숨기기 / 유닛 떼기
    def _is_scrap(self, p, i):
        """그 유닛을 프레임에 붙인 채 버리는가: 처분이 NG (2026-12-02 사용자 결정: 폐기 유닛은 AMR 에 싣지 않고 프레임째 스크랩함으로)"""
        return bool(p.disposed and p.units[i]["disposition"] == "NG")

    def _hide_tabs(self, p):
        n, kept = 0, 0
        for prim in Usd.PrimRange(self.stage.GetPrimAtPath(p.path + "/frame")):
            name = prim.GetName()
            if name.startswith("tab_u"):
                unit = int(name[5:].split("_")[0])
                if self._is_scrap(p, unit):                      # NG 유닛의 탭은 자르지 않는다 (프레임에 붙은 채 버린다)
                    kept += 1
                    continue
                UsdGeom.Imageable(prim).MakeInvisible()
                n += 1
        p.tabs_hidden = True
        p.tabs_cut = n
        log(f"패널 {p.id}: 커팅 박스에서 탭 {n} 개 절단 (숨김)" + (f", NG 유닛 탭 {kept} 개는 남김" if kept else ""))

    def _split(self, p):
        """이송 중 강체 하나였던 패널을 프레임 + 유닛 6 강체로 바꾸고 FixedJoint 로 잇는다 (탭을 자르기 전 상태)"""
        origin = Gf.Vec3d(*cfg.PCB_STEP_ORIGIN_MM) * MM
        panel_prim = self.stage.GetPrimAtPath(p.path)
        panel_inv = world_matrix(panel_prim).GetInverse()
        for i, unit in p.units.items():
            src = self.stage.GetPrimAtPath(f"{p.path}/unit_{i}")
            m = world_matrix(src)
            path = f"{cfg.SMT_PANELS_PRIM}/Unit_{p.id}_{i}"
            kind = cfg.kind_of_label(unit["board"])
            x = UsdGeom.Xform.Define(self.stage, path)
            x.GetPrim().GetReferences().AddReference(str(cfg.PCB_USD_DIR / kind / f"{unit['board']}.usd"))   # 강체 + 상자 충돌이 든 보드 에셋
            x.ClearXformOpOrder()
            x.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(m.ExtractTranslation())
            x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(m.ExtractRotationQuat())
            h = UsdGeom.Xform.Define(self.stage, path + "/header")
            h.AddTranslateOp().Set(-origin)
            hv = UsdGeom.Xform.Define(self.stage, path + "/header/visual")
            hv.GetPrim().GetReferences().AddReference(str(cfg.SMT_ASSET_DIR / "picow_header" / "picow_header.usd"), Sdf.Path("/picow_header/visual"))
            x.GetPrim().SetCustomDataByKey("smt_board_id", unit["board_id"])
            x.GetPrim().SetCustomDataByKey("smt_disposition", unit["disposition"])
            UsdGeom.Imageable(src).MakeInvisible()               # 패널에 붙어 있던 그림은 숨긴다
            rel = m * panel_inv                                  # 유닛 자세를 패널 좌표로
            joint_path = f"{cfg.SMT_PANELS_PRIM}/Joints/J_{p.id}_{i}"
            joint = UsdPhysics.FixedJoint.Define(self.stage, joint_path)
            joint.CreateBody0Rel().SetTargets([Sdf.Path(p.path)])
            joint.CreateBody1Rel().SetTargets([Sdf.Path(path)])
            rot = rel.GetOrthonormalized().ExtractRotationQuat()
            joint.CreateLocalPos0Attr(Gf.Vec3f(rel.ExtractTranslation()))
            joint.CreateLocalRot0Attr(Gf.Quatf(float(rot.GetReal()), Gf.Vec3f(rot.GetImaginary())))
            joint.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
            joint.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
            joint.CreateExcludeFromArticulationAttr(True)
            joint.CreateJointEnabledAttr(True)
            unit["prim"], unit["joint"] = path, joint_path
        # 패널의 충돌: 판 한 장 -> 프레임 띠 (유닛 자리는 비운다)
        for name, on in (("collision_solid", False), ("collision_frame", True)):
            for box in self.stage.GetPrimAtPath(f"{p.path}/frame/{name}").GetChildren():
                UsdPhysics.CollisionAPI(box).GetCollisionEnabledAttr().Set(on)
        p.split = True
        p.tabs_left = list(self.frames["panel"]["tabs_in_cut_order"])
        log(f"패널 {p.id}: 픽업 스테이션 고정 완료 (정지 위치 오차 x {(p.pick_stop[0] - self.x_pick) * 1000:+.2f} mm). 유닛 6 장으로 나눔")

    # ------------------------------------------------------------ 로봇 쪽 API
    @property
    def state(self):
        p = self.cut_panel or self.aoi_panel
        return p.state if p else "idle"

    def _pick_panel(self):
        p = self.cut_panel
        return p if p is not None and p.state == "pick_ready" else None

    def pick_ready(self):
        return self._pick_panel() is not None

    def panel_id(self):
        p = self._pick_panel()
        return p.id if p else None

    def unit_prim(self, i):
        p = self._pick_panel()
        if p is None or p.units[i]["picked"]:
            return None
        return p.units[i]["prim"]

    def unit_result(self, i):
        p = self.cut_panel or self.aoi_panel
        if p is None:
            return None
        u = p.units[i]
        return {"disposition": u["disposition"], "label": u["label"], "board_id": u["board_id"], "board": u["board"]}

    def spawn_free(self):
        """지금 패널을 투입할 수 있는가"""
        if self.aoi_panel is not None:
            return False
        return not any(abs(self._pose(p)[0] - self.x_spawn) < 2 * self.half_len + 0.01 and abs(self._pose(p)[1] - self.y_aoi) < 0.05 for p in self.panels)

    def panel_by_id(self, panel_id):
        return next((p for p in self.panels if p.id == panel_id), None)

    def disposed(self, panel_id=None):
        """그 패널(기본: 픽업 스테이션의 패널)의 처분이 정해졌는가"""
        p = self.panel_by_id(panel_id) if panel_id is not None else self._pick_panel()
        return bool(p is not None and p.disposed)

    def set_disposition(self, panel_id, units):
        """밖에서 정한 처분을 넣는다. units: {유닛 번호: (처분 "OK" / "REPAIR" / "NG", label)}. 결과: (성공, 까닭)"""
        p = self.panel_by_id(panel_id)
        if p is None:
            return False, f"셀에 패널 {panel_id} 가 없다"
        if any(u["picked"] for u in p.units.values()):
            return False, f"패널 {panel_id} 는 이미 집기 시작했다"
        for i, (disposition, label) in units.items():
            p.units[int(i)]["disposition"] = disposition
            p.units[int(i)]["label"] = int(label)
        p.disposed = True
        log(f"패널 {panel_id} 처분: " + " ".join(f"{i}:{u['disposition']}" for i, u in sorted(p.units.items())))
        return True, ""

    def units_left(self):
        """로봇이 옮길 유닛 (NG 는 프레임째 버리므로 빠진다)"""
        p = self._pick_panel()
        return [i for i, u in sorted(p.units.items()) if not u["picked"] and not u.get("scrap")] if p else []

    def scrap_units(self, panel=None):
        """프레임에 붙인 채 버리는 유닛의 board_id"""
        p = panel or self._pick_panel()
        return [u["board_id"] for i, u in sorted(p.units.items()) if u.get("scrap")] if p else []

    def mark_unit_picked(self, i):
        p = self._pick_panel()
        if p is None or p.units[i]["picked"]:
            return False                                         # 같은 유닛을 두 번 집지 않는다
        p.units[i]["picked"] = True
        return True

    def frame_prim(self):
        p = self._pick_panel()
        return p.path if p else None

    def release_frame(self, force=False):
        """프레임을 집기 전에 부른다: 입구 클램프를 내려 프레임을 푼다 (옮길 유닛을 모두 회수한 뒤에만. NG 는 프레임에 붙어 있다).
        force (4 차): 남은 유닛 (지지 지그 위에 떨어져 있다) 이 있어도 프레임을 먼저 든다"""
        p = self._pick_panel()
        if p is None or (not force and any(not u["picked"] and not u.get("scrap") for u in p.units.values())):
            return False
        self.clamp_in.go((0, 0, -CLAMP_DROP))
        self._unhold(p, "nest")                                  # 4 차: 지지 지그 흡착을 푼다
        return True

    def frame_released(self):
        return self.clamp_in.arrived

    def frame_off(self):
        """3 번 (v4 3 차): 스카라 A 가 프레임 (NG 유닛이 붙은 채) 을 먼저 들어 냈다. 픽업 스테이션은 남은 유닛을 다 옮길 때까지 비우지 않는다"""
        p = self._pick_panel()
        if p is None:
            return False
        p.frame_off = True
        return True

    def station_clear(self):
        """프레임을 들어 냈고 유닛도 다 옮겼다 -> 픽업 스테이션을 비운다 (클램프 / 지지 지그 내림, 다음 패널)"""
        p = self._pick_panel()
        if p is None or not getattr(p, "frame_off", False) or any(not u["picked"] and not u.get("scrap") for u in p.units.values()):
            return False
        p.frame_removed = True
        self.clamp_in.go((0, 0, -CLAMP_DROP))
        self.clamp_out.go((0, 0, 0))
        self.nest.go((0, 0, -NEST_DROP))
        self.lift.go((0, 0, -NEST_DROP))
        p.set_state("reset", self.now)
        _perf("station_clear", panel=p.id)
        return True

    def mark_frame_removed(self):
        p = self._pick_panel()
        if p is None or any(not u["picked"] and not u.get("scrap") for u in p.units.values()):
            return False                                         # 옮길 유닛을 모두 회수한 뒤에만 (NG 는 프레임에 붙은 채)
        p.frame_removed = True
        self.clamp_in.go((0, 0, -CLAMP_DROP))
        self.clamp_out.go((0, 0, 0))                             # 출구 클램프는 다음 패널의 스토퍼다: 다시 올린다
        self.nest.go((0, 0, -NEST_DROP))
        self.lift.go((0, 0, -NEST_DROP))
        p.set_state("reset", self.now)
        return True

    def unit_pose(self, i):
        """유닛 i 의 월드 자세 (x, y, z, yaw deg). 떼어 낸 뒤"""
        p = self.cut_panel
        m = world_matrix(self.stage.GetPrimAtPath(p.units[i]["prim"]))
        t, r = m.ExtractTranslation(), m.ExtractRotationMatrix()
        return t[0], t[1], t[2], float(np.degrees(np.arctan2(r[0][1], r[0][0])))
