"""iw_hub 리프트 개조 (2026-12-02 밤, 사용자 결정): 가위(X 자) 리프트. 회전 원판은 2026-12-03 에 없앴다 (뒷줄은 시연 전에 미리 채운다)

    리프트(iw_hub) --LiftJoint (수직 오르내림, 선형 구동)--> Platform (윗판) --BlockLock (고정)--> 트레이 블록
    높이는 "가장 낮은 자리에서 올라간 높이" h (m, 0 ~ LIFT_RANGE 0.90) 로 말한다
        h = 0          가장 낮은 자리 (블록 바닥 0.23 m, iw_hub 원래 리프트 높이). 반출로 떠나기 전에 여기로 내린다 (주행 중 무게중심을 낮춘다)
        h = LIFT_DOWN  작업 높이 (블록 바닥 0.36 m, 2026-12-03 부터). 라인 자리에서 로봇이 일하는 높이. 도킹하면 여기로 올린다
        h = LIFT_RANGE 가장 높은 자리 (블록 바닥 1.13 m). 손으로 움직여 볼 때만 (--lift-manual)
    조인트 위치 = h - LIFT_DOWN (작업 높이가 0)
    X 팔은 그림만이라 물리가 없다: 매 스텝 윗판의 실제 높이에 맞춰 SCISSOR_STAGES 단 가위의 기울기와 끝 위치를 다시 그린다

build_scene_v4.py 는 scissor_parts() 로 처음 모양(작업 높이)을 그리고, 실행 중에는 LiftTable.step() 이 같은 함수로 다시 그린다.
움직이는 X 팔은 iw_hub 밖 (cfg.SCISSOR_ARMS_PRIM) 에 있고 매 스텝 고정 부분 (cfg.SCISSOR_PRIM, iw_hub 리프트 링크의 자식) 의 월드 자리를 따라간다.
iw_hub 아래 prim 을 실행 중에 고쳐 쓰면 ROS 를 켠 실행에서 Isaac 이 ROS 2 브리지 안에서 죽는다 (2026-12-03 재현).
"""

import math

from pxr import Gf, UsdGeom

import cell_config_v4 as cfg

ARM_THICK = (0.018, 0.012)          # X 팔 단면 (y, z m). 두 단이 가장 낮은 자리에서 겹쳐 눕도록 얇게
BASE_T = 0.012                      # 아래판 두께
Z_LO = BASE_T + ARM_THICK[1] / 2    # X 팔 아래 끝 (ScissorLift 좌표, 원점 = iw_hub 리프트 덮개 바닥 z 0.061)
TOP_GAP = 0.036 + ARM_THICK[1] / 2  # 블록 바닥 - X 팔 위 끝 (윗판 12 + 링 7.5 + 원판 15 mm 아래)


def arm_len():
    """X 팔 길이: 가장 낮은 자리에서 거의 눕는 길이 (아래판 길이 - 10 cm)"""
    return cfg.SCISSOR_SIZE[0] - 0.10


def block_bottom_local(h):
    """가장 낮은 자리에서 h 만큼 올라갔을 때 블록 바닥 (ScissorLift 좌표). 두 AMR 같다 (가장 낮은 자리 = 블록 바닥 0.23 m)"""
    return cfg.LIFT_LOWEST_LOCAL + h


def scissor_parts(h):
    """높이 h (m, 가장 낮은 자리에서) 일 때 X 팔 / 핀 / 실린더의 자세. ScissorLift 좌표 (원점 = 리프트 가운데, 리프트 덮개 바닥 높이, 월드 방향)
    결과: {이름: (중심 (x, y, z), y 축 기울기 deg, 크기 (x, y, z) 또는 핀이면 None)}"""
    W = cfg.SCISSOR_SIZE[1]
    n = cfg.SCISSOR_STAGES
    z_hi = block_bottom_local(h) - TOP_GAP
    dz = max(z_hi - Z_LO, 0.0) / n                                # 한 단의 높이
    la = arm_len()
    span = math.sqrt(max(la * la - dz * dz, 0.0))
    pitch = math.degrees(math.atan2(dz, span))
    out = {}
    for k in range(n):
        zc = Z_LO + dz * (k + 0.5)
        for side, dy in (("L", W / 2 - 0.03), ("R", -(W / 2 - 0.03))):
            out[f"Arm{side}{k}a"] = ((0.0, dy, zc), -pitch, (la, ARM_THICK[0], ARM_THICK[1]))
            out[f"Arm{side}{k}b"] = ((0.0, dy * 0.86, zc), pitch, (la, ARM_THICK[0], ARM_THICK[1]))
        out[f"PinMid{k}"] = ((0.0, 0.0, zc), 0.0, None)
    for k in range(n + 1):                                        # 단 사이 / 맨 아래 / 맨 위의 끝 핀 (양쪽)
        z = Z_LO + dz * k
        out[f"PinW{k}"] = ((-span / 2, 0.0, z), 0.0, None)
        out[f"PinE{k}"] = ((span / 2, 0.0, z), 0.0, None)
    # 유압 실린더: 아래판 서쪽에서 첫 단 가운데 핀 쪽으로
    x0, z0, x1, z1 = -0.25, Z_LO, 0.0, Z_LO + dz * 0.5
    out["Cylinder"] = (((x0 + x1) / 2, 0.0, (z0 + z1) / 2), -math.degrees(math.atan2(z1 - z0, x1 - x0)),
                       (math.hypot(x1 - x0, z1 - z0), 0.03, 0.03))
    return out


def set_box(prim, center, pitch, size):
    """translate / rotateY / scale 세 연산을 가진 상자 (또는 핀) 의 값을 바꾼다"""
    ops = {op.GetOpName(): op for op in UsdGeom.Xformable(prim).GetOrderedXformOps()}
    ops["xformOp:translate"].Set(Gf.Vec3d(*center))
    if "xformOp:rotateY" in ops:
        ops["xformOp:rotateY"].Set(float(pitch))
    if size is not None and "xformOp:scale" in ops:
        ops["xformOp:scale"].Set(Gf.Vec3f(*size))


class LiftTable:
    """실행 중: 리프트 오르내림 (LiftJoint 선형 구동의 목표를 코사인으로 옮긴다) + X 팔 다시 그리기. 물리 한 스텝마다 step(now)
    unit: cfg.AMR_UNITS 의 이름 (v4: amr1 작업 높이 0.13, amr2 0.50 m)"""

    def __init__(self, stage, log=print, unit="amr1"):
        self.stage, self.log = stage, log
        u = cfg.AMR_UNITS[unit]
        self.unit, self.name = unit, u["label"]
        self.work = u["lift_down"]               # 작업 높이 h
        self.p_joint, self.p_platform, self.p_lift, self.p_scissor, self.p_arms = u["lift_joint"], u["platform"], u["lift"], u["scissor"], u["arms"]
        self.joint = stage.GetPrimAtPath(self.p_joint)
        self.ok = bool(self.joint)
        self.target = self.work                  # 목표 높이 h (처음 = 작업 높이)
        self.cmd = self.work                     # 지금 구동 목표 h
        self._move = None                        # (출발 시각, 출발 h, 목표 h, 걸리는 시간)
        self._ref = None                         # 작업 높이일 때 윗판 z - 리프트 z
        self.history = []

    def height(self):
        """지금 높이 h (m, 가장 낮은 자리에서). 윗판과 리프트의 실제 높이 차이로 잰다"""
        if not self.ok:
            return self.work
        rel = omni_world_z(self.stage, self.p_platform) - omni_world_z(self.stage, self.p_lift)
        if self._ref is None:
            self._ref = rel                  # 처음 부를 때는 작업 높이에 있다
        return float(self.work + rel - self._ref)

    def drop(self):
        """작업 높이에서 내려간 깊이 (m). 위로 올라가 있으면 음수"""
        return self.work - self.height()

    def go(self, down, now):
        """down=True 가장 낮은 자리 (반출 주행), False 작업 높이"""
        self.go_to(0.0 if down else self.work, now)

    def go_to(self, h, now):
        """높이 h (m, 0 ~ LIFT_RANGE) 로. 거리에 비례한 시간 (LIFT_SPEED). 이미 그 목표면 아무것도 안 한다"""
        if not self.ok:
            return
        h = min(max(float(h), 0.0), cfg.LIFT_RANGE)
        if abs(h - self.target) < 1e-6 and self._move is None:
            return
        span = max(abs(h - self.cmd) / cfg.LIFT_SPEED, cfg.LIFT_MIN_TIME)
        self.target = h
        self._move = (now, self.cmd, h, span)
        self.history.append(dict(sim_time=round(now, 2), height_mm=round(h * 1000, 1)))
        what = "가장 낮은 자리" if h == 0 else ("작업 높이" if abs(h - self.work) < 1e-6 else ("가장 높은 자리" if h >= cfg.LIFT_RANGE else f"{h * 1000:.0f} mm"))
        self.log(f"{self.name} 가위 리프트 -> {what} (가장 낮은 자리에서 {h * 1000:.0f} mm, 블록 바닥 {self.block_z(h):.3f} m, {span:.1f} 초)")

    @staticmethod
    def block_z(h):
        """높이 h 일 때 블록 바닥의 월드 z (가장 낮은 자리 = iw_hub 리프트 윗면 0.23 m)"""
        return cfg.smt_d.AMR_BODY[2] * 0.001 + h

    def busy(self):
        """움직이는 중인가 (목표에 1 mm 안으로 들어오면 끝)"""
        if not self.ok:
            return False
        return self._move is not None or abs(self.height() - self.target) > 0.001

    def at_work(self):
        """작업 높이에 서 있는가"""
        return not self.ok or (abs(self.target - self.work) < 1e-6 and not self.busy())

    def step(self, now):
        if not self.ok:
            return
        if self._move is not None:
            t0, a, b, span = self._move
            k = min((now - t0) / span, 1.0)
            self.cmd = a + (b - a) * 0.5 * (1.0 - math.cos(math.pi * k))
            self.joint.GetAttribute("drive:linear:physics:targetPosition").Set(float(self.cmd - self.work))
            if k >= 1.0:
                self._move = None
                h = self.height()
                self.history[-1].update(done=round(now, 2), measured_mm=round(h * 1000, 2))
                self.log(f"{self.name} 가위 리프트 도착: 목표 {b * 1000:.1f} mm, 잰 높이 {h * 1000:.2f} mm (블록 바닥 z {omni_world_z(self.stage, self.p_platform):.4f} m)")
        # X 팔을 윗판의 실제 높이에 맞춰 다시 그린다. 팔은 iw_hub 밖 (SCISSOR_ARMS_PRIM) 에 있어 먼저 리프트 자리로 옮긴다
        #   (iw_hub 아래 prim 을 매 스텝 고쳐 쓰면 ROS 2 브리지가 죽었다, 2026-12-03)
        arms = self.stage.GetPrimAtPath(self.p_arms)
        if arms:
            import omni.usd
            m = omni.usd.get_world_transform_matrix(self.stage.GetPrimAtPath(self.p_scissor))
            op = UsdGeom.Xformable(arms).GetOrderedXformOps()[0]
            op.Set(m)
        for name, (center, pitch, size) in scissor_parts(max(self.height(), 0.0)).items():
            prim = self.stage.GetPrimAtPath(f"{self.p_arms}/{name}")
            if prim:
                set_box(prim, center, pitch, size)


def omni_world_z(stage, path):
    import omni.usd
    return float(omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(path)).ExtractTranslation()[2])
