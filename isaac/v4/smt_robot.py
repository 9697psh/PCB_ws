"""[미니 SMT 셀] 로봇 A (M0609 + 흡착 컵) 동작: 시나리오 06 ~ 09

    06  첫 OK 유닛 -> 가운데 테이블의 OK 버퍼
    07  첫 NG 유닛 -> AMR 의 NG 트레이, 첫 REPAIR 유닛 -> AMR 의 REPAIR 트레이
        놓기 전에 AMR 이 제자리에 있고 트레이가 잠겨 있고 빈 포켓이 있는지 본다. 아니면 그 유닛은 두고 다른 유닛부터 한다
    08  남은 유닛을 판정대로. 같은 유닛을 두 번 집지 않는다 (line.mark_unit_picked)
    09  여섯 장을 모두 옮긴 뒤 빈 프레임 -> 스크랩함

쓰는 것: SuctionArm (팔 + 흡착), PocketBook (포켓 점유), robot_a_task (위 순서를 도는 제너레이터. 물리 한 스텝에 next 한 번)

팔이 다니는 길 (로봇 A 를 위에서 볼 때의 방향, 동쪽 = 0 deg):
    픽업 스테이션 +90 deg / OK 버퍼 0 deg / AMR 트레이 -46 ~ -76 deg / 스크랩함 -168 deg
    M0609 의 위팔(어깨 하우징)은 몸통 축에서 왼쪽으로 0.09 ~ 0.28 m 나와 있고 높이가 0.72 m 부터라 가운데 테이블 윗면(0.82 ~ 0.85 m)과 겹친다.
    몸통을 -30 ~ -131 deg 로 돌리면 이 하우징이 테이블 서쪽 모서리(로봇 축에서 0.2 m)에 걸린다 (2026-12-01 시험: -39.7 deg 에서 멈춤).
    그래서 자세를 두 가지로 쓴다:
        앞 자세 (2, 3 번 관절 +)   픽업 스테이션, OK 버퍼, 대기.        몸통 0 ~ +90 deg
        뒤 자세 (2, 3 번 관절 -)   AMR 트레이, 스크랩함: 몸통을 반대로 두고 팔을 머리 위로 넘겨 닿는다.   몸통 +12 ~ +134 deg
    두 자세 사이는 관절을 고르게 돌려 넘어간다 (팔이 위로 곧게 섰다가 반대편으로 내려온다). 몸통은 늘 0 ~ +134 deg 안에서만 돈다
    -> 어깨 하우징은 서쪽 ~ 북쪽에 머물러 테이블에 닿지 않고, 팔뚝은 커팅 박스(북서쪽, 높이 1.2 m) 위를 지나지 않는다
    가운데 테이블 위는 컵 끝 0.93 m 이상으로 지나간다
"""

import numpy as np
import omni.usd
from isaacsim.core.prims import SingleArticulation, SingleXFormPrim
from isaacsim.core.utils.numpy.rotations import rot_matrices_to_quats
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.robot.surface_gripper import GripperView
from isaacsim.robot.surface_gripper._surface_gripper import GripperStatus
from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver
from pxr import Gf, Sdf, UsdPhysics

import cell_config_v4 as cfg

smt, smt_d = cfg.smt, cfg.smt_d
MM = 0.001
PHYSICS_DT = 1.0 / 60.0
DEBUG = False                   # True: 집기 / 놓기 직전의 유닛 자세를 출력한다
LOG_POSTURE = True              # 로봇 A 가 앞 / 뒤 자세를 바꾸는 이동의 시간과 관절 변화를 출력한다

# 높이 (월드 z, 컵 끝 기준)
Z_PICK_ABOVE = cfg.smt_world(0, 0, smt_d.PASS_LINE_H)[2] + 0.08     # 픽업 스테이션 위 (클램프 턱, 레일 가이드를 넘는다)
Z_TABLE_ABOVE = 0.93            # 가운데 테이블 위를 지나는 높이 (OK 버퍼 윗면 0.866 + 유닛 아래 핀 12 mm + 여유 5 cm)
Z_AMR_LOW = 0.70                # AMR 트레이 위에서 옆으로 움직이는 높이 (트레이 윗면 0.573). 2026-12-03: 작업 높이 +130 mm 로 0.62 -> 0.70 (더 올리면 B 가 r0c2 에 못 닿는다)
Z_SCRAP_DROP = 0.30             # 프레임을 놓는 높이 (스크랩함 윗면 0.11 위 19 cm. 더 내리면 팔꿈치가 받침대 쪽으로 접힌다)
Z_SCRAP_ABOVE = 0.50            # 스크랩함 위로 넘어오는 높이
PICK_GAP = 0.002                # 흡착할 때 컵 끝과 보드 윗면 사이
PLACE_GAP = 0.0005              # 놓을 때 유닛과 자리 사이 (이만큼 위에서 놓는다)
FINE_TOL = 0.00005              # 포켓 위에서 맞추는 정도 (m). 포켓 여유는 한쪽 0.5 mm
FINE_ABOVE = 0.003              # 마지막으로 자리를 맞추는 높이 (자리 위. 포켓 깊이 2 mm 라 유닛 아랫면이 턱 위 1 mm 에 있다)
LINEAR_SPEED = 1.2              # 직선 이동 (m/s). 0.30 -> 0.60 -> 1.0 -> 1.2 (2026-12-04 4 차). 1.6 은 반지름 0.5 m 에서 J1 183 deg/s 로 USD 관절 한도 150 deg/s 를 넘어 팔이 뒤처졌다
SLOW_SPEED = 0.35               # 집기 / 놓기 직전 (0.10 -> 0.15 -> 0.25 -> 0.35, 4 차)
JOINT_SPEED = np.radians(150.0)  # 관절 이동에서 가장 많이 도는 관절의 평균 속도 (110 -> 130 -> 150 deg/s). 4 차에 210 으로 올렸다가 USD 관절 한도 (1, 2 축 150 deg/s) 를 넘어 팔이 125 mm 뒤처져 되돌렸다
# 손목 자세: 컵을 아래로 세우는 풀이가 두 가지다 (4 번 관절 0 deg / 180 deg). 0 deg 이면 5 번 관절 하우징이 팔 진행 방향의 왼쪽으로 나온다.
#   픽업 스테이션(북쪽)에서는 왼쪽 = 서쪽 = 커팅 박스(윗면 1.2 m) 위라서, 유닛 위 0.1 m 에서 하우징이 박스에 걸려 못 내려갔다 (2026-12-01).
#   -> 일할 때는 180 deg 풀이를 쓴다 (하우징이 오른쪽 = 동쪽). 대기 자세만 0 deg 다
WRIST_FLIP = True
IK_POS_TOL, IK_ROT_TOL = 2e-5, 2e-4   # IK 허용 오차 (m, rad). Lula 기본값은 1 mm / 0.3 deg 쯤이라 포켓에 넣기에는 거칠다
TRAY_POS_TOL, TRAY_YAW_TOL = 0.03, 2.0      # AMR 트레이가 제자리라고 보는 범위 (m, deg)
PLACE_TOL, PLACE_YAW_TOL = 0.0016, 2.0      # 포켓에 들어갔다고 보는 범위 (m, deg)


def world_matrix(stage, path):
    return omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(path))


def pose_of(stage, path):
    """prim 의 월드 (위치 3, yaw deg)"""
    m = world_matrix(stage, path)
    t, r = m.ExtractTranslation(), m.ExtractRotationMatrix()
    return np.array([t[0], t[1], t[2]]), float(np.degrees(np.arctan2(r[0][1], r[0][0])))


def half_turn(deg):
    return (deg + 180.0) % 360.0 - 180.0


# ============================================================
# AMR 트레이 블록 장부 (v3, 2026-12-02)
#   점대칭 블록: 로봇 쪽 줄(AMR["near_row"])만 쓴다. AMR 이 180 deg 돌면 반대 줄이 같은 자리에 온다 (smt_amr 이 near_row 를 바꾼다)
#   구역에서 트레이를 바꾸면 자리의 트레이 prim 과 잠금 조인트가 바뀐다 (smt_zone 이 tray / lock / tray_id 를 바꾼다)
#   tray_contents: 트레이 prim -> 그 위에 놓인 물체 prim (보드, 조립체의 Tripler). 구역에서 트레이째 옮길 때 같이 묶는다
# ============================================================
AMR = {
    "near_row": "r0",            # (v3 이름) v4: AMR 마다 한 줄이라 모든 자리가 로봇 쪽이다 (r0 = AMR 1, r1 = AMR 2)
    "tray": {slot: f"{cfg.tray_root_of(slot)}/Tray_{slot}" for slot, *_ in smt.amr_slots()},
    "lock": {slot: f"{cfg.tray_root_of(slot)}/Lock_{slot}" for slot, *_ in smt.amr_slots()},
    "tray_id": {},
    "tray_contents": {},
}


def amr_tray_path(slot):
    return AMR["tray"][slot]


def amr_near(slot):
    """그 자리가 지금 로봇 쪽 줄인가 (v4: AMR 마다 한 줄이라 늘 그렇다)"""
    return True


def amr_slot_home(slot):
    """그 자리 트레이의 월드 (위치, yaw deg): AMR 이 라인 자리에 도킹하고 리프트가 작업 높이일 때 있어야 할 자리"""
    kind = [k for s, r, c, k, x, y in smt.amr_slots() if s == slot][0]
    _, x, y, z, yaw = smt.PLACEMENTS[f"{kind}_{slot}"]
    return np.array(cfg.smt_world(x, y, z)), half_turn(yaw)


def add_content(tray, prim):
    if prim:
        AMR["tray_contents"].setdefault(tray, []).append(prim)


# ============================================================
# 포켓 점유: OK 버퍼 / AMR 트레이. 로봇 A 가 채우고 (나중에) 로봇 B 가 OK 버퍼에서 가져간다
# ============================================================
class PocketBook:
    def __init__(self, stage, frames):
        self.stage, self.frames = stage, frames
        self.used = {}                                           # (트레이 prim 경로, 포켓 이름) -> board_id
        self.reserved = {}                                       # 옮기는 중인 자리 -> board_id
        self.prims = {}                                          # (트레이, 포켓) -> 놓인 유닛의 prim 경로

    def trays(self, disposition):
        """그 판정의 유닛을 놓는 트레이 [(prim 경로, 에셋 이름, AMR 슬롯 또는 None)]. AMR 은 로봇 쪽 줄만 (v3 점대칭 블록)"""
        if disposition == "OK":
            ok = getattr(self, "ok_tray", f"{cfg.SMT_PRIM}/ok_buffer")   # v4 (8 번): 트레이 레인이 채우는 자리의 트레이로 바꾼다. None = 채우는 자리가 비었다
            return [(ok, "ok_buffer", None)] if ok else []
        kind = {"NG": "amr_ng_tray", "REPAIR": "amr_repair_tray"}[disposition]
        return [(amr_tray_path(slot), kind, slot) for slot, r, c, k, x, y in smt.amr_slots()
                if k == kind and slot not in smt.AMR_UNREACHABLE and amr_near(slot)]

    def seat(self, tray_path, asset, pocket):
        """포켓에 놓인 유닛 원점의 월드 (위치, yaw deg). 트레이가 지금 있는 자리 기준 (AMR 정차 오차가 그대로 반영된다)"""
        m = world_matrix(self.stage, tray_path)
        p = m.Transform(Gf.Vec3d(*[v * MM for v in self.frames[asset]["pico_seats"][pocket]]))
        r = m.ExtractRotationMatrix()
        return np.array([p[0], p[1], p[2]]), float(np.degrees(np.arctan2(r[0][1], r[0][0])))

    def candidates(self, disposition):
        return [(tray, asset, slot, pocket) for tray, asset, slot in self.trays(disposition)
                for pocket in sorted(self.frames[asset]["pico_seats"])]

    def free_seat(self, disposition, tray_ok=lambda tray, slot: True):
        """빈 포켓 하나 (트레이, 에셋, 슬롯, 포켓). 없으면 None"""
        for tray, asset, slot, pocket in self.candidates(disposition):
            if (tray, pocket) not in self.used and (tray, pocket) not in self.reserved and tray_ok(tray, slot):
                return tray, asset, slot, pocket
        return None

    def reserve(self, tray, pocket, board_id):
        self.reserved[(tray, pocket)] = board_id

    def fill(self, tray, pocket, board_id, prim=None):
        self.reserved.pop((tray, pocket), None)
        self.used[(tray, pocket)] = board_id
        self.prims[(tray, pocket)] = prim
        if tray.startswith(cfg.SMT_AMR_PRIM) or tray.startswith(cfg.ZONE_PRIM):   # AMR 트레이: 구역에서 트레이째 옮길 때 같이 묶는다
            add_content(tray, prim)

    def filled(self, tray):
        """그 트레이에서 유닛이 놓여 있는 포켓 [(포켓, board_id, prim)] (포켓 이름 순)"""
        return [(pk, bid, self.prims.get((tr, pk))) for (tr, pk), bid in sorted(self.used.items()) if tr == tray]

    def take(self, tray, pocket):
        """포켓에서 유닛을 꺼냈다 (로봇 B 가 OK 버퍼에서 집었을 때)"""
        self.prims.pop((tray, pocket), None)
        return self.used.pop((tray, pocket), None)

    def cancel(self, tray, pocket):
        self.reserved.pop((tray, pocket), None)


class Zones:
    """두 팔이 같이 쓰는 구역. 들어가기 전에 acquire, 나온 뒤 release

    ok_buffer   가운데 테이블의 OK 버퍼 (A 가 놓고 B 가 집는다). 한 번에 한 팔만 (포켓 간격 30 mm 라 두 그리퍼가 함께 들어갈 수 없다)
    amr_block   AMR 트레이 블록 (A 는 NG / REPAIR 열, B 는 완제품 열. 안쪽 두 열이 220 mm 떨어져 있다)
                shared 에 넣으면 (2026-12-02, 거리 감시 동시 작업) 두 팔이 함께 들어간다. 대신 SpeedSeparation 이 두 팔 사이 거리로 속도를 줄이고 세운다.
                AMR 이 떠날 때 (who = "AMR") 는 팔이 하나도 없어야 잡히고, 잡혀 있는 동안 팔은 못 들어간다
    owner[zone]: 한 팔만 쓰는 구역은 그 팔, 함께 쓰는 구역은 먼저 들어간 팔 (또는 "AMR"). holders[zone]: 함께 쓰는 구역에 들어간 팔 (들어간 순서)
    """

    def __init__(self, shared=()):
        self.owner = {}
        self.waiting = {}                                        # 구역 -> 들어가려고 기다리는 팔 (물건을 든 채 기다릴 수 있다)
        self.log = []                                            # (구역, 누가, "in" / "out")
        self.shared = set(shared)
        self.holders = {z: [] for z in self.shared}
        self.notify = None                                       # 기다리기 시작할 때 / 들어갈 때 한 줄 남기는 함수 (run_scene_v4 가 log 를 넣는다)
        self.long_hold = {}                                      # 구역 -> 잡은 팔이 오래 잡고 있다는 표시 (로봇 B 가 슬롯 0 을 꽂는 동안 OK 버퍼). 다른 팔이 다른 일부터 한다
        self.now = None                                          # 시뮬레이션 시각 (기다린 시간 계산)

    def acquire(self, zone, who):
        if zone in self.shared:
            if who == "AMR":
                if self.holders[zone] or self.owner.get(zone) not in (None, "AMR"):
                    return False
                if self.owner.get(zone) is None:
                    self.log.append((zone, who, "in"))
                self.owner[zone] = "AMR"
                return True
            if self.owner.get(zone) == "AMR":
                return False
            if who not in self.holders[zone]:
                self.holders[zone].append(who)
                self.log.append((zone, who, "in"))
            self.owner[zone] = self.holders[zone][0]
            return True
        if self.owner.get(zone) in (None, who):
            if self.owner.get(zone) is None:
                self.log.append((zone, who, "in"))
            self.owner[zone] = who
            return True
        return False

    def release(self, zone, who):
        if zone in self.shared and who != "AMR":
            if who in self.holders[zone]:
                self.holders[zone].remove(who)
                self.log.append((zone, who, "out"))
            if self.holders[zone]:
                self.owner[zone] = self.holders[zone][0]
            elif self.owner.get(zone) not in (None, "AMR"):
                del self.owner[zone]
            return
        if self.owner.get(zone) == who:
            del self.owner[zone]
            self.log.append((zone, who, "out"))

    def wait(self, zone, who):
        """구역이 빌 때까지 기다렸다가 들어간다 (제너레이터). 기다렸으면 시작과 끝을 notify 로 남긴다"""
        self.waiting[zone] = who
        t0 = None
        while not self.acquire(zone, who):
            if t0 is None:
                t0 = self.now() if self.now else 0.0
                if self.notify:
                    owner = self.owner.get(zone)
                    self.notify(f"로봇 {who}: 기다림 - {ZONE_NAME.get(zone, zone)} 에 {'AMR' if owner == 'AMR' else '로봇 ' + str(owner)} 가 있다")
            yield
        if t0 is not None and self.notify:
            self.notify(f"로봇 {who}: {ZONE_NAME.get(zone, zone)} 에 들어감 ({(self.now() if self.now else 0.0) - t0:.1f} 초 기다림)")
        self.waiting.pop(zone, None)


ZONE_NAME = {"ok_buffer": "OK 버퍼", "amr_block": "AMR 트레이 블록"}
# 로봇 A 가 OK 버퍼를 기다리는 자리 (버퍼 가운데에서 셀 좌표 mm, 테이블 위 Z_TABLE_ABOVE 높이). 2026-12-02: 픽업 스테이션 위 대신 버퍼 북서쪽에서 기다려
#   잠금이 풀리면 바로 놓는다. 버퍼에서 0.34 m (0.18 m 옆에서 기다렸을 때 버퍼 위 로봇 B 와 48 mm 까지 붙었다)
A_BUFFER_WAIT_DXY = (-270.0, 200.0)


def amr_tray_ready(stage, tray_path, slot):
    """AMR 트레이에 놓아도 되는가: (True / False, 까닭). 트레이가 제자리 (= AMR 이 정차해 있다) 이고 블록과 트레이가 잠겨 있다"""
    if slot is None:
        return True, ""
    for joint in (f"{cfg.tray_root_of(slot)}/BlockLock", AMR["lock"][slot]):
        prim = stage.GetPrimAtPath(joint)
        if not prim or prim.GetAttribute("physics:jointEnabled").Get() is False:
            return False, f"잠금 풀림 ({joint.split('/')[-1]})"
    want, want_yaw = amr_slot_home(slot)                          # AMR 이 돌아 있으면 반대 자리 (v3)
    pos, yaw = pose_of(stage, tray_path)
    if np.hypot(*(pos[:2] - want[:2])) > TRAY_POS_TOL or abs(pos[2] - want[2]) > 0.01 or abs(half_turn(yaw - want_yaw)) > TRAY_YAW_TOL:
        return False, f"트레이가 제자리가 아님 (x {(pos[0] - want[0]) * 1000:+.0f} y {(pos[1] - want[1]) * 1000:+.0f} mm, {half_turn(yaw - want_yaw):+.1f} deg)"
    return True, ""


# ============================================================
# 팔 + 흡착 컵
# ============================================================
class Arm:
    """M0609 한 대 (IK, 관절 / 직선 / 미세 이동). 움직이는 함수는 모두 제너레이터 (물리 한 스텝에 한 번 yield)

    frame: URDF 의 도구 끝 프레임 이름, tcp_prim: 씬에서 그 프레임의 prim (실제 위치를 읽는다)
    j1_center: 몸통 관절이 도는 범위의 가운데 (rad). 목표 방향을 이 값 +-180 deg 안의 각으로 잡는다
    """

    def __init__(self, prim_path, name, urdf, description, frame, tcp_prim, home_deg, wrist_flip=False, j1_center=0.0):
        self.name, self.prim_path, self.frame = name, prim_path, frame
        self.delicate = False                                    # 섬세한 단계 (포켓에 놓기, 정렬 / 꽂기). 거리 감시가 이 팔을 세우지 않고 우선한다
        self.wrist_flip, self.j1_center = wrist_flip, float(j1_center)
        self.robot = SingleArticulation(prim_path=prim_path, name=name)
        self.robot.initialize()
        self.arm_idx = np.array([self.robot.get_dof_index(n) for n in cfg.ARM_JOINTS])
        self.ik = LulaKinematicsSolver(robot_description_path=str(description), urdf_path=str(urdf))
        base_pos, base_quat = self.robot.get_world_pose()
        self.ik.set_robot_base_pose(base_pos, base_quat)          # IK 는 월드 좌표로 목표를 받는다
        self.base = np.array(base_pos, dtype=float)
        self.q_home = np.radians(home_deg)
        self.q_cmd = self.q_home.copy()                           # 마지막으로 보낸 관절 명령 (rad)
        self.tcp_cmd, home_rot = self.ik.compute_forward_kinematics(self.frame, self.q_cmd)
        self.tcp_cmd = np.array(self.tcp_cmd, dtype=float)
        self.home_rot = np.array(home_rot, dtype=float)           # 대기 자세에서 도구 축들의 월드 방향 (열 = 도구의 x, y, z)
        self.tool_down = rot_matrices_to_quats(home_rot)          # 도구가 아래를 보는 방향 = 대기 자세의 방향 (w, x, y, z)
        self.tool_yaw = 0.0                                       # 도구를 수직축(월드 z)으로 더 돌린 각도 (deg)
        az_home = float(np.arctan2(self.tcp_cmd[1] - self.base[1], self.tcp_cmd[0] - self.base[0]))
        self.az_home = az_home - float(self.q_home[0])            # 몸통 관절 0 일 때 도구 끝이 있는 방향
        self.tcp = SingleXFormPrim(tcp_prim)
        self.rough_count = 0                                      # 0.02 mm 까지 다듬지 못한 IK 횟수 (진단)

    def describe(self):
        """진단: 받침 위치, 명령한 컵 끝(FK) 과 실제 컵 끝, 관절 각 (명령 / 실제)"""
        q_now = np.array(self.robot.get_joint_positions())[self.arm_idx]
        fk_now = np.array(self.ik.compute_forward_kinematics(self.frame, q_now)[0])
        return (f"받침 {np.round(self.base, 3)}, 명령 컵 끝 {np.round(self.tcp_cmd, 3)}, 실제 컵 끝 {np.round(self.tcp_position(), 3)}, "
                f"실제 관절로 계산한 컵 끝 {np.round(fk_now, 3)}, 관절 명령 {np.round(np.degrees(self.q_cmd), 1)}, 실제 {np.round(np.degrees(q_now), 1)}")

    # ---------- 자세 ----------
    def tcp_position(self):
        """실제(시뮬레이션) 컵 끝 위치"""
        return np.array(self.tcp.get_world_pose()[0], dtype=float)

    def radius(self, position):
        return float(np.hypot(position[0] - self.base[0], position[1] - self.base[1]))

    def tool_orientation(self, yaw_deg):
        """컵이 아래를 본 채로 수직축(월드 z)으로 yaw_deg 만큼 돈 방향 (w, x, y, z). 붙잡힌 보드도 같이 돈다"""
        half = np.radians(yaw_deg) / 2.0
        w1, z1 = np.cos(half), np.sin(half)
        w2, x2, y2, z2 = [float(v) for v in np.ravel(self.tool_down)]
        return np.array([w1 * w2 - z1 * z2, w1 * x2 - z1 * y2, w1 * y2 + z1 * x2, w1 * z2 + z1 * w2])

    def _send(self, q):
        self.robot.apply_action(ArticulationAction(joint_positions=np.array(q), joint_indices=self.arm_idx))
        self.q_cmd = np.array(q, dtype=float)

    def _ik(self, position, quat, seed):
        """IK. 기본 허용 오차는 위치 1 mm 라서 포켓(여유 0.5 mm)에 맞추지 못한다.
        먼저 기본값으로 푼 뒤 (초깃값에서 가까운 풀이가 나온다) 그 답에서 0.02 mm 까지 다듬는다. 다듬기가 안 되면 처음 답을 쓴다"""
        target = np.array(position, dtype=float)
        q, ok = self.ik.compute_inverse_kinematics(self.frame, target, quat, warm_start=np.array(seed, dtype=float))
        if not ok:
            return q, False
        fine, fine_ok = self.ik.compute_inverse_kinematics(self.frame, target, quat, warm_start=np.array(q, dtype=float),
                                                           position_tolerance=IK_POS_TOL, orientation_tolerance=IK_ROT_TOL)
        if fine_ok and float(np.max(np.abs(np.array(fine) - np.array(q)))) < np.radians(3.0):     # 다른 자세로 튀지 않았을 때만
            return fine, True
        self.rough_count += 1
        return q, True

    def solve(self, position, yaw, back=False):
        """그 자리의 관절 각. back=False 앞 자세 / True 뒤 자세 (몸통을 반대로 두고 팔을 넘긴다). 머리말의 설명 참고"""
        seed = self.q_cmd.copy()
        az = float(np.arctan2(position[1] - self.base[1], position[0] - self.base[0])) - self.az_home + (np.pi if back else 0.0)
        az = (az - self.j1_center + np.pi) % (2.0 * np.pi) - np.pi + self.j1_center
        if (seed[2] < 0.0) != back:                               # 지금과 다른 자세: 거울처럼 뒤집은 값에서 시작한다
            seed[1], seed[2], seed[4] = -seed[1], -seed[2], -seed[4]
        seed[5] += az - seed[0]                                   # 몸통이 도는 만큼 손목을 되돌려 컵 방향을 지킨다 (초깃값일 뿐, IK 가 맞춘다)
        seed[0] = az
        if not back and self.wrist_flip and abs(seed[3]) < np.pi / 2:      # 손목을 뒤집은 풀이로 (WRIST_FLIP 설명)
            seed[3], seed[4], seed[5] = np.pi, -abs(seed[4]), seed[5] + np.pi
        target = np.array(position, dtype=float)
        q, ok = self._ik(target, self.tool_orientation(yaw), seed)
        if not ok:
            raise RuntimeError(f"IK 실패: 목표 {np.round(position, 3)} (수평 거리 {self.radius(position):.3f} m, {'뒤' if back else '앞'} 자세)")
        q = np.array(q, dtype=float)
        for k in (0, 3, 5):                                       # 한 바퀴 넘게 돌 수 있는 관절: 초깃값에 가까운 쪽으로
            q[k] += 2.0 * np.pi * np.round((seed[k] - q[k]) / (2.0 * np.pi))
        if abs(q[5]) > np.pi:                                     # 손목 (관절 6) 을 +-180 deg 안으로: 관절 이동 때 되돌려 둔다
            #   (2026-12-03 밤: 로봇 B 가 보드마다 180 deg 씩 같은 쪽으로 돌려 한계 360 deg 에 걸렸다)
            q[5] -= 2.0 * np.pi * np.sign(q[5])
        if (q[2] < 0.0) != back or abs(q[0] - az) > np.radians(20.0):
            raise RuntimeError(f"IK 가 다른 자세로 풀었다 ({'뒤' if back else '앞'} 자세, 몸통 목표 {np.degrees(az):+.0f} deg): 답 {np.round(np.degrees(q), 1)}")
        if not back and self.wrist_flip and abs(q[3]) < np.pi / 2:
            raise RuntimeError(f"IK 가 손목을 뒤집지 않은 풀이를 냈다: 관절 {np.round(np.degrees(q), 1)}")
        return q

    # ---------- 이동 ----------
    def move_joint(self, position, yaw=None, min_z=None, speed=JOINT_SPEED, back=False):
        """관절을 고르게 돌려 그 자리로 (컵은 호를 그린다). 구역 사이를 옮길 때. min_z: 가는 동안 컵 끝이 이보다 낮아지면 안 되는 높이"""
        yaw = self.tool_yaw if yaw is None else float(yaw)
        q0, q1 = self.q_cmd.copy(), self.solve(position, yaw, back)
        if min_z is not None:
            lows = [float(self.ik.compute_forward_kinematics(self.frame, q0 + (q1 - q0) * s)[0][2]) for s in np.linspace(0.0, 1.0, 21)]
            if min(lows) < min_z - 1e-3:
                raise RuntimeError(f"관절 이동 중 컵 끝이 {min(lows):.3f} m 까지 내려간다 (하한 {min_z:.3f} m): 목표 {np.round(position, 3)}")
        steps = max(20, int(round(float(np.max(np.abs(q1 - q0))) / speed / PHYSICS_DT)))
        for i in range(1, steps + 1):
            s = i / steps
            s = s * s * (3.0 - 2.0 * s)
            self._send(q0 + (q1 - q0) * s)
            yield
        self.tcp_cmd, self.tool_yaw = np.array(position, dtype=float), yaw
        yield from self.arrive()

    def arrive(self, tol=0.008, seconds=0.6):
        """명령한 자리에 실제로 왔는지 본다 (무언가에 걸리면 관절이 못 따라온다). 못 왔으면 멈춘다"""
        for _ in range(int(seconds / PHYSICS_DT)):
            if np.linalg.norm(self.tcp_position() - self.tcp_cmd) < tol:
                return
            yield
        raise RuntimeError(f"팔이 명령한 자리에 못 갔다 (컵 끝이 {np.linalg.norm(self.tcp_position() - self.tcp_cmd) * 1000:.0f} mm 떨어져 있다. 무언가에 걸렸다): {self.describe()}")

    def move_linear(self, position, speed=LINEAR_SPEED, yaw=None, seconds=None):
        """컵 끝을 직선으로 (컵은 계속 아래를 본다). yaw (deg): 가면서 수직축으로 이 각도까지 돌린다"""
        start, target = np.array(self.tcp_cmd, dtype=float), np.array(position, dtype=float)
        yaw0 = self.tool_yaw
        yaw1 = yaw0 if yaw is None else float(yaw)
        if seconds is None:
            seconds = max(0.3, float(np.linalg.norm(target - start)) / speed * 1.5, abs(yaw1 - yaw0) / 90.0)   # 부드럽게 출발 / 도착하면 가장 빠를 때가 1.5 배
        steps = max(1, int(round(seconds / PHYSICS_DT)))
        for i in range(1, steps + 1):
            s = i / steps
            s = s * s * (3.0 - 2.0 * s)
            point = start + (target - start) * s
            q, ok = self._ik(point, self.tool_orientation(yaw0 + (yaw1 - yaw0) * s), self.q_cmd)
            if not ok:
                raise RuntimeError(f"IK 실패: 목표 {np.round(point, 3)} (수평 거리 {self.radius(point):.3f} m)")
            q = np.array(q, dtype=float)
            for k in (0, 3, 5):
                q[k] += 2.0 * np.pi * np.round((self.q_cmd[k] - q[k]) / (2.0 * np.pi))
            self._send(q)
            yield
        self.tcp_cmd, self.tool_yaw = target, yaw1

    def _jacobian(self, q):
        """컵 끝의 (위치 3, 회전 3) 을 관절 6 개로 미분한 값 (FK 의 차분)"""
        p0, r0 = self.ik.compute_forward_kinematics(self.frame, q)
        p0, r0 = np.array(p0, dtype=float), np.array(r0, dtype=float)
        jac, eps = np.zeros((6, 6)), 1e-5
        for k in range(6):
            dq = np.zeros(6)
            dq[k] = eps
            p1, r1 = self.ik.compute_forward_kinematics(self.frame, q + dq)
            d = np.array(r1, dtype=float) @ r0.T
            jac[:3, k] = (np.array(p1, dtype=float) - p0) / eps
            jac[3:, k] = np.array([d[2, 1] - d[1, 2], d[0, 2] - d[2, 0], d[1, 0] - d[0, 1]]) / (2.0 * eps)
        return jac

    def nudge(self, delta, seconds=0.25):
        """컵 끝을 delta (m, 월드) 만큼 조금 옮긴다 (몇 mm 이하. 컵 방향은 그대로).
        IK 를 다시 풀지 않고 관절을 직접 조금 돌린다: IK 는 0.1 mm 단위의 이동을 정확히 내지 못한다"""
        delta = np.array(delta, dtype=float)
        jac = self._jacobian(self.q_cmd)
        want = np.concatenate([delta, np.zeros(3)])
        dq = jac.T @ np.linalg.solve(jac @ jac.T + 1e-8 * np.eye(6), want)       # 감쇠 최소제곱
        if float(np.max(np.abs(dq))) > np.radians(3.0):
            # 특이 자세 근처: 몇 mm 옮기려는데 관절이 크게 튄다 (2026-12-03 밤: 로봇 B 가 AMR 2 조립판 위에서 0.3 m 튀었다) -> IK 로 다시 푼다
            q_ik, ok = self._ik(self.tcp_cmd + delta, self.tool_orientation(self.tool_yaw), self.q_cmd)
            if not ok or float(np.max(np.abs(np.array(q_ik) - self.q_cmd))) > np.radians(3.0):
                raise RuntimeError(f"미세 이동 {np.round(delta * 1000, 2).tolist()} mm 를 못 한다 (특이 자세 근처: 관절 변화 {np.degrees(np.max(np.abs(dq))):.1f} deg)")
            dq = np.array(q_ik, dtype=float) - self.q_cmd
        q0 = self.q_cmd.copy()
        steps = max(1, int(round(seconds / PHYSICS_DT)))
        for i in range(1, steps + 1):
            self._send(q0 + dq * (i / steps))
            yield
        self.tcp_cmd = self.tcp_cmd + delta

    def move_home(self, speed=JOINT_SPEED):
        q0, q1 = self.q_cmd.copy(), self.q_home.copy()
        steps = max(20, int(round(float(np.max(np.abs(q1 - q0))) / speed / PHYSICS_DT)))
        for i in range(1, steps + 1):
            s = i / steps
            s = s * s * (3.0 - 2.0 * s)
            self._send(q0 + (q1 - q0) * s)
            yield
        self.tcp_cmd = np.array(self.ik.compute_forward_kinematics(self.frame, self.q_cmd)[0], dtype=float)
        self.tool_yaw = 0.0

    def wait(self, seconds):
        for _ in range(max(1, int(round(seconds / PHYSICS_DT)))):
            yield

    def held_offset(self, stage, prim_path):
        """붙잡은 물체 원점 - 도구 끝 (월드)"""
        return pose_of(stage, prim_path)[0] - self.tcp_position()


class SuctionArm(Arm):
    """로봇 A: M0609 + 흡착 컵"""

    def __init__(self, prim_path, name="robot_a", wrist_flip=WRIST_FLIP):
        super().__init__(prim_path, name, cfg.ROBOT_URDF, cfg.ROBOT_DESCRIPTION, "suction_tcp", prim_path + "/suction_gripper/suction_tcp",
                         cfg.HOME_DEG_OF[prim_path], wrist_flip=wrist_flip, j1_center=0.0)
        self.gripper = GripperView(paths=prim_path + "/suction_gripper/SurfaceGripper")

    # ---------- 흡착 ----------
    def suction(self, on):
        self.gripper.apply_gripper_action([1.0 if on else -1.0])

    def grip_status(self):
        return self.suction_status()

    def suction_status(self):
        return GripperStatus(self.gripper.get_surface_gripper_status()[0]).name      # "Open" / "Closing" / "Closed"

    def gripped(self):
        return list(self.gripper.get_gripped_objects()[0])

    # ---------- 집기 / 놓기 ----------
    def grab(self, stage, prim_path, top_offset):
        """prim 원점 위 top_offset 에 컵을 대고 흡착한 뒤 들어 올린다. 컵은 이미 그 위(같은 xy)에 있어야 한다. 결과: (성공, 까닭)"""
        above = self.tcp_cmd.copy()
        pos, _ = pose_of(stage, prim_path)
        pick = np.array([pos[0], pos[1], pos[2] + top_offset + PICK_GAP])
        if np.hypot(*(pick[:2] - above[:2])) > 1e-4:
            yield from self.move_linear(np.array([pick[0], pick[1], above[2]]))
            above = self.tcp_cmd.copy()
        yield from self.move_linear(pick, SLOW_SPEED)
        yield from self.wait(0.2)
        miss = float(np.linalg.norm(self.tcp_position() - pick))
        if miss > 0.005:                                          # 팔이 무언가에 걸려 못 내려간 경우
            text = f"컵 끝이 집는 자리에서 {miss * 1000:.1f} mm 떨어져 있다 ({self.describe()})"
            yield from self.move_linear(above, SLOW_SPEED)
            return False, text
        self.suction(True)
        yield from self.wait(0.4)
        if self.suction_status() != "Closed":
            self.suction(False)
            yield from self.move_linear(above, SLOW_SPEED)
            return False, f"흡착 안 됨 (상태 {self.suction_status()})"
        # 컵을 보드 윗면까지 내려 밀착시킨다. 흡착 조인트는 물체가 가까워진 만큼만 조여지고 스스로 당기지는 않는다:
        #   틈 2 mm 에서 붙인 채 들면 유닛이 8 mm 처지고 5 deg 기울어 매달려서 포켓 턱(여유 0.5 mm)에 걸쳤다 (2026-12-01)
        touch = np.array([pick[0], pick[1], pos[2] + top_offset])
        yield from self.move_linear(touch, seconds=0.3)
        yield from self.wait(0.2)
        yield from self.move_linear(above, SLOW_SPEED)
        if prim_path not in self.gripped():
            self.suction(False)
            return False, f"다른 것이 붙었다 ({[p.split('/')[-1] for p in self.gripped()]})"
        sag = (self.tcp_position() - pose_of(stage, prim_path)[0])[2] - top_offset
        if DEBUG:
            print(f"[smt_robot] DEBUG 집은 뒤 {prim_path.split('/')[-1]}: 컵에서 처진 거리 {sag * 1000:+.2f} mm, "
                  f"컵-물체 {np.round((pose_of(stage, prim_path)[0] - self.tcp_position()) * 1000, 2)}", flush=True)
        return True, ""


# ============================================================
# 로봇 A 의 일: 06 ~ 09
# ============================================================
def unit_order(line):
    """집는 순서: OK 유닛을 모두 먼저 (번호 순), 그다음 NG / REPAIR 를 번호 순.
    팀 약속 (SMT 인터페이스 v1: 로봇 A 는 OK 유닛부터 처리한다) 에 맞췄다. 그 전에는 시나리오 06 ~ 08 대로 첫 OK, 첫 NG, 첫 REPAIR, 나머지 순이었다"""
    left = line.units_left()
    ok = [i for i in left if line.unit_result(i)["disposition"] == "OK"]
    return ok + [i for i in left if i not in ok]


def pocket_index(frames, asset, pocket):
    """포켓 이름 -> 0 부터의 순번 (smt_frames.json 의 포켓 순서)"""
    key = "pico_seats" if "pico_seats" in frames[asset] else "tripler_seats"
    return sorted(frames[asset][key]).index(pocket)


def carry(arm, prim_path, motion):
    """물체를 든 채로 motion (제너레이터) 을 한다. 도중에 컵에서 떨어지면 바로 멈춘다

    그리퍼가 '붙어 있다' 고 해도 물체가 컵에서 멀어졌으면 떨어진 것으로 본다 (붙은 목록이 늦게 바뀐다)
    """
    stage = omni.usd.get_context().get_stage()
    start = np.linalg.norm(pose_of(stage, prim_path)[0] - arm.tcp_position())
    for _ in motion:
        yield
        gap = np.linalg.norm(pose_of(stage, prim_path)[0] - arm.tcp_position())
        if prim_path not in arm.gripped() or gap > start + 0.01:
            az = np.degrees(np.arctan2(arm.tcp_cmd[1] - arm.base[1], arm.tcp_cmd[0] - arm.base[0]))
            raise RuntimeError(f"옮기는 중에 {prim_path.split('/')[-1]} 가 컵에서 떨어졌다: 컵과의 거리 {start * 1000:.1f} -> {gap * 1000:.1f} mm, "
                               f"붙은 목록 {[x.split('/')[-1] for x in arm.gripped()]}, 물체 위치 {np.round(pose_of(stage, prim_path)[0], 3)}, "
                               f"잡은 상태 {arm.grip_status()} ({arm.describe()})")


def go_above(arm, target, travel_z, back=False):
    """구역 사이 이동: 목표 xy 의 travel_z 높이로 (관절 이동). back: 뒤 자세로 (AMR, 스크랩함)

    앞 자세끼리는 테이블 위를 지나므로, 지금 컵이 테이블을 넘는 높이보다 낮으면 먼저 수직으로 올라간다.
    자세를 바꿀 때는 팔이 머리 위로 넘어가므로 컵이 출발 / 도착 높이보다 낮아지지 않는다 (가는 길을 미리 계산해 확인한다)
    """
    flip = (arm.q_cmd[2] < 0.0) != back
    if not flip and not back:
        safe = min(travel_z, Z_TABLE_ABOVE)
        if arm.tcp_cmd[2] < safe - 1e-3:
            yield from arm.move_linear(np.array([arm.tcp_cmd[0], arm.tcp_cmd[1], safe]))
        floor = safe - 0.03
    else:
        floor = min(travel_z, arm.tcp_cmd[2]) - 0.03
    q0, n = arm.q_cmd.copy(), 0
    for _ in arm.move_joint(np.array([target[0], target[1], travel_z]), yaw=0.0 if not arm.gripped() else None, min_z=floor, back=back):
        n += 1
        yield
    if flip and LOG_POSTURE:                                      # 자세를 바꾼 이동의 시간 (2026-12-02: 로봇 A 가 AMR 로 갈 때 크게 도는 것이 얼마나 걸리는지 재려고)
        dq = np.degrees(np.abs(arm.q_cmd - q0))
        print(f"[smt_robot] {arm.name}: 자세 바꿈 ({'앞 -> 뒤' if back else '뒤 -> 앞'}) {n * PHYSICS_DT:.1f} 초 (작업 시간. 거리 감시로 느려진 시간은 빠짐), "
              f"관절 변화 {np.round(dq).astype(int).tolist()} deg (가장 큰 것 {dq.max():.0f} deg)", flush=True)


def place_unit(arm, stage, book, prim_path, tray, asset, slot, pocket):
    """붙잡은 유닛을 그 포켓에. 결과: (성공, 글)"""
    seat, tray_yaw = book.seat(tray, asset, pocket)
    unit_yaw = pose_of(stage, prim_path)[1]
    turn = half_turn(tray_yaw - unit_yaw)                         # 유닛 방향을 포켓 방향에 맞추려면 컵을 이만큼 더 돌린다
    on_amr = slot is not None
    hold = lambda motion: carry(arm, prim_path, motion)           # 든 채로 움직인다 (떨어지면 멈춘다)
    if not on_amr:
        yield from hold(go_above(arm, seat, Z_TABLE_ABOVE))
        low_z = Z_TABLE_ABOVE
    else:
        yield from hold(go_above(arm, seat, Z_AMR_LOW, back=True))        # 팔을 넘겨 AMR 트레이 위로 (테이블을 지나지 않는다)
        low_z = Z_AMR_LOW
    if abs(turn) > 0.2:
        yield from hold(arm.move_linear(arm.tcp_cmd, yaw=arm.tool_yaw + turn))
    yield from hold(arm.wait(0.1))
    # 놓을 자리: 컵과 유닛이 어긋난 만큼 보정한다 (돌리면 어긋난 방향도 같이 돌므로 돌린 뒤에 잰다)
    offset = arm.held_offset(stage, prim_path)
    seat0 = seat.copy()
    seat, tray_yaw = book.seat(tray, asset, pocket)
    if DEBUG:
        print(f"[smt_robot] DEBUG {tray.split('/')[-1]} {pocket}: 처음 자리 {np.round(seat0, 4)}, 내려온 뒤 자리 {np.round(seat, 4)}, "
              f"트레이 {np.round(pose_of(stage, tray)[0], 4)} yaw {pose_of(stage, tray)[1]:+.2f}, 블록 {np.round(pose_of(stage, cfg.SMT_AMR_PRIM + '/Block')[0], 4)}, "
              f"AMR {np.round(pose_of(stage, cfg.AMR_BASE_LINK_PRIM)[0], 4)}, 컵 {np.round(arm.tcp_position(), 4)}, 유닛 {np.round(pose_of(stage, prim_path)[0], 4)}, offset {np.round(offset, 4)}", flush=True)
    place = np.array([seat[0] - offset[0], seat[1] - offset[1], seat[2] - offset[2] + PLACE_GAP])
    above = np.array([place[0], place[1], low_z])
    yield from hold(arm.move_linear(above))
    near = np.array([place[0], place[1], place[2] + 0.02])
    yield from hold(arm.move_linear(near))
    # 포켓 턱 바로 위 (유닛 아랫면이 턱 윗면보다 1 mm 위) 에서 유닛의 실제 자리를 보고 맞춘다
    #   팔은 명령한 자리에서 0.3 ~ 1 mm 어긋나 있다 (자세마다 다르고, 2 cm 를 내려오는 동안에도 바뀐다). 포켓 여유가 한쪽 0.5 mm 라
    #   그대로 내리면 턱에 걸친다 (2026-12-01 시험: 2 cm 위에서만 맞췄을 때 0.45 ~ 0.67 mm 어긋나 4 장 중 3 장이 걸쳤다)
    fine = np.array([place[0], place[1], place[2] + FINE_ABOVE])
    arm.delicate = True                                           # 포켓 위에서 맞추고 내려놓는 동안 (거리 감시가 세우지 않는다)
    yield from hold(arm.move_linear(fine, SLOW_SPEED))
    miss = np.zeros(2)
    for _ in range(8):
        yield from hold(arm.wait(0.1))
        seat, tray_yaw = book.seat(tray, asset, pocket)
        miss = pose_of(stage, prim_path)[0][:2] - seat[:2]
        if np.hypot(*miss) < FINE_TOL:
            break
        yield from hold(arm.nudge([-miss[0], -miss[1], 0.0]))
    if np.hypot(*miss) > 0.0003:                                  # 끝내 못 맞췄으면 내리지 않는다 (턱에 걸친다)
        raise RuntimeError(f"{prim_path.split('/')[-1]} 를 포켓 위에 맞추지 못했다: x {miss[0] * 1000:+.2f} y {miss[1] * 1000:+.2f} mm")
    drop = pose_of(stage, prim_path)[0][2] - (seat[2] + PLACE_GAP)
    yield from hold(arm.nudge([0.0, 0.0, -drop], seconds=0.4))
    yield from hold(arm.wait(0.1))
    if DEBUG:
        m = world_matrix(stage, prim_path).ExtractRotationMatrix()
        up = pose_of(stage, prim_path)[0] - book.seat(tray, asset, pocket)[0]
        print(f"[smt_robot] DEBUG 놓기 직전 {prim_path.split('/')[-1]}: 자리에서 x {up[0] * 1000:+.2f} y {up[1] * 1000:+.2f} z {up[2] * 1000:+.2f} mm, "
              f"기울기 (보드 z 축의 x, y 성분) {m[2][0]:+.4f} {m[2][1]:+.4f}, 컵-유닛 {np.round((pose_of(stage, prim_path)[0] - arm.tcp_position()) * 1000, 2)}", flush=True)
    arm.suction(False)
    yield from arm.wait(0.15)
    yield from arm.move_linear(np.array([place[0], place[1], place[2] + 0.02]), SLOW_SPEED)
    arm.delicate = False
    yield from arm.move_linear(above, yaw=0.0)
    pos, yaw = pose_of(stage, prim_path)
    seat, tray_yaw = book.seat(tray, asset, pocket)
    err, yaw_err = pos - seat, half_turn(yaw - tray_yaw)
    ok = abs(err[0]) < PLACE_TOL and abs(err[1]) < PLACE_TOL and abs(err[2]) < 0.001 and abs(yaw_err) < PLACE_YAW_TOL
    return ok, (f"포켓 중심에서 x {err[0] * 1000:+.2f} y {err[1] * 1000:+.2f} z {err[2] * 1000:+.2f} mm, 방향 {yaw_err:+.1f} deg"), err, yaw_err


def robot_a_task(arm, line, book, log, events, zones=None, emit=None, status=None, gate=None):
    """로봇 A 가 패널마다 06 ~ 09 를 한다. events: 결과를 받는 리스트 (dict)"""
    stage = book.stage
    zones = zones or Zones()
    board_top = smt_d.PICO_T * MM / 2.0                            # 유닛 원점(판 두께의 가운데)에서 윗면까지
    park = np.array(cfg.smt_world(smt.X_PICK, smt.Y_CUT, 0.0))      # 쉬는 자리: 픽업 스테이션 위 (공유 구역 밖)
    status = status if status is not None else {}
    status.setdefault("scrap_count", 0)

    def ev(kind, **data):                                         # 사건 (ROS 연결 층이 /smt/event 로 낸다)
        if emit:
            emit("robot", kind, **data)

    def st(state, task="", step=None, item=None, target=None):    # 지금 하는 일 (ROS 연결 층이 /smt/robot/state 로 낸다)
        status.update(state=state, task=task, step=step, item=item, target=target)

    st("idle", "패널 기다림")
    scrap = np.array(cfg.smt_world(*smt.PLACEMENTS["scrap_bin"][1:4]))
    frames_done = 0
    while True:
        while not line.pick_ready():
            yield
        panel_id = line.panel_id()
        while gate is not None and not gate(panel_id):            # 처분(판정)이 올 때까지 집지 않는다
            st("wait", "판정 기다림", "06")
            yield
        yield from arm.wait(0.3)                                  # 분리 직후 유닛이 가라앉을 때까지
        log(f"로봇 A: 패널 {panel_id} 분류 시작 (순서 {unit_order(line)})")
        log(f"로봇 A: {arm.describe()}")
        waiting_said, fails = set(), 0
        order = unit_order(line)                                  # 패널마다 한 번 정한다
        while line.units_left():
            # 놓을 자리가 준비된 유닛 가운데 순서가 가장 빠른 것
            #   2026-12-02: 로봇 B 가 OK 버퍼를 오래 잡고 있으면 (슬롯 0 을 꽂는 중) 기다리지 않고 NG / REPAIR (AMR 로 가는 유닛) 부터 한다
            chosen = None
            todo = [k for k in order if k in line.units_left()]
            if zones.owner.get("ok_buffer") == "B" and zones.long_hold.get("ok_buffer"):
                later = [k for k in todo if line.unit_result(k)["disposition"] == "OK"]
                first = [k for k in todo if k not in later]
                if first and todo[0] in later:
                    log(f"로봇 A: OK 버퍼를 로봇 B 가 잡고 있어 (슬롯 0 꽂는 중) 기다리지 않고 {', '.join(line.unit_result(k)['disposition'] for k in first)} 부터 한다")
                todo = first + later
            for i in todo:
                result = line.unit_result(i)
                why = {}

                def tray_ok(tray, slot, why=why):
                    ok, reason = amr_tray_ready(stage, tray, slot)
                    if not ok:
                        why[tray.split("/")[-1]] = reason
                    return ok

                seat = book.free_seat(result["disposition"], tray_ok)
                if seat is not None:
                    chosen = (i, result, seat)
                    break
                if i not in waiting_said:
                    waiting_said.add(i)
                    ev("unit_deferred", robot="A", board_id=result["board_id"], reason=(", ".join(f"{k} {v}" for k, v in why.items()) or "빈 포켓 없음"))
                    log(f"로봇 A: 유닛 {result['board_id']} ({result['disposition']}) 는 놓을 자리가 준비되지 않아 둔다: "
                        + (", ".join(f"{k} {v}" for k, v in why.items()) or "빈 포켓 없음"))
            if chosen is None:
                st("wait", "놓을 자리 기다림", "08")
                yield from arm.wait(0.5)                          # 자리가 날 때까지 기다린다 (AMR 복귀, 로봇 B 가 버퍼를 비움)
                continue
            i, result, (tray, asset, slot, pocket) = chosen
            step_no = "06" if result["disposition"] == "OK" else "07"
            where = ("OK 버퍼" if slot is None else f"AMR {slot}") + f" p{pocket_index(book.frames, asset, pocket)}"
            st("busy", f"{result['disposition']} 를 집는 중", step_no, result["board_id"], where)
            prim = line.unit_prim(i)
            book.reserve(tray, pocket, result["board_id"])
            t0 = line.now
            pos, _ = pose_of(stage, prim)
            yield from go_above(arm, pos, Z_PICK_ABOVE)
            ok, reason = yield from arm.grab(stage, prim, board_top)
            if not ok:
                book.cancel(tray, pocket)
                log(f"로봇 A: 유닛 {result['board_id']} 집기 실패: {reason}")
                events.append(dict(kind="pick_failed", board_id=result["board_id"], reason=reason, sim_time=round(line.now, 2)))
                fails += 1
                if fails >= 3:
                    raise RuntimeError(f"유닛 {result['board_id']} 를 세 번 집지 못했다: {reason}")
                yield from arm.wait(1.0)
                continue
            if not line.mark_unit_picked(i):                      # 이미 집힌 유닛이면 (있어서는 안 된다) 내려놓지 않고 멈춘다
                raise RuntimeError(f"유닛 {result['board_id']} 를 두 번 집었다")
            ev("unit_picked", robot="A", board_id=result["board_id"])
            st("busy", f"{result['disposition']} 를 {'OK 버퍼' if slot is None else 'AMR'} 에 놓는 중", step_no, result["board_id"], where)
            zone = "ok_buffer" if slot is None else "amr_block"   # 공유 구역: 비어 있을 때만 들어간다 (유닛은 든 채로 기다린다)
            if zone == "ok_buffer" and not zones.acquire(zone, "A"):
                wait_xy = cfg.smt_world(smt.OK_BUFFER[0] + A_BUFFER_WAIT_DXY[0], smt.OK_BUFFER[1] + A_BUFFER_WAIT_DXY[1], 0.0)
                yield from carry(arm, prim, go_above(arm, np.array(wait_xy), Z_TABLE_ABOVE))     # 버퍼 북서쪽 테이블 위에서 기다린다
            yield from carry(arm, prim, zones.wait(zone, "A"))
            ok, text, err, yaw_err = yield from place_unit(arm, stage, book, prim, tray, asset, slot, pocket)
            yield from go_above(arm, park, Z_PICK_ABOVE)          # 구역 밖으로 나온 뒤에 자리를 내준다
            zones.release(zone, "A")
            book.fill(tray, pocket, result["board_id"], prim)
            if ok:
                ev("unit_placed", robot="A", board_id=result["board_id"], disposition=result["disposition"], dest="ok_buffer" if slot is None else "amr",
                   slot=slot, pocket=pocket_index(book.frames, asset, pocket))
            else:
                ev("place_failed", robot="A", board_id=result["board_id"], reason=text)
            events.append(dict(kind="placed", board_id=result["board_id"], disposition=result["disposition"], board=result["board"],
                               tray=tray, pocket=pocket, prim=prim, ok=bool(ok), offset_mm=[round(float(v) * 1000, 3) for v in err],
                               yaw_err_deg=round(float(yaw_err), 2), sim_time=round(line.now, 2), seconds=round(line.now - t0, 2)))
            log(f"로봇 A: 유닛 {result['board_id']} ({result['disposition']}) -> {tray.split('/')[-1]} {pocket}: "
                f"{'성공' if ok else '실패'}, {text}, {line.now - t0:.1f} 초")

        # 09 빈 프레임 -> 스크랩함
        frame = line.frame_prim()
        t0 = line.now
        st("busy", "빈 프레임을 스크랩함에 버리는 중", "09")
        line.release_frame()                                      # 입구 클램프를 내려 프레임을 푼다
        pos, _ = pose_of(stage, frame)
        yield from go_above(arm, pos, Z_PICK_ABOVE)
        while not line.frame_released():
            yield
        ok, reason = yield from arm.grab(stage, frame, 0.0)       # 프레임 원점 = 윗면 한가운데 (가운데 살 위)
        if not ok:
            log(f"로봇 A: 프레임 집기 실패: {reason}")
            events.append(dict(kind="frame_failed", panel_id=panel_id, reason=reason, sim_time=round(line.now, 2)))
            raise RuntimeError(f"프레임을 집지 못했다: {reason}")
        line.mark_frame_removed()                                 # 픽업 스테이션을 비운다 (리프트 하강 -> 다음 패널)
        yield from carry(arm, frame, go_above(arm, scrap, Z_SCRAP_ABOVE, back=True))   # 팔을 넘겨 스크랩함 위로
        yield from carry(arm, frame, arm.move_linear(np.array([scrap[0], scrap[1], Z_SCRAP_DROP])))
        yield from arm.wait(0.2)
        arm.suction(False)
        yield from arm.wait(1.0)
        fpos, _ = pose_of(stage, frame)
        size = smt_d.SCRAP_BIN
        inside = (abs(fpos[0] - scrap[0]) < size[0] * MM / 2 and abs(fpos[1] - scrap[1]) < size[1] * MM / 2
                  and fpos[2] < scrap[2] + size[2] * MM)
        frames_done += 1
        status["scrap_count"] = frames_done
        ev("frame_scrapped", robot="A", panel_id=panel_id, ng_units=line.scrap_units())   # ng_units: 프레임에 붙인 채 버린 NG 유닛 (2026-12-02, v2 에는 없는 칸)
        events.append(dict(kind="frame", panel_id=panel_id, prim=frame, ok=bool(inside), sim_time=round(line.now, 2),
                           position=[round(float(v), 4) for v in fpos], seconds=round(line.now - t0, 2)))
        log(f"로봇 A: 패널 {panel_id} 프레임 -> 스크랩함: {'성공' if inside else '실패'} "
            f"(스크랩함 가운데에서 x {(fpos[0] - scrap[0]) * 1000:+.0f} y {(fpos[1] - scrap[1]) * 1000:+.0f} mm, 높이 {fpos[2]:.3f} m), {line.now - t0:.1f} 초")
        yield from arm.move_linear(np.array([scrap[0], scrap[1], Z_SCRAP_ABOVE]))
        yield from go_above(arm, park, Z_PICK_ABOVE)              # 대기 자세(테이블 위)로 가지 않는다: 로봇 B 가 OK 버퍼를 쓴다
        events.append(dict(kind="panel_done", panel_id=panel_id, sim_time=round(line.now, 2)))
        st("idle", "패널 기다림")


# ============================================================
# 로봇 B: M0609 + RG2 + Pico 전용 핑거팁. 시나리오 10 ~ 13
#   10  조립할 Tripler 를 고른다 (네스트 트레이의 핀에 꽂혀 있다. 옮기지 않는다). 자리와 방향이 허용치 안인지 본다
#   11  OK 버퍼에서 Pico W 를 한 장씩 집어 슬롯 0, 1 에 꽂는다
#   12  슬롯 2 에 꽂는다. 슬롯마다 정렬과 깊이가 허용치 안일 때만 체결(FixedJoint)로 기록한다. OK 가 모자라면 기다린다
#   13  세 슬롯이 모두 체결됐으면 가운데 Pico 를 잡아 조립체를 AMR 의 완제품 트레이에 놓는다
# 그리퍼는 보이기만 한다 (충돌 없음, 핑거가 움직이지 않는다). 잡기 = 죠 사이에 보드가 허용 범위로 들어와 있을 때 link_6 과 보드 사이에 FixedJoint
#   (docs/smt_reference/robot_b_gripper_note.md 6, 7 절의 값과 순서를 따른다)
# 팔이 다니는 범위: 몸통 0 (동쪽, 대기) ~ -184 deg (서쪽의 테이블). 시계 방향으로만 돈다: 어깨 하우징이 북 -> 동 -> 남쪽을 지나 가운데 테이블에 닿지 않는다
#   일이 없으면 동쪽의 대기 자리로 물러난다 (가운데 테이블 밖. 로봇 A 와 떨어진다)
# ============================================================
grip = cfg.grip
B_Z_TABLE = 0.93                # 테이블 위를 지나는 높이 (죠 끝). 꽂힌 Pico 윗면 0.875 위 5 cm
B_Z_AMR_LOW = 0.70              # AMR 트레이 위에서 옆으로 움직이는 높이 (2026-12-03: 0.62 -> 0.70, 작업 높이 +130 mm)
# 로봇 B 가 할 일이 없을 때 기다리는 자리: 네스트 트레이 위 (B_Z_TABLE). 2026-12-02 밤: 예전엔 기다릴 때마다 동쪽 대기 자세(관절 원점)로 갔다가
#   다시 테이블로 와서 시간을 썼다. 네스트는 B 가 늘 일하는 자리이고 OK 버퍼에서 0.25 m 동쪽이라 로봇 A 의 길(버퍼, AMR 블록)을 막지 않는다
B_READY_DXY = (0.0, 0.0)        # 네스트 트레이 가운데 기준 (mm)
B_READY_NEAR = 0.15             # 이 안이면 그 자리에서 그대로 기다린다 (m)
B_R_HIGH_MAX = 0.54             # B_Z_TABLE 높이에서 닿는 수평 거리 (계산값 0.586 에서 여유)
B_R_VIA = 0.48                  # 먼 자리로 갈 때 먼저 내려가는 자리의 수평 거리
APPROACH_HEIGHT = 0.030         # 집기 / 놓기 전에 서는 높이 (물체 위)
JAW_TIP_BELOW_ORIGIN = (grip.PICO_PIN_TOP - grip.PICO_T / 2.0 - grip.JAW_DROP) * MM   # 턱이 핀 끝에 닿았을 때 죠 끝 - 유닛 원점 = -2.02 mm
GRIP_STANDOFF = 0.0003          # 턱이 핀 끝에 닿기 전에 멈추는 거리
GRIP_TOL_CLOSE = (grip.OPEN_WIDTH_WIDE - grip.GRIP_WIDTH_PICO) / 2.0 * MM + 0.0003    # 닫는 방향으로 보드가 벗어나도 되는 거리 (벌린 폭 안)
GRIP_TOL_ALONG, GRIP_TOL_Z, GRIP_TOL_YAW = 0.003, 0.0008, 3.0
INSERT_DEPTH = 0.006            # 핀이 소켓에 들어가는 깊이
PRE_INSERT_HEIGHT = 0.020       # 슬롯 위에서 정렬을 보는 높이 (핀 끝이 소켓 윗면 위)
ENGAGE_GAP, ENGAGE_DEPTH = 0.001, 0.002       # 물림: 핀 끝이 소켓 위 1 mm 에서 2 mm 를 천천히
ENGAGE_SPEED, PRESS_SPEED = 0.006, 0.010
SEAT_TOL_XY, SEAT_TOL_YAW, SEAT_TOL_Z, SEAT_TOL_TILT = 0.0003, 0.5, 0.0002, 1.0   # 체결로 인정하는 범위 (m, deg, m, deg)
TRIPLER_TOL_XY, TRIPLER_TOL_YAW, TRIPLER_TOL_Z = 0.0002, 0.3, 0.0002               # 10: Tripler 가 네스트 트레이에 제대로 놓였는가
SLOT_ORDER = (2, 1, 0)          # 꽂는 순서. 2026-12-02: 0 -> 1 -> 2 에서 바꿨다. 슬롯 0 은 OK 버퍼 바로 옆이라 꽂는 동안 버퍼를 잡는다 -> 마지막에 꽂아
                                #   그 전 두 장을 꽂는 동안 로봇 A 가 버퍼를 쓰게 한다. 둘째 / 셋째 장의 핑거가 이웃 보드 옆 4.4 mm 틈에 들어가는 것은 대칭이라 같다 (확인은 시험으로)
ASSEMBLY_START_MIN_OK = 3       # 새 조립을 시작하는 데 필요한 OK 보드 수 (OK 버퍼 + 픽업 스테이션에 남은 것)
LIFT_OFF_PINS, LIFT_OFF_SPEED = 0.005, 0.020  # 완성품을 네스트 트레이의 핀에서 빼는 높이와 속도
PRODUCT_RELEASE_GAP = 0.0005    # 완제품 트레이 자리 위 이만큼에서 놓는다
PRODUCT_COLS = ("c2", "c3")      # (v3) 완제품을 놓는 AMR 열의 순서
PRODUCT_SLOTS = [s for s, r, c, k, x, y in smt.amr_slots() if k == "product_tray"]   # v4: 완제품 자리 = AMR 2 의 4 자리 (r1c0 ~ r1c3)


class GripperArm(Arm):
    """로봇 B: M0609 + RG2 + 전용 핑거팁. 도구 끝 = 죠 끝, 닫는 방향 = 도구의 y 축"""

    def __init__(self, prim_path, name="robot_b"):
        super().__init__(prim_path, name, cfg.ROBOT_B_URDF, cfg.ROBOT_B_DESCRIPTION, "grip_tcp", prim_path + "/link_6/grip_tcp",
                         cfg.HOME_DEG_OF[prim_path], wrist_flip=False, j1_center=np.radians(getattr(cfg, "ROBOT_B_J1_CENTER_DEG", -145.0)))
        self.link6 = prim_path + "/link_6"
        self.stage = omni.usd.get_context().get_stage()
        self.held, self.joint_path, self.joint_count = None, None, 0
        self.width = grip.OPEN_WIDTH_WIDE                         # 죠 사이 폭 (mm). 모델은 움직이지 않고 값만 바뀐다
        closing = self.home_rot[:, 1]                             # 대기 자세에서 닫는 방향 (월드)
        # 보드의 긴 변이 월드 y 이므로 닫는 방향을 월드 x 에 맞춘다: 도구를 수직축으로 이만큼 돌린 방향이 일하는 방향이다
        self.yaw_work = half_turn(-np.degrees(np.arctan2(closing[1], closing[0])))
        if abs(self.yaw_work) > 90.0:
            self.yaw_work = half_turn(self.yaw_work + 180.0)

    def gripped(self):
        return [self.held] if self.held else []

    def grip_status(self):
        return f"{'잡음' if self.held else '놓음'} (폭 {self.width:.1f} mm)"

    def closing_axis(self):
        """지금 닫는 방향 (월드, 수평 단위 벡터)"""
        a = np.radians(self.tool_yaw)
        c = self.home_rot[:, 1]
        return np.array([np.cos(a) * c[0] - np.sin(a) * c[1], np.sin(a) * c[0] + np.cos(a) * c[1], 0.0])

    def open(self, width):
        self.width = float(width)

    def grasp(self, prim_path):
        """죠를 닫아 보드를 잡는다. 보드가 죠 사이 허용 범위에 있을 때만 잡힌다. 결과: (성공, 까닭)

        잡히면 보드는 죠의 한가운데로 모이고 죠와 나란해진다 (평행 그리퍼가 닫으면서 하는 일). 높이와 죠 길이 방향 위치는 그대로다
        """
        pos, yaw = pose_of(self.stage, prim_path)
        tcp = self.tcp_position()
        axis = self.closing_axis()
        along = np.array([-axis[1], axis[0], 0.0])
        d = pos - tcp
        off_close, off_along = float(d @ axis), float(d @ along)
        off_z = float(tcp[2] - (pos[2] + JAW_TIP_BELOW_ORIGIN))    # 죠 끝이 잡는 높이에서 얼마나 위인가
        jaw_yaw = np.degrees(np.arctan2(along[1], along[0]))        # 죠가 놓인 방향 = 보드 긴 변이 놓여야 할 방향
        off_yaw = half_turn(yaw + 90.0 - jaw_yaw)
        if abs(off_yaw) > 90.0:
            off_yaw = half_turn(off_yaw + 180.0)
        if abs(off_close) > GRIP_TOL_CLOSE or abs(off_along) > GRIP_TOL_ALONG or not (-0.0003 <= off_z <= GRIP_TOL_Z) or abs(off_yaw) > GRIP_TOL_YAW:
            return False, (f"보드가 죠 사이에 없다: 닫는 방향 {off_close * 1000:+.2f} mm (허용 {GRIP_TOL_CLOSE * 1000:.2f}), 죠 길이 방향 {off_along * 1000:+.2f} mm, "
                           f"높이 {off_z * 1000:+.2f} mm, 방향 {off_yaw:+.1f} deg")
        self.width = grip.GRIP_WIDTH_PICO
        want_pos = pos - axis * off_close                         # 죠 한가운데로
        want = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw - off_yaw)) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(*[float(v) for v in want_pos]))
        self.joint_count += 1
        self.joint_path = f"{cfg.SMT_PRIM}_Joints/{self.name}_grip_{self.joint_count}"
        make_fixed_joint(self.stage, self.joint_path, self.link6, prim_path, want * world_matrix(self.stage, self.link6).GetInverse())
        self.held = prim_path
        return True, f"닫는 방향 {off_close * 1000:+.2f} mm, 방향 {off_yaw:+.2f} deg 를 죠에 맞췄다"

    def release(self, width=None):
        """죠를 연다 (잡은 것을 놓는다)"""
        if self.joint_path:
            self.stage.RemovePrim(self.joint_path)
        self.held, self.joint_path = None, None
        self.width = float(width if width is not None else grip.OPEN_WIDTH_WIDE)


def make_fixed_joint(stage, path, body0, body1, rel, local1=None):
    """body1 을 body0 좌표의 rel 자세 (Gf.Matrix4d) 로 고정한다. local1: body1 쪽 기준 자리 (기본 원점)"""
    joint = UsdPhysics.FixedJoint.Define(stage, path)
    joint.CreateBody0Rel().SetTargets([Sdf.Path(body0)])
    joint.CreateBody1Rel().SetTargets([Sdf.Path(body1)])
    rot = rel.GetOrthonormalized().ExtractRotationQuat()
    joint.CreateLocalPos0Attr(Gf.Vec3f(rel.ExtractTranslation()))
    joint.CreateLocalRot0Attr(Gf.Quatf(float(rot.GetReal()), Gf.Vec3f(rot.GetImaginary())))
    joint.CreateLocalPos1Attr(Gf.Vec3f(*(local1 or (0, 0, 0))))
    joint.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    joint.CreateExcludeFromArticulationAttr(True)
    joint.CreateJointEnabledAttr(True)
    return joint


def tilt_of(stage, path):
    """prim 의 z 축이 수직에서 기운 각도 (deg)"""
    r = world_matrix(stage, path).ExtractRotationMatrix()
    return float(np.degrees(np.arccos(max(-1.0, min(1.0, r[2][2])))))


def b_move(arm, target, yaw=None, slow=False):
    """로봇 B 의 이동: 가까우면 직선, 멀면 관절 이동 (가는 동안 죠 끝이 출발 / 도착 높이보다 3 cm 넘게 내려가지 않는지 확인한다)"""
    target = np.array(target, dtype=float)
    if np.linalg.norm(target - arm.tcp_cmd) < 0.25 and arm.tcp_cmd[2] > 0.5:
        yield from arm.move_linear(target, SLOW_SPEED if slow else LINEAR_SPEED, yaw=yaw)
    else:
        yield from arm.move_joint(target, yaw=yaw, min_z=min(target[2], arm.tcp_cmd[2]) - 0.03)


def settle_on(arm, stage, prim_path, tries=4):
    """잡기 직전: 죠 끝을 보드의 잡는 자리 (보드 한가운데, 턱이 핀 끝 위 GRIP_STANDOFF) 에 실제 위치로 맞춘다.
    팔은 명령한 자리에서 1 mm 쯤 어긋나 있고 (자세마다 다르다) 잡는 높이의 허용 범위는 1 mm 다"""
    t = 0.0
    while t < 0.8 and np.linalg.norm(arm.tcp_cmd - arm.tcp_position()) > 0.0015:   # 4 차: 먼저 팔이 명령 자리에 올 때까지 (빨라진 뒤 덜 온 채 보정해 125 mm 를 미세 이동하려 했다)
        t += PHYSICS_DT
        yield
    for _ in range(tries):
        yield from arm.wait(0.06)
        pos = pose_of(stage, prim_path)[0]
        want = np.array([pos[0], pos[1], pos[2] + JAW_TIP_BELOW_ORIGIN + GRIP_STANDOFF])
        miss = want - arm.tcp_position()
        if np.linalg.norm(miss) < 0.00008:
            break
        yield from arm.nudge(miss)


def align_over(arm, stage, prim_path, want_xy, tol, tries=8):
    """잡은 물체(prim_path)의 원점을 want_xy (함수: 지금의 목표 xy 를 돌려준다) 위에 맞춘다. 남은 오차 (m) 를 돌려준다"""
    miss = np.zeros(2)
    for _ in range(tries):
        yield from carry(arm, arm.held, arm.wait(0.2))
        here, want = pose_of(stage, prim_path)[0], want_xy()
        miss = here[:2] - want
        if np.hypot(*miss) < tol:
            break
        if np.hypot(*miss) > 0.01:                                # 미세 맞춤으로 옮길 거리가 아니다 (무언가 잘못됐다)
            raise RuntimeError(f"맞출 자리가 너무 멀다: 잡은 것 {np.round(here, 4).tolist()}, 맞출 자리 {np.round(want, 4).tolist()}, "
                               f"컵 {np.round(arm.tcp_position(), 4).tolist()}, 명령 컵 {np.round(arm.tcp_cmd, 4).tolist()}")
        yield from carry(arm, arm.held, arm.nudge([-miss[0], -miss[1], 0.0]))
    return miss


def robot_b_task(arm, book, log, events, zones, status, ok_incoming=lambda: 0, products=None, emit=None, made_start=0):
    """로봇 B 가 10 ~ 13 을 되풀이한다. events: 결과 (dict) 를 받는 리스트, status["waiting"]: 할 일이 없어 기다리는 까닭 (없으면 None)
    ok_incoming(): 픽업 스테이션에 아직 남아 있는 OK 유닛 수. 새 조립은 보드 세 장이 확보됐을 때만 시작한다 (ASSEMBLY_START_MIN_OK)"""
    stage = book.stage
    frames = book.frames
    buffer_tray = f"{cfg.SMT_PRIM}/ok_buffer"
    # 네스트 자리 -> 거기 꽂힌 Tripler (prim 이름). 처음 2 장은 씬에 있고, 가상 작업자가 보충하면 smt_zone.supply_triplers 가 바꾼다 (v3)
    nest_slots = status.setdefault("nest_slots", {})
    tripler_pocket = status.setdefault("tripler_pocket", {})
    for key, spec in sorted(smt.DEMO_OBJECTS.items()):
        if spec[0] == "tripler":
            nest_slots.setdefault(int(spec[2].split("_")[-1]), key)
            tripler_pocket.setdefault(key, spec[2])
    nest = f"{cfg.SMT_PRIM}/tripler_nest_tray"
    assemblies = {key: dict(assembly_id=None, n=None, slots={}, seat={}, state="empty") for key in nest_slots.values()}
    status["assemblies"] = assemblies                             # ROS 연결 층이 네스트 상태를 여기서 읽는다

    def nest_of(key):
        return next(i for i, k in nest_slots.items() if k == key)

    def ev(kind, **data):
        if emit:
            emit("robot", kind, **data)

    def st(state, task="", step=None, item=None, target=None):
        status.update(state=state, task=task, step=step, item=item, target=target)

    st("idle", "OK 보드 기다림")
    products = products if products is not None else {}           # (AMR 슬롯, 포켓) -> assembly_id. AMR 스테이션(smt_amr)과 같이 본다
    made = made_start                                             # 조립체 번호 (AMR 을 미리 채웠으면 그다음부터)
    yaw0 = arm.yaw_work
    log(f"로봇 B: 일하는 방향 = 도구를 {yaw0:+.1f} deg 돌린 방향 (닫는 방향이 월드 x), 대기 자리 {np.round(arm.tcp_cmd, 3)}")

    def slot_target(tripler, k):
        """Tripler 의 슬롯 k 에 다 꽂힌 Pico 원점의 월드 (위치, yaw)"""
        m = world_matrix(stage, f"{cfg.SMT_PRIM}/{tripler}")
        p = m.Transform(Gf.Vec3d(*[v * MM for v in frames["tripler"]["slots"][f"slot_{k}"]["pico_origin"]]))
        r = m.ExtractRotationMatrix()
        return np.array([p[0], p[1], p[2]]), float(np.degrees(np.arctan2(r[0][1], r[0][0])))

    ready_pos = np.array(cfg.smt_world(smt.NEST_TRAY[0] + B_READY_DXY[0], smt.NEST_TRAY[1] + B_READY_DXY[1], 0.0))   # (아래의 ready = OK 버퍼 목록과 이름이 겹치지 않게)
    ready_pos[2] = B_Z_TABLE

    def go_ready():
        """네스트 트레이 위 기다리는 자리로 (이미 가까우면 높이만 맞춘다). 관절 원점(동쪽 대기 자세)으로는 가지 않는다"""
        if arm.tcp_cmd[2] < B_Z_TABLE - 1e-3:
            yield from arm.move_linear(np.array([arm.tcp_cmd[0], arm.tcp_cmd[1], B_Z_TABLE]))
        if np.hypot(*(arm.tcp_cmd[:2] - ready_pos[:2])) > B_READY_NEAR:
            yield from b_move(arm, ready_pos, yaw=yaw0)

    def wait_for(reason):
        """기다린다 (제너레이터). 처음 기다리기 시작할 때 네스트 트레이 위로 (이미 그 근처면 그 자리에서)"""
        if status.get("waiting") != reason:
            status["waiting"] = reason
            log(f"로봇 B: 기다림 - {reason}")
        st("wait", reason, status.get("step"))
        yield from go_ready()
        yield

    while True:
        # ---------- 10: 조립할 Tripler (빈 슬롯이 있는 것, 네스트 자리 번호가 작은 것부터)
        triplers = [nest_slots[i] for i in sorted(nest_slots)]
        for key in triplers:
            assemblies.setdefault(key, dict(assembly_id=None, n=None, slots={}, seat={}, state="empty"))
        tripler = next((k for k in triplers if assemblies[k]["state"] in ("empty", "building", "done")), None)
        if tripler is None:
            yield from wait_for("조립할 Tripler 가 없다 (네스트 트레이를 다 썼다)")
            continue
        asm = assemblies[tripler]
        tripler_prim = f"{cfg.SMT_PRIM}/{tripler}"
        if asm["state"] == "empty":
            have = len(book.filled(buffer_tray)) + int(ok_incoming())
            if have < ASSEMBLY_START_MIN_OK:                      # 한두 장만 꽂힌 조립체를 만들지 않는다 (남는 OK 는 버퍼에 둔다)
                yield from wait_for(f"새 조립을 시작할 OK 보드가 모자란다 ({have} / {ASSEMBLY_START_MIN_OK} 장)")
                continue
            pocket = tripler_pocket[tripler]
            m = world_matrix(stage, nest)
            want = m.Transform(Gf.Vec3d(*[v * MM for v in frames["tripler_nest_tray"]["tripler_seats"][pocket]]))
            pos, yaw = pose_of(stage, tripler_prim)
            err = pos - np.array([want[0], want[1], want[2]])
            lock = stage.GetPrimAtPath(f"{cfg.SMT_PRIM}_Joints/{tripler}_lock")
            seated = np.hypot(err[0], err[1]) <= TRIPLER_TOL_XY and abs(err[2]) <= TRIPLER_TOL_Z and abs(half_turn(yaw)) <= TRIPLER_TOL_YAW
            events.append(dict(kind="tripler_check", tripler=tripler, ok=bool(seated), offset_mm=[round(float(v) * 1000, 3) for v in err], yaw_deg=round(yaw, 3)))
            if not seated or not lock:
                asm["state"] = "rejected"
                log(f"로봇 B: {tripler} 는 조립하지 않는다 (자리에서 x {err[0] * 1000:+.2f} y {err[1] * 1000:+.2f} z {err[2] * 1000:+.2f} mm, {yaw:+.2f} deg, 고정 {'있음' if lock else '없음'})")
                continue
            lock.GetAttribute("physics:jointEnabled").Set(True)   # 네스트 트레이에 고정 (완성품을 들기 직전에 푼다)
            made += 1
            asm.update(assembly_id=f"ASSY-{made:03d}", n=made, state="building")
            ev("tripler_fixed", robot="B", nest=nest_of(tripler), assembly_id=made)
            log(f"로봇 B: {tripler} 확인 (자리에서 {np.hypot(err[0], err[1]) * 1000:.2f} mm, {yaw:+.2f} deg) -> 조립체 {asm['assembly_id']} 시작")

        # ---------- 11, 12: 빈 슬롯에 Pico 를 꽂는다
        slot = next((k for k in SLOT_ORDER if k not in asm["slots"]), None)
        if slot is not None:
            ready = book.filled(buffer_tray)
            if not ready:
                yield from wait_for(f"OK 버퍼에 보드가 없다 ({asm['assembly_id']} 슬롯 {slot} 차례)")
                continue
            status["waiting"] = None
            pocket, board_id, unit = ready[0]
            pos, unit_yaw = pose_of(stage, unit)
            grasp_z = pos[2] + JAW_TIP_BELOW_ORIGIN + GRIP_STANDOFF
            arm.open(grip.OPEN_WIDTH_WIDE)
            # OK 버퍼가 로봇 A 차지면 동쪽 대기 자리에서 기다렸다가 비는 대로 들어간다 (기다린 시간은 Zones.wait 가 남긴다)
            #   2026-12-02: 버퍼 가까이에서 기다리게 했다가 두 팔이 48 mm 까지 붙어 대기 자리로 되돌렸다
            if not zones.acquire("ok_buffer", "B"):
                yield from wait_for("OK 버퍼에 로봇 A 가 있다")
                yield from zones.wait("ok_buffer", "B")
                status["waiting"] = None
            step_no = "11" if SLOT_ORDER.index(slot) < 2 else "12"   # 시나리오 11 = 첫째·둘째 장, 12 = 셋째 장
            st("busy", f"OK 버퍼에서 집는 중 (슬롯 {slot})", step_no, board_id, f"조립체 {asm['n']} 슬롯 {slot}")
            yield from b_move(arm, [pos[0], pos[1], B_Z_TABLE], yaw=yaw0 + unit_yaw)
            yield from arm.move_linear(np.array([pos[0], pos[1], grasp_z + 0.010]))
            yield from arm.move_linear(np.array([pos[0], pos[1], grasp_z]), speed=0.040)
            yield from arm.wait(0.1)
            yield from settle_on(arm, stage, unit)                # 팔의 위치 오차(1 mm 쯤)만큼 맞춘다
            ok, text = arm.grasp(unit)
            if not ok:
                events.append(dict(kind="grasp_failed", board_id=board_id, reason=text))   # 멈출 때는 구역을 내주지 않는다 (팔이 그 안에 서 있다)
                raise RuntimeError(f"OK 버퍼 {pocket} 의 {board_id} 를 잡지 못했다: {text}")
            yield from carry(arm, unit, arm.wait(0.1))
            yield from carry(arm, unit, arm.move_linear(np.array([arm.tcp_cmd[0], arm.tcp_cmd[1], B_Z_TABLE]), speed=0.20))
            book.take(buffer_tray, pocket)
            ev("board_taken", robot="B", board_id=board_id, pocket=pocket_index(frames, "ok_buffer", pocket))
            st("busy", f"슬롯 {slot} 에 꽂는 중", step_no, board_id, f"조립체 {asm['n']} 슬롯 {slot}")
            # 슬롯 위로. 슬롯 0 은 OK 버퍼 바로 옆(죠가 버퍼 쪽으로 6 cm 나온다)이라 꽂기를 마칠 때까지 버퍼를 내주지 않는다
            #   (2026-12-02 에 슬롯에서 바로 내주게 바꿨다가 두 팔이 48 mm 까지 붙어 되돌렸다)
            seat, tripler_yaw = slot_target(tripler, slot)
            off = arm.held_offset(stage, unit)
            above = np.array([seat[0] - off[0], seat[1] - off[1], seat[2] + INSERT_DEPTH + PRE_INSERT_HEIGHT - off[2]])
            yield from carry(arm, unit, b_move(arm, [above[0], above[1], B_Z_TABLE]))
            if slot != 0:
                zones.release("ok_buffer", "B")
            else:
                zones.long_hold["ok_buffer"] = True               # 슬롯 0 을 꽂는 동안 버퍼를 잡는다 (보통 4 초쯤): 로봇 A 는 NG / REPAIR 부터 한다
            turn = half_turn(tripler_yaw - pose_of(stage, unit)[1])
            yield from carry(arm, unit, arm.move_linear(above, yaw=arm.tool_yaw + turn))
            # 정렬: 슬롯 기준 xy, 방향, 기울기
            arm.delicate = True                                   # 정렬 ~ 꽂기 ~ 놓고 올라올 때까지 (거리 감시가 세우지 않는다)
            miss = yield from align_over(arm, stage, unit, lambda: slot_target(tripler, slot)[0][:2], FINE_TOL)
            yaw_err = half_turn(pose_of(stage, unit)[1] - slot_target(tripler, slot)[1])
            tilt = tilt_of(stage, unit)
            if np.hypot(*miss) > SEAT_TOL_XY or abs(yaw_err) > SEAT_TOL_YAW or tilt > SEAT_TOL_TILT:
                raise RuntimeError(f"{board_id} 를 슬롯 {slot} 위에 맞추지 못했다: xy {np.hypot(*miss) * 1000:.2f} mm, 방향 {yaw_err:+.2f} deg, 기울기 {tilt:.2f} deg")
            # 내려가서 (핀 끝이 소켓 위 1 mm) 한 번 더 맞추고, 물림 2 mm, 누름 4 mm
            down = pose_of(stage, unit)[0][2] - (slot_target(tripler, slot)[0][2] + INSERT_DEPTH + ENGAGE_GAP)
            yield from carry(arm, unit, arm.move_linear(arm.tcp_cmd - np.array([0.0, 0.0, down]), speed=0.040))
            miss = yield from align_over(arm, stage, unit, lambda: slot_target(tripler, slot)[0][:2], FINE_TOL)
            yield from carry(arm, unit, arm.nudge([0.0, 0.0, -ENGAGE_DEPTH], seconds=ENGAGE_DEPTH / ENGAGE_SPEED))
            rest = pose_of(stage, unit)[0][2] - slot_target(tripler, slot)[0][2]
            yield from carry(arm, unit, arm.nudge([0.0, 0.0, -rest], seconds=max(0.2, rest / PRESS_SPEED)))
            yield from carry(arm, unit, arm.wait(0.1))
            # 체결 판정 (assy.try_seat): 허용치 안일 때만 Tripler 와 Pico 를 묶는다
            seat, tripler_yaw = slot_target(tripler, slot)
            pos, unit_yaw = pose_of(stage, unit)
            err, yaw_err, tilt = pos - seat, half_turn(unit_yaw - tripler_yaw), tilt_of(stage, unit)
            seated = np.hypot(err[0], err[1]) <= SEAT_TOL_XY and abs(err[2]) <= SEAT_TOL_Z and abs(yaw_err) <= SEAT_TOL_YAW and tilt <= SEAT_TOL_TILT
            record = dict(kind="seat", assembly_id=asm["assembly_id"], tripler=tripler, slot=slot, board_id=board_id, ok=bool(seated),
                          offset_mm=[round(float(v) * 1000, 3) for v in err], yaw_err_deg=round(float(yaw_err), 3), tilt_deg=round(tilt, 3), from_pocket=pocket)
            events.append(record)
            ev("insert_attempt", robot="B", assembly_id=asm["n"], slot=slot, board_id=board_id, ok=bool(seated),
               err_xy_mm=round(float(np.hypot(err[0], err[1])) * 1000, 3), err_deg=round(abs(float(yaw_err)), 3), attempt=1,
               depth_mm=round((INSERT_DEPTH - float(err[2])) * 1000, 2))
            if not seated:
                raise RuntimeError(f"{board_id} 가 슬롯 {slot} 에 체결되지 않았다: x {err[0] * 1000:+.2f} y {err[1] * 1000:+.2f} z {err[2] * 1000:+.2f} mm, 방향 {yaw_err:+.2f} deg, 기울기 {tilt:.2f} deg")
            local = [v * MM for v in frames["tripler"]["slots"][f"slot_{slot}"]["pico_origin"]]
            make_fixed_joint(stage, f"{cfg.SMT_PRIM}_Joints/{asm['assembly_id'].replace('-', '_')}_slot{slot}", tripler_prim, unit,
                             Gf.Matrix4d().SetTranslate(Gf.Vec3d(*local)))        # 설계 자리로 묶는다 (남은 오차가 0 이 된다)
            arm.release(grip.OPEN_WIDTH_TIGHT)                                    # 같은 스텝에 그리퍼 쪽 조인트를 지운다 (둘이 함께 있으면 튄다)
            asm["slots"][slot], asm["seat"][slot] = board_id, record
            asm.setdefault("units", {})[slot] = unit
            log(f"로봇 B: {board_id} -> {asm['assembly_id']} 슬롯 {slot} 체결 (x {err[0] * 1000:+.2f} y {err[1] * 1000:+.2f} z {err[2] * 1000:+.2f} mm, 방향 {yaw_err:+.2f} deg)")
            yield from arm.wait(0.1)
            yield from arm.move_linear(np.array([arm.tcp_cmd[0], arm.tcp_cmd[1], B_Z_TABLE]), speed=0.20)   # 옆으로 움직이지 않고 곧게 올라간다
            arm.delicate = False
            zones.long_hold.pop("ok_buffer", None)
            zones.release("ok_buffer", "B")
            if len(asm["slots"]) == len(SLOT_ORDER):              # 세 슬롯이 모두 체결됐다
                asm["state"] = "done"
                ev("assembly_done", assembly_id=asm["n"], nest=nest_of(tripler), boards=[asm["slots"][k] for k in sorted(SLOT_ORDER)], result="pass")   # 슬롯 0, 1, 2 순
            continue

        # ---------- 13: 세 슬롯이 모두 체결됐다 -> AMR 완제품 트레이
        target = None
        for amr_slot in PRODUCT_SLOTS:
            tray = amr_tray_path(amr_slot)
            ok, why = amr_tray_ready(stage, tray, amr_slot)
            free = [pk for pk in sorted(frames["product_tray"]["tripler_seats"]) if (amr_slot, pk) not in products]
            if ok and free:
                target = (amr_slot, tray, free[0])
                break
        if target is None:
            yield from wait_for(f"{asm['assembly_id']} 를 놓을 AMR 완제품 자리가 없다 (AMR 없음 / 잠금 풀림 / 가득 참)")
            continue
        if not zones.acquire("amr_block", "B"):
            yield from wait_for("AMR 트레이 블록에 로봇 A 가 있다")
            continue
        status["waiting"] = None
        amr_slot, tray, pocket = target
        st("busy", "완성품을 AMR 에 놓는 중", "13", None, f"AMR {amr_slot} p{pocket_index(frames, 'product_tray', pocket)}")
        mid = asm["units"][1]                                     # 가운데 Pico 의 양 변을 잡는다
        pos, unit_yaw = pose_of(stage, mid)
        grasp_z = pos[2] + JAW_TIP_BELOW_ORIGIN + GRIP_STANDOFF
        arm.open(grip.OPEN_WIDTH_TIGHT)
        yield from b_move(arm, [pos[0], pos[1], B_Z_TABLE], yaw=yaw0 + unit_yaw)
        yield from arm.move_linear(np.array([pos[0], pos[1], grasp_z + 0.010]))
        yield from arm.move_linear(np.array([pos[0], pos[1], grasp_z]), speed=0.040)
        yield from arm.wait(0.1)
        yield from settle_on(arm, stage, mid)
        stage.GetPrimAtPath(f"{cfg.SMT_PRIM}_Joints/{tripler}_lock").GetAttribute("physics:jointEnabled").Set(False)   # 네스트 트레이 고정을 푼다
        ok, text = arm.grasp(mid)
        if not ok:
            raise RuntimeError(f"{asm['assembly_id']} 의 가운데 Pico 를 잡지 못했다: {text}")
        yield from carry(arm, mid, arm.wait(0.1))
        yield from carry(arm, mid, arm.nudge([0.0, 0.0, LIFT_OFF_PINS], seconds=LIFT_OFF_PINS / LIFT_OFF_SPEED))   # 핀에서 뺀다
        yield from carry(arm, mid, arm.move_linear(np.array([arm.tcp_cmd[0], arm.tcp_cmd[1], B_Z_TABLE]), speed=0.15))
        m = world_matrix(stage, tray)
        seat = m.Transform(Gf.Vec3d(*[v * MM for v in frames["product_tray"]["tripler_seats"][pocket]]))
        seat = np.array([seat[0], seat[1], seat[2]])
        off = pose_of(stage, tripler_prim)[0] - arm.tcp_position()             # Tripler 원점 - 죠 끝
        goal = seat - off
        r = arm.radius(goal)
        via = arm.base[:2] + (goal[:2] - arm.base[:2]) * (1.0 if r <= B_R_HIGH_MAX else B_R_VIA / r)
        yield from carry(arm, mid, b_move(arm, [via[0], via[1], B_Z_TABLE]))   # 테이블 높이로 AMR 쪽까지 간 뒤 내려간다
        yield from carry(arm, mid, arm.move_linear(np.array([via[0], via[1], B_Z_AMR_LOW])))
        yield from carry(arm, mid, arm.move_linear(np.array([goal[0], goal[1], B_Z_AMR_LOW])))
        yield from carry(arm, mid, arm.move_linear(np.array([goal[0], goal[1], goal[2] + 0.020])))
        arm.delicate = True                                       # 완제품 트레이 포켓에 맞추고 놓는 동안
        yield from carry(arm, mid, arm.move_linear(np.array([goal[0], goal[1], goal[2] + 0.003]), speed=0.040))

        def product_xy():
            p = world_matrix(stage, tray).Transform(Gf.Vec3d(*[v * MM for v in frames["product_tray"]["tripler_seats"][pocket]]))
            return np.array([p[0], p[1]])

        miss = yield from align_over(arm, stage, tripler_prim, product_xy, 0.0001)
        down = pose_of(stage, tripler_prim)[0][2] - (seat[2] + PRODUCT_RELEASE_GAP)
        yield from carry(arm, mid, arm.nudge([0.0, 0.0, -down], seconds=max(0.3, down / 0.005)))
        yield from carry(arm, mid, arm.wait(0.1))
        arm.release(grip.OPEN_WIDTH_TIGHT)
        yield from arm.wait(0.3)
        yield from arm.move_linear(np.array([arm.tcp_cmd[0], arm.tcp_cmd[1], B_Z_AMR_LOW]), speed=0.20)
        arm.delicate = False
        pos, yaw = pose_of(stage, tripler_prim)
        p = world_matrix(stage, tray).Transform(Gf.Vec3d(*[v * MM for v in frames["product_tray"]["tripler_seats"][pocket]]))
        err = pos - np.array([p[0], p[1], p[2]])
        placed = abs(err[0]) < 0.001 and abs(err[1]) < 0.001 and abs(err[2]) < 0.001 and tilt_of(stage, tripler_prim) < 1.0
        products[(amr_slot, pocket)] = f"asm-{asm['n']}"            # 팀 약속의 완제품 item_id
        add_content(tray, tripler_prim)                           # 구역에서 트레이째 옮길 때 같이 묶는다 (v3)
        if placed:
            ev("assembly_placed", robot="B", assembly_id=asm["n"], slot=amr_slot, pocket=pocket_index(frames, "product_tray", pocket))
        asm["state"] = "shipped" if placed else "misplaced"
        events.append(dict(kind="product", assembly_id=asm["assembly_id"], tripler=tripler, ok=bool(placed), amr_slot=amr_slot, pocket=pocket,
                           boards={str(k): v for k, v in sorted(asm["slots"].items())}, offset_mm=[round(float(v) * 1000, 3) for v in err],
                           tilt_deg=round(tilt_of(stage, tripler_prim), 3), prim=tripler_prim, tray=tray,
                           units={str(k): v for k, v in sorted(asm["units"].items())}))
        log(f"로봇 B: 조립체 {asm['assembly_id']} (보드 {', '.join(asm['slots'][k] for k in sorted(asm['slots']))}) -> AMR {amr_slot} {pocket}: "
            f"{'성공' if placed else '실패'}, 자리에서 x {err[0] * 1000:+.2f} y {err[1] * 1000:+.2f} z {err[2] * 1000:+.2f} mm")
        yield from arm.move_linear(np.array([via[0], via[1], B_Z_AMR_LOW]))
        yield from arm.move_linear(np.array([via[0], via[1], B_Z_TABLE]))
        yield from go_ready()                                     # 네스트 트레이 위로 (AMR 위에서 물러난다. 다음 조립 자리)
        zones.release("amr_block", "B")


# ============================================================
# 두 팔 사이 간격 감시: 구역 잠금으로는 드러나지 않는 접근을 잡는다 (로봇 B 의 그리퍼는 충돌이 없어 부딪혀도 물리로는 안 드러난다)
#   팔을 어깨 - 팔꿈치 - 손목 - 플랜지 - 도구 끝을 잇는 선분들로 보고, 두 팔의 선분 사이 가장 가까운 거리에서 팔 굵기를 뺀다
# ============================================================
ARM_RADIUS = 0.07               # 선분에서 팔 겉면까지 (링크 반지름과 그리퍼 몸통의 대략). 어깨 하우징처럼 옆으로 나온 부분은 반영하지 못한다
ARM_CLEARANCE_MIN = 0.05        # 두 팔 겉면 사이가 이보다 가까워지면 두 로봇을 멈추고 기록한다 (비상 정지. 거리 감시가 놓쳤을 때의 마지막 안전장치)
# 거리 감시 (speed and separation monitoring, 2026-12-02): AMR 블록을 두 팔이 함께 쓰는 대신 두 팔 겉면 사이 거리로 속도를 정한다
SSM_SLOW_DIST = 0.1           # 이보다 가까우면 두 팔 모두 속도를 줄인다 (거리에 비례)
SSM_STOP_DIST = 0.08            # 이보다 가까우면 우선순위가 낮은 팔을 세운다 (우선 팔은 SSM_MIN_SCALE 로 계속 움직여 빠져나간다). 12-02 첫 시험 0.12 -> 0.08
SSM_MIN_SCALE = 0.30            # 우선 팔의 가장 낮은 속도 비율
SSM_HOLD_DIST = 0.065           # 이보다 가까우면 우선 팔도 선다 (우선 팔이 다른 팔 쪽으로 움직여 비상 정지 50 mm 까지 간 적이 있다, 2026-12-02)
SSM_DEADLOCK_S = 3.0            # 두 팔이 함께 이만큼 서 있으면 교착으로 보고 deadlock 을 켠다 (run_scene_v4 가 두 로봇을 멈춘다)


class SpeedSeparation:
    """두 팔 사이 거리 -> 팔마다 속도 비율 (0 ~ 1). 물리 한 스텝마다 update(gap, zones, dt, delicate)
    우선순위: 섬세한 단계(놓기, 정렬 / 꽂기)에 있는 팔 > AMR 블록에 먼저 들어간 팔 > OK 버퍼를 잡은 팔 > 로봇 B (완성품을 들고 있을 수 있다)
      우선 팔은 서지 않는다 (가까우면 SSM_MIN_SCALE 까지 감속). 다른 팔은 SSM_STOP_DIST 안이면 선다
    속도 비율은 작업(제너레이터)을 그만큼 덜 자주 진행시키는 것으로 쓴다 (0.5 = 두 스텝에 한 번). 0 이면 그 자리에서 선다
    log 를 주면 팔이 서고 다시 움직일 때 한 줄씩 남긴다"""

    def __init__(self, log=None, now=None):
        self.log, self.now = log, now
        self.scale = {"A": 1.0, "B": 1.0}
        self.stats = dict(slow_s={"A": 0.0, "B": 0.0}, stop_s={"A": 0.0, "B": 0.0}, min_gap=9.9, stops=0, stop_reasons={})
        self._stopped = {"A": False, "B": False}
        self._stop_t = {"A": 0.0, "B": 0.0}
        self._t = 0.0
        self._both_t = 0.0
        self.deadlock = None                                     # 교착이면 까닭 글

    def priority(self, zones, delicate=None):
        """(우선 팔, 까닭)"""
        delicate = delicate or {}
        busy = [w for w in ("A", "B") if delicate.get(w)]
        if len(busy) == 1:
            return busy[0], "섬세한 단계 (놓기 / 정렬 / 꽂기)"
        holders = zones.holders.get("amr_block", []) if hasattr(zones, "holders") else []
        if holders:
            return holders[0], "AMR 블록에 먼저 들어감"
        if zones.owner.get("ok_buffer") in ("A", "B"):
            return zones.owner["ok_buffer"], "OK 버퍼를 잡음"
        return "B", "기본 (로봇 B)"

    def update(self, gap, zones, dt, delicate=None):
        self._t += dt
        self.stats["min_gap"] = min(self.stats["min_gap"], gap)
        ramp = float(np.clip((gap - SSM_STOP_DIST) / (SSM_SLOW_DIST - SSM_STOP_DIST), 0.0, 1.0))
        first, why = self.priority(zones, delicate)
        for who in ("A", "B"):
            if gap < SSM_HOLD_DIST:
                s = 0.0                                          # 너무 가깝다: 우선 팔도 선다
            elif who == first:
                s = max(ramp, SSM_MIN_SCALE) if gap < SSM_SLOW_DIST else 1.0
            else:
                s = ramp if gap < SSM_SLOW_DIST else 1.0
            stopped = s <= 0.0
            t = self.now() if self.now else self._t
            if stopped and not self._stopped[who]:
                self.stats["stops"] += 1
                self.stats["stop_reasons"][why] = self.stats["stop_reasons"].get(why, 0) + 1
                self._stop_t[who] = t
                if self.log:
                    self.log(f"거리 감시: 로봇 {who} 정지 (두 팔 사이 {gap * 1000:.0f} mm, 우선 {first}: {why})")
            elif not stopped and self._stopped[who] and self.log:
                self.log(f"거리 감시: 로봇 {who} 다시 움직임 ({t - self._stop_t[who]:.1f} 초 섰음, 두 팔 사이 {gap * 1000:.0f} mm)")
            self._stopped[who] = stopped
            if s < 1.0:
                self.stats["slow_s"][who] += dt
            if stopped:
                self.stats["stop_s"][who] += dt
            self.scale[who] = s
        if self.scale["A"] <= 0.0 and self.scale["B"] <= 0.0:
            self._both_t += dt
            if self._both_t >= SSM_DEADLOCK_S and self.deadlock is None:
                self.deadlock = f"두 팔이 {SSM_HOLD_DIST * 1000:.0f} mm 안에서 {SSM_DEADLOCK_S:.0f} 초 동안 함께 섰다 (두 팔 사이 {gap * 1000:.0f} mm)"
        else:
            self._both_t = 0.0
        return self.scale


def _segment_distance(p1, q1, p2, q2):
    """두 선분 사이의 가장 가까운 거리"""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = float(d1 @ d1), float(d2 @ d2), float(d2 @ r)
    if a < 1e-12 and e < 1e-12:
        return float(np.linalg.norm(r))
    if a < 1e-12:
        s, u = 0.0, min(max(f / e, 0.0), 1.0)
    else:
        c = float(d1 @ r)
        if e < 1e-12:
            s, u = min(max(-c / a, 0.0), 1.0), 0.0
        else:
            b = float(d1 @ d2)
            den = a * e - b * b
            s = min(max((b * f - c * e) / den, 0.0), 1.0) if den > 1e-12 else 0.0
            u = (b * s + f) / e
            if u < 0.0:
                s, u = min(max(-c / a, 0.0), 1.0), 0.0
            elif u > 1.0:
                s, u = min(max((b - c) / a, 0.0), 1.0), 1.0
    return float(np.linalg.norm(p1 + d1 * s - (p2 + d2 * u)))


def arm_chain(stage, arm):
    """팔의 뼈대: 어깨, 팔꿈치, 손목, 플랜지, 도구 끝의 월드 위치"""
    pts = [pose_of(stage, f"{arm.prim_path}/{link}")[0] for link in ("link_2", "link_3", "link_4", "link_6")]
    return pts + [arm.tcp_position()]


def arms_clearance(stage, arm_a, arm_b):
    """두 팔 겉면 사이의 가장 가까운 거리 (m). 음수면 겹친 것"""
    a, b = arm_chain(stage, arm_a), arm_chain(stage, arm_b)
    return min(_segment_distance(a[i], a[i + 1], b[j], b[j + 1]) for i in range(len(a) - 1) for j in range(len(b) - 1)) - 2.0 * ARM_RADIUS


# ============================================================
# v4 3 차 (2026-12-03 밤, 1203 업데이트 10 번): 로봇 B 가 정상 트레이 (레인 동쪽 끝) 에서 Pico 를 집어
#   AMR 2 위 완제품 트레이에 놓인 조립판 (빈 Tripler) 에 바로 꽂는다. 조립체를 옮기지 않는다 (예전 13 번이 없다)
#   조립판: 씬을 만들 때 AMR 2 트레이 (와 조립 완료 구역의 빈 트레이) 포켓마다 Tripler 를 FixedJoint 로 고정해 둔다.
#   트레이 prim 의 customData "triplers" = {포켓: Tripler prim}. 구역에서 트레이를 바꾸면 새 트레이의 조립판을 쓴다
# ============================================================
B_Z_TRAVEL = 1.10               # 레인 위를 지나는 높이 (죠 끝). 레인 트레이 윗면 1.006
B_R_SAFE = 0.33                 # 1.10 높이에서 팔이 닿는 수평 거리 (계산 0.37) 안쪽
B_Z_AMR = 0.70                  # AMR 2 쪽을 지나는 높이 (죠 끝). 3 차 시험 후 AMR 2 작업 높이를 낮춰 (트레이 윗면 0.61, 조립체 윗면 약 0.63) 0.99 -> 0.70. 아래는 예전 설명: 1.10 에서는 팔이 0.37 m 까지만 닿아 AMR 2 끝 포켓 (0.48 ~ 0.52 m) 에 못 간다 (2026-12-03 밤 시험).
                                #   0.99 에서 약 0.53 m. 잡은 Pico 의 핀 끝 (죠 끝 아래 약 1 cm) 이 조립판 소켓 윗면 (약 0.96) 위 2 cm


def _perf_now():
    import smt_perf
    return smt_perf.NOW["f"]()


def _perf_mark(name, **data):
    import smt_perf
    smt_perf.mark(name, **data)


def triplers_of(stage, tray):
    prim = stage.GetPrimAtPath(tray)
    data = prim.GetCustomDataByKey("triplers") if prim else None
    return dict(data) if data else {}


def robot_b_task_v4(arm, book, lane, log, events, zones, status, products, emit=None, made_start=0):
    stage = book.stage
    frames = book.frames
    zone_key = cfg.AMR_UNITS["amr2"]["zone_key"]
    made = made_start
    yaw0 = arm.yaw_work
    builds = status.setdefault("builds", {})                      # Tripler prim -> {"n", "slots": {슬롯: 보드 ID}}
    log(f"로봇 B (v4): 정상 트레이 (레인 끝) -> AMR 2 조립판. 일하는 방향 {yaw0:+.1f} deg")

    def ev(kind, **data):
        if emit:
            emit("robot", kind, **data)

    def st(state, task=""):
        status.update(state=state, task=task)

    def slot_target(tripler, k):
        m = world_matrix(stage, tripler)
        p = m.Transform(Gf.Vec3d(*[v * MM for v in frames["tripler"]["slots"][f"slot_{k}"]["pico_origin"]]))
        r = m.ExtractRotationMatrix()
        return np.array([p[0], p[1], p[2]]), float(np.degrees(np.arctan2(r[0][1], r[0][0])))

    def next_target():
        """(AMR 슬롯, 포켓, Tripler prim, 슬롯 번호) : 조립 중인 것을 먼저, 그다음 빈 조립판 (r1c0 pocket_0 부터)"""
        for amr_slot in PRODUCT_SLOTS:
            tray = amr_tray_path(amr_slot)
            ok, _ = amr_tray_ready(stage, tray, amr_slot)
            if not ok:
                continue
            for pocket, tri in sorted(triplers_of(stage, tray).items()):
                if (amr_slot, pocket) in products:
                    continue
                b = builds.get(tri, {})
                k = next((s for s in SLOT_ORDER if s not in b.get("slots", {})), None)
                if k is not None:
                    return amr_slot, pocket, tri, k
        return None

    def wait(reason):
        if status.get("waiting") != reason:
            status["waiting"] = reason
            log(f"로봇 B: 기다림 - {reason}")
        st("wait", reason)
        if arm.tcp_cmd[2] < B_Z_AMR - 1e-3:
            yield from arm.move_linear(np.array([arm.tcp_cmd[0], arm.tcp_cmd[1], B_Z_AMR]))
        yield

    while True:
        tray = lane.pick_tray()
        boards = book.filled(tray) if tray else []
        if not boards:
            yield from wait("레인 끝에 정상 트레이가 없다 (6 칸이 차야 온다)")
            continue
        target = next_target()
        if target is None:
            yield from wait("AMR 2 에 빈 조립판이 없다 (없음 / 가득 / 떠남)")
            continue
        if not zones.acquire(zone_key, "B"):
            yield from wait("AMR 2 가 떠나는 중")
            continue
        status["waiting"] = None
        amr_slot, pocket_amr, tri, k = target
        b = builds.setdefault(tri, dict(n=None, slots={}, units={}))
        if b["n"] is None:
            made += 1
            b["n"] = made
            ev("tripler_fixed", robot="B", nest=None, assembly_id=made)
            log(f"로봇 B: AMR 2 {amr_slot} {pocket_amr} 의 조립판 -> 조립체 asm-{made} 시작")
        pocket, board_id, unit = boards[0]
        _t_seat = _perf_now()
        b.setdefault("t0", _t_seat)
        st("busy", f"{board_id} -> asm-{b['n']} 슬롯 {k}")
        pos, unit_yaw = pose_of(stage, unit)
        grasp_z = pos[2] + JAW_TIP_BELOW_ORIGIN + GRIP_STANDOFF
        arm.open(grip.OPEN_WIDTH_WIDE)
        yield from b_move(arm, [pos[0], pos[1], B_Z_TRAVEL], yaw=yaw0 + unit_yaw)
        yield from arm.move_linear(np.array([pos[0], pos[1], grasp_z + 0.010]))
        yield from arm.move_linear(np.array([pos[0], pos[1], grasp_z]), speed=0.040)
        yield from arm.wait(0.1)
        yield from settle_on(arm, stage, unit)
        lane.unbind(unit)                                         # 레인이 트레이에 묶어 둔 것을 푼다
        ok, text = arm.grasp(unit)
        if not ok:
            zones.release(zone_key, "B")
            raise RuntimeError(f"로봇 B: 정상 트레이 {pocket} 의 {board_id} 를 잡지 못했다: {text}")
        yield from carry(arm, unit, arm.wait(0.1))
        yield from carry(arm, unit, arm.move_linear(np.array([arm.tcp_cmd[0], arm.tcp_cmd[1], B_Z_TRAVEL]), speed=0.20))
        book.take(tray, pocket)
        ev("board_taken", robot="B", board_id=board_id, pocket=pocket_index(frames, "ok_buffer", pocket))
        seat, tri_yaw = slot_target(tri, k)
        # 레인 높이 (1.10) 로 AMR 2 쪽 0.33 m 지점까지 -> 거기서 방향을 돌린다 (레인 트레이 90 deg -> 조립판 -90 deg: 손목 반 바퀴.
        #   AMR 2 위에서 돌리면 팔 자세가 바뀌며 10 cm 처져 보드를 떨어뜨렸다) -> 0.99 로 곧게 내려가 같은 높이로 목표 위까지 (2026-12-03 밤 시험)
        d = seat[:2] - arm.base[:2]
        via = arm.base[:2] + d / np.linalg.norm(d) * min(B_R_SAFE, float(np.linalg.norm(d)))
        status["phase"] = f"via 로 (1.10, 수평 {np.linalg.norm(via - arm.base[:2]):.3f} m)"
        yield from carry(arm, unit, b_move(arm, [via[0], via[1], B_Z_TRAVEL]))
        turn = half_turn(tri_yaw - pose_of(stage, unit)[1])
        if abs(turn) > 0.2:
            status["phase"] = f"via 에서 방향 돌리기 ({turn:+.0f} deg)"
            yield from carry(arm, unit, arm.move_linear(np.array([via[0], via[1], B_Z_TRAVEL]), yaw=arm.tool_yaw + turn))
        off = arm.held_offset(stage, unit)
        above = np.array([seat[0] - off[0], seat[1] - off[1], seat[2] + INSERT_DEPTH + PRE_INSERT_HEIGHT - off[2]])
        status["phase"] = f"via 에서 {max(B_Z_AMR, above[2]):.3f} 로 내려가기"
        yield from carry(arm, unit, arm.move_linear(np.array([via[0], via[1], max(B_Z_AMR, above[2])])))
        status["phase"] = f"목표 위로 (수평 {np.linalg.norm(above[:2] - arm.base[:2]):.3f} m)"
        yield from carry(arm, unit, arm.move_linear(np.array([above[0], above[1], max(B_Z_AMR, above[2])])))
        status["phase"] = "슬롯 위로 내려가기"
        yield from carry(arm, unit, arm.move_linear(above))
        turn2 = half_turn(slot_target(tri, k)[1] - pose_of(stage, unit)[1])   # 남은 방향 차이 (경유점에서 돌린 뒤 남은 것)
        if abs(turn2) > 0.1:
            yield from carry(arm, unit, arm.move_linear(above, yaw=arm.tool_yaw + turn2))
        arm.delicate = True
        miss = yield from align_over(arm, stage, unit, lambda: slot_target(tri, k)[0][:2], FINE_TOL)
        yaw_err = half_turn(pose_of(stage, unit)[1] - slot_target(tri, k)[1])
        if np.hypot(*miss) > SEAT_TOL_XY or abs(yaw_err) > SEAT_TOL_YAW:
            zones.release(zone_key, "B")
            raise RuntimeError(f"로봇 B: {board_id} 를 슬롯 {k} 위에 맞추지 못했다: xy {np.hypot(*miss) * 1000:.2f} mm, 방향 {yaw_err:+.2f} deg "
                               f"(조립판 yaw {pose_of(stage, tri)[1]:+.2f}, 슬롯 yaw {slot_target(tri, k)[1]:+.2f}, 보드 yaw {pose_of(stage, unit)[1]:+.2f}, "
                               f"도구 yaw 명령 {arm.tool_yaw:+.2f}, 트레이 yaw {pose_of(stage, amr_tray_path(amr_slot))[1]:+.2f}, 보드 기울기 {tilt_of(stage, unit):.2f})")
        down = pose_of(stage, unit)[0][2] - (slot_target(tri, k)[0][2] + INSERT_DEPTH + ENGAGE_GAP)
        yield from carry(arm, unit, arm.move_linear(arm.tcp_cmd - np.array([0.0, 0.0, down]), speed=0.040))
        miss = yield from align_over(arm, stage, unit, lambda: slot_target(tri, k)[0][:2], FINE_TOL)
        yield from carry(arm, unit, arm.nudge([0.0, 0.0, -ENGAGE_DEPTH], seconds=ENGAGE_DEPTH / ENGAGE_SPEED))
        rest = pose_of(stage, unit)[0][2] - slot_target(tri, k)[0][2]
        yield from carry(arm, unit, arm.nudge([0.0, 0.0, -rest], seconds=max(0.2, rest / PRESS_SPEED)))
        yield from carry(arm, unit, arm.wait(0.1))
        seat, tri_yaw = slot_target(tri, k)
        upos, uyaw = pose_of(stage, unit)
        err, yaw_err, tilt = upos - seat, half_turn(uyaw - tri_yaw), tilt_of(stage, unit)
        seated = np.hypot(err[0], err[1]) <= SEAT_TOL_XY and abs(err[2]) <= SEAT_TOL_Z and abs(yaw_err) <= SEAT_TOL_YAW and tilt <= SEAT_TOL_TILT
        events.append(dict(kind="seat", assembly_id=b["n"], tripler=tri, slot=k, board_id=board_id, ok=bool(seated),
                           offset_mm=[round(float(v) * 1000, 3) for v in err], yaw_err_deg=round(float(yaw_err), 3), tilt_deg=round(tilt, 3)))
        ev("insert_attempt", robot="B", assembly_id=b["n"], slot=k, board_id=board_id, ok=bool(seated),
           err_xy_mm=round(float(np.hypot(err[0], err[1])) * 1000, 3), err_deg=round(abs(float(yaw_err)), 3), attempt=1,
           depth_mm=round((INSERT_DEPTH - float(err[2])) * 1000, 2))
        if not seated:
            zones.release(zone_key, "B")
            raise RuntimeError(f"로봇 B: {board_id} 가 슬롯 {k} 에 체결되지 않았다: x {err[0] * 1000:+.2f} y {err[1] * 1000:+.2f} z {err[2] * 1000:+.2f} mm, "
                               f"방향 {yaw_err:+.2f} deg, 기울기 {tilt:.2f} deg")
        local = [v * MM for v in frames["tripler"]["slots"][f"slot_{k}"]["pico_origin"]]
        make_fixed_joint(stage, f"{cfg.SMT_PRIM}_Joints/asm{b['n']}_slot{k}", tri, unit, Gf.Matrix4d().SetTranslate(Gf.Vec3d(*local)))
        arm.release(grip.OPEN_WIDTH_TIGHT)
        b["slots"][k], b["units"][k] = board_id, unit
        _perf_mark("rb_seat", board=board_id, seconds=round(_perf_now() - _t_seat, 2))
        log(f"로봇 B: {board_id} -> asm-{b['n']} (AMR 2 {amr_slot} {pocket_amr}) 슬롯 {k} 체결 (x {err[0] * 1000:+.2f} y {err[1] * 1000:+.2f} z {err[2] * 1000:+.2f} mm)")
        yield from arm.wait(0.1)
        yield from arm.move_linear(np.array([arm.tcp_cmd[0], arm.tcp_cmd[1], B_Z_AMR]), speed=0.20)
        arm.delicate = False
        zones.release(zone_key, "B")
        if len(b["slots"]) == len(SLOT_ORDER):
            products[(amr_slot, pocket_amr)] = f"asm-{b['n']}"
            boards_sorted = [b["slots"][s] for s in sorted(b["slots"])]
            ev("assembly_done", assembly_id=b["n"], nest=None, boards=boards_sorted, result="pass")
            ev("assembly_placed", robot="B", assembly_id=b["n"], slot=amr_slot, pocket=pocket_index(frames, "product_tray", pocket_amr))
            events.append(dict(kind="product", assembly_id=b["n"], tripler=tri, prim=tri, tray=amr_tray_path(amr_slot), amr_slot=amr_slot, pocket=pocket_amr, ok=True,
                               boards={str(s): v for s, v in sorted(b["slots"].items())}, units={str(s): v for s, v in sorted(b["units"].items())}))
            _perf_mark("asm_done", asm=b["n"], seconds=round(_perf_now() - b["t0"], 2))
            log(f"로봇 B: 조립체 asm-{b['n']} 완성 (AMR 2 {amr_slot} {pocket_amr}, 보드 {', '.join(boards_sorted)})")


# ============================================================
# v4 4 차 (2026-12-04): 로봇 B 가 테이블 조립 지그 (Tripler 네스트) 에서 조립하고 완성품을 AMR 2 완제품 포켓에 놓는다
#   사용자: "AMR 위에서 조립하는것보다 테이블에서 진행하는게 좋을거같아", "6축 로봇팔 같은 경우에도 속도가 좀 더 빨라야"
#   보드: 정상 트레이 레인 끝 (v4).  조립: 네스트 트레이의 Tripler (예전 10 ~ 12, TriplerSupply 가 보충).  13: 가운데 Pico 를 잡고 AMR 2 로
# ============================================================
B5_LINEAR = LINEAR_SPEED        # (표시용) 직선 이동 m/s
B5_JOINT = JOINT_SPEED          # (표시용) 관절 이동 평균 속도
B5_APPROACH = 0.10              # 집기 / 꽂기 직전 접근 속도 (m/s). 예전 0.040
B5_WAIT = 0.05                  # 잡고 / 놓고 기다리는 시간 (s). 예전 0.1
B5_Z_TABLE = 0.93               # 조립 지그 위를 지나는 높이 (죠 끝). 테이블 윗면 0.85 + 지그 + Tripler + 꽂힌 Pico + 여유
B5_Z_AMR = 0.95                 # AMR 2 완제품 트레이 위 (블록 바닥 0.60 + 블록 0.212 + 트레이) 를 지나는 높이


def robot_b_task_v5(arm, book, lane, log, events, zones, status, products, emit=None, made_start=0):
    import smt_bus
    stage = book.stage
    frames = book.frames
    zone_key = cfg.AMR_UNITS["amr2"]["zone_key"]
    made = made_start
    yaw0 = arm.yaw_work
    nest_slots = status.setdefault("nest_slots", {})
    tripler_pocket = status.setdefault("tripler_pocket", {})
    for key, spec in sorted(smt.DEMO_OBJECTS.items()):
        if spec[0] == "tripler":
            nest_slots.setdefault(int(spec[2].split("_")[-1]), key)
            tripler_pocket.setdefault(key, spec[2])
    nest = f"{cfg.SMT_PRIM}/tripler_nest_tray"
    assemblies = {key: dict(assembly_id=None, n=None, slots={}, seat={}, state="empty") for key in nest_slots.values()}
    status["assemblies"] = assemblies
    log(f"로봇 B (4 차): 정상 트레이 (레인 끝) -> 테이블 조립 지그 -> AMR 2. 직선 {B5_LINEAR} m/s, 관절 {np.degrees(B5_JOINT):.0f} deg/s, 접근 {B5_APPROACH} m/s")

    def ev(kind, **data):
        if emit:
            emit("robot", kind, **data)

    def st(state, task=""):
        status.update(state=state, task=task)

    def nest_of(key):
        return next(i for i, k in nest_slots.items() if k == key)

    def slot_target(tripler_prim, k):
        m = world_matrix(stage, tripler_prim)
        p = m.Transform(Gf.Vec3d(*[v * MM for v in frames["tripler"]["slots"][f"slot_{k}"]["pico_origin"]]))
        r = m.ExtractRotationMatrix()
        return np.array([p[0], p[1], p[2]]), float(np.degrees(np.arctan2(r[0][1], r[0][0])))

    def via_toward(goal_xy, r_max):
        d = np.asarray(goal_xy) - arm.base[:2]
        n = float(np.linalg.norm(d))
        return arm.base[:2] + d / n * min(r_max, n)

    def wait(reason):
        if status.get("waiting") != reason:
            status["waiting"] = reason
            log(f"로봇 B: 기다림 - {reason}")
        st("wait", reason)
        yield

    while True:
        # ---------- 10: 조립할 Tripler (네스트 자리 번호가 작은 것부터)
        triplers = [nest_slots[i] for i in sorted(nest_slots)]
        for key in triplers:
            assemblies.setdefault(key, dict(assembly_id=None, n=None, slots={}, seat={}, state="empty"))
        tripler = next((k for k in triplers if assemblies[k]["state"] in ("building", "done")), None) \
            or next((k for k in triplers if assemblies[k]["state"] == "empty"), None)
        if tripler is None:
            yield from wait("조립할 Tripler 가 없다 (보충을 기다림)")
            continue
        asm = assemblies[tripler]
        tripler_prim = f"{cfg.SMT_PRIM}/{tripler}"
        if asm["state"] == "empty":
            pocket = tripler_pocket[tripler]
            m = world_matrix(stage, nest)
            want = m.Transform(Gf.Vec3d(*[v * MM for v in frames["tripler_nest_tray"]["tripler_seats"][pocket]]))
            pos, yaw = pose_of(stage, tripler_prim)
            err = pos - np.array([want[0], want[1], want[2]])
            lock = stage.GetPrimAtPath(f"{cfg.SMT_PRIM}_Joints/{tripler}_lock")
            seated = np.hypot(err[0], err[1]) <= TRIPLER_TOL_XY and abs(err[2]) <= TRIPLER_TOL_Z and abs(half_turn(yaw)) <= TRIPLER_TOL_YAW
            events.append(dict(kind="tripler_check", tripler=tripler, ok=bool(seated), offset_mm=[round(float(v) * 1000, 3) for v in err], yaw_deg=round(yaw, 3)))
            if not seated or not lock:
                asm["state"] = "rejected"
                log(f"로봇 B: {tripler} 는 조립하지 않는다 (자리에서 x {err[0] * 1000:+.2f} y {err[1] * 1000:+.2f} z {err[2] * 1000:+.2f} mm, 고정 {'있음' if lock else '없음'})")
                continue
            lock.GetAttribute("physics:jointEnabled").Set(True)
            made += 1
            asm.update(assembly_id=f"ASSY-{made:03d}", n=made, state="building", t0=_perf_now())
            ev("tripler_fixed", robot="B", nest=nest_of(tripler), assembly_id=made)
            log(f"로봇 B: 조립 지그 {tripler} 확인 (자리에서 {np.hypot(err[0], err[1]) * 1000:.2f} mm) -> 조립체 asm-{made} 시작")

        # ---------- 11, 12: 레인 끝 정상 트레이에서 집어 지그의 Tripler 에 꽂는다
        k = next((s for s in SLOT_ORDER if s not in asm["slots"]), None)
        if k is not None:
            tray = lane.pick_tray()
            boards = book.filled(tray) if tray else []
            if not boards:
                yield from wait("레인 끝에 정상 트레이가 없다 (6 칸이 차야 온다)")
                continue
            status["waiting"] = None
            pocket, board_id, unit = boards[0]
            t_seat = _perf_now()
            st("busy", f"{board_id} -> asm-{asm['n']} 슬롯 {k}")
            pos, unit_yaw = pose_of(stage, unit)
            grasp_z = pos[2] + JAW_TIP_BELOW_ORIGIN + GRIP_STANDOFF
            arm.open(grip.OPEN_WIDTH_WIDE)
            yield from b_move(arm, [pos[0], pos[1], B_Z_TRAVEL], yaw=yaw0 + unit_yaw)
            yield from arm.move_linear(np.array([pos[0], pos[1], grasp_z + 0.008]))
            yield from arm.move_linear(np.array([pos[0], pos[1], grasp_z]), speed=B5_APPROACH)
            yield from arm.wait(B5_WAIT)
            yield from settle_on(arm, stage, unit)
            lane.unbind(unit)
            ok, text = arm.grasp(unit)
            if not ok:
                raise RuntimeError(f"로봇 B: 정상 트레이 {pocket} 의 {board_id} 를 잡지 못했다: {text}")
            yield from carry(arm, unit, arm.wait(B5_WAIT))
            yield from carry(arm, unit, arm.move_linear(np.array([arm.tcp_cmd[0], arm.tcp_cmd[1], B_Z_TRAVEL]), speed=0.4))
            book.take(tray, pocket)
            ev("board_taken", robot="B", board_id=board_id, pocket=pocket_index(frames, "ok_buffer", pocket))
            seat, tri_yaw = slot_target(tripler_prim, k)
            # 레인 높이 (1.10) 로 지그 쪽 0.33 m 경유점까지 (1.10 에서는 팔이 0.37 m 까지만 닿는다) -> 방향을 돌리고 -> 0.93 로 내려가 슬롯 위로
            via = via_toward(seat[:2], B_R_SAFE)
            yield from carry(arm, unit, b_move(arm, [via[0], via[1], B_Z_TRAVEL]))
            turn = half_turn(tri_yaw - pose_of(stage, unit)[1])
            if abs(turn) > 0.2:
                yield from carry(arm, unit, arm.move_linear(np.array([via[0], via[1], B_Z_TRAVEL]), yaw=arm.tool_yaw + turn))
            off = arm.held_offset(stage, unit)
            above = np.array([seat[0] - off[0], seat[1] - off[1], seat[2] + INSERT_DEPTH + PRE_INSERT_HEIGHT - off[2]])
            yield from carry(arm, unit, arm.move_linear(np.array([via[0], via[1], max(B5_Z_TABLE, above[2])])))
            yield from carry(arm, unit, arm.move_linear(np.array([above[0], above[1], max(B5_Z_TABLE, above[2])])))
            yield from carry(arm, unit, arm.move_linear(above))
            turn2 = half_turn(slot_target(tripler_prim, k)[1] - pose_of(stage, unit)[1])
            if abs(turn2) > 0.1:
                yield from carry(arm, unit, arm.move_linear(above, yaw=arm.tool_yaw + turn2))
            arm.delicate = True
            miss = yield from align_over(arm, stage, unit, lambda: slot_target(tripler_prim, k)[0][:2], FINE_TOL)
            yaw_err = half_turn(pose_of(stage, unit)[1] - slot_target(tripler_prim, k)[1])
            if np.hypot(*miss) > SEAT_TOL_XY or abs(yaw_err) > SEAT_TOL_YAW:
                raise RuntimeError(f"로봇 B: {board_id} 를 슬롯 {k} 위에 맞추지 못했다: xy {np.hypot(*miss) * 1000:.2f} mm, 방향 {yaw_err:+.2f} deg")
            down = pose_of(stage, unit)[0][2] - (slot_target(tripler_prim, k)[0][2] + INSERT_DEPTH + ENGAGE_GAP)
            yield from carry(arm, unit, arm.move_linear(arm.tcp_cmd - np.array([0.0, 0.0, down]), speed=0.040))   # 꽂기 쪽은 원래 속도 (0.1 이면 핀이 소켓에 박혀 z -0.23 ~ -0.29 mm)
            miss = yield from align_over(arm, stage, unit, lambda: slot_target(tripler_prim, k)[0][:2], FINE_TOL)
            yield from carry(arm, unit, arm.nudge([0.0, 0.0, -ENGAGE_DEPTH], seconds=ENGAGE_DEPTH / ENGAGE_SPEED))
            rest = pose_of(stage, unit)[0][2] - slot_target(tripler_prim, k)[0][2]
            yield from carry(arm, unit, arm.nudge([0.0, 0.0, -rest], seconds=max(0.2, rest / PRESS_SPEED)))
            yield from carry(arm, unit, arm.wait(0.1))                # 체결 판정 전 0.1 초 (0.05 초면 눌린 채 재어 z -0.23 mm 로 판정 0.2 mm 를 넘었다)
            seat, tri_yaw = slot_target(tripler_prim, k)
            upos, uyaw = pose_of(stage, unit)
            err, yaw_err, tilt = upos - seat, half_turn(uyaw - tri_yaw), tilt_of(stage, unit)
            seated = np.hypot(err[0], err[1]) <= SEAT_TOL_XY and abs(err[2]) <= SEAT_TOL_Z and abs(yaw_err) <= SEAT_TOL_YAW and tilt <= SEAT_TOL_TILT
            record = dict(kind="seat", assembly_id=asm["assembly_id"], tripler=tripler, slot=k, board_id=board_id, ok=bool(seated),
                          offset_mm=[round(float(v) * 1000, 3) for v in err], yaw_err_deg=round(float(yaw_err), 3), tilt_deg=round(tilt, 3), from_pocket=pocket)
            events.append(record)
            ev("insert_attempt", robot="B", assembly_id=asm["n"], slot=k, board_id=board_id, ok=bool(seated),
               err_xy_mm=round(float(np.hypot(err[0], err[1])) * 1000, 3), err_deg=round(abs(float(yaw_err)), 3), attempt=1,
               depth_mm=round((INSERT_DEPTH - float(err[2])) * 1000, 2))
            if not seated:
                raise RuntimeError(f"로봇 B: {board_id} 가 슬롯 {k} 에 체결되지 않았다: x {err[0] * 1000:+.2f} y {err[1] * 1000:+.2f} z {err[2] * 1000:+.2f} mm, "
                                   f"방향 {yaw_err:+.2f} deg, 기울기 {tilt:.2f} deg")
            local = [v * MM for v in frames["tripler"]["slots"][f"slot_{k}"]["pico_origin"]]
            make_fixed_joint(stage, f"{cfg.SMT_PRIM}_Joints/{asm['assembly_id'].replace('-', '_')}_slot{k}", tripler_prim, unit,
                             Gf.Matrix4d().SetTranslate(Gf.Vec3d(*local)))
            arm.release(grip.OPEN_WIDTH_TIGHT)
            asm["slots"][k], asm["seat"][k] = board_id, record
            asm.setdefault("units", {})[k] = unit
            _perf_mark("rb_seat", board=board_id, seconds=round(_perf_now() - t_seat, 2))
            log(f"로봇 B: {board_id} -> asm-{asm['n']} (조립 지그) 슬롯 {k} 체결 (x {err[0] * 1000:+.2f} y {err[1] * 1000:+.2f} z {err[2] * 1000:+.2f} mm), "
                f"{_perf_now() - t_seat:.1f} 초")
            yield from arm.wait(B5_WAIT)
            yield from arm.move_linear(np.array([arm.tcp_cmd[0], arm.tcp_cmd[1], B5_Z_TABLE]), speed=0.4)
            arm.delicate = False
            if len(asm["slots"]) == len(SLOT_ORDER):
                asm["state"] = "done"
                boards_sorted = [asm["slots"][s] for s in sorted(asm["slots"])]
                ev("assembly_done", assembly_id=asm["n"], nest=nest_of(tripler), boards=boards_sorted, result="pass")
                smt_bus.publish("robot_b", "asm_done", assembly=asm["n"], boards=boards_sorted)
            continue

        # ---------- 13: 완성 -> AMR 2 완제품 포켓
        target = None
        for amr_slot in PRODUCT_SLOTS:
            tray = amr_tray_path(amr_slot)
            ok, why = amr_tray_ready(stage, tray, amr_slot)
            free = [pk for pk in sorted(frames["product_tray"]["tripler_seats"]) if (amr_slot, pk) not in products]
            if ok and free:
                target = (amr_slot, tray, free[0])
                break
        if target is None:
            yield from wait(f"asm-{asm['n']} 를 놓을 AMR 2 완제품 자리가 없다 (없음 / 떠남 / 가득)")
            continue
        if not zones.acquire(zone_key, "B"):
            yield from wait("AMR 2 가 떠나는 중")
            continue
        status["waiting"] = None
        amr_slot, tray, pocket = target
        st("busy", f"asm-{asm['n']} -> AMR 2 {amr_slot}")
        mid = asm["units"][1]                                         # 가운데 Pico 의 양 변을 잡는다
        pos, unit_yaw = pose_of(stage, mid)
        grasp_z = pos[2] + JAW_TIP_BELOW_ORIGIN + GRIP_STANDOFF
        arm.open(grip.OPEN_WIDTH_TIGHT)
        yield from b_move(arm, [pos[0], pos[1], B5_Z_TABLE], yaw=yaw0 + unit_yaw)
        yield from arm.move_linear(np.array([pos[0], pos[1], grasp_z + 0.008]))
        yield from arm.move_linear(np.array([pos[0], pos[1], grasp_z]), speed=B5_APPROACH)
        yield from arm.wait(B5_WAIT)
        yield from settle_on(arm, stage, mid)
        stage.GetPrimAtPath(f"{cfg.SMT_PRIM}_Joints/{tripler}_lock").GetAttribute("physics:jointEnabled").Set(False)
        ok, text = arm.grasp(mid)
        if not ok:
            zones.release(zone_key, "B")
            raise RuntimeError(f"asm-{asm['n']} 의 가운데 Pico 를 잡지 못했다: {text}")
        yield from carry(arm, mid, arm.wait(B5_WAIT))
        yield from carry(arm, mid, arm.nudge([0.0, 0.0, LIFT_OFF_PINS], seconds=LIFT_OFF_PINS / (LIFT_OFF_SPEED * 2)))
        yield from carry(arm, mid, arm.move_linear(np.array([arm.tcp_cmd[0], arm.tcp_cmd[1], B5_Z_AMR]), speed=0.4))
        m = world_matrix(stage, tray)
        seat = m.Transform(Gf.Vec3d(*[v * MM for v in frames["product_tray"]["tripler_seats"][pocket]]))
        seat = np.array([seat[0], seat[1], seat[2]])
        # 4 차: 반지름 0.5 m 경유점까지 높이 (0.95) 가서 -> 완제품 트레이 방향으로 돌리고 -> 포켓 + 35 mm 로 내려가 수평으로 목표 위까지
        #   (0.95 높이에서는 먼 포켓 0.59 m 를 IK 로 풀지 못했다. 지그의 Tripler 0 deg 와 트레이 방향이 달라 돌리지 않고 놓으면 2 mm 떠 있었다)
        via = via_toward(seat[:2], 0.50)
        yield from carry(arm, mid, b_move(arm, [via[0], via[1], B5_Z_AMR]))
        turn = half_turn(pose_of(stage, tray)[1] - pose_of(stage, tripler_prim)[1])
        if abs(turn) > 0.2:
            yield from carry(arm, mid, arm.move_linear(np.array([via[0], via[1], B5_Z_AMR]), yaw=arm.tool_yaw + turn))
        off = pose_of(stage, tripler_prim)[0] - arm.tcp_position()
        goal = seat - off
        z_low = goal[2] + 0.035
        yield from carry(arm, mid, arm.move_linear(np.array([via[0], via[1], z_low])))
        yield from carry(arm, mid, arm.move_linear(np.array([goal[0], goal[1], z_low])))
        yield from carry(arm, mid, arm.move_linear(np.array([goal[0], goal[1], goal[2] + 0.012])))
        arm.delicate = True
        yield from carry(arm, mid, arm.move_linear(np.array([goal[0], goal[1], goal[2] + 0.003]), speed=B5_APPROACH))

        def product_xy():
            p = world_matrix(stage, tray).Transform(Gf.Vec3d(*[v * MM for v in frames["product_tray"]["tripler_seats"][pocket]]))
            return np.array([p[0], p[1]])

        miss = yield from align_over(arm, stage, tripler_prim, product_xy, 0.0001)
        down = pose_of(stage, tripler_prim)[0][2] - (seat[2] + PRODUCT_RELEASE_GAP)
        yield from carry(arm, mid, arm.nudge([0.0, 0.0, -down], seconds=max(0.15, down / 0.012)))
        yield from carry(arm, mid, arm.wait(B5_WAIT))
        arm.release(grip.OPEN_WIDTH_TIGHT)
        yield from arm.wait(0.15)
        yield from arm.move_linear(np.array([arm.tcp_cmd[0], arm.tcp_cmd[1], z_low]), speed=0.4)
        yield from arm.move_linear(np.array([via[0], via[1], z_low]))
        yield from arm.move_linear(np.array([via[0], via[1], B5_Z_AMR]))
        arm.delicate = False
        pos, yaw = pose_of(stage, tripler_prim)
        p = world_matrix(stage, tray).Transform(Gf.Vec3d(*[v * MM for v in frames["product_tray"]["tripler_seats"][pocket]]))
        err = pos - np.array([p[0], p[1], p[2]])
        placed = abs(err[0]) < 0.001 and abs(err[1]) < 0.001 and abs(err[2]) < 0.001 and tilt_of(stage, tripler_prim) < 1.0
        products[(amr_slot, pocket)] = f"asm-{asm['n']}"
        add_content(tray, tripler_prim)
        if placed:
            ev("assembly_placed", robot="B", assembly_id=asm["n"], slot=amr_slot, pocket=pocket_index(frames, "product_tray", pocket))
        asm["state"] = "shipped" if placed else "misplaced"
        boards_sorted = [asm["slots"][s] for s in sorted(asm["slots"])]
        events.append(dict(kind="product", assembly_id=asm["n"], tripler=tripler, ok=bool(placed), amr_slot=amr_slot, pocket=pocket,
                           boards={str(s): v for s, v in sorted(asm["slots"].items())}, offset_mm=[round(float(v) * 1000, 3) for v in err],
                           tilt_deg=round(tilt_of(stage, tripler_prim), 3), prim=tripler_prim, tray=tray,
                           units={str(s): v for s, v in sorted(asm["units"].items())}))
        _perf_mark("asm_done", asm=asm["n"], seconds=round(_perf_now() - asm.get("t0", _perf_now()), 2))
        smt_bus.publish("robot_b", "asm_placed", assembly=asm["n"], amr_slot=amr_slot, pocket=pocket, ok=bool(placed))
        log(f"로봇 B: 조립체 asm-{asm['n']} (보드 {', '.join(boards_sorted)}) -> AMR 2 {amr_slot} {pocket}: {'성공' if placed else '실패'}, "
            f"자리에서 x {err[0] * 1000:+.2f} y {err[1] * 1000:+.2f} z {err[2] * 1000:+.2f} mm, 조립 시작부터 {_perf_now() - asm.get('t0', _perf_now()):.1f} 초")
        zones.release(zone_key, "B")
        yield from b_move(arm, list(np.r_[via_toward(np.array(cfg.smt_world(*smt.NEST_TRAY))[:2], 0.45), B5_Z_TABLE]))   # 지그 쪽으로 물러난다
