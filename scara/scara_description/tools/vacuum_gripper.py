"""흡착 그리퍼 제어 (Isaac Sim 실행 중에 쓴다). scara_gripper.usd 의 컵별 Surface Gripper 를 묶어 다룬다.

다른 프로젝트에서 쓰기:
    import sys; sys.path.insert(0, "/home/rokey/scara_description/tools")
    from vacuum_gripper import VacuumGripper
    ...
    world.reset()                                   # GripperView 는 물리가 시작된 뒤에 만든다
    grip = VacuumGripper("/World/scara")            # 로봇 USD 를 붙인 prim 경로
    grip.on()                                       # 진공 켜기 (두 컵 모두)
    grip.cup_status()   -> {"a": "Closed", "b": "Closed"}
    grip.judge(pcb_path) -> "ok" | "partial" | "none"   # partial = 한 컵만 붙음 -> 부품 누락 의심
    grip.off()                                      # 진공 끄기 (놓기)
    grip.set_vacuum(40)                             # 진공 세기 kPa -> 컵별 힘 한계

USD 안의 구조 (tools/import_gripper_robot.py 가 만든다)
    <로봇>/SurfaceGripper_a  -> <로봇>/suction_tip_a/attach_a   컵 A Ø5, RP2040 윗면
    <로봇>/SurfaceGripper_b  -> <로봇>/suction_tip_b/attach_b   컵 B Ø8, RF 실드 윗면
    부착점 잠금: 컵 B 는 6 방향 (보드 자세), 컵 A 는 흡착 방향만 (과잉 구속을 피한다. 2026-12-04 '놓은 보드가 따라 올라감' 수정)
    힘 한계: 컵마다 두 컵 흡착력의 합 (set_vacuum(share=True))
    TCP 프레임: <로봇>/suction_tcp (두 컵 사이, 컵 A 입술 높이)
흡착 조건: 컵 입술에서 1 mm 안에 충돌 형상이 있어야 붙는다. 집을 때는 입술을 칩 윗면 위 0.3 mm 에 맞춘다
(PCB 에 RP2040 / RF 실드 충돌 상자가 있어야 부품 윗면에 붙는다. 없으면 판 윗면까지 거리가 멀어 안 붙을 수 있다).
"""
import json
import sys
from pathlib import Path

ROOT = Path("/home/rokey/scara_description")
sys.path.insert(0, str(ROOT / "tools"))
import suction_configs as sc  # noqa: E402

from isaacsim.robot.surface_gripper import GripperView  # noqa: E402
from isaacsim.robot.surface_gripper._surface_gripper import GripperStatus  # noqa: E402

GP = json.loads((ROOT / "gripper_params.json").read_text(encoding="utf-8"))
CUP_D = {n: c["diameter_mm"] for n, c in GP["cups"].items()}
TOOL_LENGTH = GP["tool_length_mm"] * 1e-3          # 샤프트 아랫면 -> TCP (m)
PICK_GAP = 0.0003                                  # 집을 때 컵 입술 - 칩 윗면 (m)
PLACE_GAP = 0.0003                                 # 놓을 때 보드 아랫면 - 놓는 면 (m). 눌러 넣으면 보드가 튕겨 나간다


class VacuumGripper:
    def __init__(self, robot_prim_path, cups=None):
        self.cups = list(cups or sorted(CUP_D))
        self.paths = {c: f"{robot_prim_path}/SurfaceGripper_{c}" for c in self.cups}
        self.views = {c: GripperView(paths=p) for c, p in self.paths.items()}

    def on(self):
        for v in self.views.values():
            v.apply_gripper_action([1.0])

    def off(self):
        for v in self.views.values():
            v.apply_gripper_action([-1.0])

    def cup_status(self):
        """{"a": "Open" | "Closing" | "Closed", ...}"""
        return {c: GripperStatus(v.get_surface_gripper_status()[0]).name for c, v in self.views.items()}

    def gripped(self):
        """{"a": [잡은 prim 경로, ...], ...}"""
        return {c: list(v.get_gripped_objects()[0]) for c, v in self.views.items()}

    def holding(self, prim_path=None):
        """어느 컵이든 (prim_path 를 주면 그 물체를) 잡고 있나"""
        return any((prim_path in g) if prim_path else bool(g) for g in self.gripped().values())

    def stable(self):
        """모든 컵이 Closed 이고 실제로 물체를 잡고 있나. off() 는 이때 부르는 게 안전하다
        (컵이 끊겼다 다시 붙는 스텝에 off() 가 겹치면 관절이 남아 놓은 물체가 따라올 수 있다. 2026-12-04 셀에서 확인)"""
        st, g = self.cup_status(), self.gripped()
        return all(st[c] == "Closed" and g[c] for c in self.cups)

    def judge(self, prim_path=None):
        """ok: 모든 컵이 붙음, partial: 일부만 (부품 누락·위치 어긋남 의심), none: 안 붙음"""
        g = self.gripped()
        hit = [(prim_path in v) if prim_path else bool(v) for v in g.values()]
        return "ok" if all(hit) else "partial" if any(hit) else "none"

    def debug_state(self, stage=None):
        """진단용: 컵별 상태·잡은 물체 + USD 에 적힌 부착 관절 상태 (body1, jointEnabled).
        진공을 껐는데 물체가 따라오는 경우 등을 기록할 때 쓴다"""
        out = {"status": self.cup_status(), "gripped": self.gripped(), "joints": {}}
        if stage is None:
            import omni.usd
            stage = omni.usd.get_context().get_stage()
        robot = self.paths[self.cups[0]].rsplit("/", 1)[0]
        for c in self.cups:
            jp = stage.GetPrimAtPath(f"{robot}/suction_tip_{c}/attach_{c}")
            if not jp:
                continue
            rel = jp.GetRelationship("physics:body1")
            en = jp.GetAttribute("physics:jointEnabled")
            out["joints"][c] = dict(body1=[str(t) for t in rel.GetTargets()] if rel else [],
                                    enabled=en.Get() if en and en.HasValue() else None)
        return out

    def set_vacuum(self, kpa, mu=0.5, share=True):
        """진공 세기 (kPa) -> 힘 한계 (축방향 = 진공 x 유효 면적, 전단 = mu x 축방향)
        share=True (기본): 컵마다 '모든 컵 흡착력의 합' 을 한계로 둔다. 부착점이 회전까지 잠긴 강체 관절이라
          시뮬레이션은 하중을 두 컵에 고르게 나누지 못하고 한쪽에 몰아 준다. 컵별 한계를 그대로 두면 작은 컵 A 가
          들고 있는 중에 끊겼다 다시 붙기를 반복하고, 그 순간 off() 가 겹치면 놓은 보드가 따라 올라갔다 (2026-12-04).
        share=False: 컵 크기별 한계 (예전 방식)"""
        lim = {c: sc.cup_limits(kpa, CUP_D[c], mu=mu, mode="total") for c in self.views}
        if share:
            tot = (sum(v[0] for v in lim.values()), sum(v[1] for v in lim.values()))
            lim = {c: tot for c in lim}
        for c, v in self.views.items():
            v.set_surface_gripper_properties(coaxial_force_limit=[lim[c][0]], shear_force_limit=[lim[c][1]])
        return lim
