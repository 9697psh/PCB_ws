"""놓기 진단: 진공을 끈 뒤 보드가 그리퍼를 따라 올라가는지 여러 번 반복해 본다 (셀과 같은 놓기 순서).
실행: ~/isaacsim/python.sh ~/scara_description/tools/diag_release.py [--n 30]"""
import argparse
import math
import sys
from pathlib import Path

sys.stdout.reconfigure(line_buffering=True)
ap = argparse.ArgumentParser()
ap.add_argument("--n", type=int, default=30)
ap.add_argument("--wait", type=float, default=0.05, help="진공 끈 뒤 올라가기 전 대기 s")
ap.add_argument("--spawn", type=int, default=-1, help="진공 끈 뒤 이 스텝째에 새 강체 prim 을 추가 (셀의 PCB 투입 흉내). -1 이면 안 함")
ap.add_argument("--spawn-before", type=int, default=-1, help="진공 끄기 이 스텝 전에 새 강체 prim 추가")
ap.add_argument("--early-on", type=float, default=-1.0, help="내려가는 동작이 끝나기 이 시간(s) 전에 진공을 켠다 (셀처럼). -1 이면 다 내려간 뒤")
args = ap.parse_args()
OPT = args                                              # diag_gripper 장면 코드가 args 를 덮어쓴다
sys.argv = [sys.argv[0], "--hold", "0"]                 # diag_gripper 의 장면을 그대로 쓴다 (진단 출력은 짧게)
_src = (Path(__file__).resolve().parent / "diag_gripper.py").read_text(encoding="utf-8")
_src = _src.split("# ---- 1) J3 처짐")[0]               # 장면·도구 부분만
exec(compile(_src, "diag_gripper_scene", "exec"))

args = OPT
rng = np.random.default_rng(1)
my = GP["board_to_tcp"]["tcp_xy_in_board_mm"][1] * 1e-3
TOPZ = GP["board_to_tcp"]["tcp_z_above_board_center_mm"] * 1e-3
stuck = 0
for i in range(args.n):
    j4 = float(rng.uniform(-2.5, 2.5))
    gap = float(rng.uniform(0.00029, 0.00045))
    q_up = qv(*PICK_Q, J3_UP, j4)
    robot.set_joint_positions(q_up)
    robot.set_joint_velocities(np.zeros(len(J)))
    grip.off()
    hold(q_up, 0.3)
    pt, qt = tcp.get_world_pose()
    yb = yaw_of(qt) - math.pi / 2
    c, s = math.cos(yb), math.sin(yb)
    board.set_world_pose(np.array([pt[0] + s * my, pt[1] - c * my, TABLE_TOP + 0.00048 + 0.0002]), np.array([math.cos(yb / 2), 0, 0, math.sin(yb / 2)]))
    board.set_linear_velocity(np.zeros(3)); board.set_angular_velocity(np.zeros(3))
    hold(q_up, 0.3)
    chip = board.get_world_pose()[0][2] + TOPZ
    j3 = J3_UP + tcp.get_world_pose()[0][2] - (chip + 0.0003)
    q_dn = qv(*PICK_Q, j3, j4)
    if args.early_on >= 0:                                        # 셀처럼: 내려가는 도중 진공을 켠다
        T = 0.25
        n = int(round(T / DT))
        k_on = n - int(round(args.early_on / DT))
        for kk in range(1, n + 1):
            tt = kk / n
            ctrl.apply_action(ArticulationAction(joint_positions=q_up + (q_dn - q_up) * (10 * tt ** 3 - 15 * tt ** 4 + 6 * tt ** 5)))
            if kk == max(1, k_on):
                grip.on()
            step()
        hold(q_dn, 0.2)
    else:
        move(q_up, q_dn, 0.25); hold(q_dn, 0.2)
        j3 += tcp.get_world_pose()[0][2] - (chip + 0.0003); q_dn = qv(*PICK_Q, j3, j4); hold(q_dn, 0.15)
        grip.on(); hold(q_dn, 0.15)
    ok = grip.judge("/World/picow")
    move(q_dn, q_up, 0.2); hold(q_up, 0.1)
    # 놓기: 같은 자리에 다시 내려놓는다 (보드 아랫면 - 테이블 = gap)
    bz = board.get_world_pose()[0][2] - 0.00048
    j3p = J3_UP + bz - (TABLE_TOP + gap)
    q_pl = qv(*PICK_Q, j3p, j4)
    move(q_up, q_pl, 0.25); hold(q_pl, 0.15)
    j3p += (board.get_world_pose()[0][2] - 0.00048) - (TABLE_TOP + gap); q_pl = qv(*PICK_Q, j3p, j4); hold(q_pl, 0.15)
    g_before = (board.get_world_pose()[0][2] - 0.00048 - TABLE_TOP) * 1000
    def spawn(k):
        c_ = UsdGeom.Cube.Define(stage, f"/World/spawned_{i}_{k}")
        c_.CreateSizeAttr(0.01)
        c_.AddTranslateOp().Set(Gf.Vec3d(0.5 + 0.02 * i, 0.5, 0.05))
        UsdPhysics.CollisionAPI.Apply(c_.GetPrim())
        UsdPhysics.RigidBodyAPI.Apply(c_.GetPrim())
    if args.spawn_before >= 0:
        ctrl.apply_action(ArticulationAction(joint_positions=q_pl))
        step(args.spawn_before)
        spawn("b")
    grip.off()
    if args.spawn >= 0:
        ctrl.apply_action(ArticulationAction(joint_positions=q_pl))
        step(args.spawn)
        spawn("a")
    hold(q_pl, args.wait)
    st_after_off = grip.cup_status(); objs = grip.gripped()
    if i == 0:
        print("[rel] debug_state 예:", grip.debug_state(stage))
    q_hi = qv(*PICK_Q, j3p - 0.030, j4)
    move(q_pl, q_hi, 0.2)
    q_away = qv(PICK_Q[0] + 0.5, PICK_Q[1] - 0.6, j3p - 0.030, j4 + 1.0)   # 셀처럼 바로 다음 집기 쪽으로
    move(q_hi, q_away, 0.25); hold(q_away, 0.1)
    bz_after = (board.get_world_pose()[0][2] - 0.00048 - TABLE_TOP) * 1000
    follow = bz_after > 2.0
    stuck += follow
    print(f"[rel] {i:2d} J4 {math.degrees(j4):+7.1f} deg, 간격 {g_before:.3f} mm, 잡기 {ok} | 끈 뒤 {st_after_off} 잡은 것 {objs} "
          f"| 올라간 뒤 보드 높이 {bz_after:+.2f} mm {'<-- 따라 올라감' if follow else ''}")
print(f"[rel] 따라 올라간 횟수 {stuck} / {args.n}")
app.close()
