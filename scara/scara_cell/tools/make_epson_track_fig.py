"""Epson 보고서 4장 그림: 접근(5차) + 따라가기 한 사이클 (피커 노드와 같은 계산, 현재 시간값)
실행: cd ~/scara_cell && python3 tools/make_epson_track_fig.py
출력: docs/epson_report/fig_track_profile.png, docs/epson_report/track_example.json (보고서의 계산 예)"""
import json, math, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
import cell_config as C, scara_kin as K

T_DOWN, T_HOLD, T_UP = 0.14, 0.15, 0.12            # ros/scara_picker_node.py:40 과 같은 값
OUT = Path(__file__).resolve().parents[1] / "docs/epson_report"
v = C.BELT_SPEED; PCB_Z = C.BELT_TOP_Z + C.PCB_BOTTOM_BELOW_ORIGIN
rel0 = K.ideal_rel(); y0b = (C.BELT_Y[0] + C.BELT_Y[1]) / 2; yaw = math.radians(90)
def board(t): return np.array([-0.28 + v * t, y0b, PCB_Z, yaw])
def up(p, dz=C.TRAVEL_CLEAR): p = np.array(p, float); p[2] += dz; return p
def smooth(x): x = min(max(x, 0), 1); return 10 * x**3 - 15 * x**4 + 6 * x**5
q_s = K.ik(up(K.tcp_for_board(np.array([C.PICK_WINDOW_X[0] + 0.02, y0b, PCB_Z, math.radians(-30)]), rel0)), np.array([0.6, 1.0, 0, 0]))
t_s = 0.0
x_now = board(t_s)[0]
t_enter = t_s + max(0.0, (C.PICK_WINDOW_X[0] - x_now) / v)
T, it = 0.4, []
for _ in range(6):
    t_i = max(t_s + T, t_enter)
    q_i = K.ik(up(K.tcp_for_board(board(t_i), rel0)), q_s)
    T_mj = K.min_jerk_duration(q_s, q_i)
    T_need = T_mj * 1.15 + 0.03
    it.append(dict(t_i=round(t_i, 4), T_mj=round(T_mj, 4), T_need=round(T_need, 4), x_board=round(float(board(t_i)[0]), 4)))
    if t_i - t_s >= T_need - 1e-3: break
    T = T_need
q_h = K.ik(up(K.tcp_for_board(board(t_i + 0.01), rel0)), q_i); qd_i = (q_h - q_i) / 0.01
t_end = t_i + T_DOWN + T_HOLD + T_UP
ex = dict(board_x0=-0.28, v=v, t_enter=round(t_enter, 4), iterations=it, q_s=np.round(q_s, 4).tolist(), q_i=np.round(q_i, 4).tolist(),
          qd_i=np.round(qd_i, 4).tolist(), t_end=round(t_end, 4), x_end=round(float(board(t_end)[0]), 4), window=list(C.PICK_WINDOW_X),
          dq=np.round(np.abs(q_i - q_s), 4).tolist())
f = K.quintic(q_s, np.zeros(4), q_i, qd_i, t_i - t_s)
def dz(tau):
    if tau <= T_DOWN: return C.TRAVEL_CLEAR * (1 - smooth(tau / T_DOWN))
    if tau <= T_DOWN + T_HOLD: return 0.0
    return C.TRAVEL_CLEAR * smooth((tau - T_DOWN - T_HOLD) / T_UP)
R, prev = [], q_i
for t in np.arange(0, t_end + 1e-9, 0.005):
    if t <= t_i: q = f(t)[0]
    else: q = K.ik(up(K.tcp_for_board(board(t), rel0), dz(t - t_i)), prev); prev = q
    tcp = K.fk(q); g = K.tcp_for_board(board(t), rel0)
    R.append(dict(t=float(t), tcp_x=float(tcp[0]), dz=(tcp[2] - g[2]) * 1000, grasp_x=float(g[0]), j4=math.degrees(q[3])))
for i in range(len(R)):
    a, b = R[max(i - 1, 0)], R[min(i + 1, len(R) - 1)]
    R[i]["vx"] = (b["tcp_x"] - a["tcp_x"]) / (b["t"] - a["t"])
ex["vx_at_t_i"] = round(min(R, key=lambda r: abs(r["t"] - t_i))["vx"], 4)
(OUT / "track_example.json").write_text(json.dumps(ex, indent=1))

F = "/usr/share/fonts/truetype/nanum/NanumGothic.ttf"; fm.fontManager.addfont(F)
plt.rcParams.update({"font.family": fm.FontProperties(fname=F).get_name(), "axes.unicode_minus": False, "font.size": 9.5})
t = np.array([r["t"] for r in R]); ti = t_i
fig, axs = plt.subplots(4, 1, figsize=(7.2, 6.4), sharex=True)
spec = [("TCP x [m]", [("tcp_x", "TCP", "#c4532b", "-"), ("grasp_x", "집는 지점 (보드와 함께 이동)", "#2f8a5c", "--")]),
        ("x 속도 [m/s]", [("vx", "TCP", "#c4532b", "-")]), ("보드 위 높이 [mm]", [("dz", "TCP - 집는 높이", "#c4532b", "-")]),
        ("J4 [deg]", [("j4", "J4", "#c4532b", "-")])]
bands = [(0, ti, "#eef2f4"), (ti, ti + T_DOWN, "#e3ecf1"), (ti + T_DOWN, ti + T_DOWN + T_HOLD, "#eef2f4"), (ti + T_DOWN + T_HOLD, t_end, "#e3ecf1")]
for ax, (yl, lines) in zip(axs, spec):
    for a, b, c in bands: ax.axvspan(a, b, color=c, lw=0)
    for key, lab, col, ls in lines: ax.plot(t, [r[key] for r in R], ls, color=col, lw=2, label=lab)
    if key == "vx": ax.axhline(v, ls="--", color="#2f8a5c", lw=1.5, label=f"벨트 {v:.2f} m/s")
    ax.axvline(ti, color="k", lw=0.8, ls=":"); ax.set_ylabel(yl); ax.legend(fontsize=8, frameon=False, loc="best")
    ax.spines[["top", "right"]].set_visible(False)
for x, lab in [(ti / 2, "접근 (5차 궤적)"), (ti + T_DOWN / 2, f"내려감 {T_DOWN}s"), (ti + T_DOWN + T_HOLD / 2, f"흡착 {T_HOLD}s"), (ti + T_DOWN + T_HOLD + T_UP / 2, f"올라옴 {T_UP}s")]:
    axs[0].text(x, axs[0].get_ylim()[1], lab, ha="center", va="bottom", fontsize=8.5)
axs[-1].set_xlabel(f"시간 [s]  (점선 = 만나는 순간 t_i = {ti:.3f} s)")
fig.tight_layout(); fig.savefig(OUT / "fig_track_profile.png", dpi=180)
print(json.dumps(ex, indent=1))

# 계산 예 B: Epson 흐름처럼 부품이 이미 구역 안(x = -0.20 m)에 있을 때 시작하면 반복이 어떻게 도는가
def board_b(t): return np.array([-0.20 + v * t, y0b, PCB_Z, yaw])
T, itb = 0.4, []
t_enter_b = max(0.0, (C.PICK_WINDOW_X[0] - board_b(0)[0]) / v)
for _ in range(6):
    t_ib = max(T, t_enter_b)
    q_ib = K.ik(up(K.tcp_for_board(board_b(t_ib), rel0)), q_s)
    T_mj = K.min_jerk_duration(q_s, q_ib); T_need = T_mj * 1.15 + 0.03
    itb.append(dict(t_i=round(t_ib, 4), T_mj=round(T_mj, 4), T_need=round(T_need, 4), x_board=round(float(board_b(t_ib)[0]), 4)))
    if t_ib >= T_need - 1e-3: break
    T = T_need
t_end_b = t_ib + T_DOWN + T_HOLD + T_UP
ex["example_b"] = dict(board_x0=-0.20, t_enter=t_enter_b, iterations=itb, t_end=round(t_end_b, 4), x_end=round(float(board_b(t_end_b)[0]), 4))
(OUT / "track_example.json").write_text(json.dumps(ex, indent=1))
print("B:", json.dumps(ex["example_b"]))
