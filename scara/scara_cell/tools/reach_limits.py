"""상류·하류 한계 계산: 벨트 위 각 점에서 로봇이 집기 자세(보드 위 30 mm, 집는 높이)에 닿는지 IK 로 확인.
실행: python3 -I tools/reach_limits.py [출력 폴더]  -> reach_limits.json, fig_reach.png"""
import json, math, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
import cell_config as C, scara_kin as K
F = "/usr/share/fonts/truetype/nanum/NanumGothic.ttf"; fm.fontManager.addfont(F)
plt.rcParams.update({"font.family": fm.FontProperties(fname=F).get_name(), "axes.unicode_minus": False, "font.size": 9.5})
OUT = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(".")
OUT.mkdir(parents=True, exist_ok=True)
PCB_Z = C.BELT_TOP_Z + C.PCB_BOTTOM_BELOW_ORIGIN
rel0 = K.ideal_rel()
YC = (C.BELT_Y[0] + C.BELT_Y[1]) / 2
YS = [YC - C.SPAWN_JITTER_Y, YC, YC + C.SPAWN_JITTER_Y]            # 보드가 올 수 있는 폭 방향 범위 (투입 흐트러짐 ±25 mm)
YAWS = [math.radians(a) for a in (0, 90, 180, 270)]                  # 보드 방향 4 가지 (±15° 는 J4 가 덮는다)
xs = np.round(np.arange(-0.40, 0.125, 0.0025), 4)
near = np.array([0.6, 1.0, 0.0, 0.0])
def reach(x, y):
    ok = 0
    for yaw in YAWS:
        b = np.array([x, y, PCB_Z, yaw])
        t = K.tcp_for_board(b, rel0)
        q_dn = K.ik(t, near)
        q_up = K.ik(t + np.array([0, 0, C.TRAVEL_CLEAR, 0]), near)
        ok += q_dn is not None and q_up is not None
    return ok / len(YAWS)
grid = {round(y, 4): [reach(x, y) for x in xs] for y in YS}
lim = {}
for y, r in grid.items():
    full = [x for x, v in zip(xs, r) if v == 1.0]
    lim[y] = (min(full), max(full)) if full else (None, None)
x_up = max(v[0] for v in lim.values())                 # 모든 폭 위치·방향에서 닿는 가장 상류
x_dn_reach = min(v[1] for v in lim.values())
belt_end = C.BELT_X[1] - C.BELT_END_MARGIN
MARGIN = 0.005
res = dict(y_checked=[round(y, 4) for y in YS], reach_per_y={str(k): v for k, v in lim.items()}, x_up_reach=float(x_up), x_down_reach=float(x_dn_reach),
           belt_end_usable=belt_end, margin=MARGIN, current_window=list(C.PICK_WINDOW_X),
           suggested_window=[round(float(x_up) + MARGIN, 3), round(min(float(x_dn_reach), belt_end) - MARGIN, 3)])
(OUT / "reach_limits.json").write_text(json.dumps(res, indent=1))
print(json.dumps(res, indent=1))
fig, ax = plt.subplots(figsize=(7.6, 2.9))
for y, r in grid.items():
    ax.plot(xs, np.array(r) * 100, lw=2, label=f"y = {y * 1000:.0f} mm")
for v, lab, c, yy in [(C.PICK_WINDOW_X[0], "지금 상류", "#9aa7ae", 104), (C.PICK_WINDOW_X[1], "지금 하류", "#9aa7ae", 104),
                  (res["suggested_window"][0], "계산 상류", "#2f8a5c", 88), (res["suggested_window"][1], "계산 하류", "#2f8a5c", 88)]:
    ax.axvline(v, color=c, ls="--", lw=1.2); ax.text(v + 0.004, yy, lab, color=c, fontsize=8, ha="left")
ax.axvspan(belt_end, xs[-1], color="#f3d9d0", lw=0); ax.text(belt_end + 0.003, 50, "벨트 끝", fontsize=8, color="#c4532b")
ax.set_xlabel("벨트 위 x [m] (로봇 베이스 기준, +x = 하류)"); ax.set_ylabel("닿는 보드 방향 [%]"); ax.set_ylim(0, 112)
ax.legend(frameon=False, fontsize=8, loc="lower left"); ax.spines[["top", "right"]].set_visible(False)
fig.tight_layout(); fig.savefig(OUT / "fig_reach.png", dpi=180)
