"""카메라 보정·상하류 한계 보고서 그림. 실행: python3 -I tools/make_calib_report_figs.py"""
import glob, json, math, shutil, subprocess, sys
from pathlib import Path
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from PIL import Image
F = "/usr/share/fonts/truetype/nanum/NanumGothic.ttf"; fm.fontManager.addfont(F)
plt.rcParams.update({"font.family": fm.FontProperties(fname=F).get_name(), "axes.unicode_minus": False, "font.size": 9.5})
CELL = Path(__file__).resolve().parents[1]; L = CELL / "test_logs"; OUT = CELL / "docs" / "calib_report"; OUT.mkdir(parents=True, exist_ok=True)
CAL = Path(sorted(glob.glob(str(L / "*_camera_calibration")))[-1])
R = json.loads((CAL / "calib_result.json").read_text())
def jpg(src, dst, w=1280):
    im = Image.open(src).convert("RGB"); im.thumbnail((w, w)); im.save(OUT / dst, quality=85)
for f in ("plate_1p6mm_1_plate", "plate_1p6mm_2_two_parts", "plate_1p6mm_2_teach_1", "plate_1p6mm_2_teach_up", "plate_1p6mm_2_teach_down", "plate_1p6mm_3_verify", "plate_0p3mm_1_plate", "scene_overview"):
    jpg(CAL / f"{f}.png", f"{f}.jpg")
# 1) 검증 오차: 설계값 / 보정값 / 정답 x 표적 높이 2 가지
V = R["variants"]
fig, ax = plt.subplots(figsize=(7.4, 2.8)); w = 0.26; x = np.arange(3)
for k, (var, lab, col) in enumerate([("plate_0p3mm", "표적 높이 0.3 mm (보드 윗면과 다름)", "#d89a2b"), ("plate_1p6mm", "표적 높이 1.6 mm (보드 윗면과 같음)", "#2f6f8f")]):
    vv = V[var]["verify"]
    m = [vv[n]["mean_mm"] for n in ("design", "calibrated", "truth")]; mx = [vv[n]["max_mm"] for n in ("design", "calibrated", "truth")]
    b = ax.bar(x + (k - 0.5) * w, m, w, color=col, label=lab)
    ax.errorbar(x + (k - 0.5) * w, m, yerr=[np.zeros(3), np.array(mx) - np.array(m)], fmt="none", ecolor="#333", capsize=3, lw=1)
    for r_, v_ in zip(b, m): ax.text(r_.get_x() + r_.get_width() / 2, v_ + 0.25, f"{v_:.2f}", ha="center", fontsize=8)
ax.set_yscale("symlog", linthresh=1.0); ax.set_ylim(0, 30)
ax.set_xticks(x, ["설계값 그대로\n(설치 오차 모름)", "보정 결과", "정답 카메라\n(참고)"]); ax.set_ylabel("보드 위치 오차 [mm]\n(막대 평균, 선 최대)")
ax.legend(frameon=False, fontsize=8); ax.spines[["top", "right"]].set_visible(False)
fig.tight_layout(); fig.savefig(OUT / "fig_verify.png", dpi=180); plt.close(fig)
# 2) 오차 화살표 지도 (설계값 vs 보정값, 1.6 mm)
P = V["plate_1p6mm"]["verify_points"]
fig, axs = plt.subplots(1, 2, figsize=(7.4, 3.0), sharey=True)
for a, (n, t, sc) in zip(axs, [("design", "설계값 그대로 (오차 1 mm -> 화살표 2 mm)", 0.002), ("calibrated", "보정 결과 (오차 1 mm -> 화살표 40 mm, 20 배 크게)", 0.04)]):
    pts = P[n]
    a.quiver([p["x"] for p in pts], [p["y"] for p in pts], [p["ex_mm"] for p in pts], [p["ey_mm"] for p in pts], angles="xy", scale_units="xy", scale=1 / sc, color="#c4532b", width=0.006)
    a.scatter([p["x"] for p in pts], [p["y"] for p in pts], s=10, color="#1d262c")
    for p in pts: a.text(p["x"], p["y"] + 0.006, f"{math.hypot(p['ex_mm'], p['ey_mm']):.1f}" if n == "design" else f"{math.hypot(p['ex_mm'], p['ey_mm']):.2f}", fontsize=7, ha="center")
    a.set_title(t, fontsize=9); a.set_xlabel("x [m] (벨트 방향)"); a.set_xlim(-0.83, -0.36); a.set_ylim(-0.29, -0.14); a.grid(alpha=0.3)
axs[0].set_ylabel("y [m]")
fig.tight_layout(); fig.savefig(OUT / "fig_error_map.png", dpi=180); plt.close(fig)
# 3) 큐 위치 어긋남
Q = R["queue_drift"]; pts = Q["points"]
fig, ax = plt.subplots(figsize=(7.4, 2.5))
s = np.array([p["s_mm"] for p in pts]); xt = np.array([p["x_true"] for p in pts])
ax.plot(xt, s - s.mean(), "o-", color="#2f6f8f")
ax.axhline(0, color="#999", lw=0.8); ax.set_xlabel("보드 실제 x [m] (시야 상류 끝 -> 하류 끝)"); ax.set_ylabel("큐 위치 - 평균 [mm]")
ax.set_title(f"같은 보드를 벨트를 따라 옮기며 찍었을 때 큐 위치(벨트 좌표) 흩어짐: 폭 {Q['spread_mm']:.2f} mm, 첫 검출 - 평균 {Q['first_minus_mean_mm']:+.2f} mm", fontsize=8.5)
ax.grid(alpha=0.3); ax.spines[["top", "right"]].set_visible(False)
fig.tight_layout(); fig.savefig(OUT / "fig_queue_drift.png", dpi=180); plt.close(fig)
# 4) 도달 범위와 한계
subprocess.run([sys.executable, "-I", str(CELL / "tools" / "reach_limits.py"), str(OUT)], check=True, capture_output=True)
# 5) 한계 비교 시험
rows = {}
for kind in ("cur", "new"):
    for v in ("0.12", "0.16", "0.24"):
        d = sorted(glob.glob(str(L / f"*_limits_{kind}_v{v}")))
        d = [x for x in d if (Path(x) / "report.json").exists()][-1]
        rows[(kind, v)] = dict(json.loads((Path(d) / "report.json").read_text())["summary"], folder=Path(d).name)
fig, axs = plt.subplots(1, 2, figsize=(7.4, 2.7)); x = np.arange(3); w = 0.36
for k, (kind, lab, col) in enumerate([("cur", "지금 (-0.240 ~ -0.030 m)", "#9aa7ae"), ("new", "도달 끝까지 (-0.242 ~ +0.085 m)", "#2f8a5c")]):
    b = axs[0].bar(x + (k - 0.5) * w, [rows[(kind, v)]["placed"] for v in ("0.12", "0.16", "0.24")], w, color=col, label=lab)
    for r_ in b: axs[0].text(r_.get_x() + r_.get_width() / 2, r_.get_height() + 0.3, f"{r_.get_height():.0f}", ha="center", fontsize=8)
    axs[1].bar(x + (k - 0.5) * w, [rows[(kind, v)]["cycle_mean_s"] for v in ("0.12", "0.16", "0.24")], w, color=col, label=lab)
axs[0].set_ylabel("놓음 (60 s)"); axs[1].set_ylabel("사이클 평균 [s]"); axs[1].set_ylim(1.9, 2.35)
for a in axs:
    a.set_xticks(x, ["벨트 0.12", "0.16", "0.24 m/s"]); a.spines[["top", "right"]].set_visible(False)
axs[0].legend(frameon=False, fontsize=7.5, loc="lower right"); axs[0].set_ylim(0, 32)
fig.tight_layout(); fig.savefig(OUT / "fig_limits.png", dpi=180); plt.close(fig)
(OUT / "numbers.json").write_text(json.dumps(dict(calib_folder=CAL.name, limits={f"{k}_{v}": r for (k, v), r in rows.items()}), ensure_ascii=False, indent=1, default=str))
print("ok", CAL.name)
