"""2모듈 그리퍼 판단 기준 보고서 그림. 실행: python3 -I tools/make_dual_report_figs.py"""
import glob, json, math, shutil
from pathlib import Path
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from PIL import Image
F = "/usr/share/fonts/truetype/nanum/NanumGothic.ttf"; fm.fontManager.addfont(F)
plt.rcParams.update({"font.family": fm.FontProperties(fname=F).get_name(), "axes.unicode_minus": False, "font.size": 9.5})
CELL = Path(__file__).resolve().parents[1]; L = CELL / "test_logs"; OUT = CELL / "docs" / "dual_report"
OUT.mkdir(parents=True, exist_ok=True)
def last(pat): return Path(sorted(glob.glob(str(L / pat)))[-1])
def rep(pat): return json.loads((last(pat) / "report.json").read_text())
runs = [("모듈 하나만\n(한 장 그리퍼 방식)", "*_dual_cmp_one_60s"), ("두 모듈 한 장씩\n(영상 방식)", "*_dual_cmp_seq_60s"),
        ("동시 집기\n컵 A Ø6, 허용 1.0", "*_dual_cmp_pair_60s"), ("동시 집기\n컵 A Ø5, 허용 1.6", "*_dual_cup5_tol16_60s")]
S = [(n, rep(p)["summary"]) for n, p in runs]
fig, ax = plt.subplots(figsize=(7.4, 2.9)); x = np.arange(len(S)); w = 0.26
for k, (key, lab, col) in enumerate([("placed", "놓음", "#2f8a5c"), ("missed", "놓침", "#9aa7ae"), ("grip_fail", "흡착 실패", "#c4532b")]):
    b = ax.bar(x + (k - 1) * w, [s[key] for _, s in S], w, color=col, label=lab)
    for r in b: ax.text(r.get_x() + r.get_width() / 2, r.get_height() + 0.3, f"{r.get_height():.0f}", ha="center", fontsize=8.5)
ax.set_xticks(x, [n for n, _ in S], fontsize=8.5); ax.set_ylabel("장 (60 s, 투입 30)"); ax.set_ylim(0, 26)
ax.legend(frameon=False, ncol=3, fontsize=8.5, loc="upper left"); ax.spines[["top", "right"]].set_visible(False)
fig.tight_layout(); fig.savefig(OUT / "fig_results.png", dpi=180); plt.close(fig)
# 짝 거리 오차: 틀어짐 -> 집는 점 옆 밀림
fig, axs = plt.subplots(1, 2, figsize=(7.4, 2.7))
th = np.linspace(-10, 10, 101)
axs[0].plot(th, 5.375 * np.sin(np.radians(th)), color="#c4532b", lw=2)
axs[0].set_xlabel("보드 틀어짐 [deg]"); axs[0].set_ylabel("집는 점 옆 밀림 [mm]"); axs[0].grid(alpha=0.3)
axs[0].set_title("밀림 = 5.375 mm x sin(틀어짐)", fontsize=9)
m6 = rep("*_dual_cmp_pair_60s")["pair_mismatch_mm"]; m5 = rep("*_dual_cup5_tol16_60s")["pair_mismatch_mm"]
axs[1].hist([m6, m5], bins=np.arange(0, 2.01, 0.2), color=["#9aa7ae", "#2f6f8f"], label=["Ø6 시험", "Ø5 시험"])
for v, c, t in [(1.0, "#c4532b", "허용 1.0 (Ø6)"), (1.6, "#2f8a5c", "허용 1.6 (Ø5)")]:
    axs[1].axvline(v, color=c, ls="--", lw=1.2); axs[1].text(v + 0.03, axs[1].get_ylim()[1] * 0.85, t, color=c, fontsize=8)
axs[1].set_xlabel("짝 거리 오차 |d - 31 mm| [mm]"); axs[1].set_ylabel("짝 수"); axs[1].legend(frameon=False, fontsize=8)
for a in axs: a.spines[["top", "right"]].set_visible(False)
fig.tight_layout(); fig.savefig(OUT / "fig_mismatch.png", dpi=180); plt.close(fig)
# 사진들
def jpg(src, dst, crop=None, w=1400):
    im = Image.open(src).convert("RGB")
    if crop: im = im.crop(crop)
    im.thumbnail((w, w)); im.save(OUT / dst, quality=85)
for v in ("v1", "v2", "v4"):
    jpg(CELL / "robot" / f"preview_dual_gripper_{v}.png", f"preview_{v}.jpg")
jpg(last("*_dual_drift_capture") / "capture" / "drift_sheet.jpg", "drift_sheet.jpg")
ok = sorted(glob.glob(str(last("*_dual_pair_capture") / "capture" / "ok_02_*" / "contact_sheet.jpg")))[-1]
jpg(ok, "pair_ok_sheet.jpg")
print("ok", [(n.replace(chr(10), " "), s["placed"], s["missed"], s["grip_fail"]) for n, s in S], len(m6), len(m5))
