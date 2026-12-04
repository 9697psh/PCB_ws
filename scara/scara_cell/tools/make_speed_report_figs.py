"""3단계 속도 실험 보고서 그림: 교체 속도 전후 비교 + 사이클 천장. 실행: python3 -I tools/make_speed_report_figs.py"""
import json, shutil
from pathlib import Path
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
F = "/usr/share/fonts/truetype/nanum/NanumGothic.ttf"; fm.fontManager.addfont(F)
plt.rcParams.update({"font.family": fm.FontProperties(fname=F).get_name(), "axes.unicode_minus": False, "font.size": 9.5})
CELL = Path(__file__).resolve().parents[1]; L = CELL / "test_logs"; OUT = CELL / "docs" / "speed_report"
old = json.loads((L / "20261203_speed_sweep_partial/summary.json").read_text())
new = json.loads((L / "20261203_speed_sweep_xch1.0/summary.json").read_text())
for f in ["fig_throughput_yield.png", "fig_failures.png"]:
    shutil.copy(L / "20261203_speed_sweep_xch1.0" / f, OUT / f)
# 1) 교체 속도 전후
keys = [k for k in new if k in old]
fig, ax = plt.subplots(figsize=(7.6, 2.9)); x = np.arange(len(keys)); w = 0.38
b1 = ax.bar(x - w / 2, [old[k]["tput"] for k in keys], w, color="#9aa7ae", label="교체 0.40 m/s (이전)")
b2 = ax.bar(x + w / 2, [new[k]["tput"] for k in keys], w, color="#2f6f8f", label="교체 1.00 m/s (수정)")
for b in list(b1) + list(b2):
    ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.4, f"{b.get_height():.0f}", ha="center", fontsize=8.5)
ax.set_xticks(x, [f"벨트 {new[k]['v']}\n로봇 {new[k]['s']}배" for k in keys], fontsize=8.5)
ax.set_ylabel("놓음 [장/분]"); ax.set_ylim(0, 42); ax.legend(frameon=False, fontsize=8.5, ncol=2, loc="upper left")
ax.spines[["top", "right"]].set_visible(False); fig.tight_layout(); fig.savefig(OUT / "fig_exchange_compare.png", dpi=180); plt.close(fig)
# 2) 천장: 로봇 배율별 집기~놓기 시간과 처리량
fig, axs = plt.subplots(1, 2, figsize=(7.6, 2.8))
cols = {1.0: "#2f6f8f", 1.5: "#d89a2b", 2.0: "#c4532b"}
for s in (1.0, 1.5, 2.0):
    ks = [k for k in new if new[k]["s"] == s]
    axs[0].plot([new[k]["v"] for k in ks], [new[k]["p2r_mean"] for k in ks], "o-", color=cols[s], label=f"로봇 {s}배")
    axs[1].plot([new[k]["v"] for k in ks], [new[k]["tput"] for k in ks], "o-", color=cols[s], label=f"로봇 {s}배")
    cap = np.mean([60 / new[k]["p2r_mean"] for k in ks if new[k]["v"] >= 0.16])
    axs[1].axhline(cap, ls=":", color=cols[s], lw=1)
axs[0].set_ylabel("집기~놓기 평균 [s]"); axs[1].set_ylabel("놓음 [장/분]")
axs[1].text(0.08, 44, "점선 = 60 / 집기~놓기 시간 (쉬지 않을 때 상한)", fontsize=8)
for a in axs:
    a.set_xlabel("벨트 속도 [m/s]"); a.grid(alpha=0.3); a.spines[["top", "right"]].set_visible(False); a.legend(frameon=False, fontsize=8)
axs[1].set_ylim(0, 48)
fig.tight_layout(); fig.savefig(OUT / "fig_ceiling.png", dpi=180); plt.close(fig)
(OUT / "numbers.json").write_text(json.dumps(dict(old=old, new=new), ensure_ascii=False, indent=1))
print("ok")
