"""Epson 적용 결과 보고서용 그래프 (시스템 python3)"""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm

FONT = "/usr/share/fonts/truetype/nanum/NanumGothic.ttf"
fm.fontManager.addfont(FONT)
plt.rcParams.update({"font.family": fm.FontProperties(fname=FONT).get_name(), "axes.unicode_minus": False, "font.size": 10})
CELL = Path(__file__).resolve().parents[1]; L = CELL / "test_logs"; OUT = CELL / "docs" / "epson_report"
RUNS = [("피커 노드\n(45번 평균, 미리 계획)", "20261203_154545_ros_vacuum_60s_j4fix", "#2f6f8f"),
        ("Epson 예제 흐름\n(처음 검출 바로 등록)", "20261203_162733_epson_emulator_vacuum_60s", "#c4532b"),
        ("Epson + 8번 평균 후 등록", "20261203_163139_epson_emulator_register8_60s", "#d89a2b")]
data = {}
for name, d, col in RUNS:
    r = json.load(open(L / d / "report.json")); ev = r["events"]; s = r["summary"]
    grips = [e for e in ev if e["event"] == "grip"]
    sf = [e for e in ev if e["event"] == "seal_fail"]
    placed = sorted(e["t"] for e in ev if e["event"] == "placed")
    data[name] = dict(col=col, s=s, vis=[e["vision_vs_truth"]["xy_mm"] for e in grips if e.get("vision_vs_truth")],
                      ok_off=[(e["seal"]["a"]["dx_mm"], e["seal"]["a"]["dy_mm"]) for e in grips if e.get("seal")],
                      fail_off=[(e["seal"]["a"]["dx_mm"], e["seal"]["a"]["dy_mm"]) for e in sf],
                      cyc=list(np.diff(placed)), partial=s.get("partial", 0))
# 1) 결과 막대
fig, ax = plt.subplots(figsize=(7.2, 3.0))
names = list(data); x = np.arange(len(names)); w = 0.26
for k, (key, lab, c) in enumerate([("placed", "놓음", "#3b8f5a"), ("missed", "놓침", "#9a9a9a"), ("seal_fail", "밀봉 실패", "#c4532b")]):
    vals = [data[n]["s"][key] for n in names]
    b = ax.bar(x + (k - 1) * w, vals, w, label=lab, color=c)
    ax.bar_label(b, fontsize=9, padding=2)
ax.set_xticks(x, names); ax.set_ylabel("개수 (투입 29장, 60 s)"); ax.set_ylim(0, 27)
ax.legend(ncol=3, frameon=False, loc="upper right"); ax.spines[["top", "right"]].set_visible(False)
fig.tight_layout(); fig.savefig(OUT / "fig_results.png", dpi=200); plt.close(fig)
# 2) 컵 A 중심 오프셋 산점도 (RP2040 중심 기준, 보드 좌표)
fig, axs = plt.subplots(1, 3, figsize=(7.4, 2.75), sharex=True, sharey=True)
for ax, n in zip(axs, names):
    d = data[n]
    ax.add_patch(plt.Rectangle((-0.5, -0.5), 1.0, 1.0, fill=True, color="#3b8f5a", alpha=0.12, lw=0))
    ax.add_patch(plt.Rectangle((-0.5, -0.5), 1.0, 1.0, fill=False, ec="#3b8f5a", lw=1.2, ls="--"))
    if d["ok_off"]:
        a = np.array(d["ok_off"]); ax.scatter(a[:, 0], a[:, 1], s=14, c="#2f6f8f", label="흡착 성공")
    if d["fail_off"]:
        a = np.array(d["fail_off"]); ax.scatter(a[:, 0], a[:, 1], s=22, marker="x", c="#c4532b", label="밀봉 실패")
    ax.set_title(n.replace("\n", " "), fontsize=8.5); ax.set_aspect("equal"); ax.set_xlim(-1.1, 1.1); ax.set_ylim(-1.1, 1.1)
    ax.axhline(0, c="#ccc", lw=0.6); ax.axvline(0, c="#ccc", lw=0.6)
axs[0].set_ylabel("dy [mm]"); [a.set_xlabel("dx [mm]") for a in axs]
axs[1].legend(fontsize=7.5, loc="lower center", frameon=False, ncol=2, bbox_to_anchor=(0.5, -0.02))
fig.tight_layout(); fig.savefig(OUT / "fig_seal_offsets.png", dpi=200); plt.close(fig)
# 3) 사이클 시간 분포
fig, ax = plt.subplots(figsize=(7.2, 2.4))
for i, n in enumerate(names):
    c = np.array(data[n]["cyc"]); jit = (np.random.default_rng(i).random(len(c)) - 0.5) * 0.25
    ax.scatter(c, np.full(len(c), i) + jit, s=12, color=data[n]["col"], alpha=0.8)
    ax.plot([np.median(c)] * 2, [i - 0.3, i + 0.3], color="k", lw=1.5)
    ax.text(c.max() + 0.15, i, f"중앙값 {np.median(c):.2f} s", va="center", fontsize=8.5)
ax.set_yticks(range(len(names)), [n.replace("\n", " ") for n in names], fontsize=8.5); ax.invert_yaxis()
ax.set_xlabel("연속으로 놓은 두 장 사이 시간 [s] (컨테이너 교체 포함)"); ax.spines[["top", "right"]].set_visible(False); ax.set_xlim(0, 14.5)
fig.tight_layout(); fig.savefig(OUT / "fig_cycles.png", dpi=200); plt.close(fig)
summary = {n.replace("\n", " "): dict(placed=d["s"]["placed"], missed=d["s"]["missed"], seal_fail=d["s"]["seal_fail"], partial=d["partial"],
           throughput=d["s"]["throughput_per_min"], cycle_mean=d["s"]["cycle_mean_s"], cyc_median=round(float(np.median(d["cyc"])), 2),
           vis_mean=round(float(np.mean(d["vis"])), 2), vis_max=max(d["vis"]),
           fail_offsets=d["fail_off"], place_err_max=d["s"]["place_xy_err_max_mm"], hold_drift=d["s"].get("hold_drift_max_mm")) for n, d in data.items()}
(OUT / "numbers.json").write_text(json.dumps(summary, ensure_ascii=False, indent=1))
print(json.dumps(summary, ensure_ascii=False, indent=1)[:1800])
