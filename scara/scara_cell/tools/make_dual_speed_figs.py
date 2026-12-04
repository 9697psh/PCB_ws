"""5. 벨트·로봇 속도 실험 보고서에 넣을 2모듈 그림. 실행: python3 -I tools/make_dual_speed_figs.py"""
import glob, json, re, shutil
from pathlib import Path
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from PIL import Image
F = "/usr/share/fonts/truetype/nanum/NanumGothic.ttf"; fm.fontManager.addfont(F)
plt.rcParams.update({"font.family": fm.FontProperties(fname=F).get_name(), "axes.unicode_minus": False, "font.size": 9.5})
CELL = Path(__file__).resolve().parents[1]; L = CELL / "test_logs"; OUT = CELL / "docs" / "speed_report"
def load(pat):
    d = sorted(glob.glob(str(L / pat)))
    d = [x for x in d if (Path(x) / "report.json").exists()]
    return (json.loads((Path(d[-1]) / "report.json").read_text()), Path(d[-1])) if d else (None, None)
cfg = [("한 장씩 놓기, 지금 구역", "*_dualspd_r{s}_b0.08", "#9aa7ae"), ("한 장씩 놓기, 넓힌 구역", "*_dualspd_r{s}_b0.08_wide", "#d89a2b"),
       ("두 장 동시 놓기, 지금 구역", "*_pairplace2_r{s}", "#2f6f8f"), ("두 장 동시 놓기, 넓힌 구역", "*_pairplace2_r{s}_wide", "#2f8a5c")]
speeds = ["1.0", "1.5", "2.0"]
table = {}
fig, axs = plt.subplots(1, 2, figsize=(7.6, 3.0)); x = np.arange(3); w = 0.2
for k, (lab, pat, col) in enumerate(cfg):
    vals, miss = [], []
    for s in speeds:
        r, d = load(pat.format(s=s))
        vals.append(r["summary"]["placed"]); miss.append(r["summary"]["missed"])
        table[(lab, s)] = dict(r["summary"], folder=d.name)
    b = axs[0].bar(x + (k - 1.5) * w, vals, w, color=col, label=lab)
    for r_ in b: axs[0].text(r_.get_x() + r_.get_width() / 2, r_.get_height() + 0.3, f"{r_.get_height():.0f}", ha="center", fontsize=7.5)
    axs[1].bar(x + (k - 1.5) * w, miss, w, color=col)
axs[0].set_ylabel("놓음 (60 s, 투입 30)"); axs[0].set_ylim(0, 33); axs[1].set_ylabel("놓침")
for a in axs:
    a.set_xticks(x, [f"로봇 {s}배" for s in speeds]); a.spines[["top", "right"]].set_visible(False)
axs[0].legend(frameon=False, fontsize=7.2, loc="lower left", ncol=1)
fig.tight_layout(); fig.savefig(OUT / "fig_dual_speed.png", dpi=180); plt.close(fig)
# 타임라인: 패널 하나 (15~26 s) 한 장씩(2배, 지금 구역) vs 동시 놓기(2배, 넓힌 구역)
fig, ax = plt.subplots(figsize=(7.6, 2.6))
for row, (lab, pat) in enumerate([("한 장씩 놓기 · 2배 · 지금 구역", "*_dualspd_r2.0_b0.08"), ("두 장 동시 놓기 · 2배 · 넓힌 구역", "*_pairplace2_r2.0_wide")]):
    r, d = load(pat); yv = 1 - row
    for j in r["jobs"]:
        if 14 < j["t"] < 26: ax.plot(j["t"], yv + 0.18, "v", color="#1d262c", ms=6)
    for x_ in r["rows"]:
        if 14 < x_["t_release"] < 27:
            ax.plot(x_["t_grip"], yv, "o", color="#2f6f8f", ms=6)
            ax.plot(x_["t_release"], yv, "s", color="#2f8a5c" if x_.get("place_kind") == "pair" else "#d89a2b", ms=6)
    for l in (d / "cell_events.log").read_text().splitlines():
        m = re.search(r"PCB (\d+) 놓침 \(벨트 끝, t=([\d.]+)", l)
        if m and 14 < float(m.group(2)) < 27:
            ax.plot(float(m.group(2)), yv, "x", color="#c4532b", ms=10, mew=2.5)
    ax.text(14.1, yv + 0.3, lab, fontsize=8.5)
ax.plot([], [], "v", color="#1d262c", label="집기 시작"); ax.plot([], [], "o", color="#2f6f8f", label="흡착")
ax.plot([], [], "s", color="#d89a2b", label="한 장 놓음"); ax.plot([], [], "s", color="#2f8a5c", label="두 장 놓음"); ax.plot([], [], "x", color="#c4532b", mew=2.5, label="놓침 (벨트 끝)")
ax.set_ylim(-0.6, 1.6); ax.set_yticks([]); ax.set_xlabel("시간 [s] (패널 2 가 지나가는 구간)"); ax.legend(frameon=False, fontsize=7.5, ncol=5, loc="lower center", bbox_to_anchor=(0.5, -0.55))
ax.spines[["top", "right", "left"]].set_visible(False)
fig.tight_layout(); fig.savefig(OUT / "fig_dual_timeline.png", dpi=180); plt.close(fig)
# 사진: 두 장 동시 놓기 장면 (앞 실행 장면 기록), 새 트레이
cs = sorted(glob.glob(str(L / "*_pairplace_capture" / "capture" / "ok_02_*" / "contact_sheet.jpg")))
if cs:
    im = Image.open(cs[-1]).convert("RGB"); im.thumbnail((1400, 1400)); im.save(OUT / "dual_pair_place_sheet.jpg", quality=85)
_, d = load("*_pairplace2_r2.0_wide")
for n in ("container_full", "carry"):
    if (d / "scene" / f"{n}.png").exists():
        im = Image.open(d / "scene" / f"{n}.png").convert("RGB"); im.thumbnail((1200, 1200)); im.save(OUT / f"dual_{n}.jpg", quality=85)
rows = {f"{k[0]} | {k[1]}": {kk: v.get(kk) for kk in ("placed", "missed", "grip_fail", "placed_pair", "placed_single", "jobs_pair", "pair_both_ok", "cycle_mean_s", "place_xy_err_max_mm", "release_retries", "folder")} for k, v in table.items()}
(OUT / "numbers_dual.json").write_text(json.dumps(rows, ensure_ascii=False, indent=1))
print(json.dumps(rows, ensure_ascii=False, indent=0)[:3000])
