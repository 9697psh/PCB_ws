"""3단계 속도 실험표 집계 (시스템 python3): test_logs/*_sweep_v*_s* -> 표(SUMMARY.md) + 그래프
실행: python3 -I tools/speed_sweep_summary.py [출력 폴더 이름] [폴더 글롭, 기본 *_sweep_v*_s*]"""
import json
import re
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm

FONT = "/usr/share/fonts/truetype/nanum/NanumGothic.ttf"
fm.fontManager.addfont(FONT)
plt.rcParams.update({"font.family": fm.FontProperties(fname=FONT).get_name(), "axes.unicode_minus": False, "font.size": 10})
L = Path(__file__).resolve().parents[1] / "test_logs"
out = L / (sys.argv[1] if len(sys.argv) > 1 else "20261203_speed_sweep")
out.mkdir(exist_ok=True)

rows = {}
for d in sorted(L.glob(sys.argv[2] if len(sys.argv) > 2 else "*_sweep_v*_s*")):
    m = re.search(r"sweep_v([\d.]+)_s([\d.]+)$", d.name)
    if not m or not (d / "report.json").exists():
        continue
    v, s = float(m.group(1)), float(m.group(2))
    r = json.loads((d / "report.json").read_text())
    S, R, F = r["summary"], r["rows"], r.get("grip_fails", [])
    T = S["sim_time_s"]
    chk = [x["check"] for x in R if x.get("check")]
    why = {}
    for f in F:
        why[f.get("why", "?")] = why.get(f.get("why", "?"), 0) + 1
    p2r = [x["pick_to_release_s"] for x in R]
    cyc = [x["cycle_s"] for x in R if x.get("cycle_s")]
    rows[(v, s)] = dict(folder=d.name, v=v, s=s, spawned=S["spawned"], feed_per_min=round(S["spawned"] / T * 60, 1),
                        placed=S["placed"], missed=S["missed"], tput=S["throughput_per_min"],
                        yield_=round(S["placed"] / max(1, S["placed"] + S["missed"] + len(F)), 3),
                        seal=why.get("seal", 0), no_grip=why.get("no_grip", 0), partial=why.get("partial", 0),
                        place_bad=sum(1 for c in chk if c["xy_err_mm"] > 0.3 and abs(c["z_err_mm"]) <= 1.0),
                        stuck=sum(1 for c in chk if abs(c["z_err_mm"]) > 1.0),
                        place_err_med=round(float(np.median([c["xy_err_mm"] for c in chk])), 3) if chk else None,
                        cyc_med=round(float(np.median(cyc)), 2) if cyc else None,
                        p2r_mean=round(float(np.mean(p2r)), 2) if p2r else None,
                        util=round(float(np.sum(p2r)) / T, 2) if p2r else None)
if not rows:
    sys.exit("실험 기록이 없다")
V = sorted({k[0] for k in rows}); S = sorted({k[1] for k in rows})

hdr = ("| 벨트 m/s | 로봇 배율 | 투입 /분 | 놓음 /분 | 수율 | 놓침 | 밀봉 실패 | 안 붙음 | 부분 | 놓은 오차>0.3 mm | 놓기 실패(따라 올라감) "
       "| 사이클 중앙값 s | 집기~놓기 평균 s | 로봇 가동률 | 폴더 |\n|" + "---|" * 15 + "\n")
lines = []
for v in V:
    for s in S:
        x = rows.get((v, s))
        if x:
            lines.append(f"| {v} | {s} | {x['feed_per_min']} | **{x['tput']}** | {x['yield_']:.0%} | {x['missed']} | {x['seal']} | {x['no_grip']} | "
                         f"{x['partial']} | {x['place_bad']} | {x['stuck']} | {x['cyc_med']} | {x['p2r_mean']} | {x['util']} | `{x['folder']}` |")
md = ["# 3단계: 벨트 속도 x 로봇 속도 실험표", "",
      "조건: 한 프로세스 버전, 실제 흡착(Surface Gripper, 60 kPa, 밀봉 검사 ±0.5 mm), 정답값 비전 + 잡음 0.3 mm, 시드 1, 60 s.",
      "벨트 위 PCB 간격 약 0.17 m 유지 (투입 간격 = 0.17/v x 0.88~1.12). 로봇 배율 = 관절 최대 속도·가속도(가정값)와 물리 속도 상한에 곱함.",
      "수율 = 놓음 / (놓음 + 놓침 + 흡착 실패). 로봇 가동률 = 집기~놓기 시간 합 / 전체 시간.", "", hdr + "\n".join(lines), ""]
(out / "SUMMARY.md").write_text("\n".join(md), encoding="utf-8")
(out / "summary.json").write_text(json.dumps({f"{k[0]}_{k[1]}": x for k, x in rows.items()}, ensure_ascii=False, indent=1))

cols = {1.0: "#2f6f8f", 1.5: "#d89a2b", 2.0: "#c4532b"}
fig, axs = plt.subplots(1, 2, figsize=(9.6, 3.4))
for s in S:
    xs = [rows[(v, s)]["feed_per_min"] for v in V if (v, s) in rows]
    axs[0].plot(xs, [rows[(v, s)]["tput"] for v in V if (v, s) in rows], "o-", color=cols.get(s, "k"), label=f"로봇 {s}배")
    axs[1].plot([v for v in V if (v, s) in rows], [rows[(v, s)]["yield_"] * 100 for v in V if (v, s) in rows], "o-", color=cols.get(s, "k"), label=f"로봇 {s}배")
mx = max(x["feed_per_min"] for x in rows.values())
axs[0].plot([0, mx], [0, mx], ls="--", c="#aaa", lw=1, label="투입 = 처리 (놓침 0)")
axs[0].set_xlabel("투입량 [장/분]"); axs[0].set_ylabel("처리량 (놓음) [장/분]"); axs[0].legend(frameon=False, fontsize=8.5)
axs[1].set_xlabel("벨트 속도 [m/s]"); axs[1].set_ylabel("수율 [%]"); axs[1].set_ylim(0, 105); axs[1].legend(frameon=False, fontsize=8.5)
for a in axs:
    a.grid(alpha=0.3); a.spines[["top", "right"]].set_visible(False)
fig.tight_layout(); fig.savefig(out / "fig_throughput_yield.png", dpi=180); plt.close(fig)

fig, ax = plt.subplots(figsize=(9.6, 3.2))
labels, parts = [], {"놓침(벨트 끝)": [], "밀봉 실패": [], "안 붙음": [], "부분 흡착": [], "놓은 오차>0.3": [], "놓기 실패": []}
for v in V:
    for s in S:
        x = rows.get((v, s))
        if not x:
            continue
        labels.append(f"{v}\n{s}배")
        for k, key in zip(parts, ["missed", "seal", "no_grip", "partial", "place_bad", "stuck"]):
            parts[k].append(x[key])
bottom = np.zeros(len(labels))
for (k, vals), c in zip(parts.items(), ["#9a9a9a", "#c4532b", "#7a4fa0", "#d89a2b", "#2f6f8f", "#1d262c"]):
    ax.bar(range(len(labels)), vals, bottom=bottom, label=k, color=c); bottom += np.array(vals)
ax.set_xticks(range(len(labels)), labels, fontsize=8); ax.set_ylabel("개수 (60 s)"); ax.set_xlabel("벨트 m/s / 로봇 배율")
ax.legend(ncol=6, fontsize=8, frameon=False, loc="upper left"); ax.spines[["top", "right"]].set_visible(False)
fig.tight_layout(); fig.savefig(out / "fig_failures.png", dpi=180); plt.close(fig)
print("\n".join(md))
