"""실험 결과 -> 발표용 그림 + 요약표.

실행 (시스템 python3, matplotlib 필요)
  python3 tools/plot_experiments.py experiments/sweep_A experiments/sweep_B --calib experiments/calib_C
결과: experiments/figures/
  fig_configs.png      배치별 컵 자리 (밀봉 가능 여부 표시)
  fig_success_map.png  배치 x 동작 x 흡착 세기 성공/실패 지도
  fig_min_dp.png       배치별 최소 흡착 세기 (낮을수록 여유가 크다)
  fig_force_vs_dp.png  흡착 세기 -> 컵 흡착력, 동작별 필요한 최대 힘
  fig_force_timeline*.png  시간에 따른 필요한 힘 vs 컵 흡착력 한계 (성공 / 떨어진 시행)
  fig_force_diagram.png    힘 도식 (옆 / 위)
  summary.md           표 (발표 자료에 붙여 넣기용)
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle

sys.path.insert(0, str(Path(__file__).resolve().parent))
import suction_configs as sc  # noqa: E402

plt.rcParams["font.family"] = ["NanumGothic", "Noto Sans CJK KR", "DejaVu Sans"]
ap = argparse.ArgumentParser()
ap.add_argument("sweeps", nargs="*", help="sweep 결과 폴더들")
ap.add_argument("--calib", default=None)
ap.add_argument("--cases", default=None, help="트러블슈팅 사례 결과 폴더 (suction_experiments.py --exp cases)")
ap.add_argument("--out", default=str(Path(__file__).resolve().parents[1] / "experiments" / "figures"))
args = ap.parse_args()
OUT = Path(args.out)
OUT.mkdir(parents=True, exist_ok=True)
COLORS = {"success": "#3a9d5d", "slip": "#e0a030", "no_grip": "#7a7a7a"}
LABEL = {"success": "성공", "slip": "미끄러짐", "no_grip": "못 잡음", "drop": "떨어짐"}


def color(outcome):
    return COLORS.get(outcome, "#d0453a")          # drop_* 는 빨강


rows = []
for d in args.sweeps:
    with open(Path(d) / "sweep.csv", encoding="utf-8") as f:
        rows += list(csv.DictReader(f))
configs = list(dict.fromkeys(r["config"] for r in rows)) or list(sc.CONFIGS)
md = ["# 흡착 실험 요약", ""]

# ---------------------------------------------------------------- 1) 배치도
n = len(configs)
fig, axs = plt.subplots(1, n, figsize=(2.3 * n, 5.2), squeeze=False)
for ax, cname in zip(axs[0], configs):
    cfg = sc.CONFIGS[cname]
    ax.add_patch(Rectangle((-10.5, -25.5), 21, 51, fc="#2f6b3a", ec="k", lw=0.6))
    for part, (cx, cy, w, l, _) in sc.PARTS.items():
        if part == "pcb" or (cfg.get("board") == "missing_rp2040" and part == "rp2040"):
            continue
        ax.add_patch(Rectangle((cx - w / 2, cy - l / 2), w, l, fc="#a8adb3" if part != "rp2040" else "#222", ec="k", lw=0.4))
    for x in sc.PIN_ROWS_X:
        ax.plot([x] * 20, [-24.13 + 2.54 * i for i in range(20)], "o", color="#d4af37", ms=1.5)
    for cup in cfg["cups"]:
        off = cup[0] in cfg.get("disable", [])
        ok = sc.seal_ok(cup, cfg.get("board", "normal"))
        ax.add_patch(Circle((cup[2], cup[3]), cup[4] / 2, fc="none", ec="#ff5a36" if ok else "#ff00ff", lw=1.8, ls="--" if off else "-"))
        for px, py in sc.ring_points(cup):
            ax.plot(px, py, ".", color="#ffd400", ms=3)
    ax.plot(0, sc.MID_Y, "x", color="w", ms=5)
    ax.set_xlim(-12, 12); ax.set_ylim(-27, 28); ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([])
    seals = [sc.seal_ok(c, cfg.get("board", "normal")) for c in cfg["cups"] if c[0] not in cfg.get("disable", [])]
    seal = "밀봉 가능" if all(seals) else ("일부 밀봉 불가" if any(seals) else "밀봉 불가")
    ax.set_title(f"{cname}\n{seal}", fontsize=8)
    ax.text(0, -27, cfg["note"], ha="center", va="top", fontsize=6.5, wrap=True)
fig.suptitle("컵 배치 (점선 = 꺼진 컵, 분홍 = 밀봉 불가, 노란 점 = 시뮬레이션 부착점, x = TCP)", fontsize=10)
fig.tight_layout(rect=(0, 0, 1, 0.93))
fig.savefig(OUT / "fig_configs.png", dpi=150)
plt.close(fig)

# ---------------------------------------------------------------- 2) 성공/실패 지도, 3) 최소 흡착 세기
if rows:
    dps = sorted({float(r["dp_kpa"]) for r in rows})
    motions = list(dict.fromkeys(r["motion"] for r in rows))
    get = {(r["config"], r["motion"], float(r["dp_kpa"])): r for r in rows}
    fig, axs = plt.subplots(1, len(configs), figsize=(2.6 * len(configs), 0.5 * len(motions) + 1.8), squeeze=False, sharey=True)
    for ax, cname in zip(axs[0], configs):
        for i, mo in enumerate(motions):
            for j, dp in enumerate(dps):
                r = get.get((cname, mo, dp))
                if r:
                    ax.add_patch(Rectangle((j, i), 0.95, 0.9, fc=color(r["outcome"])))
        ax.set_xlim(0, len(dps)); ax.set_ylim(0, len(motions))
        ax.set_xticks([j + 0.47 for j in range(len(dps))]); ax.set_xticklabels([f"{d:g}" for d in dps], fontsize=7)
        ax.set_yticks([i + 0.45 for i in range(len(motions))]); ax.set_yticklabels(motions, fontsize=7)
        ax.set_title(cname, fontsize=8); ax.set_xlabel("흡착 세기 (kPa)", fontsize=7)
    handles = [Rectangle((0, 0), 1, 1, fc=c) for c in ("#3a9d5d", "#e0a030", "#d0453a", "#7a7a7a")]
    fig.legend(handles, ["성공", "미끄러짐", "떨어짐", "못 잡음"], loc="upper right", fontsize=7, ncol=4)
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    fig.savefig(OUT / "fig_success_map.png", dpi=150)
    plt.close(fig)

    # 최소 흡착 세기: 그 값과 그보다 큰 모든 값에서 성공한 가장 작은 값 (없으면 표시 안 함)
    mind = {}
    for cname in configs:
        for mo in motions:
            best = None
            tested = [dp for dp in dps if (cname, mo, dp) in get]
            if not tested:
                mind[(cname, mo)] = "untested"
                continue
            for dp in sorted(tested, reverse=True):
                r = get.get((cname, mo, dp))
                if r and r["outcome"] == "success":
                    best = dp
                else:
                    break
            mind[(cname, mo)] = best
    fig, ax = plt.subplots(figsize=(1.2 * len(configs) + 3, 4))
    w = 0.8 / len(motions)
    for k, mo in enumerate(motions):
        xs = [i + k * w for i in range(len(configs))]
        ys = [mind[(c, mo)] if isinstance(mind[(c, mo)], float) else 0 for c in configs]
        ax.bar(xs, ys, w, label=mo)
        for x, c in zip(xs, configs):
            if not isinstance(mind[(c, mo)], float):
                ax.text(x, 1, "실패" if mind[(c, mo)] is None else "안 함", ha="center", fontsize=6, rotation=90)
    ax.set_xticks([i + 0.4 - w / 2 for i in range(len(configs))]); ax.set_xticklabels(configs, fontsize=7, rotation=20)
    ax.set_ylabel("최소 흡착 세기 (kPa, 낮을수록 여유 큼)")
    ax.legend(fontsize=7)
    ax.set_title("배치별 최소 흡착 세기 (시험한 값 중)", fontsize=10)
    fig.tight_layout()
    fig.savefig(OUT / "fig_min_dp.png", dpi=150)
    plt.close(fig)

    md += ["## 최소 흡착 세기 (kPa, 시험한 값 중 그 이상에서 모두 성공한 가장 작은 값)", "",
           "| 배치 | " + " | ".join(motions) + " | 60 kPa 기준 안전율 (가장 나쁜 동작) |",
           "|---|" + "---|" * (len(motions) + 1)]
    for c in configs:
        vals = [mind[(c, mo)] for mo in motions]
        done = [v for v in vals if v != "untested"]
        worst = None if (not done or any(v is None for v in done)) else max(done)
        sf = f"{60 / worst:.1f}" if worst else "-"
        md.append(f"| {c} | " + " | ".join("실패" if v is None else "안 함" if v == "untested" else f"{v:g}" for v in vals) + f" | {sf} |")
    md += ["", "## 컵별 상태 (흡착 직후, 가장 센 흡착)", "", "| 배치 | 상태 |", "|---|---|"]
    for c in configs:
        r = get.get((c, motions[0], max(dps)))
        md.append(f"| {c} | {r.get('cup_status', '') if r else ''} |")
    for d in args.sweeps:
        meta = Path(d) / "meta.json"
        if meta.exists():
            md += ["", f"설정 ({d}): `{json.loads(meta.read_text(encoding='utf-8'))}`"]

# ---------------------------------------------------------------- 4) 힘: 필요한 힘 vs 흡착력
import numpy as np  # noqa: E402
import suction_forces as sf  # noqa: E402

TR = {}     # (배치, 흡착 세기, 동작) -> npz
for d in args.sweeps:
    for f in sorted((Path(d) / "traces").glob("*__*__*.npz")):
        c, dp, mo = f.stem.split("__")
        TR[(c, float(dp), mo.replace("_", ":", 1))] = dict(np.load(f, allow_pickle=False))
FCOL = {"coax": "#2b6cb0", "shear": "#d9822b", "torque": "#6b46c1"}


def phase_shade(ax, tr):
    names, idx, t = list(tr["phase_names"]), list(tr["phase_idx"]), tr["t"]
    for k, (n, i0) in enumerate(zip(names, idx)):
        i1 = idx[k + 1] if k + 1 < len(idx) else len(t) - 1
        if i0 < len(t):
            ax.axvspan(t[i0], t[min(i1, len(t) - 1)], color=("#f2f2f2" if k % 2 == 0 else "#e4e9f2"), zorder=0)
            ax.text(t[i0], 1.0, n, transform=ax.get_xaxis_transform(), fontsize=6, va="top", color="#555")


def cup_group(cname):
    """실제로 붙는 컵들의 부착점 -> (무리 중심 기준 점 (n,2) m, 무리 중심 (2,) m, 평균 윗면 높이 m)"""
    cfg = sc.CONFIGS.get(str(cname))
    if not cfg:
        return None
    cups = [c for c in cfg["cups"] if c[0] not in cfg.get("disable", [])]
    if cfg.get("board") == "missing_rp2040":
        cups = [c for c in cups if c[1] != "rp2040"]
    P = np.array([p for c in cups for p in sc.ring_points(c)]) * 1e-3
    cen = P.mean(0)
    return P - cen, cen, np.mean([sc.PARTS[c[1]][4] for c in cups]) * 1e-3


def eq_forces(tr, h):
    """볼트 군 식으로 부착점마다 힘을 나눠, 가장 힘든 점의 힘 x 점 개수 (= 컵 한계와 비교할 등가 힘). 근사
    무게중심의 힘을 컵 무리 중심으로 옮기면 기울이는 모멘트(Mx, My)와 회전 토크(Tz)가 생긴다:
      Tz = I·α + (무게중심 - 무리 중심) x 수평력   <- 컵이 무게중심에서 멀수록 커진다"""
    g = cup_group(tr["config"])
    if g is None or h < 5:
        return None
    d, cen, hz = g
    n = len(d)
    F = sf.required_forces(tr["t"][:h], tr["pos"][:h], tr["yaw"][:h], float(tr["mass"]), float(tr["izz"]))
    c, s_ = np.cos(-F["yaw"]), np.sin(-F["yaw"])
    fx, fy, fz = c * F["fx"] - s_ * F["fy"], s_ * F["fx"] + c * F["fy"], F["coax"]      # 보드 좌표
    rx, ry, rz = -cen[0], -cen[1], -hz                                                  # 무리 중심 -> 무게중심
    mx, my = ry * fz - rz * fy, rz * fx - rx * fz
    tz = F["torque"] + rx * fy - ry * fx
    dx, dy = d[:, 0], d[:, 1]
    A = np.array([[np.sum(dx * dy), np.sum(dy * dy)], [-np.sum(dx * dx), -np.sum(dx * dy)]])
    ab = np.linalg.lstsq(A, np.stack([mx, my]), rcond=None)[0]                          # f_i = fz/n + α dx_i + β dy_i
    f_ax = fz[None, :] / n + ab[0][None, :] * dx[:, None] + ab[1][None, :] * dy[:, None]
    J = np.sum(dx * dx + dy * dy)
    sx = fx[None, :] / n - tz[None, :] / J * dy[:, None]
    sy = fy[None, :] / n + tz[None, :] / J * dx[:, None]
    return dict(coax=n * f_ax.max(0), shear=n * np.hypot(sx, sy).max(0), tz=tz)


def plot_timeline(keys, title, path, src=None):
    TRS = TR if src is None else src
    keys = [k for k in keys if k in TRS]
    if not keys:
        return
    fig, axs = plt.subplots(3, len(keys), figsize=(3.4 * len(keys), 6.6), squeeze=False, sharex="col")
    for j, k in enumerate(keys):
        tr = TRS[k]
        h = int(tr["held"])
        t = tr["t"][:h]
        EQ = eq_forces(tr, h)
        for i, (q, lab, unit, scale) in enumerate([("coax", "수직(축방향) 힘", "N", 1), ("shear", "수평(전단) 힘", "N", 1),
                                                   ("torque", "회전 토크", "mN·m", 1000)]):
            ax = axs[i][j]
            phase_shade(ax, tr)
            ax.plot(t, tr[q][:h] * scale, color=FCOL[q], lw=1.2, label="필요한 힘 (보드 운동에서)")
            if q == "shear" and EQ is not None:       # 수직 방향 등가(기울이는 모멘트)는 시뮬레이션과 안 맞아서 그리지 않는다
                ax.plot(t, EQ["shear"], color="#6b46c1", lw=1, ls="-.", label="등가: + 컵 중심을 도는 토크 (근사)")
                ax.legend(fontsize=5.5, loc="center left")
            if q == "torque" and EQ is not None:
                ax.plot(t, EQ["tz"] * 1000, color="#6b46c1", lw=1, ls="-.", label="컵 무리 중심 기준 토크")
                ax.legend(fontsize=5.5, loc="center left")
            lo, hi = ax.get_ylim()
            span = {"coax": 0.05, "shear": 0.05, "torque": 0.05}[q]
            if hi - lo < span:                       # 거의 0 인 신호의 잡음을 키워 보이지 않게
                mid = (hi + lo) / 2
                ax.set_ylim(mid - span / 2, mid + span / 2)
            if q != "torque":
                lims = tr["cup_coax"] if q == "coax" else tr["cup_shear"]
                for cup, v in zip(tr["cups"], lims):
                    ax.axhline(v, ls="--", lw=1, color="#c53030" if cup == tr["cups"][0] else "#9b2c2c")
                    ax.text(t[len(t) // 2] if len(t) else 0, v, f"컵 {cup} 한계 {v:.2f} N", fontsize=6, va="bottom", ha="center", color="#9b2c2c")
                if q == "coax":
                    ax.axhline(float(tr["mass"]) * 9.81, ls=":", lw=0.8, color="#555")
            if len(tr["t"]) > h:
                ax.axvline(tr["t"][h - 1] if h else 0, color="k", lw=1)
                ax.text(tr["t"][h - 1] if h else 0, 0.5, " 떨어짐", transform=ax.get_xaxis_transform(), fontsize=7)
            ax.set_ylabel(f"{lab} ({unit})", fontsize=7)
            ax.tick_params(labelsize=6)
            if i == 0:
                dps_ = f"{k[1]:g} kPa" if isinstance(k[1], float) else str(k[1])
                ax.set_title(f"{k[0]} | {dps_} | {k[2]}\n결과: {tr['outcome']}", fontsize=8)
        axs[2][j].set_xlabel("시간 (s, 흡착 직후부터)", fontsize=7)
    fig.suptitle(title, fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(OUT / path, dpi=150)
    plt.close(fig)


if TR:
    dps_t = sorted({k[1] for k in TR})
    mos_t = list(dict.fromkeys(k[2] for k in TR))
    top = max(dps_t)
    base = "two_cup" if any(k[0] == "two_cup" for k in TR) else next(iter(TR))[0]
    plot_timeline([(base, top, mo) for mo in mos_t], f"{base}: 그리퍼가 보드에 줘야 했던 힘과 컵 흡착력 한계 ({top:g} kPa)",
                  "fig_force_timeline.png")
    fails = [k for k in TR if str(TR[k]["outcome"]).startswith("drop") and int(TR[k]["held"]) > 20]
    fails.sort(key=lambda k: (k[0] != "rp2040_only", -k[1]))
    plot_timeline(fails[:3], "떨어진 시행: 필요한 힘이 한계를 넘는 순간", "fig_force_timeline_fail.png")

    # 흡착 세기 -> 컵 흡착력, 그리고 동작별 필요한 최대 힘
    peaks = {}
    for (c, dp, mo), tr in TR.items():
        if c == base and dp == top:
            h = int(tr["held"])
            peaks[mo] = (float(tr["coax"][:h].max()), float(tr["shear"][:h].max()))
    meta = {}
    for d in args.sweeps:
        mp = Path(d) / "meta.json"
        if mp.exists():
            meta = json.loads(mp.read_text(encoding="utf-8"))
    mode = meta.get("limit_mode", "total")
    xs = np.linspace(0, 65, 200)
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.2))
    for ax, q, lab in ((axs[0], 0, "수직(축방향)"), (axs[1], 1, "수평(전단)")):
        for d_mm, col in ((6.0, "#2b6cb0"), (8.0, "#2c7a7b")):
            ys = [sc.cup_limits(x, d_mm, mode=mode)[q] for x in xs]
            ax.plot(xs, ys, color=col, lw=1.6, label=f"컵 Ø{d_mm:g} 흡착력" + (" (점 하나당)" if mode == "per_point" else ""))
        for k, (mo, pk) in enumerate(peaks.items()):
            ax.axhline(pk[q], ls="--", lw=1, color=plt.cm.Oranges(0.45 + 0.5 * k / max(1, len(peaks) - 1)), label=f"필요한 최대 힘: {mo}")
        ax.set_xlabel("흡착 세기 (kPa)"); ax.set_ylabel(f"{lab} 힘 (N)")
        ax.set_title(f"{lab}: 선이 만나는 곳 = 그 동작에서 버티기 시작하는 흡착 세기 (이론)", fontsize=8)
        ax.legend(fontsize=6); ax.set_xlim(0, 65); ax.set_ylim(0, None); ax.grid(alpha=0.3)
    fig.suptitle(f"컵 흡착력 = 흡착 세기 x 유효 면적 (유효 지름 80 %, 전단 = 0.5 x 수직)  |  필요한 힘은 {base} {top:g} kPa 시행에서", fontsize=9)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(OUT / "fig_force_vs_dp.png", dpi=150)
    plt.close(fig)

    # 힘 도식 (가장 거친 동작 값으로): 옆에서 본 모습 + 위에서 본 모습
    worst = max(peaks, key=lambda mo: peaks[mo][1]) if peaks else None
    trw = TR.get((base, top, worst)) if worst else None
    if trw is not None:
        h = int(trw["held"])
        m = float(trw["mass"])
        tq = float(np.abs(trw["torque"][:h]).max()) * 1000
        cups = {c[0]: c for c in sc.CONFIGS.get(base, sc.CONFIGS["two_cup"])["cups"]}
        fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.4), gridspec_kw=dict(width_ratios=[1.5, 1]))
        a1.add_patch(Rectangle((-25.5, -0.5), 51, 1.0, fc="#2f6b3a"))
        for part in ("rp2040", "rf_shield", "usb"):
            cx, cy, w, l, top_z = sc.PARTS[part]
            a1.add_patch(Rectangle((cy - l / 2, 0.5), l, top_z - 0.48, fc="#888" if part != "rp2040" else "#222"))
        for name, lim_c in zip(trw["cups"], trw["cup_coax"]):
            c = cups.get(str(name))
            if not c:
                continue
            ztop = sc.PARTS[c[1]][4]
            a1.add_patch(Rectangle((c[3] - c[4] / 2, ztop), c[4], 1.6, fc="#333"))
            a1.annotate("", (c[3], ztop + 9), (c[3], ztop + 2), arrowprops=dict(arrowstyle="-|>", color="#2b6cb0", lw=2))
            a1.text(c[3], ztop + 9.5, f"컵 {name} 흡착력\n{lim_c:.2f} N ({top:g} kPa)", ha="center", fontsize=7, color="#2b6cb0")
        a1.annotate("", (0, -7), (0, -0.6), arrowprops=dict(arrowstyle="-|>", color="#444", lw=1.5))
        a1.text(1, -6, f"무게 {m * 9.81:.3f} N\n최대 수직 {peaks[worst][0]:.3f} N", fontsize=7)
        a1.annotate("", (-14, 0), (-0.6, 0), arrowprops=dict(arrowstyle="-|>", color="#d9822b", lw=1.5))
        a1.text(-24, -3.5, f"최대 수평 관성력\n{peaks[worst][1]:.3f} N", fontsize=7, color="#d9822b")
        a1.plot(0, 0, "o", color="w", ms=4, mec="k")
        a1.set_xlim(-28, 28); a1.set_ylim(-9, 15); a1.set_aspect("equal"); a1.axis("off")
        a1.set_title(f"옆에서 본 힘 ({base}, {worst})  — 흰 점 = 무게중심", fontsize=8)
        a2.add_patch(Rectangle((-10.5, -25.5), 21, 51, fc="#2f6b3a"))
        for name in trw["cups"]:
            c = cups.get(str(name))
            if c:
                a2.add_patch(Circle((c[2], c[3]), c[4] / 2, fc="none", ec="#ff5a36", lw=1.6))
        a2.annotate("", (6, -14), (6, 10), arrowprops=dict(arrowstyle="-|>", connectionstyle="arc3,rad=-0.5", color="#6b46c1", lw=1.6))
        a2.text(13, -2, f"최대 회전 토크\n{tq:.3f} mN·m", fontsize=7, color="#6b46c1")
        a2.plot(0, 0, "o", color="w", ms=4, mec="k")
        a2.plot(0, sc.MID_Y, "x", color="w", ms=6)
        a2.set_xlim(-14, 22); a2.set_ylim(-28, 28); a2.set_aspect("equal"); a2.axis("off")
        a2.set_title("위에서 본 모습 (x = 회전축/TCP)", fontsize=8)
        fig.suptitle("그리퍼-보드 힘 도식: 필요한 힘(주황·보라)이 흡착력(파랑)보다 작으면 붙어 있다", fontsize=9)
        fig.tight_layout(rect=(0, 0, 1, 0.93))
        fig.savefig(OUT / "fig_force_diagram.png", dpi=150)
        plt.close(fig)

    md += ["", f"## 필요한 최대 힘 ({top:g} kPa, 보드 운동에서 계산)", "",
           "등가 수평 = 수평력 + 컵 무리 중심을 도는 토크를 부착점 힘으로 바꾼 것 (볼트 군 식, 근사). 컵 한계와 비교한다.", "",
           "| 배치 | 동작 | 수직 N | 수평 N | 등가 수평 N | 토크 mN·m | 결과 |", "|---|---|---|---|---|---|---|"]
    for (c, dp, mo), tr in sorted(TR.items()):
        if dp == top and int(tr["held"]) > 0:
            h = int(tr["held"])
            eqv = eq_forces(tr, h)
            eqs = f"{eqv['shear'].max():.3f}" if eqv is not None else "-"
            md.append(f"| {c} | {mo} | {tr['coax'][:h].max():.3f} | {tr['shear'][:h].max():.3f} | {eqs} | "
                      f"{np.abs(tr['torque'][:h]).max() * 1000:.3f} | {tr['outcome']} |")
    md += ["", "## 흡착 세기별 컵 흡착력 (N, 수직 / 수평)", "", "| kPa | Ø6 | Ø8 |", "|---|---|---|"]
    for dp in dps_t:
        a6, b8 = sc.cup_limits(dp, 6.0, mode=mode), sc.cup_limits(dp, 8.0, mode=mode)
        md.append(f"| {dp:g} | {a6[0]:.3f} / {a6[1]:.3f} | {b8[0]:.3f} / {b8[1]:.3f} |")

# ---------------------------------------------------------------- 5) 트러블슈팅 사례
if args.cases:
    CD = Path(args.cases)
    data = json.loads((CD / "cases.json").read_text(encoding="utf-8"))
    cases = data["cases"]
    byk = {(r["case"], r["phase"]): r for r in data["rows"]}
    OUTC = OUT / "cases"
    OUTC.mkdir(exist_ok=True)
    md += ["", "## 트러블슈팅 사례 (고치기 전 -> 고친 후)", "",
           "| 사례 | 증상 | 원인 | 조치 | 고치기 전 | 고친 후 |", "|---|---|---|---|---|---|"]

    def show(r, metric):
        v = r.get(metric, "")
        return f"{r['outcome']}, {metric}={v}" if metric not in ("outcome", "judgement") else str(v)

    for c in cases:
        b, a = byk.get((c["id"], "before")), byk.get((c["id"], "after"))
        if not (b and a):
            continue
        md.append(f"| {c['id']} {c['title']} | {c['symptom']} | {c['cause']} | {c['fix']} | {show(b, c['metric'])} | {show(a, c['metric'])} |")
        # 4컷 비교: 전(들고 있음 / 끝) | 후(들고 있음 / 끝)
        fig, axs = plt.subplots(2, 2, figsize=(10, 7.0))
        for i, ph in enumerate(("before", "after")):
            r = byk[(c["id"], ph)]
            for j, sfx in enumerate(("hold", "end")):
                ax = axs[i][j]
                f = CD / c["id"] / f"{ph}_{sfx}.png"
                if f.exists():
                    ax.imshow(plt.imread(f))
                ax.axis("off")
                ax.set_title(f"{'고치기 전' if ph == 'before' else '고친 후'} | {'들고 있을 때' if sfx == 'hold' else '끝난 뒤'}", fontsize=9)
            col = "#c53030" if r["outcome"] not in ("success",) or "의심" in r.get("judgement", "") else "#2f855a"
            axs[i][0].text(0.01, 0.02, show(r, c["metric"]) + f" | 판정 {r.get('judgement', '')}\n흡착에 쓴 컵 {r.get('cup_status', '')} ({r['config']})",
                           transform=axs[i][0].transAxes,
                           fontsize=8, color="w", bbox=dict(fc=col, ec="none", alpha=0.85))
        fig.suptitle(f"{c['id']} {c['title']}\n원인: {c['cause'][:70]}{'...' if len(c['cause']) > 70 else ''}\n조치: {c['fix'][:70]}{'...' if len(c['fix']) > 70 else ''}",
                     fontsize=9, ha="left", x=0.02)
        fig.tight_layout(rect=(0, 0, 1, 0.9))
        fig.text(0.5, 0.005, "화면 속 그리퍼는 항상 컵 2개 모양이다. 실제로 흡착에 쓴 컵은 위 상자의 '흡착에 쓴 컵'", ha="center", fontsize=7, color="#555")
        fig.savefig(OUTC / f"{c['id']}_compare.png", dpi=120)
        plt.close(fig)

    # 전/후 수치 한 장
    fig, axs = plt.subplots(1, len(cases), figsize=(2.3 * len(cases), 3.4), squeeze=False)
    for ax, c in zip(axs[0], cases):
        b, a = byk.get((c["id"], "before")), byk.get((c["id"], "after"))
        if not (b and a):
            ax.axis("off")
            continue
        m = c["metric"]
        if m in ("outcome", "judgement"):
            for x, r in ((0, b), (1, a)):
                bad = r["outcome"] != "success" or "의심" in r.get("judgement", "")
                ax.bar(x, 1, color="#c53030" if (bad if m == "outcome" else ("정상" in r["judgement"] and x == 0)) else "#2f855a")
                ax.text(x, 0.5, str(r[m]).replace(" (", "\n("), ha="center", va="center", fontsize=6.5, color="w")
            ax.set_yticks([])
        else:
            vals = [float(b[m] or 0), float(a[m] or 0)]
            ax.bar([0, 1], vals, color=["#c53030", "#2f855a"])
            for x, v in enumerate(vals):
                ax.text(x, v, f"{v:.3g}", ha="center", va="bottom" if v >= 0 else "top", fontsize=7)
            ax.axhline(0, color="k", lw=0.5)
            ax.set_ylabel(m, fontsize=7)
        ax.set_xticks([0, 1]); ax.set_xticklabels(["전", "후"], fontsize=8)
        ax.set_title(f"{c['id']}\n{c['title'][:16]}", fontsize=7.5)
        ax.tick_params(labelsize=6)
    fig.suptitle("트러블슈팅 사례: 고치기 전(빨강) -> 고친 후(초록)", fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    fig.savefig(OUTC / "fig_cases.png", dpi=150)
    plt.close(fig)

    # 힘 그래프 (사례마다 전/후)
    CT = {}
    for f in sorted((CD / "traces").glob("*__*.npz")):
        cid, ph = f.stem.split("__")
        tr = dict(np.load(f, allow_pickle=False))
        r = byk.get((cid, ph), {})
        CT[(f"{cid} {'전' if ph == 'before' else '후'}", f"{r.get('dp_kpa') or r.get('limits', '')}{' kPa' if r.get('dp_kpa') else ''}", str(tr["motion"]))] = tr
    for c in cases:
        keys = [k for k in CT if k[0].split()[0] == c["id"]]
        if keys:
            plot_timeline(sorted(keys, key=lambda k: k[0].endswith("후")), f"{c['id']} {c['title']}: 필요한 힘 vs 흡착력 한계",
                          f"cases/{c['id']}_forces.png", src=CT)

if args.calib:
    with open(Path(args.calib) / "calib.csv", encoding="utf-8") as f:
        cal = list(csv.DictReader(f))
    md += ["", "## 실험 0: Surface Gripper 성질", "", "| id | 배치 | 동작 | 축방향 N | 전단 N | 예상 | 결과 | 확인하려는 것 |", "|---|---|---|---|---|---|---|---|"]
    for r in cal:
        md.append(f"| {r['id']} | {r['config']} | {r['motion']} | {r['coaxial_N']} | {r['shear_N']} | {r['expect']} | {r['observed']} ({r['outcome']}) | {r['what']} |")
    concl = Path(args.calib) / "calib_conclusion.txt"
    if concl.exists():
        md += ["", "결론:", ""] + [f"- {line}" for line in concl.read_text(encoding="utf-8").splitlines()]

(OUT / "summary.md").write_text("\n".join(md) + "\n", encoding="utf-8")
print("저장:", *sorted(p.name for p in OUT.iterdir()), "->", OUT)
