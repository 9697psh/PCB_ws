"""산업 설계 기준(Schmalz, SMC)과 연구(IJEEE 2025, Dex-Net 3.0)에 우리 흡착 그리퍼를 넣어 본다.

실행 (시스템 python3, matplotlib 필요. Isaac Sim 필요 없음)
  python3 tools/industry_compare.py                # experiments/<날짜_시각>_industry_compare/ 에 새로 만든다
  python3 tools/industry_compare.py --out <폴더>

만드는 것
  fig_ind_load_cases.png   Schmalz 하중 경우 I·II·III 와 우리 동작이 어디에 해당하는지
  fig_ind_ring_model.png   컵 접촉 모델: 한 점(잠금) vs 원주 4점 (Dex-Net 3.0 의 접촉 링과 같은 생각)
  fig_ind_force_vs_dp.png  진공 -> 컵 힘 (공칭 / 유효 80 %) 과 산업 기준 필요한 힘, 시뮬레이션 결과 점
  fig_ind_safety.png       60 kPa 에서 배치별 안전율 (Schmalz 하중 경우 II, SMC 수평 들기)
  fig_ind_accel.png        가속도 -> 필요한 힘 (마찰계수 0.5 / 0.3, 안전율 2) 과 우리 컵 힘
  fig_ind_literature.png   IJEEE 2025 PCB 보드들과 우리 보드: 무게, 컵당 정적 힘, 우리 동적 필요 힘
  numbers.json             그림에 쓴 숫자 전부

시뮬레이션 결과 점은 아래 RESULTS (시험 폴더에서 옮겨 적은 값) 를 쓴다. 새 시험을 하면 여기에 더한다.
"""
import argparse
import json
import math
import sys
from datetime import datetime
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrowPatch, Rectangle

sys.path.insert(0, str(Path(__file__).resolve().parent))
import suction_configs as sc  # noqa: E402

plt.rcParams["font.family"] = ["NanumGothic", "Noto Sans CJK KR", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

ROOT = Path(__file__).resolve().parents[1]
ap = argparse.ArgumentParser()
ap.add_argument("--out", default=None)
args = ap.parse_args()
OUT = Path(args.out) if args.out else ROOT / "experiments" / (datetime.now().strftime("%Y%m%d_%H%M%S") + "_industry_compare")
OUT.mkdir(parents=True, exist_ok=False if args.out is None else True)

# ------------------------------------------------------------------ 입력
G = 9.81
M = 0.010                    # 보드 질량 kg (PicoW 에셋 값, 실험과 같음)
A_MOVE = 4.36 * G            # move:0.15 최대 가속 (sweep.csv peak_acc_g)
DP_RUN = 60.0                # 운전 진공 kPa
MU_DRY = 0.5                 # Schmalz: 금속·유리 등 매끈하고 마른 면
MU_LOW = 0.3                 # Schmalz: 젖은 면 0.2~0.3, 기름 0.1~0.3 (보수적 비교용)
EFF = sc.cup_limits.__defaults__[2]   # 시뮬레이션 유효 지름 비율 (0.8)
S_UVV, S_SCHMALZ, S_SWIVEL = 1.5, 2.0, 2.5
SMC_T_HORIZ = 4.0            # SMC: 수평 들기 안전율 4 (수직 면 들기 8)

CUPS = {  # 배치 -> 컵 지름들 (mm)
    "two_cup": [5.0, 8.0],
    "two_cup_a6": [6.0, 8.0],
    "rp2040_only": [5.0],
    "shield_only": [8.0],
}
LABELS = {
    "two_cup": "2컵 Ø5+Ø8\n(현재)",
    "two_cup_a6": "2컵 Ø6+Ø8\n(이전)",
    "rp2040_only": "1컵 Ø5\n(RP2040)",
    "shield_only": "1컵 Ø8\n(RF 실드)",
}
# 시뮬레이션 결과 (move:0.15, 4.36 g). 출처 폴더를 같이 적는다
RESULTS = [
    # config, dp, outcome, 폴더
    ("two_cup", 40, "slip", "20261204_081546_t4_scan_cupA5"),
    ("two_cup", 50, "success", "20261204_081546_t4_scan_cupA5"),
    ("two_cup", 60, "success", "20261204_081546_t4_scan_cupA5"),
    ("rp2040_only", 40, "drop_move", "20261204_081546_t4_scan_cupA5"),
    ("rp2040_only", 50, "drop_move", "20261204_081546_t4_scan_cupA5"),
    ("rp2040_only", 60, "drop_move", "20261204_081546_t4_scan_cupA5"),
    ("two_cup_a6", 60, "success", "sweep_main (2026-12-03, 이때 two_cup 이 Ø6)"),
    ("two_cup_a6", 10, "drop_move", "sweep_main (2026-12-03, 이때 two_cup 이 Ø6)"),
    ("shield_only", 60, "success", "sweep_main"),
    ("shield_only", 10, "drop_move", "sweep_main"),
]
# IJEEE 2025 (Sheik Azmi 외) 표 1: 보드 무게와 컵당 필요한 힘 (정적, 안전율 없음, 컵 2개)
LIT = [("SATA M.2\n22×60 mm", 6, 0.02943), ("mSATA\n29.85×50.8 mm", 7, 0.034335), ("SATA Slim\n54×39 mm", 15, 0.073575)]

C_OK, C_SLIP, C_DROP = "#3a9d5d", "#e0a030", "#d0453a"
C_NOM, C_EFF, C_REQ = "#2f6f8f", "#7fb2cc", "#c4532b"


def oc_color(o):
    return C_OK if o == "success" else C_SLIP if o == "slip" else C_DROP


def oc_label(o):
    return {"success": "성공", "slip": "미끄러짐"}.get(o, "떨어짐")


def area_m2(d_mm, eff=1.0):
    return math.pi * (d_mm * eff / 2e3) ** 2


def f_avail(cfg, dp, eff=1.0):
    """진공 x 면적 (Schmalz F = Δp·A, SMC 이론 들기 힘)"""
    return sum(dp * 1e3 * area_m2(d, eff) for d in CUPS[cfg])


def f_case1(a, S=1.0):           # 컵 수평, 힘 수직 (들어 올리기)
    return M * (G + a) * S


def f_case2(a, mu, S=1.0):       # 컵 수평, 힘 수평 (옮기기): 마찰로 버틴다
    return M * (G + a / mu) * S


def f_case3(a, mu, S=1.0):       # 컵 수직 (세워서 옮기기)
    return M / mu * (G + a) * S


nums = {"inputs": dict(mass_kg=M, a_move_mps2=A_MOVE, a_move_g=A_MOVE / G, dp_run_kpa=DP_RUN, mu_dry=MU_DRY,
                       mu_low=MU_LOW, eff_diameter_ratio=EFF, smc_t_horizontal=SMC_T_HORIZ)}
req2 = f_case2(A_MOVE, MU_DRY)
req2_low = f_case2(A_MOVE, MU_LOW)
nums["required_N_S1"] = dict(weight=M * G, case1=f_case1(A_MOVE), case2_mu05=req2, case2_mu03=req2_low,
                             case3_mu05=f_case3(A_MOVE, MU_DRY))
nums["configs"] = {}
for c in CUPS:
    fn, fe = f_avail(c, DP_RUN), f_avail(c, DP_RUN, EFF)
    nums["configs"][c] = dict(cups_mm=CUPS[c], F_nominal_N=fn, F_eff80_N=fe,
                              S_case2_mu05_nominal=fn / req2, S_case2_mu05_eff=fe / req2,
                              S_case2_mu03_nominal=fn / req2_low, S_case2_mu03_eff=fe / req2_low,
                              smc_ratio_nominal=fn / (M * G), smc_usable_N_t4=fn / SMC_T_HORIZ,
                              dp_for_S2_mu05_nominal_kpa=2 * req2 / (1e3 * sum(area_m2(d) for d in CUPS[c])),
                              dp_for_S2_mu05_eff_kpa=2 * req2 / (1e3 * sum(area_m2(d, EFF) for d in CUPS[c])),
                              a_max_S2_mu05_eff_g=max(0.0, (fe / (2 * M) - G) * MU_DRY / G),
                              a_max_S2_mu03_eff_g=max(0.0, (fe / (2 * M) - G) * MU_LOW / G))

# ------------------------------------------------------------------ 1) 하중 경우 도식
fig, axs = plt.subplots(1, 3, figsize=(12.5, 4.3))
cases = [
    ("I  컵 수평 · 힘 수직\n(들어 올리기)", "F = m·(g + a)·S", "lift", False),
    ("II  컵 수평 · 힘 수평\n(옮기기, 마찰로 버팀)", "F = m·(g + a/μ)·S", "move", True),
    ("III  컵 수직 · 힘 수직\n(세워서 옮기기)", "F = (m/μ)·(g + a)·S", "side", False),
]
for ax, (title, formula, kind, ours) in zip(axs, cases):
    ax.set_xlim(0, 10); ax.set_ylim(0, 10); ax.set_aspect("equal"); ax.axis("off")
    if ours:
        ax.add_patch(Rectangle((0.1, 0.1), 9.8, 9.8, fc="#fff4ee", ec=C_REQ, lw=2))
        ax.text(5, 9.3, "우리 SCARA 동작 (+ 들어 올리기 = I)", ha="center", color=C_REQ, fontsize=10, weight="bold")
    ax.set_title(title, fontsize=11)
    if kind != "side":
        ax.add_patch(Rectangle((4.4, 6.2), 1.2, 2.2, fc="#9aa5ab", ec="k"))          # 샤프트
        ax.add_patch(Rectangle((3.6, 5.4), 2.8, 0.8, fc="#333", ec="k"))             # 컵
        ax.add_patch(Rectangle((1.5, 4.8), 7.0, 0.6, fc="#2f8a5c", ec="k"))          # 보드
        ax.annotate("", (5, 2.6), (5, 4.7), arrowprops=dict(arrowstyle="-|>", color="k", lw=2))
        ax.text(5.3, 3.0, "m·g", fontsize=10)
        if kind == "lift":
            ax.annotate("", (8.2, 8.6), (8.2, 6.4), arrowprops=dict(arrowstyle="-|>", color=C_NOM, lw=2))
            ax.text(8.5, 7.4, "a", color=C_NOM, fontsize=12)
        else:
            ax.annotate("", (9.4, 7.3), (6.9, 7.3), arrowprops=dict(arrowstyle="-|>", color=C_NOM, lw=2))
            ax.text(7.7, 7.6, "a", color=C_NOM, fontsize=12)
            ax.annotate("", (0.6, 5.1), (1.4, 5.1), arrowprops=dict(arrowstyle="-|>", color=C_REQ, lw=2))
            ax.text(0.2, 3.9, "m·a\n(관성)", color=C_REQ, fontsize=9)
            ax.text(6.0, 4.0, "흡착력 × μ 의\n마찰로 버틴다", fontsize=9, color=C_REQ)
    else:
        ax.add_patch(Rectangle((1.5, 5.0), 2.4, 1.0, fc="#9aa5ab", ec="k"))
        ax.add_patch(Rectangle((3.9, 4.6), 0.8, 1.8, fc="#333", ec="k"))
        ax.add_patch(Rectangle((4.7, 3.0), 0.6, 5.8, fc="#2f8a5c", ec="k"))
        ax.annotate("", (5.0, 1.8), (5.0, 2.9), arrowprops=dict(arrowstyle="-|>", color="k", lw=2))
        ax.text(5.4, 2.1, "m·g", fontsize=10)
        ax.text(5.8, 5.4, "무게를 전부\n마찰로 버틴다", fontsize=9, color=C_REQ)
    ax.text(5, 0.9 if kind != "side" else 0.9, formula, ha="center", fontsize=12, family="DejaVu Sans Mono",
            bbox=dict(fc="white", ec="#999", boxstyle="round,pad=0.3"))
fig.suptitle("Schmalz 하중 경우 (S = 안전율, μ = 컵-공작물 마찰계수, a = 가속도. 비상 정지 가속도도 넣으라고 한다)", fontsize=11, y=0.99)
fig.tight_layout(rect=(0, 0, 1, 0.93))
fig.savefig(OUT / "fig_ind_load_cases.png", dpi=160)
plt.close(fig)

# ------------------------------------------------------------------ 2) 접촉 모델 도식
fig, axs = plt.subplots(1, 2, figsize=(10, 4.2))
for ax, ring in zip(axs, (False, True)):
    ax.set_xlim(-6, 6); ax.set_ylim(-5, 5.6); ax.set_aspect("equal"); ax.axis("off")
    ax.add_patch(Circle((0, 0), 4, fc="#eef2f4", ec="#333", lw=1.5))
    ax.annotate("", (3.2, 3.2), (-3.2, 3.2), arrowprops=dict(arrowstyle="-|>", color="#7b3fa0", lw=2,
                                                            connectionstyle="arc3,rad=-0.45"))
    ax.text(0, 5.0, "토크 τ (회전·모멘트)", ha="center", color="#7b3fa0", fontsize=11)
    if not ring:
        ax.plot(0, 0, "o", ms=14, color=C_REQ)
        ax.text(0, -1.4, "부착점 1개\n6 방향 모두 잠금", ha="center", fontsize=10)
        ax.set_title("기본 Surface Gripper: 한 점\n→ 토크를 무한히 버틴다 (비현실)", fontsize=11)
        ax.text(0, -4.7, "회전 미끄러짐 0.0016° (사례 M1, 고치기 전)", ha="center", fontsize=9, color="#555")
    else:
        r = 4 * EFF
        for k in range(4):
            th = math.pi / 2 * k + math.pi / 4
            x, y = r * math.cos(th), r * math.sin(th)
            ax.plot(x, y, "o", ms=11, color=C_NOM)
            ax.annotate("", (x - 1.3 * math.sin(th), y + 1.3 * math.cos(th)), (x, y),
                        arrowprops=dict(arrowstyle="-|>", color=C_REQ, lw=1.6))
        ax.text(0, -0.9, f"원주 4점 (반지름 = 컵 반지름 × {EFF})\n회전은 풀고, 토크 = 전단력 × r", ha="center", fontsize=9.5)
        ax.set_title("우리 모델: 입술 원주 4점\n→ 전단 한계를 넘으면 미끄러진다", fontsize=11)
        ax.text(0, -4.7, "Dex-Net 3.0: '접촉 링'으로 토크를 버틴다 (Mahler 외, ICRA 2018)", ha="center", fontsize=9, color="#555")
fig.tight_layout()
fig.savefig(OUT / "fig_ind_ring_model.png", dpi=160)
plt.close(fig)

# ------------------------------------------------------------------ 3) 진공 -> 힘, 산업 기준 필요한 힘, 시뮬레이션 점
dps = [x * 0.5 for x in range(0, 181)]
fig, ax = plt.subplots(figsize=(10, 5.6))
for c, ls in (("two_cup", "-"), ("rp2040_only", "-")):
    col = "#2f6f8f" if c == "two_cup" else "#8a5a9e"
    ax.plot(dps, [f_avail(c, d) for d in dps], ls, color=col, lw=2.2, label=f"{LABELS[c].replace(chr(10), ' ')} 공칭 면적")
    ax.plot(dps, [f_avail(c, d, EFF) for d in dps], "--", color=col, lw=1.8, label=f"{LABELS[c].replace(chr(10), ' ')} 유효 지름 {int(EFF*100)} % (시뮬레이션)")
for S, a_ in ((1.0, 0.25), (S_UVV, 0.35), (S_SCHMALZ, 0.6), (S_SWIVEL, 0.35)):
    ax.axhline(req2 * S, color=C_REQ, lw=1.2 if S != 2 else 2, alpha=0.9 if S == 2 else 0.55, ls="-" if S == 2 else ":")
    ax.text(97, req2 * S, f"S={S:g}  {req2*S:.2f} N", va="center", ha="right", fontsize=9, color=C_REQ,
            bbox=dict(fc="white", ec="none", pad=1))
ax.axvline(DP_RUN, color="#555", lw=1, ls="-.")
ax.text(DP_RUN + 0.8, 0.12, "운전 진공 60 kPa\n(Schmalz 이론값 기준 -0.6 bar 와 같음)", fontsize=8.5, color="#555")
seen = set()
for c, dp, oc, _ in RESULTS:
    if c not in ("two_cup", "rp2040_only"):
        continue
    y = f_avail(c, dp, EFF)
    lab = oc_label(oc) if oc_label(oc) not in seen else None
    seen.add(oc_label(oc))
    ax.plot(dp, y, "o", ms=10, mfc=oc_color(oc), mec="k", zorder=5, label=f"시뮬레이션 {lab} (move:0.15)" if lab else None)
ax.set_xlim(0, 98); ax.set_ylim(0, 5.2)
ax.set_xlabel("진공 (kPa)"); ax.set_ylabel("힘 (N)")
ax.set_title(f"컵 흡착력 vs Schmalz 하중 경우 II 필요한 힘 (m = {M*1e3:.0f} g, a = {A_MOVE/G:.2f} g, μ = {MU_DRY})", fontsize=11)
ax.grid(alpha=0.3); ax.legend(fontsize=8.5, loc="upper left")
fig.tight_layout()
fig.savefig(OUT / "fig_ind_force_vs_dp.png", dpi=160)
plt.close(fig)

# ------------------------------------------------------------------ 4) 배치별 안전율 (60 kPa)
cfgs = list(CUPS)
res60 = {c: oc for c, dp, oc, _ in RESULTS if dp == DP_RUN}
fig, axs = plt.subplots(1, 2, figsize=(12, 4.9), gridspec_kw=dict(width_ratios=[1.35, 1]))
ax = axs[0]
w = 0.2
for i, c in enumerate(cfgs):
    v = nums["configs"][c]
    bars = [(v["S_case2_mu05_nominal"], C_NOM, "μ 0.5 · 공칭"), (v["S_case2_mu05_eff"], C_EFF, "μ 0.5 · 유효 80 %"),
            (v["S_case2_mu03_nominal"], "#9a6a3a", "μ 0.3 · 공칭"), (v["S_case2_mu03_eff"], "#d8b48a", "μ 0.3 · 유효 80 %")]
    for j, (val, col, lab) in enumerate(bars):
        ax.bar(i + (j - 1.5) * w, val, w, color=col, ec="k", lw=0.5, label=lab if i == 0 else None)
        ax.text(i + (j - 1.5) * w, val + 0.05, f"{val:.1f}", ha="center", fontsize=7.5)
    oc = res60.get(c)
    if oc:
        ax.text(i, -0.75, f"시뮬레이션: {oc_label(oc)}", ha="center", fontsize=9, color=oc_color(oc), weight="bold")
for S, lab in ((S_UVV, "1.5 독일 UVV 최소"), (S_SCHMALZ, "2.0 Schmalz 권장"), (S_SWIVEL, "2.5 회전·스윙 동작")):
    ax.axhline(S, color=C_REQ, ls={1.5: ":", 2.0: "-", 2.5: "--"}[S], lw=1.3, label=f"S {lab}")
ax.set_xticks(range(len(cfgs)), [LABELS[c] for c in cfgs], fontsize=9)
ax.set_ylabel("안전율 S = 컵 힘 / 필요한 힘")
ax.set_ylim(0, max(nums["configs"][c]["S_case2_mu05_nominal"] for c in cfgs) * 1.15)
ax.set_title(f"Schmalz 하중 경우 II (옮기기 {A_MOVE/G:.2f} g, 60 kPa)", fontsize=11)
ax.legend(fontsize=7.5, ncol=2, loc="upper right")
ax.grid(axis="y", alpha=0.3)
ax.set_xlim(-0.6, len(cfgs) - 0.4)
ax.set_ylim(0, 5.8)
ax = axs[1]
vals = [nums["configs"][c]["smc_ratio_nominal"] for c in cfgs]
ax.bar(range(len(cfgs)), vals, 0.55, color=C_NOM, ec="k", lw=0.5)
for i, v in enumerate(vals):
    ax.text(i, v + 0.8, f"{v:.0f}배", ha="center", fontsize=9)
ax.axhline(SMC_T_HORIZ, color=C_REQ, lw=1.5)
ax.text(-0.4, SMC_T_HORIZ + 0.6, "SMC 수평 들기 안전율 4", ha="left", fontsize=8.5, color=C_REQ,
        bbox=dict(fc="white", ec="none", pad=0.5))
ax.set_xticks(range(len(cfgs)), [LABELS[c] for c in cfgs], fontsize=9)
ax.set_ylabel("이론 들기 힘 / 보드 무게")
ax.set_title("SMC 들기 기준 (정적, 가속도는 안전율에 포함)", fontsize=11)
ax.grid(axis="y", alpha=0.3)
fig.tight_layout()
fig.savefig(OUT / "fig_ind_safety.png", dpi=160)
plt.close(fig)

# ------------------------------------------------------------------ 5) 가속도 -> 필요한 힘
ag = [x * 0.05 for x in range(0, 141)]
fig, ax = plt.subplots(figsize=(10, 5.2))
for mu, col, ls in ((MU_DRY, C_REQ, "-"), (MU_LOW, "#9a6a3a", "--")):
    ax.plot(ag, [f_case2(a * G, mu, S_SCHMALZ) for a in ag], ls, color=col, lw=2, label=f"필요한 힘, 하중 경우 II, S = 2, μ = {mu}")
ax.plot(ag, [f_case1(a * G, S_SCHMALZ) for a in ag], ":", color="#555", lw=1.6, label="필요한 힘, 하중 경우 I (수직 가속), S = 2")
for c, col in (("two_cup", "#2f6f8f"), ("rp2040_only", "#8a5a9e")):
    for eff, ls in ((1.0, "-"), (EFF, "--")):
        f = f_avail(c, DP_RUN, eff)
        ax.axhline(f, color=col, ls=ls, lw=1.4, alpha=0.9)
        ax.text(7.02, f, f"{LABELS[c].replace(chr(10), ' ')} {'공칭' if eff == 1 else '유효 80 %'} {f:.2f} N", va="center", fontsize=8.5, color=col)
ax.axvline(A_MOVE / G, color="k", lw=1)
ax.text(A_MOVE / G + 0.05, 5.6, f"시험 동작 move:0.15\n최대 {A_MOVE/G:.2f} g", fontsize=9)
ax.axvline(5 / G, color="#888", lw=1, ls=":")
ax.text(5 / G + 0.05, 5.6, "Schmalz 예제\n5 m/s²", fontsize=8.5, color="#666")
ax.set_xlim(0, 7); ax.set_ylim(0, 6.4)
ax.set_xlabel("가속도 (g)"); ax.set_ylabel("힘 (N)")
ax.set_title(f"얼마나 빨리 옮겨도 되나: 60 kPa 컵 힘 vs 필요한 힘 (보드 {M*1e3:.0f} g)", fontsize=11)
ax.grid(alpha=0.3); ax.legend(fontsize=8.5, loc="upper left")
fig.subplots_adjust(right=0.74)
fig.savefig(OUT / "fig_ind_accel.png", dpi=160)
plt.close(fig)

# ------------------------------------------------------------------ 6) 연구 보드와 비교
names = [n for n, _, _ in LIT] + ["Pico W (우리)\n21×51 mm"]
mass = [g for _, g, _ in LIT] + [M * 1e3]
static = [f for _, _, f in LIT] + [M * G / 2]
fig, axs = plt.subplots(1, 2, figsize=(11.5, 4.4))
cols = ["#9aa5ab"] * len(LIT) + ["#2f8a5c"]
axs[0].bar(range(len(names)), mass, color=cols, ec="k", lw=0.5)
for i, v in enumerate(mass):
    axs[0].text(i, v + 0.3, f"{v:g} g", ha="center", fontsize=9)
axs[0].set_xticks(range(len(names)), names, fontsize=8.5)
axs[0].set_ylabel("보드 무게 (g)")
axs[0].set_title("IJEEE 2025 시험 보드와 무게 비교", fontsize=11)
axs[0].grid(axis="y", alpha=0.3)
ax = axs[1]
x = list(range(len(names)))
ax.bar([i - 0.2 for i in x], static, 0.4, color=cols, ec="k", lw=0.5, label="컵당 정적 힘 (무게 ÷ 컵 2개, 논문 방식)")
dyn = M * (G + A_MOVE / MU_DRY) * S_SCHMALZ / 2
ax.bar(len(names) - 1 + 0.2, dyn, 0.4, color=C_REQ, ec="k", lw=0.5, label="우리: 컵당 동적 필요 힘 (하중 경우 II, S=2)")
for i, v in enumerate(static):
    ax.text(i - 0.2, v * 1.15, f"{v:.3f}", ha="center", fontsize=8)
ax.text(len(names) - 1 + 0.2, dyn * 1.15, f"{dyn:.2f}", ha="center", fontsize=8)
ax.set_yscale("log"); ax.set_ylim(0.01, 3)
ax.set_yticks([0.01, 0.1, 1], ["0.01", "0.1", "1"]); ax.minorticks_off()
ax.set_xticks(x, names, fontsize=8.5)
ax.set_ylabel("컵당 힘 (N, 로그)")
ax.set_title("정적 무게만 보면 0.05 N, 고속 이송을 넣으면 약 20배", fontsize=11)
ax.legend(fontsize=8, loc="upper left")
ax.grid(axis="y", alpha=0.3, which="both")
fig.tight_layout()
fig.savefig(OUT / "fig_ind_literature.png", dpi=160)
plt.close(fig)

nums["results_used"] = [dict(config=c, dp_kpa=d, outcome=o, source=s) for c, d, o, s in RESULTS]
nums["literature_ijeee2025"] = [dict(board=n.split("\n")[0], mass_g=g, force_per_cup_N=f) for n, g, f in LIT]
(OUT / "numbers.json").write_text(json.dumps(nums, ensure_ascii=False, indent=2), encoding="utf-8")
print(OUT)
for c, v in nums["configs"].items():
    print(f"{c:12s} F공칭 {v['F_nominal_N']:.2f} N  F유효 {v['F_eff80_N']:.2f} N  S(μ.5) {v['S_case2_mu05_nominal']:.2f}/{v['S_case2_mu05_eff']:.2f}  "
          f"S(μ.3) {v['S_case2_mu03_nominal']:.2f}/{v['S_case2_mu03_eff']:.2f}  SMC {v['smc_ratio_nominal']:.0f}배  "
          f"S2 진공 {v['dp_for_S2_mu05_nominal_kpa']:.0f}/{v['dp_for_S2_mu05_eff_kpa']:.0f} kPa  a_max(S2) {v['a_max_S2_mu05_eff_g']:.1f}/{v['a_max_S2_mu03_eff_g']:.1f} g")
print("필요 힘 S=1:", {k: round(v, 3) for k, v in nums["required_N_S1"].items()})
