"""그리퍼 STL 미리보기 (정면 / 측면 / 아래에서 본 모습 + Pico W 위 컵 위치) -> gripper_preview.png
실행: python3 ~/scara_description/tools/preview_gripper.py"""
import json
import struct
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, Rectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

ROOT = Path("/home/rokey/scara_description")
P = json.loads((ROOT / "gripper_params.json").read_text(encoding="utf-8"))
plt.rcParams["font.family"] = ["NanumGothic", "Noto Sans CJK KR", "DejaVu Sans"]


def load(name):
    b = (ROOT / "meshes" / name).read_bytes()
    n = struct.unpack("<I", b[80:84])[0]
    a = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return a["v"].reshape(-1, 3, 3) * 1000.0      # mm


def shade(t, color):
    """면 법선과 빛 방향으로 밝기를 매긴 색 (오래된 matplotlib 에 shade 옵션이 없어서)"""
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    light = np.array([-0.4, -0.6, 0.7]); light /= np.linalg.norm(light)
    k = 0.45 + 0.55 * np.abs(n @ light)
    rgb = np.array(matplotlib.colors.to_rgb(color))
    return np.clip(k[:, None] * rgb + (1 - k[:, None]) * 0.05, 0, 1)


STY = json.loads((ROOT / "gripper_style.json").read_text(encoding="utf-8"))
groups = [(f"gripper_{g}.stl", matplotlib.colors.to_hex(STY[g]["color"])) for g in ("frame", "compliance", "cups")]
shaft = load("shaft.stl") + np.array([350.0, 0, -124.0])
shaft = shaft[(shaft[:, :, 2] < 45).all(1)]         # 샤프트 아래쪽만

fig = plt.figure(figsize=(14, 5.2))
views = [("정면 (그리퍼 x-z)", 0, -90), ("측면 (그리퍼 y-z)", 0, 0), ("비스듬히", 22, -55)]
for k, (title, el, az) in enumerate(views):
    ax = fig.add_subplot(1, 4, k + 1, projection="3d")
    ax.add_collection3d(Poly3DCollection(shaft, facecolor="#e6e6e6", edgecolor="none", alpha=0.6))
    for f, c in groups:
        t = load(f)
        ax.add_collection3d(Poly3DCollection(t, facecolors=shade(t, c), edgecolor="none", linewidth=0))
    ax.set_xlim(-25, 25); ax.set_ylim(-25, 25); ax.set_zlim(-52, 30)
    ax.set_box_aspect((50, 50, 82))
    ax.view_init(el, az)
    ax.set_title(title, fontsize=10)
    ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z (mm)")
    ax.tick_params(labelsize=7)

# 아래에서 본 컵 자리 (보드 좌표: 긴 변 y, USB +y)
ax = fig.add_subplot(1, 4, 4)
ax.add_patch(Rectangle((-10.5, -25.5), 21, 51, fc="#2f6b3a", ec="k", lw=0.8))
ax.add_patch(Rectangle((-4, 20.8), 8, 6.05, fc="#bbbbbb", ec="k", lw=0.5))
ax.text(0, 23.8, "USB", ha="center", va="center", fontsize=7)
ax.add_patch(Rectangle((-3.5, -1.95), 7, 7, fc="#222", ec="w", lw=0.5))
ax.text(5, 1.5, "RP2040", fontsize=7, color="w", va="center")
ax.add_patch(Rectangle((-6, -17.3), 12, 10, fc="#9aa0a6", ec="k", lw=0.5))
ax.text(0, -18.8, "RF 실드", fontsize=7, color="w", ha="center", va="top")
for y in np.arange(20) * 2.54 - 24.13:
    for x in (-8.89, 8.89):
        ax.add_patch(Circle((x, y), 0.5, fc="#d4af37", ec="none"))
mid = P["board_to_tcp"]["tcp_xy_in_board_mm"][1]
for n, c in P["cups"].items():
    y = mid + c["x_mm"]
    ax.add_patch(Circle((0, y), c["diameter_mm"] / 2, fc="none", ec="#ff5a36", lw=1.6))
    ax.text(-9.6, y, f"컵 {n.upper()} Ø{c['diameter_mm']:g}", fontsize=7, color="#ffd2c4", va="center")
ax.plot(0, mid, "x", color="#ffd400", ms=8, mew=2)
ax.text(1.2, mid, "TCP", fontsize=7, color="#ffd400", va="center")
ax.set_xlim(-14, 14); ax.set_ylim(-28, 29); ax.set_aspect("equal")
ax.set_title(f"Pico W 위 컵 자리 (피치 {P['cup_pitch_mm']} mm)", fontsize=10)
ax.set_xlabel("보드 x (mm)"); ax.set_ylabel("보드 y (mm)")
fig.suptitle(f"GX4 2컵 흡착 그리퍼  |  툴 길이 {P['tool_length_mm']:g} mm, 질량 {P['mass_kg'] * 1000:.0f} g (근사)", fontsize=11)
fig.tight_layout()
out = ROOT / "gripper_preview.png"
fig.savefig(out, dpi=130)
print(out)
