"""[미니 SMT 백엔드] 새 에셋 미리보기 그림 (make_smt_steps.py 가 만든 preview/*.npz -> preview/*.png)

시스템 Python 의 matplotlib 로 그린다 (CadQuery 가상환경 아님):
    cd ~/Desktop/pcb_ws/isaac/picow_cell/cad
    python3 render_smt_previews.py              # 전부 + 한 장에 모은 overview.png
    python3 render_smt_previews.py tripler      # 이름에 tripler 가 들어간 것만
matplotlib 3D 는 면을 하나씩 정렬해 그리므로 겹친 곳이 가끔 어긋나 보인다 (모양 확인용).
"""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

PREVIEW = Path(__file__).resolve().parent.parent / "assets" / "SMT_asset" / "preview"
LIGHT = np.array([0.4, -0.5, 0.8]) / np.linalg.norm([0.4, -0.5, 0.8])


def load(path):
    data = np.load(path)
    colors = data["colors"]
    return [(data[f"v{i}"], data[f"t{i}"], colors[i]) for i in range(len(colors))]


def draw(ax, meshes, elev=28, azim=-58, title=None):
    polys, faces = [], []
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for v, t, c in meshes:
        tri = v[t]
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        shade = 0.45 + 0.55 * np.clip(np.abs(n @ LIGHT), 0, 1)
        polys.append(tri)
        faces.append(np.clip(np.outer(shade, c), 0, 1))
        lo, hi = np.minimum(lo, v.min(0)), np.maximum(hi, v.max(0))
    coll = Poly3DCollection(np.concatenate(polys), facecolors=np.concatenate(faces), linewidths=0)
    ax.add_collection3d(coll)
    mid, span = (lo + hi) / 2, (hi - lo).max() / 2
    for setter, m in zip((ax.set_xlim, ax.set_ylim, ax.set_zlim), mid):
        setter(m - span, m + span)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()
    size = hi - lo
    ax.set_title(f"{title}\n{size[0]:.0f} x {size[1]:.0f} x {size[2]:.1f} mm", fontsize=9)


def main(filters):
    files = sorted(p for p in PREVIEW.glob("*.npz") if not filters or any(f in p.stem for f in filters))
    for p in files:
        fig = plt.figure(figsize=(6, 5), dpi=110)
        ax = fig.add_subplot(projection="3d")
        draw(ax, load(p), title=p.stem)
        fig.savefig(p.with_suffix(".png"), bbox_inches="tight")
        plt.close(fig)
        print(f"[render] {p.with_suffix('.png').name}", flush=True)
    if not filters:                                              # 한 장에 모은 그림 (큰 조립품 2 개는 빼고)
        small = [p for p in files if "preview" not in p.stem]
        cols = 5
        rows = (len(small) + cols - 1) // cols
        fig = plt.figure(figsize=(cols * 3.2, rows * 3.0), dpi=100)
        for i, p in enumerate(small):
            draw(fig.add_subplot(rows, cols, i + 1, projection="3d"), load(p), title=p.stem)
        fig.tight_layout()
        fig.savefig(PREVIEW / "overview.png")
        print("[render] overview.png")


if __name__ == "__main__":
    main([a for a in sys.argv[1:] if not a.startswith("-")])
