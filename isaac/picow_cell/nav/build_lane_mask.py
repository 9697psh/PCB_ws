#!/usr/bin/env python3
"""AMR 통로 가중치 지도를 만든다 (v4 공장) -> nav/pcb_factory_v4_lanes.png / .yaml

    python3 nav/build_lane_mask.py            # Isaac 없이 돈다 (보통 python3). 배치나 Nav2 지도를 바꾼 뒤 다시 실행
    python3 nav/build_lane_mask.py --show     # 확인용 그림도 저장 (docs/lane_mask.png)

통로 = 바닥 노란 선과 같은 선분 (cell_config_v4 의 값에서 만든다):
    라인 1 AMR 자리 -> 남북 통로 (x AMR_SPINE_X) -> 구역마다 동쪽으로 정차 자리까지
그림의 뜻 (Nav2 KeepoutFilter 가 비용으로 읽는다): 통로 가운데(노란 선)가 가장 싸다 (LANE_HALF 안 = 0).
    거기서 멀어질수록 LANE_RAMP 에 걸쳐 0 -> LANE_OUTSIDE 로 오르고, 더 밖은 LANE_OUTSIDE (0 ~ 100. 100 이면 못 가는 곳)
    가운데가 가장 싸야 경로가 선 위로 난다. 폭 안을 모두 0 으로 두었더니 (반폭 0.35 m) 경로가 통로 가장자리로 치우쳤다 (2026-12-01)
못 가는 곳이 아니라 "비싼 곳"이라, 통로가 막히면 AMR 은 통로 밖으로 돌아간다.
근거와 조정 과정: docs/amr_lane_decision.md
"""
import sys
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import cell_config_v4 as cfg  # noqa: E402

LANE_HALF = 0.05       # 통로 가운데에서 이 거리까지는 비용 0 (m). 지도 한 칸
LANE_RAMP = 1.2        # 그 밖으로 이 폭에 걸쳐 비용이 오른다 (m)
LANE_OUTSIDE = 80      # 통로 밖 비용 (0 ~ 100)


def lane_segments():
    """통로 선분 [((x0, y0), (x1, y1)), ...]"""
    dock, spine = cfg.AMR_DOCK, cfg.AMR_SPINE_X
    stops = {zone: cfg.AMR_STOPS[zone] for zone in cfg.UNLOAD_ZONES}
    ys = [s[1] for s in stops.values()] + [dock[1]]
    segments = [((dock[0], dock[1]), (spine, dock[1])), ((spine, min(ys)), (spine, max(ys)))]
    segments += [((spine, s[1]), (s[0], s[1])) for s in stops.values()]
    return segments


def main():
    base = yaml.safe_load(open(cfg.NAV_MAP_YAML))
    height, width = np.array(Image.open(cfg.NAV_MAP_YAML.with_suffix(".png"))).shape
    res, (ox, oy) = base["resolution"], base["origin"][:2]
    yy, xx = np.mgrid[0:height, 0:width]
    wx, wy = ox + (xx + 0.5) * res, oy + (height - 1 - yy + 0.5) * res
    dist = np.full((height, width), 1e9)
    for (x0, y0), (x1, y1) in lane_segments():
        vx, vy = x1 - x0, y1 - y0
        t = np.clip(((wx - x0) * vx + (wy - y0) * vy) / (vx * vx + vy * vy), 0.0, 1.0)
        dist = np.minimum(dist, np.hypot(wx - (x0 + t * vx), wy - (y0 + t * vy)))
    cost = np.clip((dist - LANE_HALF) / LANE_RAMP, 0.0, 1.0) * LANE_OUTSIDE
    # map_server (mode: scale) 는 어두울수록 큰 값으로 읽는다: 값 = 99 * (p - free) / (occ - free), p = (255 - 픽셀) / 255
    free_thresh, occupied_thresh = 0.001, 1.0
    p = cost / 99.0 * (occupied_thresh - free_thresh) + free_thresh
    p[cost == 0] = 0.0
    out = cfg.NAV_MAP_YAML.with_name(cfg.NAV_MAP_YAML.stem.replace("_map", "_lanes") + ".png")
    Image.fromarray(np.round(255 * (1.0 - p)).astype(np.uint8)).save(out)
    out.with_suffix(".yaml").write_text(yaml.safe_dump(
        {"image": out.name, "mode": "scale", "resolution": res, "origin": [ox, oy, 0.0], "negate": 0,
         "occupied_thresh": occupied_thresh, "free_thresh": free_thresh}, sort_keys=False))
    print(f"통로 지도: {out.with_suffix('.yaml')} ({width} x {height}), 통로 선분 {len(lane_segments())} 개, "
          f"반폭 {LANE_HALF} m, 통로 밖 비용 {LANE_OUTSIDE}")
    if "--show" in sys.argv:
        img = np.array(Image.open(cfg.NAV_MAP_YAML.with_suffix(".png")))
        shade = 255 - (cost / 100.0 * 110).astype(np.uint8)
        rgb = np.stack([np.full_like(shade, 255), shade, shade], -1)
        rgb[img < 100] = (90, 90, 90)
        show = cfg.CELL_DIR / "docs" / "lane_mask.png"
        Image.fromarray(rgb).resize((width * 2, height * 2), Image.NEAREST).save(show)
        print(f"확인용 그림: {show} (흰색 = 통로, 붉을수록 비싼 곳, 회색 = 장애물)")


if __name__ == "__main__":
    main()
