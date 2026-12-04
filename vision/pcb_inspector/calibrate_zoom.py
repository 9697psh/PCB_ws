"""정상 학습 사진(시험셋 제외)으로 부품별 깊이 잔차 바닥값을 잰다 → models_zoom/slot_noise.json

들뜸·기울기 측정(rgbd_inspector.slot_depth)은 정상 높이 지도와의 잔차라서, 모양이 복잡한 부품(버튼 캡, 작은 LED, USB)은
정상이어도 잔차가 남는다. 부품마다 정상 사진에서 나온 최대값을 바닥값으로 두고 측정값에서 뺀다 (설계 6-1: x_ok = 정상 잡음).

  python calibrate_zoom.py
"""
import json
from pathlib import Path

import numpy as np

import zoom_common as zc
from rgbd_inspector import HERE, ZoomInspector

SDG = Path.home() / "Desktop/pcb_ws/isaac/picow_cell/sdg/output/zoom_train100"


def main():
    insp = ZoomInspector(noise_floor=False)
    split = json.loads((HERE / "data_zoom/split.json").read_text())
    keys = split["normals"]["train"] + split["normals"]["val"]
    vals = {}
    for k in keys:
        rgb, depth, gt, _, _ = zc.load_sample(SDG / k.split("/")[1])
        r = insp.inspect(rgb, depth, gt["camera"]["K"], force_evidence=True)
        for c, v in r["slots"].items():
            if v.get("present"):
                vals.setdefault(c, {"lift_mm": [], "tilt_deg": []})
                vals[c]["lift_mm"].append(v["lift_mm"])
                vals[c]["tilt_deg"].append(v["tilt_deg"])
    floor = {c: {m: round(float(np.max(x)), 3) for m, x in d.items()} for c, d in vals.items()}
    out = HERE / "models_zoom/slot_noise.json"
    out.write_text(json.dumps({"normals": len(keys), "floor": floor}, ensure_ascii=False, indent=1))
    print(f"정상 {len(keys)} 장 → {out}")
    for c, f in floor.items():
        print(f"  {c:16s} 들뜸 바닥 {f['lift_mm']:.3f} mm, 기울기 바닥 {f['tilt_deg']:.2f}°")


if __name__ == "__main__":
    main()
