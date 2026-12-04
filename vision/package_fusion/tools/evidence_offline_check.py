"""evidence.py 오프라인 시험: 촬영 폴더 -> FusionJudge(evidence) -> S6 dict(약속 검사) + ⑲ 근거 그림
사용: python test_evidence.py <촬영 폴더> <fusion_model.pt> <출력 폴더> <패널 수>
"""
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

PKG = Path("/home/rokey/vision/package_fusion/src/pcb_inspection_ros/pcb_inspection_ros")
sys.path.insert(0, str(PKG))
import evidence                       # noqa: E402
import smt_contract as smt            # noqa: E402
from fusion_judge import FusionJudge, unit_confidence   # noqa: E402

raw, pt, out = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3])
n_want = int(sys.argv[4])
out.mkdir(parents=True, exist_ok=True)
fj = FusionJudge(pt)
saved, t_exp = 0, []
for js in sorted(raw.glob("aoi_panel_*.json")):
    info = json.loads(js.read_text())
    if not any(u["label"] != 0 for u in info["units"]):
        continue
    rgb = cv2.imread(str(raw / info["image"]))[:, :, ::-1].copy()
    depth = np.load(raw / info["depth"]).astype(np.float32)
    W = rgb.shape[1]
    mmpp = info["camera"].get("mm_per_px") or info["camera"]["to_panel_top_m"] * 1000.0 / (733.0 * W / 640.0)
    units_in = [dict(unit=u["unit"], center_px=u["center_px"], bbox_px=u["bbox_px"]) for u in info["units"]]
    corners = {u["unit"]: np.float32([[u["bbox_px"][0], u["bbox_px"][1]], [u["bbox_px"][2], u["bbox_px"][1]],
                                      [u["bbox_px"][2], u["bbox_px"][3]], [u["bbox_px"][0], u["bbox_px"][3]]]) for u in info["units"]}
    evs = []
    res, ms = fj.judge(rgb, depth, units_in, float(info.get("panel_yaw_deg", 0.0)), mmpp, evidence=evs)
    ev_by = {e["unit"]: e for e in evs}
    t0 = time.perf_counter()
    units, drawn = [], []
    for r in res:
        idx = r["unit"]
        exp = evidence.explain(r, ev_by.get(idx), corners[idx])
        entry = {"unit_index": idx, "label": r["label"], "confidence": unit_confidence(r), "result": r["result"], "scores": r["scores"],
                 **evidence.s6_fields(exp)}
        if not entry["defects"]:
            entry.pop("defects")
        units.append(entry)
        drawn.append({"unit_index": idx, "corners": corners[idx], "result": r["result"], "explain": exp, "ev": ev_by.get(idx)})
    pid = int(info["panel_id"])
    d = {"panel_id": pid, "units": units, "model": fj.model_name, "elapsed_ms": ms["total"]}
    img = evidence.draw_panel_evidence(rgb, pid, d, drawn)
    t_exp.append((time.perf_counter() - t0) * 1000)
    body = smt.loads(smt.dumps(d))
    problems = smt.check(smt.UNIT_RESULTS, body)
    (out / f"panel_{pid:03d}_s6.json").write_text(json.dumps(body, ensure_ascii=False, indent=1))
    cv2.imwrite(str(out / f"panel_{pid:03d}_annotated.png"), img)
    truth = [(u["unit"], u["board"].replace("PicoW_", "")) for u in info["units"]]
    print(f"panel {pid}: 약속 검사 {problems or 'OK'}, 판정 {ms['total']:.0f} ms + 근거 {t_exp[-1]:.0f} ms")
    for u, (_, b) in zip(units, truth):
        if u["result"] != "NORMAL":
            print(f"   {u['unit_index']} [{b}] {u['reason']}")
    saved += 1
    if saved >= n_want:
        break
print(f"근거 만들기 평균 {np.mean(t_exp):.0f} ms")
