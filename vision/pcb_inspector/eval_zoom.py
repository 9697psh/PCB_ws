"""zoom RGB-D 파이프라인을 따로 남겨 둔 시험셋(학습에 없는 CAD 에셋 + 다른 seed)으로 평가

  python eval_zoom.py --test <SDG 시험 폴더> --out results_zoom

기대 판정: gt.json 의 정답 수치를 "완벽한 측정"으로 보고 같은 점수 규칙(scoring.decide)에 넣은 결과.
           CAD 파손·조립불량 에셋은 정답 수치가 없어 라벨(1 / 3)만 기대값으로 쓴다.
측정 오차: 관문과 상관없이 증거 단계를 끝까지 돌린 결과(force_evidence)로 위치 이탈·회전·들뜸·누락을 정답과 비교.
결과: results.csv, summary.json, report.md, overlay/*.jpg
"""
import argparse
import csv
import json
import time
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np

import scoring
import zoom_common as zc
from inspector import load_cfg
from rgbd_inspector import ZoomInspector

LABEL = {0: "정상", 1: "파손", 2: "누락", 3: "조립불량"}
CAD_LABEL = {"break": 1, "missing": 2, "assemble_error": 3}


def expected(gt, cfg):
    """정답 수치 → (기대 라벨, 기대 처분 또는 None, 기대 등급 또는 None)"""
    k, d = gt["kind"], gt["defects"]
    defects = []
    if k == "normal":
        pass
    elif k == "missing":
        defects = [{"type": "missing", "comp_class": zc.COMP_CLASS[m["class"]], "conf": 1.0} for m in d["missing"]]
    elif k == "offset":
        defects = [{"type": "offset", "conf": 1.0, "meas": {"offset_mm": d["offset"]["offset_mm"]}}]
    elif k == "rotation":
        defects = [{"type": "rotation", "conf": 1.0, "meas": {"rotation_deg": abs(d["rotation"]["theta_deg"])}}]
    elif k == "lift":
        defects = [{"type": "lift", "conf": 1.0, "meas": {"lift_mm": d["lift"]["dh_mm"], "tilt_deg": d["lift"]["theta_deg"]}}]
    elif k == "cad":
        if d["cad_kind"] == "missing":
            defects = [{"type": "missing", "comp_class": zc.COMP_CLASS[c], "conf": 1.0} for c in d["parts_absent"]]
        else:
            return CAD_LABEL[d["cad_kind"]], None, "DEFECT"
    r = scoring.decide(defects, cfg)
    return r["label"], r["disposition"], r["grade"]


def overlay(rgb_b, res, path, gt_text):
    img = np.ascontiguousarray(rgb_b[:, :, ::-1]).copy()
    col = {"NORMAL": (0, 170, 0), "REPAIRABLE": (0, 140, 255), "SCRAP": (0, 0, 230), "RECHECK": (200, 0, 200)}
    c = col.get(res["disposition"], (255, 255, 255))
    cv2.rectangle(img, (0, 0), (img.shape[1], 70), (255, 255, 255), -1)
    cv2.putText(img, f"{res['disposition']} {res['grade']} L{res['label']}", (6, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, c, 2)
    s = res["scores"]
    cv2.putText(img, f"miss {s['missing']:.0f} brk {s['break']:.0f} asm {s['assembly']:.0f} | s_rgb {res['gate']['s_rgb']:.2f}"
                f" s_geo {res['gate']['s_geo']:.2f}", (6, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (40, 40, 40), 1)
    cv2.putText(img, gt_text[:60], (6, 64), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (90, 90, 90), 1)
    cv2.imwrite(str(path), img)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--test", required=True)
    ap.add_argument("--out", default="results_zoom")
    ap.add_argument("--depth-noise-mm", type=float, default=0.0, help="깊이에 더할 가우시안 잡음 σ (mm). 시뮬레이션 깊이는 잡음 0")
    args = ap.parse_args()
    noise_rng = np.random.default_rng(123)
    out = Path(args.out)
    (out / "overlay").mkdir(parents=True, exist_ok=True)
    cfg = load_cfg()
    insp = ZoomInspector(cfg=cfg)
    rows, err = [], defaultdict(list)
    conf_m = np.zeros((4, 4), int)
    disp_pairs, gate_by_kind, times = [], defaultdict(list), []
    for d in sorted(Path(args.test).glob("0*")):
        rgb, depth, gt, _, _ = zc.load_sample(d)
        if args.depth_noise_mm > 0:
            depth = depth + noise_rng.normal(0, args.depth_noise_mm / 1000.0, depth.shape)
        K = gt["camera"]["K"]
        res = insp.inspect(rgb, depth, K)                        # 실제 판정 (관문 포함)
        full = insp.inspect(rgb, depth, K, force_evidence=True)  # 측정 오차용 (증거 끝까지)
        e_label, e_disp, e_grade = expected(gt, cfg)
        conf_m[e_label, res["label"]] += 1
        if e_disp:
            disp_pairs.append((gt["kind"], e_disp, res["disposition"]))
        kind = gt["kind"] if gt["kind"] != "cad" else f"cad_{gt['defects']['cad_kind']}"
        gate_by_kind[kind].append((res["gate"]["s_rgb"], res["gate"]["s_geo"], res["gate"]["suspicious"], e_grade))
        times.append(res["timing_ms"]["total"])
        g = gt["defects"]
        sl = full["slots"]
        if gt["kind"] == "offset":
            c = g["offset"]["class"]
            if sl.get(c, {}).get("offset_mm") is not None:
                err["offset_mm"].append((g["offset"]["offset_mm"], sl[c]["offset_mm"], c))
        if gt["kind"] == "rotation":
            c = g["rotation"]["class"]
            if sl.get(c, {}).get("rotation_deg") is not None:
                err["rotation_deg"].append((abs(g["rotation"]["theta_deg"]), abs(sl[c]["rotation_deg"]), c))
        if gt["kind"] == "lift":
            c = g["lift"]["class"]
            v = sl.get(c, {})
            err["lift_mm"].append((g["lift"]["dh_mm"], v.get("lift_mm", v.get("sink_mm", 0.0)) or 0.0, c))
            if v.get("tilt_deg") is not None:
                err["tilt_deg"].append((g["lift"]["theta_deg"], v["tilt_deg"], c))
        if gt["kind"] == "missing" or (gt["kind"] == "cad" and g.get("cad_kind") == "missing"):
            parts = [m["class"] for m in g["missing"]] if gt["kind"] == "missing" else g["parts_absent"]
            flagged = {x["slot"] for x in full["defects"] if x["type"] == "missing"}
            for p in parts:
                err["missing_found"].append((p, p in flagged))
        if gt["kind"] == "normal":
            err["normal_false_missing"].append(sum(1 for x in full["defects"] if x["type"] == "missing"))
            for c, v in sl.items():
                if v.get("offset_mm") is not None:
                    err["normal_offset_mm"].append(v["offset_mm"])
                    err["normal_rotation_deg"].append(abs(v["rotation_deg"]))
                    err["normal_lift_mm"].append(v["lift_mm"])
        gt_text = f"GT {gt['kind']} {json.dumps(g, ensure_ascii=False)}"
        overlay(zc.align_sample(rgb, depth, K, golden_gray=insp.golden_gray)["rgb_b"], res,
                out / "overlay" / f"{d.name}_{gt['kind']}_{res['disposition']}.jpg", gt_text)
        rows.append({"id": d.name, "kind": kind, "expected_label": e_label, "label": res["label"],
                     "expected_disp": e_disp or "", "disposition": res["disposition"], "grade": res["grade"],
                     "reasons": " / ".join(res["reasons"]), "s_rgb": res["gate"]["s_rgb"], "s_geo": res["gate"]["s_geo"],
                     "area_loss": res["gate"]["area_loss"], "suspicious": res["gate"]["suspicious"],
                     "gt": json.dumps(g, ensure_ascii=False), "detail": json.dumps(res, ensure_ascii=False, default=str)})
        print(f"{d.name} {kind:22s} 기대 {e_label} {e_disp or '-':10s} → {res['label']} {res['disposition']:10s} "
              f"s_rgb {res['gate']['s_rgb']:.2f} s_geo {res['gate']['s_geo']:.2f} loss {res['gate']['area_loss']:.3f} "
              f"| {'; '.join(res['reasons'])[:60]}")

    with open(out / "results.csv", "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    def stats(pairs):
        e = np.array([m - t for t, m, *_ in pairs])
        return {"n": len(e), "mean_err": round(float(e.mean()), 3), "mae": round(float(np.abs(e).mean()), 3),
                "max_abs": round(float(np.abs(e).max()), 3)} if len(e) else None
    found = err["missing_found"]
    gate_tab = {k: {"n": len(v), "suspicious": sum(x[2] for x in v),
                    "defect_grade_missed": sum(1 for x in v if x[3] == "DEFECT" and not x[2]),
                    "s_rgb_med": round(float(np.median([x[0] for x in v])), 2),
                    "s_geo_med": round(float(np.median([x[1] for x in v])), 2)} for k, v in gate_by_kind.items()}
    disp_ok = sum(1 for _, e, p in disp_pairs if e == p)
    summary = {
        "depth_noise_mm": args.depth_noise_mm, "n": len(rows), "label_accuracy": round(np.trace(conf_m) / conf_m.sum(), 4), "confusion": conf_m.tolist(),
        "missed_defects_as_normal": int(conf_m[1:, 0].sum()), "false_alarms": int(conf_m[0, 1:].sum()),
        "disposition_agreement": f"{disp_ok}/{len(disp_pairs)}",
        "disposition_mismatch": [(k, e, p) for k, e, p in disp_pairs if e != p],
        "measurement": {"offset_mm": stats(err["offset_mm"]), "rotation_deg": stats(err["rotation_deg"]),
                        "lift_mm": stats(err["lift_mm"]), "tilt_deg": stats(err["tilt_deg"]),
                        "missing_recall": f"{sum(x[1] for x in found)}/{len(found)}",
                        "normal_false_missing": int(sum(err["normal_false_missing"])),
                        "normal_offset_mm_p95": round(float(np.percentile(err["normal_offset_mm"], 95)), 3) if err["normal_offset_mm"] else None,
                        "normal_rotation_deg_p95": round(float(np.percentile(err["normal_rotation_deg"], 95)), 2) if err["normal_rotation_deg"] else None,
                        "normal_lift_mm_p95": round(float(np.percentile(err["normal_lift_mm"], 95)), 3) if err["normal_lift_mm"] else None},
        "gate": gate_tab,
        "ms": {"median": round(float(np.median(times)), 1), "p95": round(float(np.percentile(times, 95)), 1)},
        "raw_errors": {k: v for k, v in err.items() if k in ("offset_mm", "rotation_deg", "lift_mm", "tilt_deg")},
    }
    (out / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2, default=str), encoding="utf-8")
    print(json.dumps({k: v for k, v in summary.items() if k != "raw_errors"}, ensure_ascii=False, indent=2, default=str))


if __name__ == "__main__":
    main()
