"""저장된 사진에 pcb_inspector 를 돌려 정답과 비교한다 (ROS 없이)

  python run_offline.py                                   # 기본: 기존 학습 프로젝트의 data/test (ground_truth.csv)
  python run_offline.py --data <폴더> --gt <정답 csv> --out <결과 폴더> --overlay

같은 PatchCore 점수 · YOLO 박스로 기존 노드 규칙(baseline)도 같이 계산해 나란히 비교한다:
  baseline: PatchCore 점수 < 임계값 → 0 정상, 아니면 가장 확실한 YOLO 박스 클래스, 박스 없음 → 1 파손
결과: <out>/results.csv, summary.json, report.md (+ --overlay 면 overlay/*.jpg)
입력 데이터·모델 파일은 읽기만 한다.
"""
import argparse
import csv
import json
import time
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np

from inspector import Inspector

DEFAULT_DATA = Path.home() / "vision/model/yolo/pcb_inspection_compare/pcb_inspection/data/test"
TRUTH_LABEL = {"normal": 0, "broken": 1, "missing": 2, "misaligned": 3}
NAME = {0: "정상", 1: "파손", 2: "누락", 3: "조립불량"}
BASE_LABEL = {"broken": 1, "missing": 2, "misaligned": 3}


def baseline(r):
    if r["gate"]["s_rgb"] < 1.0:
        return 0
    boxes = [(n, c) for n, c in r["yolo_raw"] if c >= 0.25]
    if not boxes:
        return 1
    return BASE_LABEL[max(boxes, key=lambda b: b[1])[0]]


def confusion(pairs):
    m = np.zeros((4, 4), int)
    for t, p in pairs:
        m[t, p] += 1
    return m


def md_matrix(m, title):
    lines = [f"**{title}** (행 = 정답, 열 = 판정)", "", "| 정답 \\ 판정 | 0 정상 | 1 파손 | 2 누락 | 3 조립불량 | 정확도 |",
             "|---|---|---|---|---|---|"]
    for t in range(4):
        n = m[t].sum()
        lines.append(f"| {t} {NAME[t]} | " + " | ".join(str(v) for v in m[t]) + f" | {m[t, t]}/{n} |")
    acc = np.trace(m) / m.sum()
    return "\n".join(lines) + f"\n\n전체 정확도 **{acc * 100:.1f} %** ({np.trace(m)}/{m.sum()})\n"


def binary(m):
    """정상 vs 불량: 불량을 정상으로 놓친 수, 정상을 불량으로 본 수"""
    miss = int(m[1:, 0].sum())
    false_alarm = int(m[0, 1:].sum())
    return {"defect_recall": round(1 - miss / m[1:].sum(), 3), "missed_defects": miss,
            "false_alarms": false_alarm, "normal_count": int(m[0].sum()), "defect_count": int(m[1:].sum())}


def draw(rgb, r, out_path):
    img = np.ascontiguousarray(rgb[:, :, ::-1]).copy()
    col = {"NORMAL": (0, 180, 0), "REPAIRABLE": (0, 165, 255), "SCRAP": (0, 0, 255), "RECHECK": (255, 0, 255)}
    for d in r["defects"]:
        if "box" in d:
            x1, y1, x2, y2 = (int(v) for v in d["box"])
            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 0, 255), 1)
            cv2.putText(img, f"{d['type']} {d.get('score', 0):.0f}", (x1, max(10, y1 - 3)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 0, 255), 1)
    c = col.get(r["disposition"], (255, 255, 255))
    cv2.putText(img, f"{r['disposition']} {r['grade']} label={r['label']}", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, c, 2)
    s = r["scores"]
    cv2.putText(img, f"miss {s['missing']:.0f} brk {s['break']:.0f} asm {s['assembly']:.0f} anom {s['anomaly']:.0f}"
                f" | s_rgb {r['gate']['s_rgb']:.2f} area {r['gate']['safety_area_ratio']:.3f}",
                (8, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.42, c, 1)
    cv2.imwrite(str(out_path), img)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=str(DEFAULT_DATA))
    ap.add_argument("--gt", default=None, help="정답 csv (file, truth). 기본: <data>/ground_truth.csv")
    ap.add_argument("--out", default=str(Path(__file__).resolve().parent / "results" / time.strftime("%Y%m%d_%H%M%S")))
    ap.add_argument("--overlay", action="store_true", help="판정 그림을 overlay/ 에 저장")
    args = ap.parse_args()
    data, out = Path(args.data), Path(args.out)
    gt_path = Path(args.gt) if args.gt else data / "ground_truth.csv"
    out.mkdir(parents=True, exist_ok=True)
    if args.overlay:
        (out / "overlay").mkdir(exist_ok=True)
    with open(gt_path, encoding="utf-8-sig") as f:
        truth = {row["file"]: row["truth"] for row in csv.DictReader(f)}

    insp = Inspector()
    rows, new_pairs, base_pairs = [], [], []
    disp_by_truth, grade_by_truth = defaultdict(Counter), defaultdict(Counter)
    times, s_rgb_by = [], defaultdict(list)
    for name in sorted(truth):
        bgr = cv2.imread(str(data / name))
        if bgr is None:
            print(f"[건너뜀] 읽을 수 없음: {name}")
            continue
        rgb = np.ascontiguousarray(bgr[:, :, ::-1])
        r = insp.inspect(rgb)
        t = TRUTH_LABEL[truth[name]]
        b = baseline(r)
        new_pairs.append((t, r["label"]))
        base_pairs.append((t, b))
        disp_by_truth[truth[name]][r["disposition"]] += 1
        grade_by_truth[truth[name]][r["grade"]] += 1
        times.append(r["timing_ms"]["total"])
        s_rgb_by[truth[name]].append(r["gate"]["s_rgb"])
        rows.append({"file": name, "truth": t, "label": r["label"], "baseline": b,
                     "disposition": r["disposition"], "grade": r["grade"], "reasons": " / ".join(r["reasons"]),
                     "s_rgb": r["gate"]["s_rgb"], "area_ratio": r["gate"]["safety_area_ratio"],
                     "safety": r["gate"]["safety_triggered"], "missing": r["scores"]["missing"],
                     "break": r["scores"]["break"], "assembly": r["scores"]["assembly"],
                     "anomaly": r["scores"]["anomaly"], "yolo": " ".join(f"{n}:{c}" for n, c in r["yolo_raw"]),
                     "align_match": r["align"]["match"], "ms": r["timing_ms"]["total"],
                     "detail": json.dumps(r, ensure_ascii=False, default=str)})
        if args.overlay:
            draw(rgb, r, out / "overlay" / f"{Path(name).stem}_{r['disposition']}.jpg")
        print(f"{name:34s} 정답 {t} | 새 {r['label']} {r['disposition']:10s} {r['grade']:17s} | 기존 {b} "
              f"| s_rgb {r['gate']['s_rgb']:.2f} area {r['gate']['safety_area_ratio']:.3f} | {r['timing_ms']['total']:.0f} ms")

    with open(out / "results.csv", "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    m_new, m_base = confusion(new_pairs), confusion(base_pairs)
    summary = {
        "n": len(rows), "data": str(data),
        "new": {"accuracy": round(np.trace(m_new) / m_new.sum(), 4), "confusion": m_new.tolist(), **binary(m_new)},
        "baseline": {"accuracy": round(np.trace(m_base) / m_base.sum(), 4), "confusion": m_base.tolist(),
                     **binary(m_base)},
        "disposition_by_truth": {k: dict(v) for k, v in disp_by_truth.items()},
        "grade_by_truth": {k: dict(v) for k, v in grade_by_truth.items()},
        "s_rgb_by_truth": {k: {"min": round(min(v), 3), "median": round(float(np.median(v)), 3), "max": round(max(v), 3)}
                           for k, v in s_rgb_by.items()},
        "ms": {"median": round(float(np.median(times)), 1), "p95": round(float(np.percentile(times, 95)), 1),
               "max": round(max(times), 1)},
        "validated_thresholds": False,
    }
    with open(out / "summary.json", "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    disp_lines = ["| 정답 | NORMAL | REPAIRABLE | SCRAP | RECHECK |", "|---|---|---|---|---|"]
    for k in ("normal", "broken", "missing", "misaligned"):
        c = disp_by_truth[k]
        disp_lines.append(f"| {k} | {c['NORMAL']} | {c['REPAIRABLE']} | {c['SCRAP']} | {c['RECHECK']} |")
    report = [f"# pcb_inspector 오프라인 시험 ({time.strftime('%Y-%m-%d %H:%M')})", "",
              f"- 데이터: `{data}` ({len(rows)} 장, 640×480 RGB, 깊이 없음 → RGB 모드)",
              "- 모델: 비전 패키지 PatchCore + YOLO(detect) 가중치 (읽기만)",
              "- 기준값: `thresholds.yaml` (validated: false, 보정 전 초기값)", "",
              "## ⑦ 라벨 (0~3)", "", md_matrix(m_new, "새 알고리즘"), md_matrix(m_base, "기존 노드 규칙 (같은 점수·박스)"),
              f"- 불량을 정상으로 놓침: 새 {binary(m_new)['missed_defects']} / 기존 {binary(m_base)['missed_defects']}",
              f"- 정상을 불량으로 봄: 새 {binary(m_new)['false_alarms']} / 기존 {binary(m_base)['false_alarms']}", "",
              "## 처분 (정답 종류별)", "", *disp_lines, "",
              "## PatchCore s_rgb (= 점수 / 임계값) 분포", "",
              *[f"- {k}: 최소 {v['min']}, 중앙 {v['median']}, 최대 {v['max']}" for k, v in summary["s_rgb_by_truth"].items()],
              "", f"## 시간 (GPU)\n\n중앙 {summary['ms']['median']} ms, P95 {summary['ms']['p95']} ms, 최대 {summary['ms']['max']} ms",
              ]
    (out / "report.md").write_text("\n".join(report) + "\n", encoding="utf-8")
    print("\n" + "\n".join(report))
    print(f"\n결과 폴더: {out}")


if __name__ == "__main__":
    main()
