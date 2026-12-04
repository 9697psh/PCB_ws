"""
==========================================================================
 evaluate.py — 시험 사진(data/test) 검사 결과를 정답과 비교해서 채점
==========================================================================

실행:
    python run_inspection.py --source data/test        # → results/results.csv
    python evaluate.py                                  # 기본: results/results.csv 채점

    # 비교 실험 결과도 채점 가능
    python evaluate.py --pred results/patchcore_yolo/yolo_pcb/results.csv
    python evaluate.py --pred results/yolo_only/yolo_pcb/results.csv

■ 정답 (prepare_dataset.py 가 만든 data/test/ground_truth.csv)
    정상 → normal,  부품 누락 → missing,  조립 불량(틀어짐) → misaligned,  파손 → broken
    (other = 기타 불량: PatchCore 는 이상하다는데 YOLO 가 못 찾음. 정답에는 없고 판정에만 나올 수 있다)

■ 가장 중요한 숫자: "불량 → 정상 통과"
    불량을 정상으로 내보낸 수. 공장에서 제일 나쁜 실수라서 따로 보여 준다.
"""
import argparse
import csv
from collections import Counter
from pathlib import Path

import config

ORDER = ["normal", "missing", "misaligned", "broken", "other"]
KO_TO_EN = {v: k for k, v in config.LABEL_KO.items()}       # run_inspection.py 는 판정을 한글로 저장한다


def read_pred(path):
    pred = {}
    with open(path, encoding="utf-8-sig") as f:
        for r in csv.DictReader(f):
            name = r.get("file") or r.get("image")
            label = r.get("label") or r.get("판정")
            pred[Path(name).name] = KO_TO_EN.get(label, label)
    return pred


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pred", type=Path, default=config.RESULT_DIR / "results.csv", help="검사 결과 CSV")
    ap.add_argument("--truth", type=Path, default=config.DATA_DIR / "test" / "ground_truth.csv")
    args = ap.parse_args()

    with open(args.truth, encoding="utf-8-sig") as f:
        truth = {r["file"]: r for r in csv.DictReader(f)}
    pred = read_pred(args.pred)
    missing = [k for k in truth if k not in pred]
    if missing:
        print(f"[주의] 결과에 없는 시험 사진 {len(missing)} 장 (예: {missing[:3]}) — 채점에서 뺍니다")

    pairs = [(truth[k]["truth"], pred[k]) for k in truth if k in pred]
    if not pairs:
        raise SystemExit("채점할 사진이 없습니다. --pred 경로를 확인하세요.")
    cm = Counter(pairs)
    labels = ORDER + sorted({p for _, p in pairs} - set(ORDER))

    print(f"\n채점: {args.pred}  ({len(pairs)} 장)\n")
    print("정답 \\ 판정    " + "".join(f"{config.LABEL_KO.get(p, p):>12s}" for p in labels) + "       정답률")
    for t in ORDER:
        n = sum(cm[(t, p)] for p in labels)
        if n == 0:
            continue
        row = "".join(f"{cm[(t, p)]:12d}" for p in labels)
        print(f"{config.LABEL_KO[t]:12s}" + row + f"   {cm[(t, t)] / n * 100:6.1f}%  ({cm[(t, t)]}/{n})")

    correct = sum(cm[(t, t)] for t in ORDER)
    defects = [(t, p) for t, p in pairs if t != "normal"]
    passed = sum(1 for t, p in defects if p == "normal")
    false_alarm = sum(1 for t, p in pairs if t == "normal" and p != "normal")
    normals = sum(1 for t, _ in pairs if t == "normal")
    print(f"\n전체 정확도          {correct / len(pairs) * 100:6.1f}%  ({correct}/{len(pairs)})")
    print(f"정상/불량 구분 정확도 "
          f"{sum(1 for t, p in pairs if (t == 'normal') == (p == 'normal')) / len(pairs) * 100:6.1f}%")
    print(f"★ 불량 → 정상 통과    {passed} 장 / 불량 {len(defects)} 장")
    print(f"  정상 → 불량 오탐    {false_alarm} 장 / 정상 {normals} 장")

    wrong = [(k, truth[k]["truth"], pred[k], truth[k]["source"]) for k in truth if k in pred and truth[k]["truth"] != pred[k]]
    if wrong:
        print("\n틀린 사진:")
        for k, t, p, s in wrong[:30]:
            print(f"  {k:40s} 정답 {t:10s} 판정 {p:10s} ({s})")


if __name__ == "__main__":
    main()
