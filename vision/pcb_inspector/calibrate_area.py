"""정상 사진으로 '초록 보드 면적 비율' 측정 잡음을 잰다 → thresholds.yaml 의 x_ok 근거

  python calibrate_area.py                   # 기본: PatchCore 학습·검증용 정상 사진 (시험셋은 쓰지 않는다)
x_ok 는 정상 샘플 측정 잡음 안쪽이면 0 점이 되도록 정한다 (설계 문서 6-1). 결과는 출력만 하고 파일은 고치지 않는다.
"""
import argparse
from pathlib import Path

import cv2
import numpy as np

from inspector import Inspector

BASE = Path.home() / "vision/model/yolo/pcb_inspection_compare/pcb_inspection/data/patchcore"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dirs", nargs="+", default=[str(BASE / "train/good"), str(BASE / "val/good")])
    args = ap.parse_args()
    insp = Inspector(with_yolo=False)
    ratios, s_rgb = [], []
    for d in args.dirs:
        for p in sorted(Path(d).glob("*.png")):
            rgb = np.ascontiguousarray(cv2.imread(str(p))[:, :, ::-1])
            aligned, model, info = insp.align(rgb)
            ratios.append(insp.board_area_ratio(aligned))
            s_rgb.append(insp.patchcore_score(model) / insp.threshold)
    r = np.array(ratios)
    dev = np.abs(1 - r)
    print(f"정상 {len(r)} 장  면적 비율: 최소 {r.min():.4f}, 중앙 {np.median(r):.4f}, 최대 {r.max():.4f}")
    print(f"  |1 − 비율|: 평균 {dev.mean():.4f}, 표준편차 {dev.std():.4f}, 최대 {dev.max():.4f}, "
          f"평균+3σ {dev.mean() + 3 * dev.std():.4f}")
    print(f"  s_rgb(정상): 최대 {max(s_rgb):.3f}, 99 백분위 {np.percentile(s_rgb, 99):.3f}")
    print(f"→ 추천 x_ok (면적 손실) ≈ max(최대, 평균+3σ) = {max(dev.max(), dev.mean() + 3 * dev.std()):.4f}")


if __name__ == "__main__":
    main()
