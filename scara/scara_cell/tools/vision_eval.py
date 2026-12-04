"""비전 검출 정확도: out/vis 의 사진과 정답(gt.json) 비교. 시스템 python 으로 돈다
실행: python3 ~/scara_cell/tools/vision_eval.py ~/scara_cell/out/vis"""
import json, math, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2, numpy as np
import cell_config as C, vision
d = Path(sys.argv[1]); gt = json.loads((d / "gt.json").read_text())
plane = C.BELT_TOP_Z + 0.0016
errs, miss, flip, extra = [], 0, 0, 0
cam = vision.CameraModel.from_calib()
local = []
for g in gt:
    img = cv2.cvtColor(cv2.imread(str(d / f"shot_{g['shot']}.png")), cv2.COLOR_BGR2RGB)
    dbg = img.copy()
    det = vision.detect(img, plane, cam, debug=dbg)
    cv2.imwrite(str(d / f"det_{g['shot']}.png"), cv2.cvtColor(dbg, cv2.COLOR_RGB2BGR))
    used = set()
    for b in g["boards"]:
        if not (C.VIS_ROI_X[0] + 0.03 <= b["x"] <= C.VIS_ROI_X[1] - 0.03):
            continue
        cand = [(math.hypot(o["x"] - b["x"], o["y"] - b["y"]), k) for k, o in enumerate(det) if k not in used]
        if not cand or min(cand)[0] > 0.01:
            miss += 1; continue
        dist, k = min(cand); used.add(k); o = det[k]
        dyaw = math.degrees((o["yaw"] - b["yaw"] + math.pi) % (2 * math.pi) - math.pi)
        if abs(dyaw) > 90: flip += 1
        # 보드 좌표로 본 위치 오차 (중심 -> 원점 보정값 찾기용)
        c, s_ = math.cos(b["yaw"]), math.sin(b["yaw"]); ex, ey = o["x"] - b["x"], o["y"] - b["y"]
        local.append((c * ex + s_ * ey, -s_ * ex + c * ey))
        errs.append((dist * 1000, dyaw, o["len_mm"], o["wid_mm"]))
    extra += len(det) - len(used)
e = np.array(errs); L = np.array(local) * 1000
print(f"보드 {len(e)}개 검출, 못 찾음 {miss}, 방향 반대 {flip}, 헛검출 {extra}")
print(f"위치 오차 mm: 평균 {e[:,0].mean():.2f}, 최대 {e[:,0].max():.2f} | yaw 오차 deg: 평균 {np.abs(e[:,1]).mean():.2f}, 최대 {np.abs(e[:,1]).max():.2f}")
print(f"보드 좌표 오차 평균 (x, y) mm: {L.mean(0).round(2)}  표준편차 {L.std(0).round(2)}  | 크기 {e[:,2].mean():.1f} x {e[:,3].mean():.1f} mm")
