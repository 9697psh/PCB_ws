"""
fusion_judge.py — 융합 모델(fusion_model.pt: YOLO-seg + 깊이 + PatchCore 메모)을 ROS 입력으로 돌리는 연결 층

모델은 fusion/vision_fusion.py 그대로 쓴다 (판정 규칙을 여기서 바꾸지 않는다). 여기서 하는 일은
    ⑥ 패널 사진·깊이 + S5 유닛 위치(피듀셜로 보정한 것)  →  모델이 학습한 사진 모양으로 바꾸기
        학습 사진: 640 × 480, 패널 윗면에서 1 px = 약 0.353 mm, 패널이 사진 가운데 (fusion_model.pt 의 canvas)
        SMT v2 의 ⑥: 1280 × 960, 약 0.14 mm/px (S5 image.mm_per_px)
        → 배율을 (입력 mm/px ÷ 모델 mm/px) 로 줄이고, 패널 가운데를 사진 가운데로 옮겨 640 × 480 로 자른다
    → inspect_fusion.py 의 inspect_panel 과 같은 순서로 판정 (세그 1-pass, PatchCore 메모, 깊이 측정, 합치기, 판정)
    → 결과의 상자를 다시 입력 사진 좌표로

유닛 dict: {"unit": 0 ~ 5, "center_px": [x, y], "bbox_px": [x0, y0, x1, y1]} (입력 사진 좌표)
"""
import sys
import time
from pathlib import Path

import cv2
import numpy as np

FUSION_DIR = Path(__file__).resolve().parent / "fusion"
if str(FUSION_DIR) not in sys.path:
    sys.path.insert(0, str(FUSION_DIR))

MODEL_IMAGE_WH = (640, 480)      # 융합 모델을 학습한 AOI 사진 크기의 기본값. 묶음에 YOLO imgsz 가 있으면 그것으로 (imgsz x imgsz*3/4)
                                 #   2026-12-02: 1280 x 960 모델(yolo11s_seg_1280x960_..., 0.1325 mm/px) 도 쓰게 묶음에서 읽는다


class FusionJudge:
    def __init__(self, bundle_path):
        import vision_depth as vd                  # noqa: E402  (fusion/ 폴더, 원본 그대로)
        import vision_fusion as vf                 # noqa: E402
        import vision_patch_yolo as vp             # noqa: E402

        self.vd, self.vf, self.vp = vd, vf, vp
        self.path = Path(bundle_path)
        self.golden, self.meta, self.seg, self.pc = vf.load_bundle(self.path)    # 설정도 묶음 값으로 맞춰진다
        self.model_mmpp = float(self.meta["canvas"]["mm_per_px"])
        self.cv = vd.Canvas(self.model_mmpp)
        gshape = next(iter(self.golden.values()))["Hg"].shape
        if (self.cv.h, self.cv.w) != tuple(gshape):
            raise RuntimeError(f"깊이 격자 {self.cv.h}x{self.cv.w} 가 골든 {gshape} 와 다릅니다 (묶음 설정 확인)")
        self.run_name = None
        self.model_wh = MODEL_IMAGE_WH
        try:
            import torch
            y = torch.load(self.path, map_location="cpu", weights_only=True)["yolo"]
            self.run_name = y["run_name"]
            if y.get("imgsz"):                                    # 학습 사진 크기 (4:3): 640 -> 640x480, 1280 -> 1280x960
                self.model_wh = (int(y["imgsz"]), int(round(int(y["imgsz"]) * 3 / 4)))
        except Exception:
            pass

    @property
    def model_name(self):
        return f"fusion(seg {self.run_name or 'yolo'} + depth + patchcore memo)"

    # ─────────── 입력 사진 → 모델 사진 (640 × 480, 모델 배율, 패널 가운데) ───────────
    def to_model_frame(self, rgb, depth, units, mm_per_px):
        """돌려주는 것: (BGR 모델 크기, 깊이 모델 크기 또는 None, 유닛(모델 좌표), (f, ox, oy))  모델 좌표 = 입력 × f + (ox, oy)"""
        W, H = self.model_wh
        f = float(mm_per_px) / self.model_mmpp
        bgr = np.ascontiguousarray(rgb[:, :, ::-1])
        if abs(f - 1.0) > 1e-3:
            size = (max(1, int(round(bgr.shape[1] * f))), max(1, int(round(bgr.shape[0] * f))))
            bgr = cv2.resize(bgr, size, interpolation=cv2.INTER_AREA if f < 1 else cv2.INTER_LINEAR)
            if depth is not None:
                valid = (depth > 0).astype(np.uint8)
                filled = np.where(depth > 0, depth, depth[depth > 0].max() if valid.any() else 0).astype(np.float32)
                d = cv2.resize(filled, size, interpolation=cv2.INTER_AREA if f < 1 else cv2.INTER_LINEAR)
                vm = cv2.resize(valid, size, interpolation=cv2.INTER_NEAREST).astype(bool)
                depth = np.where(vm, d, 0).astype(np.float32)
        cx = float(np.mean([u["center_px"][0] for u in units])) * f
        cy = float(np.mean([u["center_px"][1] for u in units])) * f
        ox, oy = int(round(W / 2 - cx)), int(round(H / 2 - cy))      # 정수 이동 (깊이를 다시 보간하지 않게)
        T = np.float32([[1, 0, ox], [0, 1, oy]])
        bgr = cv2.warpAffine(bgr, T, (W, H), flags=cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0))
        if depth is not None:
            depth = cv2.warpAffine(depth, T, (W, H), flags=cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        mu = []
        for u in units:
            x0, y0, x1, y1 = u["bbox_px"]
            mu.append(dict(u, center_px=[u["center_px"][0] * f + ox, u["center_px"][1] * f + oy],
                           bbox_px=[x0 * f + ox, y0 * f + oy, x1 * f + ox, y1 * f + oy]))
        return bgr, depth, mu, (f, ox, oy)

    # ─────────── 판정 (inspect_fusion.inspect_panel 과 같은 순서) ───────────
    def judge(self, rgb, depth, units, yaw_deg, mm_per_px, evidence=None):
        """rgb: 입력 사진 (H, W, 3) RGB. depth: (H, W) m 또는 None. yaw_deg: 패널 회전 (도, 위에서 본 반시계 +).
        evidence: 리스트를 주면 유닛마다 근거 재료(깊이 측정 m, 골든 gm, 격자 변환 M, 좌표 변환 frame)를 덧붙인다 (evidence.py 가 쓴다).
                  판정 결과는 evidence 를 주든 안 주든 같다
        돌려주는 것: (유닛별 결과 리스트, 시간 ms dict)"""
        vd, vf, vp = self.vd, self.vf, self.vp
        t_all = time.perf_counter()
        img, dep, mu, (f, ox, oy) = self.to_model_frame(rgb, depth, units, mm_per_px)
        h, w = img.shape[:2]
        has_depth = dep is not None and bool((dep > 0).any())
        t0 = time.perf_counter()
        dets = self.seg.predict(img)                                  # [1] 세그 1-pass
        t_seg = (time.perf_counter() - t0) * 1000
        boxes = [vp.board_box(u, w, h) for u in mu]
        pc_scores = None
        if self.pc is not None:                                       # PatchCore: 메모(anomaly)용 점수만
            crops = [img[max(b[1] - vp.CROP_PAD, 0):b[3] + vp.CROP_PAD, max(b[0] - vp.CROP_PAD, 0):b[2] + vp.CROP_PAD] for b in boxes]
            pc_scores, _ = self.pc.score(crops)
        out = []
        for k, u in enumerate(mu):
            empty = {"missing": 0.0, "assembly": 0.0, "break": 0.0, "warp": 0.0, "anomaly": 0.0}
            m = gm = M = None
            if has_depth:                                             # [0] + [1] 깊이 측정
                M = self.cv.matrix(u["center_px"], yaw_deg)
                dc = self.cv.warp_depth(dep, M)
                gm = self.golden[vd.golden_key(u["unit"])]
                m = vd.measure(dc, gm, self.cv)
                _, _, sc_d, def_d = vd.judge_board(m, gm, self.meta["board_x"])
                slot_frac = vf.damage_in_slots(m, gm, self.cv)
            else:
                sc_d, def_d, slot_frac = empty, [], 0.0
            cands = [(b, cls, p) for b, cls, p in dets if vp.iou(b, boxes[k]) >= vf.SEG_MATCH_IOU]
            best = max(cands, key=lambda t: t[2]) if cands else None
            match = (best[1], best[2]) if best else None              # = Segmenter.match
            rgb_anom = (vd.score(pc_scores[k], (self.pc.threshold * vf.ANOMALY_RGB_OK, self.pc.threshold * vf.ANOMALY_RGB_NG))
                        if self.pc is not None else 0.0)
            use_depth = vf.USE_DEPTH
            vf.USE_DEPTH = use_depth and has_depth                    # 깊이가 없으면 세그만으로 (PDF --no-depth)
            try:
                scores, defects, notes = vf.fuse(sc_d, def_d, vf.seg_scores(match), match, slot_frac, rgb_anom)
            finally:
                vf.USE_DEPTH = use_depth
            result, label = vf.decide(scores)
            seg_box = None
            if best is not None:                                      # 세그 상자를 입력 사진 좌표 [x, y, w, h] 로
                x0, y0, x1, y1 = best[0]
                seg_box = [round((x0 - ox) / f, 1), round((y0 - oy) / f, 1), round((x1 - x0) / f, 1), round((y1 - y0) / f, 1)]
            out.append(dict(unit=int(u["unit"]), result=result, label=int(label), scores=scores, defects=defects, notes=notes,
                            seg=dict(cls=best[1], conf=round(best[2], 3), box_px=seg_box) if best else None,
                            patchcore=round(float(pc_scores[k]), 4) if pc_scores is not None else None,
                            depth_missing=not has_depth))
            if evidence is not None:
                evidence.append(dict(unit=int(u["unit"]), m=m, gm=gm, M=M, frame=(f, ox, oy), canvas=self.cv,
                                     board_x=self.meta["board_x"]))
        return out, {"seg": round(t_seg, 1), "total": round((time.perf_counter() - t_all) * 1000, 1)}


def unit_confidence(r):
    """S6 confidence (0 ~ 1). 보정된 확률이 아니다:
    정상: 1 - (가장 높은 범주 점수 / 100)  → 경계 40 아래라 0.6 이상
    불량: 그 label 범주 불량들의 conf 중 가장 큰 값 (모델 규칙: 세그 + 깊이 0.9, 깊이만 0.7, 세그만 0.6)"""
    s = r["scores"]
    if r["label"] == 0:
        return round(max(0.0, 1.0 - max(s["missing"], s["assembly"], s["break"], s["warp"]) / 100.0), 3)
    cat = {1: ("break", "warp"), 2: ("missing",), 3: ("assembly",)}[r["label"]]
    confs = [d["conf"] for d in r["defects"] if d.get("category") in cat]
    return round(float(max(confs)) if confs else 0.5, 3)
