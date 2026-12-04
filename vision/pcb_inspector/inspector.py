"""pcb_inspector — 설계 문서의 판정 알고리즘 (PatchCore 관문 → 증거·측정 → 점수 → 등급 → 처분)

설계: ~/Desktop/pcb_ws/isaac/picow_cell/docs/pcb_inspector_algorithm.pdf
기준값: thresholds.yaml (같은 폴더)

두 가지 모드 (입력에 따라 저절로):
  RGB 모드   : 사진만 (지금 팀 카메라 640×480, 깊이 없음). 측정은 YOLO 박스·초록 보드 면적으로 근사,
               들뜸·휨은 판정하지 않고 depth_missing=true.
  RGB-D 모드 : 깊이 + K (+ 정상 높이 지도 H_golden) 를 주면 보드 평면 높이, 휨, ΔH 덩어리(누락·들뜸·이탈)를 잰다.

모델·코드는 비전 ROS 패키지의 것을 **읽기만** 한다 (고치지 않음):
  ~/vision/package/src/pcb_inspection_ros/pcb_inspection_ros/{config.py, patchcore.py, weights/}
"""
from __future__ import annotations

import sys
import time
from pathlib import Path

import cv2
import numpy as np
import yaml

import depth_geom
import scoring

HERE = Path(__file__).resolve().parent
MODEL_DIR = Path.home() / "vision/package/src/pcb_inspection_ros/pcb_inspection_ros"
WIDE_MM_PER_PX = 0.355                  # 640×480, focal 24 mm, 높이 0.26 m (팀 cell_config 값)
BOARD_SIZE_MM = (21.0, 51.0)            # 폭, 길이 (cell_config.BOARD_SIZE)
YOLO_TYPE = {"missing": "missing", "misaligned": "assembly_unmeasured", "broken": "break"}


def load_cfg(path=HERE / "thresholds.yaml"):
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def green_mask(rgb, g):
    r, gg, b = (rgb[:, :, i].astype(np.int32) for i in range(3))
    return (gg > g["g_min"]) & (gg > r + g["over_r"]) & (gg > b + g["over_b"])


class Inspector:
    def __init__(self, cfg=None, model_dir=MODEL_DIR, device=None, with_yolo=True):
        self.cfg = cfg or load_cfg()
        model_dir = Path(model_dir)
        if str(model_dir) not in sys.path:
            sys.path.insert(0, str(model_dir))
        import config as pc_config                            # 패키지의 config.py (ROI, PatchCore 설정)
        import patchcore as pc_module
        import torch
        self._torch, self.pc_config = torch, pc_config
        self.roi = pc_config.ROI
        self.patchcore = pc_module.PatchCore(device=device).load(str(model_dir / "weights/patchcore_pcb.pt"))
        thr = self.cfg["gate"]["patchcore_threshold"]
        self.threshold = float(thr) if thr is not None else float(self.patchcore.threshold)
        self.yolo = None
        if with_yolo:
            from ultralytics import YOLO
            self.yolo = YOLO(str(model_dir / "weights/yolo_pcb.pt"))
            self.yolo_names = self.yolo.names
        self._load_reference(model_dir / "weights/reference_normal.png")

    # ---------- [0] 정렬 (기준 사진 템플릿 매칭 + 배경 맞추기) ----------
    def _load_reference(self, path):
        ref = cv2.imread(str(path))
        if ref is None:
            raise FileNotFoundError(f"기준 사진이 없습니다: {path}")
        self.ref = np.ascontiguousarray(ref[:, :, ::-1])
        gm = green_mask(self.ref, self.cfg["align"]["green"])
        ys, xs = np.nonzero(gm)
        h, w = gm.shape
        box = lambda m: (max(0, xs.min() - m), max(0, ys.min() - m), min(w, xs.max() + 1 + m), min(h, ys.max() + 1 + m))
        self.tpl_box = box(4)
        self.keep_box = box(self.cfg["align"]["board_margin_px"])
        x1, y1, x2, y2 = self.tpl_box
        self.template = cv2.cvtColor(np.ascontiguousarray(self.ref[y1:y2, x1:x2]), cv2.COLOR_RGB2GRAY)
        kx1, ky1, kx2, ky2 = self.keep_box
        self.ref_green = int(gm[ky1:ky2, kx1:kx2].sum())          # 기준 보드 면적 (px)
        self.board_box_mm = ((xs.max() - xs.min() + 1) * WIDE_MM_PER_PX, (ys.max() - ys.min() + 1) * WIDE_MM_PER_PX)

    def align(self, rgb):
        """→ (정렬된 사진, 모델 입력 사진(배경 맞춤), 정보 dict)"""
        a = self.cfg["align"]
        h, w = rgb.shape[:2]
        x1, y1, x2, y2 = self.tpl_box
        m = a["max_shift_px"]
        sx1, sy1, sx2, sy2 = max(0, x1 - m), max(0, y1 - m), min(w, x2 + m), min(h, y2 + m)
        gray = cv2.cvtColor(np.ascontiguousarray(rgb[sy1:sy2, sx1:sx2]), cv2.COLOR_RGB2GRAY)
        res = cv2.matchTemplate(gray, self.template, cv2.TM_CCOEFF_NORMED)
        _, match, _, (lx, ly) = cv2.minMaxLoc(res)
        dx, dy = sx1 + lx - x1, sy1 + ly - y1
        info = {"dx": int(dx), "dy": int(dy), "match": round(float(match), 3), "ok": match >= a["min_match"]}
        if not info["ok"]:
            return rgb, rgb, info                                # 보드를 확신 못 함: 옮기지도, 배경을 바꾸지도 않음
        aligned = rgb
        if dx or dy:
            aligned = cv2.warpAffine(rgb, np.float32([[1, 0, -dx], [0, 1, -dy]]), (w, h),
                                     borderMode=cv2.BORDER_REPLICATE)
        model = self.ref.copy()
        kx1, ky1, kx2, ky2 = self.keep_box
        model[ky1:ky2, kx1:kx2] = aligned[ky1:ky2, kx1:kx2]
        return aligned, model, info

    # ---------- [1] PatchCore ----------
    def patchcore_score(self, model_rgb):
        from PIL import Image
        pc, cfgm = self.patchcore, self.pc_config
        img = Image.fromarray(model_rgb).crop(self.roi) if self.roi else Image.fromarray(model_rgb)
        with self._torch.no_grad():
            emb = pc._extract(pc.transform(img).unsqueeze(0))[0]
            d = [self._torch.cdist(c, pc.memory_bank).topk(cfgm.PC_NUM_NEIGHBORS, largest=False).values.mean(1)
                 for c in self._torch.split(emb, 1024)]
        return float(self._torch.cat(d).max())

    def board_area_ratio(self, aligned):
        """초록 보드 면적 / 기준 보드 면적 (정렬된 사진, 보드 영역 안)"""
        kx1, ky1, kx2, ky2 = self.keep_box
        gm = green_mask(aligned[ky1:ky2, kx1:kx2], self.cfg["align"]["green"])
        return float(gm.sum() / max(1, self.ref_green))

    # ---------- [2] YOLO 증거 ----------
    def yolo_detect(self, model_rgb):
        """→ [(클래스, conf, (x1,y1,x2,y2) 원본 좌표)] (record_conf 이상 전부)"""
        if self.yolo is None:
            return []
        ox, oy = (self.roi[0], self.roi[1]) if self.roi else (0, 0)
        crop = model_rgb[oy:self.roi[3], ox:self.roi[2]] if self.roi else model_rgb
        r = self.yolo.predict(np.ascontiguousarray(crop[:, :, ::-1]), conf=self.cfg["yolo"]["record_conf"],
                              verbose=False)[0]
        out = []
        for b in r.boxes:
            x1, y1, x2, y2 = (float(v) for v in b.xyxy[0].tolist())
            out.append((self.yolo_names[int(b.cls)], float(b.conf), (x1 + ox, y1 + oy, x2 + ox, y2 + oy)))
        return out

    def _comp_class(self, area_mm2):
        t = self.cfg["component_class_by_area_mm2"]
        return "A" if area_mm2 >= t["A"] else "B" if area_mm2 >= t["B"] else "C"

    def _break_location(self, box, area_loss):
        """손상이 보드 가장자리에 닿으면 through_edge, 아니면 bare (슬롯 표가 없어 부품 영역은 모름)"""
        kx1, ky1, kx2, ky2 = self.tpl_box
        e = self.cfg["edge_touch_px"]
        x1, y1, x2, y2 = box
        touches = x1 <= kx1 + e or y1 <= ky1 + e or x2 >= kx2 - e or y2 >= ky2 - e
        lost = area_loss >= self.cfg["measure"]["board_area_loss"][0]
        return "through_edge" if (touches and lost) else "bare"

    def evidence_rgb(self, dets, area_ratio):
        """RGB 모드 불량 목록: YOLO 박스 + 초록 면적 손실"""
        mm2 = WIDE_MM_PER_PX ** 2
        conf_min = self.cfg["yolo"]["conf"]
        area_loss = max(0.0, 1.0 - area_ratio)
        defects, weak = [], []
        for name, conf, box in dets:
            if conf < conf_min:
                weak.append({"class": name, "conf": round(conf, 3)})
                continue
            area = (box[2] - box[0]) * (box[3] - box[1]) * mm2
            t = YOLO_TYPE[name]
            d = {"type": t, "source": "yolo", "conf": round(conf, 3), "box": [round(v, 1) for v in box],
                 "meas": {"box_area_mm2": round(area, 2)}}
            if t == "missing":
                d["comp_class"] = self._comp_class(area)
            elif t == "break":
                d["meas"]["board_area_loss"] = round(area_loss, 4)
                d["location"] = self._break_location(box, area_loss)
                if area_loss < self.cfg["measure"]["board_area_loss"][0]:
                    d["unmeasured"] = True                       # 균열 등: 면적 손실이 안 보이면 크기를 못 잼
            defects.append(d)
        if area_loss >= self.cfg["measure"]["board_area_loss"][0] and not any(d["type"] == "break" for d in defects):
            defects.append({"type": "break", "source": "rgb_area", "conf": 0.6, "location": "through_edge",
                            "meas": {"board_area_loss": round(area_loss, 4)}})   # 안전장치: YOLO 가 놓친 조각 떨어짐
        return defects, weak

    def evidence_depth(self, depth_m, K, H_golden, mm_per_px):
        """RGB-D 모드 불량 목록 + 휨 (깊이는 사진과 같은 픽셀 정렬이라고 가정)"""
        depth_geom.check_depth_units(depth_m)
        kx1, ky1, kx2, ky2 = self.keep_box
        board = np.zeros(depth_m.shape, bool)
        board[ky1:ky2, kx1:kx2] = True
        H, plane = depth_geom.board_height(depth_m, K, board)
        defects, info = [], {"plane": plane}
        if H_golden is not None:
            dH = H - H_golden
            defects += depth_geom.delta_h_defects(dH, mm_per_px, tol_mm=self.cfg["gate"]["geo_tolerance_mm"],
                                                  H_mm=H, H_golden=H_golden)
            bare = board & (np.abs(np.nan_to_num(H_golden)) < 0.05)
            info["s_geo"] = depth_geom.robust_max(np.abs(dH[board])) / self.cfg["gate"]["geo_tolerance_mm"]
        else:
            bare = board & (np.abs(np.nan_to_num(H)) < 0.05)
        warp = depth_geom.warp_metrics(H, bare, mm_per_px, BOARD_SIZE_MM[1], BOARD_SIZE_MM[0])
        if warp:
            defects.append({"type": "warp", "source": "depth", "conf": 0.9, "meas": warp})
            info["warp"] = warp
        for d in defects:
            if d["type"] == "missing":
                d["comp_class"] = self._comp_class(d["meas"]["area_mm2"])
        return defects, info

    # ---------- 전체 ----------
    def inspect(self, rgb, depth_m=None, K=None, H_golden=None, mm_per_px=WIDE_MM_PER_PX):
        t0 = time.perf_counter()
        timing = {}
        aligned, model, align_info = self.align(rgb)
        t1 = time.perf_counter(); timing["align"] = (t1 - t0) * 1000

        score = self.patchcore_score(model)
        s_rgb = score / self.threshold
        area_ratio = self.board_area_ratio(aligned)
        depth_defects, depth_info = [], {}
        if depth_m is not None and K is not None:
            depth_defects, depth_info = self.evidence_depth(depth_m, K, H_golden, mm_per_px)
        s_geo = depth_info.get("s_geo")
        gate = max(s_rgb, s_geo or 0.0)
        sf = self.cfg["gate"]["safety"]
        safety = area_ratio < sf["board_area_ratio_min"] or area_ratio > sf["board_area_ratio_max"]
        suspicious = gate >= self.cfg["gate"]["level"] or safety
        t2 = time.perf_counter(); timing["gate"] = (t2 - t1) * 1000

        dets, defects, weak = [], [], []
        if suspicious:
            dets = self.yolo_detect(model)
            defects, weak = self.evidence_rgb(dets, area_ratio)
            defects += depth_defects
            defects.append({"type": "anomaly", "source": "patchcore", "conf": 1.0, "meas": {"s_rgb": round(s_rgb, 3)}})
        elif depth_defects:                                       # 휨은 관문과 상관없이 항상 본다 (보드 전체 성질)
            defects = [d for d in depth_defects if d["type"] == "warp"]
        t3 = time.perf_counter(); timing["evidence"] = (t3 - t2) * 1000

        decision = scoring.decide(defects, self.cfg, depth_missing=depth_m is None)
        if decision["disposition"] == "NORMAL":
            confidence = float(min(1.0, max(0.5, 1.0 - 0.5 * gate)))
        else:
            top = decision["top"]
            confidence = float(top["conf"]) if top else 0.3
        timing["total"] = (time.perf_counter() - t0) * 1000
        return {
            "label": decision["label"], "confidence": round(confidence, 3),
            "grade": decision["grade"], "disposition": decision["disposition"], "reasons": decision["reasons"],
            "scores": decision["scores"], "repair": decision["repair"],
            "gate": {"patchcore": round(score, 4), "threshold": round(self.threshold, 4), "s_rgb": round(s_rgb, 3),
                     "s_geo": None if s_geo is None else round(s_geo, 3), "suspicious": bool(suspicious),
                     "safety_area_ratio": round(area_ratio, 4), "safety_triggered": bool(safety)},
            "align": align_info, "defects": [{k: v for k, v in d.items() if k not in ("mask",)} for d in defects],
            "weak_detections": weak, "yolo_raw": [(n, round(c, 3)) for n, c, _ in dets],
            "depth": {k: v for k, v in depth_info.items() if k != "s_geo"},
            "depth_missing": depth_m is None, "validated": bool(self.cfg.get("validated")),
            "timing_ms": {k: round(v, 1) for k, v in timing.items()},
        }
