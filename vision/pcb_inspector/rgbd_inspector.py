"""zoom RGB-D 판정 파이프라인 (설계 문서 [0]~[5])

  [0] 정렬      zoom_common.align_sample → 보드 좌표계 RGB B, 높이 H (0.06 mm/px)
  [1] 관문      s_rgb = 타일 PatchCore 점수 / 임계값, s_geo = 깊이 ΔH 덩어리 최대 / 허용치,
                안전장치 = 보드 면적 손실. 셋 중 하나라도 넘으면 불량 의심 → [2]
  [2] 증거·측정 YOLO-seg 마스크 ↔ 슬롯 표 (있음 / 위치 이탈 / 회전), 깊이 ΔH 덩어리 (누락 / 들뜸),
                슬롯마다 두 증거 합치기 (설계 5-1 표), 보드 면적 손실 (파손), 휨
  [3]~[5]       scoring.decide (점수 → 등급 → 처분)

모델: models_zoom/yolo_seg/weights/best.pt, models_zoom/patchcore_tiles.pt
기준: data_zoom/golden.npz (H_golden), data_zoom/slot_table.json, thresholds.yaml 의 zoom 절
"""
from __future__ import annotations

import json
import math
import time
from pathlib import Path

import cv2
import numpy as np

import depth_geom
import scoring
import zoom_common as zc
from inspector import load_cfg
from train_zoom import TilePatchCore

HERE = Path(__file__).resolve().parent


def angle_diff_90(a, b):
    """minAreaRect 각도 차 (90° 주기) → −45 ~ +45"""
    d = (a - b) % 90.0
    return d - 90.0 if d > 45 else d


class ZoomInspector:
    def __init__(self, data=HERE / "data_zoom", models=HERE / "models_zoom", cfg=None, device=None, noise_floor=True):
        self.cfg = cfg or load_cfg()
        self.z = self.cfg["zoom"]
        g = np.load(Path(data) / "golden.npz")
        self.Hg, self.board_mask, self.golden_gray = g["H_golden"], g["board_mask"], g["golden_gray"]
        self.slots = json.loads((Path(data) / "slot_table.json").read_text())
        nf = Path(models) / "slot_noise.json"                     # 부품별 정상 잔차 바닥값 (calibrate_zoom.py)
        self.floor = json.loads(nf.read_text())["floor"] if (noise_floor and nf.exists()) else {}
        self.pc = TilePatchCore(device=device).load(Path(models) / "patchcore_tiles.pt")
        from ultralytics import YOLO
        self.yolo = YOLO(str(Path(models) / "yolo_seg/weights/best.pt"))
        k = 2 * self.z["golden_tolerance_px"] + 1                 # 정렬 잔차 흡수: 정상 높이의 위·아래 허용 띠
        hg = np.nan_to_num(self.Hg, nan=0.0).astype(np.float32)
        self.Hg_hi = cv2.dilate(hg, np.ones((k, k), np.uint8))
        self.Hg_lo = cv2.erode(hg, np.ones((k, k), np.uint8))
        self.bare = self.board_mask & (np.abs(hg) < 0.05) & (self.Hg_hi < 0.05)
        edge = self.board_mask.astype(np.uint8) - cv2.erode(self.board_mask.astype(np.uint8), np.ones((5, 5), np.uint8))
        self.board_edge = edge.astype(bool)
        # 슬롯 발자국 = 정상 학습 사진에서 그 부품이던 픽셀 (prepare_zoom.py)
        self.slot_rect = {str(n): m.astype(bool) for n, m in zip(g["slot_names"], g["slot_masks"])}

    # ---------- [1] 깊이 ΔH ----------
    def delta_h(self, H):
        hpos = H - self.Hg_hi
        hneg = H - self.Hg_lo
        dH = np.where(hpos > 0, hpos, np.where(hneg < 0, hneg, 0.0))
        dH[~self.board_mask] = np.nan
        return dH

    def area_loss(self, H):
        lost = self.board_mask & (~np.isfinite(H) | (H < -0.5))
        lost = cv2.morphologyEx(lost.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)).astype(bool)
        return float(lost.sum() / self.board_mask.sum()), lost

    # ---------- [2] YOLO-seg ----------
    def segment(self, rgb_b):
        r = self.yolo.predict(np.ascontiguousarray(rgb_b[:, :, ::-1]), imgsz=self.z["seg_imgsz"],
                              conf=self.z["seg_record_conf"], retina_masks=True, verbose=False)[0]
        best = {}
        if r.masks is None:
            return best
        masks = r.masks.data.cpu().numpy() > 0.5
        for cls, conf, m in zip(r.boxes.cls.cpu().numpy(), r.boxes.conf.cpu().numpy(), masks):
            name = zc.CLASSES[int(cls)]
            if name not in best or conf > best[name][0]:
                best[name] = (float(conf), m)
        return best

    def measure_slot(self, c, det):
        s = self.slots[c]
        conf, m = det
        ys, xs = np.nonzero(m)
        if len(xs) < 10:
            return None
        (_, _), (_, _), ang = cv2.minAreaRect(np.column_stack([xs, ys]).astype(np.float32))
        dx, dy = (xs.mean() - s["cx"]) * zc.MM_PER_PX, (ys.mean() - s["cy"]) * zc.MM_PER_PX
        return {"conf": conf, "offset_mm": math.hypot(dx, dy), "dx_mm": dx, "dy_mm": dy,
                "rotation_deg": angle_diff_90(ang, s["angle"]), "area_ratio": len(xs) / s["area"]}

    # ---------- [2] 슬롯별 깊이 정합 (위치·회전 → 남은 차이 = 들뜸·기울기) ----------
    def _region(self, H, near, top, centroid):
        """near 안에서 높이 > 0.3·top 인 덩어리 중 centroid 에 가장 가까운 것"""
        m = (np.nan_to_num(H) > 0.3 * top) & near
        n, lab, st, cen = cv2.connectedComponentsWithStats(m.astype(np.uint8), connectivity=8)
        if n <= 1:
            return None
        i = 1 + int(np.argmin([math.dist(cen[j], centroid) for j in range(1, n)]))
        return lab == i

    def slot_depth(self, c, H, seg_mask=None):
        """→ dict(present, area_ratio, dx_mm, dy_mm, offset_mm, rotation_deg, lift_mm, tilt_deg, dir) 또는 present False"""
        s, foot = self.slots[c], self.slot_rect[c]
        top = s["top_mm"]
        if not hasattr(self, "_gold_reg"):
            self._gold_reg = {}
        if c not in self._gold_reg:                               # 정상 높이 지도에서 같은 방법으로 잰 기준
            gr = self._region(self.Hg, cv2.dilate(foot.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool),
                              top, (s["cx"], s["cy"]))
            ys, xs = np.nonzero(gr)
            self._gold_reg[c] = (gr, (xs.mean(), ys.mean()), cv2.minAreaRect(np.column_stack([xs, ys]).astype(np.float32))[2])
        gr, gc, gang = self._gold_reg[c]
        pad = int(round(self.z["slot_search_mm"] / zc.MM_PER_PX))
        if seg_mask is not None:
            near = cv2.dilate(seg_mask.astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)
        else:
            near = cv2.dilate(foot.astype(np.uint8), np.ones((2 * pad + 1, 2 * pad + 1), np.uint8)).astype(bool)
        reg = self._region(H, near, top, gc)
        if reg is None or reg.sum() < 0.3 * gr.sum():
            return {"present": False, "area_ratio": 0.0 if reg is None else float(reg.sum() / gr.sum())}
        ys, xs = np.nonzero(reg)
        cm = (xs.mean(), ys.mean())
        ang = angle_diff_90(cv2.minAreaRect(np.column_stack([xs, ys]).astype(np.float32))[2], gang)
        dx, dy = cm[0] - gc[0], cm[1] - gc[1]
        # 정상 높이 지도를 같은 만큼 돌리고 옮긴 뒤 남는 차이 = 들뜸·기울기
        M = cv2.getRotationMatrix2D((float(gc[0]), float(gc[1])), -ang, 1.0)
        M[0, 2] += dx
        M[1, 2] += dy
        hg_t = cv2.warpAffine(np.nan_to_num(self.Hg).astype(np.float32), M, (zc.B_W, zc.B_H), flags=cv2.INTER_NEAREST)
        gr_t = cv2.warpAffine(gr.astype(np.uint8), M, (zc.B_W, zc.B_H), flags=cv2.INTER_NEAREST).astype(bool)
        area = cv2.erode((gr_t | reg).astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool) & np.isfinite(H)
        R = (H - hg_t)[area]
        lift, tilt, d = 0.0, 0.0, None
        if R.size >= 20:
            hi, lo = float(np.quantile(R, 0.98)), float(np.quantile(R, 0.02))
            lift = max(hi, -lo, 0.0)
            ys2, xs2 = np.nonzero(area)
            A = np.column_stack([xs2 * zc.MM_PER_PX, ys2 * zc.MM_PER_PX, np.ones(len(xs2))])
            (a, b, _), *_ = np.linalg.lstsq(A, R, rcond=None)
            tilt = math.degrees(math.atan(math.hypot(a, b)))
            d = ("+x" if a > 0 else "-x") if abs(a) >= abs(b) else ("+y" if b > 0 else "-y")
        f = self.floor.get(c, {})
        lift_raw, tilt_raw = lift, tilt
        lift, tilt = max(0.0, lift - f.get("lift_mm", 0.0)), max(0.0, tilt - f.get("tilt_deg", 0.0))
        return {"present": True, "area_ratio": round(float(reg.sum() / gr.sum()), 3),
                "lift_raw_mm": round(lift_raw, 3), "tilt_raw_deg": round(tilt_raw, 2),
                "dx_mm": round(dx * zc.MM_PER_PX, 3), "dy_mm": round(dy * zc.MM_PER_PX, 3),
                "offset_mm": round(math.hypot(dx, dy) * zc.MM_PER_PX, 3), "rotation_deg": round(ang, 2),
                "lift_mm": round(lift, 3), "tilt_deg": round(tilt, 2), "dir": d}

    # ---------- 전체 ----------
    def inspect(self, rgb, depth, K, force_evidence=False):
        z, t0 = self.z, time.perf_counter()
        tm = {}
        a = zc.align_sample(rgb, depth, K, golden_gray=self.golden_gray)
        rgb_b, H = a["rgb_b"], a["H_b"]
        tm["align"] = time.perf_counter() - t0

        t1 = time.perf_counter()
        pc_score, tile_scores, _ = self.pc.score(rgb_b)
        s_rgb = pc_score / self.pc.threshold
        dH = self.delta_h(H)
        blobs = depth_geom.delta_h_defects(dH, zc.MM_PER_PX, tol_mm=z["depth_tol_mm"], min_area_mm2=z["blob_min_area_mm2"],
                                           H_mm=np.nan_to_num(H), H_golden=np.nan_to_num(self.Hg))
        peak = max([abs(b["meas"].get("lift_mm", 0) or 0) for b in blobs] +
                   [abs(b["meas"].get("depth_drop_mm", 0) or 0) for b in blobs] +
                   [b["meas"].get("offset_mm", 0) or 0 for b in blobs] + [0.0])
        s_geo = peak / z["depth_tol_mm"] / z["geo_gate_scale"]
        loss, lost_mask = self.area_loss(H)
        safety = loss >= self.cfg["measure"]["board_area_loss"][0]
        suspicious = max(s_rgb, s_geo) >= self.cfg["gate"]["level"] or safety
        tm["gate"] = time.perf_counter() - t1

        defects, slot_info = [], {}
        t2 = time.perf_counter()
        if suspicious or force_evidence:
            seg = self.segment(rgb_b)
            for c, s in self.slots.items():
                det = seg.get(c) if c in seg and seg[c][0] >= z["seg_conf"] else None
                meas = self.measure_slot(c, det) if det else None
                if meas and meas["offset_mm"] > z["slot_search_mm"]:
                    meas, det = None, None                       # 너무 멀면 다른 자리의 검출
                sd = self.slot_depth(c, H, det[1] if det else None)   # 깊이: 있음 · 위치 · 회전 · 들뜸 (슬롯별 정합)
                comp = zc.COMP_CLASS.get(c, "B")
                slot_info[c] = {"seg": det is not None, "seg_conf": round(det[0], 3) if det else None,
                                "seg_offset_mm": round(meas["offset_mm"], 3) if meas else None, **sd}
                if not sd["present"]:
                    if det is None:                              # 세그도 깊이도 없음 → 누락
                        defects.append({"type": "missing", "slot": c, "comp_class": comp, "conf": 0.95, "source": "seg+depth"})
                    elif det[0] < z["seg_trust_conf"]:           # 약한 세그 + 깊이 없음 → 평평한 오검출로 보고 누락
                        defects.append({"type": "missing", "slot": c, "comp_class": comp, "conf": 0.6, "source": "depth"})
                    else:                                        # 확실한 세그인데 높이가 안 나옴 → 부품이 가라앉거나 크게 기울어짐
                        h_in = H[det[1] & np.isfinite(H)]
                        sink = float(s["top_mm"] - np.median(h_in)) if h_in.size else s["top_mm"]
                        slot_info[c]["sink_mm"] = round(sink, 3)
                        defects.append({"type": "lift", "slot": c, "conf": det[0], "source": "seg+depth",
                                        "meas": {"lift_mm": round(sink, 3), "tilt_deg": 0.0, "dir": None}})
                    continue
                conf = det[0] if det else 0.7                    # 세그가 못 찾았는데 깊이로 있음 → 깊이만으로 판정
                src = "depth" if det is None else "depth+seg"
                defects.append({"type": "offset", "slot": c, "conf": conf, "source": src,
                                "meas": {"offset_mm": sd["offset_mm"]}})
                defects.append({"type": "rotation", "slot": c, "conf": conf, "source": src,
                                "meas": {"rotation_deg": abs(sd["rotation_deg"])}})
                defects.append({"type": "lift", "slot": c, "conf": conf, "source": "depth",
                                "meas": {"lift_mm": sd["lift_mm"], "tilt_deg": sd["tilt_deg"], "dir": sd["dir"]}})
            if loss >= self.cfg["measure"]["board_area_loss"][0]:
                loc = "through_edge" if (lost_mask & self.board_edge).any() else "bare"
                defects.append({"type": "break", "conf": 0.9, "source": "depth", "location": loc,
                                "meas": {"board_area_loss": round(loss, 4)}})
            warp = depth_geom.warp_metrics(H, self.bare & np.isfinite(H), zc.MM_PER_PX, 51.0, 21.0)
            if warp:
                defects.append({"type": "warp", "conf": 0.9, "source": "depth", "meas": warp})
            defects.append({"type": "anomaly", "conf": 1.0, "source": "patchcore", "meas": {"s_rgb": round(s_rgb, 3)}})
        tm["evidence"] = time.perf_counter() - t2

        decision = scoring.decide(defects, self.cfg, depth_missing=False)
        tm["total"] = time.perf_counter() - t0
        top = decision["top"]
        return {
            "label": decision["label"], "grade": decision["grade"], "disposition": decision["disposition"],
            "reasons": decision["reasons"], "scores": decision["scores"], "repair": decision["repair"],
            "confidence": round(float(top["conf"]) if (top and decision["disposition"] != "NORMAL") else
                                min(1.0, max(0.5, 1 - 0.5 * max(s_rgb, s_geo))), 3),
            "gate": {"patchcore": round(pc_score, 4), "s_rgb": round(s_rgb, 3), "tiles": [round(t, 3) for t in tile_scores],
                     "s_geo": round(s_geo, 3), "area_loss": round(loss, 4), "safety": bool(safety),
                     "suspicious": bool(suspicious)},
            "defects": [d for d in defects if d.get("score", 0) > 0 or d["type"] in ("missing", "anomaly")],
            "slots": slot_info, "align": a["info"],
            "timing_ms": {k: round(v * 1000, 1) for k, v in tm.items()},
        }
