# ============================================================
# 가상(NumPy) 데이터 단위 테스트
#
# 주의: 여기의 이미지 / Depth / 검출 결과는 모두 인공 데이터이다.
# 실제 실험 결과로 저장하거나 성능 지표로 사용하지 않는다.
# 파일을 저장하지 않으며, 실제 데이터 / 가중치 없이 실행된다.
#
# 실행: python -m unittest tests/test_synthetic.py -v  (프로젝트 폴더)
# ============================================================

import os
import sys
import types
import unittest
from copy import deepcopy
from pathlib import Path

# 팀 카메라(team, 0.129 mm/px)와 설계 목표(zoom)에서 실행 가능
if os.environ.get("PCB_CAMERA_PRESET") not in ("team", "zoom"):
    os.environ["PCB_CAMERA_PRESET"] = "team"
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2
import numpy as np

import config
import align
import slots
import depth_geom
from defect_analysis import analyze_defects
from ipc_acceptability import load_thresholds, evaluate_acceptability
from repairability import evaluate_repairability

MM = config.MM_PER_PIXEL
W, H = config.CAMERA_RESOLUTION
BW, BL, _ = config.PCB_CONFIGS["pico_w"]["board_size_mm"]

# 가상 부품: (slot_id, class, 중심 x mm, 중심 y mm(위 +), 크기 w, h mm, 높이 mm)
PARTS = [
    ("U1", "rp2040", 0.0, -5.0, 7.0, 7.0, 1.0),
    ("U2", "regulator", 0.0, 5.0, 4.0, 5.0, 0.8),
    ("J1", "usb", 0.0, 22.5, 8.0, 5.0, 2.6),
    ("R1", "diode", 6.0, 12.0, 1.0, 2.0, 0.5),
]

K_CAM = np.array([
    [config.CAMERA_FOCAL_MM / config.CAMERA_APERTURE_MM * W, 0, W / 2],
    [0, config.CAMERA_FOCAL_MM / config.CAMERA_APERTURE_MM * W, H / 2],
    [0, 0, 1],
])


def board_to_px(x_mm, y_mm, angle, shift):
    # 보드 좌표(mm, y 위쪽 +) → 원본 이미지 픽셀
    rad = np.radians(angle)
    xr = x_mm * np.cos(rad) - y_mm * np.sin(rad)
    yr = x_mm * np.sin(rad) + y_mm * np.cos(rad)
    return (W / 2 + shift[0] + xr / MM, H / 2 + shift[1] - yr / MM)


def polygon(cx, cy, w, h, angle, shift):
    corners = [(-w / 2, -h / 2), (w / 2, -h / 2),
               (w / 2, h / 2), (-w / 2, h / 2)]
    return np.array([
        board_to_px(cx + dx, cy + dy, angle, shift)
        for dx, dy in corners
    ], dtype=np.float32)


def render(angle=0.0, shift=(0, 0), parts=PARTS, offsets=None,
           missing=(), bow_mm=0.0, tilts=None, bumps=()):
    """가상 Pico W 이미지와 Depth(m) 생성

    tilts: {slot: 각도(도)} 부품 중심을 축으로 보드 y 방향 기울기
    bumps: 윗면 가운데가 0.5 mm 튀어나온 부품 (평평하지 않은 윗면)
    """
    offsets = offsets or {}
    tilts = tilts or {}
    image = np.full((H, W, 3), 45, np.uint8)
    board_top = config.CAMERA_HEIGHT_M - 0.00097
    depth = np.full((H, W), config.CAMERA_HEIGHT_M, np.float32)

    board = polygon(0, 0, BW, BL, angle, shift)
    cv2.fillPoly(image, [board.astype(np.int32)], (60, 160, 70))

    board_mask = np.zeros((H, W), np.uint8)
    cv2.fillPoly(board_mask, [board.astype(np.int32)], 1)

    # 보드 좌표계에서 각 픽셀의 y (휨 계산용)
    ys, xs = np.indices((H, W))
    rad = np.radians(angle)
    px = (xs - W / 2 - shift[0]) * MM
    py = -(ys - H / 2 - shift[1]) * MM
    by = -px * np.sin(rad) + py * np.cos(rad)
    sag = bow_mm * (1 - (by / (BL / 2)) ** 2) / 1000.0

    depth[board_mask > 0] = (board_top - sag)[board_mask > 0]

    # 긴 변 캐스털레이션 패드 (비대칭: 위쪽 USB 존재)
    for i in range(20):
        y = -BL / 2 + 2.0 + i * 2.54
        for x in (-BW / 2 + 0.6, BW / 2 - 0.6):
            p = polygon(x, y, 1.0, 1.2, angle, shift)
            cv2.fillPoly(image, [p.astype(np.int32)], (200, 200, 205))

    for sid, _, cx, cy, w, h, height in parts:
        if sid in missing:
            continue
        dx, dy = offsets.get(sid, (0.0, 0.0))
        p = polygon(cx + dx, cy + dy, w, h, angle, shift)
        cv2.fillPoly(image, [p.astype(np.int32)], (150, 150, 150))
        m = np.zeros((H, W), np.uint8)
        cv2.fillPoly(m, [p.astype(np.int32)], 1)
        top = np.full((H, W), height, np.float64)
        if sid in tilts:
            top = top + (by - (cy + dy)) * np.tan(np.radians(tilts[sid]))
        if sid in bumps:
            bx = px * np.cos(rad) + py * np.sin(rad)
            center = (np.abs(bx - cx - dx) < w / 4) & (
                np.abs(by - cy - dy) < h / 4)
            top = top + 0.5 * center
        depth[m > 0] = (board_top - sag - top / 1000.0)[m > 0]

    return image, depth


def reference_slots(reference_rgb):
    """정렬된 정상 이미지에서 회색 부품 영역으로 기준 Slot 생성"""
    gray = np.all(reference_rgb > 120, axis=2) & (
        np.abs(reference_rgb[..., 0].astype(int)
               - reference_rgb[..., 2].astype(int)) < 10
    )
    result = {}
    for sid, cls, cx, cy, w, h, height in PARTS:
        u = (align.OUTPUT_SIZE[0] - 1) / 2 + cx / align.TARGET_MM_PER_PIXEL
        v = (align.OUTPUT_SIZE[1] - 1) / 2 - cy / align.TARGET_MM_PER_PIXEL
        hw = w / 2 / align.TARGET_MM_PER_PIXEL + 2
        hh = h / 2 / align.TARGET_MM_PER_PIXEL + 2
        box = np.zeros(gray.shape, np.uint8)
        box[int(v - hh):int(v + hh), int(u - hw):int(u + hw)] = 1
        mask = (gray & (box > 0)).astype(np.uint8)
        result[sid] = {
            "slot_id": sid, "class": cls,
            "top_height_mm": height,
            "rotation_period_deg": 90 if w == h else 180,
            "mask": mask, **slots.mask_info(mask),
        }
    return result


def detections_from(aligned_rgb, ref_slots, conf=0.9, skip=(),
                    weak=()):
    """정렬 이미지에서 회색 영역을 부품 검출로 사용 (가상 YOLO)"""
    gray = np.all(aligned_rgb > 120, axis=2) & (
        np.abs(aligned_rgb[..., 0].astype(int)
               - aligned_rgb[..., 2].astype(int)) < 10
    )
    count, labels = cv2.connectedComponents(gray.astype(np.uint8))
    detections = []
    for i in range(1, count):
        mask = (labels == i).astype(np.uint8)
        info = slots.mask_info(mask)
        # 가장 가까운 기준 부품의 클래스 부여 (패드는 제외)
        best, dist = None, 1e9
        for sid, s in ref_slots.items():
            d = np.linalg.norm(info["center_px"] - s["center_px"])
            if d < dist:
                best, dist = sid, d
        if mask.sum() < 400 and ref_slots[best]["class"] != "diode":
            continue
        if dist * align.TARGET_MM_PER_PIXEL > 3.0 or best in skip:
            continue
        detections.append({
            "class": ref_slots[best]["class"],
            "conf": 0.1 if best in weak else conf,
            "mask": mask,
        })
    return detections


class TestAlign(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        image, _ = render()
        cls.golden = align.align_board(image)["rgb"]

    def test_rotation_and_shift(self):
        for angle in (-8.0, 4.0):
            image, _ = render(angle=angle, shift=(37, -21))
            out = align.align_board(image, reference=self.golden)
            meta = out["metadata"]
            self.assertTrue(meta["ecc_applied"], meta)
            self.assertNotIn("ecc_failed", meta["warnings"])
            corr = align.image_correlation(out["rgb"], self.golden)
            self.assertGreater(corr, 0.9, f"angle={angle} corr={corr}")

    def test_180_flip(self):
        image, _ = render(angle=180.0)
        out = align.align_board(image, reference=self.golden)
        self.assertEqual(out["metadata"]["orientation"], "corrected_180")
        corr = align.image_correlation(out["rgb"], self.golden)
        self.assertGreater(corr, 0.9)

    def test_component_offset_not_corrected(self):
        # 부품만 0.4 mm 이동 → 정렬 후에도 이동량이 남아야 함
        image, _ = render(angle=3.0, offsets={"U1": (0.4, 0.0)})
        out = align.align_board(image, reference=self.golden)
        ref = reference_slots(self.golden)
        det = detections_from(out["rgb"], ref)
        result = slots.match_slots(ref, det)["slots"]["U1"]
        self.assertAlmostEqual(result["offset_x_mm"], 0.4, delta=0.08)

    def test_resolution_check(self):
        with self.assertRaises(ValueError):
            align.align_board(np.zeros((H + 10, W, 3), np.uint8))


class TestSlots(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        image, _ = render()
        cls.golden = align.align_board(image)["rgb"]
        cls.ref = reference_slots(cls.golden)

    def test_mask_angles(self):
        mask = np.zeros((200, 200), np.uint8)
        box = cv2.boxPoints(((100, 100), (80, 30), -20))
        cv2.fillPoly(mask, [box.astype(np.int32)], 1)
        info = slots.mask_info(mask)
        self.assertAlmostEqual(info["angle_deg"], 20.0, delta=1.5)

        square = np.zeros((200, 200), np.uint8)
        box = cv2.boxPoints(((100, 100), (60, 60), 10))
        cv2.fillPoly(square, [box.astype(np.int32)], 1)
        info = slots.mask_info(square)
        self.assertIsNone(info["angle_deg"])
        self.assertIsNotNone(info["rect_angle_deg"])

    def test_normal_all_matched(self):
        det = detections_from(self.golden, self.ref)
        result = slots.match_slots(self.ref, det)
        for sid, item in result["slots"].items():
            self.assertEqual(item["status"], "matched", sid)
            self.assertLess(item["displacement_mm"], 0.05)
            self.assertEqual(item["rotation_status"], "measured")

    def test_missing_and_weak(self):
        det = detections_from(self.golden, self.ref, skip=("U2",),
                              weak=("R1",))
        result = slots.match_slots(self.ref, det)["slots"]
        self.assertEqual(result["U2"]["status"], "missing_candidate")
        self.assertFalse(result["U2"]["low_confidence_match"])
        self.assertEqual(result["R1"]["status"], "missing_candidate")
        self.assertTrue(result["R1"]["low_confidence_match"])

    def test_large_displacement_matched(self):
        # IoU가 낮아도 거리 조건 안이면 "존재"로 매칭
        image, _ = render(offsets={"R1": (0.0, 1.2)})
        rgb = align.align_board(image, reference=self.golden)["rgb"]
        det = detections_from(rgb, self.ref)
        r1 = slots.match_slots(self.ref, det)["slots"]["R1"]
        self.assertEqual(r1["status"], "matched")
        self.assertTrue(r1["low_iou"])
        self.assertAlmostEqual(r1["offset_y_mm"], 1.2, delta=0.1)


class TestDepth(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        image, depth = render()
        golden = align.align_board(image)
        cls.golden = golden["rgb"]
        cls.ref = reference_slots(cls.golden)

    def run_depth(self, depth_scale=1.0, bow_mm=0.0, missing=()):
        image, depth = render(angle=2.0, shift=(15, 10),
                              bow_mm=bow_mm, missing=missing)
        out = align.align_board(image, depth=depth * depth_scale,
                                reference=self.golden)
        det = detections_from(out["rgb"], self.ref)
        slot_results = slots.match_slots(self.ref, det)
        result = depth_geom.analyze_depth(
            out["rgb"], out["depth"], K_CAM,
            out["metadata"]["inverse_matrix"],
            slot_results, self.ref,
        )
        return result, slot_results, out

    def test_component_heights(self):
        result, _, _ = self.run_depth()
        self.assertEqual(result["status"], "measured", result)
        for sid, _, _, _, _, _, height in PARTS:
            comp = result["components"][sid]
            self.assertEqual(comp["status"], "measured", sid)
            self.assertAlmostEqual(
                comp["measured_top_height_mm"], height, delta=0.05)
            self.assertLess(comp["tilt_deg"], 1.0)
        warp = result["board"]["warp"]
        self.assertLess(warp["bow_length_mm"], 0.02)

    def test_bow(self):
        result, _, _ = self.run_depth(bow_mm=0.3)
        self.assertAlmostEqual(
            result["board"]["warp"]["bow_length_mm"], 0.3, delta=0.05)

    def test_component_tilt_vs_normal_height_map(self):
        image, depth = render()
        golden = align.align_board(image, depth=depth)
        ref_h = depth_geom.reference_height_map(
            golden["rgb"], golden["depth"], K_CAM,
            golden["metadata"]["inverse_matrix"], self.ref)

        image, depth = render(angle=2.0, shift=(15, 10),
                              tilts={"U1": 5.0, "J1": 5.0},
                              bumps=("J1",))
        out = align.align_board(image, depth=depth, reference=self.golden)
        det = detections_from(out["rgb"], self.ref)
        res = depth_geom.analyze_depth(
            out["rgb"], out["depth"], K_CAM,
            out["metadata"]["inverse_matrix"],
            slots.match_slots(self.ref, det), self.ref, ref_h)
        for sid in ("U1", "J1"):
            comp = res["components"][sid]
            self.assertEqual(comp["tilt_reference"],
                             "normal_height_map_difference")
            self.assertAlmostEqual(comp["tilt_deg"], 5.0, delta=0.6, msg=sid)
        # 기울지 않은 부품은 0도 근처
        self.assertLess(res["components"]["U2"]["tilt_deg"], 0.5)
        # 윗면이 평평하지 않으면 기존 방식(부품 윗면 평면)은 측정 불가
        self.assertGreater(
            res["components"]["J1"]["plane_rmse_mm"],
            depth_geom.MAX_COMPONENT_RMSE_MM)

    def test_depth_unit_mm_rejected(self):
        result, _, _ = self.run_depth(depth_scale=1000.0)
        self.assertEqual(result["status"], "depth_invalid")

    def test_missing_supported_by_depth(self):
        result, slot_results, _ = self.run_depth(missing=("U2",))
        self.assertEqual(
            slot_results["slots"]["U2"]["status"], "missing_candidate")
        self.assertEqual(
            result["missing_checks"]["U2"]["status"], "supports_missing")


class TestJudgement(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        image, _ = render()
        golden = align.align_board(image)
        cls.golden = golden["rgb"]
        cls.ref = reference_slots(cls.golden)
        cls.thresholds = load_thresholds()
        cls.validated = deepcopy(cls.thresholds)
        # 테스트 전용 메모리 사본 (thresholds.yaml은 변경하지 않음)
        cls.validated["validated"] = True

    def judge(self, thresholds, missing=(), offsets=None, damage=None,
              anomaly=False):
        image, depth = render(missing=missing, offsets=offsets)
        out = align.align_board(image, depth=depth,
                                reference=self.golden)
        det = detections_from(out["rgb"], self.ref)
        if damage:
            # damage = (세로 픽셀, 가로 픽셀)
            mask = np.zeros(out["rgb"].shape[:2], np.uint8)
            mask[300:300 + damage[0], 100:100 + damage[1]] = 1
            det.append({"class": "crack", "conf": 0.9, "mask": mask})
        slot_results = slots.match_slots(self.ref, det)
        depth_result = depth_geom.analyze_depth(
            out["rgb"], out["depth"], K_CAM,
            out["metadata"]["inverse_matrix"], slot_results, self.ref)
        pc = {"global": {"score": 2.0 if anomaly else 0.5,
                         "threshold": 1.0},
              "slots": {}}
        analysis = analyze_defects(slot_results, depth_result, pc,
                                   out["metadata"])
        analysis = evaluate_acceptability(analysis, thresholds)
        return evaluate_repairability(analysis, thresholds=thresholds)

    def test_unvalidated_is_recheck(self):
        result = self.judge(self.thresholds)
        self.assertEqual(result["ipc_grade"], "unknown")
        self.assertEqual(result["repairability"], "recheck")
        self.assertIn("thresholds_not_validated", result["review_reasons"])

    def test_normal_validated(self):
        result = self.judge(self.validated)
        self.assertEqual(result["provisional_grade"], "acceptable",
                         result["review_reasons"])
        self.assertEqual(result["ipc_grade"], "acceptable",
                         result["review_reasons"])
        self.assertEqual(result["repairability"], "normal")

    def test_missing_validated(self):
        result = self.judge(self.validated, missing=("U2",),
                            anomaly=True)
        self.assertEqual(result["ipc_grade"], "defect",
                         result["review_reasons"])
        cats = {o["category"] for o in result["graded_observations"]
                if o["evaluation"]["grade"] == "defect"}
        self.assertEqual(cats, {"missing"})
        # PatchCore 이상은 누락으로 설명됨
        self.assertFalse(result["patchcore"]["global"]["unexplained"])
        # 수리 근거 없음 → 수리 가능성은 재검사
        self.assertEqual(result["repairability"], "recheck")

    def test_misaligned_validated(self):
        result = self.judge(self.validated, offsets={"U1": (0.6, 0.0)})
        self.assertEqual(result["ipc_grade"], "defect",
                         result["review_reasons"])

    def damage_grade(self, size):
        result = self.judge(self.validated, damage=size)
        damage = [o for o in result["graded_observations"]
                  if o["category"] == "broken"][0]
        return damage, result

    def test_damage_validated(self):
        # 넓은 파손(면적 2% 이상) → 불량
        damage, result = self.damage_grade((150, 150))
        self.assertEqual(damage["evaluation"]["grade"], "defect",
                         damage["evaluation"])
        self.assertEqual(result["ipc_grade"], "defect")

    def test_long_thin_crack_weighted_mean(self):
        # 길이 약 3.6 mm 균열: 길이 점수 100이지만 weighted_mean에서
        # 작은 면적 점수와 평균되어 불량 확정되지 않음 (재검사).
        # thresholds.yaml scoring.broken.method 팀 결정 필요 (보고서 참고)
        damage, result = self.damage_grade((6, 60))
        self.assertAlmostEqual(
            damage["measurements"]["crack_length_mm"], 3.6, delta=0.1)
        self.assertEqual(
            damage["evaluation"]["measurement_scores"]["crack_length_mm"],
            100.0)
        self.assertEqual(damage["evaluation"]["grade"], "unknown")
        self.assertNotEqual(result["ipc_grade"], "acceptable")

    def test_small_damage_not_passed(self):
        # 작은 파손은 정상으로 통과시키지 않고 재검사
        damage, result = self.damage_grade((4, 8))
        self.assertEqual(damage["evaluation"]["grade"], "unknown")
        self.assertNotEqual(result["ipc_grade"], "acceptable")

    def test_unexplained_anomaly_requires_review(self):
        result = self.judge(self.validated, anomaly=True)
        self.assertEqual(result["ipc_grade"], "unknown")
        self.assertTrue(any("unexplained_anomaly" in r
                            for r in result["review_reasons"]))


class TestCameraMatrix(unittest.TestCase):

    def test_from_replicator_params(self):
        from run_inspection import camera_matrix_from_params
        f, ap = 70.5, 20.955
        params = {
            "renderProductResolution": [1280, 960],
            "cameraFocalLength": f,
            "cameraAperture": [ap, ap * 960 / 1280],
            "cameraApertureOffset": [0.0, 0.0],
            "cameraProjection": [2 * f / ap] + [0.0] * 15,
        }
        K = camera_matrix_from_params(params)
        self.assertAlmostEqual(K[0, 0], f / ap * 1280, places=6)
        self.assertEqual(K[0, 0], K[1, 1])
        self.assertEqual((K[0, 2], K[1, 2]), (640, 480))
        params["cameraProjection"][0] *= 1.1
        with self.assertRaises(ValueError):
            camera_matrix_from_params(params)


if __name__ == "__main__":
    unittest.main()


# ============================================================
# 가상 Replicator 세션 → prepare_dataset → align → slots 연결 시험
# (임시 폴더에서만 실행, 프로젝트 data 폴더를 사용하지 않음)
# ============================================================

class TestDatasetPipeline(unittest.TestCase):

    def setUp(self):
        import json
        import tempfile
        import prepare_dataset

        self.json = json
        self.tmp = Path(tempfile.mkdtemp())
        self.data = self.tmp / "data"
        cfg = config.get_pcb_config("pico_w")
        # config 경로를 임시 폴더로 교체 (모듈별 CFG 사본 모두)
        original = cfg["data_dir"]
        for key, value in list(cfg.items()):
            if isinstance(value, Path) and value.is_relative_to(original):
                cfg[key] = self.data / value.relative_to(original)
        cfg["raw_dir"] = self.tmp / "raw"
        for module in (prepare_dataset, align, slots):
            module.CFG = cfg
        self.cfg = cfg
        self.prepare = prepare_dataset

    def write_sample(self, session, defect, index, variant, missing=(),
                     offsets=None, crack=False):
        json = self.json
        sid = f"{defect}_{index:05d}"
        folder = session / defect / sid
        rng = np.random.default_rng(index + hash(defect) % 100)
        shift = (rng.uniform(-1.5, 1.5) / MM, 0.0)
        angle = rng.uniform(-1.0, 1.0)

        def capture(dest, miss):
            image, depth = render(angle=angle, shift=shift,
                                  missing=miss, offsets=offsets)
            ids = np.zeros((H, W), np.uint32)
            mapping = {"1": "/World/Pose/board/substrate"}
            for n, (s, _, cx, cy, w, h, _) in enumerate(PARTS, 2):
                if s in miss:
                    continue
                dx, dy = (offsets or {}).get(s, (0, 0))
                p = polygon(cx + dx, cy + dy, w, h, angle, shift)
                m = np.zeros((H, W), np.uint8)
                cv2.fillPoly(m, [p.astype(np.int32)], 1)
                ids[m > 0] = n
                mapping[str(n)] = f"/World/Pose/{variant}/{s}"
            if crack:
                p = polygon(-7.0, -15.0, 0.4, 3.0, angle, shift)
                m = np.zeros((H, W), np.uint8)
                cv2.fillPoly(m, [p.astype(np.int32)], 1)
                ids[m > 0] = 50
                mapping["50"] = f"/World/Pose/{variant}/Crack"
            dest.mkdir(parents=True)
            cv2.imwrite(str(dest / "rgb.png"), image)
            np.save(dest / "depth.npy", depth)
            np.save(dest / "instance_id.npy", ids)
            (dest / "instance_info.json").write_text(
                json.dumps({"idToLabels": mapping}))
            (dest / "camera_params.json").write_text(json.dumps({
                "renderProductResolution": [W, H],
                "cameraFocalLength": config.CAMERA_FOCAL_MM,
                "cameraAperture": [config.CAMERA_APERTURE_MM, 0],
            }))

        capture(folder / "capture", missing)

        def comps(name, miss=()):
            return {s: {"class": c, "prim": f"/World/Pose/{name}/{s}"}
                    for s, c, *_ in PARTS if s not in miss}

        defects = []
        gt = {"sample_id": sid, "pcb_type": "pico_w",
              "variant_id": variant, "group_id": variant,
              "defect_type": defect,
              "components": comps(variant, missing)}
        if defect == "missing":
            capture(folder / "normal_reference", ())
            gt["reference_id"] = "normal_0"
            gt["reference_components"] = comps("normal_0")
            # 정상 기준 Prim 이름으로 매핑을 맞춤
            info = folder / "normal_reference/instance_info.json"
            d = json.loads(info.read_text())
            d["idToLabels"] = {
                k: v.replace(variant, "normal_0")
                for k, v in d["idToLabels"].items()}
            info.write_text(json.dumps(d))
            defects = [{"type": "missing", "slot": s} for s in missing]
        elif defect == "misaligned":
            defects = [{"type": "position_offset", "slot": s}
                       for s in offsets]
        elif defect == "broken":
            defects = [{"type": "crack", "damage_class": "crack",
                        "damage_prim": f"/World/Pose/{variant}/Crack"}]
        gt["defects"] = defects
        (folder / "ground_truth.json").write_text(json.dumps(gt))

    def test_prepare_align_slots(self):
        import json
        session = self.cfg["raw_dir"] / "S1"
        for i in range(6):
            self.write_sample(session, "normal", i, "normal_0")
        for i, miss in enumerate(["U2", "R1", "U2", "R1", "U2", "R1"]):
            self.write_sample(session, "missing", i, f"missing_{i % 3}",
                              missing=(miss,))
        for i in range(6):
            self.write_sample(session, "misaligned", i, f"mis_{i % 3}",
                              offsets={"U1": (0.5, 0.0)})
        for i in range(6):
            self.write_sample(session, "broken", i, f"brk_{i % 3}",
                              crack=True)

        argv = sys.argv
        try:
            sys.argv = ["prepare_dataset.py", "--session", "S1",
                        "--allow-single-normal"]
            self.prepare.main()
            sys.argv = ["align.py"]
            align.main()
        finally:
            sys.argv = argv

        split = json.loads(self.cfg["split_manifest"].read_text())

        # 불량 CAD 변형(group)이 여러 분할에 걸치지 않아야 함
        for defect in ("missing", "misaligned", "broken"):
            where = {}
            for name, items in split.items():
                for e in items:
                    if e["defect_type"] == defect:
                        where.setdefault(e["group_id"], set()).add(name)
            for group, names in where.items():
                self.assertEqual(len(names), 1, (group, names))

        # 누락 라벨: 정상 기준 마스크 위치에 missing(0) 박스 생성
        for name, items in split.items():
            for e in items:
                if e["defect_type"] != "missing":
                    continue
                label = (self.data / "yolo_detect/labels" / name
                         / f"{e['sample_id']}.txt").read_text().split()
                self.assertEqual(label[0], "0")
                self.assertEqual(len(label), 5)
                seg = (self.data / "yolo_segment/labels" / name
                       / f"{e['sample_id']}.txt").read_text().split()
                self.assertGreaterEqual((len(seg) - 1) // 2, 3)
                vals = np.array(seg[1:], float)
                self.assertTrue(np.all((vals >= 0) & (vals <= 1)))

        # 정렬된 Instance ID가 정렬 RGB와 같은 좌표계인지
        ref = json.loads(
            (self.data / "reference/alignment_reference.json").read_text())
        some = next((self.data / "alignment/train").iterdir())
        rgb = cv2.imread(str(some / "rgb.png"))
        ids = np.load(some / "instance_id.npy")
        self.assertEqual(rgb.shape[:2], ids.shape)
        part = ids > 1
        gray = np.all(rgb > 120, axis=2)
        overlap = np.count_nonzero(part & gray) / np.count_nonzero(part)
        self.assertGreater(overlap, 0.9)

        # Slot Table(가상) 작성 후 기준 Slot 로드 및 부품 크롭 데이터
        table = {
            "normal_variant_id": "normal_0",
            "slots": {s: {"slot_id": s, "class": c,
                          "top_height_mm": h,
                          "rotation_period_deg": 90 if w == hh else 180}
                      for s, c, _, _, w, hh, h in PARTS},
        }
        self.cfg["slot_table"].write_text(json.dumps(table))
        ref_slots = slots.load_reference_slots()
        golden = cv2.imread(str(self.cfg["reference_image"]))
        det = detections_from(golden, ref_slots)
        res = slots.match_slots(ref_slots, det)["slots"]
        for s in res.values():
            self.assertEqual(s["status"], "matched")
        slots.main()
        manifest = json.loads(
            (self.data / "patchcore_slots/manifest.json").read_text())
        self.assertTrue(any(r["category"] == "good" for r in manifest))
        self.assertIsNotNone(ref)
