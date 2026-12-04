"""세그멘테이션(YOLO) + 깊이 기하 측정 -> 범주 점수 -> NORMAL / REPAIRABLE / SCRAP  (pcb_inspector_algorithm v0.4 흐름)

PDF v0.4 의 흐름 (01 전체 흐름):
    [0] 정렬 / dH     깊이 -> 높이 -> 보드 평면 기준 -> 정상(H_golden) 대비 dH          (vision_depth.py)
    [1] 측정          세그 1-pass + 슬롯 표 + 마스크 안 dH 통계 -> 불량 목록            (YOLO: vision_patch_yolo.py, 깊이: vision_depth.py)
    [2] 점수          측정값 -> 0 ~ 100 -> 범주 점수 5 개 (missing / assembly / break / warp / anomaly)
    [3] 판정          범주별 경계 40 -> NORMAL / REPAIRABLE / SCRAP, 라벨 0 ~ 3
    PatchCore 는 PDF v0.4 에서 '관문' 이 빠졌다 -> 여기서도 관문으로 쓰지 않고, RGB 잔차(S_anomaly, 판정에 안 넣는 플래그)로만 쓴다 (PDF 7 장)

이 파일이 하는 일
    1. 세그 1-pass: 패널 사진 한 장에 YOLO 를 한 번 돌리고(관문 없이) 보드 상자와 겹치는 결과를 그 보드의 세그 증거로 붙인다
       (YOLO 는 vision_patch_yolo.py 가 학습한 것: 불량 보드 3 종 assemble_error / break / missing 을 보드 단위로 찾는다)
    2. 깊이 측정: vision_depth.py 의 measure() 로 슬롯별 누락 / 이탈 / 회전 / 들뜸 / 가라앉음 / 기울기, 파손 면적, 휨을 잰다
    3. 점수 합치기 (PDF 5 장 범주 점수에 세그 증거를 더한다)
         S_k = max(깊이 점수_k, 세그 점수_k)          세그 점수 = 100 x clip((conf - SEG_CONF_OK) / (SEG_CONF_NG - SEG_CONF_OK))
         충돌: 깊이는 '파손'(보드 없음) 인데 그 자리가 부품 자리이고 세그가 assemble_error 를 확신하면 -> 부품이 눌려 들어간 것
               (깊이만으로는 '처진 기판 조각' 과 '눌린 부품' 이 같은 높이대라 못 갈랐다: vision_depth.py HOLE_H_MM 주석)
         불량마다 근거 evidence = {seg, depth} 와 신뢰도 conf (둘 다 -> CONF_BOTH, 하나만 -> CONF_DEPTH_ONLY / CONF_SEG_ONLY)
    4. 판정: PDF 6 장 규칙 (vision_depth.py 와 같은 경계 / 규칙)
    5. 평가: YOLO 학습에 안 쓴 검증 패널에서 네 방식을 같은 보드로 비교
         depth   깊이만 (vision_depth.py)
         seg     세그만 (YOLO 1-pass, 관문 없음)
         gate    PatchCore 관문 -> YOLO (vision_patch_yolo.py 의 예전 방식)
         fusion  이 파일 (세그 + 깊이)

단계
    depth_fit     깊이 골든 / 슬롯 표 / x_ok 를 YOLO 와 '같은 학습 패널' 로 다시 만든다 (검증 패널이 골든에 섞이지 않게)
    judge         모든 패널 판정 + 검증 지표 + 판정 json / 그림
    export        융합 모델을 .pt 하나로 묶는다 (FUSION_MODEL_PT): YOLO 가중치(파일 통째로) + PatchCore 메모리 뱅크 / 임계값
                  + 깊이 골든 / 슬롯 표 / 기준값 / 측정 설정 + 융합 규칙 설정. torch.load(weights_only=True) 로 읽힌다
    judge_bundle  묶음 .pt 하나만으로 판정해 BUNDLE_CHECK_DIR 에 쓰고, judge 결과와 보드마다 같은지 비교한다

다른 코드에서 묶음 쓰기:
    import vision_fusion as vf
    golden, meta, seg, pc = vf.load_bundle("fusion_model.pt")      # 설정도 묶음 값으로 맞춘다
    vf.step_judge((golden, meta, seg, pc), out_dir="결과폴더")        # 또는 vf.fuse / vf.decide 를 직접

실행 (이 폴더에서, ~/aoi_train_venv 의 python):
    ~/aoi_train_venv/bin/python vision_fusion.py              # STEPS 차례로
    ~/aoi_train_venv/bin/python vision_fusion.py judge        # 고른 단계만

먼저 있어야 하는 것: vision_patch_yolo.py 로 학습한 YOLO 가중치 (YOLO_WEIGHTS) 와 PatchCore (PATCHCORE_PT, 없으면 anomaly 에서 뺀다)

결과 (SAVE_DIR):
    depth/model/                 깊이 골든 (vision_depth.py 형식)
    labels/aoi_panel_*.json      보드별 판정 (PDF 8 장 형식: result, scores, defects + evidence / conf, timing_ms)
    results.csv                  보드별: 정답, 네 방식의 판정, 점수
    summary.json                 네 방식의 지표 (정확도, 클래스별 precision / recall / F1, result 혼동 행렬, 비용 가중 오류)
    images/                      판정을 그린 검증 패널 (테두리 = fusion result, 글자 = 라벨 + 근거 S/D)
"""

import csv
import json
import sys
import time
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import vision_depth as vd          # noqa: E402  깊이 측정 / 점수 / 판정
import vision_patch_yolo as vp     # noqa: E402  패널 나누기 / PatchCore / 보드 상자

# ============================================================
# 사용자 설정 (여기만 고치면 된다)
# ============================================================
DATA_ROOT = HERE / "out_pictur" / "20261201"
RAW_DIR = DATA_ROOT / "raw_replicator"                         # 촬영 폴더 (YOLO 를 학습한 것과 같은 데이터여야 검증이 공정하다)
PATCH_YOLO_DIR = DATA_ROOT / "vision_patch_yolo_replicator"    # vision_patch_yolo.py 의 결과 폴더 (YOLO / PatchCore)
YOLO_RUN_NAME = "yolov11s_seg_640x480_b4_e100"                 # 쓸 YOLO (640 에서 mask mAP50 0.880 으로 가장 좋았다)
YOLO_WEIGHTS = PATCH_YOLO_DIR / "yolo" / YOLO_RUN_NAME / "weights" / "best.pt"
PATCHCORE_PT = PATCH_YOLO_DIR / "patchcore" / "patchcore.pt"   # 없으면 RGB 잔차(anomaly)를 안 쓴다
SAVE_DIR = DATA_ROOT / "vision_fusion"
FUSION_MODEL_PT = SAVE_DIR / "fusion_model.pt"                 # 융합 모델 묶음 (export 단계가 만든다. 이 파일 하나로 판정할 수 있다)
BUNDLE_CHECK_DIR = SAVE_DIR / "bundle_check"                   # judge_bundle 단계의 결과 (묶음만으로 판정)
STEPS = ["depth_fit", "judge", "export"]

# [1] 세그 (YOLO) 1-pass
YOLO_IMGSZ = 640                 # YOLO 학습 크기와 같게
YOLO_PRED_CONF = 0.05            # 이보다 낮은 YOLO 결과는 버린다 (낮게 두고, 점수로 거른다)
SEG_MATCH_IOU = 0.3              # YOLO 상자와 보드 상자가 이만큼 겹쳐야 그 보드의 세그 증거
SEG_CONF_OK, SEG_CONF_NG = 0.25, 0.60   # 세그 점수 = 100 x clip((conf - OK) / (NG - OK)). conf 0.39 에서 40 점(판정 경계)
SEG_CLASS_TO_CATEGORY = {"assemble_error": "assembly", "break": "break", "missing": "missing"}
SEG_ONLY_MIN_CONF = 0.70         # 깊이가 아무 범주도 경계(40)를 못 넘었을 때, 세그 혼자서 불량으로 보려면 필요한 확신도 (PDF '증거 두 개').
                                 #   YOLO 가 정상 보드에도 0.4 ~ 0.9 로 답한다 (학습 데이터에 겉보기가 정상과 같은 미세 불량이 '불량' 으로 들어 있어서).
                                 #   학습 쪽 보드로 고른 값 (2026-12-01): 0.39 -> 깊이가 놓친 불량 74 잡고 정상 오판 47,
                                 #   0.70 -> 32 잡고 오판 5, 0.80 -> 21 잡고 오판 2. PDF 비용(폐기->정상 10, 수리->정상 5, 오판 1)만 보면 낮을수록 이득

# [2] 점수 합치기
USE_SEG = True                   # False 면 깊이만 (vision_depth.py 와 같은 판정)
USE_DEPTH = True                 # False 면 세그만 (깊이가 안 올 때: PDF '--no-depth')
REASSIGN_BREAK_TO_ASSEMBLY = True   # 깊이 '파손' 이 부품 자리에 있고 세그가 assemble_error 를 확신하면 '눌린 부품' 으로 바꾼다
REASSIGN_SEG_CONF = 0.50         # 그때 필요한 세그 확신도
REASSIGN_SLOT_OVERLAP = 0.5      # 손상 픽셀 가운데 부품 자리(슬롯 둘레 포함) 안에 있는 비율이 이 이상
REASSIGN_SLOT_DILATE_MM = 1.0    # 부품 자리를 이만큼 넓혀 본다
CONF_BOTH, CONF_DEPTH_ONLY, CONF_SEG_ONLY = 0.9, 0.7, 0.6     # 불량 신뢰도 (PDF 8 장 예시 conf 0.9 = 세그 + 깊이)

# PatchCore -> RGB 잔차 (S_anomaly, 판정에 안 넣는 플래그). x_ok = PatchCore 임계값 x 이 값
ANOMALY_RGB_OK, ANOMALY_RGB_NG = 1.0, 2.0

# 출력
SAVE_PANEL_IMAGES = 12           # 판정을 그린 검증 패널 수 (fusion 이 틀린 패널은 모두)
METHODS = ["depth", "seg", "gate", "fusion"]

LABEL_NAMES = vd.LABEL_NAMES                  # 0 normal, 1 break, 2 missing, 3 assemble_error
RESULT_OF_LABEL = vd.RESULT_OF_LABEL          # 정답 라벨 -> 정답 result
CATEGORY_LABEL = {"break": 1, "warp": 1, "missing": 2, "assembly": 3}


def log(msg):
    print(f"[fusion] {msg}", flush=True)


def configure_modules():
    """두 모듈의 경로 설정을 이 파일 설정으로 맞춘다 (각 파일의 기본 설정은 건드리지 않는다)"""
    vd.RAW_DIRS = [RAW_DIR]
    vd.SAVE_DIR = SAVE_DIR / "depth"
    vp.RAW_DIR = RAW_DIR
    vp.SAVE_DIR = PATCH_YOLO_DIR
    # 패널 나누기: YOLO 와 같게 (vision_patch_yolo.split_panels: 파일 이름 기준). vision_depth 는 '폴더/파일' 키를 쓰므로 바꿔 끼운다
    split = vp.split_panels(vp.panels(RAW_DIR))
    vd.split_of = lambda items: {f"{d.name}/{js.stem}": split[js.name] for d, js, _ in items}
    return split


# ============================================================
# [0] 깊이 골든 (YOLO 와 같은 학습 패널로)
# ============================================================
def step_depth_fit():
    vd.step_fit()


# ============================================================
# [1] 세그 1-pass
# ============================================================
class Segmenter:
    def __init__(self, weights=None):
        from ultralytics import YOLO

        weights = Path(weights or YOLO_WEIGHTS)
        if not weights.is_file():
            sys.exit(f"YOLO 가중치가 없습니다: {weights} (vision_patch_yolo.py 의 yolo 단계)")
        self.model = YOLO(str(weights))
        self.names = self.model.names                          # 학습할 때의 클래스 번호 -> 이름 (data.yaml)
        self.device = vp.DEVICE.replace("cuda:", "") if vp.DEVICE.startswith("cuda") else "cpu"

    def predict(self, img):
        """패널 사진 한 장 -> [(상자 xyxy, 클래스 이름, conf)]"""
        r = self.model.predict(img, imgsz=YOLO_IMGSZ, conf=YOLO_PRED_CONF, device=self.device, verbose=False)[0]
        return [(b.tolist(), self.names[int(c)], float(p)) for b, c, p in zip(r.boxes.xyxy.cpu(), r.boxes.cls.cpu(), r.boxes.conf.cpu())]

    @staticmethod
    def match(dets, box):
        """보드 상자와 겹치는 결과 가운데 conf 가 가장 큰 것 (없으면 None)"""
        cands = [(cls, p) for b, cls, p in dets if vp.iou(b, box) >= SEG_MATCH_IOU]
        return max(cands, key=lambda t: t[1]) if cands else None


def seg_scores(match):
    """세그 결과 -> 범주 점수 (그 클래스의 범주만)"""
    s = {"missing": 0.0, "assembly": 0.0, "break": 0.0}
    if match is not None:
        cls, p = match
        s[SEG_CLASS_TO_CATEGORY[cls]] = vd.score(p, (SEG_CONF_OK, SEG_CONF_NG))
    return s


# ============================================================
# [2] 점수 합치기 + [3] 판정
# ============================================================
def damage_in_slots(m, gm, cv):
    """깊이 손상 픽셀 가운데 부품 자리(슬롯을 조금 넓힌 곳) 안에 있는 비율. 손상이 없으면 0"""
    dmg = m["damage_mask"]
    if not dmg.any():
        return 0.0
    slots = np.zeros_like(dmg)
    for sl in gm["slots"]:
        slots |= sl["mask"]
    k = 2 * cv.px(REASSIGN_SLOT_DILATE_MM) + 1
    slots = cv2.dilate(slots.astype(np.uint8), np.ones((k, k), np.uint8)).astype(bool)
    return float((dmg & slots).sum() / dmg.sum())


def decide(scores):
    """PDF 6 장: 범주마다 경계. 휨 / 파손 -> SCRAP, 누락 / 조립 -> REPAIRABLE. 라벨: 그 result 안에서 가장 높은 범주"""
    b = vd.CATEGORY_BOUND
    if max(scores["break"], scores["warp"]) >= b or (vd.MISSING_IS_SCRAP and scores["missing"] >= 100.0):
        result = "SCRAP"
    elif max(scores["missing"], scores["assembly"]) >= b:
        result = "REPAIRABLE"
    else:
        result = "NORMAL"
    if result == "NORMAL":
        label = 0
    elif result == "SCRAP" and max(scores["break"], scores["warp"]) >= b:
        label = 1
    else:
        label = 2 if scores["missing"] >= scores["assembly"] else 3
    return result, label


def fuse(depth_scores, depth_defects, s_seg, match, slot_frac, rgb_anomaly):
    """깊이 점수 + 세그 점수 -> 최종 범주 점수, 불량 목록(근거 / 신뢰도), 바꾼 내용"""
    d = dict(depth_scores) if USE_DEPTH else {"missing": 0.0, "assembly": 0.0, "break": 0.0, "warp": 0.0, "anomaly": 0.0}
    s = dict(s_seg) if USE_SEG else {"missing": 0.0, "assembly": 0.0, "break": 0.0}
    notes = []
    # 증거 두 개: 깊이가 아무것도 못 찾았으면 세그 혼자서는 SEG_ONLY_MIN_CONF 이상이어야 인정한다
    depth_found = USE_DEPTH and max(d["missing"], d["assembly"], d["break"], d["warp"]) >= vd.CATEGORY_BOUND
    if USE_DEPTH and not depth_found and (match is None or match[1] < SEG_ONLY_MIN_CONF):
        s = {k: 0.0 for k in s}
    # 충돌: 깊이 '파손' 이 부품 자리에 있고 세그가 조립 불량을 확신 -> 눌린 부품 (파손 점수를 조립으로 옮긴다)
    if (USE_SEG and USE_DEPTH and REASSIGN_BREAK_TO_ASSEMBLY and match is not None and match[0] == "assemble_error"
            and match[1] >= REASSIGN_SEG_CONF and d["break"] > 0 and slot_frac >= REASSIGN_SLOT_OVERLAP):
        d["assembly"] = max(d["assembly"], d["break"])
        notes.append(dict(type="reassign_break_to_assembly", depth_break=d["break"], slot_overlap=round(slot_frac, 2),
                          seg_conf=round(match[1], 3)))
        d["break"] = 0.0
    scores = {k: round(max(d.get(k, 0.0), s.get(k, 0.0)), 1) for k in ("missing", "assembly", "break")}
    scores["warp"] = round(d["warp"], 1)
    scores["anomaly"] = round(max(d["anomaly"], rgb_anomaly), 1)        # 판정에 안 넣는다 (플래그)
    # 불량 목록: 깊이가 찾은 것 + 세그만 찾은 범주. 근거 / 신뢰도를 붙인다
    b = vd.CATEGORY_BOUND
    defects = []
    for x in (depth_defects if USE_DEPTH else []):
        cat = {"missing": "missing", "break": "break", "warp": "warp"}.get(x["type"], "assembly")
        if notes and cat == "break":
            cat = "assembly"
            x = dict(x, type="pressed_in", note="깊이로는 파손처럼 보이나 부품 자리 + 세그 조립 불량 -> 눌린 부품")
        seg_ok = cat in s and s[cat] >= b
        defects.append(dict(x, category=cat, evidence=dict(seg=bool(seg_ok), depth=True),
                            conf=CONF_BOTH if seg_ok else CONF_DEPTH_ONLY))
    if match is not None:
        cat = SEG_CLASS_TO_CATEGORY[match[0]]
        if s[cat] >= b and not any(x["category"] == cat for x in defects):
            defects.append(dict(slot="board", type=f"seg_{match[0]}", category=cat, seg_conf=round(match[1], 3),
                                evidence=dict(seg=True, depth=False), conf=CONF_SEG_ONLY))
    return scores, defects, notes


# ============================================================
# judge
# ============================================================
def prf(tp, fp, fn):
    p = tp / (tp + fp) if tp + fp else 0.0
    r = tp / (tp + fn) if tp + fn else 0.0
    return p, r, (2 * p * r / (p + r) if p + r else 0.0)


def metrics(rows, truth_key, pred_key, classes):
    per = {}
    for c in classes:
        tp = sum(r[truth_key] == c and r[pred_key] == c for r in rows)
        fp = sum(r[truth_key] != c and r[pred_key] == c for r in rows)
        fn = sum(r[truth_key] == c and r[pred_key] != c for r in rows)
        p, rc, f = prf(tp, fp, fn)
        per[c] = dict(precision=round(p, 4), recall=round(rc, 4), f1=round(f, 4), support=tp + fn)
    n = max(len(rows), 1)
    return dict(accuracy=round(sum(r[truth_key] == r[pred_key] for r in rows) / n, 4),
                macro_f1=round(float(np.mean([per[c]["f1"] for c in classes])), 4), per_class=per,
                confusion={t: dict(Counter(r[pred_key] for r in rows if r[truth_key] == t)) for t in classes})


def step_judge(components=None, out_dir=None):
    """모든 패널 판정. components = (깊이 골든, 깊이 meta, Segmenter, PatchCore 또는 None) 을 주면 그것을 쓴다 (묶음 .pt).
    안 주면 각 폴더의 모델을 읽는다. out_dir = 결과 폴더 (기본 SAVE_DIR)"""
    out_dir = Path(out_dir or SAVE_DIR)
    split = configure_modules()
    if components is None:
        golden, meta = vd.load_model()
        seg = Segmenter()
        pc = vp.PatchCore().load(PATCHCORE_PT) if PATCHCORE_PT.is_file() else None
        src = str(YOLO_WEIGHTS)
    else:
        golden, meta, seg, pc = components
        src = "묶음 .pt"
    board_x = meta["board_x"]
    log(f"세그 {src} (클래스 {seg.names}), PatchCore {'임계값 %.4f' % pc.threshold if pc else '없음'}")
    rng = np.random.default_rng(vd.SEED + 1)
    items = vp.panels(RAW_DIR)
    (out_dir / "labels").mkdir(parents=True, exist_ok=True)
    (out_dir / "images").mkdir(parents=True, exist_ok=True)
    rows, saved = [], 0
    colors = {"NORMAL": (0, 200, 0), "REPAIRABLE": (0, 190, 255), "SCRAP": (0, 0, 255)}
    t_all = time.time()
    for js, info in items:
        sp = split[js.name]
        img = cv2.imread(str(RAW_DIR / info["image"]))
        h, w = img.shape[:2]
        t0 = time.time()
        dets = seg.predict(img)                                   # [1] 세그 1-pass (패널 한 장에 한 번)
        t_seg = (time.time() - t0) * 1000
        boxes = [vp.board_box(u, w, h) for u in info["units"]]
        t0 = time.time()
        pc_scores = None
        if pc is not None:
            crops = [img[max(b[1] - vp.CROP_PAD, 0):b[3] + vp.CROP_PAD, max(b[0] - vp.CROP_PAD, 0):b[2] + vp.CROP_PAD] for b in boxes]
            pc_scores, _ = pc.score(crops)
        t_pc = (time.time() - t0) * 1000
        t0 = time.time()
        boards = vd.rectify_panel(RAW_DIR, info, rng)              # [0] 보드마다 펴기 (깊이)
        t_rect = (time.time() - t0) * 1000
        out_units, wrong = [], False
        for k, (u, dc, _, M, cv) in enumerate(boards):
            t0 = time.time()
            gm = golden[vd.golden_key(u["unit"])]
            m = vd.measure(dc, gm, cv)                             # [1] 깊이 측정
            res_d, lab_d, sc_d, def_d = vd.judge_board(m, gm, board_x)   # 깊이만의 점수 / 판정
            t_depth = (time.time() - t0) * 1000 + t_rect / len(boards)
            t0 = time.time()
            match = seg.match(dets, boxes[k])
            s_seg = seg_scores(match)
            rgb_anom = vd.score(pc_scores[k], (pc.threshold * ANOMALY_RGB_OK, pc.threshold * ANOMALY_RGB_NG)) if pc is not None else 0.0
            scores, defects, notes = fuse(sc_d, def_d, s_seg, match, damage_in_slots(m, gm, cv), rgb_anom)   # [2]
            result, label = decide(scores)                         # [3]
            t_score = (time.time() - t0) * 1000
            # 비교용: 세그만 (관문 없음) / PatchCore 관문 -> YOLO (예전 방식)
            _, lab_seg = decide({**seg_scores(match), "warp": 0.0})
            if pc is not None and pc_scores[k] <= pc.threshold:
                lab_gate = 0
            else:
                lab_gate = CATEGORY_LABEL[SEG_CLASS_TO_CATEGORY[match[0]]] if match is not None and match[1] >= SEG_CONF_OK else -1
            gt = int(u["label"])
            row = dict(split=sp, panel=js.stem, unit=u["unit"], board=u["board"], truth=LABEL_NAMES[gt], truth_result=RESULT_OF_LABEL[gt],
                       depth=LABEL_NAMES[lab_d], seg=LABEL_NAMES[lab_seg], gate=LABEL_NAMES.get(lab_gate, "defect_unknown"),
                       fusion=LABEL_NAMES[label], depth_result=res_d, fusion_result=result,
                       seg_class=match[0] if match else "", seg_conf=round(match[1], 3) if match else "",
                       patchcore=round(float(pc_scores[k]), 4) if pc is not None else "",
                       **{f"S_{c}": v for c, v in scores.items()}, reassigned=int(bool(notes)),
                       defects="; ".join(f"{x['slot']}:{x['type']}[{'S' if x['evidence']['seg'] else ''}{'D' if x['evidence']['depth'] else ''}]" for x in defects))
            rows.append(row)
            out_units.append(dict(pcb_id=f"{js.stem}-{u['unit']}", board_type="picow", unit=u["unit"], result=result, label=label,
                                  scores=scores, defects=defects, notes=notes, depth_missing=False,
                                  timing_ms=dict(seg=round(t_seg / len(boards), 2), anomaly_rgb=round(t_pc / len(boards), 2),
                                                 depth=round(t_depth, 2), score=round(t_score, 2),
                                                 total=round(t_seg / len(boards) + t_pc / len(boards) + t_depth + t_score, 2)),
                                  truth=LABEL_NAMES[gt]))
            wrong |= gt != label
            Minv = cv2.invertAffineTransform(M)                   # 그림: 격자의 보드 자리를 사진으로
            x0, y0, x1, y1 = cv.rect
            pts = (np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], np.float32) @ Minv[:, :2].T + Minv[:, 2]).astype(np.int32)
            cv2.polylines(img, [pts], True, colors[result], 1)
            ev = ("S" if any(x["evidence"]["seg"] for x in defects) else "") + ("D" if any(x["evidence"]["depth"] for x in defects) else "")
            txt = f"{LABEL_NAMES[label][:6]} {ev}" + ("" if gt == label else f" (gt {LABEL_NAMES[gt][:6]})")
            cv2.putText(img, txt, (int(pts[:, 0].min()), int(pts[:, 1].min()) - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.28,
                        colors[result] if gt == label else (255, 0, 255), 1)
        (out_dir / "labels" / f"{js.stem}.json").write_text(json.dumps(dict(image=info["image"], split=sp, units=out_units),
                                                                         ensure_ascii=False, indent=1))
        if sp == "val" and (saved < SAVE_PANEL_IMAGES or wrong):
            cv2.imwrite(str(out_dir / "images" / f"{js.stem}.png"), img)
            saved += 1
    with open(out_dir / "results.csv", "w", newline="") as fp:
        wr = csv.DictWriter(fp, fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)
    report(rows, time.time() - t_all, len(items), out_dir)


def report(rows, sec, n_panels, out_dir=None):
    out_dir = Path(out_dir or SAVE_DIR)
    classes = list(LABEL_NAMES.values())
    val = [r for r in rows if r["split"] == "val"]
    summary = dict(val_boards=len(val), seconds_per_panel=round(sec / max(n_panels, 1), 3), methods={})
    log(f"===== 검증 보드 {len(val)} 개 (YOLO 학습에 안 쓴 패널) =====")
    log(f"  {'방식':10s}{'정확도':>8s}{'macroF1':>9s}  F1 normal / break / missing / assemble     정상->불량")
    for mth in METHODS:
        mm = metrics(val, "truth", mth, classes)
        pc = mm["per_class"]
        fp_normal = sum(v for k, v in mm["confusion"]["normal"].items() if k != "normal")
        summary["methods"][mth] = dict(label=mm)
        log(f"  {mth:10s}{mm['accuracy']:8.3f}{mm['macro_f1']:9.3f}  {pc['normal']['f1']:.3f} / {pc['break']['f1']:.3f} / "
            f"{pc['missing']['f1']:.3f} / {pc['assemble_error']['f1']:.3f}          {fp_normal}")
    # fusion 의 result 3 종과 비용 가중 오류 (PDF 9 장)
    res_classes = ["NORMAL", "REPAIRABLE", "SCRAP"]
    for mth, key in (("depth", "depth_result"), ("fusion", "fusion_result")):
        mr = metrics(val, "truth_result", key, res_classes)
        cost = sum(vd.COST.get((r["truth_result"], r[key]), 1) for r in val if r["truth_result"] != r[key])
        summary["methods"][mth].update(result=mr, cost_weighted_errors=cost)
        log(f"  {mth} result 3 종: 정확도 {mr['accuracy']:.3f}, 비용 가중 오류 {cost}  혼동 {mr['confusion']}")
    fm = summary["methods"]["fusion"]["label"]
    log("  fusion 혼동 행렬 (행 = 정답, 열 = 판정)")
    log("  " + " " * 16 + "".join(f"{c[:10]:>11s}" for c in classes))
    for t in classes:
        log(f"  {t:16s}" + "".join(f"{fm['confusion'][t].get(c, 0):>11d}" for c in classes))
    # 방식 사이에 판정이 갈린 보드
    flips = Counter()
    for r in val:
        d_ok, f_ok = r["depth"] == r["truth"], r["fusion"] == r["truth"]
        if d_ok != f_ok:
            kind = r["board"].replace("PicoW_", "").rstrip("0123456789")
            flips[("fusion 이 고침" if f_ok else "fusion 이 망침", kind)] += 1
    log("  깊이만 -> fusion 으로 바뀐 보드: " + (", ".join(f"{a} {b} {n}" for (a, b), n in sorted(flips.items())) or "없음"))
    log(f"  세그가 파손을 눌린 부품으로 바꾼 보드: {sum(int(r['reassigned']) for r in val)}")
    log(f"패널 한 장 처리(세그 + PatchCore + 깊이 + 점수) {summary['seconds_per_panel'] * 1000:.0f} ms")
    summary["settings"] = {k: (str(v) if isinstance(v, Path) else v) for k, v in globals().items()
                           if k.isupper() and isinstance(v, (int, float, str, bool, Path, tuple, list))}
    (out_dir / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=1, default=str))
    log(f"결과: {out_dir}")


# ============================================================
# 융합 모델 묶음 (.pt 하나): YOLO 가중치 + PatchCore + 깊이 모델 + 융합 규칙 설정
# ============================================================
FUSION_KEYS = ["YOLO_IMGSZ", "YOLO_PRED_CONF", "SEG_MATCH_IOU", "SEG_CONF_OK", "SEG_CONF_NG", "SEG_CLASS_TO_CATEGORY",
               "SEG_ONLY_MIN_CONF", "USE_SEG", "USE_DEPTH", "REASSIGN_BREAK_TO_ASSEMBLY", "REASSIGN_SEG_CONF",
               "REASSIGN_SLOT_OVERLAP", "REASSIGN_SLOT_DILATE_MM", "CONF_BOTH", "CONF_DEPTH_ONLY", "CONF_SEG_ONLY",
               "ANOMALY_RGB_OK", "ANOMALY_RGB_NG"]
DEPTH_PATH_KEYS = {"HERE", "DATA_ROOT", "RAW_DIRS", "SAVE_DIR", "STEPS"}   # 묶음에서 읽을 때 덮어쓰지 않는 깊이 설정 (경로 / 단계)


def step_export():
    """지금 쓰는 세 모델과 규칙 설정을 FUSION_MODEL_PT 하나로 저장한다. 다른 폴더나 PC 로 이 파일만 옮겨 쓸 수 있다.
    torch.load(..., weights_only=True) 로 읽을 수 있게 텐서 / 숫자 / 글자 / 리스트 / 딕셔너리만 넣는다"""
    import torch

    configure_modules()
    golden, meta = vd.load_model()                              # 깊이 모델 (depth_fit 결과)
    if not YOLO_WEIGHTS.is_file():
        sys.exit(f"YOLO 가중치가 없습니다: {YOLO_WEIGHTS}")
    yolo_bytes = YOLO_WEIGHTS.read_bytes()
    names = Segmenter().names
    depth = {}
    for k, g in golden.items():
        depth[str(k)] = dict(Hg=torch.from_numpy(np.ascontiguousarray(g["Hg"], np.float32)),
                             P=torch.from_numpy(np.ascontiguousarray(g["P"], np.float32)),
                             bare=torch.from_numpy(np.ascontiguousarray(g["bare"], bool)),
                             slot_masks=[torch.from_numpy(np.ascontiguousarray(s["mask"], bool)) for s in g["slots"]],
                             n=int(g["n"]))
    bundle = dict(
        format="pcb_fusion_bundle", version=1, created=time.strftime("%Y-%m-%dT%H:%M:%S"),
        description="세그(YOLO) + 깊이(v0.4) 융합 판정 모델. vision_fusion.load_bundle() 로 읽는다",
        labels={str(k): v for k, v in LABEL_NAMES.items()},
        yolo=dict(weights=torch.frombuffer(bytearray(yolo_bytes), dtype=torch.uint8), names={str(k): v for k, v in names.items()},
                  run_name=YOLO_RUN_NAME, imgsz=YOLO_IMGSZ),
        patchcore=(torch.load(PATCHCORE_PT, map_location="cpu", weights_only=True) if PATCHCORE_PT.is_file() else None),
        depth=dict(golden=depth, meta=meta),
        fusion={k: globals()[k] for k in FUSION_KEYS},
        source=dict(raw_dir=str(RAW_DIR), yolo_weights=str(YOLO_WEIGHTS), patchcore=str(PATCHCORE_PT), depth_model=str(vd.SAVE_DIR / "model")),
    )
    FUSION_MODEL_PT.parent.mkdir(parents=True, exist_ok=True)
    torch.save(bundle, FUSION_MODEL_PT)
    log(f"융합 모델 저장: {FUSION_MODEL_PT} ({FUSION_MODEL_PT.stat().st_size / 1e6:.1f} MB) — YOLO {len(yolo_bytes) / 1e6:.1f} MB, "
        f"PatchCore 메모리 뱅크 {tuple(bundle['patchcore']['memory_bank'].shape) if bundle['patchcore'] else '없음'}, "
        f"깊이 골든 {len(depth)} 자리, 규칙 설정 {len(FUSION_KEYS)} 개")


def load_bundle(path=None):
    """FUSION_MODEL_PT -> (깊이 골든, 깊이 meta, Segmenter, PatchCore 또는 None). 묶음의 설정을 이 모듈과 두 모듈에 적용한다"""
    import tempfile

    import torch

    path = Path(path or FUSION_MODEL_PT)
    b = torch.load(path, map_location="cpu", weights_only=True)
    if b.get("format") != "pcb_fusion_bundle":
        sys.exit(f"{path} 는 융합 모델 묶음이 아닙니다")
    # 융합 규칙 설정
    for k, v in b["fusion"].items():
        globals()[k] = tuple(v) if isinstance(globals().get(k), tuple) else v
    # 깊이 측정 설정 (모델을 만들 때의 값으로) + 골든
    meta = b["depth"]["meta"]
    for k, v in meta.get("settings", {}).items():
        if k in DEPTH_PATH_KEYS or not hasattr(vd, k):
            continue
        cur = getattr(vd, k)
        setattr(vd, k, tuple(v) if isinstance(cur, tuple) and isinstance(v, list) else v)
    golden = {}
    for k, g in b["depth"]["golden"].items():
        slots = []
        for sm, mask in zip(meta["golden"][k]["slots"], g["slot_masks"]):
            s = dict(sm)
            s["mask"] = mask.numpy().astype(bool)
            slots.append(s)
        golden[int(k)] = dict(Hg=g["Hg"].numpy(), P=g["P"].numpy(), bare=g["bare"].numpy().astype(bool), slots=slots, n=g["n"])
    # YOLO: 가중치를 임시 파일로 꺼내 읽는다
    tmp = Path(tempfile.mkdtemp(prefix="fusion_yolo_")) / "best.pt"
    tmp.write_bytes(b["yolo"]["weights"].numpy().tobytes())
    seg = Segmenter(tmp)
    # PatchCore: 만들 때의 설정으로 백본을 만들고 메모리 뱅크를 넣는다
    pc = None
    if b["patchcore"] is not None:
        d = b["patchcore"]
        vp.PATCHCORE_BACKBONE, vp.PATCHCORE_WEIGHTS = d["backbone"], d["weights"]
        vp.PATCHCORE_LAYERS, vp.PATCHCORE_INPUT_HW, vp.CROP_PAD = tuple(d["layers"]), tuple(d["input_hw"]), d["crop_pad"]
        pc = vp.PatchCore()
        pc.bank, pc.feature_hw, pc.threshold = d["memory_bank"].to(vp.DEVICE), tuple(d["feature_hw"]), float(d["threshold"])
    log(f"융합 모델 읽음: {path} ({b['created']}, YOLO {b['yolo']['run_name']}, 깊이 골든 {len(golden)} 자리)")
    return golden, meta, seg, pc


def step_judge_bundle():
    """묶음 .pt 하나만으로 판정해 BUNDLE_CHECK_DIR 에 쓰고, 폴더의 모델로 낸 결과(SAVE_DIR/results.csv)와 보드마다 비교한다"""
    step_judge(load_bundle(), out_dir=BUNDLE_CHECK_DIR)
    ref = SAVE_DIR / "results.csv"
    if not ref.is_file():
        log("비교할 기존 결과(results.csv)가 없어 비교는 건너뜀")
        return
    with open(ref) as fa, open(BUNDLE_CHECK_DIR / "results.csv") as fb:
        a, b = list(csv.DictReader(fa)), list(csv.DictReader(fb))
    keys = ["depth", "seg", "gate", "fusion", "fusion_result", "S_missing", "S_assembly", "S_break", "S_warp"]
    diff = [(x["panel"], x["unit"], k, x[k], y[k]) for x, y in zip(a, b) for k in keys if x[k] != y[k]]
    log(f"묶음 .pt 판정 vs 폴더 모델 판정: 보드 {len(a)} 개, 다른 값 {len(diff)} 개" + ("" if not diff else f" (예: {diff[:5]})"))


STEP_FUNCS = {"depth_fit": step_depth_fit, "judge": step_judge, "export": step_export, "judge_bundle": step_judge_bundle}

if __name__ == "__main__":
    steps = sys.argv[1:] or STEPS
    bad = [s for s in steps if s not in STEP_FUNCS]
    if bad:
        sys.exit(f"모르는 단계: {bad}. 쓸 수 있는 단계: {list(STEP_FUNCS)}")
    SAVE_DIR.mkdir(parents=True, exist_ok=True)
    configure_modules()
    log(f"촬영 {RAW_DIR}, 결과 {SAVE_DIR}, 단계 {steps}")
    for s in steps:
        t0 = time.time()
        log(f"===== {s} =====")
        STEP_FUNCS[s]()
        log(f"===== {s} 끝 ({time.time() - t0:.0f} 초) =====")
