"""점수 → 등급 → 처분 규칙 단위 시험 (모델·데이터 없이).  실행: python tests/test_scoring.py"""
import copy
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import scoring                                   # noqa: E402
from inspector import load_cfg                   # noqa: E402

CFG = load_cfg()


def run(defects):
    return scoring.decide(copy.deepcopy(defects), CFG)


CASES = [
    # (이름, 불량 목록, 기대 등급, 기대 처분, 기대 ⑦ 라벨)
    ("불량 없음", [], "ACCEPTABLE", "NORMAL", 0),
    ("0402 툼스톤 Δh 0.6 mm", [{"type": "lift", "conf": 0.9, "meas": {"lift_mm": 0.6, "tilt_deg": 30}}],
     "DEFECT", "REPAIRABLE", 3),
    ("작은 수동 소자 1 개 누락", [{"type": "missing", "comp_class": "C", "conf": 0.9}],
     "PROCESS_INDICATOR", "NORMAL", 0),
    ("수동 소자 4 개 누락 → 거부권", [{"type": "missing", "comp_class": "C", "conf": 0.9}] * 4,
     "DEFECT", "SCRAP", 2),
    ("RP2040 누락 → 비용 비교로 폐기", [{"type": "missing", "comp_class": "A", "conf": 0.9}],
     "DEFECT", "SCRAP", 2),
    ("버튼 누락 → 수리", [{"type": "missing", "comp_class": "B", "conf": 0.9}],
     "DEFECT", "REPAIRABLE", 2),
    ("휨 0.9 % → 거부권", [{"type": "warp", "conf": 0.9, "meas": {"bow_len_pct": 0.9}}],
     "DEFECT", "SCRAP", 3),
    ("휨 0.5 % → 불량이지만 거부권 아래, 수리 절차 없음 → 폐기",
     [{"type": "warp", "conf": 0.9, "meas": {"bow_len_pct": 0.6}}], "DEFECT", "SCRAP", 3),
    ("가장자리 조각 떨어짐 → 거부권", [{"type": "break", "conf": 0.9, "location": "through_edge",
                                        "meas": {"board_area_loss": 0.05}}], "DEFECT", "SCRAP", 1),
    ("미지 이상만 높음 → 재검사", [{"type": "anomaly", "conf": 1.0, "meas": {"s_rgb": 1.9}}],
     "PROCESS_INDICATOR", "RECHECK", 1),
    ("미지 이상 약함 → 정상 + 공정 로그", [{"type": "anomaly", "conf": 1.0, "meas": {"s_rgb": 1.3}}],
     "PROCESS_INDICATOR", "NORMAL", 0),
    ("YOLO 위치 틀어짐 → 재납땜", [{"type": "assembly_unmeasured", "conf": 0.8}], "DEFECT", "REPAIRABLE", 3),
    ("대표 불량 신뢰도 낮음 → 재검사", [{"type": "assembly_unmeasured", "conf": 0.3}], "DEFECT", "RECHECK", 3),
    ("위치 이탈 0.2 mm → 공정 주의", [{"type": "offset", "conf": 0.9, "meas": {"offset_mm": 0.2}}],
     "PROCESS_INDICATOR", "NORMAL", 0),
    ("버튼 누락(60) + 이탈 0.4 mm(75) → 더 심한 조립 라벨, 수리 2 건", [{"type": "missing", "comp_class": "B", "conf": 0.9},
                                    {"type": "offset", "conf": 0.9, "meas": {"offset_mm": 0.4}}],
     "DEFECT", "REPAIRABLE", 3),
]


def main():
    fails = 0
    for name, defects, grade, disp, label in CASES:
        r = run(defects)
        ok = (r["grade"], r["disposition"], r["label"]) == (grade, disp, label)
        fails += not ok
        print(f"{'PASS' if ok else 'FAIL'}  {name:42s} → {r['grade']:17s} {r['disposition']:10s} label {r['label']}"
              f"  점수 {r['scores']}  {'; '.join(r['reasons'])}")
        if not ok:
            print(f"      기대: {grade} {disp} label {label}")
    print(f"\n{len(CASES) - fails}/{len(CASES)} 통과")
    return fails


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
