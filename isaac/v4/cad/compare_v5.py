"""[미니 SMT 백엔드] cad/ 로 다시 만든 배치 STEP 이 받은 v5 STEP 과 같은지 비교한다

    ../../../.venv_cad/bin/python compare_v5.py

비교: 최상위 물체마다 놓인 범위(바운딩 박스 6 값, mm). 0.01 mm 안에서 같아야 한다
     v5 에서 없앤 것(가로대, 보류 트레이, 조립 테이블 / 지그, 테이블 위 NG 트레이 ...)이 없어야 한다
"""
import sys
from pathlib import Path

CAD_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(CAD_DIR / "v5_tools"))
from dump_tree import TDF_LabelSequence, TopLoc_Location, XCAFDoc_DocumentTool, load, walk  # noqa: E402

A = CAD_DIR.parent / "assets" / "SMT_asset"
TOL = 0.01
# 노트의 좌표 표에 있는 물체: 중앙 테이블 쪽 5 개 + AMR 쪽 18 개
KEY = ["table_center", "ok_buffer", "tripler_nest_tray", "tripler_0", "tripler_1", "amr", "amr_tray"]
KEY += [f"{k}_r{r}c{c}" for r in range(2) for c, k in enumerate(("amr_ng_tray", "amr_repair_tray", "product_tray", "product_tray"))]
KEY += [f"amr_tray_mount_r{r}c{c}" for r in range(2) for c in range(4)]
GONE = ["stretcher", "hold_tray", "table_assy", "tripler_jig", "ng_tray", "repair_buffer", "table_sort", "tripler_kit_tray",
        "amr_tray_fixture"]
# v5 STEP 과 달라도 되는 것: v5 는 패널을 AOI 자리에 놓은 그림이고, cad 는 생기는 자리(레일 시작)에 놓는다
DIFFERENT_ON_PURPOSE = {"panel_at_aoi": "panel_at_spawn"}


def tree(path, depth=3):
    doc = load(str(path))
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    free = TDF_LabelSequence()
    st.GetFreeShapes(free)
    out = []
    walk(st, ct, free.Value(1), TopLoc_Location(), 0, [], out, depth)
    return out


def clean(name):
    return name.split(":")[0]


def main():
    ref, new = tree(A / "smt_cell_layout_v5.step"), tree(A / "smt_cell_layout.step")
    # CadQuery 가 쓴 STEP 은 인스턴스 이름이 번호이고 제품 이름에 배치 이름이 있다. 받은 v5 STEP 은 인스턴스 이름에 있다
    def key(o):
        inst = clean(o["inst"])
        return clean(o["prod"]) if inst.isdigit() or not inst else inst

    top_ref = {key(o): o for o in ref if o["depth"] == 1}
    top_new = {key(o): o for o in new if o["depth"] == 1}
    results = []

    def check(ok, text):
        results.append(ok)
        print(("[PASS] " if ok else "[FAIL] ") + text)

    worst = 0.0
    for k in KEY:
        if k not in top_ref or k not in top_new:
            check(False, f"{k}: 없음 (v5 {k in top_ref}, cad {k in top_new})")
            continue
        diff = max(abs(a - b) for a, b in zip(top_ref[k]["bbox"], top_new[k]["bbox"]))
        worst = max(worst, diff)
        if diff > TOL:
            check(False, f"{k}: 범위가 {diff:.3f} mm 다르다  v5 {top_ref[k]['bbox']}  cad {top_new[k]['bbox']}")
    check(worst <= TOL, f"좌표 표의 물체 {len(KEY)} 개: v5 와 가장 큰 차이 {worst:.4f} mm (기준 {TOL})")
    others, worst_other = [k for k in top_ref if k in top_new and k not in KEY], 0.0
    for k in others:
        diff = max(abs(a - b) for a, b in zip(top_ref[k]["bbox"], top_new[k]["bbox"]))
        worst_other = max(worst_other, diff)
        if diff > TOL:
            check(False, f"{k}: 범위가 {diff:.3f} mm 다르다  v5 {top_ref[k]['bbox']}  cad {top_new[k]['bbox']}")
    check(worst_other <= TOL, f"그 밖의 물체 {len(others)} 개 (라인, 로봇 받침대, 스크랩함, 검사 박스 ...): 가장 큰 차이 {worst_other:.4f} mm")
    only_ref = sorted(set(top_ref) - set(top_new) - set(DIFFERENT_ON_PURPOSE))
    only_new = sorted(set(top_new) - set(top_ref) - set(DIFFERENT_ON_PURPOSE.values()))
    check(not only_ref and not only_new, f"최상위 물체 목록이 같다: v5 {len(top_ref)} 개, cad {len(top_new)} 개"
          + (f" (v5 에만 {only_ref}, cad 에만 {only_new})" if only_ref or only_new else " (패널 놓인 자리만 다르다: v5 AOI, cad 레일 시작)"))
    names = {clean(o["inst"]) for o in new} | {clean(o["prod"]) for o in new}
    left = [g for g in GONE if g in names]                       # amr_ng_tray_* 는 이름이 달라 걸리지 않는다
    check(not left, f"없앤 것이 cad 배치에 없다: {GONE}" + (f" -> 남아 있음 {left}" if left else ""))
    print(f"\n결과: {sum(results)}/{len(results)} PASS")
    return all(results)


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
