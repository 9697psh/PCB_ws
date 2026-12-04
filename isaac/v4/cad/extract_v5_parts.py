"""[미니 SMT 백엔드] v5 배치 STEP 에서 사람이 만든 형상을 떼어 assets/SMT_asset/edited/ 에 둔다

    ../../../.venv_cad/bin/python extract_v5_parts.py

떼는 것 (원점은 make_smt_steps.py 가 기대하는 자리로 옮긴다):
    amr_tray.step      AMR 위 트레이 블록 (포켓 8). Fusion 으로 만든 형상이라 다시 만들지 않는다. 원점 = 블록 바닥 한가운데
출력: 떼어 낸 파일 이름, 크기(mm), 놓여 있던 자리
"""
import sys
from pathlib import Path

CAD_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(CAD_DIR / "v5_tools"))
from dump_tree import TDF_LabelSequence, TopLoc_Location, XCAFDoc_DocumentTool, bbox, load, name  # noqa: E402
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform  # noqa: E402
from OCP.gp import gp_Trsf, gp_Vec  # noqa: E402
from OCP.IFSelect import IFSelect_RetDone  # noqa: E402
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer  # noqa: E402
from OCP.TDF import TDF_Label  # noqa: E402

SRC = CAD_DIR.parent / "assets" / "SMT_asset" / "smt_cell_layout_v5.step"
OUT = CAD_DIR.parent / "assets" / "SMT_asset" / "edited"
# 이름: (v5 최상위 인스턴스 이름, 원점을 어디에 둘지)
PARTS = {"amr_tray": ("amr_tray", "bottom_center")}


def main():
    doc = load(str(SRC))
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    free = TDF_LabelSequence()
    st.GetFreeShapes(free)
    comps = TDF_LabelSequence()
    st.GetComponents_s(free.Value(1), comps)
    by_name = {name(comps.Value(i)): comps.Value(i) for i in range(1, comps.Length() + 1)}
    OUT.mkdir(parents=True, exist_ok=True)
    for out_name, (inst, origin) in PARTS.items():
        lab = by_name[inst]
        ref = TDF_Label()
        st.GetReferredShape_s(lab, ref)
        shape = st.GetShape_s(ref).Moved(st.GetLocation_s(lab))
        b = bbox(shape)
        ox, oy = (b[0] + b[3]) / 2, (b[1] + b[4]) / 2
        oz = b[2] if origin == "bottom_center" else b[5]
        t = gp_Trsf()
        t.SetTranslation(gp_Vec(-ox, -oy, -oz))
        local = BRepBuilderAPI_Transform(shape, t, True).Shape()
        w = STEPControl_Writer()
        w.Transfer(local, STEPControl_AsIs)
        assert w.Write(str(OUT / f"{out_name}.step")) == IFSelect_RetDone
        lb = bbox(local)
        print(f"{out_name}.step: 크기 {lb[3] - lb[0]:.1f} x {lb[4] - lb[1]:.1f} x {lb[5] - lb[2]:.1f} mm, "
              f"v5 에서의 원점 자리 ({ox:.2f}, {oy:.2f}, {oz:.2f})")


if __name__ == "__main__":
    main()
