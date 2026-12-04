import sys
from pxr import Usd, UsdGeom
st = Usd.Stage.Open(sys.argv[1]); xc = UsdGeom.XformCache()
for p in st.Traverse():
    if p.GetTypeName() == "Cube":
        m = xc.GetLocalToWorldTransform(p); s = UsdGeom.Cube(p).GetSizeAttr().Get()
        sc = [round(m.GetRow(i).GetLength() * s, 4) for i in range(3)]
        print(p.GetName(), "center", [round(v, 4) for v in m.ExtractTranslation()], "size", sc)
