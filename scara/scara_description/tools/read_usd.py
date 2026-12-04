import sys
from pxr import Usd, UsdPhysics, Sdf
st = Usd.Stage.Open(sys.argv[1])
print("defaultPrim", st.GetDefaultPrim().GetPath(), "metersPerUnit", st.GetMetadata("metersPerUnit"))
print("layers:", [l.identifier.split('/')[-1] for l in st.GetLayerStack()])
for p in st.Traverse():
    if p.IsA(UsdPhysics.Joint):
        line = f"{p.GetPath()} {p.GetTypeName()}"
        for a in ("physics:lowerLimit", "physics:upperLimit", "physics:axis"):
            at = p.GetAttribute(a)
            if at and at.HasValue(): line += f" {a.split(':')[1]}={at.Get()}"
        for k in ("angular", "linear"):
            d = UsdPhysics.DriveAPI.Get(p, k)
            if p.HasAPI(UsdPhysics.DriveAPI, k):
                line += f" | drive[{k}] k={d.GetStiffnessAttr().Get()} c={d.GetDampingAttr().Get()} maxF={d.GetMaxForceAttr().Get()} tgt={d.GetTargetPositionAttr().Get()}"
        print(line)
        stack = [s.layer.identifier.split('/')[-1] for s in p.GetPrimStack()]
        print("    정의된 레이어:", stack)
