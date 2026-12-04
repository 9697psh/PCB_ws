import sys
from pxr import Usd, UsdPhysics
st = Usd.Stage.Open(sys.argv[1])
for p in st.Traverse():
    s = p.GetAppliedSchemas()
    if any("Articulation" in x for x in s) or p.GetName() in ("root_joint", "world_fixed"):
        print(p.GetPath(), p.GetTypeName(), [x for x in s if "Artic" in x or "Physx" in x])
        for r in p.GetRelationships(): print("   ", r.GetName(), r.GetTargets())
        for a in ("physics:localPos0", "physics:localPos1"):
            at = p.GetAttribute(a)
            if at and at.HasValue(): print("   ", a, at.Get())
