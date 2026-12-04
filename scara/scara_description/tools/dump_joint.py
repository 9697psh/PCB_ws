import sys
from pxr import Usd
st = Usd.Stage.Open(sys.argv[1])
for n in sys.argv[2:]:
    p = st.GetPrimAtPath(f"/gx4_scara/joints/{n}")
    print("==", n, p.GetAppliedSchemas())
    for a in p.GetAttributes():
        if a.HasValue(): print("  ", a.GetName(), a.Get())
    for r in p.GetRelationships(): print("  rel", r.GetName(), r.GetTargets())
p = st.GetPrimAtPath("/gx4_scara")
print("root schemas", p.GetAppliedSchemas())
for a in p.GetAttributes():
    if a.HasValue() and "physx" in a.GetName().lower(): print("  ", a.GetName(), a.Get())
