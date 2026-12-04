import sys
from pxr import Usd, UsdGeom, UsdPhysics
for f in sys.argv[1:]:
    st = Usd.Stage.Open(f)
    dp = st.GetDefaultPrim()
    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    r = bc.ComputeWorldBound(dp).ComputeAlignedRange()
    mn, mx = r.GetMin(), r.GetMax()
    print(f"\n{f.split('/')[-1]} dp={dp.GetPath()} mpu={UsdGeom.GetStageMetersPerUnit(st)} up={UsdGeom.GetStageUpAxis(st)}")
    print(f"  size={[round(mx[i]-mn[i],4) for i in range(3)]} min={[round(v,4) for v in mn]} max={[round(v,4) for v in mx]}")
    for p in st.Traverse():
        s = p.GetAppliedSchemas()
        if s or p.GetTypeName() in ("Mesh",) and p.GetPath().pathElementCount < 4:
            print("   ", p.GetPath(), p.GetTypeName(), s)
