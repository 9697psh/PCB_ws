import sys, json
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorType
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.Quantity import Quantity_Color
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.TopLoc import TopLoc_Location
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.IFSelect import IFSelect_RetDone

def load(path):
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    r = STEPCAFControl_Reader(); r.SetNameMode(True); r.SetColorMode(True)
    assert r.ReadFile(path) == IFSelect_RetDone
    r.Transfer(doc)
    return doc

def name(lab):
    n = TDataStd_Name()
    if lab.FindAttribute(TDataStd_Name.GetID_s(), n):
        return n.Get().ToExtString()
    return ""

def color(ct, st, lab):
    from OCP.TopAbs import TopAbs_FACE
    c = Quantity_Color()
    sh = st.GetShape_s(lab)
    cands=[sh]
    e = TopExp_Explorer(sh, TopAbs_SOLID)
    if e.More(): cands.append(e.Current())
    e = TopExp_Explorer(sh, TopAbs_FACE)
    if e.More(): cands.append(e.Current())
    for x in cands:
        for t in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
            if ct.GetColor(x, t, c): return (round(c.Red(),3), round(c.Green(),3), round(c.Blue(),3))
    return None

def bbox(shape):
    b = Bnd_Box(); BRepBndLib.AddOptimal_s(shape, b, False, False)
    if b.IsVoid(): return None
    x0,y0,z0,x1,y1,z1 = b.Get()
    return [round(v,2) for v in (x0,y0,z0,x1,y1,z1)]

def nsolids(shape):
    e = TopExp_Explorer(shape, TopAbs_SOLID); n=0
    while e.More(): n+=1; e.Next()
    return n

def walk(st, ct, lab, loc, depth, path, out, maxdepth):
    ref = TDF_Label()
    inst = name(lab)
    if st.IsReference_s(lab):
        st.GetReferredShape_s(lab, ref)
        l2 = loc.Multiplied(st.GetLocation_s(lab))
    else:
        ref = lab; l2 = loc
    pname = name(ref)
    shape = st.GetShape_s(ref).Moved(l2)
    comps = TDF_LabelSequence(); st.GetComponents_s(ref, comps)
    col = color(ct, st, ref) if comps.Length()==0 else None
    t = l2.Transformation().TranslationPart()
    p = path + [inst or pname]
    out.append(dict(depth=depth, inst=inst, prod=pname, path="/".join(p), n=comps.Length(), solids=nsolids(shape) if comps.Length()==0 else None,
                    bbox=bbox(shape), color=col, t=[round(t.X(),2),round(t.Y(),2),round(t.Z(),2)]))
    if depth < maxdepth:
        for i in range(1, comps.Length()+1):
            walk(st, ct, comps.Value(i), l2, depth+1, p, out, maxdepth)

if __name__ == "__main__":
    doc = load(sys.argv[1]); maxdepth = int(sys.argv[2]) if len(sys.argv)>2 else 99
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()); ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    free = TDF_LabelSequence(); st.GetFreeShapes(free)
    out=[]
    for i in range(1, free.Length()+1):
        walk(st, ct, free.Value(i), TopLoc_Location(), 0, [], out, maxdepth)
    json.dump(out, open(sys.argv[3] if len(sys.argv)>3 else "tree.json","w"), ensure_ascii=False, indent=0)
    for o in out:
        if o["depth"]<=1: print("  "*o["depth"], o["inst"], "|", o["prod"], "| n=",o["n"], o["solids"], o["bbox"], o["color"])
