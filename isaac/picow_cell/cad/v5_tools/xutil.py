import sys
sys.path.insert(0, __file__.rsplit('/',1)[0])
from dump_tree import *
from OCP.TopAbs import TopAbs_FACE
from OCP.TopoDS import TopoDS
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Plane, GeomAbs_Cylinder
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp

def find(st, lab, target, loc=None, acc=None):
    """return list of (label_of_component, referred_label, world_loc) whose instance name == target"""
    if acc is None: acc=[]
    if loc is None: loc=TopLoc_Location()
    ref = TDF_Label()
    if st.IsReference_s(lab):
        st.GetReferredShape_s(lab, ref); l2 = loc.Multiplied(st.GetLocation_s(lab))
    else:
        ref = lab; l2 = loc
    if name(lab)==target or name(ref)==target: acc.append((lab, ref, l2))
    comps = TDF_LabelSequence(); st.GetComponents_s(ref, comps)
    for i in range(1, comps.Length()+1): find(st, comps.Value(i), target, l2, acc)
    return acc

def faces_info(shape):
    out=[]
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        f = TopoDS.Face_s(e.Current()); s = BRepAdaptor_Surface(f)
        g = GProp_GProps(); BRepGProp.SurfaceProperties_s(f, g)
        bb = bbox(f)
        if s.GetType()==GeomAbs_Plane:
            ax = s.Plane().Axis().Direction()
            out.append(('plane',(round(ax.X(),3),round(ax.Y(),3),round(ax.Z(),3)), round(g.Mass(),1), bb))
        elif s.GetType()==GeomAbs_Cylinder:
            out.append(('cyl', round(s.Cylinder().Radius(),3), round(g.Mass(),1), bb))
        else: out.append(('other', None, round(g.Mass(),1), bb))
        e.Next()
    return out

def volume(shape):
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(shape, g); return g.Mass()
