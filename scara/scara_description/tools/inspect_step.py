import FreeCAD, Part, Import
doc = FreeCAD.newDocument("gx4")
Import.insert("/home/rokey/scara_description/work/gx4.stp", doc.Name)
for o in doc.Objects:
    s = getattr(o, "Shape", None)
    gp = o.getGlobalPlacement() if hasattr(o, "getGlobalPlacement") else None
    line = f"{o.Name:22s} {o.Label:18s} {o.TypeId:20s}"
    if s is not None and not s.isNull():
        bb = s.BoundBox
        g = Part.getShape(o, transform=False).copy(); g.Placement = gp.multiply(g.Placement)
        gb = g.BoundBox
        line += f" sol={len(s.Solids):3d} faces={len(s.Faces):5d} vol={sum(abs(x.Volume) for x in s.Solids):12.0f}"
        line += f" gbb=X[{gb.XMin:.0f},{gb.XMax:.0f}] Y[{gb.YMin:.0f},{gb.YMax:.0f}] Z[{gb.ZMin:.0f},{gb.ZMax:.0f}]"
        line += f" pl={o.Placement.Base} gpl={gp.Base}"
    line += f" parents={[p.Name for p in o.InList]}"
    print(line)
