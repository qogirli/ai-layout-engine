"""Move small Edge.Cuts cutouts (mounting holes etc.) out of the outline layer so
kicad-tools sees one closed board outline. Each removed contour becomes a locked
NPTH footprint H<n> (drill = contour diameter) plus a no-copper keepout pad so that
kicad-tools' pad-bbox model sees the 4 mm keepout."""
import sys, pcbnew
src, dst = sys.argv[1], sys.argv[2]
KEEPOUT_MM = 4.0
b = pcbnew.LoadBoard(src)
old_h = [f for f in b.Footprints() if f.GetReference() in ("H1", "H2", "H3", "H4") and len(f.Pads()) == 0]
edge = [d for d in b.Drawings() if d.GetLayer() == pcbnew.Edge_Cuts]
small = []
for d in edge:
    # hole contours are polygonised circles: many straight segments < 1 mm
    if d.GetShape() == pcbnew.SHAPE_T_SEGMENT and pcbnew.ToMM(d.GetLength()) < 1.0 and pcbnew.ToMM(d.GetLength()) > 0.01:
        small.append(d)
# cluster small segments into contours by bbox proximity
clusters = []
for d in small:
    c = d.GetBoundingBox().GetCenter()
    for cl in clusters:
        if abs(cl["c"].x - c.x) < pcbnew.FromMM(4) and abs(cl["c"].y - c.y) < pcbnew.FromMM(4):
            cl["items"].append(d); break
    else:
        clusters.append({"c": c, "items": [d]})
n = 0
for cl in clusters:
    bb = cl["items"][0].GetBoundingBox()
    for it in cl["items"][1:]:
        bb.Merge(it.GetBoundingBox())
    w = pcbnew.ToMM(bb.GetWidth()); h = pcbnew.ToMM(bb.GetHeight())
    ctr = bb.GetCenter()
    old_h.extend(cl["items"])  # removed at the end (Remove invalidates other proxies)
    n += 1
    dia = 2.94  # specified mounting drill; contour tessellation/line width affects bbox
    fp = pcbnew.FOOTPRINT(b)
    fp.SetReference(f"H{n}")
    fp.SetValue(f"NPTH_{dia}mm")
    fp.SetPosition(ctr)
    fp.SetAttributes(pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES | pcbnew.FP_BOARD_ONLY)
    hole = pcbnew.PAD(fp)
    hole.SetAttribute(pcbnew.PAD_ATTRIB_NPTH)
    hole.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
    hole.SetDrillSize(pcbnew.VECTOR2I(pcbnew.FromMM(dia), pcbnew.FromMM(dia)))
    hole.SetSize(pcbnew.VECTOR2I(pcbnew.FromMM(dia), pcbnew.FromMM(dia)))
    hole.SetLayerSet(pcbnew.LSET.AllCuMask())
    hole.SetNumber("")
    fp.Add(hole)
    keep = pcbnew.PAD(fp)  # aperture pad: no copper, only gives the optimizer the keepout size
    keep.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
    keep.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
    ks = pcbnew.FromMM(dia + 2 * KEEPOUT_MM)
    keep.SetSize(pcbnew.VECTOR2I(ks, ks))
    ls = pcbnew.LSET(); ls.AddLayer(pcbnew.F_Fab)
    keep.SetLayerSet(ls)
    keep.SetNumber("KEEPOUT")
    fp.Add(keep)
    fp.SetLocked(True)
    b.Add(fp)
    hole.SetPosition(ctr); keep.SetPosition(ctr)
    print(f"H{n} center_mm=({pcbnew.ToMM(ctr.x):.3f},{pcbnew.ToMM(ctr.y):.3f}) contour {w:.2f}x{h:.2f} drill {dia} segs {len(cl['items'])}")
for f in old_h:
    b.Remove(f)
pcbnew.SaveBoard(dst, b)
bb = b.GetBoardEdgesBoundingBox()
print("edge bbox mm", pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY()), pcbnew.ToMM(bb.GetWidth()), pcbnew.ToMM(bb.GetHeight()))

