"""Give every footprint a real size for kicad-tools.

The Altium import has no F.CrtYd artwork, and `kct optimize-placement` sizes a
part only from its pad extents (cli/optimize_placement_cmd.py
_footprint_size_from_pads), so big bodies (electrolytics, heatsinks, transformers,
relays) would overlap. For each footprint (except H1..H4) this script:
  1. adds an F.CrtYd rectangle = footprint graphics bbox (pads + silk/fab, no text) + margin,
  2. adds a no-copper aperture pad named BODY (F.Fab only, same rectangle) so the
     optimizer's pad-bbox model sees the true body size.
strip_bodies.py removes the BODY pads again after placement. The F.CrtYd stays.
usage: python add_bodies.py in.kicad_pcb out.kicad_pcb
"""
import sys, pcbnew
MARGIN_MM = 0.25
src, dst = sys.argv[1], sys.argv[2]
b = pcbnew.LoadBoard(src)
fps = [f for f in b.Footprints()]
n = 0
for fp in fps:
    ref = fp.GetReference()
    if ref in ("H1", "H2", "H3", "H4") or any(p.GetNumber() == "BODY" for p in fp.Pads()):
        continue
    bb = fp.GetBoundingBox(False, False)  # no text
    m = pcbnew.FromMM(MARGIN_MM)
    x0, y0, x1, y1 = bb.GetX() - m, bb.GetY() - m, bb.GetRight() + m, bb.GetBottom() + m
    layer = pcbnew.F_CrtYd if not fp.IsFlipped() else pcbnew.B_CrtYd
    has_crtyd = any(g.GetLayer() == layer for g in fp.GraphicalItems())
    if not has_crtyd:
        r = pcbnew.PCB_SHAPE(fp)
        r.SetShape(pcbnew.SHAPE_T_RECT)
        r.SetStart(pcbnew.VECTOR2I(x0, y0)); r.SetEnd(pcbnew.VECTOR2I(x1, y1))
        r.SetLayer(layer); r.SetWidth(pcbnew.FromMM(0.05))
        fp.Add(r)
    body = pcbnew.PAD(fp)
    body.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
    body.SetShape(pcbnew.PAD_SHAPE_RECT)
    body.SetSize(pcbnew.VECTOR2I(x1 - x0, y1 - y0))
    ls = pcbnew.LSET(); ls.AddLayer(pcbnew.F_Fab if not fp.IsFlipped() else pcbnew.B_Fab)
    body.SetLayerSet(ls)
    body.SetNumber("BODY")
    fp.Add(body)
    body.SetPosition(pcbnew.VECTOR2I((x0 + x1) // 2, (y0 + y1) // 2))
    n += 1
pcbnew.SaveBoard(dst, b)
print(f"bodies added: {n} of {len(fps)} footprints")
