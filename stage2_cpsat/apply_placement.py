"""Apply a CP-SAT placement JSON to a KiCad board (KiCad 10 python).
For every part: put it on the requested side (F/B), set the absolute orientation,
then move it so the centre of its courtyard bbox lands on (cx, cy).
usage: <KiCad python> apply_placement.py in.kicad_pcb placement.json out.kicad_pcb"""
import sys, json, pcbnew
src, pj, dst = sys.argv[1:4]
P = json.load(open(pj))['parts']
b = pcbnew.LoadBoard(src)
def crtyd_bbox(fp):
    lay = pcbnew.B_CrtYd if fp.IsFlipped() else pcbnew.F_CrtYd
    bb = None
    for g in fp.GraphicalItems():
        if g.GetLayer() == lay:
            gb = g.GetBoundingBox()
            if bb is None: bb = gb
            else: bb.Merge(gb)
    return bb if bb is not None else fp.GetBoundingBox(False, False)
def flip(fp):
    try:
        fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
    except Exception:
        fp.Flip(fp.GetPosition(), False)
n = missing = 0
for fp in list(b.Footprints()):
    ref = fp.GetReference()
    if ref not in P:
        if ref not in ('H1', 'H2', 'H3', 'H4'): missing += 1; print('not in placement:', ref)
        continue
    p = P[ref]
    want_bottom = p.get('side', 'F') == 'B'
    if fp.IsFlipped() != want_bottom: flip(fp)
    fp.SetOrientationDegrees(float(p['rot']))
    bb = crtyd_bbox(fp); c = bb.GetCenter()
    fp.Move(pcbnew.VECTOR2I(pcbnew.FromMM(p['cx']) - c.x, pcbnew.FromMM(p['cy']) - c.y))
    n += 1
pcbnew.SaveBoard(dst, b)
print(f'applied {n} parts, {missing} missing, bottom = {sum(1 for v in P.values() if v.get("side") == "B")}')
