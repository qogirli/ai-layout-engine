"""Independent check of a placed board against rules/placement_constraints.json and the side rules (KiCad 10 python).
Reads the REAL pad positions from the KiCad board (not the solver's own numbers) and lists every violation.
usage: <KiCad python> verify_placement.py board.kicad_pcb [report.md]
Checks:
  1. every pin pair: Manhattan distance between pad centres <= max_mm + inset(a) + inset(b)
     (inset = pad centre to the nearest edge of its own courtyard, minus 0.4 mm, same rule as the placer)
  2. connector groups: all members within 2.5 mm of one common board edge (courtyard), long axis parallel to it,
     same orientation inside a group, centre pitch >= min_pitch_mm along the edge; single-edge connectors likewise
  3. LED / TP / SW / KEY / BUZ on the top side
  4. bottom side: SMD only, no pad on a mains / bus net (voltage 340 in voltage_map_full.json)"""
import sys, os, json
import pcbnew

board_path = sys.argv[1]
report_path = sys.argv[2] if len(sys.argv) > 2 else None
here = os.path.dirname(os.path.abspath(__file__))
constraints = json.load(open(os.path.join(here, '../rules/placement_constraints.json'), encoding='utf-8'))
voltage = json.load(open(os.path.join(here, 'voltage_map_full.json'), encoding='utf-8'))
board = pcbnew.LoadBoard(board_path)
footprints = {fp.GetReference(): fp for fp in board.Footprints()}
mm = pcbnew.ToMM

def courtyard_box(fp):
    layer = pcbnew.B_CrtYd if fp.IsFlipped() else pcbnew.F_CrtYd
    box = None
    for item in fp.GraphicalItems():
        if item.GetLayer() == layer:
            b = item.GetBoundingBox()
            if box is None: box = b
            else: box.Merge(b)
    if box is None: box = fp.GetBoundingBox(False, False)
    return mm(box.GetLeft()), mm(box.GetTop()), mm(box.GetRight()), mm(box.GetBottom())

def pad(ref, number):
    fp = footprints[ref]
    for p in fp.Pads():
        if p.GetNumber() == number: return p
    raise KeyError(f'{ref}.{number}')

def inset(ref, number):
    x0, y0, x1, y1 = courtyard_box(footprints[ref])
    position = pad(ref, number).GetPosition(); x, y = mm(position.x), mm(position.y)
    return max(0.0, min(x - x0, x1 - x, y - y0, y1 - y) - 0.4)

lines, problems = [], 0
lines.append(f'# Placement check: {os.path.basename(board_path)}\n')
# 1. pairs
pair_rows, broken = [], []
for p in constraints['pairs']:
    ra, na = p['a'].split('.'); rb, nb = p['b'].split('.')
    pa, pb = pad(ra, na).GetPosition(), pad(rb, nb).GetPosition()
    distance = abs(mm(pa.x - pb.x)) + abs(mm(pa.y - pb.y))
    limit = p['max_mm'] + inset(ra, na) + inset(rb, nb)
    pair_rows.append((p['a'], p['b'], distance, limit))
    if distance > limit + 0.05: broken.append((p['a'], p['b'], distance, limit, p['why']))
lines.append(f'## 1. Pin pairs: {len(pair_rows)} checked, {len(broken)} over the limit\n')
if broken:
    lines.append('| pad A | pad B | distance mm | limit mm | why |\n|---|---|---|---|---|')
    for a, b, d, l, why in sorted(broken, key=lambda r: r[2] - r[3], reverse=True):
        lines.append(f'| {a} | {b} | {d:.1f} | {l:.1f} | {why} |')
problems += len(broken)
# 2. edges
edge = board.GetBoardEdgesBoundingBox()
bx0, by0, bx1, by1 = mm(edge.GetLeft()), mm(edge.GetTop()), mm(edge.GetRight()), mm(edge.GetBottom())
def edges_touched(ref):
    x0, y0, x1, y1 = courtyard_box(footprints[ref]); out = []
    if x0 - bx0 <= 2.5: out.append('left')
    if bx1 - x1 <= 2.5: out.append('right')
    if y0 - by0 <= 2.5: out.append('top')
    if by1 - y1 <= 2.5: out.append('bottom')
    return out
def long_axis_parallel(ref, side):
    x0, y0, x1, y1 = courtyard_box(footprints[ref]); horizontal = (x1 - x0) >= (y1 - y0)
    return horizontal if side in ('top', 'bottom') else not horizontal
edge_lines = []
groups = constraints['groups'] + [dict(name=r, refs=[r], min_pitch_mm=0.0, same_rotation=False) for r in constraints['single_edge']]
for g in groups:
    common = set.intersection(*[set(edges_touched(r)) for r in g['refs']])
    issues = []
    if not common: issues.append('no common board edge: ' + ', '.join(f"{r}={'/'.join(edges_touched(r)) or 'none'}" for r in g['refs']))
    else:
        side = sorted(common)[0]
        for r in g['refs']:
            if not long_axis_parallel(r, side): issues.append(f'{r} long axis not parallel to the {side} edge')
        if g.get('same_rotation'):
            rotations = {r: footprints[r].GetOrientationDegrees() % 360 for r in g['refs']}
            if len(set(round(v) for v in rotations.values())) > 1: issues.append('rotations differ: ' + str(rotations))
        if g.get('min_pitch_mm'):
            centres = sorted((((courtyard_box(footprints[r])[0] + courtyard_box(footprints[r])[2]) / 2) if side in ('top', 'bottom')
                              else ((courtyard_box(footprints[r])[1] + courtyard_box(footprints[r])[3]) / 2), r) for r in g['refs'])
            for (c1, r1), (c2, r2) in zip(centres, centres[1:]):
                if c2 - c1 < g['min_pitch_mm'] - 0.05: issues.append(f'{r1}-{r2} pitch {c2 - c1:.1f} < {g["min_pitch_mm"]}')
    edge_lines.append(f"- {g['name']} ({' '.join(g['refs'])}): " + ('OK' if not issues else '; '.join(issues)))
    problems += len(issues)
lines.append('\n## 2. Connector edges and groups\n'); lines += edge_lines
# 3. / 4. sides
side_issues = []
for ref, fp in footprints.items():
    bottom = fp.IsFlipped()
    if bottom and ref.startswith(('LED', 'TP', 'SW', 'KEY', 'BUZ')): side_issues.append(f'{ref} must be on the top side')
    if bottom:
        if any(p.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH) for p in fp.Pads()): side_issues.append(f'{ref} through-hole part on the bottom')
        if any(voltage.get(p.GetNetname(), 0) == 340 for p in fp.Pads()): side_issues.append(f'{ref} touches a mains / bus net on the bottom')
lines.append(f'\n## 3-4. Side rules: {len(side_issues)} issues, bottom parts {sum(1 for f in footprints.values() if f.IsFlipped())}\n')
lines += [f'- {s}' for s in side_issues]
problems += len(side_issues)
lines.append(f'\n**Total problems: {problems}**')
text = '\n'.join(lines) + '\n'
if report_path: open(report_path, 'w', encoding='utf-8').write(text)
print(text if len(text) < 6000 else text[:6000] + '\n...')
