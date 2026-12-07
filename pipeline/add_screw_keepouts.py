"""Keepout areas around the screw holes of the board (mounting holes, heatsink screws).

usage: add_screw_keepouts.py BOARD OUT_BOARD --holes screw_holes.json
       prints one line of counts only (the hole list with its coordinates belongs to the private data repository).

Why (12-07): the planes of the inner layer kept 0.25 mm from the wall of a screw hole (the default of the filler), tracks ran 0.4 mm from it, and a pour
of the 310 V bus ended 1 mm from where the washer of a heatsink screw sits. A screw is a piece of metal that touches the board over the whole area of its
head or washer and that may be earthed or be touched: copper of every layer has to stay away from it by the safety distance to earth, and the thread must
not meet copper in the hole wall.

screw_holes.json: {"holes": [{"name": "H1", "x": .., "y": .., "radius_mm": 6.0, "clip": {"x_max": ..}, "why": ".."}, ...]}: radius = half the head / washer + the
distance to keep; "clip" (optional) ends the area at a line, for a strip that is left open on purpose.
Every hole gets a rule area on all copper layers: no tracks, no vias, no pour copper (pads are allowed: the hole itself is one). The filler of KiCad cuts
the pours and planes, the DRC reports a track or via in it, and the routers of this pipeline read rule areas as fixed obstacles. Areas this script wrote
before (name "screw_keepout_...") are replaced.
"""
import sys, re, json, math, uuid

args = sys.argv[1:]
def option(name, default=None): return args[args.index(name) + 1] if name in args else default
board_path, out_path = args[0], args[1]; holes = json.load(open(option('--holes'), encoding='utf-8'))['holes']
text = open(board_path, encoding='utf-8').read()


def block_end(start):
    depth = 0; quoted = False; i = start
    while i < len(text):
        c = text[i]
        if quoted:
            if c == '\\': i += 1
            elif c == '"': quoted = False
        elif c == '"': quoted = True
        elif c == '(': depth += 1
        elif c == ')':
            depth -= 1
            if depth == 0: return i + 1
        i += 1
    raise SystemExit('unbalanced board file')


replaced = 0
while True:
    found = None
    for match in re.finditer(r'\n\t\(zone[ \n]', text):
        end = block_end(match.start() + 2)
        if '(name "screw_keepout_' in text[match.start():end]: found = (match.start(), end); break
    if not found: break
    text = text[:found[0]] + text[found[1]:]; replaced += 1

blocks = []; clipped = 0
for hole in holes:
    r = float(hole['radius_mm']); points = [(hole['x'] + r * math.cos(2 * math.pi * k / 48), hole['y'] + r * math.sin(2 * math.pi * k / 48)) for k in range(48)]
    if hole.get('clip'):   # {"x_min" / "x_max" / "y_min" / "y_max": value}: the area ends at this line (a strip left open on purpose, said in "why")
        from shapely.geometry import Polygon, box
        c = hole['clip']; cut = Polygon(points).intersection(box(c.get('x_min', -1e9), c.get('y_min', -1e9), c.get('x_max', 1e9), c.get('y_max', 1e9)))
        points = list(cut.exterior.coords)[:-1]; clipped += 1
    rows = ['\t\t\t\t' + ' '.join('(xy %.4f %.4f)' % p for p in points[k:k + 6]) for k in range(0, len(points), 6)]
    blocks.append('\t(zone\n\t\t(layers "F.Cu" "B.Cu" "In1.Cu" "In2.Cu")\n\t\t(uuid "%s")\n\t\t(name "screw_keepout_%s")\n\t\t(hatch edge 0.5)\n\t\t(connect_pads\n\t\t\t(clearance 0)\n\t\t)\n'
                  '\t\t(min_thickness 0.25)\n\t\t(keepout\n\t\t\t(tracks not_allowed)\n\t\t\t(vias not_allowed)\n\t\t\t(pads allowed)\n\t\t\t(copperpour not_allowed)\n\t\t\t(footprints allowed)\n\t\t)\n'
                  '\t\t(placement\n\t\t\t(enabled no)\n\t\t\t(sheetname "")\n\t\t)\n\t\t(fill\n\t\t\t(thermal_gap 0.5)\n\t\t\t(thermal_bridge_width 0.5)\n\t\t\t(island_removal_mode 0)\n\t\t)\n'
                  '\t\t(polygon\n\t\t\t(pts\n%s\n\t\t\t)\n\t\t)\n\t)\n' % (uuid.uuid4(), hole['name'], '\n'.join(rows)))
close = text.rstrip().rfind(')')
text = text[:close].rstrip('\n') + '\n' + ''.join(blocks) + ')\n'
open(out_path, 'w', encoding='utf-8').write(text)
print('screw keepouts: holes %d; areas written %d (clipped at a line %d); areas of an earlier run replaced %d; smallest radius %.1f mm, largest %.1f mm'
      % (len(holes), len(blocks), clipped, replaced, min(float(h['radius_mm']) for h in holes), max(float(h['radius_mm']) for h in holes)))
