"""Checks that the design-rule check of KiCad does not make (12-07: reviewers found all four by eye).

usage: check_across_layers.py BOARD [--holes screw_holes.json] [--trunks power_trunks.json] [--report OUT.json]      (run from the data repository root)

1. Isolation across the layers. Two nets whose class pair asks an isolation distance (ISOLATION of the completion router, 5 mm or more) must keep it in plan
   view on EVERY layer: a track on the inner layer under a plane of the other side is as wrong as one beside it. Between copper of different layers the
   router accepts ACROSS_SLACK less; this check uses the same numbers, so its result is the router's own rule read back from the finished board. Pads are
   counted apart from tracks, vias and pours: a pad that is too close is a matter of the placement.
2. Copper round the screw holes (screw_holes.json, the file of add_screw_keepouts.py): no track, via or pour of any layer inside the keep-out of a hole
   (the circle, cut at its "clip" line where one is given). Pads are listed apart.

3. Vias in SMD pads: a via whose hole lies in a surface-mount pad of its own net draws the solder away from the part. The routers set such vias where a
   pad is the only free place; a person sets the via beside the pad.
4. Tracks below the width of their class: the completion router may lay a joint thinner than the class asks when nothing else fits. Short necks at a
   pad are usual; long stretches are not. Counted: nets with more than THIN_LONG mm of such track.
5. Fingers of poured copper: a strip of a pour narrower than FINGER_WIDTH and longer than FINGER_LONG. They come from a pour outline with a slit (two
   outlines merged that did not quite touch) or from a pour squeezed between a keep-out and the board edge. A finger that joins two wide areas carries
   current at a density no rule allows (12-07: the simulation showed one as a peak several times the allowed value); one that ends blind is an
   etching risk.

Prints counts only. Places, nets and distances go to the report (a file of the data repository).
"""
import sys, os, json, math, io, contextlib

args = sys.argv[1:]
def option(name, default=None): return args[args.index(name) + 1] if name in args else default
board = args[0]; router = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'rescue_router.py')
source = open(router, encoding='utf-8').read().split('\nrebuild_tree()\nreport = {')[0]
saved = sys.argv[:]; sys.argv = [router, board, os.devnull, '--trunks', option('--trunks', 'rules/power_trunks.json')]; env = {'__name__': 'load', '__file__': router}
with contextlib.redirect_stdout(io.StringIO()): exec(compile(source, router, 'exec'), env)
sys.argv = saved
from shapely.geometry import Point, Polygon, box
from shapely.strtree import STRtree

COPPER = ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'); clearance_of, class_of = env['clearance_of'], env['class_of']; ISOLATION, SLACK = env['ISOLATION'], env['ACROSS_SLACK']
items = [it for it in env['items'] if it.alive and it.kind in ('pad', 'via', 'track', 'zone') and it.net]
tree = STRtree([it.geom for it in items]); largest = max([ISOLATION] + [v for v in env['pair_clearance'].values()])


def place(it): c = it.geom.representative_point(); return [round(c.x, 2), round(c.y, 2)]


# ---- 1. isolation across the layers
rows = {}
for i, it in enumerate(items):
    for j in tree.query(it.geom.buffer(largest + 0.1)):
        j = int(j)
        if j <= i: continue
        other = items[j]
        if other.net == it.net: continue
        need = clearance_of(it.net, other.net, False)
        if need < ISOLATION: continue
        same_layer = bool(set(it.layers) & set(other.layers)) or it.through or other.through
        distance = it.geom.distance(other.geom); limit = need if same_layer else need - SLACK
        if distance >= limit - 0.011: continue
        placed = it.kind == 'pad' and other.kind == 'pad'   # two pads: the placement
        key = (it.net, other.net, it.kind, other.kind, same_layer)
        if key not in rows or distance < rows[key]['distance']:
            rows[key] = {'net': it.net, 'class': class_of(it.net), 'kind': it.kind, 'layer': it.layers[0], 'other_net': other.net, 'other_class': class_of(other.net),
                         'other_kind': other.kind, 'other_layer': other.layers[0], 'same_layer': same_layer, 'distance': round(distance, 2), 'needed': round(limit, 2),
                         'at': place(it), 'pads_only': placed}
isolation = sorted(rows.values(), key=lambda r: r['distance'] - r['needed'])
routed = [r for r in isolation if not r['pads_only']]

# ---- 2. copper round the screw holes
holes_report = []; in_keepout = 0; pads_in_keepout = 0
holes_file = option('--holes')
if holes_file and os.path.exists(holes_file):
    for hole in json.load(open(holes_file, encoding='utf-8'))['holes']:
        r = float(hole['radius_mm']); area = Point(hole['x'], hole['y']).buffer(r, 64)
        if hole.get('clip'):
            c = hole['clip']; area = area.intersection(box(c.get('x_min', -1e9), c.get('y_min', -1e9), c.get('x_max', 1e9), c.get('y_max', 1e9)))
        inner = area.buffer(-0.03); centre = Point(hole['x'], hole['y']); nearest = {}; inside = []
        for j in tree.query(area.buffer(2.0)):
            it = items[int(j)]
            for layer in it.layers if not it.through else COPPER:
                if layer not in COPPER: continue
                d = round(it.geom.distance(centre), 2)
                if layer not in nearest or d < nearest[layer][0]: nearest[layer] = [d, it.net, it.kind]
            if it.geom.intersects(inner):
                inside.append({'net': it.net, 'kind': it.kind, 'layer': it.layers[0], 'from_centre': round(it.geom.distance(centre), 2)})
                if it.kind == 'pad': pads_in_keepout += 1
                else: in_keepout += 1
        holes_report.append({'name': hole['name'], 'radius': r, 'clip': hole.get('clip'), 'nearest_copper_from_centre': nearest, 'inside_keepout': inside})

# ---- 3. vias in SMD pads of their own net
class_via, class_width = env['class_via'], env['class_width']; vias_in_pads = []
for it in items:
    if it.kind != 'via': continue
    hole = Point(it.ends[0]).buffer((it.width or class_via.get(class_of(it.net), (0.6, 0.3))[1]) / 2, 12)
    for j in tree.query(hole):
        pad = items[int(j)]
        if pad.kind == 'pad' and not pad.through and pad.net == it.net and pad.geom.intersects(hole):
            vias_in_pads.append({'net': it.net, 'pad': pad.ref, 'layer': pad.layers[0], 'via_at': [round(it.ends[0][0], 2), round(it.ends[0][1], 2)]}); break

# ---- 4. tracks below the width of their class
THIN_LONG = 5.0; thin = {}
for it in items:
    if it.kind != 'track' or not it.width: continue
    asked = class_width.get(class_of(it.net), 0.25)
    if it.width < asked - 0.001:
        row = thin.setdefault(it.net, {'net': it.net, 'class': class_of(it.net), 'class_width': asked, 'narrowest': it.width, 'length_mm': 0.0})
        row['narrowest'] = min(row['narrowest'], it.width); row['length_mm'] = round(row['length_mm'] + math.dist(it.ends[0], it.ends[-1]), 2)
thin_rows = sorted(thin.values(), key=lambda r: -r['length_mm']); thin_long = [r for r in thin_rows if r['length_mm'] > THIN_LONG]

# ---- 5. fingers of poured copper
from shapely.ops import unary_union
FINGER_WIDTH, FINGER_LONG = 0.8, 2.0; fingers = []
for layer in COPPER:
    for net in sorted({it.net for it in items if it.kind == 'zone' and layer in it.layers}):
        pour = unary_union([it.geom for it in items if it.net == net and it.kind == 'zone' and layer in it.layers])
        copper = pour.union(unary_union([it.geom for it in items if it.net == net and it.kind != 'zone' and (layer in it.layers or it.through)]))
        thin_copper = copper.difference(copper.buffer(-FINGER_WIDTH / 2).buffer(FINGER_WIDTH / 2 + 0.02)).intersection(pour)
        for part in (thin_copper.geoms if hasattr(thin_copper, 'geoms') else [thin_copper]):
            if part.is_empty or part.area < 0.5: continue
            x0, y0, x1, y1 = part.bounds
            if max(x1 - x0, y1 - y0) >= FINGER_LONG:
                fingers.append({'net': net, 'layer': layer, 'area_mm2': round(part.area, 2), 'long_mm': round(max(x1 - x0, y1 - y0), 1), 'at': [round(part.centroid.x, 1), round(part.centroid.y, 1)]})
fingers.sort(key=lambda f: -f['area_mm2'])

report_path = option('--report')
if report_path:
    json.dump({'isolation_distance': ISOLATION, 'slack_between_layers': SLACK, 'isolation_too_close': isolation, 'holes': holes_report, 'vias_in_smd_pads': vias_in_pads,
               'tracks_below_class_width': thin_rows, 'pour_fingers': fingers}, open(report_path, 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
print('across layers: isolation pairs too close %d (tracks, vias or pours %d, of them on another layer %d; pad against pad %d); screw holes %d: tracks, vias or pours '
      'in a keep-out %d, pads in a keep-out %d; vias in SMD pads of their net %d; nets with more than %g mm of track below the class width %d (all such track %.0f mm); '
      'fingers of poured copper narrower than %g mm %d'
      % (len(isolation), len(routed), sum(1 for r in routed if not r['same_layer']), len(isolation) - len(routed), len(holes_report), in_keepout, pads_in_keepout,
         len(vias_in_pads), THIN_LONG, len(thin_long), sum(r['length_mm'] for r in thin_rows), FINGER_WIDTH, len(fingers)))
