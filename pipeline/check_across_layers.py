"""Two checks that the design-rule check of KiCad does not make, because it compares copper of the SAME layer only (12-07: a reviewer found both by eye).

usage: check_across_layers.py BOARD [--holes screw_holes.json] [--trunks power_trunks.json] [--report OUT.json]      (run from the data repository root)

1. Isolation across the layers. Two nets whose class pair asks an isolation distance (ISOLATION of the completion router, 5 mm or more) must keep it in plan
   view on EVERY layer: a track on the inner layer under a plane of the other side is as wrong as one beside it. Between copper of different layers the
   router accepts ACROSS_SLACK less; this check uses the same numbers, so its result is the router's own rule read back from the finished board. Pads are
   counted apart from tracks, vias and pours: a pad that is too close is a matter of the placement.
2. Copper round the screw holes (screw_holes.json, the file of add_screw_keepouts.py): no track, via or pour of any layer inside the keep-out of a hole
   (the circle, cut at its "clip" line where one is given). Pads are listed apart.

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

report_path = option('--report')
if report_path:
    json.dump({'isolation_distance': ISOLATION, 'slack_between_layers': SLACK, 'isolation_too_close': isolation, 'holes': holes_report}, open(report_path, 'w', encoding='utf-8'),
              indent=1, ensure_ascii=False)
print('across layers: isolation pairs too close %d (tracks, vias or pours %d, of them on another layer %d; pad against pad %d); screw holes %d: tracks, vias or pours '
      'in a keep-out %d, pads in a keep-out %d' % (len(isolation), len(routed), sum(1 for r in routed if not r['same_layer']), len(isolation) - len(routed), len(holes_report),
                                               in_keepout, pads_in_keepout))
