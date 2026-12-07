"""whats_here.py BOARD X0 Y0 X1 Y1 [--layer L] [--min-len 1.0] : copper items in the box (pads, vias, tracks merged per net+layer+width, zone outlines), with net and class"""
import sys, os, json
board = sys.argv[1]; X0, Y0, X1, Y1 = map(float, sys.argv[2:6]); router = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'pipeline', 'rescue_router.py')
only = sys.argv[sys.argv.index('--layer') + 1] if '--layer' in sys.argv else None
source = open(router, encoding='utf-8').read().split('\nrebuild_tree()\nreport = {')[0]
saved = sys.argv[:]; sys.argv = [router, board, os.devnull, '--trunks', 'rules/power_trunks.json']; env = {'__name__': 'load', '__file__': router}
import io, contextlib
with contextlib.redirect_stdout(io.StringIO()): exec(compile(source, router, 'exec'), env)
sys.argv = saved
from shapely.geometry import box as Box
window = Box(X0, Y0, X1, Y1); cls = env['class_of']; rows = []
for it in env['items']:
    if not it.alive or not it.geom.intersects(window): continue
    if only and only not in it.layers and not it.through: continue
    b = it.geom.bounds; where = '%.2f..%.2f, %.2f..%.2f' % (b[0], b[2], b[1], b[3])
    if it.kind == 'pad': rows.append(('pad', it.ref, 'through' if it.through else it.layers[0], it.net, cls(it.net) if it.net else '-', where))
    elif it.kind == 'via': c = it.geom.centroid; rows.append(('via', '%.2f,%.2f d%.2f' % (c.x, c.y, b[2] - b[0]), 'locked' if it.locked else '', it.net, cls(it.net), ''))
    elif it.kind == 'track':
        if it.geom.intersection(window).area < 0.01: continue   # 12-07: 0.3 hid the thin joints of the router (0.15 mm wide, 1 mm long)
        e = it.ends; rows.append(('track', '%s w%.2f' % (it.layers[0], it.width), '(%.2f,%.2f)-(%.2f,%.2f)' % (e[0][0], e[0][1], e[1][0], e[1][1]) if e else where, it.net, cls(it.net), ''))
    elif it.kind in ('zone', 'keepout'): rows.append((it.kind, it.layers[0] if len(it.layers) == 1 else '/'.join(l[:3] for l in it.layers), '', it.net, cls(it.net) if it.net else '-', where))
for r in sorted(rows, key=lambda r: (r[0], r[3], r[1])): print(' | '.join(str(x) for x in r if x != ''))
