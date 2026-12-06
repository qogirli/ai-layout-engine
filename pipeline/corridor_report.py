"""Why is a connection still open? For every open connection of a routed board: the way with the fewest blocked cells, and what blocks it.

usage: corridor_report.py BOARD OUT.txt --drc DRC.json [--pro BOARD.kicad_pro] [--matrix BOARD.clearance_matrix.json] [--trunks power_trunks.json]
       writes OUT.txt (nets, parts, places: for the private data repository) and prints one line of counts only.

The completion router gives up on a joint with "no path": between the two pieces of the net there is no way on which a track of the class width keeps every
clearance of the rule set. That says nothing about WHERE the way is shut and by WHAT, and without that the next step of the iteration is a guess (12-06: seven
branches of the high-voltage nets stayed open after their nets got a voltage class). This report lays a grid over the joint (the rule distances exactly as the
checker asks for them, the track at its class width, the layers the class may use), lets blocked cells through at a high price, and follows the cheapest way:
every stretch of it that runs through blocked cells is a "door" that is too narrow. For each door: where it is, how long, and the fixed things (pad / track /
pour / keepout of which net and class, and the distance its rule asks for) that shut it. A door between two pads is a matter of the placement or of the rule
between those two classes; a door at a track is a matter of the routing order."""
import sys, os, heapq, math, collections

args = sys.argv[1:]
board, out_path = args[0], args[1]
router = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'rescue_router.py')
source = open(router, encoding='utf-8').read().split('\nrebuild_tree()\nreport = {')[0]   # parser, rules, grid window and the list of the open nets
saved = sys.argv[:]; sys.argv = [router, board, os.devnull]
for option in ('--drc', '--pro', '--matrix', '--trunks'):
    if option in args: sys.argv += [option, args[args.index(option) + 1]]
env = {'__file__': router, '__name__': 'corridor_report_env'}
exec(compile(source, router, 'exec'), env)
sys.argv = saved
import numpy as np
from shapely.geometry import Point
from shapely.ops import unary_union, nearest_points
items, components, Window, class_of, class_width, clearance_of, rippable, nearby, describe = (env[k] for k in ('items', 'components', 'Window', 'class_of', 'class_width', 'clearance_of', 'rippable', 'nearby', 'describe'))
COPPER, OUTER, PLANE_LAYERS, HIGH_VOLTAGE, largest_clearance = (env[k] for k in ('COPPER', 'OUTER', 'PLANE_LAYERS', 'HIGH_VOLTAGE', 'largest_clearance'))
env['rebuild_tree'](); env['MAX_CELLS'] = 10 ** 9
env['transaction'] = 1   # as in the joints of the router: the tracks of the board that may be ripped are no fixed blockers
BLOCKED, RIPPABLE, FREE, LAYER_CHANGE = 400, 30, 10, 60
lines, joints, doors_total, shut_by = [], 0, 0, collections.Counter()

def analyse(net, part, main):
    global doors_total
    cls = class_of(net); width = class_width.get(cls, 0.25); radius = width / 2
    shape_a, shape_b = unary_union([items[i].geom for i in part]), unary_union([items[i].geom for i in main])
    apart = shape_a.distance(shape_b); g = 0.2 if apart < 60 else 0.25   # coarser cells let a thin track slip through between two cell centres
    point_a, point_b = nearest_points(shape_a, shape_b)
    window = Window(net, part, main, shape_a, shape_b, g, False, min(60.0, max(12.0, 0.6 * apart + 8.0)))
    W, H = window.W, window.H; size = W * H
    layers = [layer for layer in (OUTER if cls in HIGH_VOLTAGE else COPPER) if layer not in PLANE_LAYERS]; L = len(layers)
    blocked = np.stack([window.hard(layer, radius, 0.0) for layer in layers]); soft = np.stack([window.soft(layer, radius, 0.0) for layer in layers])
    blocked |= (window.edge < radius + window.edge_floor)[None, :, :]   # closer to the board edge than the class may come
    # a layer change is a via: its pad must be free on every signal layer and may not sit on a surface-mount pad
    via_radius = env['class_via'].get(cls, (0.6, 0.3))[0] / 2
    via_shut = window.no_via | (window.edge < via_radius + window.edge_floor)
    for layer in COPPER:
        if layer not in PLANE_LAYERS: via_shut = via_shut | window.hard(layer, via_radius, 0.0)
    via_cost = np.where(via_shut, 3 * BLOCKED, 0).reshape(-1).tolist(); via_flat = via_shut.reshape(-1)
    source_cells = np.stack([window.source[layer] for layer in layers]); target_cells = np.stack([window.target[layer] for layer in layers])
    cost = np.where(blocked, BLOCKED, np.where(soft, RIPPABLE, FREE)).astype(np.int64)
    if env['outline'] is not None: cost[:, ~env['rasterize']([env['outline']], window.x0, window.y0, g, W, H)] = 10 ** 7   # outside the board: never
    cost[source_cells | target_cells] = FREE
    flat = cost.reshape(-1).tolist(); is_target = target_cells.reshape(-1).tolist()
    best = [1 << 60] * (L * size); parent = [-1] * (L * size); heap = []
    for index in np.flatnonzero(source_cells.reshape(-1)).tolist(): best[index] = 0; heap.append((0, index))
    heapq.heapify(heap); goal = -1
    moves = [(-1, 10), (1, 10), (-W, 10), (W, 10), (-W - 1, 14), (-W + 1, 14), (W - 1, 14), (W + 1, 14)]
    while heap:
        d, index = heapq.heappop(heap)
        if d > best[index]: continue
        if is_target[index]: goal = index; break
        k, cell = divmod(index, size); y, x = divmod(cell, W)
        if x <= 0 or y <= 0 or x >= W - 1 or y >= H - 1: continue
        for offset, step in moves:
            other = index + offset; nd = d + flat[other] * step // 10
            if nd < best[other]: best[other] = nd; parent[other] = index; heapq.heappush(heap, (nd, other))
        for k2 in range(L):
            if k2 == k: continue
            other = k2 * size + cell; nd = d + LAYER_CHANGE + flat[other] + via_cost[cell]
            if nd < best[other]: best[other] = nd; parent[other] = index; heapq.heappush(heap, (nd, other))
    head = f'{net} ({cls}, track {width} mm): {describe(part)} ({point_a.x:.1f}, {point_a.y:.1f}) -> {describe(main)} ({point_b.x:.1f}, {point_b.y:.1f}), {apart:.1f} mm apart'
    if goal < 0: lines.append(head + ': no way inside the window at all'); return
    nodes = []; index = goal
    while index >= 0: nodes.append(index); index = parent[index]
    nodes.reverse()
    place = lambda index: (layers[index // size], round(window.x0 + ((index % size) % W + 0.5) * g, 1), round(window.y0 + ((index % size) // W + 0.5) * g, 1))
    blocked_flat = blocked.reshape(-1); stretches, run = [], []
    in_the_way = collections.Counter()   # tracks / vias the way runs over although nothing fixed shuts it: they would have to be ripped and laid again
    soft_flat = soft.reshape(-1)
    for index in nodes[::2]:
        if not soft_flat[index] or blocked_flat[index]: continue
        layer, x, y = place(index); point = Point(x, y)
        for i in nearby(point.buffer(largest_clearance + radius + 0.3)):
            it = items[i]
            if it.alive and it.net != net and layer in it.layers and rippable(it) and point.distance(it.geom) - radius < clearance_of(net, it.net): in_the_way[(it.net, class_of(it.net) or '-')] += 1
    for index in nodes:
        if blocked_flat[index]: run.append(index)
        elif run: stretches.append(run); run = []
    if run: stretches.append(run)
    doors_total += len(stretches)
    changes = [place(b) for a, b in zip(nodes, nodes[1:]) if a // size != b // size]; shut_vias = sum(1 for a, b in zip(nodes, nodes[1:]) if a // size != b // size and via_flat[b % size])
    doors_total += shut_vias
    lines.append(head + f': cheapest way about {len(nodes) * g * 1.1:.0f} mm (grid {g} mm), doors that are shut {len(stretches)}, blocked length {sum(len(s) for s in stretches) * g:.1f} mm, '
                 f'layer changes {len(changes)} (of them without room for a via: {shut_vias})' + (' at ' + ', '.join(f'({x}, {y})' for layer, x, y in changes[:6]) if changes else ''))
    if in_the_way: lines.append('  runs over (would be ripped): ' + '; '.join(f'{other} [{cls_other}] {count} cells' for (other, cls_other), count in in_the_way.most_common(6)))
    for stretch in stretches:
        near = {}
        for index in stretch[::2]:
            layer, x, y = place(index); point = Point(x, y)
            for i in nearby(point.buffer(largest_clearance + radius + 0.3)):
                it = items[i]
                if it.net == net or layer not in it.layers or (it.kind == 'zone' and layer in PLANE_LAYERS) or rippable(it): continue
                need = clearance_of(net, it.net); gap = point.distance(it.geom) - radius
                if gap < need:
                    key = (it.kind, it.ref if it.kind in ('pad', 'zone', 'keepout') else '', it.net, class_of(it.net) or '-', need)
                    near[key] = min(near.get(key, 99.0), gap)
        first, last = place(stretch[0]), place(stretch[-1])
        ranked = sorted(near.items(), key=lambda entry: entry[1])[:5]
        for (kind, ref, other_net, other_class, need), gap in ranked: shut_by[tuple(sorted((cls, other_class)))] += 1
        lines.append(f'  door {first[0]} ({first[1]}, {first[2]}) -> ({last[1]}, {last[2]}), {len(stretch) * g:.1f} mm; shut by: '
                     + ('; '.join(f'{kind} {ref} [{other_net or "no net"}, {other_class}] asks {need} mm, has {max(gap, 0):.2f}' for (kind, ref, other_net, other_class, need), gap in ranked) or 'a hole, the board edge or a keepout'))

for net in sorted(env['open_nets']):
    if net not in env['net_items']: continue
    parts = sorted(components(net), key=len, reverse=True)
    if len(parts) < 2: lines.append(f'{net} ({class_of(net)}): the checker calls it open, the copper model sees one piece (a joint by overlap only)'); continue
    for part in parts[1:]: joints += 1; analyse(net, part, parts[0])
open(out_path, 'w', encoding='utf-8').write('\n'.join(lines) + '\n')
print('corridor report: open joints %d; doors that are shut %d; class pairs at the doors: %s'
      % (joints, doors_total, ', '.join(f'{a} - {b} {count}' for (a, b), count in shut_by.most_common(8)) or 'none'))
