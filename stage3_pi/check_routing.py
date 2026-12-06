"""Routing checks C12 (detour) and C13 (layer changes) on a routed KiCad board. Reads the board's S-expressions (no pcbnew).

A connection is an edge of the minimum spanning tree over the pads of one net, measured along the copper tracks:
  C12  length <= 1.5 x Manhattan distance of its two pad centres, or at most 5 mm longer than that
  C13  signal connections: <= 2 vias; trunk nets (rules/power_trunks.json): every locked via cluster written by apply_trunks.py
       holds 9 vias (3 x 3 array); other vias on trunk nets are branch vias to low-current pads and are only counted.
Pads that are joined through zones (ground planes, trunk pours) and not by tracks have no measurable length: counted, not judged.
Low-speed nets that are not critical (rules/net_importance.json of the data repository, "low_speed": nets, detour_ratio, detour_extra_mm, max_vias) are judged
with their own, wider limits (qogir 12-06: a very low-speed, unimportant digital line may be long); what only passes because of that is counted separately.
usage: python check_routing.py routed.kicad_pcb out.json [more nets to skip, comma list]"""
import sys, os, json, math, heapq, collections
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, '../stage2_cpsat'))
from kicad_sexpr_render import parse, find

board_path, out_path = sys.argv[1], sys.argv[2]
extra_skip = set(sys.argv[3].split(',')) if len(sys.argv) > 3 and sys.argv[3] else set()
spec = json.load(open(os.path.join(here, '../rules/power_trunks.json'), encoding='utf-8'))
TRUNK_NETS = {t['net'] for t in spec['trunks']}
DETOUR_RATIO, DETOUR_EXTRA_MM, SIGNAL_VIAS, ARRAY_VIAS, CLUSTER_MM = 1.5, 5.0, 2, 9, 3.0
importance_path = os.path.join(here, '../rules/net_importance.json')
low_speed = json.load(open(importance_path, encoding='utf-8')).get('low_speed', {}) if os.path.exists(importance_path) else {}
LOW_SPEED_NETS = set(low_speed.get('nets', []))
LOW_SPEED_LIMITS = (float(low_speed.get('detour_ratio', 3.0)), float(low_speed.get('detour_extra_mm', 25.0)), int(low_speed.get('max_vias', 6)))
relaxed = {'c12': [], 'c13': []}   # passes only with the low-speed limits
root = parse(open(board_path, encoding='utf-8').read())

def net_name(node):
    n = find(node, 'net')
    return n[0][-1] if n else ''
pads = []   # dict(ref, num, net, x, y, reach, layers)
for fp in find(root, 'footprint'):
    at = find(fp, 'at')[0]; fx, fy = float(at[1]), float(at[2]); a = math.radians(float(at[3]) if len(at) > 3 else 0.0)
    ref = next((p[2] for p in find(fp, 'property') if p[1] == 'Reference'), '?')
    flayer = find(fp, 'layer')[0][1]
    for pd in find(fp, 'pad'):
        net = net_name(pd)
        if not net: continue
        px, py = float(find(pd, 'at')[0][1]), float(find(pd, 'at')[0][2]); size = find(pd, 'size')[0]
        layers = find(pd, 'layers')[0][1:]
        copper = ['F.Cu', 'B.Cu', 'In1.Cu', 'In2.Cu'] if any(l in ('*.Cu',) for l in layers) else [l for l in layers if l.endswith('.Cu')]
        reach = max(float(size[1]), float(size[2])) / 2
        if pd[3] == 'custom':   # the copper is in the primitives: reach = their farthest point from the pad position
            reach = max([reach] + [math.hypot(float(q[1]), float(q[2])) for prim in (find(pd, 'primitives') or [[]])[0][1:] if isinstance(prim, list) for q in find(find(prim, 'pts')[0], 'xy')] if find(pd, 'primitives') else [reach])
        pads.append(dict(ref=ref, num=pd[1], net=net, x=fx + px * math.cos(a) + py * math.sin(a), y=fy - px * math.sin(a) + py * math.cos(a),
                         reach=reach, layers=copper))
segments = [dict(net=net_name(s), layer=find(s, 'layer')[0][1], width=float(find(s, 'width')[0][1]),
                 a=(float(find(s, 'start')[0][1]), float(find(s, 'start')[0][2])), b=(float(find(s, 'end')[0][1]), float(find(s, 'end')[0][2]))) for s in find(root, 'segment')]
vias = [dict(net=net_name(v), x=float(find(v, 'at')[0][1]), y=float(find(v, 'at')[0][2]), size=float(find(v, 'size')[0][1]),
             locked=bool(find(v, 'locked'))) for v in find(root, 'via')]
zone_nets = {net_name(z) for z in find(root, 'zone')} - {''}
skip = zone_nets | extra_skip

by_net = collections.defaultdict(lambda: dict(pads=[], segments=[], vias=[]))
for p in pads: by_net[p['net']]['pads'].append(p)
for s in segments: by_net[s['net']]['segments'].append(s)
for v in vias: by_net[v['net']]['vias'].append(v)

def key(layer, pt): return (layer, round(pt[0], 3), round(pt[1], 3))
connections, violations = [], dict(c12=[], c13=[])
nets_done = unjudged = 0
for net, items in sorted(by_net.items()):
    if net in skip or len(items['pads']) < 2 or not items['segments']: continue
    graph = collections.defaultdict(list)       # node -> [(node, length)]
    def link(u, v, w):
        graph[u].append((v, w)); graph[v].append((u, w))
    ends = []                                    # (layer, point, node)
    for s in items['segments']:
        u, v = key(s['layer'], s['a']), key(s['layer'], s['b']); link(u, v, math.dist(s['a'], s['b']))
        ends += [(s['layer'], s['a'], u), (s['layer'], s['b'], v)]
    # a track end that lies on the body of another track (T junction, or two ends that do not share the exact point): joined to both ends of that track
    for layer, point, end in ends:
        for s in items['segments']:
            if s['layer'] != layer: continue
            u, v = key(layer, s['a']), key(layer, s['b'])
            if end in (u, v): continue
            (ax, ay), (bx, by) = s['a'], s['b']; dx, dy = bx - ax, by - ay; span = dx * dx + dy * dy
            t = max(0.0, min(1.0, ((point[0] - ax) * dx + (point[1] - ay) * dy) / span)) if span > 0 else 0.0
            foot = (ax + t * dx, ay + t * dy)
            if math.dist(point, foot) <= s['width'] / 2 + 0.01: link(end, u, math.dist(foot, s['a'])); link(end, v, math.dist(foot, s['b']))
    via_nodes = []
    for i, v in enumerate(items['vias']):
        node = ('via', i); via_nodes.append(node)
        for layer, point, end in ends:
            if math.dist(point, (v['x'], v['y'])) <= v['size'] / 2 + 0.01: link(node, end, 0.0)
    pad_nodes = []
    for i, p in enumerate(items['pads']):
        node = ('pad', i); pad_nodes.append(node)
        for layer, point, end in ends:
            if layer in p['layers'] and math.dist(point, (p['x'], p['y'])) <= p['reach'] + 0.01: link(node, end, 0.0)
        for j, v in enumerate(items['vias']):   # via in the pad
            if math.dist((v['x'], v['y']), (p['x'], p['y'])) <= p['reach'] + 0.01: link(node, ('via', j), 0.0)
    # shortest paths from every pad that touches copper
    touching = [n for n in pad_nodes if graph.get(n)]
    unjudged += len(pad_nodes) - len(touching)
    if len(touching) < 2: continue
    paths = {}
    for src in touching:
        dist, prev = {src: 0.0}, {}
        heap = [(0.0, 0, src)]; tick = 0
        while heap:
            d, _, u = heapq.heappop(heap)
            if d > dist.get(u, 1e18): continue
            for v, w in graph[u]:
                if d + w < dist.get(v, 1e18):
                    dist[v] = d + w; prev[v] = u; tick += 1; heapq.heappush(heap, (d + w, tick, v))
        paths[src] = (dist, prev)
    # Kruskal over the reachable pad pairs
    edges = sorted((paths[a][0][b], a, b) for a in touching for b in touching if a < b and b in paths[a][0])
    parent = {n: n for n in touching}
    def find_root(n):
        while parent[n] != n: parent[n] = parent[parent[n]]; n = parent[n]
        return n
    for length, a, b in edges:
        ra, rb = find_root(a), find_root(b)
        if ra == rb: continue
        parent[ra] = rb
        node, count = b, 0
        while node != a:
            if node[0] == 'via': count += 1
            node = paths[a][1][node]
        pa, pb = items['pads'][a[1]], items['pads'][b[1]]
        manhattan = abs(pa['x'] - pb['x']) + abs(pa['y'] - pb['y'])
        row = dict(net=net, a=f"{pa['ref']}.{pa['num']}", b=f"{pb['ref']}.{pb['num']}", length_mm=round(length, 2), manhattan_mm=round(manhattan, 2),
                   ratio=round(length / manhattan, 2) if manhattan > 0.01 else None, vias=count)
        connections.append(row)
        ratio_limit, extra_limit, via_limit = LOW_SPEED_LIMITS if net in LOW_SPEED_NETS else (DETOUR_RATIO, DETOUR_EXTRA_MM, SIGNAL_VIAS)
        if manhattan > 0.01 and length > ratio_limit * manhattan and length - manhattan > extra_limit: violations['c12'].append(row)
        elif manhattan > 0.01 and length > DETOUR_RATIO * manhattan and length - manhattan > DETOUR_EXTRA_MM: relaxed['c12'].append(row)
        if net not in TRUNK_NETS and count > via_limit: violations['c13'].append(row)
        elif net not in TRUNK_NETS and count > SIGNAL_VIAS: relaxed['c13'].append(row)
    nets_done += 1

# trunk nets: locked via clusters must be full 3 x 3 arrays; unlocked vias are branch vias
array_problems, branch_vias = [], collections.Counter()
for net in TRUNK_NETS:
    locked = [v for v in by_net[net]['vias'] if v['locked']]
    branch_vias[net] = sum(1 for v in by_net[net]['vias'] if not v['locked'])
    cluster_of = list(range(len(locked)))
    def root_of(i):
        while cluster_of[i] != i: cluster_of[i] = cluster_of[cluster_of[i]]; i = cluster_of[i]
        return i
    for i in range(len(locked)):
        for j in range(i + 1, len(locked)):
            if math.dist((locked[i]['x'], locked[i]['y']), (locked[j]['x'], locked[j]['y'])) <= CLUSTER_MM: cluster_of[root_of(i)] = root_of(j)
    sizes = collections.Counter(root_of(i) for i in range(len(locked)))
    for r, size in sizes.items():
        if size != ARRAY_VIAS: array_problems.append(dict(net=net, x=round(locked[r]['x'], 2), y=round(locked[r]['y'], 2), vias=size))
# R2: mains / bus / PE copper only on the outer layers (tracks of these classes on In1 / In2)
OUTER_ONLY_NETS = {'AC_L', '$2N4377', 'AC_N', 'PL', 'PN', 'PL1', 'HEAT_L', 'HEAT_N', 'PE', 'VBUS1', 'U', 'V', 'W', '$2N4276', '$2N4299'}
r2 = collections.defaultdict(float)
for s in segments:
    if s['net'] in OUTER_ONLY_NETS and not s['layer'].startswith(('F.', 'B.')): r2[(s['net'], s['layer'])] += math.dist(s['a'], s['b'])
r2_rows = [dict(net=n, layer=l, length_mm=round(v, 1)) for (n, l), v in sorted(r2.items())]
summary = dict(nets_measured=nets_done, connections=len(connections), pads_joined_only_by_zones_or_untouched=unjudged, r2_inner_layer_tracks=r2_rows,
               c12_violations=len(violations['c12']), c13_signal_violations=len(violations['c13']), trunk_array_problems=len(array_problems),
               c12_passed_as_low_speed=len(relaxed['c12']), c13_passed_as_low_speed=len(relaxed['c13']), low_speed_nets=len(LOW_SPEED_NETS),
               trunk_branch_vias={n: c for n, c in sorted(branch_vias.items()) if c}, skipped_zone_nets=sorted(skip & set(by_net)))
json.dump(dict(summary=summary, violations=violations, passed_as_low_speed=relaxed, array_problems=array_problems, connections=connections), open(out_path, 'w'), indent=1)
print(json.dumps(summary))
for row in sorted(violations['c12'], key=lambda r: -(r['length_mm'] - r['manhattan_mm']))[:8]: print('  C12', row)
for row in violations['c13'][:8]: print('  C13', row)
