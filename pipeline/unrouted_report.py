"""unrouted_report.py DRC_JSON [FLOORPLAN_JSON] [--examples=N] [--radius=MM] [--board=ROUTED.kicad_pcb]

C14 evidence: the unrouted connections of a routed board (kicad-cli pcb drc --format json, 'unconnected_items'), by net, and in clusters (connections whose
middle points lie within RADIUS mm of each other are one cluster, default 10 mm): where the board does not route, which zone it lies in, which parts and
nets are involved. Those clusters are the "small areas" where the part spacing is enlarged before the zone is placed and routed again.
With --board the signal vias of the routed board are counted in 10 mm squares as well: the via-congested areas of rule C14 (a square with many vias is a
square where the router had to change layers a lot, which is where the parts stand too close for the wires to pass on one layer).
No board data is printed except to the stdout of the caller: do not run it where the log is public."""
import json, re, sys, collections

args = [a for a in sys.argv[1:] if not a.startswith('--')]
examples = int(next((a.split('=')[1] for a in sys.argv[1:] if a.startswith('--examples=')), 12))
radius = float(next((a.split('=')[1] for a in sys.argv[1:] if a.startswith('--radius=')), 10))
board_path = next((a.split('=', 1)[1] for a in sys.argv[1:] if a.startswith('--board=')), None)
drc = json.load(open(args[0], encoding='utf-8'))
zones = {}
if len(args) > 1:
    for name, r in json.load(open(args[1], encoding='utf-8'))['zones_mm'].items():
        zones[name] = r if isinstance(r[0], (list, tuple)) else [r]


def zone_at(x, y):
    for name, rects in zones.items():
        if any(r[0] <= x <= r[2] and r[1] <= y <= r[3] for r in rects):
            return name.split('_')[0]
    return '?'


def pad_info(item):
    m = re.search(r'(?:Pad|焊盘)\s*(\S+)\s*\[(.*?)\]\s*(?:of|的)\s*(\S+)', item['description'])
    if m: return m.group(3), m.group(1), m.group(2)
    m = re.search(r'\[(.*?)\]', item['description'])
    return '?', '?', (m.group(1) if m else '?')


rows = []
for u in drc.get('unconnected_items', []):
    items = u.get('items', [])
    if len(items) < 2: continue
    (ra, pa, na), (rb, pb, nb) = pad_info(items[0]), pad_info(items[1])
    a, b = items[0]['pos'], items[1]['pos']
    mid = ((a['x'] + b['x']) / 2, (a['y'] + b['y']) / 2)
    length = ((a['x'] - b['x']) ** 2 + (a['y'] - b['y']) ** 2) ** 0.5
    rows.append(dict(net=na if na != '?' else nb, a=f'{ra}.{pa}', b=f'{rb}.{pb}', mid=mid, length=length))
print(f'unrouted connections: {len(rows)}')


VIA_PATTERN = re.compile(r'\(via\s+\(at ([\d.\-]+) ([\d.\-]+)\)\s+\(size ([\d.]+)\)\s+\(drill [\d.]+\)\s+\(layers[^)]*\)\s+(?:\(free[^)]*\)\s+)?\(net "([^"]*)"\)')


def via_squares():
    """signal vias (0.6 mm; the 1.0 mm vias belong to the power-trunk arrays) of the routed board per 10 mm square, most crowded first"""
    text = open(board_path, encoding='utf-8').read()
    squares = collections.defaultdict(list)
    total = 0
    for x, y, size, net in VIA_PATTERN.findall(text):
        if float(size) >= 0.99: continue
        total += 1
        squares[(int(float(x) // 10), int(float(y) // 10))].append(net)
    print(f'signal vias: {total}; most crowded 10 mm squares:')
    for (i, j), nets in sorted(squares.items(), key=lambda item: -len(item[1]))[:6]:
        cx, cy = i * 10 + 5, j * 10 + 5
        print(f'  {len(nets):3d} vias in the square around ({cx}, {cy}) zone {zone_at(cx, cy)}  nets {dict(collections.Counter(nets).most_common(4))}')


if board_path: via_squares()
if not rows: sys.exit(0)
by_net = collections.Counter(r['net'] for r in rows)
print('by net:', ', '.join(f'{n} {c}' for n, c in by_net.most_common(14)))
# single-linkage clusters of the middle points
parent = list(range(len(rows)))


def find(i):
    while parent[i] != i:
        parent[i] = parent[parent[i]]; i = parent[i]
    return i


for i in range(len(rows)):
    for j in range(i + 1, len(rows)):
        if (rows[i]['mid'][0] - rows[j]['mid'][0]) ** 2 + (rows[i]['mid'][1] - rows[j]['mid'][1]) ** 2 <= radius ** 2:
            parent[find(i)] = find(j)
clusters = collections.defaultdict(list)
for i, r in enumerate(rows): clusters[find(i)].append(r)
ranked = sorted(clusters.values(), key=lambda c: -len(c))
print(f'clusters (radius {radius} mm): {len(ranked)}')
for c in ranked[:examples]:
    cx = sum(r['mid'][0] for r in c) / len(c); cy = sum(r['mid'][1] for r in c) / len(c)
    refs = sorted({x.split('.')[0] for r in c for x in (r['a'], r['b'])})
    nets = collections.Counter(r['net'] for r in c)
    print(f'  {len(c):3d} connections around ({cx:.0f}, {cy:.0f}) zone {zone_at(cx, cy)}  nets {dict(nets.most_common(4))}  parts {refs[:10]}{" ..." if len(refs) > 10 else ""}')
