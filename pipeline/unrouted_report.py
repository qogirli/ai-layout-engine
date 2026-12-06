"""unrouted_report.py DRC_JSON [FLOORPLAN_JSON] [--examples=N] [--radius=MM]

C14 evidence: the unrouted connections of a routed board (kicad-cli pcb drc --format json, 'unconnected_items'), by net, and in clusters (connections whose
middle points lie within RADIUS mm of each other are one cluster, default 10 mm): where the board does not route, which zone it lies in, which parts and
nets are involved. Those clusters are the "small areas" where the part spacing is enlarged before the zone is placed and routed again.
No board data is printed except to the stdout of the caller: do not run it where the log is public."""
import json, re, sys, collections

args = [a for a in sys.argv[1:] if not a.startswith('--')]
examples = int(next((a.split('=')[1] for a in sys.argv[1:] if a.startswith('--examples=')), 12))
radius = float(next((a.split('=')[1] for a in sys.argv[1:] if a.startswith('--radius=')), 10))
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
