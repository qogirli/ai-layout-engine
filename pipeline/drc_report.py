"""drc_report.py DRC_JSON [FLOORPLAN_JSON] [--examples N]

Short readable summary of a KiCad DRC report (kicad-cli pcb drc --format json): violations by type; of the clearance errors how many are between pads of
ONE part (a footprint problem, not a placement one) and how many between two parts, which zone each lies in (by the position of its first item), the
worst ones and the nets involved. With the floorplan the position is turned into the zone name, and an error whose two parts belong to different zones
is marked "across zones" (the zone boundary is where the net-class clearance between neighbours placed in different solves has to hold).
No board data is printed except to stdout of the caller: do not run it where the log is public."""
import json, re, sys, collections

args = [a for a in sys.argv[1:] if not a.startswith('--')]
examples = int(next((a.split('=')[1] for a in sys.argv[1:] if a.startswith('--examples=')), 8))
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


def ref_net(item):
    m = re.search(r'([A-Za-z]+\d+[A-Za-z]*\d*)\s*(?:的|\s)?\s*(?:焊盘|pad|Pad)\s*(\S+?)\s*\[(.*?)\]', item['description'])
    if m: return m.group(1), m.group(2), m.group(3)
    m = re.search(r'\b([A-Z]{1,4}\d+)\b', item['description'])
    return (m.group(1) if m else '?'), None, None


violations = drc.get('violations', [])
by_type = collections.Counter(v['type'] for v in violations)
print('violations by type:', dict(by_type.most_common()))
print('unconnected items:', len(drc.get('unconnected_items', [])), '(not routed yet on a placement-only board)')
for kind in ('clearance', 'hole_clearance', 'copper_edge_clearance', 'items_not_allowed', 'courtyards_overlap', 'shorting_items', 'tracks_crossing'):
    rows = [v for v in violations if v['type'] == kind]
    if not rows: continue
    print(f'\n{kind}: {len(rows)}')
    same = across = within = 0
    detail = []
    for v in rows:
        items = v.get('items', [])
        parsed = [ref_net(i) for i in items]
        pos = items[0]['pos'] if items else {'x': 0, 'y': 0}
        z = zone_at(pos['x'], pos['y']) if zones else '?'
        refs = [p[0] for p in parsed]
        numbers = re.findall(r'([\d.]+) mm', v['description'])
        need, actual = (float(numbers[0]), float(numbers[1])) if len(numbers) >= 2 else (None, None)
        zs = {zone_at(i['pos']['x'], i['pos']['y']) for i in items} if zones else set()
        if len(set(refs)) == 1: same += 1; tag = 'same part'
        elif len(zs) > 1: across += 1; tag = 'across zones ' + '/'.join(sorted(zs))
        else: within += 1; tag = 'two parts, zone ' + z
        detail.append(((need - actual) if need is not None and actual is not None else 0, tag, refs, [p[2] for p in parsed], need, actual, pos))
    print(f'  one part (pads of the same footprint): {same}; two parts in one zone: {within}; two parts in different zones: {across}')
    for short, tag, refs, nets, need, actual, pos in sorted(detail, key=lambda d: -d[0])[:examples]:
        print(f'    short by {short:.2f} mm  need {need} got {actual}  {refs} nets {nets}  [{tag}]  at ({pos["x"]:.1f}, {pos["y"]:.1f})')
