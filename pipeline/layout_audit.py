"""Layout-rule audit of a routed board: the common routing rules that DRC does not check, as counts (the criterion of the routing iteration next to DRC).

usage: layout_audit.py BOARD OUT_PREFIX [--trunks power_trunks.json] [--pro BOARD.kicad_pro] [--matrix BOARD.clearance_matrix.json]
       writes OUT_PREFIX.json and OUT_PREFIX.txt (details: nets and pads, for the private data repository) and prints one line of counts only.

The rules and where they come from (12-06, after qogir: "study the usual layout rules of the big vendors and build them into the program"):
  width     a track is as wide as its current asks for (Huawei PCB design specification Q/DKBA-Y004, table for 35 um copper at 10 C rise: 0.2 mm 0.55 A, 0.5 mm
            1.35 A, 1.0 mm 2.3 A, 2.0 mm 4.0 A); the width of a net stays the same, a narrower stretch is short (same specification). Here: track length below the
            class width, per class (the class width is set from the current in the rule set).
  pad exit  a track is not wider than the pad it leaves (Altium DFM note on trace routing and solder joints: a wider track pulls the solder mask off the pad and
            unbalances the two pads of a small part) and not much thinner than it could be; it leaves a small rectangular pad along an axis, not across a corner
            (Altium rule types "SMD entry" / "SMD to corner").
  via       no via on or right beside a surface-mount pad: the solder is pulled into the hole (JLCPCB pad-design note; Wuerth basic design rules: 0.4 mm from pad
            to plugged hole). Here: vias touching an SMD pad of their net, and vias closer than 0.2 mm.
  corner    no acute angles (acid traps), 45 degree corners instead of right angles (Huawei specification, JLCPCB design rules); no track folded back on itself.
  edge      copper keeps away from the board edge: 0.25 mm at a routed edge and 0.45 mm at a V-cut at the very least (Eurocircuits, Wuerth); 1 mm where there is
            room. Here: track length and vias closer than 1.0 mm.
  pour      the high-current pours keep the width they were planned with: a track or via of another net beside a pour makes the filler cut the pour back by
            the class clearance. Here, per trunk pour: the copper as planned (the fill without the foreign tracks and vias) against the copper on the board:
            area lost, and the neck = the widest disc that passes through the copper between the terminals of the trunk.
Not checked here (DRC does): unconnected items, dangling tracks, clearances, isolated copper."""
import sys, os, json, math, collections

args = sys.argv[1:]
trunks_path = args[args.index('--trunks') + 1] if '--trunks' in args else None
board, out_prefix = args[0], args[1]
router = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'rescue_router.py')
source = open(router, encoding='utf-8').read().split('transaction += 1   # the items')[0]   # the parser, the rules and the fill model of the completion router
saved = sys.argv[:]; sys.argv = [router, board, os.devnull]
for option in ('--pro', '--matrix', '--trunks'):   # the same options as the router: the project and the clearance matrix when they do not lie beside the board
    if option in args: sys.argv += [option, args[args.index(option) + 1]]
env = {'__file__': router, '__name__': 'layout_audit_env'}
exec(compile(source, router, 'exec'), env)
sys.argv = saved
from shapely.geometry import Point
from shapely.ops import unary_union
from shapely.strtree import STRtree
items, class_of, class_width, outline, zone_outlines, predicted_fill = (env[k] for k in ('items', 'class_of', 'class_width', 'outline', 'zone_outlines', 'predicted_fill'))
pads = [it for it in items if it.kind == 'pad' and it.net]; tracks = [it for it in items if it.kind == 'track' and it.alive]; vias = [it for it in items if it.kind == 'via' and it.alive]
pad_tree = STRtree([pad.geom for pad in pads])
length = lambda track: math.dist(*track.ends)
counts, details = collections.OrderedDict(), collections.OrderedDict()

# ---- pad exits
wide, thin, diagonal, exits = [], [], [], 0
necks = set()   # tracks that are the narrowed exit of a pad smaller than the class width: by the rule, not counted as too narrow
for track in tracks:
    for k, end in enumerate(track.ends):
        point = Point(end)
        for j in pad_tree.query(point):
            pad = pads[j]
            if pad.net != track.net or not set(pad.layers) & set(track.layers) or not pad.geom.buffer(0.01).contains(point): continue
            minx, miny, maxx, maxy = pad.geom.bounds; w, h = maxx - minx, maxy - miny; small = min(w, h)
            cls = class_of(track.net); wanted = min(class_width.get(cls, 0.25), small); exits += 1
            if track.width > small + 0.02: wide.append({'pad': pad.ref, 'net': track.net, 'track_mm': track.width, 'pad_mm': round(small, 2)})
            if small < class_width.get(cls, 0.25) and track.width >= math.floor(small * 20 + 1e-6) / 20 - 0.011 and length(track) <= max(w, h) + 0.5: necks.add(id(track))
            if track.width < wanted * 0.74 - 1e-6: thin.append({'pad': pad.ref, 'net': track.net, 'track_mm': track.width, 'pad_mm': round(small, 2), 'class_mm': class_width.get(cls, 0.25)})
            other = track.ends[1 - k]; dx, dy = other[0] - end[0], other[1] - end[1]
            if math.hypot(dx, dy) > 0.05 and not pad.through and small < 1.2 and max(w, h) > 1.3 * small:
                angle = math.degrees(math.atan2(dy, dx)) % 90.0
                if min(angle, 90 - angle) > 10: diagonal.append({'pad': pad.ref, 'net': track.net})
counts['pad exits'] = exits; counts['exits wider than the pad'] = len(wide); counts['exits thinner than 3/4 of what fits'] = len(thin); counts['diagonal exits from small pads'] = len(diagonal)
details['exits wider than the pad'] = wide; details['thin exits'] = thin; details['diagonal exits'] = diagonal

# ---- width
below, total = collections.Counter(), collections.Counter()
for track in tracks:
    cls = class_of(track.net); total[cls] += length(track)
    if track.width < class_width.get(cls, 0.25) - 1e-6 and id(track) not in necks: below[cls] += length(track)
counts['track mm below the class width'] = round(sum(below.values()), 1); counts['track mm'] = round(sum(total.values()), 1); counts['narrowed pad exits'] = len(necks)
details['track mm below the class width, by class'] = {cls: [round(below[cls], 1), round(total[cls], 1)] for cls in total if below[cls] > 0.05}

# ---- vias at surface-mount pads
on_pad, near_pad = [], []
for via in vias:
    best = None
    for j in pad_tree.query(via.geom.buffer(0.3)):
        pad = pads[j]
        if pad.through or pad.net != via.net: continue
        d = via.geom.distance(pad.geom)
        if best is None or d < best[0]: best = (d, pad.ref)
    if best is None or best[0] >= 0.2 - 1e-6: continue
    (on_pad if best[0] < 1e-6 else near_pad).append({'net': via.net, 'pad': best[1], 'at': [round(via.ends[0][0], 2), round(via.ends[0][1], 2)], 'locked': via.locked})
counts['vias'] = len(vias); counts['vias touching an SMD pad'] = len(on_pad); counts['vias closer than 0.2 mm to an SMD pad'] = len(near_pad)
details['vias touching an SMD pad'] = on_pad; details['vias closer than 0.2 mm'] = near_pad

# ---- corners: the points where exactly two segments of a net meet on a layer
ends = collections.defaultdict(list)
for track in tracks:
    if length(track) < 0.05: continue
    for k in (0, 1): ends[(track.net, track.layers[0], round(track.ends[k][0], 3), round(track.ends[k][1], 3))].append((track, k))
right, acute, folded = [], [], []
cover = [it for it in items if it.alive and it.kind in ('pad', 'via') and it.net]; cover_tree = STRtree([it.geom for it in cover])
for key, group in ends.items():
    if len(group) != 2: continue
    (a, ka), (b, kb) = group
    spot = Point(key[2], key[3])
    covered = any(cover[j].net == key[0] and key[1] in cover[j].layers and cover[j].geom.distance(spot) < 0.01 for j in cover_tree.query(spot.buffer(0.02)))   # under a pad or a via: no corner in the copper
    va = (a.ends[1 - ka][0] - a.ends[ka][0], a.ends[1 - ka][1] - a.ends[ka][1]); vb = (b.ends[1 - kb][0] - b.ends[kb][0], b.ends[1 - kb][1] - b.ends[kb][1])
    cosine = (va[0] * vb[0] + va[1] * vb[1]) / (math.hypot(*va) * math.hypot(*vb)); angle = math.degrees(math.acos(max(-1.0, min(1.0, cosine))))   # 180 = straight on
    if angle < 20: folded.append(key)
    elif covered: continue
    elif angle < 89: acute.append(key)
    elif angle < 91: right.append(key)
counts['right-angle corners'] = len(right); counts['acute corners'] = len(acute); counts['tracks folded back'] = len(folded)
counts['segments of no length'] = sum(1 for track in tracks if length(track) < 0.01)
details['corners'] = {'right': [list(k) for k in right], 'acute': [list(k) for k in acute], 'folded': [list(k) for k in folded]}

# ---- board edge
if outline is not None:
    edge = outline.boundary
    near_edge = collections.Counter()
    for track in tracks:
        if edge.distance(track.geom) < 1.0: near_edge[track.net] += length(track)
    counts['track mm closer than 1.0 mm to the board edge'] = round(sum(near_edge.values()), 1)
    counts['vias closer than 1.0 mm to the board edge'] = sum(1 for via in vias if edge.distance(via.geom) < 1.0)
    details['track mm near the edge, by net'] = {net: round(value, 1) for net, value in near_edge.items()}

# ---- trunk pours: planned copper against the copper on the board
terminals = collections.defaultdict(set)
if trunks_path and os.path.exists(trunks_path):
    for trunk in json.load(open(trunks_path, encoding='utf-8')).get('trunks', []): terminals[trunk['net']] |= set(trunk.get('terminals', []))
def polygons(shape): return [shape] if shape.geom_type == 'Polygon' and not shape.is_empty else [part for part in getattr(shape, 'geoms', []) if part.geom_type == 'Polygon' and not part.is_empty]
def neck(copper, anchors):
    """the widest disc (mm) that passes through the copper between all anchors; 0 = they are not on one piece"""
    for w in (6.0, 5.0, 4.0, 3.0, 2.5, 2.0, 1.5, 1.0, 0.7, 0.5, 0.3):
        parts = polygons(copper.buffer(-w / 2 + 0.01))
        hit = {next((i for i, part in enumerate(parts) if part.distance(anchor) < w / 2 + 0.05), None) for anchor in anchors}
        if len(hit) == 1 and None not in hit: return w
    return 0.0
fills = collections.defaultdict(list)
for it in items:
    if it.kind == 'zone' and it.alive: fills[(it.ref, it.layers[0])].append(it.geom)
foreign_route = lambda it: it.kind in ('track', 'via') and not it.locked   # what the routing added; the pads and the locked via arrays were there when the pour was planned
pours, narrowed, lost_total, planned_total = [], 0, 0.0, 0.0
for net, zone_name, layer, shape, zone_clearance, zone_min_width in zone_outlines:
    if not (zone_name or '').startswith('trunk_'): continue
    planned = unary_union(predicted_fill(net, layer, shape, zone_clearance, zone_min_width, ignore=foreign_route))
    actual = unary_union(fills.get((zone_name, layer), []))
    if planned.is_empty: continue
    anchors = [it.geom for it in items if it.alive and it.net == net and layer in it.layers and it.geom.intersects(shape) and
               ((it.kind == 'pad' and (not terminals[net] or it.ref in terminals[net])) or (it.kind == 'via' and it.locked))]
    entry = {'pour': zone_name, 'net': net, 'layer': layer, 'planned_mm2': round(planned.area, 1), 'on_board_mm2': round(actual.area, 1),
             'lost_percent': round(100 * max(0.0, planned.area - actual.area) / planned.area, 1)}
    if len(anchors) >= 2:
        entry['neck_planned_mm'] = neck(planned, anchors); entry['neck_on_board_mm'] = neck(actual, anchors) if not actual.is_empty else 0.0
        if entry['neck_on_board_mm'] < entry['neck_planned_mm'] - 1e-6: narrowed += 1
    pours.append(entry); lost_total += max(0.0, planned.area - actual.area); planned_total += planned.area
counts['trunk pours'] = len(pours); counts['pours whose neck is narrower than planned'] = narrowed
counts['pours that lost more than 10 % of their copper'] = sum(1 for entry in pours if entry['lost_percent'] > 10)
counts['pour copper lost, percent'] = round(100 * lost_total / planned_total, 1) if planned_total else 0.0
details['pours'] = sorted(pours, key=lambda entry: (entry.get('neck_on_board_mm', 99) - entry.get('neck_planned_mm', 99), -entry['lost_percent']))

json.dump({'counts': counts, 'details': details}, open(out_prefix + '.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
with open(out_prefix + '.txt', 'w', encoding='utf-8') as handle:
    handle.write('layout audit: ' + '; '.join(f'{key} {value}' for key, value in counts.items()) + '\n')
    for cls, (low, whole) in details['track mm below the class width, by class'].items(): handle.write(f'  below class width: {cls} {low} of {whole} mm\n')
    for entry in details['pours']:
        if entry.get('neck_on_board_mm', 0) < entry.get('neck_planned_mm', 0) - 1e-6 or entry['lost_percent'] > 10:
            handle.write(f"  pour {entry['pour']}: neck {entry.get('neck_planned_mm', '-')} -> {entry.get('neck_on_board_mm', '-')} mm, copper {entry['planned_mm2']} -> {entry['on_board_mm2']} mm2 ({entry['lost_percent']} % lost)\n")
    for net, value in sorted(details.get('track mm near the edge, by net', {}).items(), key=lambda kv: -kv[1]): handle.write(f'  near the edge: {net} {value} mm\n')
print('layout audit: ' + '; '.join(f'{key} {value}' for key, value in counts.items()))
