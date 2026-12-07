"""rescue_router.py BOARD.kicad_pcb OUT.kicad_pcb [--drc DRC.json] [--pro BOARD.kicad_pro] [--matrix MATRIX.json] [--report REPORT.json] [--nets A,B] [--debug DIR]

Completion router for the connections the autorouter leaves open (rule C14; qogir 12-06: the rules are not fixed, a short stretch may use a thinner track,
"but nothing extreme"). Reads the routed board (pads, tracks, vias and the FILLED pours, so the fill must be the rule-aware one), builds the copper
components of every net that has open connections in the DRC file and joins the components of a net, nearest pair first, with a grid router (A*, tracks on
the signal layers, vias) that keeps the clearance matrix to every foreign item. Every found path is checked again on the true shapes before it is written.

Attempts per joint, in this order:
  1. class width with the strict distances, then a middle level (the strict distance cut down to MID_DISTANCE: where the full distance to mains / bus
     copper does not fit, the path still must not squeeze through at the rule minimum), then the plain matrix. In the two weaker levels every cell closer
     than the strict distance has a price, and a higher one closer than the middle distance (so the path keeps as much distance as there is room for). Strict: a net of the Default class is treated like a low-voltage signal against mains and bus copper (the
     rule set inherited from Altium does not ask for that); the pairs of RESCUE_PREFERRED keep their preferred distance (a rule that was relaxed for a
     pinch point). Always, strict or not: protective earth keeps the mains-to-low-voltage distance from every net of the primary side, also from the
     Default class (the low-voltage side of this board is not isolated from the mains);
  2. narrower track (never below the floor of its class; 0.127 mm only for a stretch of at most SHORT_STRETCH mm), then the base clearance relaxed (never
     below CLEARANCE_FLOOR; the safety distances of the matrix are never relaxed here);
  3. for a low-current branch of a mains / bus / earth net: one via (rule R7 asks for via arrays on the power path; a divider or snubber branch carries
     milliamps);
  4. rip-up: tracks and vias of low-voltage nets become passable at a price; what the new path touches is taken out and those nets are joined again (they
     may rip once more, MAX_DEPTH levels). The whole step is undone unless every ripped net gets its connections back, so the number of open connections
     only goes down.
Before the joints, in this order: (a) pours of the open nets are cleared: unlocked tracks / vias of other nets that lie inside the outline of such a pour
(they cut it at the refill) are taken out, the fill is predicted without them, and their nets are joined again around the pour; (b) repairs, see below.
A pour-to-pour joint tries the widest bridge first, with and without rip-up (a thin bridge on a power path is of no use; the power-integrity simulation
afterwards says whether the bridge is wide enough). Every joint that needed less than the class values is listed in the report.
Only counts go to stdout (public Action logs); the details go to the report file in the private data folder."""
import sys, os, re, json, math, heapq, uuid, collections, time
from array import array
import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import distance_transform_edt, binary_erosion, binary_dilation
from shapely.geometry import Point, LineString, Polygon, box
from shapely.ops import unary_union, polygonize, nearest_points
from shapely import affinity
from shapely.strtree import STRtree

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'stage2_cpsat'))
from kicad_sexpr_render import parse, find

HIGH_VOLTAGE = {'Mains', 'ProtectiveEarth', 'DirectCurrentBus', 'BusMidpoint'}
STRICT_AGAINST = {'Mains', 'DirectCurrentBus', 'BusMidpoint'}   # a Default-class net keeps the low-voltage-signal distance from these in the strict attempts
EARTH_EXEMPT = {'ProtectiveEarth', 'IsolatedSecondary', 'IsolationBridge'}   # protective earth keeps the mains-to-low-voltage distance from every other class
STRICT_CLASSES = HIGH_VOLTAGE | {'Default'}                     # the classes whose joints are tried with the strict distances first
PREFERRED = {tuple(sorted(k.split('|'))): float(v) for k, v in json.loads(os.environ.get('RESCUE_PREFERRED') or
             '{"Mains|Mains": 3.0, "Mains|ProtectiveEarth": 3.0, "DirectCurrentBus|ProtectiveEarth": 3.0, "BusMidpoint|ProtectiveEarth": 3.0}').items()}
POWER_CLASSES = {'PGND', 'PowerRail', 'LogicRail'}
NEVER_RIPPED = HIGH_VOLTAGE | {'ShuntKelvin'}                   # the tracks of these classes stay where they are
WIDTH_FLOOR = float(os.environ.get('RESCUE_WIDTH_FLOOR') or 0.15)
SHORT_WIDTH_FLOOR = float(os.environ.get('RESCUE_SHORT_WIDTH_FLOOR') or 0.127); SHORT_STRETCH = float(os.environ.get('RESCUE_SHORT_STRETCH') or 3.0)
CLEARANCE_FLOOR = float(os.environ.get('RESCUE_CLEARANCE_FLOOR') or 0.127)
MID_DISTANCE = float(os.environ.get('RESCUE_MID_DISTANCE') or 1.0)   # where the strict distance to mains / bus copper does not fit, a Default-class net still keeps this much if it can
HIGH_VOLTAGE_WIDTH_FLOOR = 0.4; POWER_WIDTH_FLOOR = 0.25
RIPPABLE_NODE_WIDTH = float(os.environ.get('RESCUE_RIPPABLE_NODE_WIDTH') or 0.3)   # a class derived from a high-voltage class with tracks this thin may be ripped
POUR_BRIDGE_WIDTHS = [3.0, 2.0, 1.6, 1.2, 1.0, 0.8, 0.6]   # a joint between two pours of a net carries their current: wide first, never the thin signal widths
POUR_SOLID = 0.8           # a joint ends on pour copper that is at least this wide (a sliver between two clearance areas carries nothing)
EDGE_CLEARANCE = 0.5       # copper to the board edge where there is room; the floor is the value of the project rules (a pinch point may use it, at a price per cell)
# Board edge as a cost, not only as a floor (12-06, qogir: "was the edge not a penalty in your weights?"): the first fully routed board had 124 mm of protective-earth track
# 0.30 - 0.51 mm from the edge although the nearest other copper was 3 - 12 mm away: being near foreign copper cost something, being near the edge cost nothing above the
# floor, so the cheapest path hugged the edge. Now a cell whose copper comes closer to the edge than EDGE_PREFERRED costs EDGE_FAR_COST more (a free cell costs 10),
# closer than EDGE_NEAR it costs EDGE_NEAR_COST more, and below EDGE_CLEARANCE (only for a class with a lower floor) the old price of a rip-up cell.
EDGE_PREFERRED = float(os.environ.get('RESCUE_EDGE_PREFERRED') or 2.0); EDGE_NEAR = 1.0; EDGE_FAR_COST = 10; EDGE_NEAR_COST = 40
VIA_PAD_GAP = 0.2          # a via ends this far from every surface-mount pad where it can (solder is pulled into a via that touches a pad); closer costs VIA_PAD_COST
VIA_PAD_COST = 600
HOLE_CLEARANCE = 0.25
# a clearance of this size or more between two nets is an isolation distance (mains side against the isolated secondary side). It holds in plan view on
# EVERY layer and against the planes of the inner layer too, less a small slack for copper that stands on the rim of its own side. 12-07: the checks compared
# copper of one layer only; three tracks on three layers cut the corner of the isolation band, one of them lay over the corner of the isolated ground plane
ISOLATION, ACROSS_SLACK = 5.0, 0.3
VIA_COST_MM = 5.0
ARRAY_COST_MM = 40.0       # a via array of a trunk costs as much as this detour: a layer change of a power path only when there is no way on the layer
RIP_PENALTY = 150          # cost of one cell inside the clearance band of a rippable item (a free cell costs 10)
MAX_DEPTH = int(os.environ.get('RESCUE_MAX_DEPTH') or 2)
WINDOW_MARGINS = [8.0, 25.0, 400.0]   # around the closest points of the two components; the last one is the whole board (long high-voltage branches)
MAX_CELLS = 6_500_000
MAX_EXPANSIONS = 6_000_000
TIME_LIMIT = float(os.environ.get('RESCUE_TIME_LIMIT') or 3000)
REJOIN_MARGINS = int(os.environ.get('RESCUE_REJOIN_MARGINS') or 1)   # how many of the window margins a ripped net may use to come back (12-06: with one, a detour of more than 8 mm was 'could not be joined again')
VERBOSE = bool(os.environ.get('RESCUE_VERBOSE'))


def arg(name, default=None):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else default


board_path, out_path = sys.argv[1], sys.argv[2]
drc_path = arg('--drc'); pro_path = arg('--pro', board_path.rsplit('.', 1)[0] + '.kicad_pro')
matrix_path = arg('--matrix', board_path.rsplit('.', 1)[0] + '.clearance_matrix.json'); report_path = arg('--report'); debug_dir = arg('--debug')
only_nets = set(filter(None, (arg('--nets') or '').split(',')))
trunks_path = arg('--trunks', os.path.join('rules', 'power_trunks.json'))   # optional: net -> width / neck width of its trunk (the widths tried for a joint between its pours)
trunk_rule = {}; ARRAY_PITCH, ARRAY_VIA, ARRAY_DRILL = 1.3, 0.8, 0.4   # the via array of a power path that changes the layer (never a single via)
if os.path.exists(trunks_path):
    trunk_file = json.load(open(trunks_path, encoding='utf-8')); array_rule = trunk_file.get('via_array') or {}
    ARRAY_PITCH, ARRAY_VIA, ARRAY_DRILL = float(array_rule.get('pitch_mm', ARRAY_PITCH)), float(array_rule.get('via_mm', ARRAY_VIA)), float(array_rule.get('drill_mm', ARRAY_DRILL))
    for trunk in trunk_file.get('trunks', []):
        if trunk.get('net') and trunk.get('width_mm'): trunk_rule[trunk['net']] = (float(trunk['width_mm']), float(trunk.get('neck_width_mm') or trunk['width_mm']), float(trunk.get('amps') or 0))
started = time.time()
text = open(board_path, encoding='utf-8').read()
root = parse(text)


def progress(message):
    print(message, file=sys.stderr, flush=True)


# ---- layers: tracks go on the signal layers; a layer of the type "power" holds the planes (a via may pass, the filler cuts a bay around it)
COPPER, PLANE_LAYERS = [], set()
for entry in find(root, 'layers')[0][1:]:
    if isinstance(entry, list) and len(entry) > 2 and str(entry[1]).endswith('.Cu'):
        COPPER.append(entry[1])
        if entry[2] == 'power': PLANE_LAYERS.add(entry[1])
OUTER = [COPPER[0], COPPER[-1]]

# ---- rules: net -> class, class widths, clearance matrix
pro = json.load(open(pro_path, encoding='utf-8'))
class_width = {c['name']: float(c['track_width']) for c in pro['net_settings']['classes']}
class_via = {c['name']: (float(c['via_diameter']), float(c['via_drill'])) for c in pro['net_settings']['classes']}
net_class = {p['pattern']: p['netclass'] for p in pro['net_settings'].get('netclass_patterns', [])}
matrix_json = json.load(open(matrix_path, encoding='utf-8'))
base_clearance = float(matrix_json.get('base_clearance_mm', 0.2))
pair_clearance = {tuple(sorted((a, b))): float(v) for a, b, v in matrix_json['pairs']}
for a, b, v in matrix_json.get('preferred', []): PREFERRED.setdefault(tuple(sorted((a, b))), float(v))   # pairs whose rule value is a floor (stage2c_rules.py, CLEARANCE_FLOORS)
for split in matrix_json.get('split_classes', []):   # a split class keeps the values of its parent against every other class and has its own value against the parent
    parent_class, name = split['parent'], split['name']
    for net in split['nets']: net_class[net] = name
    for (a, b), v in list(pair_clearance.items()):
        if parent_class in (a, b):
            other = b if a == parent_class else a
            if other != parent_class: pair_clearance[tuple(sorted((name, other)))] = v
    pair_clearance[tuple(sorted((name, parent_class)))] = float(split['to_parent_mm'])
    for (a, b), v in list(PREFERRED.items()):
        if parent_class in (a, b) and a != b: PREFERRED.setdefault(tuple(sorted((name, b if a == parent_class else a))), v)
    class_width.setdefault(name, float(split.get('track_width_mm', class_width.get(parent_class, 0.25))))
    class_via.setdefault(name, class_via.get(parent_class, (1.0, 0.5)))
for name, parent_class in matrix_json.get('class_parent', {}).items():   # a derived class (stage2c_rules.py, NET_CLASSES) belongs to the groups of its parent
    for group in (STRICT_AGAINST, STRICT_CLASSES, NEVER_RIPPED, POWER_CLASSES):
        # the thin node tracks of a divider / snubber chain may be ripped and laid again like a signal (12-06: such a track shut the only way of a bus branch);
        # the wide tracks of the mains and bus classes stay where they are
        if parent_class in group and not (group is NEVER_RIPPED and class_width.get(name, 9.0) <= RIPPABLE_NODE_WIDTH + 1e-9): group.add(name)
    if parent_class in HIGH_VOLTAGE and name not in matrix_json.get('inner_layer_classes', []): HIGH_VOLTAGE.add(name)   # outer layers only, like the parent
if os.environ.get('RESCUE_RIP_HIGH_VOLTAGE'): NEVER_RIPPED -= HIGH_VOLTAGE   # a mains / bus track may be taken out too: it comes back (re-joined) or the step is undone; a track that only doubles a pour stays out
STRICT_CLASSES |= {name for names in PREFERRED for name in names}   # a class with a preferred distance: its joints try that distance first, then the middle level, then the rule value
largest_clearance = max(list(pair_clearance.values()) + list(PREFERRED.values()) + [base_clearance])
project_edge = float(pro.get('board', {}).get('design_settings', {}).get('rules', {}).get('min_copper_edge_clearance') or EDGE_CLEARANCE)
class_edge = matrix_json.get('edge_clearance_mm', {})   # a class with its own edge rule in the rule file (stage2c_rules.py, EDGE_CLEARANCES)


def edge_floor(cls):
    """the smallest distance to the board edge the rules allow for a net of this class"""
    return min(EDGE_CLEARANCE, float(os.environ.get('RESCUE_EDGE_FLOOR') or class_edge.get(cls, project_edge)))
relax_most = max(0.0, round(base_clearance - CLEARANCE_FLOOR, 3))


def class_of(net):
    return net_class.get(net, 'Default') if net else None


def clearance_of(net_a, net_b, strict=False):
    if not net_a or not net_b: return base_clearance
    a, b = class_of(net_a), class_of(net_b)
    value = pair_clearance.get(tuple(sorted((a, b))), base_clearance)
    if (a == 'ProtectiveEarth' and b not in EARTH_EXEMPT) or (b == 'ProtectiveEarth' and a not in EARTH_EXEMPT):   # always: earth against the primary side is a safety distance
        value = max(value, PREFERRED.get(('LowVoltageSignal', 'Mains'), pair_clearance.get(('LowVoltageSignal', 'Mains'), value)))
    if strict:   # True: the strict distance; 'mid': at least MID_DISTANCE of it (the floor kept where the strict distance does not fit)
        wanted = value
        if a == 'Default' and b in STRICT_AGAINST: wanted = max(wanted, pair_clearance.get(tuple(sorted(('LowVoltageSignal', b))), wanted))
        if b == 'Default' and a in STRICT_AGAINST: wanted = max(wanted, pair_clearance.get(tuple(sorted(('LowVoltageSignal', a))), wanted))
        wanted = max(wanted, PREFERRED.get(tuple(sorted((a, b))), wanted))
        value = wanted if strict is True else max(value, min(wanted, MID_DISTANCE))
    return value


# ---- board items
class Item:
    __slots__ = ('kind', 'net', 'layers', 'geom', 'ref', 'through', 'uuid', 'locked', 'alive', 'ends', 'width', 'owner', 'size')
    def __init__(self, kind, net, layers, geom, ref='', through=False, uuid_text=None, locked=False, ends=None, width=0.0, size=None):
        self.kind, self.net, self.layers, self.geom, self.ref, self.through = kind, net, layers, geom, ref, through
        self.uuid, self.locked, self.alive, self.ends, self.width, self.owner, self.size = uuid_text, locked, True, ends, width, 0, size


def child_text(node, key, default=''):
    found = find(node, key)
    return found[0][-1] if found else default


items = []
holes = []   # non-plated holes as circles: copper keeps HOLE_CLEARANCE from them
for fp in find(root, 'footprint'):
    at = find(fp, 'at')[0]; fx, fy = float(at[1]), float(at[2]); fa = float(at[3]) if len(at) > 3 else 0.0
    ref = next((p[2] for p in find(fp, 'property') if p[1] == 'Reference'), '?')
    a = math.radians(fa)
    for pad in find(fp, 'pad'):
        kind = pad[2]; shape = pad[3] if len(pad) > 3 else 'rect'
        pat = find(pad, 'at')[0]; px, py = float(pat[1]), float(pat[2]); pang = float(pat[3]) if len(pat) > 3 else 0.0
        size = find(pad, 'size')[0]; w, h = float(size[1]), float(size[2])
        x = fx + px * math.cos(a) + py * math.sin(a); y = fy - px * math.sin(a) + py * math.cos(a)
        drill = find(pad, 'drill')
        if kind == 'np_thru_hole':
            numbers = [float(v) for v in drill[0][1:] if isinstance(v, str) and re.match(r'^[\d.]+$', v)] if drill else [w]
            holes.append(Point(x, y).buffer(max(numbers) / 2, 16)); continue
        layers = find(pad, 'layers')[0][1:]
        on = list(COPPER) if any(l == '*.Cu' for l in layers) else [l for l in layers if l in COPPER]
        if not on: continue
        net = child_text(pad, 'net')
        if shape == 'circle': geom = Point(x, y).buffer(w / 2, 16)
        elif shape == 'oval':   # stadium: the short side is the diameter
            r = min(w, h) / 2
            geom = (LineString([(x - (w - h) / 2, y), (x + (w - h) / 2, y)]) if w >= h else LineString([(x, y - (h - w) / 2), (x, y + (h - w) / 2)])).buffer(r, 16)
        elif shape == 'roundrect':
            ratio = next((float(c[1]) for c in pad if isinstance(c, list) and c and c[0] == 'roundrect_rratio'), 0.25); rr = ratio * min(w, h)
            geom = box(x - w / 2 + rr, y - h / 2 + rr, x + w / 2 - rr, y + h / 2 - rr).buffer(rr, 8) if rr > 0 else box(x - w / 2, y - h / 2, x + w / 2, y + h / 2)
        elif shape == 'custom':   # the copper is the list of primitives (pad coordinates) plus the small anchor
            parts = [Point(x, y).buffer(max(w, h, 0.02) / 2, 8)]
            for primitive in (find(pad, 'primitives') or [[]])[0][1:]:
                if not isinstance(primitive, list): continue
                line_width = float(child_text(primitive, 'width', '0') or 0)
                if primitive[0] == 'gr_poly':
                    poly = Polygon([(x + float(q[1]), y + float(q[2])) for q in find(find(primitive, 'pts')[0], 'xy')])
                    parts.append((poly if poly.is_valid else poly.buffer(0)).buffer(line_width / 2, 8))
                elif primitive[0] in ('gr_line', 'gr_rect', 'gr_circle', 'gr_arc'):
                    points = [(x + float(node[1]), y + float(node[2])) for key in ('start', 'center', 'mid', 'end') for node in find(primitive, key)]
                    if primitive[0] == 'gr_rect' and len(points) == 2: parts.append(box(min(points[0][0], points[1][0]), min(points[0][1], points[1][1]), max(points[0][0], points[1][0]), max(points[0][1], points[1][1])).buffer(line_width / 2, 8))
                    elif primitive[0] == 'gr_circle' and len(points) == 2: parts.append(Point(points[0]).buffer(math.dist(points[0], points[1]) + line_width / 2, 16))
                    elif len(points) >= 2: parts.append(LineString(points).buffer(max(line_width, 0.02) / 2, 8))
            geom = unary_union(parts)
        else: geom = box(x - w / 2, y - h / 2, x + w / 2, y + h / 2)
        geom = affinity.rotate(geom, -pang, origin=(x, y))   # the pad angle of the file is absolute, counter-clockwise on a y-down board
        items.append(Item('pad', net, on, geom, f'{ref}.{pad[1]}', through=(kind == 'thru_hole')))
tiny_segments = set()
for sg in find(root, 'segment'):
    s = find(sg, 'start')[0]; e = find(sg, 'end')[0]; w = float(find(sg, 'width')[0][1]); layer = find(sg, 'layer')[0][1]
    p, q = (float(s[1]), float(s[2])), (float(e[1]), float(e[2]))
    item = Item('track', child_text(sg, 'net'), [layer], (LineString([p, q]) if math.dist(p, q) > 1e-6 else Point(p)).buffer(w / 2, 8), uuid_text=child_text(sg, 'uuid'), locked=bool(find(sg, 'locked')), ends=(p, q), width=w)
    if math.dist(p, q) < 0.005 and not item.locked: tiny_segments.add(item.uuid)   # zero-length leftovers of the autorouter: still a disc of copper that everything else keeps its distance from
    items.append(item)
for vi in find(root, 'via'):
    at = find(vi, 'at')[0]; size = float(find(vi, 'size')[0][1])
    items.append(Item('via', child_text(vi, 'net'), list(COPPER), Point(float(at[1]), float(at[2])).buffer(size / 2, 16), through=True, uuid_text=child_text(vi, 'uuid'),
                      locked=bool(find(vi, 'locked')), ends=((float(at[1]), float(at[2])),), size=size))
zone_outlines = []   # (net, name, layer, outline polygon, clearance of the zone, minimum width of the zone) of the pours on the signal layers
# keepout rule areas (of the board, and inside footprints: the areas around the heatsink holes of the power module) that forbid tracks or vias: fixed
# obstacles without a net on their layers. 12-06: the router did not know them and laid a via cluster and two signal tracks into such an area ("items not
# allowed" in DRC); the autorouter gets them through the DSN.
def keepout_items(zone, owner):
    rules = find(zone, 'keepout')
    if not rules or not any(isinstance(c, list) and len(c) > 1 and c[0] in ('tracks', 'vias') and c[1] == 'not_allowed' for c in rules[0]): return
    names = find(zone, 'layers')[0][1:] if find(zone, 'layers') else [child_text(zone, 'layer')]
    on = list(COPPER) if any(n in ('*.Cu', 'F&B.Cu') for n in names) else [n for n in names if n in COPPER]
    for polygon in find(zone, 'polygon'):
        shape = Polygon([(float(q[1]), float(q[2])) for q in find(find(polygon, 'pts')[0], 'xy')])
        if not shape.is_valid: shape = shape.buffer(0)
        if on and not shape.is_empty: items.append(Item('keepout', '', list(on), shape, owner))
for fp in find(root, 'footprint'):
    for zone in find(fp, 'zone'): keepout_items(zone, 'keepout')
for zone in find(root, 'zone'):
    if find(zone, 'keepout'): keepout_items(zone, 'keepout'); continue
    net = child_text(zone, 'net'); zone_name = child_text(zone, 'name')
    zone_clearance = float(child_text(find(zone, 'connect_pads')[0], 'clearance', '0') or 0) if find(zone, 'connect_pads') else 0.0   # the filler keeps the larger of this and the rule
    zone_min_width = float(child_text(zone, 'min_thickness', '0.25') or 0.25)
    zone_layers = [l for l in (find(zone, 'layers')[0][1:] if find(zone, 'layers') else [child_text(zone, 'layer')]) if l in COPPER and l not in PLANE_LAYERS]
    for polygon in find(zone, 'polygon'):
        shape = Polygon([(float(p[1]), float(p[2])) for p in find(find(polygon, 'pts')[0], 'xy')])
        if not shape.is_valid: shape = shape.buffer(0)
        if net and not shape.is_empty: zone_outlines += [(net, zone_name, layer, shape, zone_clearance, zone_min_width) for layer in zone_layers]
    for fpoly in find(zone, 'filled_polygon'):
        layer = find(fpoly, 'layer')[0][1]
        if layer not in COPPER: continue
        geom = Polygon([(float(p[1]), float(p[2])) for p in find(find(fpoly, 'pts')[0], 'xy')])
        if not geom.is_valid: geom = geom.buffer(0)
        if not geom.is_empty: items.append(Item('zone', net, [layer], geom, zone_name))
original_count = len(items)


# board outline (Edge.Cuts lines and arcs) -> polygon; end points are snapped to 0.1 um so that the pieces close
def snap(point): return (round(point[0], 4), round(point[1], 4))


edge_lines = []
for g in find(root, 'gr_line') + find(root, 'gr_arc'):
    if (find(g, 'layer') or [[None, None]])[0][1] != 'Edge.Cuts': continue
    s = find(g, 'start')[0]; e = find(g, 'end')[0]
    (x1, y1), (x3, y3) = (float(s[1]), float(s[2])), (float(e[1]), float(e[2]))
    if g[0] == 'gr_line': edge_lines.append(LineString([snap((x1, y1)), snap((x3, y3))])); continue
    m = find(g, 'mid')[0]; x2, y2 = float(m[1]), float(m[2])
    d = 2 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2))
    if abs(d) < 1e-9: edge_lines.append(LineString([snap((x1, y1)), snap((x3, y3))])); continue
    ux = ((x1 ** 2 + y1 ** 2) * (y2 - y3) + (x2 ** 2 + y2 ** 2) * (y3 - y1) + (x3 ** 2 + y3 ** 2) * (y1 - y2)) / d
    uy = ((x1 ** 2 + y1 ** 2) * (x3 - x2) + (x2 ** 2 + y2 ** 2) * (x1 - x3) + (x3 ** 2 + y3 ** 2) * (x2 - x1)) / d
    r = math.hypot(x1 - ux, y1 - uy)
    a1, a2, a3 = math.atan2(y1 - uy, x1 - ux), math.atan2(y2 - uy, x2 - ux), math.atan2(y3 - uy, x3 - ux)
    turn = lambda p, q: (q - p) % (2 * math.pi)
    sweep = turn(a1, a3) if turn(a1, a2) < turn(a1, a3) else -turn(a3, a1)
    edge_lines.append(LineString([snap((x1, y1))] + [snap((ux + r * math.cos(a1 + sweep * k / 24), uy + r * math.sin(a1 + sweep * k / 24))) for k in range(1, 24)] + [snap((x3, y3))]))
outline = None
if edge_lines:
    pieces = sorted(polygonize(unary_union(edge_lines)), key=lambda p: -p.area)
    if pieces:
        outline = Polygon(pieces[0].exterior)
        for piece in pieces[1:]:   # slots and cut-outs inside the board
            if piece.representative_point().within(outline): outline = outline.difference(piece)
if outline is None: print('rescue: board outline not closed, edge clearance not applied')
outline_inner = {}   # edge floor -> the outline moved inwards by it

# ---- state: items are never deleted, only switched off; the journal makes a step undoable
net_items = collections.defaultdict(list)
for index, it in enumerate(items):
    if it.net: net_items[it.net].append(index)
journal = []            # ('add', index) / ('remove', index)
transaction = 0         # items made in the running top-level step are not ripped by the joints that follow from it
item_tree = None; tree_ids = []


def rebuild_tree():
    global item_tree, tree_ids
    tree_ids = [i for i, it in enumerate(items) if it.alive]
    item_tree = STRtree([items[i].geom for i in tree_ids])


def nearby(shape):
    return [tree_ids[j] for j in item_tree.query(shape)]


def add_item(item):
    item.owner = transaction; items.append(item); index = len(items) - 1
    if item.net: net_items[item.net].append(index)
    journal.append(('add', index)); return index


def remove_item(index):
    items[index].alive = False; journal.append(('remove', index))


def undo_to(mark):
    while len(journal) > mark:
        action, index = journal.pop(); items[index].alive = (action == 'remove')
    rebuild_tree()


def rippable(it):
    return it.kind in ('track', 'via') and not it.locked and it.owner != transaction and class_of(it.net) not in NEVER_RIPPED


def components(net, anchored_only=True):
    """copper components of a net: overlap on a common layer; vias and plated pads sit on all layers. A piece without a pad or a pour (a loose stub) does not count"""
    ids = [i for i in net_items[net] if items[i].alive]; parent = {i: i for i in ids}
    def top(i):
        while parent[i] != i: parent[i] = parent[parent[i]]; i = parent[i]
        return i
    tree = STRtree([items[i].geom for i in ids])
    for position, i in enumerate(ids):
        for j in tree.query(items[i].geom):
            other = ids[j]
            if j <= position or not (set(items[i].layers) & set(items[other].layers)): continue
            if items[i].geom.intersects(items[other].geom): parent[top(i)] = top(other)
    groups = collections.defaultdict(list)
    for i in ids: groups[top(i)].append(i)
    return [part for part in groups.values() if not anchored_only or any(items[i].kind in ('pad', 'zone') for i in part)]


solid_cache = {}
def joint_geoms(component, layer=None, power=False):
    """the copper of a component a joint may end on: pads, vias, tracks, and of the pours only what is at least POUR_SOLID wide. For a joint between two pours
    (power=True, it carries the current of the trunk): only the pours, the pads that sit on them and the locked via arrays on them, not a signal via or a thin
    branch of the net"""
    out = []; pours = [items[index] for index in component if items[index].kind == 'zone' and items[index].layers[0] not in PLANE_LAYERS] if power else []
    for index in component:
        it = items[index]
        if layer is not None and layer not in it.layers: continue
        if it.kind == 'zone' and it.layers[0] not in PLANE_LAYERS:
            if index not in solid_cache: solid_cache[index] = it.geom.buffer(-POUR_SOLID / 2, 8).buffer(POUR_SOLID / 2, 8)
            if not solid_cache[index].is_empty: out.append(solid_cache[index])
        elif not power: out.append(it.geom)
        elif (it.kind == 'pad' or (it.kind == 'via' and it.locked)) and any(pour.layers[0] in it.layers and pour.geom.intersects(it.geom) for pour in pours): out.append(it.geom)
    if not out and layer is None: out = [items[index].geom for index in component]   # nothing but slivers: better than nothing
    return out


def describe(component):
    pads = sorted(items[i].ref for i in component if items[i].kind == 'pad')
    zones = sorted({items[i].ref for i in component if items[i].kind == 'zone'})
    return (', '.join(pads[:4]) + (' ...' if len(pads) > 4 else '')) if pads else ('pour ' + ', '.join(zones[:2]) if zones else 'track / via only')


def has_pour(component):
    return any(items[i].kind == 'zone' and items[i].layers[0] not in PLANE_LAYERS for i in component)


open_nets = set()
if drc_path and os.path.exists(drc_path):
    for unconnected in json.load(open(drc_path, encoding='utf-8')).get('unconnected_items', []):
        for it in unconnected.get('items', []):
            m = re.search(r'\[(.*?)\]', it.get('description', ''))
            if m: open_nets.add(m.group(1))
else:
    open_nets = set(net_items)
if only_nets: open_nets &= only_nets


# ---- grid
def rasterize(geoms, x0, y0, g, W, H):
    """cells whose centre lies in one of the polygons (the cell (i, j) has its centre at x0 + (i + 0.5) g, y0 + (j + 0.5) g)"""
    img = Image.new('L', (W, H), 0); draw = ImageDraw.Draw(img)
    for geom in geoms:
        for poly in ([geom] if geom.geom_type == 'Polygon' else list(getattr(geom, 'geoms', []))):
            if poly.geom_type != 'Polygon' or poly.is_empty: continue
            draw.polygon([((x - x0) / g - 0.5, (y - y0) / g - 0.5) for x, y in poly.exterior.coords], fill=1)
            for ring in poly.interiors: draw.polygon([((x - x0) / g - 0.5, (y - y0) / g - 0.5) for x, y in ring.coords], fill=0)
    return np.array(img, dtype=bool)


def distance_field(mask, g):
    return (distance_transform_edt(~mask) * g).astype(np.float32) if mask.any() else np.full(mask.shape, np.inf, dtype=np.float32)


def inner_cells(mask):
    """the cells of a copper mask one cell away from its rim (a track that ends there surely ends inside the copper); thin copper keeps its cells"""
    if not mask.any(): return mask
    eroded = binary_erosion(mask)
    return eroded | (mask & ~binary_dilation(eroded, iterations=2))


class Window:
    """the grid of one joint. For every copper layer: the smallest (distance to a foreign item - clearance asked for that item), for the fixed items and for the
    rippable ones, each split into the items that only ask for the base clearance (which may be relaxed) and the rest"""
    def __init__(self, net, component_a, component_b, shape_a, shape_b, g, strict, margin, power=False):
        self.net, self.g, self.strict = net, g, strict; self.edge_floor = edge_floor(class_of(net))
        p, q = nearest_points(shape_a, shape_b)   # the window is laid around the place where the two components are closest
        minx, miny, maxx, maxy = min(p.x, q.x) - margin, min(p.y, q.y) - margin, max(p.x, q.x) + margin, max(p.y, q.y) + margin
        if outline is not None:
            bx0, by0, bx1, by1 = outline.bounds; minx, miny, maxx, maxy = max(minx, bx0 - 1.0), max(miny, by0 - 1.0), min(maxx, bx1 + 1.0), min(maxy, by1 + 1.0)
        self.W = int(math.ceil((maxx - minx) / g)) + 2; self.H = int(math.ceil((maxy - miny) / g)) + 2
        self.too_big = self.W * self.H > MAX_CELLS
        if self.too_big: return
        view = box(minx, miny, maxx, maxy)
        # the grid is laid so that the centre of the smallest pad of the two components is a cell centre (a fine-pitch pin can only be left along its axis)
        pads = [items[i] for i in component_a + component_b if items[i].kind == 'pad' and items[i].geom.intersects(view)]
        anchor = min(pads, key=lambda it: it.geom.area).geom.centroid if pads else None
        self.x0 = (anchor.x - (math.floor((anchor.x - minx) / g) + 0.5) * g) if anchor is not None else minx
        self.y0 = (anchor.y - (math.floor((anchor.y - miny) / g) + 0.5) * g) if anchor is not None else miny
        W, H, x0, y0 = self.W, self.H, self.x0, self.y0
        self.box = box(x0, y0, x0 + W * g, y0 + H * g)
        near = [items[i] for i in nearby(self.box.buffer(largest_clearance + 1.0))]
        common = np.full((H, W), np.inf, dtype=np.float32)   # holes and board edge, the same on every layer
        hole_mask = rasterize([hole for hole in holes if hole.distance(self.box) < 3.0], x0, y0, g, W, H)
        if hole_mask.any(): common = np.minimum(common, distance_field(hole_mask, g) - HOLE_CLEARANCE)
        self.edge = (distance_transform_edt(rasterize([outline], x0, y0, g, W, H)) * g).astype(np.float32) if outline is not None else np.full((H, W), np.inf, dtype=np.float32)
        self.hard_base, self.hard_other, self.soft_base, self.soft_other = {}, {}, {}, {}
        base_key = round(base_clearance, 3)
        # copper that lies outside the window counts too when its clearance reaches in: the distances are taken on a grid wider by the largest clearance (12-07:
        # a pad 0.3 mm outside the window with 2.0 mm of clearance was not seen, the path of a 4 A joint ran along the window rim, the exact check refused it
        # every time and the joint went 70 mm round a connector instead of 10 mm straight)
        P = int(math.ceil((largest_clearance + 1.0) / g))
        def reach_field(geoms):
            if not geoms: return np.full((H, W), np.inf, dtype=np.float32)
            return distance_field(rasterize(geoms, x0 - P * g, y0 - P * g, g, W + 2 * P, H + 2 * P), g)[P:P + H, P:P + W]
        def fields(groups, start):
            base = reach_field(groups.pop(base_key, [])) - base_clearance
            other = start.copy() if start is not None else np.full((H, W), np.inf, dtype=np.float32)
            for d, geoms in groups.items(): other = np.minimum(other, reach_field(geoms) - d)
            return base, other
        for layer in COPPER:
            hard, soft = collections.defaultdict(list), collections.defaultdict(list)
            for it in near:
                if it.net == net: continue
                need = clearance_of(net, it.net, strict)
                if need >= ISOLATION:   # the other side of the isolation: on whatever layer it lies, plane or not
                    if layer not in it.layers or (it.kind == 'zone' and layer in PLANE_LAYERS): need -= ACROSS_SLACK
                    (soft if rippable(it) and layer in it.layers else hard)[round(need, 3)].append(it.geom); continue
                if layer not in it.layers: continue
                if it.kind == 'zone' and layer in PLANE_LAYERS: continue   # a plane gives way (the filler cuts a bay around the new copper)
                (soft if rippable(it) else hard)[round(need, 3)].append(it.geom)
            self.hard_base[layer], self.hard_other[layer] = fields(hard, common)
            self.soft_base[layer], self.soft_other[layer] = fields(soft, None)
        # no via on a surface-mount pad of any net, and not closer than the base clearance to the plated holes of the net itself
        self.no_via = rasterize([it.geom.buffer(0.05) for it in near if it.kind == 'pad' and not it.through], x0, y0, g, W, H)
        self.smd_distance = distance_field(rasterize([it.geom for it in near if it.kind == 'pad' and not it.through], x0, y0, g, W, H), g)   # to the nearest surface-mount pad
        self.own_hole_slack = distance_field(rasterize([it.geom for it in near if it.net == net and it.through], x0, y0, g, W, H), g) - base_clearance
        self.source = {layer: inner_cells(rasterize(joint_geoms(component_a, layer, power), x0, y0, g, W, H)) for layer in COPPER}
        self.target = {layer: inner_cells(rasterize(joint_geoms(component_b, layer, power), x0, y0, g, W, H)) for layer in COPPER}

    def hard(self, layer, radius, relax):
        return (self.hard_base[layer] + relax < radius - 1e-4) | (self.hard_other[layer] < radius - 1e-4) | (self.edge - self.edge_floor < radius - 1e-4)

    def edge_cost(self, radius):
        """the price of a cell whose copper (radius around the cell centre) is near the board edge: nothing from EDGE_PREFERRED on, more the closer it comes"""
        gap = self.edge - radius
        cost = np.zeros(gap.shape, dtype=np.int32)
        cost[gap < EDGE_PREFERRED - 1e-4] = EDGE_FAR_COST; cost[gap < EDGE_NEAR - 1e-4] = EDGE_NEAR_COST; cost[gap < EDGE_CLEARANCE - 1e-4] = RIP_PENALTY
        return cost

    def soft(self, layer, radius, relax):
        return (self.soft_base[layer] + relax < radius - 1e-4) | (self.soft_other[layer] < radius - 1e-4)


def array_copper(centre, count):
    """a via array of count x count around a point: (via centres, short tracks that tie the vias together on the two layers the joint uses)"""
    offsets = [(k - (count - 1) / 2) * ARRAY_PITCH for k in range(count)]
    points = [(round(centre[0] + dx, 4), round(centre[1] + dy, 4)) for dy in offsets for dx in offsets]
    if count % 2: ties = [(points[row * count], points[row * count + count - 1]) for row in range(count)] + [(points[count // 2], points[(count - 1) * count + count // 2])]
    else: ties = [(tuple(centre), point) for point in points]   # no via in the middle: a star from the end of the track
    return points, ties


def step_shapes(step, width, via_diameter, cluster):
    if step[0] == 'seg': return [(LineString([step[2], step[3]]).buffer(width / 2, 8), {step[1]})]
    if not cluster: return [(Point(step[1]).buffer(via_diameter / 2, 16), set(COPPER))]
    points, ties = array_copper(step[1], cluster)
    return [(Point(point).buffer(ARRAY_VIA / 2, 16), set(COPPER)) for point in points] + [(LineString([a, b]).buffer(ARRAY_VIA / 2, 8), {step[2], step[3]} - set(PLANE_LAYERS)) for a, b in ties]


def exact_conflicts(net, steps, width, via_diameter, relax, strict, cluster=0):
    """on the true shapes: (number of fixed things the new copper is too close to, set of rippable items it is too close to)"""
    fixed = 0; soft = set(); floor = edge_floor(class_of(net))
    if outline is not None and floor not in outline_inner: outline_inner[floor] = outline.buffer(-floor + 0.003)
    for shape, on in (pair for step in steps for pair in step_shapes(step, width, via_diameter, cluster)):
        for i in nearby(shape.buffer(largest_clearance + 0.1)):
            it = items[i]
            if it.net == net: continue
            need = clearance_of(net, it.net, strict)
            other_layer = not (on & set(it.layers)) or (it.kind == 'zone' and it.layers[0] in PLANE_LAYERS)
            if other_layer:
                if need < ISOLATION: continue
                if shape.distance(it.geom) < need - ACROSS_SLACK - 0.001: fixed += 1   # isolation holds across the layers; copper of another layer is never ripped for it
                continue
            if need <= base_clearance + 1e-9: need = max(min(CLEARANCE_FLOOR, need), need - relax)
            if shape.distance(it.geom) < need - 0.001:
                if rippable(it): soft.add(i)
                else: fixed += 1
        for hole in holes:
            if shape.distance(hole) < HOLE_CLEARANCE - 0.003: fixed += 1
        if outline is not None and not shape.within(outline_inner[floor]): fixed += 1
    return fixed, soft


def search(window, width, relax, use_vias, rip, extra, prefer=(), cluster=0):
    """A* from the copper of the first component to the copper of the second; returns ('ok', steps) or (reason, None); a step is ('seg', layer, (x1, y1), (x2, y2))
    or ('via', (x, y)); 'extra' is added to every distance asked (the grid distances are a little optimistic: the exact check decides)"""
    net, g, W, H, x0, y0 = window.net, window.g, window.W, window.H, window.x0, window.y0
    cls = class_of(net); via_diameter = class_via.get(cls, (0.6, 0.3))[0]
    if cluster: via_diameter = (cluster - 1) * ARRAY_PITCH * math.sqrt(2) + ARRAY_VIA   # the circle around the whole array: every distance is kept from it
    track_layers = [l for l in (OUTER if cls in HIGH_VOLTAGE else COPPER) if l not in PLANE_LAYERS]
    layers = list(COPPER) if use_vias else track_layers
    L = len(layers); size = W * H
    blocked = np.ones((L, H, W), dtype=np.uint8); costly = np.zeros((L, H, W), dtype=np.uint8); source = np.zeros((L, H, W), dtype=bool); target = np.zeros((L, H, W), dtype=bool)
    edge_price = np.zeros((L, H, W), dtype=np.int32)
    def close_border(mask): mask[0, :] = mask[-1, :] = False; mask[:, 0] = mask[:, -1] = False
    for k, layer in enumerate(layers):
        if layer in track_layers:
            free = ~window.hard(layer, width / 2 + extra, relax); band = window.soft(layer, width / 2 + extra, relax)
            if rip: costly[k] = band
            else: free &= ~band
            edge_price[k] = window.edge_cost(width / 2 + extra)
            for wanted, level in prefer:   # closer than a distance that is wanted but not required: at a price, the closer band at a higher one
                costly[k] = np.maximum(costly[k], (wanted.hard(layer, width / 2 + extra, relax) | wanted.soft(layer, width / 2 + extra, relax)).astype(np.uint8) * level)
            close_border(free)   # closed border: no bounds checks in the loop
            blocked[k] = ~free; source[k] = window.source[layer] & free; target[k] = window.target[layer] & free
        elif use_vias:   # a plane layer: only reached through a via, never walked on
            source[k] = window.source[layer]; target[k] = window.target[layer]
    via_free = np.zeros((H, W), dtype=bool); via_costly = np.zeros((H, W), dtype=bool)
    via_price = np.zeros((H, W), dtype=np.int32)
    if use_vias:
        via_free = (~window.no_via if not cluster else distance_field(window.no_via, g) >= via_diameter / 2) & (window.own_hole_slack >= via_diameter / 2 + extra)
        for layer in COPPER:
            via_free &= ~window.hard(layer, via_diameter / 2 + extra, relax); band = window.soft(layer, via_diameter / 2 + extra, relax)
            if rip: via_costly |= band
            else: via_free &= ~band
        via_price = 10 * window.edge_cost(via_diameter / 2 + extra)   # one via cell stands for about ten track cells
        if not cluster: via_price = via_price + VIA_PAD_COST * (window.smd_distance < via_diameter / 2 + VIA_PAD_GAP - 1e-4)
        for wanted, level in prefer:
            for layer in COPPER: via_costly |= wanted.hard(layer, via_diameter / 2 + extra, relax) | wanted.soft(layer, via_diameter / 2 + extra, relax)
        close_border(via_free)
        for k, layer in enumerate(layers):
            if layer not in track_layers: source[k] &= via_free; target[k] &= via_free
    if not source.any(): return 'no free start', None
    if not target.any(): return 'no free end', None
    blocked_flat = blocked.tobytes(); target_flat = target.astype(np.uint8).tobytes()
    penalty_flat = array('i'); penalty_flat.frombytes((RIP_PENALTY * costly.astype(np.int32) + edge_price).astype(np.int32).tobytes())   # price of entering a cell, on top of the step
    via_flat = via_free.astype(np.uint8).tobytes()
    via_penalty_flat = array('i'); via_penalty_flat.frombytes((8 * RIP_PENALTY * via_costly.astype(np.int32) + via_price).astype(np.int32).tobytes())
    walk = [layer in track_layers for layer in layers]
    ys, xs = np.nonzero(target.any(axis=0)); tx0, tx1, ty0, ty1 = int(xs.min()), int(xs.max()), int(ys.min()), int(ys.max())
    # whole-number costs (10 per cell, 14 per diagonal step): exact sums, so a cell is never taken twice because of rounding
    FAR = 1 << 30
    dist = array('i', [FAR]) * (L * size); parent = array('i', [-1]) * (L * size)
    def remaining(x, y):
        dx = tx0 - x if x < tx0 else x - tx1 if x > tx1 else 0; dy = ty0 - y if y < ty0 else y - ty1 if y > ty1 else 0
        return 10 * (dx + dy) - 6 * (dx if dx < dy else dy)
    heap = []
    for k in range(L):   # start from the rim of the source copper only (the cells inside lead nowhere new)
        s = source[k]
        if not s.any(): continue
        rim = s.copy()
        if walk[k]: rim[1:-1, 1:-1] &= ~(s[1:-1, 1:-1] & s[:-2, 1:-1] & s[2:, 1:-1] & s[1:-1, :-2] & s[1:-1, 2:])
        for y, x in zip(*(a.tolist() for a in np.nonzero(rim))):
            index = k * size + y * W + x; first_cost = penalty_flat[index]; dist[index] = first_cost
            heapq.heappush(heap, (first_cost + remaining(x, y), first_cost, index))
    moves = [(-1, 10, 0, 0), (1, 10, 0, 0), (-W, 10, 0, 0), (W, 10, 0, 0), (-W - 1, 14, -1, -W), (-W + 1, 14, 1, -W), (W - 1, 14, -1, W), (W + 1, 14, 1, W)]
    via_cost = int(round(10 * (ARRAY_COST_MM if cluster else VIA_COST_MM) / g)); goal = -1; expanded = 0
    while heap:
        f, d, index = heapq.heappop(heap)
        if d > dist[index]: continue
        if target_flat[index]: goal = index; break
        expanded += 1
        if expanded > MAX_EXPANSIONS: return 'search limit', None
        k, cell = divmod(index, size); y, x = divmod(cell, W)
        if walk[k]:
            for offset, cost, side_x, side_y in moves:
                other = index + offset
                if blocked_flat[other]: continue
                if side_x and (blocked_flat[index + side_x] or blocked_flat[index + side_y]): continue   # no cutting of corners
                nd = d + cost + penalty_flat[other]
                if nd < dist[other]:
                    dist[other] = nd; parent[other] = index
                    oy, ox = divmod(other - k * size, W)
                    heapq.heappush(heap, (nd + remaining(ox, oy), nd, other))
        if use_vias and via_flat[cell]:
            step = via_cost + via_penalty_flat[cell]
            for k2 in range(L):
                if k2 == k: continue
                other = k2 * size + cell
                if walk[k2]:
                    if blocked_flat[other]: continue
                elif not target_flat[other]: continue
                nd = d + step + penalty_flat[other]
                if nd < dist[other]:
                    dist[other] = nd; parent[other] = index
                    heapq.heappush(heap, (nd + remaining(x, y), nd, other))
    if VERBOSE:
        reached = np.frombuffer(dist, dtype=np.int32).reshape(L, H, W) < FAR
        progress(f'   search {net!r} width {width} relax {relax} vias {use_vias} rip {rip} extra {extra:.3f}: source {[int(source[k].sum()) for k in range(L)]}, target {[int(target[k].sum()) for k in range(L)]}, '
                 f'via cells {int(via_free.sum())}, reached {[int(reached[k].sum()) for k in range(L)]}, expanded {expanded}, goal {goal >= 0}')
    if goal < 0: return 'no path', None
    path = []; index = goal
    while index >= 0:
        k, cell = divmod(index, size); y, x = divmod(cell, W); path.append((k, x, y)); index = parent[index]
    path.reverse()
    point = lambda node: (round(x0 + (node[1] + 0.5) * g, 4), round(y0 + (node[2] + 0.5) * g, 4))
    steps = []; run = [path[0]]
    def flush(run):
        points = [point(node) for node in run]; keep = [points[0]]
        for i in range(1, len(points) - 1):
            ax, ay = points[i][0] - keep[-1][0], points[i][1] - keep[-1][1]; bx, by = points[i + 1][0] - points[i][0], points[i + 1][1] - points[i][1]
            if abs(ax * by - ay * bx) > 1e-7: keep.append(points[i])
        keep.append(points[-1])
        for p, q in zip(keep, keep[1:]):
            if p != q: steps.append(('seg', layers[run[0][0]], p, q))
    for node in path[1:]:
        if node[0] == run[-1][0]: run.append(node)
        else:
            if walk[run[0][0]]: flush(run)
            steps.append(('via', point(run[-1]), layers[run[-1][0]], layers[node[0]])); run = [node]
    if walk[run[0][0]]: flush(run)
    if not steps: return 'empty path', None
    return 'ok', steps


def debug_picture(window, name, width, relax):
    if not debug_dir or window.too_big: return
    os.makedirs(debug_dir, exist_ok=True)
    for layer in COPPER:
        if layer in PLANE_LAYERS: continue
        picture = np.full((window.H, window.W, 3), 255, dtype=np.uint8)
        picture[window.soft(layer, width / 2, relax)] = (255, 225, 170)
        picture[window.hard(layer, width / 2, relax)] = (205, 205, 205)
        picture[window.soft_base[layer] + base_clearance <= 0] = (200, 120, 0)
        picture[window.hard_base[layer] + base_clearance <= 0] = (80, 80, 80)
        picture[window.source[layer]] = (0, 160, 0); picture[window.target[layer]] = (220, 0, 0)
        Image.fromarray(picture).save(os.path.join(debug_dir, f'{name}_{layer}.png'))


def attempts_for(cls, class_w, pour_to_pour, depth, net=None):
    """(width, base clearance relaxation, strict distances, vias, rip-up) in the order they are tried"""
    high = cls in HIGH_VOLTAGE; may_rip = depth < MAX_DEPTH
    floor = min(class_w, HIGH_VOLTAGE_WIDTH_FLOOR if high else POWER_WIDTH_FLOOR if cls in POWER_CLASSES else WIDTH_FLOOR)   # a class may be narrower than the floor of its group
    modes = (True, 'mid', False) if cls in STRICT_CLASSES else (False,)
    if pour_to_pour:
        widest = trunk_rule[net][0] if net in trunk_rule else POUR_BRIDGE_WIDTHS[0]; neck = trunk_rule[net][1] if net in trunk_rule else 1.2
        widths = sorted({w for w in POUR_BRIDGE_WIDTHS + list(trunk_rule.get(net, ())[:2]) if class_w - 1e-9 <= w <= widest + 1e-9}, reverse=True) or [class_w]
        out = []
        for group in ([w for w in widths if w >= neck - 1e-9], [w for w in widths if w < neck - 1e-9]):   # at least the neck width first, with an array if it has to be
            out += [(w, 0.0, strict, False, rip, 0) for strict in modes for w in group for rip in ((False, True) if may_rip else (False,))]
            out += [(w, 0.0, strict, True, rip, count) for strict in modes for count in (3, 2) for w in group for rip in ((False, True) if may_rip else (False,))]
        return out
    widths = sorted({round(w, 3) for w in (class_w, class_w * 0.75, class_w * 0.5, 0.2, floor) if floor - 1e-9 <= w <= class_w + 1e-9}, reverse=True)
    if depth > 0:   # a ripped net is laid again: a short list; a thin node of a divider / snubber chain may change the layer to get back across the track that took its place
        hop = [(widths[0], 0.0, strict, True, False, 0) for strict in modes] if high and class_w <= RIPPABLE_NODE_WIDTH + 1e-9 else []
        out = [(widths[0], 0.0, strict, not high, False, 0) for strict in modes] + hop + ([(widths[-1], 0.0, False, not high, False, 0)] if len(widths) > 1 else [])
        return out + ([(widths[0], 0.0, False, not high, True, 0)] if may_rip else [])
    out = []
    for strict in modes:
        out += [(w, 0.0, strict, not high, False, 0) for w in widths]
        if high: out += [(widths[0], 0.0, strict, True, False, 0)] + ([(widths[-1], 0.0, strict, True, False, 0)] if len(widths) > 1 else [])   # a low-current branch may change the layer through a via
    if may_rip:
        for strict in modes:
            out += [(widths[0], 0.0, strict, not high, True, 0)]
            if len(widths) > 1: out.append((widths[-1], 0.0, strict, not high, True, 0))
            if high: out.append((widths[-1], 0.0, strict, True, True, 0))
    if not high and relax_most > 0: out.append((widths[-1], relax_most, False, True, False, 0))   # below the rule values only when the rip-up found nothing either
    return out


def lay(net, steps, width, via_diameter, cluster=0):
    for step in steps:
        if step[0] == 'seg': add_item(Item('track', net, [step[1]], LineString([step[2], step[3]]).buffer(width / 2, 8), ends=(step[2], step[3]), width=width))
        elif not cluster: add_item(Item('via', net, list(COPPER), Point(step[1]).buffer(via_diameter / 2, 16), through=True, ends=(step[1],), size=via_diameter))
        else:   # the vias of an array are locked like those of the trunk router; the hole diameter is kept in "width"
            points, ties = array_copper(step[1], cluster)
            for point in points: add_item(Item('via', net, list(COPPER), Point(point).buffer(ARRAY_VIA / 2, 16), through=True, locked=True, ends=(point,), width=ARRAY_DRILL, size=ARRAY_VIA))
            for layer in sorted({step[2], step[3]} - set(PLANE_LAYERS)):
                for a, b in ties: add_item(Item('track', net, [layer], LineString([a, b]).buffer(ARRAY_VIA / 2, 8), ends=(a, b), width=ARRAY_VIA))
    rebuild_tree()


statistics = collections.Counter()


def onto_array(net, steps):
    """a power track that ends on one via of an array of its net goes on to the middle of the vias around that end, so that all of them lie in the end of the
    track (12-07: the track stopped at the first via of a 2 x 2 array; that via carried 2.2 A of 4 A, the others hung on the thin ties of the array)"""
    out = list(steps)
    for at_start in (True, False):
        step = out[0] if at_start else out[-1]
        if step[0] != 'seg': continue
        end = step[2] if at_start else step[3]
        block = [items[i].geom.centroid for i in nearby(Point(end).buffer(2.0 * ARRAY_PITCH)) if items[i].alive and items[i].net == net and items[i].kind == 'via' and items[i].locked]
        block = [c for c in block if c.distance(Point(end)) < 2.0 * ARRAY_PITCH]
        if len(block) < 3 or min(c.distance(Point(end)) for c in block) > ARRAY_PITCH: continue
        middle = (round(sum(c.x for c in block) / len(block), 4), round(sum(c.y for c in block) / len(block), 4))
        if math.dist(end, middle) < 0.05: continue
        if at_start: out.insert(0, ('seg', step[1], middle, end))
        else: out.append(('seg', step[1], end, middle))
    return out


def try_joint(net, part_a, part_b, shape_a, shape_b, depth, record):
    """one joint between two components of a net; True when the copper is laid (and, after a rip-up, every ripped net has its connections back)"""
    cls = class_of(net); class_w = class_width.get(cls, 0.25); via_diameter = class_via.get(cls, (0.6, 0.3))[0]
    distance = shape_a.distance(shape_b)
    first, second, shape_first, shape_second = (part_a, part_b, shape_a, shape_b) if len(part_a) <= len(part_b) else (part_b, part_a, shape_b, shape_a)
    pour_to_pour = has_pour(part_a) and has_pour(part_b)
    reasons = []; windows = {}
    def window_for(g, strict, margin):
        key = (g, strict, margin)
        if key not in windows: windows[key] = Window(net, first, second, shape_first, shape_second, g, strict, margin, pour_to_pour)
        return windows[key]
    plan = attempts_for(cls, class_w, pour_to_pour, depth, net)
    if depth == 0 and not pour_to_pour and cls not in HIGH_VOLTAGE and cls not in POWER_CLASSES and distance <= SHORT_STRETCH: plan.append((SHORT_WIDTH_FLOOR, relax_most, False, True, False, 0))   # a very short stretch: the thinnest track
    widest, narrowest = max(entry[0] for entry in plan), min(entry[0] for entry in plan if entry[0] >= WIDTH_FLOOR - 1e-9)
    for margin in (WINDOW_MARGINS if depth == 0 else WINDOW_MARGINS[:REJOIN_MARGINS]):   # a ripped net is laid again inside the small window; REJOIN_MARGINS 2: the middle one too
        if margin == WINDOW_MARGINS[-1] and distance < 15.0 and len(WINDOW_MARGINS) > 2: continue   # the whole board only for a long joint
        for position, (width, relax, strict, use_vias, rip, cluster) in enumerate(plan):
            if time.time() - started > TIME_LIMIT: reasons.append('time limit'); break
            if margin == WINDOW_MARGINS[1] and rip: continue
            if margin == WINDOW_MARGINS[-1] and len(WINDOW_MARGINS) > 2 and (relax or width not in (widest, narrowest)): continue   # whole board: a short list
            g = 0.05 if width < 0.6 else 0.1
            window = window_for(g, strict, margin)
            if window.too_big and g < 0.1: window = window_for(0.1, strict, margin)
            if window.too_big: reasons.append('window too big'); continue
            prefer = []
            if cls in STRICT_CLASSES and strict is not True:
                prefer = [(window_for(window.g, True, margin), 1)] + ([(window_for(window.g, 'mid', margin), 6)] if not strict else [])
                prefer = [(wanted, level) for wanted, level in prefer if not wanted.too_big]
            for extra in (0.25 * window.g, 0.6 * window.g, window.g):
                status, steps = search(window, width, relax, use_vias, rip, extra, prefer, cluster)
                if status != 'ok': reasons.append(status + (' (rip-up)' if rip else '')); break
                if pour_to_pour:
                    longer = onto_array(net, steps)
                    if len(longer) != len(steps) and exact_conflicts(net, longer, width, via_diameter, relax, strict, cluster) == (0, set()): steps = longer
                if width < WIDTH_FLOOR - 1e-9 and sum(math.dist(s[2], s[3]) for s in steps if s[0] == 'seg') > SHORT_STRETCH: reasons.append('thin track too long'); break
                fixed, soft = exact_conflicts(net, steps, width, via_diameter, relax, strict, cluster)
                if fixed or (soft and not rip): reasons.append('exact check failed'); continue
                closer = exact_conflicts(net, steps, width, via_diameter, relax, True, cluster) if cls in STRICT_CLASSES and strict is not True else (0, set())
                mark = len(journal); ripped_nets = collections.Counter(items[i].net for i in soft)
                before = {other: len(components(other)) for other in ripped_nets}
                for i in soft: remove_item(i)
                lay(net, steps, width, via_diameter, cluster)
                restored = True
                for other in sorted(ripped_nets):
                    while len(components(other)) > before[other]:
                        if not join_once(other, depth + 1, None): restored = False; break
                    if not restored: break
                if not restored:
                    undo_to(mark); reasons.append('ripped net could not be joined again'); statistics['rip-ups undone'] += 1
                    break   # a larger margin would find the same path again: next attempt
                via_count = sum(1 for s in steps if s[0] == 'via')
                to_edge = min(outline.boundary.distance(shape) for s in steps for shape, on in step_shapes(s, width, via_diameter, cluster)) if outline is not None else EDGE_CLEARANCE
                if soft: statistics['rip-ups kept'] += 1; statistics['items ripped'] += len(soft)
                if record is not None:
                    record.update({'width': round(width, 3), 'class_width': class_w, 'clearance_relaxed_by': relax, 'strict_distances': strict, 'vias': via_count,
                                   'length': round(sum(math.dist(s[2], s[3]) for s in steps if s[0] == 'seg'), 1), 'distance': round(distance, 1),
                                   'layers': sorted({s[1] for s in steps if s[0] == 'seg'}), 'from': describe(first), 'to': describe(second),
                                   'start': steps[0][2] if steps[0][0] == 'seg' else steps[0][1], 'ripped': dict(ripped_nets),
                                   'below_class': bool(width < class_w - 1e-9 or relax > 0 or (via_count and cls in HIGH_VOLTAGE and not cluster) or to_edge < EDGE_CLEARANCE - 0.003
                                                       or (pour_to_pour and net in trunk_rule and width < trunk_rule[net][1] - 1e-9)),
                                   'between_pours': pour_to_pour, 'trunk_neck_width': trunk_rule[net][1] if net in trunk_rule else None, 'via_array': cluster,
                                   'to_board_edge': round(to_edge, 2),
                                   'plain_distances': bool(closer[0] or closer[1])})
                return True
        windows.clear()
    if record is not None:
        record.update({'failed': collections.Counter(reasons).most_common(6), 'distance': round(distance, 1), 'from': describe(first), 'to': describe(second)})
        if debug_dir and depth == 0:
            debug_picture(window_for(0.05 if class_w < 0.6 else 0.1, False, WINDOW_MARGINS[0]), re.sub(r'[^A-Za-z0-9]+', '_', net) + f'_{int(distance * 10)}', class_w, 0.0)
    return False


def candidates_of(net, given_up=None):
    """the pairs of components of a net that could be joined, nearest first: (distance, parts i, parts j, shape i, shape j, key of the pair)"""
    parts = components(net)
    if len(parts) < 2: return []
    shapes = [unary_union(joint_geoms(part)) for part in parts]; poured = [has_pour(part) for part in parts]
    power_shapes = [unary_union(joint_geoms(part, None, True)) if poured[i] else None for i, part in enumerate(parts)]
    keys = [min(part) for part in parts]   # a component is known by its lowest item
    out = []
    for i in range(len(parts)):
        for j in range(i + 1, len(parts)):
            pair = (net, min(keys[i], keys[j]), max(keys[i], keys[j]), len(parts[i]) + len(parts[j]))
            if given_up is not None and pair in given_up: continue
            shape_i, shape_j = (power_shapes[i], power_shapes[j]) if poured[i] and poured[j] else (shapes[i], shapes[j])
            out.append((shape_i.distance(shape_j), parts[i], parts[j], shape_i, shape_j, pair))
    return sorted(out, key=lambda c: c[0])


def join_once(net, depth, entry, given_up=None, limit=None):
    """one more joint in a net: the nearest pairs of components first; True when one was made"""
    for distance, part_a, part_b, shape_a, shape_b, pair in candidates_of(net, given_up)[:limit or (4 if depth == 0 else 2)]:
        record = {} if entry is not None else None
        made = try_joint(net, part_a, part_b, shape_a, shape_b, depth, record)
        if entry is not None: entry['joints'].append(record)
        if made: return True
        if given_up is not None: given_up.add(pair)
    return False


def tidy(value): return f'{value:.4f}'.rstrip('0').rstrip('.')


rebuild_tree()
report = {'nets': {}, 'pours': [], 'repairs': [], 'summary': {}}

# ---- tracks and vias laid by hand first (--hand FILE of the data repository). 12-07: the routers lay what their costs prefer; a reviewer who looks at one net
# sees a better way (a branch joined to the far pad of its net instead of the near one, 155 mm for 37). Such a way is written down point by point:
#   [{"net": N, "layer": "F.Cu", "width": 0.3, "points": [[x, y], [x, y], ...], "why": ".."}, {"net": N, "via": [x, y], "why": ".."}, ...]
# Every entry is checked on the true shapes with the strict distances like a joint of the router (exact_conflicts, isolation across the layers included). An
# entry that is too close to anything is NOT laid: the report says to what, how far and how far it should be, and the router joins the net as usual.
hand_routes = json.load(open(arg('--hand'), encoding='utf-8')) if arg('--hand') and os.path.exists(arg('--hand')) else []
hand_report = []
for entry in hand_routes:
    net = entry['net']
    if only_nets and net not in only_nets: continue
    via_diameter = class_via.get(class_of(net), (0.6, 0.3))[0]; width = float(entry.get('width') or class_width.get(class_of(net), 0.25))
    steps = [('via', tuple(entry['via']))] if 'via' in entry else [('seg', entry['layer'], tuple(a), tuple(b)) for a, b in zip(entry['points'], entry['points'][1:])]
    # "distances": "preferred" (default) | "middle" | "floor": which distances the entry has to keep; the floor is the rule value, said with its reason in "why"
    strict = {'floor': False, 'middle': 'mid'}.get(entry.get('distances'), True)
    fixed, soft = exact_conflicts(net, steps, width, via_diameter, 0.0, strict)
    record = {'net': net, 'what': 'via' if 'via' in entry else '%s %.2f mm, %d points' % (entry['layer'], width, len(entry['points'])), 'laid': not fixed and not soft,
              'distances': entry.get('distances', 'preferred')}
    if record['laid']: lay(net, steps, width, via_diameter); statistics['hand routes laid'] += 1
    else:   # what it is too close to: the five worst
        found = []
        for shape, on in (pair for step in steps for pair in step_shapes(step, width, via_diameter, 0)):
            for i in nearby(shape.buffer(largest_clearance + 0.1)):
                it = items[i]
                if not it.alive or it.net == net: continue
                need = clearance_of(net, it.net, strict); other_layer = not (on & set(it.layers)) or (it.kind == 'zone' and it.layers[0] in PLANE_LAYERS)
                if other_layer and need < ISOLATION: continue
                if other_layer: need -= ACROSS_SLACK
                distance = shape.distance(it.geom)
                if distance < need - 0.001: c = shape.centroid; found.append((round(distance - need, 2), it.net or it.kind, it.kind, it.layers[0], round(distance, 2), round(need, 2), round(c.x, 1), round(c.y, 1)))
            if any(shape.distance(hole) < HOLE_CLEARANCE - 0.003 for hole in holes): found.append((-9.0, 'hole', 'hole', '', 0.0, HOLE_CLEARANCE, 0, 0))
            if outline is not None and not shape.within(outline.buffer(-edge_floor(class_of(net)) + 0.003)): found.append((-9.0, 'board edge', 'edge', '', 0.0, edge_floor(class_of(net)), 0, 0))
        record['too_close_to'] = [dict(zip(('short_by', 'net', 'kind', 'layer', 'distance', 'needed', 'x', 'y'), row)) for row in sorted(set(found))[:5]]; statistics['hand routes refused'] += 1
    hand_report.append(record)
if hand_routes:
    report['hand_routes'] = hand_report
    print('rescue: hand routes asked %d, laid %d, refused %d' % (len(hand_report), statistics['hand routes laid'], statistics['hand routes refused']))
if '--hand-only' in sys.argv: only_nets = {'(no net: only the tracks by hand are laid, a sample of seconds)'}

# ---- pours of the open nets first: foreign tracks / vias inside the outline of a pour cut it at the refill (a via of a low-voltage net with its clearance
# halo is enough to sever a trunk). They are taken out, the fill is predicted without them and their nets are joined again; undone when one of them does
# not get its connections back. The next refill of the real filler decides; the prediction only has to be good enough for the joints of this run.
def predicted_fill(net, layer, shape, zone_clearance=0.0, zone_min_width=0.25, ignore=None):
    """the copper the zone filler leaves of a pour outline; ignore(item) = True leaves an item out (layout_audit.py: the pour as planned, before the routing)"""
    cls = class_of(net); cut = []
    for index in nearby(shape.buffer(max(largest_clearance, zone_clearance))):
        it = items[index]
        if not it.alive or it.net == net or layer not in it.layers or it.kind == 'zone': continue
        if ignore is not None and ignore(it): continue
        cut.append(it.geom.buffer(max(clearance_of(net, it.net), zone_clearance) + 0.02, 8))
    cut += [hole.buffer(max(HOLE_CLEARANCE, zone_clearance)) for hole in holes if hole.distance(shape) < 1.0]
    fill = shape.difference(unary_union(cut)) if cut else shape
    if outline is not None: fill = fill.intersection(outline.buffer(-max(edge_floor(cls), zone_clearance)))
    fill = fill.buffer(-zone_min_width / 2 - 0.005, 8).buffer(zone_min_width / 2 + 0.005, 8)   # the filler drops what is thinner than the minimum width
    pieces = [piece for piece in ([fill] if fill.geom_type == 'Polygon' else list(getattr(fill, 'geoms', []))) if piece.geom_type == 'Polygon' and piece.area > 0.2]
    own = [items[index] for index in net_items[net] if items[index].alive and items[index].kind != 'zone' and layer in items[index].layers]
    return [piece for piece in pieces if any(piece.intersects(it.geom) for it in own)]   # an island without a pad or via of the net is removed by the filler


def pour_pieces(net, layer, shape, zone_clearance=0.0, zone_min_width=0.25):
    """(pieces of the predicted fill, True when every pad / via of the net that touches the outline sits on the same piece)"""
    pieces = predicted_fill(net, layer, shape, zone_clearance, zone_min_width)
    anchors = [items[index].geom for index in net_items[net] if items[index].alive and items[index].kind in ('pad', 'via') and layer in items[index].layers and items[index].geom.intersects(shape)]
    hit = {next((k for k, piece in enumerate(pieces) if piece.intersects(anchor)), None) for anchor in anchors}
    return pieces, len(hit) <= 1 and None not in hit


transaction += 1   # the items of the board belong to step 0: from here on they may be taken out
CLEAR_EVERY_POUR = (os.environ.get('RESCUE_CLEAR_POURS') or '') == 'all'   # also the pours that are whole: foreign copper inside a trunk narrows it (current density)
for net, zone_name, layer, shape, zone_clearance, zone_min_width in zone_outlines:
    if only_nets and net not in only_nets: continue
    if not CLEAR_EVERY_POUR and (net not in open_nets or len(components(net)) < 2): continue
    reach_of = lambda it: max(clearance_of(net, it.net), zone_clearance) + 0.02
    def foreign(index, reach):
        it = items[index]
        return it.alive and it.kind in ('track', 'via') and not it.locked and it.net != net and layer in it.layers and it.geom.distance(shape) < reach(it)
    intruders = [index for index in nearby(shape) if foreign(index, lambda it: 1e-6)]   # inside the outline
    pieces, whole = pour_pieces(net, layer, shape, zone_clearance, zone_min_width)
    if not intruders and whole: continue
    transaction += 1; mark = len(journal); before = {}; before_own = len(components(net)); taken = []
    def take_out(index):
        before.setdefault(items[index].net, len(components(items[index].net))); remove_item(index); taken.append(index)
    for index in intruders: take_out(index)
    rebuild_tree(); pieces, whole = pour_pieces(net, layer, shape, zone_clearance, zone_min_width)
    tried = set(); extra = []
    def put_back(index):
        journal.remove(('remove', index)); items[index].alive = True; taken.remove(index)
    while not whole and len(extra) < 40:
        # still in pieces: something next to the outline cuts through with its clearance. Take out the track / via whose clearance area lies closest to the two largest pieces
        near_by = [index for index in nearby(shape.buffer(max(largest_clearance, zone_clearance))) if index not in tried and foreign(index, reach_of)]
        if not near_by or len(pieces) < 2: break
        first, second = sorted(pieces, key=lambda piece: -piece.area)[:2]
        def gap(index):
            area = items[index].geom.buffer(reach_of(items[index]), 8)
            return (round(area.distance(first) + area.distance(second), 2), -area.intersection(shape).area)
        pick = min(near_by, key=gap); tried.add(pick); extra.append(pick)
        take_out(pick); rebuild_tree(); pieces, whole = pour_pieces(net, layer, shape, zone_clearance, zone_min_width)
    if extra and not whole:   # something fixed cuts the pour (a pad, a locked array): what was taken out next to the outline for nothing goes back
        for pick in extra: put_back(pick)
        rebuild_tree(); pieces, whole = pour_pieces(net, layer, shape, zone_clearance, zone_min_width)
    elif extra:               # whole: put back what was not needed for it
        for pick in reversed(extra[:-1]):
            put_back(pick); rebuild_tree()
            if not pour_pieces(net, layer, shape, zone_clearance, zone_min_width)[1]: take_out(pick); rebuild_tree()
        pieces, whole = pour_pieces(net, layer, shape, zone_clearance, zone_min_width)
    if not taken: continue   # nothing to take out: the fill of the board file (made by the real filler) stays the truth, the joints below bridge the gap
    for index in list(net_items[net]):
        if items[index].alive and items[index].kind == 'zone' and items[index].ref == zone_name and items[index].layers == [layer]: remove_item(index)
    for piece in pieces: add_item(Item('zone', net, [layer], piece, zone_name))
    rebuild_tree()
    entry = {'pour_of': net, 'layer': layer, 'taken_out': len(taken), 'nets_laid_again': len(before), 'whole_again': whole, 'joints': []}; restored = len(components(net)) <= before_own
    for other in sorted(before):
        given_up = set()
        while restored and len(components(other)) > before[other]:
            if time.time() - started > TIME_LIMIT or not join_once(other, 0, entry, given_up): restored = False
        if not restored: break
    if restored: statistics['pours cleared'] += 1; statistics['items taken out of pours'] += len(taken)
    else: undo_to(mark); statistics['pour clearings undone'] += 1
    entry['kept'] = restored; report['pours'].append(entry)
    progress(f'rescue: pour cleared ({len(taken)} items)' if restored else 'rescue: pour clearing undone')

# ---- repairs: tracks / vias that are too close to foreign copper are taken out and their net is joined again (undone when the net does not get its
# connections back): (a) the clearance errors of the DRC file, (b) protective-earth copper closer to the primary side than its safety distance (the
# autorouter only knew the matrix of the stage-1 rule set, which has no row for earth against the low-voltage and the Default class)
REPAIR_TYPES = {'clearance', 'shorting_items', 'tracks_crossing', 'hole_clearance', 'items_not_allowed'}
violating = collections.defaultdict(set); dangling = set(); transaction += 1
if drc_path and os.path.exists(drc_path):
    by_uuid = {it.uuid: index for index, it in enumerate(items) if it.uuid}
    for violation in json.load(open(drc_path, encoding='utf-8')).get('violations', []):
        if violation.get('type') == 'track_dangling': dangling |= {entry.get('uuid') for entry in violation.get('items', [])}
        if violation.get('type') not in REPAIR_TYPES: continue
        found = [by_uuid[entry['uuid']] for entry in violation.get('items', []) if entry.get('uuid') in by_uuid]
        found = sorted((index for index in found if rippable(items[index])), key=lambda index: items[index].kind != 'via')   # the via rather than the track
        if found: violating[items[found[0]].net].add(found[0])
for index, it in enumerate(items):
    if it.kind not in ('track', 'via') or it.locked or class_of(it.net) != 'ProtectiveEarth': continue
    for other_index in nearby(it.geom.buffer(largest_clearance)):
        other = items[other_index]
        if other.net == it.net or not other.net or other.kind == 'zone' or not (set(it.layers) & set(other.layers)): continue   # a pour gives way at the refill
        if it.geom.distance(other.geom) < clearance_of(it.net, other.net) - 0.001: violating[it.net].add(index); break
for net in sorted(violating):
    if only_nets and net not in only_nets: continue
    transaction += 1; mark = len(journal); before = len(components(net))
    for index in violating[net]: remove_item(index)
    rebuild_tree()
    entry = {'net': net, 'class': class_of(net), 'removed': len(violating[net]), 'joints': []}; given_up = set(); restored = True
    while len(components(net)) > before:
        if time.time() - started > TIME_LIMIT or not join_once(net, 0, entry, given_up): restored = False; break
    if restored: statistics['repairs kept'] += 1; statistics['items removed for repair'] += len(violating[net])
    else: undo_to(mark); statistics['repairs undone'] += 1
    entry['kept'] = restored; report['repairs'].append(entry)
    progress(f'rescue: repair {"kept" if restored else "undone"} ({len(violating[net])} items)')

order = []; already = 0
for net in sorted(open_nets):
    if net not in net_items: continue
    count = len(components(net))
    if count < 2: already += 1; continue
    order.append((net, count))
open_before = sum(count - 1 for net, count in order)
progress(f'rescue: {len(order)} nets to join, {open_before} joints needed')
joined = 0
for round_number in (1, 2, 3):   # again while joints are made: a joint that failed may fit after the others moved their copper
    made_this_round = 0; given_up = {net: set() for net, count in order}; nearest = {}
    while time.time() - started < TIME_LIMIT:
        # the shortest open joint of the whole board first: a long branch laid early takes the way out of the short ones. Before all of them the joints between two
        # pours (a trunk at its planned width): the wide joint needs the direct corridor, a thin branch finds a way round it (12-07: a thin branch laid first
        # crossed the only short corridor of a 4 A joint, which then went 70 mm round a connector)
        for net, count in order:
            if net not in nearest:
                found = candidates_of(net, given_up[net]); nearest[net] = (0 if has_pour(found[0][1]) and has_pour(found[0][2]) else 1, found[0][0]) if found else None
        waiting = [(key, net) for net, key in nearest.items() if key is not None]
        if not waiting: break
        key, net = min(waiting)
        entry = report['nets'].setdefault(net, {'class': class_of(net), 'components': dict(order)[net], 'joints': []})
        transaction += 1; mark = len(journal)
        made = join_once(net, 0, entry, given_up[net], limit=1)
        if made:
            joined += 1; made_this_round += 1
            progress(f'rescue: joint made ({joined} of {open_before})')
            touched_nets = {items[index].net for action, index in journal[mark:]}
            for other in touched_nets: nearest.pop(other, None)   # their copper changed (new joint, rip-up and re-lay)
        nearest.pop(net, None)
    if not made_this_round or all(len(components(net)) < 2 for net, count in order): break

# loose ends: (a) copper that hangs on no pad and no pour (the checker counts it as an open connection of its net), (b) a track with a free end, (c) a via that
# joins nothing or sits on one layer only. On the nets that were worked on, that the checker calls open, or where it found a loose end (stubs of the rip-ups,
# leftovers of the autorouter). A loose piece is never the only way between two pads, so taking it out opens nothing.
loose_uuids = set(dangling)
if drc_path and os.path.exists(drc_path):
    for violation in json.load(open(drc_path, encoding='utf-8')).get('violations', []):
        if violation.get('type') == 'via_dangling': loose_uuids |= {entry.get('uuid') for entry in violation.get('items', [])}
touched = {items[index].net for action, index in journal if action == 'remove'} | {it.net for it in items[:original_count] if it.uuid in loose_uuids} | {net for net in open_nets if net in net_items}
if only_nets: touched &= only_nets
def anchored_parts(net):
    """which pads / pours of a net hang together: a clean-up step must leave this as it is"""
    return sorted(sorted(i for i in part if items[i].kind in ('pad', 'zone')) for part in components(net))


for net in sorted(touched):
    for part in components(net, False):
        if any(items[i].kind in ('pad', 'zone') for i in part): continue
        for i in part:
            if items[i].kind in ('track', 'via') and not items[i].locked: remove_item(i); statistics['stubs removed'] += 1
    reference = anchored_parts(net); changed = True; settled = set()
    while changed:
        changed = False
        ids = [i for i in net_items[net] if items[i].alive]; tree = STRtree([items[i].geom for i in ids])
        for position, i in enumerate(ids):
            it = items[i]
            if i in settled or not it.alive or it.locked or it.kind not in ('track', 'via'): continue
            others = [ids[j] for j in tree.query(it.geom) if j != position and items[ids[j]].alive and set(it.layers) & set(items[ids[j]].layers) and it.geom.intersects(items[ids[j]].geom)]
            held = [True, True]
            if it.kind == 'via': loose = len({layer for o in others for layer in items[o].layers}) < 2
            else:
                held = [False, False]
                for o in others:
                    other = items[o]; covers = [other.geom.intersects(Point(end).buffer(0.02)) for end in it.ends]
                    if all(covers) and other.kind == 'track':   # the round end of a neighbour reaches over the whole of a very short track: it holds only the end nearer to its own axis
                        axis = LineString(other.ends); held[0 if axis.distance(Point(it.ends[0])) <= axis.distance(Point(it.ends[1])) else 1] = True
                    else: held = [held[0] or covers[0], held[1] or covers[1]]
                loose = not all(held)
            if not loose and it.uuid not in loose_uuids: continue   # the checker's own list of loose ends is tried too (its test is not exactly this one)
            mark = len(journal); remove_item(i)
            if anchored_parts(net) == reference: changed = True; statistics['stubs removed'] += 1; continue
            undo_to(mark); settled.add(i)
            if it.kind == 'via' and it.uuid in loose_uuids:
                # the checker calls the via loose (it sits on one layer only), yet it holds track ends of that layer together: short pieces from those ends
                # to its centre take its place
                centre = it.ends[0]; pieces = []
                for o in others:
                    other = items[o]
                    if other.kind != 'track': continue
                    end = min(other.ends, key=lambda e: math.dist(e, centre))
                    if 0.005 < math.dist(end, centre) and it.geom.buffer(0.01).contains(Point(end)): pieces.append((other.layers[0], end, other.width))
                if pieces:
                    remove_item(i)
                    for layer, end, width in pieces:
                        settled.add(add_item(Item('track', net, [layer], LineString([end, centre]).buffer(width / 2, 8), ends=((round(end[0], 4), round(end[1], 4)), (round(centre[0], 4), round(centre[1], 4))), width=width)))
                    if anchored_parts(net) == reference: changed = True; statistics['loose vias replaced by track'] += 1
                    else: undo_to(mark)
                continue
            if it.kind != 'track' or all(held): continue   # a via that ties two tracks of one layer together stays; so does a track with nothing free to cut
            # the track is needed, but one end is free: something hangs on its body (a branch that ends on it). Cut it back to the outermost thing that hangs on it
            axis = LineString(it.ends); length = axis.length; marks = []
            for o in others:
                other = items[o]
                inside = [axis.project(Point(end)) for end in (other.ends or ()) if other.kind in ('track', 'via') and it.geom.intersects(Point(end).buffer(0.01))]
                if not inside:
                    common = it.geom.intersection(other.geom)
                    if not common.is_empty: inside = [axis.project(Point(c)) for c in common.convex_hull.exterior.coords] if common.convex_hull.geom_type == 'Polygon' else [axis.project(common.representative_point())]
                marks += inside
            if not marks: continue
            low = 0.0 if held[0] else max(0.0, min(marks)); high = length if held[1] else min(length, max(marks))
            if high - low < 0.01 or high - low > length - 0.05: continue
            p, q = axis.interpolate(low), axis.interpolate(high)
            remove_item(i)
            settled.add(add_item(Item('track', net, list(it.layers), LineString([(p.x, p.y), (q.x, q.y)]).buffer(it.width / 2, 8), ends=((round(p.x, 4), round(p.y, 4)), (round(q.x, 4), round(q.y, 4))), width=it.width)))
            if anchored_parts(net) == reference: changed = True; statistics['tracks cut back'] += 1
            else: undo_to(mark)
    rebuild_tree()

# ---- tidy: clean-ups on every free track of the board, the autorouter's as well as the new ones (12-06 layout-rule review; RESCUE_TIDY=0 switches it off)
#   doubled      a segment that lies wholly on another one of its net (the same segment twice, or a short one on a longer one: what the audit calls a track
#                folded back) goes; so does a segment of no length inside other copper
#   right angles a corner of 90 degrees between two segments becomes two corners of 45 degrees (a chamfer of up to CHAMFER mm), where the diagonal keeps every
#                clearance (the usual rule: 45 degree corners, no acid traps); a corner under a pad or a via stays as it is
#   pad exits    a track that is wider than the surface-mount pad it ends on is narrowed to the pad width inside the pad and for NECK_BEYOND mm outside it (a
#                track wider than its pad pulls the solder mask off the pad and heats the two pads of a small part unevenly)
# Per net: when the pads / pours of the net do not hang together exactly as before, the net is done again with a check after every single change.
TIDY = (os.environ.get('RESCUE_TIDY') or '1') != '0'; CHAMFER = 0.4; NECK_BEYOND = 0.3; STRAIGHTEN = (os.environ.get('RESCUE_STRAIGHTEN') or '1') != '0'
def track_item(net, layer, p, q, width):
    p, q = (round(p[0], 4), round(p[1], 4)), (round(q[0], 4), round(q[1], 4))
    return Item('track', net, [layer], LineString([p, q]).buffer(width / 2, 8), ends=(p, q), width=width)


def tidy_net(net, careful):
    counted = collections.Counter(); reference = anchored_parts(net) if careful else None
    def keep(mark, what):
        if careful and anchored_parts(net) != reference: undo_to(mark); return False
        counted[what] += 1; return True
    def free_tracks(): return [i for i in net_items[net] if items[i].alive and items[i].kind == 'track' and not items[i].locked]
    # doubled segments
    ids = [i for i in net_items[net] if items[i].alive]; tree = STRtree([items[i].geom for i in ids])
    for position, i in enumerate(ids):
        it = items[i]
        if not it.alive or it.kind != 'track' or it.locked: continue
        dot = math.dist(*it.ends) < 0.01
        for j in tree.query(it.geom):
            other = items[ids[j]]
            if j == position or not other.alive or not (set(other.layers) & set(it.layers)): continue
            if other.kind != 'track' and not dot: continue
            if other.kind == 'track' and (other.width < it.width - 1e-6 or (math.dist(*other.ends) < 0.01 and not dot)): continue
            if other.geom.buffer(0.002).contains(it.geom):
                mark = len(journal); remove_item(i); keep(mark, 'doubled segments removed'); break
    # right angles
    anchors = [items[i].geom for i in net_items[net] if items[i].alive and items[i].kind in ('pad', 'via')]
    anchor_tree = STRtree(anchors) if anchors else None
    def on_anchor(point): return anchor_tree is not None and any(anchors[j].distance(point) < 0.01 for j in anchor_tree.query(point.buffer(0.02)))
    own_smd = [items[i] for i in net_items[net] if items[i].alive and items[i].kind == 'pad' and not items[i].through]
    pad_tree = STRtree([pad.geom for pad in own_smd]) if own_smd else None
    def in_small_pad(point, layer): return pad_tree is not None and any(layer in own_smd[j].layers and own_smd[j].geom.distance(point) < 0.01 for j in pad_tree.query(point.buffer(0.02)))
    # staircases: the grid search leaves a way that is not a multiple of 45 degrees as a row of short steps. A run of three or more short segments (no pad, via
    # or junction inside) becomes one straight piece plus one diagonal piece between the same two points, where that keeps every distance and comes no
    # closer to the board edge; the first segment at a pad stays as it is (the exit of the pad)
    def straighten():
        ends_at = collections.defaultdict(list)
        for index in net_items[net]:
            it = items[index]
            if it.alive and it.kind == 'track' and math.dist(*it.ends) >= 0.01:
                for k in (0, 1): ends_at[(it.layers[0], round(it.ends[k][0], 3), round(it.ends[k][1], 3))].append((index, k))
        def onward(index, k):   # the segment that goes on at end k (and its far end), or None where the chain ends: pad, via, junction, another width, locked
            it = items[index]; group = ends_at[(it.layers[0], round(it.ends[k][0], 3), round(it.ends[k][1], 3))]
            if len(group) != 2 or on_anchor(Point(it.ends[k])): return None
            (ia, ka), (ib, kb) = group; nxt, nk = (ib, kb) if ia == index else (ia, ka)
            if nxt == index or items[nxt].locked or abs(items[nxt].width - it.width) > 1e-6: return None
            return nxt, 1 - nk
        done = set()
        for index in free_tracks():
            it = items[index]
            if index in done or not it.alive or math.dist(*it.ends) < 0.01: continue
            starts = [k for k in (0, 1) if onward(index, k) is None]
            if not starts: continue
            chain = [index]; points = [it.ends[starts[0]], it.ends[1 - starts[0]]]; current, k = index, 1 - starts[0]
            while True:
                step = onward(current, k)
                if step is None or step[0] in chain: break
                current, k = step; chain.append(current); points.append(items[current].ends[k])
            done.update(chain)
            if len(chain) < 3: continue
            layer, width = it.layers[0], it.width
            low, high = 1, len(chain) - 1; i = low   # the first and the last segment of a chain stay: the exit of a pad / via, the arm of a junction
            foreign = [(x, y) for (end_layer, x, y), group in ends_at.items() if end_layer == layer and any(member not in chain for member, _ in group)]   # ends of other tracks: one that sits on the middle of a segment is a T-junction
            def turn(u, v):
                lu, lv = math.hypot(*u), math.hypot(*v)
                return 0.0 if lu < 1e-9 or lv < 1e-9 else math.degrees(math.acos(max(-1.0, min(1.0, (u[0] * v[0] + u[1] * v[1]) / (lu * lv)))))
            def direction(p, q): return (q[0] - p[0], q[1] - p[1])
            while i <= high - 3:
                accepted = None
                for span in (60, 40, 24, 12, 8, 6, 4, 3):
                    j = min(high, i + span)
                    if j - i < 3 or sum(math.dist(points[s], points[s + 1]) for s in range(i, j)) / (j - i) > 1.0: continue
                    a, b = points[i], points[j]; dx, dy = b[0] - a[0], b[1] - a[1]; diagonal = min(abs(dx), abs(dy))
                    sx, sy = math.copysign(1.0, dx), math.copysign(1.0, dy); rest = (dx - sx * diagonal, dy - sy * diagonal)
                    if math.hypot(dx, dy) < 0.05: continue
                    ways = [[a, b]] if diagonal < 0.02 or math.hypot(*rest) < 0.02 else [[a, (a[0] + rest[0], a[1] + rest[1]), b], [a, (a[0] + sx * diagonal, a[1] + sy * diagonal), b]]
                    old_way = LineString(points[i:j + 1]); ways.sort(key=lambda way: max(old_way.distance(Point(p)) for p in way))   # the one nearer to the old way first
                    if outline is not None and old_way.distance(outline.boundary) < EDGE_NEAR + 0.2: continue   # a run at a pinch point beside the board edge stays as it was laid
                    minx, miny, maxx, maxy = old_way.bounds
                    if any(minx - 0.05 <= x <= maxx + 0.05 and miny - 0.05 <= y <= maxy + 0.05 and old_way.distance(Point(x, y)) < 0.02 and math.dist((x, y), a) > 0.02 and math.dist((x, y), b) > 0.02 for x, y in foreign): continue   # a branch hangs on this run
                    for way in ways:
                        if outline is not None and LineString(way).distance(outline.boundary) < min(EDGE_PREFERRED, old_way.distance(outline.boundary)) - 1e-6: continue
                        # no sharper bend at the two ends than a 45 degree one (or than the one that was there)
                        if turn(direction(points[i - 1], a), direction(way[0], way[1])) > max(45.5, turn(direction(points[i - 1], a), direction(a, points[i + 1])) + 0.5): continue
                        if turn(direction(way[-2], way[-1]), direction(b, points[j + 1])) > max(45.5, turn(direction(points[j - 1], b), direction(b, points[j + 1])) + 0.5): continue
                        fixed, soft = exact_conflicts(net, [('seg', layer, way[s], way[s + 1]) for s in range(len(way) - 1)], width + 0.04, 0.6, 0.0, True)
                        if fixed or soft: continue
                        mark = len(journal)
                        for s in range(i, j): remove_item(chain[s])
                        for s in range(len(way) - 1): add_item(track_item(net, layer, way[s], way[s + 1], width))
                        if keep(mark, 'staircases straightened'): accepted = j; counted['staircase segments replaced'] += j - i
                        break
                    if accepted: break
                i = accepted if accepted else i + 1
    if STRAIGHTEN: straighten()
    for sweep in range(3):
        changed = False; ends_at = collections.defaultdict(list)
        for index in net_items[net]:
            it = items[index]
            if it.alive and it.kind == 'track' and math.dist(*it.ends) >= 0.01:
                for k in (0, 1): ends_at[(it.layers[0], round(it.ends[k][0], 3), round(it.ends[k][1], 3))].append((index, k))
        for (layer, x, y), group in ends_at.items():
            if len(group) != 2: continue
            (ia, ka), (ib, kb) = group; a, b = items[ia], items[ib]
            if ia == ib or not (a.alive and b.alive) or a.locked or b.locked or abs(a.width - b.width) > 1e-6: continue
            corner = a.ends[ka]; far_a, far_b = a.ends[1 - ka], b.ends[1 - kb]
            if on_anchor(Point(corner)): continue
            la, lb = math.dist(corner, far_a), math.dist(corner, far_b)
            ua = ((far_a[0] - corner[0]) / la, (far_a[1] - corner[1]) / la); ub = ((far_b[0] - corner[0]) / lb, (far_b[1] - corner[1]) / lb)
            if abs(ua[0] * ub[0] + ua[1] * ub[1]) >= 0.02: continue
            for cut in (min(CHAMFER, la / 2.5, lb / 2.5), min(CHAMFER, la / 2.5, lb / 2.5) / 2):
                if cut < 0.15: pa = None; break
                pa = (corner[0] + cut * ua[0], corner[1] + cut * ua[1]); pb = (corner[0] + cut * ub[0], corner[1] + cut * ub[1])
                if not (in_small_pad(Point(pa), layer) or in_small_pad(Point(pb), layer)): break   # else the diagonal would start inside a pad: a diagonal pad exit
            else: pa = None
            if pa is None: continue
            fixed, soft = exact_conflicts(net, [('seg', layer, pa, pb)], a.width + 0.04, 0.6, 0.0, False)   # a little wider than it is: the diagonal adds copper on the inside
            if fixed or soft: continue
            mark = len(journal); remove_item(ia); remove_item(ib)
            add_item(track_item(net, layer, pa, far_a, a.width)); add_item(track_item(net, layer, pb, far_b, b.width)); add_item(track_item(net, layer, pa, pb, a.width))
            if keep(mark, 'corners chamfered'): changed = True
        if not changed: break
    # pad exits
    for index in (free_tracks() if own_smd else []):
        it = items[index]
        if math.dist(*it.ends) < 0.01: continue
        for k in (0, 1):
            end, other = it.ends[k], it.ends[1 - k]; spot = Point(end)
            pad = next((own_smd[j] for j in pad_tree.query(spot.buffer(0.02)) if set(own_smd[j].layers) & set(it.layers) and own_smd[j].geom.buffer(0.01).contains(spot)), None)
            if pad is None: continue
            minx, miny, maxx, maxy = pad.geom.bounds; small = min(maxx - minx, maxy - miny)
            if it.width <= small + 0.02: continue
            narrow = max(math.floor(small * 20 + 1e-6) / 20, WIDTH_FLOOR); axis = LineString([end, other]); whole = axis.length
            reach = whole - axis.difference(pad.geom).length + NECK_BEYOND
            mark = len(journal); remove_item(index)
            if reach >= whole - 0.2: add_item(track_item(net, it.layers[0], end, other, narrow))
            else:
                middle = axis.interpolate(reach); middle = (middle.x, middle.y)
                add_item(track_item(net, it.layers[0], end, middle, narrow)); add_item(track_item(net, it.layers[0], middle, other, it.width))
            keep(mark, 'pad exits narrowed')
            break
    return counted


if TIDY:
    rebuild_tree()
    free_nets = sorted({it.net for it in items if it.alive and it.kind == 'track' and not it.locked and it.net and (not only_nets or it.net in only_nets)})
    for tidy_round in range(3):   # again over all nets: a corner whose diagonal came too close to the corner of a neighbour fits once the neighbour is chamfered
        chamfered_before = statistics['corners chamfered']
        for net in free_nets:
            mark = len(journal); reference = anchored_parts(net); counted = tidy_net(net, False)
            if counted and anchored_parts(net) != reference:
                undo_to(mark); counted = tidy_net(net, True); statistics['tidy: nets done change by change'] += 1
                if anchored_parts(net) != reference: undo_to(mark); counted = {}; statistics['tidy: nets left as they were'] += 1
            statistics.update(counted)
            if counted: rebuild_tree()
        if statistics['corners chamfered'] == chamfered_before: break
    print('rescue: tidy: staircases straightened %d (%d segments replaced), doubled segments removed %d, corners chamfered %d, pad exits narrowed %d; nets done change by change %d, left as they were %d'
          % (statistics['staircases straightened'], statistics['staircase segments replaced'], statistics['doubled segments removed'], statistics['corners chamfered'], statistics['pad exits narrowed'], statistics['tidy: nets done change by change'], statistics['tidy: nets left as they were']))
open_after = sum(len(components(net)) - 1 for net, count in order)

# ---- write the board: ripped tracks / vias out, new ones in
tiny_segments &= dangling   # a zero-length track stays unless the checker calls it a loose end (the autorouter writes one on a via in a pad)
gone = {items[i].uuid for i in range(original_count) if not items[i].alive and items[i].uuid} | tiny_segments
def keep_block(match):
    found = re.search(r'\(uuid "([^"]+)"\)', match.group(0))
    return '' if found and found.group(1) in gone else match.group(0)
body = re.sub(r'\n\t\((?:segment|via)\n(?:\t\t[^\n]*\n)+?\t\)', keep_block, text) if gone else text
added_text = []
for it in items[original_count:]:
    if not it.alive: continue
    if it.kind == 'track':
        added_text.append(f'\t(segment\n\t\t(start {tidy(it.ends[0][0])} {tidy(it.ends[0][1])})\n\t\t(end {tidy(it.ends[1][0])} {tidy(it.ends[1][1])})\n\t\t(width {tidy(it.width)})\n\t\t(layer "{it.layers[0]}")\n\t\t(net "{it.net}")\n\t\t(uuid "{uuid.uuid4()}")\n\t)')
    elif it.kind == 'via':
        lock = '\t\t(locked yes)\n' if it.locked else ''
        added_text.append(f'\t(via\n\t\t(at {tidy(it.ends[0][0])} {tidy(it.ends[0][1])})\n\t\t(size {tidy(it.size)})\n\t\t(drill {tidy(it.width or class_via.get(class_of(it.net), (0.6, 0.3))[1])})\n\t\t(layers "{COPPER[0]}" "{COPPER[-1]}")\n{lock}\t\t(net "{it.net}")\n\t\t(uuid "{uuid.uuid4()}")\n\t)')
open(out_path, 'w', encoding='utf-8').write(body.rstrip()[:-1].rstrip() + ('\n' + '\n'.join(added_text) if added_text else '') + '\n)\n')
all_joints = [joint for entry in list(report['nets'].values()) + [step for step in report['repairs'] + report['pours'] if step['kept']] for joint in entry['joints']]
below_class = sum(1 for joint in all_joints if joint.get('below_class'))
failed = sum(1 for joint in all_joints if 'failed' in joint)
plain = sum(1 for joint in all_joints if joint.get('plain_distances'))
report['summary'] = {'nets_with_open_connections': len(open_nets), 'joints_needed': open_before, 'joints_made': joined, 'open_after': open_after, 'failed_attempts': failed,
                     'joined_below_class_values': below_class, 'joined_with_plain_distances': plain, 'already_connected': already, 'zero_length_tracks_removed': len(tiny_segments), **statistics, 'seconds': round(time.time() - started)}
if report_path: json.dump(report, open(report_path, 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
print('rescue: joints needed %d, made %d (%d below the class width / base clearance or with a via on a high-voltage branch, %d without the strict distances), still open %d; rip-ups kept %d (items ripped %d), undone %d; repairs kept %d (items taken out %d), undone %d; pours cleared %d (items taken out %d), undone %d; loose pieces removed or cut back %d; %d s'
      % (open_before, joined, below_class, plain, open_after, statistics['rip-ups kept'], statistics['items ripped'], statistics['rip-ups undone'],
         statistics['repairs kept'], statistics['items removed for repair'], statistics['repairs undone'],
         statistics['pours cleared'], statistics['items taken out of pours'], statistics['pour clearings undone'], statistics['stubs removed'] + statistics['tracks cut back'], time.time() - started))
