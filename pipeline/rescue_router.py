"""rescue_router.py BOARD.kicad_pcb OUT.kicad_pcb [--drc DRC.json] [--pro BOARD.kicad_pro] [--matrix MATRIX.json] [--report REPORT.json] [--nets A,B] [--debug DIR]

Completion router for the connections the autorouter leaves open (rule C14; qogir 12-06: the rules are not fixed, a short stretch may use a thinner track,
"but nothing extreme"). Reads the routed board (pads, tracks, vias and the FILLED pours, so the fill must be the rule-aware one), builds the copper
components of every net that has open connections in the DRC file and joins the components of a net, nearest pair first, with a grid router (A*, tracks on
the signal layers, vias) that keeps the clearance matrix to every foreign item. Every found path is checked again on the true shapes before it is written.

Attempts per joint, in this order:
  1. class width with the strict distances, then the plain matrix, in which every cell closer than the strict distance has a price (so the path keeps the
     strict distance wherever there is room). Strict: a net of the Default class is treated like a low-voltage signal against mains and bus copper (the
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
HIGH_VOLTAGE_WIDTH_FLOOR = 0.4; POWER_WIDTH_FLOOR = 0.25
POUR_BRIDGE_WIDTHS = [3.0, 2.0, 1.2, 0.8, 0.6]
EDGE_CLEARANCE = 0.5       # copper to the board edge where there is room; the floor is the value of the project rules (a pinch point may use it, at a price per cell)
HOLE_CLEARANCE = 0.25
VIA_COST_MM = 5.0
RIP_PENALTY = 150          # cost of one cell inside the clearance band of a rippable item (a free cell costs 10)
MAX_DEPTH = int(os.environ.get('RESCUE_MAX_DEPTH') or 2)
WINDOW_MARGINS = [8.0, 25.0, 400.0]   # around the closest points of the two components; the last one is the whole board (long high-voltage branches)
MAX_CELLS = 6_500_000
MAX_EXPANSIONS = 6_000_000
TIME_LIMIT = float(os.environ.get('RESCUE_TIME_LIMIT') or 3000)
VERBOSE = bool(os.environ.get('RESCUE_VERBOSE'))


def arg(name, default=None):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else default


board_path, out_path = sys.argv[1], sys.argv[2]
drc_path = arg('--drc'); pro_path = arg('--pro', board_path.rsplit('.', 1)[0] + '.kicad_pro')
matrix_path = arg('--matrix', board_path.rsplit('.', 1)[0] + '.clearance_matrix.json'); report_path = arg('--report'); debug_dir = arg('--debug')
only_nets = set(filter(None, (arg('--nets') or '').split(',')))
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
for split in matrix_json.get('split_classes', []):   # a split class keeps the values of its parent against every other class and has its own value against the parent
    parent_class, name = split['parent'], split['name']
    for net in split['nets']: net_class[net] = name
    for (a, b), v in list(pair_clearance.items()):
        if parent_class in (a, b):
            other = b if a == parent_class else a
            if other != parent_class: pair_clearance[tuple(sorted((name, other)))] = v
    pair_clearance[tuple(sorted((name, parent_class)))] = float(split['to_parent_mm'])
    class_width.setdefault(name, float(split.get('track_width_mm', class_width.get(parent_class, 0.25))))
    class_via.setdefault(name, class_via.get(parent_class, (1.0, 0.5)))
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
        value = max(value, pair_clearance.get(('LowVoltageSignal', 'Mains'), value))
    if strict:
        if a == 'Default' and b in STRICT_AGAINST: value = max(value, pair_clearance.get(tuple(sorted(('LowVoltageSignal', b))), value))
        if b == 'Default' and a in STRICT_AGAINST: value = max(value, pair_clearance.get(tuple(sorted(('LowVoltageSignal', a))), value))
        value = max(value, PREFERRED.get(tuple(sorted((a, b))), value))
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
    item = Item('track', child_text(sg, 'net'), [layer], LineString([p, q]).buffer(w / 2, 8), uuid_text=child_text(sg, 'uuid'), locked=bool(find(sg, 'locked')), ends=(p, q), width=w)
    if math.dist(p, q) < 0.005 and not item.locked: tiny_segments.add(item.uuid); continue   # zero-length leftovers of the autorouter ("track has unconnected end")
    items.append(item)
for vi in find(root, 'via'):
    at = find(vi, 'at')[0]; size = float(find(vi, 'size')[0][1])
    items.append(Item('via', child_text(vi, 'net'), list(COPPER), Point(float(at[1]), float(at[2])).buffer(size / 2, 16), through=True, uuid_text=child_text(vi, 'uuid'),
                      locked=bool(find(vi, 'locked')), ends=((float(at[1]), float(at[2])),), size=size))
zone_outlines = []   # (net, name, layer, outline polygon) of the pours on the signal layers
for zone in find(root, 'zone'):
    if find(zone, 'keepout'): continue
    net = child_text(zone, 'net'); zone_name = child_text(zone, 'name')
    zone_layers = [l for l in (find(zone, 'layers')[0][1:] if find(zone, 'layers') else [child_text(zone, 'layer')]) if l in COPPER and l not in PLANE_LAYERS]
    for polygon in find(zone, 'polygon'):
        shape = Polygon([(float(p[1]), float(p[2])) for p in find(find(polygon, 'pts')[0], 'xy')])
        if not shape.is_valid: shape = shape.buffer(0)
        if net and not shape.is_empty: zone_outlines += [(net, zone_name, layer, shape) for layer in zone_layers]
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
    def __init__(self, net, component_a, component_b, shape_a, shape_b, g, strict, margin):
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
        def fields(groups, start):
            base = distance_field(rasterize(groups.pop(base_key, []), x0, y0, g, W, H), g) - base_clearance
            other = start.copy() if start is not None else np.full((H, W), np.inf, dtype=np.float32)
            for d, geoms in groups.items(): other = np.minimum(other, distance_field(rasterize(geoms, x0, y0, g, W, H), g) - d)
            return base, other
        for layer in COPPER:
            hard, soft = collections.defaultdict(list), collections.defaultdict(list)
            for it in near:
                if it.net == net or layer not in it.layers: continue
                if it.kind == 'zone' and layer in PLANE_LAYERS: continue   # a plane gives way (the filler cuts a bay around the new copper)
                (soft if rippable(it) else hard)[round(clearance_of(net, it.net, strict), 3)].append(it.geom)
            self.hard_base[layer], self.hard_other[layer] = fields(hard, common)
            self.soft_base[layer], self.soft_other[layer] = fields(soft, None)
        # no via on a surface-mount pad of any net, and not closer than the base clearance to the plated holes of the net itself
        self.no_via = rasterize([it.geom.buffer(0.05) for it in near if it.kind == 'pad' and not it.through], x0, y0, g, W, H)
        self.own_hole_slack = distance_field(rasterize([it.geom for it in near if it.net == net and it.through], x0, y0, g, W, H), g) - base_clearance
        self.source = {layer: inner_cells(rasterize([items[i].geom for i in component_a if layer in items[i].layers], x0, y0, g, W, H)) for layer in COPPER}
        self.target = {layer: inner_cells(rasterize([items[i].geom for i in component_b if layer in items[i].layers], x0, y0, g, W, H)) for layer in COPPER}

    def hard(self, layer, radius, relax):
        return (self.hard_base[layer] + relax < radius - 1e-4) | (self.hard_other[layer] < radius - 1e-4) | (self.edge - self.edge_floor < radius - 1e-4)

    def edge_band(self, radius):
        """closer to the board edge than the distance kept where there is room: allowed, at a price"""
        return self.edge - EDGE_CLEARANCE < radius - 1e-4

    def soft(self, layer, radius, relax):
        return (self.soft_base[layer] + relax < radius - 1e-4) | (self.soft_other[layer] < radius - 1e-4)


def exact_conflicts(net, steps, width, via_diameter, relax, strict):
    """on the true shapes: (number of fixed things the new copper is too close to, set of rippable items it is too close to)"""
    fixed = 0; soft = set(); floor = edge_floor(class_of(net))
    if outline is not None and floor not in outline_inner: outline_inner[floor] = outline.buffer(-floor + 0.003)
    for step in steps:
        if step[0] == 'seg': shape = LineString([step[2], step[3]]).buffer(width / 2, 8); on = {step[1]}
        else: shape = Point(step[1]).buffer(via_diameter / 2, 16); on = set(COPPER)
        for i in nearby(shape.buffer(largest_clearance + 0.1)):
            it = items[i]
            if it.net == net or not (on & set(it.layers)): continue
            if it.kind == 'zone' and it.layers[0] in PLANE_LAYERS: continue
            need = clearance_of(net, it.net, strict)
            if need <= base_clearance + 1e-9: need = max(min(CLEARANCE_FLOOR, need), need - relax)
            if shape.distance(it.geom) < need - 0.001:
                if rippable(it): soft.add(i)
                else: fixed += 1
        for hole in holes:
            if shape.distance(hole) < HOLE_CLEARANCE - 0.003: fixed += 1
        if outline is not None and not shape.within(outline_inner[floor]): fixed += 1
    return fixed, soft


def search(window, width, relax, use_vias, rip, extra, prefer=None):
    """A* from the copper of the first component to the copper of the second; returns ('ok', steps) or (reason, None); a step is ('seg', layer, (x1, y1), (x2, y2))
    or ('via', (x, y)); 'extra' is added to every distance asked (the grid distances are a little optimistic: the exact check decides)"""
    net, g, W, H, x0, y0 = window.net, window.g, window.W, window.H, window.x0, window.y0
    cls = class_of(net); via_diameter = class_via.get(cls, (0.6, 0.3))[0]
    track_layers = [l for l in (OUTER if cls in HIGH_VOLTAGE else COPPER) if l not in PLANE_LAYERS]
    layers = list(COPPER) if use_vias else track_layers
    L = len(layers); size = W * H
    blocked = np.ones((L, H, W), dtype=np.uint8); costly = np.zeros((L, H, W), dtype=np.uint8); source = np.zeros((L, H, W), dtype=bool); target = np.zeros((L, H, W), dtype=bool)
    def close_border(mask): mask[0, :] = mask[-1, :] = False; mask[:, 0] = mask[:, -1] = False
    for k, layer in enumerate(layers):
        if layer in track_layers:
            free = ~window.hard(layer, width / 2 + extra, relax); band = window.soft(layer, width / 2 + extra, relax)
            if rip: costly[k] = band
            else: free &= ~band
            if window.edge_floor < EDGE_CLEARANCE: costly[k] |= window.edge_band(width / 2 + extra)
            if prefer is not None: costly[k] |= prefer.hard(layer, width / 2 + extra, relax) | prefer.soft(layer, width / 2 + extra, relax)   # closer than the strict distance: at a price
            close_border(free)   # closed border: no bounds checks in the loop
            blocked[k] = ~free; source[k] = window.source[layer] & free; target[k] = window.target[layer] & free
        elif use_vias:   # a plane layer: only reached through a via, never walked on
            source[k] = window.source[layer]; target[k] = window.target[layer]
    via_free = np.zeros((H, W), dtype=bool); via_costly = np.zeros((H, W), dtype=bool)
    if use_vias:
        via_free = ~window.no_via & (window.own_hole_slack >= via_diameter / 2 + extra)
        for layer in COPPER:
            via_free &= ~window.hard(layer, via_diameter / 2 + extra, relax); band = window.soft(layer, via_diameter / 2 + extra, relax)
            if rip: via_costly |= band
            else: via_free &= ~band
        if window.edge_floor < EDGE_CLEARANCE: via_costly |= window.edge_band(via_diameter / 2 + extra)
        if prefer is not None:
            for layer in COPPER: via_costly |= prefer.hard(layer, via_diameter / 2 + extra, relax) | prefer.soft(layer, via_diameter / 2 + extra, relax)
        close_border(via_free)
        for k, layer in enumerate(layers):
            if layer not in track_layers: source[k] &= via_free; target[k] &= via_free
    if not source.any(): return 'no free start', None
    if not target.any(): return 'no free end', None
    blocked_flat = blocked.tobytes(); costly_flat = costly.tobytes(); target_flat = target.astype(np.uint8).tobytes()
    via_flat = via_free.astype(np.uint8).tobytes(); via_costly_flat = via_costly.astype(np.uint8).tobytes()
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
            index = k * size + y * W + x; first_cost = RIP_PENALTY if costly_flat[index] else 0; dist[index] = first_cost
            heapq.heappush(heap, (first_cost + remaining(x, y), first_cost, index))
    moves = [(-1, 10, 0, 0), (1, 10, 0, 0), (-W, 10, 0, 0), (W, 10, 0, 0), (-W - 1, 14, -1, -W), (-W + 1, 14, 1, -W), (W - 1, 14, -1, W), (W + 1, 14, 1, W)]
    via_cost = int(round(10 * VIA_COST_MM / g)); via_rip_cost = 8 * RIP_PENALTY; goal = -1; expanded = 0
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
                nd = d + cost + (RIP_PENALTY if costly_flat[other] else 0)
                if nd < dist[other]:
                    dist[other] = nd; parent[other] = index
                    oy, ox = divmod(other - k * size, W)
                    heapq.heappush(heap, (nd + remaining(ox, oy), nd, other))
        if use_vias and via_flat[cell]:
            step = via_cost + (via_rip_cost if via_costly_flat[cell] else 0)
            for k2 in range(L):
                if k2 == k: continue
                other = k2 * size + cell
                if walk[k2]:
                    if blocked_flat[other]: continue
                elif not target_flat[other]: continue
                nd = d + step + (RIP_PENALTY if costly_flat[other] else 0)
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
            steps.append(('via', point(run[-1]))); run = [node]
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


def attempts_for(cls, class_w, pour_to_pour, depth):
    """(width, base clearance relaxation, strict distances, vias, rip-up) in the order they are tried"""
    high = cls in HIGH_VOLTAGE; may_rip = depth < MAX_DEPTH
    floor = min(class_w, HIGH_VOLTAGE_WIDTH_FLOOR if high else POWER_WIDTH_FLOOR if cls in POWER_CLASSES else WIDTH_FLOOR)   # a class may be narrower than the floor of its group
    modes = (True, False) if cls in STRICT_CLASSES else (False,)
    if pour_to_pour:
        widths = [w for w in POUR_BRIDGE_WIDTHS if w >= class_w - 1e-9] or [class_w]
        return [(w, 0.0, strict, False, rip) for strict in modes for w in widths for rip in ((False, True) if may_rip else (False,))]
    widths = sorted({round(w, 3) for w in (class_w, class_w * 0.75, class_w * 0.5, 0.2, floor) if floor - 1e-9 <= w <= class_w + 1e-9}, reverse=True)
    if depth > 0:   # a ripped net is laid again: a short list
        out = [(widths[0], 0.0, strict, not high, False) for strict in modes] + ([(widths[-1], 0.0, False, not high, False)] if len(widths) > 1 else [])
        return out + ([(widths[0], 0.0, False, not high, True)] if may_rip else [])
    out = []
    for strict in modes:
        out += [(w, 0.0, strict, not high, False) for w in widths]
        if high: out += [(widths[0], 0.0, strict, True, False)] + ([(widths[-1], 0.0, strict, True, False)] if len(widths) > 1 else [])   # a low-current branch may change the layer through a via
    if may_rip:
        for strict in modes:
            out += [(widths[0], 0.0, strict, not high, True)]
            if len(widths) > 1: out.append((widths[-1], 0.0, strict, not high, True))
            if high: out.append((widths[-1], 0.0, strict, True, True))
    if not high and relax_most > 0: out.append((widths[-1], relax_most, False, True, False))   # below the rule values only when the rip-up found nothing either
    return out


def lay(net, steps, width, via_diameter):
    for step in steps:
        if step[0] == 'seg': add_item(Item('track', net, [step[1]], LineString([step[2], step[3]]).buffer(width / 2, 8), ends=(step[2], step[3]), width=width))
        else: add_item(Item('via', net, list(COPPER), Point(step[1]).buffer(via_diameter / 2, 16), through=True, ends=(step[1],), size=via_diameter))
    rebuild_tree()


statistics = collections.Counter()


def try_joint(net, part_a, part_b, shape_a, shape_b, depth, record):
    """one joint between two components of a net; True when the copper is laid (and, after a rip-up, every ripped net has its connections back)"""
    cls = class_of(net); class_w = class_width.get(cls, 0.25); via_diameter = class_via.get(cls, (0.6, 0.3))[0]
    distance = shape_a.distance(shape_b)
    first, second, shape_first, shape_second = (part_a, part_b, shape_a, shape_b) if len(part_a) <= len(part_b) else (part_b, part_a, shape_b, shape_a)
    pour_to_pour = has_pour(part_a) and has_pour(part_b)
    reasons = []; windows = {}
    def window_for(g, strict, margin):
        key = (g, strict, margin)
        if key not in windows: windows[key] = Window(net, first, second, shape_first, shape_second, g, strict, margin)
        return windows[key]
    plan = attempts_for(cls, class_w, pour_to_pour, depth)
    if depth == 0 and cls not in HIGH_VOLTAGE and cls not in POWER_CLASSES and distance <= SHORT_STRETCH: plan.append((SHORT_WIDTH_FLOOR, relax_most, False, True, False))   # a very short stretch: the thinnest track
    widest, narrowest = max(entry[0] for entry in plan), min(entry[0] for entry in plan if entry[0] >= WIDTH_FLOOR - 1e-9)
    for margin in (WINDOW_MARGINS if depth == 0 else WINDOW_MARGINS[:1]):
        if margin == WINDOW_MARGINS[-1] and distance < 15.0 and len(WINDOW_MARGINS) > 2: continue   # the whole board only for a long joint
        for position, (width, relax, strict, use_vias, rip) in enumerate(plan):
            if time.time() - started > TIME_LIMIT: reasons.append('time limit'); break
            if margin == WINDOW_MARGINS[1] and rip: continue
            if margin == WINDOW_MARGINS[-1] and len(WINDOW_MARGINS) > 2 and (relax or width not in (widest, narrowest)): continue   # whole board: a short list
            g = 0.05 if width < 0.6 else 0.1
            window = window_for(g, strict, margin)
            if window.too_big and g < 0.1: window = window_for(0.1, strict, margin)
            if window.too_big: reasons.append('window too big'); continue
            prefer = window_for(window.g, True, margin) if cls in STRICT_CLASSES and not strict else None
            if prefer is not None and prefer.too_big: prefer = None
            for extra in (0.25 * window.g, 0.6 * window.g, window.g):
                status, steps = search(window, width, relax, use_vias, rip, extra, prefer)
                if status != 'ok': reasons.append(status + (' (rip-up)' if rip else '')); break
                if width < WIDTH_FLOOR - 1e-9 and sum(math.dist(s[2], s[3]) for s in steps if s[0] == 'seg') > SHORT_STRETCH: reasons.append('thin track too long'); break
                fixed, soft = exact_conflicts(net, steps, width, via_diameter, relax, strict)
                if fixed or (soft and not rip): reasons.append('exact check failed'); continue
                closer = exact_conflicts(net, steps, width, via_diameter, relax, True) if cls in STRICT_CLASSES and not strict else (0, set())
                mark = len(journal); ripped_nets = collections.Counter(items[i].net for i in soft)
                before = {other: len(components(other)) for other in ripped_nets}
                for i in soft: remove_item(i)
                lay(net, steps, width, via_diameter)
                restored = True
                for other in sorted(ripped_nets):
                    while len(components(other)) > before[other]:
                        if not join_once(other, depth + 1, None): restored = False; break
                    if not restored: break
                if not restored:
                    undo_to(mark); reasons.append('ripped net could not be joined again'); statistics['rip-ups undone'] += 1
                    break   # a larger margin would find the same path again: next attempt
                via_count = sum(1 for s in steps if s[0] == 'via')
                to_edge = min((outline.boundary.distance(LineString([s[2], s[3]])) - width / 2 if s[0] == 'seg' else outline.boundary.distance(Point(s[1])) - via_diameter / 2) for s in steps) if outline is not None else EDGE_CLEARANCE
                if soft: statistics['rip-ups kept'] += 1; statistics['items ripped'] += len(soft)
                if record is not None:
                    record.update({'width': round(width, 3), 'class_width': class_w, 'clearance_relaxed_by': relax, 'strict_distances': strict, 'vias': via_count,
                                   'length': round(sum(math.dist(s[2], s[3]) for s in steps if s[0] == 'seg'), 1), 'distance': round(distance, 1),
                                   'layers': sorted({s[1] for s in steps if s[0] == 'seg'}), 'from': describe(first), 'to': describe(second),
                                   'start': steps[0][2] if steps[0][0] == 'seg' else steps[0][1], 'ripped': dict(ripped_nets),
                                   'below_class': bool(width < class_w - 1e-9 or relax > 0 or (via_count and cls in HIGH_VOLTAGE) or to_edge < EDGE_CLEARANCE - 0.003),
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
    shapes = [unary_union([items[i].geom for i in part]) for part in parts]
    keys = [min(part) for part in parts]   # a component is known by its lowest item
    out = []
    for i in range(len(parts)):
        for j in range(i + 1, len(parts)):
            pair = (net, min(keys[i], keys[j]), max(keys[i], keys[j]), len(parts[i]) + len(parts[j]))
            if given_up is None or pair not in given_up: out.append((shapes[i].distance(shapes[j]), parts[i], parts[j], shapes[i], shapes[j], pair))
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

# ---- pours of the open nets first: foreign tracks / vias inside the outline of a pour cut it at the refill (a via of a low-voltage net with its clearance
# halo is enough to sever a trunk). They are taken out, the fill is predicted without them and their nets are joined again; undone when one of them does
# not get its connections back. The next refill of the real filler decides; the prediction only has to be good enough for the joints of this run.
def predicted_fill(net, layer, shape):
    cls = class_of(net); cut = []
    for index in nearby(shape.buffer(largest_clearance)):
        it = items[index]
        if not it.alive or it.net == net or layer not in it.layers or it.kind == 'zone': continue
        cut.append(it.geom.buffer(clearance_of(net, it.net) + 0.02, 8))
    cut += [hole.buffer(HOLE_CLEARANCE) for hole in holes if hole.distance(shape) < 1.0]
    fill = shape.difference(unary_union(cut)) if cut else shape
    if outline is not None: fill = fill.intersection(outline.buffer(-edge_floor(cls)))
    fill = fill.buffer(-0.13, 8).buffer(0.13, 8)   # the filler drops what is thinner than the minimum width
    pieces = [piece for piece in ([fill] if fill.geom_type == 'Polygon' else list(getattr(fill, 'geoms', []))) if piece.geom_type == 'Polygon' and piece.area > 0.2]
    own = [items[index] for index in net_items[net] if items[index].alive and items[index].kind != 'zone' and layer in items[index].layers]
    return [piece for piece in pieces if any(piece.intersects(it.geom) for it in own)]   # an island without a pad or via of the net is removed by the filler


def pour_pieces(net, layer, shape):
    """(pieces of the predicted fill, True when every pad / via of the net that touches the outline sits on the same piece)"""
    pieces = predicted_fill(net, layer, shape)
    anchors = [items[index].geom for index in net_items[net] if items[index].alive and items[index].kind in ('pad', 'via') and layer in items[index].layers and items[index].geom.intersects(shape)]
    hit = {next((k for k, piece in enumerate(pieces) if piece.intersects(anchor)), None) for anchor in anchors}
    return pieces, len(hit) <= 1 and None not in hit


transaction += 1   # the items of the board belong to step 0: from here on they may be taken out
for net, zone_name, layer, shape in zone_outlines:
    if net not in open_nets or len(components(net)) < 2: continue
    def foreign(index, reach):
        it = items[index]
        return it.alive and it.kind in ('track', 'via') and not it.locked and it.net != net and layer in it.layers and it.geom.distance(shape) < reach(it)
    intruders = [index for index in nearby(shape) if foreign(index, lambda it: 1e-6)]   # inside the outline
    pieces, whole = pour_pieces(net, layer, shape)
    if not intruders and whole: continue
    transaction += 1; mark = len(journal); before = {}; before_own = len(components(net)); taken = []
    def take_out(index):
        before.setdefault(items[index].net, len(components(items[index].net))); remove_item(index); taken.append(index)
    for index in intruders: take_out(index)
    rebuild_tree(); pieces, whole = pour_pieces(net, layer, shape)
    while not whole and len(taken) < len(intruders) + 40:
        # still in pieces: something next to the outline cuts through with its clearance. Take out the track / via whose clearance area lies closest to the two largest pieces
        near_by = [index for index in nearby(shape.buffer(largest_clearance)) if foreign(index, lambda it: clearance_of(net, it.net) + 0.02)]
        if not near_by or len(pieces) < 2: break
        first, second = sorted(pieces, key=lambda piece: -piece.area)[:2]
        def gap(index):
            area = items[index].geom.buffer(clearance_of(net, items[index].net) + 0.02, 8)
            return (round(area.distance(first) + area.distance(second), 2), -area.intersection(shape).area)
        take_out(min(near_by, key=gap)); rebuild_tree(); pieces, whole = pour_pieces(net, layer, shape)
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
REPAIR_TYPES = {'clearance', 'shorting_items', 'tracks_crossing', 'hole_clearance'}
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
        # the shortest open joint of the whole board first: a long branch laid early takes the way out of the short ones
        for net, count in order:
            if net not in nearest:
                found = candidates_of(net, given_up[net]); nearest[net] = found[0][0] if found else None
        waiting = [(distance, net) for net, distance in nearest.items() if distance is not None]
        if not waiting: break
        distance, net = min(waiting)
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

# loose ends on the nets that were worked on: a track with a free end or a via that joins nothing is taken out (stubs of the rip-ups, leftovers of the autorouter)
touched = {items[index].net for action, index in journal if action == 'remove'} | {it.net for it in items[:original_count] if it.uuid in dangling}
for net in sorted(touched):
    changed = True
    while changed:
        changed = False
        ids = [i for i in net_items[net] if items[i].alive]; tree = STRtree([items[i].geom for i in ids])
        for position, i in enumerate(ids):
            it = items[i]
            if not it.alive or it.locked or it.kind not in ('track', 'via'): continue
            others = [ids[j] for j in tree.query(it.geom) if j != position and items[ids[j]].alive and set(it.layers) & set(items[ids[j]].layers) and it.geom.intersects(items[ids[j]].geom)]
            if it.kind == 'via': loose = len(others) < 2
            else: loose = any(not any(items[o].geom.intersects(Point(end).buffer(0.02)) for o in others) for end in it.ends)
            if loose: remove_item(i); changed = True; statistics['stubs removed'] += 1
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
        added_text.append(f'\t(via\n\t\t(at {tidy(it.ends[0][0])} {tidy(it.ends[0][1])})\n\t\t(size {tidy(it.size)})\n\t\t(drill {tidy(class_via.get(class_of(it.net), (0.6, 0.3))[1])})\n\t\t(layers "{COPPER[0]}" "{COPPER[-1]}")\n\t\t(net "{it.net}")\n\t\t(uuid "{uuid.uuid4()}")\n\t)')
open(out_path, 'w', encoding='utf-8').write(body.rstrip()[:-1].rstrip() + ('\n' + '\n'.join(added_text) if added_text else '') + '\n)\n')
all_joints = [joint for entry in list(report['nets'].values()) + [step for step in report['repairs'] + report['pours'] if step['kept']] for joint in entry['joints']]
below_class = sum(1 for joint in all_joints if joint.get('below_class'))
failed = sum(1 for joint in all_joints if 'failed' in joint)
plain = sum(1 for joint in all_joints if joint.get('plain_distances'))
report['summary'] = {'nets_with_open_connections': len(open_nets), 'joints_needed': open_before, 'joints_made': joined, 'open_after': open_after, 'failed_attempts': failed,
                     'joined_below_class_values': below_class, 'joined_with_plain_distances': plain, 'already_connected': already, 'zero_length_tracks_removed': len(tiny_segments), **statistics, 'seconds': round(time.time() - started)}
if report_path: json.dump(report, open(report_path, 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
print('rescue: joints needed %d, made %d (%d below the class width / base clearance or with a via on a high-voltage branch, %d without the strict distances), still open %d; rip-ups kept %d (items ripped %d), undone %d; repairs kept %d (items taken out %d), undone %d; pours cleared %d (items taken out %d), undone %d; %d s'
      % (open_before, joined, below_class, plain, open_after, statistics['rip-ups kept'], statistics['items ripped'], statistics['rip-ups undone'],
         statistics['repairs kept'], statistics['items removed for repair'], statistics['repairs undone'],
         statistics['pours cleared'], statistics['items taken out of pours'], statistics['pour clearings undone'], time.time() - started))
