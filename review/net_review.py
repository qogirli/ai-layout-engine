"""Net-by-net review sheets: for every net of a board the facts a reviewer asks for and a picture of the net on the three signal layers.

usage: net_review.py BOARD OUT_DIR --trunks power_trunks.json [--routing check_routing.json] [--only NET,NET] [--scale-max 14]
       writes OUT_DIR/facts.json (one entry per net), OUT_DIR/net_<number>.png (the net in colour, everything else grey, the keepout areas, the holes,
       the board edge and the isolation band) and prints one line of counts only (net names stay in the private data repository).

Why (12-07): the checks of a program find what was thought of in advance. Three mistakes a person saw in a minute (tracks across the isolation band on
other layers, a needless via array, no room for screw heads) were outside every check. So every net is looked at on its own: what is it for, how much
current, is its way reasonable, what lies above and below it.
The flags are hints for the reviewer, not verdicts: detour (a connection longer than 1.5 x its straight way and 5 mm more), vias (more than 2 on a
connection), thin (below the width of its class), edge (copper nearer than 1 mm to the board edge), near (closer than the preferred distance to copper
of another net on its layer), isolation (inside an isolation distance in plan view, any layer), keepout, split (a track over the gap between the planes).
"""
import sys, os, json, math, re, collections

args = sys.argv[1:]
def option(name, default=None): return args[args.index(name) + 1] if name in args else default
board, out_dir = args[0], args[1]; only = set((option('--only') or '').split(',')) - {''}; SCALE_MAX = float(option('--scale-max', 14))
router = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'pipeline', 'rescue_router.py')
source = open(router, encoding='utf-8').read().split('\nrebuild_tree()\nreport = {')[0]
saved = sys.argv[:]; sys.argv = [router, board, os.devnull, '--trunks', option('--trunks')]
env = {'__name__': 'load', '__file__': router}; exec(compile(source, router, 'exec'), env); sys.argv = saved
from shapely.geometry import Point, Polygon, box
from shapely.strtree import STRtree
from shapely.ops import unary_union
from PIL import Image, ImageDraw, ImageFont
items = [it for it in env['items'] if it.alive]; outline = env['outline']; holes = env['holes']; clearance_of, class_of = env['clearance_of'], env['class_of']
ISOLATION, SLACK = env['ISOLATION'], env['ACROSS_SLACK']; LAYERS = ['F.Cu', 'In2.Cu', 'B.Cu']
text = open(board, encoding='utf-8').read()
pro = json.load(open(board[:-len('.kicad_pcb')] + '.kicad_pro', encoding='utf-8'))['net_settings']; class_width = {c['name']: float(c.get('track_width', 0.2)) for c in pro['classes']}
trunk = {e['net']: e for e in json.load(open(option('--trunks'), encoding='utf-8'))['trunks']}
routing = collections.defaultdict(list)
if option('--routing'):
    for c in json.load(open(option('--routing'), encoding='utf-8')).get('connections', []): routing[c['net']].append(c)
# the real fills of the pours (the filler's polygons), by net and layer
fills = collections.defaultdict(list); starts = [m.start() for m in re.finditer(r'\n\t\(', text)] + [len(text)]
for a, b in zip(starts, starts[1:]):
    if not text.startswith('\n\t(zone', a): continue
    chunk = text[a:b]; net = re.search(r'\(net (?:\d+ )?"([^"]*)"\)', chunk[:400])
    for m in re.finditer(r'\(filled_polygon\s+\(layer "([^"]+)"\)(?:\s+\(island\))?\s+\(pts((?:\s*\(xy [-\d.]+ [-\d.]+\))+)', chunk):
        fills[(net.group(1) if net else '', m.group(1))].append([(float(x), float(y)) for x, y in re.findall(r'\(xy ([-\d.]+) ([-\d.]+)\)', m.group(2))])
planes = []   # the outlines of the planes of the inner layer (not their fills: those have a hole round every via)
for a, b in zip(starts, starts[1:]):
    if text.startswith('\n\t(zone', a) and re.search(r'\(layer "In1\.Cu"\)', text[a:a + 400]):
        chunk = text[a:b]; at = chunk.find('(polygon'); points = [(float(x), float(y)) for x, y in re.findall(r'\(xy ([-\d.]+) ([-\d.]+)\)', chunk[at:chunk.find('\n\t\t)', at)])]
        if len(points) > 2: planes.append(Polygon(points).buffer(0))
gap = outline.buffer(-1.5).difference(unary_union(planes)) if planes and outline is not None else None   # the band between the planes of the inner layer
tree = STRtree([it.geom for it in items]); by_net = collections.defaultdict(list)
for index, it in enumerate(items):
    if it.net and it.kind != 'keepout': by_net[it.net].append(index)
keepouts = [it for it in items if it.kind == 'keepout']
os.makedirs(out_dir, exist_ok=True)
try: font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 11); big = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 13)
except Exception: font = big = ImageFont.load_default()
COLOR = {'F.Cu': (205, 35, 35), 'In2.Cu': (20, 140, 60), 'B.Cu': (35, 70, 210)}


def facts_of(net):
    mine = [items[i] for i in by_net[net]]; tracks = [it for it in mine if it.kind == 'track']; pads = [it for it in mine if it.kind == 'pad']; flags = []
    cls = class_of(net); width = class_width.get(cls, 0.2); least = min((it.width for it in tracks), default=None)
    length = collections.Counter()
    for it in tracks: length[it.layers[0]] += math.dist(*it.ends)
    connections = [(c['a'], c['b'], round(c['length_mm'], 1), round(c['manhattan_mm'], 1), c['vias']) for c in routing.get(net, [])]
    if any(l > 1.5 * m and l > m + 5 for a, b, l, m, v in connections): flags.append('detour')
    if any(v > 2 for a, b, l, m, v in connections) and net not in trunk: flags.append('vias')
    if least is not None and least < width - 1e-6: flags.append('thin')
    nearest, isolation, edge, in_keepout, over_gap = None, None, None, 0, 0.0
    for it in mine:
        if it.kind in ('pad', 'zone'): continue
        if outline is not None:
            d = it.geom.distance(outline.exterior); edge = d if edge is None else min(edge, d)
        if gap is not None and it.kind == 'track' and it.geom.intersects(gap): over_gap += it.geom.intersection(gap).area / max(it.width, 0.05)
        for j in tree.query(it.geom.buffer(env['largest_clearance'] + 0.1)):
            other = items[int(j)]
            if other.net == net and other.kind != 'keepout': continue
            if other.kind == 'keepout':
                if set(other.layers) & set(it.layers) and it.geom.intersects(other.geom): in_keepout += 1
                continue
            if not other.net: continue
            need = clearance_of(net, other.net, True); d = it.geom.distance(other.geom); same = bool(set(it.layers) & set(other.layers)) and not (other.kind == 'zone' and other.layers[0] == 'In1.Cu')
            if need >= ISOLATION and d < need - SLACK and (isolation is None or d < isolation[0]): isolation = (round(d, 2), other.net, other.layers[0])
            if same and d < need - 0.005 and (nearest is None or d - need < nearest[0] - nearest[2]): nearest = (round(d, 2), other.net, round(need, 2))
    if edge is not None and edge < 1.0: flags.append('edge')
    if nearest: flags.append('near')
    if isolation: flags.append('isolation')
    if in_keepout: flags.append('keepout')
    if over_gap > 0.5: flags.append('split')
    return {'net': net, 'class': cls, 'class_width': width, 'planned_amps': trunk.get(net, {}).get('amps'), 'pads': sorted(it.ref for it in pads if getattr(it, 'ref', None)),
            'pad_at': {it.ref: [round(it.geom.centroid.x, 2), round(it.geom.centroid.y, 2), 'through' if it.through else it.layers[0]] for it in pads if getattr(it, 'ref', None)}, 'tht_pads': sum(1 for it in pads if it.through),
            'track_mm': {k: round(v, 1) for k, v in length.items()}, 'widths': sorted({round(it.width, 2) for it in tracks}), 'vias': sum(1 for it in mine if it.kind == 'via'),
            'pour_layers': sorted({it.layers[0] for it in mine if it.kind == 'zone'}), 'connections': connections, 'edge_mm': None if edge is None else round(edge, 2), 'nearest_below_preferred': nearest,
            'inside_isolation': isolation, 'in_keepout': in_keepout, 'over_plane_gap_mm': round(over_gap, 1), 'flags': flags}


def picture(net, number, facts):
    mine = [items[i] for i in by_net[net]]; x0, y0, x1, y1 = unary_union([it.geom for it in mine if it.kind != 'zone'] or [it.geom for it in mine]).bounds
    x0, y0, x1, y1 = x0 - 3, y0 - 3, x1 + 3, y1 + 3; s = min(SCALE_MAX, 620 / max(x1 - x0, 1e-6), 520 / max(y1 - y0, 1e-6)); W, H = int((x1 - x0) * s) + 1, int((y1 - y0) * s) + 1
    view = box(x0, y0, x1, y1); P = lambda x, y: ((x - x0) * s, (y - y0) * s); sheet = Image.new('RGB', (3 * W + 8, H + 20), 'white'); title = ImageDraw.Draw(sheet)
    title.text((3, 2), '%d  %s  [%s]  %s' % (number, net, facts['class'], ' '.join(facts['flags'])), fill=(0, 0, 0), font=big)
    def poly(d, geom, fill, outline_colour=None):
        for g in getattr(geom, 'geoms', [geom]):
            if g.is_empty or g.geom_type != 'Polygon': continue
            d.polygon([P(x, y) for x, y in g.exterior.coords], fill=fill, outline=outline_colour)
    near = [items[int(j)] for j in tree.query(view)]
    for column, layer in enumerate(LAYERS):
        im = Image.new('RGB', (W, H), 'white'); d = ImageDraw.Draw(im, 'RGBA'); colour = COLOR[layer]
        if gap is not None: poly(d, gap.intersection(view), (255, 240, 170, 255))
        for (other, l), polygons in fills.items():
            if l != layer or other == net: continue
            for pts in polygons:
                if any(x0 <= x <= x1 and y0 <= y <= y1 for x, y in pts[::4]): d.polygon([P(x, y) for x, y in pts], fill=(228, 228, 228, 255))
        for pts in fills.get((net, layer), []): d.polygon([P(x, y) for x, y in pts], fill=tuple(int(255 - (255 - v) * 0.45) for v in colour) + (255,))
        for it in near:
            if it.net == net or it.kind in ('zone', 'keepout') or layer not in it.layers: continue
            poly(d, it.geom, (120, 120, 120, 255) if it.kind == 'pad' else (175, 175, 175, 255))
        for it in mine:
            if it.kind == 'zone' or layer not in it.layers: continue
            poly(d, it.geom, (0, 0, 0, 255) if it.kind == 'via' else tuple(int(v * 0.6) for v in colour) + (255,) if it.kind == 'pad' else colour + (255,))
        for it in keepouts:
            if layer in it.layers and it.geom.intersects(view): poly(d, it.geom, None, (230, 120, 0, 255))
        for hole in holes:
            if hole.intersects(view): poly(d, hole, (0, 0, 0, 255))
        if outline is not None: d.line([P(x, y) for x, y in outline.exterior.coords], fill=(0, 0, 0, 255), width=2)
        for it in mine:
            if it.kind == 'pad' and layer in it.layers and getattr(it, 'ref', None):
                c = it.geom.centroid; d.text((P(c.x, c.y)[0] + 3, P(c.x, c.y)[1] - 6), it.ref, fill=(0, 0, 0, 255), font=font)
        d.text((3, H - 14), '%s  x %.0f..%.0f y %.0f..%.0f' % (layer, x0, x1, y0, y1), fill=(0, 0, 0, 255), font=font)
        sheet.paste(im, (column * (W + 4), 20))
    sheet.save(os.path.join(out_dir, 'net_%03d.png' % number))


order = sorted(by_net, key=lambda n: (0 if n in trunk else 1, class_of(n) or '', n)); report = []; drawn = 0
for number, net in enumerate(order, 1):
    if only and net not in only: continue
    if sum(1 for i in by_net[net] if items[i].kind == 'pad') < 2: continue
    facts = facts_of(net); facts['number'] = number; report.append(facts); picture(net, number, facts); drawn += 1
json.dump(report, open(os.path.join(out_dir, 'facts.json'), 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
count = collections.Counter(flag for facts in report for flag in facts['flags'])
print('net review: nets %d; pictures %d; nets without a flag %d; flags: %s' % (len(report), drawn, sum(1 for f in report if not f['flags']), ', '.join('%s %d' % kv for kv in sorted(count.items())) or 'none'))
