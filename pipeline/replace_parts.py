"""Local re-place on a routed board: a few small parts go where their pads can reach their nets; their old tracks are taken out.

usage: replace_parts.py BOARD OUT_BOARD --plan PLAN.json --drc DRC.json [--report R.json] [--verify] [--pro ...] [--matrix ...] [--trunks ...]
       prints one line of counts only; the report (parts, places) is for the private data repository.

Why (12-06): once every net had its voltage class, seven connections stayed open, and lower distances between high and low voltage opened none of them
(corridor_report.py: the doors are shut by a pad of the other pole, by the node track of the own circuit, by a pour). The parts stand wrong: a test point in
the middle of another circuit, a divider chain 80 mm from the transformer it feeds, a snubber whose bus pads look away from the bus. No track repairs that; a
person at the layout tool picks the part up and puts it down where its pads look at their nets. This step does the same, part by part in the order of the plan:
  - the tracks and vias that hang on the pads of the part are taken out (each stub up to the next junction, pad of another part or pour);
  - every place on a grid around the search centre and every allowed turn is tried; a place is LEGAL when the courtyard lies inside the board and overlaps no
    other courtyard of its side, and every pad keeps the rule distance of its class from all foreign copper of its layers (pads, tracks, vias, pours) and from
    the holes, and lies on no via;
  - of the legal places the one with the lowest cost wins: for every pad the length of the straight link to the copper of its net (the piece of the net with
    the most pads; a net whose other pads all belong to parts later in the plan waits for them), plus a fixed price when that link is not free at the class
    width, plus a price for a link that needs the other side of the board; a little for the distance moved;
  - the part stays where it is when no legal place is cheaper than its present one.
The completion router then joins the pads; what it cannot join shows up in the corridor report again.

PLAN.json: {"relay_nets": [net, ...], "relay_tracks": [{"net": net, "box": [x0, y0, x1, y1], "layers": [...], "min_width_mm": w, "vias": true}, ...], "drop_doubling_tracks_of": [net, ...], "drop_doubling_max_width_mm": 1.0, "parts": [{"ref": "R1", "radius": 12, "rotations": [0, 90, 180, 270], "around": "net" | "R2.1" | [x, y], "shift": [dx, dy], "rotate": deg}]}
  "flip": true (with "shift" / "rotate"; two-pad surface-mount parts only): the part goes to the other side of the board. The layer names of the footprint are
  swapped and nothing is mirrored: for a chip resistor or capacitor that is the same part seen from the other side (12-07: a gate resistor had no free
  place on its side within 30 mm of the gate, the other side under the triac was empty).
  "shift" / "rotate": this move and no search. "force": the best legal place of the search is taken even when the cost says the part could stay. "around": the centre of the search ("net": the copper of the part's net with the fewest pads that is nearest)."""
import sys, os, re, json, math, collections

args = sys.argv[1:]
def option(name, default=None): return args[args.index(name) + 1] if name in args else default
board_path, out_path = args[0], args[1]
plan = json.load(open(option('--plan'), encoding='utf-8')); report_path = option('--report')
router = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'rescue_router.py')
source = open(router, encoding='utf-8').read().split('\nrebuild_tree()\nreport = {')[0]   # parser, rules, items, connectivity of the completion router
saved = sys.argv[:]; sys.argv = [router, board_path, os.devnull]
for name in ('--drc', '--pro', '--matrix', '--trunks'):
    if name in args: sys.argv += [name, option(name)]
env = {'__file__': router, '__name__': 'replace_parts_env'}
exec(compile(source, router, 'exec'), env)
sys.argv = saved
from shapely.geometry import Point, MultiPoint, LineString
from shapely.affinity import translate, rotate
from shapely.ops import unary_union, nearest_points
items, clearance_of, class_of, class_width, outline, holes, root, find, nearby, components = (env[k] for k in ('items', 'clearance_of', 'class_of', 'class_width', 'outline', 'holes', 'root', 'find', 'nearby', 'components'))
HOLE_CLEARANCE, PLANE_LAYERS, largest_clearance, base_clearance = env['HOLE_CLEARANCE'], env['PLANE_LAYERS'], env['largest_clearance'], env['base_clearance']
VIA_PAD_GAP = env['VIA_PAD_GAP']
env['rebuild_tree']()
STEP, FINE, LINK_BLOCKED, OTHER_SIDE, MOVE_WEIGHT, EDGE = 0.5, 0.1, 25.0, 4.0, 0.02, 0.5
part_of = lambda pad: pad.ref.rsplit('.', 1)[0]
pads_of = collections.defaultdict(list)
for it in items:
    if it.kind == 'pad': pads_of[part_of(it)].append(it)
index_of = {id(it): i for i, it in enumerate(items)}

# ---- footprints: origin, angle, side, courtyard (hull of what is drawn on the courtyard layer; without one, the hull of the pads plus 0.25 mm)
origin, courtyard, side, has_zone = {}, {}, {}, set()
for fp in find(root, 'footprint'):
    at = find(fp, 'at')[0]; fx, fy = float(at[1]), float(at[2]); degrees = float(at[3]) if len(at) > 3 else 0.0; angle = math.radians(degrees)
    ref = next((p[2] for p in find(fp, 'property') if p[1] == 'Reference'), '?'); origin[ref] = (fx, fy, degrees)
    if find(fp, 'zone'): has_zone.add(ref)
    points = []
    for kind in ('fp_line', 'fp_rect', 'fp_poly', 'fp_circle'):
        for graphic in find(fp, kind):
            layer = next((c[1] for c in graphic if isinstance(c, list) and c and c[0] == 'layer'), '')
            if not str(layer).endswith('.CrtYd'): continue
            side[ref] = layer
            for child in graphic:
                if not isinstance(child, list) or not child: continue
                if child[0] in ('start', 'end', 'center') and len(child) >= 3: points.append((float(child[1]), float(child[2])))
                if child[0] == 'pts': points += [(float(xy[1]), float(xy[2])) for xy in child[1:] if isinstance(xy, list) and xy and xy[0] == 'xy']
            if kind == 'fp_rect' and len(points) >= 2: (x1, y1), (x2, y2) = points[-2], points[-1]; points += [(x1, y2), (x2, y1)]
            if kind == 'fp_circle' and len(points) >= 2:
                (cx, cy), (ex, ey) = points[-2], points[-1]; radius = math.hypot(ex - cx, ey - cy)
                points += [(cx + radius * math.cos(k * math.pi / 8), cy + radius * math.sin(k * math.pi / 8)) for k in range(16)]
    board_points = [(fx + px * math.cos(angle) + py * math.sin(angle), fy - px * math.sin(angle) + py * math.cos(angle)) for px, py in points]
    if len(board_points) >= 3: courtyard[ref] = MultiPoint(board_points).convex_hull
    elif pads_of.get(ref): courtyard[ref] = unary_union([pad.geom for pad in pads_of[ref]]).convex_hull.buffer(0.25); side.setdefault(ref, 'F.CrtYd' if 'F.Cu' in pads_of[ref][0].layers else 'B.CrtYd')
inside = outline.buffer(-EDGE) if outline is not None else None
from shapely.strtree import STRtree
court_refs = sorted(courtyard); court_tree = STRtree([courtyard[r] for r in court_refs])

def moved(geom, ref, turn, dx, dy):
    """the part turned by `turn` degrees (the way the board file counts them: counter-clockwise on the screen) about its origin, then shifted"""
    fx, fy, _ = origin[ref]
    return translate(rotate(geom, -turn, origin=(fx, fy)) if turn else geom, dx, dy)

def strip(ref):
    """the tracks / vias hanging on the pads of the part: each stub up to the next junction, pad of another part or pour"""
    removed = []
    for pad in pads_of[ref]:
        if not pad.net: continue
        wire = lambda j: items[j].alive and items[j].kind in ('track', 'via') and not items[j].locked and items[j].net == pad.net
        stack = [j for j in nearby(pad.geom) if wire(j) and set(items[j].layers) & set(pad.layers) and items[j].geom.intersects(pad.geom)]
        while stack:
            i = stack.pop(); it = items[i]
            if not it.alive: continue
            it.alive = False; removed.append(i)
            touching = [j for j in nearby(it.geom) if j != i and items[j].alive and items[j].net == it.net and set(items[j].layers) & set(it.layers) and items[j].geom.intersects(it.geom)]
            if any(items[j].kind == 'zone' or (items[j].kind == 'pad' and part_of(items[j]) != ref) for j in touching): continue   # the stub ended on copper that stays
            onward = [j for j in touching if wire(j)]
            if len(onward) == 1: stack.append(onward[0])   # two or more: a junction, the rest of the net stays
    return removed

def legal(ref, turn, dx, dy, why=None):
    """the pad shapes at this place, or None (why: a list that gets the reason)"""
    court = moved(courtyard[ref], ref, turn, dx, dy); why = [] if why is None else why
    if inside is not None and not court.within(inside): why.append('courtyard outside the board'); return None
    for j in court_tree.query(court):
        other = court_refs[j]; shape = courtyard[other]
        if other != ref and side.get(other) == side.get(ref) and court.intersects(shape) and court.intersection(shape).area > 1e-3: why.append(f'courtyard of {other}'); return None
    geoms = {}
    for pad in pads_of[ref]:
        geom = moved(pad.geom, ref, turn, dx, dy); geoms[id(pad)] = geom
        if any(geom.distance(hole) < HOLE_CLEARANCE - 1e-3 for hole in holes): why.append('a hole'); return None
        for i in nearby(geom.buffer(largest_clearance + 0.1)):
            it = items[i]
            if not it.alive or it.kind == 'keepout' or not set(it.layers) & set(pad.layers) or (it.kind == 'pad' and part_of(it) == ref): continue
            if it.kind == 'zone' and it.layers[0] in PLANE_LAYERS: continue
            if pad.net and it.net == pad.net:   # own copper may touch, but a pad is not put down on a via (solder runs into the hole)
                if it.kind == 'via' and geom.distance(it.geom) < VIA_PAD_GAP - 1e-3: why.append(f'{pad.ref} on a via of its own net'); return None
                continue
            need = clearance_of(pad.net, it.net) if pad.net else base_clearance
            if geom.distance(it.geom) < need - 1e-3: why.append(f'{pad.ref} to {it.kind} {it.ref} [{it.net}] asks {need}, has {geom.distance(it.geom):.2f}'); return None
    return geoms

def targets_of(ref, waiting):
    """net -> {layer: copper of the piece of the net with the most pads that stay}; a net with no such piece is left out"""
    out = {}
    for net in {pad.net for pad in pads_of[ref] if pad.net}:
        best, count = None, 0
        for component in components(net):
            pads = [items[i] for i in component if items[i].kind == 'pad' and part_of(items[i]) != ref and part_of(items[i]) not in waiting]
            if len(pads) > count: best, count = component, len(pads)
        if best is None: continue
        by_layer = collections.defaultdict(list)
        for i in best:
            it = items[i]
            if it.alive and not (it.kind == 'pad' and part_of(it) == ref) and not (it.kind == 'zone' and it.layers[0] in PLANE_LAYERS):
                for layer in it.layers: by_layer[layer].append(it.geom)
        out[net] = ({layer: unary_union(shapes) for layer, shapes in by_layer.items()}, count)
    return out

def cost_of(ref, geoms, targets, distance):
    total, links = MOVE_WEIGHT * distance, []
    for pad in pads_of[ref]:
        if pad.net not in targets: continue
        geom = geoms[id(pad)]; by_layer = targets[pad.net][0]
        same = [by_layer[layer] for layer in pad.layers if layer in by_layer]
        if same:
            a, b = min((nearest_points(geom, shape) for shape in same), key=lambda pair: pair[0].distance(pair[1]))
            length = a.distance(b); free = True
            if length > 0.05:
                width = class_width.get(class_of(pad.net), 0.25); link = LineString([a, b]).buffer(width / 2, 4)
                for other in pads_of[ref]:
                    if other is not pad and other.net != pad.net and link.distance(geoms[id(other)]) < clearance_of(pad.net, other.net or pad.net) - 1e-3: free = False
                for i in nearby(link.buffer(largest_clearance + 0.1)):
                    it = items[i]
                    if not free: break
                    if not it.alive or it.kind == 'keepout' or it.net == pad.net or not set(it.layers) & set(pad.layers) or (it.kind == 'pad' and part_of(it) == ref): continue
                    if it.kind == 'zone' and it.layers[0] in PLANE_LAYERS: continue
                    if link.distance(it.geom) < clearance_of(pad.net, it.net) - 1e-3: free = False
            total += length + (0.0 if free else LINK_BLOCKED); links.append((pad.ref, round(length, 2), 'free' if free else 'blocked'))
        else:
            length = min(geom.distance(shape) for shape in by_layer.values())
            total += length + OTHER_SIDE; links.append((pad.ref, round(length, 2), 'other side'))
    return total, links

order = [entry['ref'] for entry in plan.get('parts', [])]; dead, moves, report = [], {}, []
# "drop_doubling_tracks_of": [net, ...]: a track of such a net that only doubles its pour (the net keeps every connection without it) is taken out. The pour is
# the planned path of the current; the extra track of the autorouter beside it can shut the way of a neighbour (12-06: a branch boxed in by such a track).
# "drop_doubling_max_width_mm": only tracks up to this width (12-06: a thin branch track that closes a loop with a pour of 11 A carried a quarter of the current,
# because the current divides by the resistance of the two ways, not by what the copper was planned for)
doubling = 0; doubling_limit = float(plan.get('drop_doubling_max_width_mm') or 0)
# "relay_nets": [net, ...]: every free track / via of such a net is taken out; the completion router lays the net again, shortest joint first (a net the
# autorouter led a long way round while the direct way was still taken by copper that has gone since)
relaid = 0
for net in plan.get('relay_nets', []):
    for i, it in enumerate(items):
        if it.alive and it.net == net and it.kind in ('track', 'via') and not it.locked: it.alive = False; dead.append(i); relaid += 1
# "relay_tracks": [{"net": net, "box": [x0, y0, x1, y1], "layers": [layer, ...], "min_width_mm": w, "vias": true}, ...]: only the free tracks of the net that lie
# wholly inside the box (on one of the layers, at least this wide) are taken out, with "vias" its free vias in the box too; the rest of the net stays (12-07: the
# 4 A joint of a shunt net went 70 mm round a connector on the inner layer, the direct corridor of 10 mm being crossed by a thin branch of the neighbour net)
for entry in plan.get('relay_tracks', []):
    x0, y0, x1, y1 = map(float, entry['box']); window = MultiPoint([(x0, y0), (x1, y1)]).envelope
    wanted_layers = set(entry.get('layers') or []); least = float(entry.get('min_width_mm') or 0)
    for i, it in enumerate(items):
        if not it.alive or it.net != entry['net'] or it.kind not in ('track', 'via') or it.locked or not window.contains(it.geom): continue
        if it.kind == 'track' and ((wanted_layers and not wanted_layers & set(it.layers)) or it.width < least - 1e-9): continue
        if it.kind == 'via' and not entry.get('vias'): continue
        it.alive = False; dead.append(i); relaid += 1
# "drop_locked_vias": [{"net": net, "box": [x0, y0, x1, y1]}, ...]: the vias of a fixed array of the net in the box go as well (12-07: a 3 x 3 array joined two
# pours of a 4 A net although its through-hole pin reaches the layer of the other pad by itself: nine needless vias that also shut the way of the neighbour net)
for entry in plan.get('drop_locked_vias', []):
    x0, y0, x1, y1 = map(float, entry['box']); window = MultiPoint([(x0, y0), (x1, y1)]).envelope
    for i, it in enumerate(items):
        if it.alive and it.net == entry['net'] and it.kind == 'via' and window.contains(it.geom): it.alive = False; dead.append(i); relaid += 1
# "drop_vias": [{"net": net, "at": [x, y]}, ...]: single vias by their place (12-07, the owner: vias that change no layer and carry nothing are left-overs of
# earlier routing. The list comes from a via audit: one layer only, or a stitching via without current whose net stays joined without it)
for entry in plan.get('drop_vias', []):
    for i, it in enumerate(items):
        if it.alive and it.kind == 'via' and it.net == entry['net'] and math.hypot(it.ends[0][0] - entry['at'][0], it.ends[0][1] - entry['at'][1]) < 0.05: it.alive = False; dead.append(i); relaid += 1
# "drop_zones": [{"net": net, "layer": layer, "box": [x0, y0, x1, y1]}, ...]: the pours of the net on the layer whose outline lies in the box are taken out
dropped_zones = plan.get('drop_zones', [])
def zone_dropped(net, layer, shape):
    return any(e['net'] == net and e['layer'] == layer and MultiPoint([tuple(e['box'][:2]), tuple(e['box'][2:])]).envelope.buffer(0.01).contains(shape) for e in dropped_zones)
for it in items:
    if it.alive and it.kind == 'zone' and zone_dropped(it.net, it.layers[0], it.geom): it.alive = False; relaid += 1
if relaid: env['rebuild_tree']()
# "clear_forbidden": true: every free track / via that lies in a keepout area of its layer, or closer in plan view than an isolation distance to copper of
# the other side on any layer (a plane too), is taken out; the completion router lays these connections again and knows both rules (12-07: tracks beside
# screw holes, and tracks of the mains side across the corner of the isolation band on three layers)
cleared = 0
if plan.get('clear_forbidden'):
    for i, it in enumerate(items):
        if not it.alive or it.kind not in ('track', 'via') or it.locked: continue
        for j in env['nearby'](it.geom.buffer(env['largest_clearance'] + 0.1)):
            other = items[j]
            if j == i or not other.alive or other.net == it.net and other.kind != 'keepout': continue
            if other.kind == 'keepout': bad = bool(set(other.layers) & set(it.layers)) and it.geom.intersects(other.geom)
            else: need = env['clearance_of'](it.net, other.net, True); bad = need >= env['ISOLATION'] and it.geom.distance(other.geom) < need - env['ACROSS_SLACK'] - 0.001
            if bad: it.alive = False; dead.append(i); cleared += 1; break
    if cleared: env['rebuild_tree']()
for net in plan.get('drop_doubling_tracks_of', []):
    def pieces(): return sorted(sorted(items[i].ref for i in component if items[i].kind == 'pad') for component in components(net))
    before = pieces()
    for i, it in enumerate(items):
        if not it.alive or it.net != net or it.kind not in ('track', 'via') or it.locked: continue
        if doubling_limit and (it.kind != 'track' or it.width > doubling_limit + 1e-9): continue   # with a limit only the thin tracks go: the vias of an array and a wide bridge between two pours stay
        it.alive = False; env['rebuild_tree']()
        if pieces() == before: dead.append(i); doubling += 1
        else: it.alive = True
    env['rebuild_tree']()
FLIP_SIDE = {'F.Cu': 'B.Cu', 'B.Cu': 'F.Cu', 'F.CrtYd': 'B.CrtYd', 'B.CrtYd': 'F.CrtYd'}; flipped = set()
for position, entry in enumerate(plan.get('parts', [])):
    ref = entry['ref']; record = {'ref': ref}; report.append(record)
    # a through-hole part is only moved by an exact "shift" / "rotate" of the plan (12-07: two capacitors across the isolation), never by the search
    exact = 'shift' in entry or 'rotate' in entry
    if ref not in courtyard or not pads_of.get(ref) or ref in has_zone or (any(pad.through for pad in pads_of[ref]) and not exact): record['result'] = 'not a plain surface-mount part on this board'; continue
    waiting = set(order[position + 1:])
    stripped = strip(ref); env['rebuild_tree']()
    flip = bool(entry.get('flip')) and exact and len(pads_of[ref]) == 2 and not any(pad.through for pad in pads_of[ref])
    def turn_over():   # the pads and the courtyard change sides (the tracks on the old side are stripped already)
        for pad in pads_of[ref]: pad.layers = [FLIP_SIDE.get(layer, layer) for layer in pad.layers]
        side[ref] = FLIP_SIDE.get(side.get(ref), side.get(ref))
    if flip: turn_over()
    targets = targets_of(ref, waiting)
    here = legal(ref, 0, 0.0, 0.0); present = cost_of(ref, here, targets, 0.0) if here else (1e9, [])
    record.update({'pads': {pad.ref: pad.net for pad in pads_of[ref]}, 'from': list(origin[ref]), 'cost_before': round(present[0], 2) if here else None, 'links_before': present[1], 'nets_waiting': sorted({pad.net for pad in pads_of[ref] if pad.net} - set(targets))})
    fx, fy, degrees = origin[ref]
    if 'shift' in entry or 'rotate' in entry:
        candidates = [(float(entry.get('rotate', 0)), float(entry.get('shift', [0, 0])[0]), float(entry.get('shift', [0, 0])[1]))]
    else:
        around = entry.get('around', 'net'); centre = (fx, fy)
        if isinstance(around, list): centre = (float(around[0]), float(around[1]))
        elif around != 'net':
            anchor = next((it for it in items if it.kind == 'pad' and it.ref == around), None)
            if anchor is not None: centre = (anchor.geom.centroid.x, anchor.geom.centroid.y)
        elif targets:
            net = min(targets, key=lambda name: targets[name][1]); body = unary_union([pad.geom for pad in pads_of[ref]])
            nearest = min((nearest_points(body, shape)[1] for shape in targets[net][0].values()), key=lambda point: point.distance(body)); centre = (nearest.x, nearest.y)
        radius = float(entry.get('radius', 12.0)); count = int(radius / STEP)
        turns = entry.get('rotations', [0, 90, 180, 270] if len(pads_of[ref]) > 1 else [0])
        candidates = [(float(turn), 0.0, 0.0) for turn in turns if turn] + [(float(turn), centre[0] - fx + ix * STEP, centre[1] - fy + iy * STEP) for turn in turns for ix in range(-count, count + 1) for iy in range(-count, count + 1) if math.hypot(ix, iy) * STEP <= radius + 1e-9]
    def evaluate(candidate):
        geoms = legal(ref, *candidate)
        return (cost_of(ref, geoms, targets, math.hypot(candidate[1], candidate[2])), candidate, geoms) if geoms else None
    scored = sorted(filter(None, map(evaluate, candidates)), key=lambda result: result[0][0])
    if scored and 'shift' not in entry and 'rotate' not in entry:   # finer steps around the best three coarse places
        fine = [(turn, dx + ix * FINE, dy + iy * FINE) for (_, (turn, dx, dy), _) in scored[:3] for ix in range(-4, 5) for iy in range(-4, 5) if ix or iy]
        scored = sorted(scored[:3] + list(filter(None, map(evaluate, fine))), key=lambda result: result[0][0])
    record['legal_places'] = len(scored)
    if not scored and len(candidates) == 1: why = []; legal(ref, *candidates[0], why); record['not_legal_because'] = why
    if not scored or (here and scored[0][0][0] > present[0] - max(2.0, 0.25 * present[0]) and 'shift' not in entry and 'rotate' not in entry and not entry.get('force')):   # a move must pay: a quarter of the cost at least
        for i in stripped: items[i].alive = True   # the part stays: its tracks stay too
        if flip: turn_over()
        env['rebuild_tree'](); record['result'] = 'stays (no legal place is better)'; continue
    (cost, links), (turn, dx, dy), geoms = scored[0]
    for pad in pads_of[ref]: pad.geom = geoms[id(pad)]
    courtyard[ref] = moved(courtyard[ref], ref, turn, dx, dy); dead += stripped; court_tree = STRtree([courtyard[r] for r in court_refs])
    if flip: flipped.add(ref); record['flipped_to'] = side.get(ref)
    moves[ref] = (round(fx + dx, 4), round(fy + dy, 4), turn); origin[ref] = (fx + dx, fy + dy, degrees)   # the pads are already turned: a later look at this part turns from here
    env['rebuild_tree']()
    record.update({'result': 'moved', 'to': [round(fx + dx, 3), round(fy + dy, 3), (degrees + turn) % 360], 'moved_mm': round(math.hypot(dx, dy), 2), 'turned': turn, 'cost_after': round(cost, 2),
                   'links_after': links, 'tracks_and_vias_taken_out': len(stripped)})

# ---- write: the dead tracks / vias go, the moved footprints get their new place (and, when turned, every angle inside them)
text = open(board_path, encoding='utf-8').read()
def block_end(start):
    depth, index = 0, start
    while True:
        if text[index] == '(': depth += 1
        elif text[index] == ')':
            depth -= 1
            if depth == 0: return index + 1
        index += 1
dead_ids = {items[i].uuid for i in dead if items[i].uuid}; pieces, cursor, taken, rewritten = [], 0, 0, 0; added_zones = 0; dropped_pads = 0
import uuid as uuid_module
def turn_angles(block, turn):
    def one(match):
        angle = (float(match.group(3) or 0.0) + turn) % 360
        return '(at %s %s%s)' % (match.group(1), match.group(2), '' if abs(angle) < 1e-9 else ' %g' % angle)
    return re.sub(r'\(at ([-\d.]+) ([-\d.]+)(?: ([-\d.]+))?\)', one, block)
for match in re.finditer(r'\n\t\((segment|via|arc|footprint|zone)[ \n]', text):
    start = match.start() + 2
    if start < cursor: continue
    end = block_end(start); block = text[start:end]
    if match.group(1) == 'zone':
        net = re.search(r'\(net (?:\d+ )?"([^"]*)"\)', block[:400]); layer = re.search(r'\(layer "([^"]+)"\)', block[:400]); outline = block.find('(polygon')
        points = [(float(x), float(y)) for x, y in re.findall(r'\(xy ([-\d.]+) ([-\d.]+)\)', block[outline:block.find('\n\t\t)', outline)])] if outline > 0 else []
        # "add_zones": [{"like": {"net": net, "layer": layer, "box": [x0, y0, x1, y1]}, "name": name, "outline": [[x, y], ...]}, ...]: one more pour with the
        # settings of the pour of the net on the layer whose outline lies in the box, and with this outline (a pour cut in two by hand: the pour that is found
        # keeps one part by "set_zone_outline", the copy gets the other part; the filler fills both)
        for entry in plan.get('add_zones', []):
            like = entry['like']
            if entry.get('used') or not net or not layer or len(points) < 3 or like['net'] != net.group(1) or like['layer'] != layer.group(1): continue
            if not MultiPoint([tuple(like['box'][:2]), tuple(like['box'][2:])]).envelope.buffer(0.01).contains(MultiPoint(points).envelope): continue
            rows = '\n'.join('\t\t\t\t' + ' '.join('(xy %s %s)' % (x, y) for x, y in entry['outline'][k:k + 6]) for k in range(0, len(entry['outline']), 6))
            head = block[:outline]; head = re.sub(r'\(uuid "?[-0-9a-f]+"?\)', '(uuid "%s")' % uuid_module.uuid4(), head, count=1)
            head = re.sub(r'\(name "[^"]*"\)', '(name "%s")' % entry['name'], head, count=1)
            pieces.append(text[cursor:start]); pieces.append(head + '(polygon\n\t\t\t(pts\n%s\n\t\t\t)\n\t\t)\n\t)\n\t' % rows); cursor = start; entry['used'] = True; added_zones += 1
        if net and layer and len(points) > 2 and zone_dropped(net.group(1), layer.group(1), MultiPoint(points).envelope): pieces.append(text[cursor:match.start()]); cursor = end; taken += 1
        elif net and layer and len(points) > 2:
            # "set_zone_outline": [{"net": net, "layer": layer, "box": [x0, y0, x1, y1], "outline": [[x, y], ...]}, ...]: the pour of the net on the layer whose
            # outline lies in the box gets this outline (a pour drawn by hand where the planned one made a needless layer change; the filler keeps the distances)
            for entry in plan.get('set_zone_outline', []):
                if entry['net'] != net.group(1) or entry['layer'] != layer.group(1) or entry.get('used'): continue
                if not MultiPoint([tuple(entry['box'][:2]), tuple(entry['box'][2:])]).envelope.buffer(0.01).contains(MultiPoint(points).envelope): continue
                close = start + outline + (block_end(start + outline) - (start + outline))
                rows = '\n'.join('\t\t\t\t' + ' '.join('(xy %s %s)' % (x, y) for x, y in entry['outline'][k:k + 6]) for k in range(0, len(entry['outline']), 6))
                pieces.append(text[cursor:start + outline]); pieces.append('(polygon\n\t\t\t(pts\n%s\n\t\t\t)\n\t\t)' % rows); cursor = close; entry['used'] = True; rewritten += 1; break
    elif match.group(1) == 'footprint':
        reference = re.search(r'\(property "Reference" "([^"]*)"', block)
        # "drop_pads": [{"ref": ref, "at": [x, y]}, ...]: the pad of the part that stands at this place of the board is taken out of its footprint (a fixing
        # hole of a heatsink the owner gave up: 12-07, the hole and its keepout stood in the only short way of a power net)
        wanted = [entry for entry in plan.get('drop_pads', []) if reference and entry['ref'] == reference.group(1)]
        if wanted:
            origin = re.search(r'\(at ([-\d.]+) ([-\d.]+)(?: ([-\d.]+))?\)', block); turn_now = math.radians(float(origin.group(3) or 0.0)); kept, at = [], 0
            for pad in re.finditer(r'\n\t\t\(pad ', block):
                if pad.start() < at: continue
                first = pad.start() + 3; depth, index = 0, first
                while True:
                    if block[index] == '(': depth += 1
                    elif block[index] == ')':
                        depth -= 1
                        if depth == 0: break
                    index += 1
                place = re.search(r'\(at ([-\d.]+) ([-\d.]+)', block[first:index]); px, py = float(place.group(1)), float(place.group(2))
                x = float(origin.group(1)) + px * math.cos(turn_now) + py * math.sin(turn_now); y = float(origin.group(2)) - px * math.sin(turn_now) + py * math.cos(turn_now)
                if any(math.hypot(x - entry['at'][0], y - entry['at'][1]) < 0.05 for entry in wanted): kept.append(block[at:pad.start()]); at = index + 1; dropped_pads += 1
            block = ''.join(kept) + block[at:]
            if reference.group(1) not in moves: pieces.append(text[cursor:start]); pieces.append(block); cursor = end; continue
        if not reference or reference.group(1) not in moves: continue
        at = re.search(r'\(at ([-\d.]+) ([-\d.]+)(?: ([-\d.]+))?\)', block)
        x, y, turn = moves[reference.group(1)]; angle = (float(at.group(3) or 0.0) + turn) % 360
        rest = turn_angles(block[at.end():], turn) if turn else block[at.end():]
        block = block[:at.start()] + '(at %s %s%s)' % (x, y, '' if abs(angle) < 1e-9 else ' %g' % angle) + rest
        if reference.group(1) in flipped: block = re.sub(r'"([FB])\.(Cu|Paste|Mask|SilkS|Fab|CrtYd|Adhes)"', lambda m: '"%s.%s"' % ('B' if m.group(1) == 'F' else 'F', m.group(2)), block)
        pieces.append(text[cursor:start]); pieces.append(block); cursor = end; rewritten += 1
    else:
        uuid = re.search(r'\(uuid "?([-0-9a-f]+)"?\)', block)
        if uuid and uuid.group(1) in dead_ids: pieces.append(text[cursor:match.start()]); cursor = end; taken += 1
pieces.append(text[cursor:]); text = ''.join(pieces)
open(out_path, 'w', encoding='utf-8').write(text)

if '--verify' in args and moves:   # read the written board again with the same parser: every pad of a moved part must have the planned place and shape
    again = {'__file__': router, '__name__': 'replace_parts_check'}
    sys.argv = [router, out_path, os.devnull, '--pro', option('--pro', board_path.rsplit('.', 1)[0] + '.kicad_pro'), '--matrix', option('--matrix', board_path.rsplit('.', 1)[0] + '.clearance_matrix.json')]
    exec(compile(source.split('\ntransaction = 0')[0], router, 'exec'), again); sys.argv = saved
    worst = 0.0
    for it in again['items']:
        if it.kind == 'pad' and part_of(it) in moves:
            worst = max(worst, min(it.geom.symmetric_difference(pad.geom).area for pad in pads_of[part_of(it)] if pad.ref == it.ref))
    print('verify: largest area by which a written pad differs from its planned shape %.4f mm2' % worst)
    if worst > 0.02: print('verify FAILED'); sys.exit(1)
if report_path: json.dump(report, open(report_path, 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
print('replace parts: asked %d; moved %d; stay %d; nets to lay again %d (%d tracks and vias); tracks that only doubled a pour %d; tracks and vias taken out %d (of %d planned); footprints rewritten %d; largest move %.1f mm; tracks and vias in keepout areas or inside an isolation distance cleared %d; pours added by hand %d; pads taken out of footprints %d'
      % (len(report), len(moves), len(report) - len(moves), len(plan.get('relay_nets', [])), relaid, doubling, taken, len(dead_ids), rewritten, max((r.get('moved_mm', 0.0) for r in report), default=0.0), cleared, added_zones, dropped_pads))
