"""Pad pairs that stand closer than their rule: move one of the two parts a little (plain python + shapely, works on the board text).

usage: pad_pair_nudge.py BOARD OUT_BOARD [--max 1.5] [--trunks trunks_CP15.json] [--report nudge.json] [--pro ...] [--matrix ...]
       prints one line of counts only; the report (parts, distances) is for the private data repository.

Why (12-06): the parts were placed before every net had its voltage class. With the classes of rules/net_classes.json five pad pairs of different parts stand
1.3 - 1.8 mm apart where the rule asks for 1.8 - 2.5 mm. No track can repair that: the router cannot even leave such a pad ("no free start"), and DRC reports
the pair whatever is routed. A person at the layout tool would push one of the two parts aside by a millimetre; this step does the same before the pours and
the routing:
  - for every pad pair of two different parts and two different nets that is closer than the clearance of its classes, one of the two parts is moved (no
    turning) by the smallest displacement (0.05 mm steps, at most --max mm) after which
      * every pad of the part keeps the class clearance from every pad of every other part, and the hole clearance from the non-plated holes,
      * its courtyard overlaps no other courtyard on its side more than it did before, and stays inside the board outline,
      * none of its pads comes closer to a trunk pour of another net than the class clearance (or than it was), and a pad that lay on the pour of its own
        net still lies on it;
  - of the two parts the one with the smaller move is taken; a part with a pad on a trunk net only when the other one cannot move.
A pair that cannot be solved within --max stays as it is and is counted: it needs the placement itself (the local re-place of the trunk-first run)."""
import sys, os, re, json, math, collections

args = sys.argv[1:]
def option(name, default=None): return args[args.index(name) + 1] if name in args else default
board_path, out_path = args[0], args[1]
MAX_MOVE = float(option('--max', '1.5')); STEP = 0.05; trunks_path = option('--trunks'); report_path = option('--report')
router = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'rescue_router.py')
source = open(router, encoding='utf-8').read().split('transaction += 1   # the items')[0]   # the parser and the rules of the completion router
saved = sys.argv[:]; sys.argv = [router, board_path, os.devnull]
for name in ('--pro', '--matrix'):
    if name in args: sys.argv += [name, option(name)]
env = {'__file__': router, '__name__': 'pad_pair_nudge_env'}
exec(compile(source, router, 'exec'), env)
sys.argv = saved
from shapely.geometry import Point, Polygon, MultiPoint, LineString
from shapely.affinity import translate
from shapely.ops import unary_union
from shapely.strtree import STRtree
items, clearance_of, outline, holes, largest_clearance, root, find = (env[k] for k in ('items', 'clearance_of', 'outline', 'holes', 'largest_clearance', 'root', 'find'))
HOLE_CLEARANCE = env['HOLE_CLEARANCE']
part_of = lambda pad: pad.ref.rsplit('.', 1)[0]
pads = [it for it in items if it.kind == 'pad']
pads_of = collections.defaultdict(list)
for pad in pads: pads_of[part_of(pad)].append(pad)

# ---- courtyards: the hull of what the footprint draws on its courtyard layer (board coordinates); without one, the hull of its pads plus 0.25 mm
courtyard, side = {}, {}
for fp in find(root, 'footprint'):
    at = find(fp, 'at')[0]; fx, fy = float(at[1]), float(at[2]); angle = math.radians(float(at[3]) if len(at) > 3 else 0.0)
    ref = next((p[2] for p in find(fp, 'property') if p[1] == 'Reference'), '?')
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
through_parts = {ref for ref, group in pads_of.items() if any(pad.through for pad in group)}   # a part with wired pins takes room on both sides

# ---- trunk pours as planned (the board has them only after apply_trunks)
pours = collections.defaultdict(list)   # layer -> [(net, polygon)]
if trunks_path and os.path.exists(trunks_path):
    for net, by_layer in (json.load(open(trunks_path, encoding='utf-8')).get('zones') or {}).items():
        for layer, entries in by_layer.items():
            for entry in entries:
                if len(entry.get('outline') or []) >= 3:
                    shape = Polygon(entry['outline'])
                    pours[layer].append((net, shape if shape.is_valid else shape.buffer(0)))
trunk_nets = {net for group in pours.values() for net, shape in group}

def pour_state(pad, geom):
    """per pour near the pad: (pour index, gap) for pours of other nets, (pour index, True / False = lies on it) for pours of its own net"""
    state = {}
    for layer in pad.layers:
        for index, (net, shape) in enumerate(pours.get(layer, [])):
            if net == pad.net: state[(layer, index)] = shape.intersects(geom)
            elif pad.net: state[(layer, index)] = shape.distance(geom)
    return state

def violations():
    tree = STRtree([pad.geom for pad in pads]); found = []
    for i, a in enumerate(pads):
        if not a.net: continue
        for j in tree.query(a.geom.buffer(largest_clearance + 0.1)):
            b = pads[j]
            if j <= i or not b.net or b.net == a.net or part_of(a) == part_of(b) or not set(a.layers) & set(b.layers): continue
            need = clearance_of(a.net, b.net); gap = a.geom.distance(b.geom)
            if gap < need - 0.001: found.append((a, b, gap, need))
    return found

def legal_move(ref, dx, dy):
    moved_court = translate(courtyard[ref], dx, dy)
    if outline is not None and not moved_court.within(outline): return False
    for other, shape in courtyard.items():
        if other == ref or not (side.get(other) == side.get(ref) or other in through_parts or ref in through_parts): continue
        if moved_court.intersects(shape) and moved_court.intersection(shape).area > courtyard[ref].intersection(shape).area + 1e-4: return False
    for pad in pads_of[ref]:
        geom = translate(pad.geom, dx, dy)
        for j in pad_tree.query(geom.buffer(largest_clearance + 0.1)):
            other = pads[j]
            if part_of(other) == ref or not set(other.layers) & set(pad.layers): continue
            if pad.net and pad.net == other.net: continue
            if geom.distance(other.geom) < clearance_of(pad.net, other.net) - 0.001: return False
        if any(geom.distance(hole) < HOLE_CLEARANCE - 0.001 for hole in holes): return False
        before = pour_state(pad, pad.geom)
        for key, now in pour_state(pad, geom).items():
            net = pours[key[0]][key[1]][0]
            if net == pad.net:
                if before[key] and not now: return False
            elif now < min(clearance_of(pad.net, net), before[key]) - 0.001: return False
    return True

offsets = sorted(((ix * STEP, iy * STEP) for ix in range(-int(MAX_MOVE / STEP), int(MAX_MOVE / STEP) + 1) for iy in range(-int(MAX_MOVE / STEP), int(MAX_MOVE / STEP) + 1)
                  if 0 < math.hypot(ix * STEP, iy * STEP) <= MAX_MOVE + 1e-9), key=lambda d: (round(math.hypot(*d), 4), d))
start = violations(); moves, given_up = {}, []
for round_number in range(20):
    open_pairs = [v for v in violations() if (v[0].ref, v[1].ref) not in given_up]
    if not open_pairs: break
    a, b, gap, need = open_pairs[0]
    pad_tree = STRtree([pad.geom for pad in pads]); best = None
    for ref in (part_of(a), part_of(b)):
        if ref not in courtyard: continue
        on_trunk = any(pad.net in trunk_nets for pad in pads_of[ref])
        move = next((d for d in offsets if legal_move(ref, *d)), None)
        if move is None: continue
        key = (on_trunk, round(math.hypot(*move), 4), len(pads_of[ref]))
        if best is None or key < best[0]: best = (key, ref, move)
    if best is None: given_up.append((a.ref, b.ref)); continue
    _, ref, (dx, dy) = best
    for pad in pads_of[ref]: pad.geom = translate(pad.geom, dx, dy)
    courtyard[ref] = translate(courtyard[ref], dx, dy)
    total = moves.get(ref, (0.0, 0.0)); moves[ref] = (round(total[0] + dx, 4), round(total[1] + dy, 4))
left = violations()

# ---- write: only the (at ...) of the moved footprints changes
text = open(board_path, encoding='utf-8').read(); done = 0
if moves:
    pieces, cursor = [], 0
    for match in re.finditer(r'\n\t\(footprint ', text):
        depth, index = 0, match.start() + 2
        while True:
            if text[index] == '(': depth += 1
            elif text[index] == ')':
                depth -= 1
                if depth == 0: break
            index += 1
        block = text[match.start():index + 1]
        reference = re.search(r'\(property "Reference" "([^"]*)"', block)
        if not reference or reference.group(1) not in moves: continue
        at = re.search(r'\n\t\t\(at ([-\d.]+) ([-\d.]+)((?: [-\d.]+)?)\)', block)
        if not at: continue
        dx, dy = moves[reference.group(1)]
        new_at = '\n\t\t(at %s %s%s)' % (round(float(at.group(1)) + dx, 4), round(float(at.group(2)) + dy, 4), at.group(3))
        pieces.append(text[cursor:match.start() + at.start()]); pieces.append(new_at); cursor = match.start() + at.end(); done += 1
    pieces.append(text[cursor:]); text = ''.join(pieces)
open(out_path, 'w', encoding='utf-8').write(text)
largest = max((math.hypot(*move) for move in moves.values()), default=0.0)
if report_path:
    json.dump({'pairs_before': [{'a': a.ref, 'a_net': a.net, 'b': b.ref, 'b_net': b.net, 'gap_mm': round(gap, 2), 'rule_mm': need} for a, b, gap, need in start],
               'moves_mm': moves, 'pairs_left': [{'a': a.ref, 'b': b.ref, 'gap_mm': round(gap, 2), 'rule_mm': need} for a, b, gap, need in left]},
              open(report_path, 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
print('pad pair nudge: pad pairs closer than their rule %d; parts moved %d (footprints rewritten %d, largest move %.2f mm); pairs left %d'
      % (len(start), len(moves), done, largest, len(left)))
