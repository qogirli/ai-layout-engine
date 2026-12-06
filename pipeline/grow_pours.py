"""Widen the high-current pours of a routed board where they are narrower than planned and there is room beside them.

usage: grow_pours.py BOARD OUT_BOARD --trunks power_trunks.json [--report R.json] [--factor 1.15] [--verify] [--pro ...] [--matrix ...]
       prints one line of counts only; the report (pours, areas) is for the private data repository.

Why (12-06): the trunk router lays a pour as a corridor between the pads of its net and lets it narrow near the pads and wherever its search grid found no
wider way. On the finished board the current-density check still showed mains pours with stretches of 1.5 mm that carry 11 A, with free board on both sides.
A person at the layout tool drags the edge of such a pour outwards until it meets the distance to the next copper. This step does the same on the outline of
every pour of a net of the trunk rules, widest nets first:
  - the part of the outline that is narrower than the wanted width (planned width of the net x factor) is found in bands of 0.5 mm of width;
  - each band grows sideways by what it lacks, inside the ALLOWED area of its layer: the board without a strip along the edge, without the copper of other
    nets (pads, tracks, vias, the outlines of their pours) widened by the preferred distance of the two classes (never less than the clearance of the zone),
    without the holes and the keepout areas; the copper of the own net is no obstacle;
  - slivers are dropped, the outline as it was always stays, and what is not connected to it is dropped; a hole in the result (growth around an island of
    another net) is opened by a narrow slot to the outside, so that the zone keeps one simple outline.
  - last, the outline gives way where it lies closer to a pad, track or via of another net than the preferred distance of the two classes (with a rule value
    that is only the floor of such a pair the filler would fill up to the floor); not where that would cut the pour in two or take it off one of its own
    pads or vias.
The pours grown first are obstacles for the later ones. The filler of KiCad then fills the new outlines with the project rules; nothing here can make a
clearance error, the check after the refill says whether everything is still connected.
"""
import sys, os, re, json, math

args = sys.argv[1:]
def option(name, default=None): return args[args.index(name) + 1] if name in args else default
board_path, out_path = args[0], args[1]
trunks = json.load(open(option('--trunks'), encoding='utf-8')); report_path = option('--report'); FACTOR = float(option('--factor', 1.15))
router = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'rescue_router.py')
source = open(router, encoding='utf-8').read().split('\nrebuild_tree()\nreport = {')[0]   # parser, rules and items of the completion router


def load(path):
    saved = sys.argv[:]; sys.argv = [router, path, os.devnull]
    stem = board_path[:-len('.kicad_pcb')]   # the rule files beside the board that was given, also for the board that was written
    for name, beside in (('--pro', stem + '.kicad_pro'), ('--matrix', stem + '.clearance_matrix.json')):
        if name in args: sys.argv += [name, option(name)]
        elif path != board_path and os.path.exists(beside): sys.argv += [name, beside]
    env = {'__file__': router, '__name__': 'grow_pours_env'}
    exec(compile(source, router, 'exec'), env); sys.argv = saved
    return env


env = load(board_path)
from shapely.geometry import Polygon, LineString, box
from shapely.ops import unary_union, nearest_points
items, clearance_of, outline, holes, nearby, zone_outlines = (env[k] for k in ('items', 'clearance_of', 'outline', 'holes', 'nearby', 'zone_outlines'))
HOLE_CLEARANCE, largest_clearance = env['HOLE_CLEARANCE'], env['largest_clearance']
env['rebuild_tree']()
STEP, EDGE, MARGIN, SLIVER, SLOT, SMALL_BAND, OWN_GAP = 0.5, 1.0, 0.05, 0.8, 0.3, 0.2, 0.3
wanted_width = {}
for trunk in trunks.get('trunks', []): wanted_width[trunk['net']] = max(wanted_width.get(trunk['net'], 0.0), float(trunk['width_mm']) * FACTOR)
inside = outline.buffer(-EDGE) if outline is not None else None


def polygons(geom):
    if geom.is_empty: return []
    return [geom] if geom.geom_type == 'Polygon' else [g for g in getattr(geom, 'geoms', []) if g.geom_type == 'Polygon' and not g.is_empty]


def opening(shape, width):
    """the part of the shape that is at least this wide"""
    return shape.buffer(-width / 2, 8).buffer(width / 2, 8)


def narrow_area(shape, width):
    return max(0.0, shape.area - opening(shape, width).intersection(shape).area)


def trim(index, piece):
    """the outline gives way where it lies closer to copper of another net than the preferred distance of the two classes (the filler would fill up to the
    rule value, which is the floor for such a pair); not where that would cut the pour in two or take it off one of its own pads or vias"""
    net, zone_name, layer, shape, zone_clearance, zone_min_width = zone_outlines[index]; count = 0
    own = [items[other] for other in nearby(piece) if items[other].alive and items[other].net == net and layer in items[other].layers and items[other].kind in ('pad', 'via') and items[other].geom.intersects(piece)]
    for other in nearby(piece.buffer(largest_clearance + zone_clearance)):
        it = items[other]
        if not it.alive or layer not in it.layers or it.kind in ('zone', 'keepout') or not it.net or it.net == net: continue
        need = max(clearance_of(net, it.net, True), zone_clearance); rule = max(clearance_of(net, it.net), zone_clearance)
        if need <= rule + 1e-6 or it.geom.distance(piece) >= need - 0.02: continue
        left = piece.difference(it.geom.buffer(need + MARGIN, 8)); parts = polygons(left)
        if not parts: continue
        best = max(parts, key=lambda p: p.area)
        if best.interiors or best.area < 0.97 * left.area: continue
        if any(pad.geom.intersection(best).area < 0.6 * pad.geom.intersection(piece).area for pad in own): continue
        piece = best; count += 1
    return piece, count


trimmed = 0
shapes = {index: entry[3] for index, entry in enumerate(zone_outlines)}   # the outlines as they stand now (grown ones replace the old)
order = sorted((index for index, entry in enumerate(zone_outlines) if entry[0] in wanted_width), key=lambda index: (-wanted_width[zone_outlines[index][0]], zone_outlines[index][1]))
rows = []; new_shape = {}
for index in order:
    net, zone_name, layer, shape, zone_clearance, zone_min_width = zone_outlines[index]
    target = wanted_width[net]; before = narrow_area(shape, target / FACTOR)
    own = [items[other] for other in nearby(shape) if items[other].alive and items[other].net == net and layer in items[other].layers and items[other].kind in ('pad', 'via') and items[other].geom.intersects(shape)]
    if sum(1 for it in own if it.kind == 'pad') <= 1 and not any(it.kind == 'via' for it in own): before = 0.0   # a cap on one pad carries no current from anywhere to anywhere
    if before < 0.5 or inside is None:
        piece, count = trim(index, shape); trimmed += count
        if count: shapes[index] = piece; new_shape[(zone_name, layer)] = piece
        rows.append({'pour': zone_name, 'layer': layer, 'narrow_mm2': [round(before, 1), round(before, 1)], 'added_mm2': 0.0, 'trimmed': count}); continue
    reach = target / 2 + largest_clearance + zone_clearance + 1.0; region = shape.buffer(reach, 4)
    cut = []
    for other in nearby(region):
        it = items[other]
        if not it.alive or layer not in it.layers or it.kind == 'zone' or (it.net == net and it.kind != 'keepout'): continue
        if it.kind == 'keepout': cut.append(it.geom.buffer(0.2, 4)); continue
        cut.append(it.geom.buffer(max(clearance_of(net, it.net, True), zone_clearance) + MARGIN, 8))
    for other, entry in enumerate(zone_outlines):
        if other == index or entry[2] != layer or shapes[other].distance(shape) > 2 * reach: continue
        if entry[0] == net: cut.append(shapes[other].buffer(OWN_GAP, 8))   # another pour of the net: the check of KiCad takes two zones of one priority that overlap as an error, on one net too
        else: cut.append(shapes[other].buffer(max(clearance_of(net, entry[0], True), zone_clearance, entry[4]) + MARGIN, 8))
    cut += [hole.buffer(max(HOLE_CLEARANCE, zone_clearance) + MARGIN, 8) for hole in holes if hole.distance(shape) < reach]
    allowed = inside.intersection(region).difference(unary_union(cut)) if cut else inside.intersection(region)
    grown = shape; wider = shape; below = 0.0
    levels = [k * STEP for k in range(1, int(target / STEP + 1e-9) + 1)]; levels += [target] if target - (levels[-1] if levels else 0.0) > 0.05 else []
    for width in levels:   # the band of the outline whose width lies between the level below and this one grows by what it lacks
        at_least = opening(shape, width).intersection(shape)
        band = [piece for piece in polygons(wider.difference(at_least)) if piece.area >= SMALL_BAND]   # the corners of a wide part are no band
        if band: grown = grown.union(unary_union(band).buffer((target - (below + width) / 2) / 2, 8).intersection(allowed))
        wider = at_least; below = width
    sliver = min(SLIVER, target / 4)   # horns and teeth thinner than twice this are cut off (a pour with a ragged edge); a thin trunk keeps its thin gain
    grown = grown.buffer(-sliver, 8).buffer(sliver, 8).intersection(allowed.union(shape)).union(shape)
    grown = unary_union([piece for piece in polygons(grown) if piece.intersects(shape)])
    for _ in range(40):   # a zone keeps one simple outline: a hole gets a slot to the outside
        piece = max(polygons(grown), key=lambda p: p.area)
        if not piece.interiors: break
        ring = min(piece.interiors, key=lambda r: r.distance(piece.exterior)); a, b = nearest_points(ring, piece.exterior)
        if LineString([(a.x, a.y), (b.x, b.y)]).distance(shape) < SLOT:   # the shortest slot would cut the pour as it was: the nearest way out that does not
            ways = sorted((nearest_points(ring, piece.exterior.interpolate(k * 0.5)) for k in range(int(piece.exterior.length / 0.5) + 1)), key=lambda pair: pair[0].distance(pair[1]))
            a, b = next((pair for pair in ways if LineString([(pair[0].x, pair[0].y), (pair[1].x, pair[1].y)]).distance(shape) >= SLOT), (a, b))
        direction = (b.x - a.x, b.y - a.y); span = math.hypot(*direction) or 1.0; ux, uy = direction[0] / span, direction[1] / span
        grown = grown.difference(LineString([(a.x - ux * 0.2, a.y - uy * 0.2), (b.x + ux * 0.2, b.y + uy * 0.2)]).buffer(SLOT / 2, 4))
    pieces = [piece for piece in polygons(grown) if piece.intersects(shape)]
    piece = max(pieces, key=lambda p: p.area).simplify(0.005) if pieces else shape
    why = 'hole left' if piece.interiors else 'not valid' if not piece.is_valid else 'old outline cut' if not piece.buffer(0.01).contains(shape) else 'no room' if piece.area < shape.area + 0.5 else ''
    if why: piece = shape   # nothing gained or not one simple outline: as it was
    piece, count = trim(index, piece); trimmed += count
    if why and not count: rows.append({'pour': zone_name, 'layer': layer, 'narrow_mm2': [round(before, 1), round(before, 1)], 'added_mm2': 0.0, 'why': why}); continue
    shapes[index] = piece; new_shape[(zone_name, layer)] = piece
    rows.append({'pour': zone_name, 'layer': layer, 'net': net, 'wanted_mm': round(target, 2), 'narrow_mm2': [round(before, 1), round(narrow_area(piece, target / FACTOR), 1)], 'added_mm2': round(max(0.0, piece.area - shape.area), 1), 'trimmed': count, 'why': why})

# ---- the board file: the outline polygon of each widened zone is written again (the filled polygons are made again by the refill)
text = open(board_path, encoding='utf-8').read()


def block_end(start):
    depth = 0; position = start; quoted = False
    while position < len(text):
        ch = text[position]
        if quoted: quoted = ch != '"' or text[position - 1] == '\\'
        elif ch == '"': quoted = True
        elif ch == '(': depth += 1
        elif ch == ')':
            depth -= 1
            if depth == 0: return position + 1
        position += 1
    return len(text)


tidy = lambda value: f'{value:.4f}'.rstrip('0').rstrip('.')
edits = []
for match in re.finditer(r'\n\t\(zone\n', text):
    start = match.start() + 1; end = block_end(start + 1); block = text[start:end]
    name = re.search(r'\(name "([^"]*)"\)', block); layer = re.search(r'\(layer "([^"]*)"\)', block)
    if not name or not layer or (name.group(1), layer.group(1)) not in new_shape: continue
    first = block.find('\n\t\t(polygon')
    if first < 0 or block.count('\n\t\t(polygon') != 1: continue
    stop = block_end(start + first + 3) - start
    points = list(new_shape[(name.group(1), layer.group(1))].exterior.coords)[:-1]
    lines = [' '.join(f'(xy {tidy(x)} {tidy(y)})' for x, y in points[k:k + 6]) for k in range(0, len(points), 6)]
    polygon = '\n\t\t(polygon\n\t\t\t(pts\n' + '\n'.join('\t\t\t\t' + line for line in lines) + '\n\t\t\t)\n\t\t)'
    edits.append((start + first, start + stop, polygon, (name.group(1), layer.group(1))))
written = set()
for first, stop, polygon, key in sorted(edits, reverse=True): text = text[:first] + polygon + text[stop:]; written.add(key)
open(out_path, 'w', encoding='utf-8', newline='\n').write(text)

failures = 0
if '--verify' in args:   # the board that was written is read again: every widened pour has the outline that was meant
    again = {(entry[1], entry[2]): entry[3] for entry in load(out_path)['zone_outlines']}
    for key in written:
        if key not in again or abs(again[key].area - new_shape[key].area) > 0.05 or again[key].symmetric_difference(new_shape[key]).area > 0.05: failures += 1; print('verify FAILED', key[1])
    if len(again) != len({(entry[1], entry[2]) for entry in zone_outlines}): failures += 1; print('verify FAILED: number of pours')
    keys = sorted(again); original = {(entry[1], entry[2]): entry[3] for entry in zone_outlines}
    for i, first in enumerate(keys):   # no two pours of a layer overlap more than they did (the check of KiCad: zones of one priority must not intersect)
        for second in keys[i + 1:]:
            if first[1] != second[1] or not (first in written or second in written) or not again[first].intersects(again[second]): continue
            if again[first].intersection(again[second]).area > original[first].intersection(original[second]).area + 0.01: failures += 1; print('verify FAILED: pours overlap on', first[1])
widened = [row for row in rows if row['added_mm2'] > 0 and (row['pour'], row['layer']) in written]
print('grow pours: pours of trunk nets %d; widened %d; copper narrower than planned %.0f -> %.0f mm2; copper added %.0f mm2; places where an outline gave way to the preferred distance %d; outlines not written %d; verify failures %d'
      % (len(rows), len(widened), sum(row['narrow_mm2'][0] for row in rows), sum(row['narrow_mm2'][1] if (row['pour'], row['layer']) in written or row['added_mm2'] == 0 else row['narrow_mm2'][0] for row in rows),
         sum(row['added_mm2'] for row in widened), trimmed, len(new_shape) - len(written), failures))
if report_path: json.dump({'factor': FACTOR, 'pours': rows}, open(report_path, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
