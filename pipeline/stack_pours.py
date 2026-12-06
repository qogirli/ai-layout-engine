"""Lay a second pour on an inner signal layer over the stretches of the high-current pours that are narrower than planned, stitched to them by vias.

usage: stack_pours.py BOARD OUT_BOARD --trunks power_trunks.json [--min-area 6] [--report R.json] [--verify]
       prints one line of counts only; the report (pours, places) is for the private data repository.

Why (12-06): after the pours were widened, stretches stay narrow where copper of other nets stands on both sides on their layer (a neck between two pads,
a pour between two others). The inner signal layer is mostly empty under them. A person would lay the same net on that layer over the neck and tie the
two layers together with vias before and after it: the current divides over two sheets on the same path (no loop: the sheets lie on each other).
  - a neck is a piece of the filled pour that is narrower than 0.9 of the planned width of its net, at least --min-area mm2;
  - the stack is a new pour of the net on the inner layer: over the neck (a third of the planned width wider on each side where there is room) and over
    the pour up to 4 mm beyond both ends of the neck, inside the free area of the inner layer. Free means: the preferred distance of the two classes
    (at least the clearance of a pour) to the copper and the pours of other nets on that layer, half of it (at least 0.5 mm) in plan view to the copper
    of other nets on the outer layer next to it (0.2 mm of board lie between the two), the whole of it on every layer for a pair with an isolation
    distance, 1 mm to the board edge, holes and keepout areas;
  - at each end of the neck vias on a 1.3 mm lattice join the stack and the pour, nearest to the neck first: as many as half of the current of the
    trunk needs at 0.6 A a via (at least six) where they fit, and no joint with fewer than that current needs at 1.4 A a via; a via keeps the preferred
    distances on every layer and does not cut a plane in two (the rules of the step that adds vias to the arrays). An array of the net that stands
    at an end already, and a plated-through pad of the net under the stack, join the layers as well. A stack is laid only if two of its joints
    have the neck between them (else it would be no second way past the neck).
The filler of KiCad fills the new pours with the project rules; the check after the refill says whether everything is still connected.
"""
import sys, os, re, json, math, uuid

args = sys.argv[1:]
def option(name, default=None): return args[args.index(name) + 1] if name in args else default
board_path, out_path = args[0], args[1]
trunks_path = option('--trunks'); trunks = json.load(open(trunks_path, encoding='utf-8')); report_path = option('--report'); MIN_AREA = float(option('--min-area', 6))
router = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'rescue_router.py')
source = open(router, encoding='utf-8').read().split('\nrebuild_tree()\nreport = {')[0]   # parser, rules and items of the completion router


def load(path):
    saved = sys.argv[:]; sys.argv = [router, path, os.devnull, '--trunks', trunks_path]
    stem = board_path[:-len('.kicad_pcb')]   # the rule files beside the board that was given, also for the board that was written
    for name, beside in (('--pro', stem + '.kicad_pro'), ('--matrix', stem + '.clearance_matrix.json')):
        if name in args: sys.argv += [name, option(name)]
        elif path != board_path and os.path.exists(beside): sys.argv += [name, beside]
    env = {'__file__': router, '__name__': 'stack_pours_env'}
    exec(compile(source, router, 'exec'), env); sys.argv = saved
    return env


env = load(board_path)
from shapely.geometry import Point, LineString
from shapely.ops import unary_union, nearest_points
items, clearance_of, outline, holes, nearby, zone_outlines = (env[k] for k in ('items', 'clearance_of', 'outline', 'holes', 'nearby', 'zone_outlines'))
COPPER, PLANE_LAYERS, HOLE_CLEARANCE, VIA_PAD_GAP, largest_clearance, base_clearance = (env[k] for k in ('COPPER', 'PLANE_LAYERS', 'HOLE_CLEARANCE', 'VIA_PAD_GAP', 'largest_clearance', 'base_clearance'))
PITCH, VIA, DRILL = env['ARRAY_PITCH'], env['ARRAY_VIA'], env['ARRAY_DRILL']
env['rebuild_tree']()
EDGE, MARGIN, PLANE_MARGIN, REACH, OWN_GAP, SLOT, THIN, PER_END, ISOLATION, ZONE_CLEARANCE = 1.0, 0.05, 0.3, 4.0, 0.3, 0.3, 0.6, 6, 5.0, 0.5
inside = outline.buffer(-EDGE) if outline is not None else None
OUTER = [COPPER[0], COPPER[-1]]; STACK_LAYERS = [layer for layer in COPPER if layer not in OUTER and layer not in PLANE_LAYERS]
width = {}; amps = {}
for trunk in trunks.get('trunks', []):
    width[trunk['net']] = max(width.get(trunk['net'], 0.0), float(trunk['width_mm'])); amps[trunk['net']] = max(amps.get(trunk['net'], 0.0), float(trunk.get('amps') or 0))


def polygons(geom):
    if geom.is_empty: return []
    return [geom] if geom.geom_type == 'Polygon' else [g for g in getattr(geom, 'geoms', []) if g.geom_type == 'Polygon' and not g.is_empty]


fills = {}
for it in items:
    if it.alive and it.kind == 'zone': fills.setdefault((it.net, it.layers[0]), []).append(it.geom)
fill_of = {key: unary_union(shapes) for key, shapes in fills.items()}
plane_shape = {index: it.geom for index, it in enumerate(items) if it.alive and it.kind == 'zone' and it.layers[0] in PLANE_LAYERS}
new_zones = []    # (net, layer, shape, index of the pour it lies over, name)
new_vias = []     # (net, point)
blocked = {}      # what stood in the way of a via (for the report)
def block(reason): blocked[reason] = blocked.get(reason, 0) + 1


def free_area(net, layer, region):
    """the part of the region where a pour of the net may lie on the (inner) layer"""
    cut = []; here = COPPER.index(layer)
    for index in nearby(region.buffer(largest_clearance + ZONE_CLEARANCE + 1.0)):
        it = items[index]
        if not it.alive or it.net == net or (it.kind == 'zone' and it.layers[0] in PLANE_LAYERS): continue
        if it.kind == 'keepout':
            if layer in it.layers: cut.append(it.geom.buffer(0.2, 4))
            continue
        strict = clearance_of(net, it.net, True)
        if layer in it.layers: cut.append(it.geom.buffer(max(strict, ZONE_CLEARANCE) + MARGIN, 8))
        elif strict >= ISOLATION: cut.append(it.geom.buffer(strict + MARGIN, 8))   # an isolation distance holds through the board too
        elif any(abs(COPPER.index(other) - here) == 1 and other not in PLANE_LAYERS for other in it.layers): cut.append(it.geom.buffer(max(0.5, strict / 2), 8))
    for entry in zone_outlines:
        if entry[2] == layer and entry[3].distance(region) < largest_clearance + 1.0:
            cut.append(entry[3].buffer(OWN_GAP if entry[0] == net else max(clearance_of(net, entry[0], True), ZONE_CLEARANCE, entry[4]) + MARGIN, 8))
    for other_net, other_layer, shape, _, _ in new_zones:
        if other_layer == layer and other_net != net: cut.append(shape.buffer(max(clearance_of(net, other_net, True), ZONE_CLEARANCE) + MARGIN, 8))   # (a stack of the net itself: the two become one)
    cut += [Point(point).buffer(VIA / 2 + max(clearance_of(net, other_net, True), ZONE_CLEARANCE) + MARGIN, 8) for other_net, point in new_vias if other_net != net]
    cut += [hole.buffer(max(HOLE_CLEARANCE, ZONE_CLEARANCE) + MARGIN, 8) for hole in holes if hole.distance(region) < 3.0]
    free = region.difference(unary_union(cut)) if cut else region
    return free.intersection(inside) if inside is not None else free


def via_fits(net, point):
    """a via of the net at the point keeps the preferred distances on every layer and does not cut a plane in two: the plane cuts, or None"""
    disc = Point(point).buffer(VIA / 2, 16)
    if inside is not None and not disc.within(inside): block('edge'); return None
    if any(disc.distance(hole) < HOLE_CLEARANCE + MARGIN for hole in holes): block('hole'); return None
    for index in nearby(disc.buffer(largest_clearance + 0.3)):
        it = items[index]
        if not it.alive or (it.kind == 'zone' and it.layers[0] in PLANE_LAYERS): continue
        if it.net == net:
            if it.kind == 'via' and it.geom.distance(disc) < PITCH - VIA - 0.01: block('own via'); return None
            if it.kind == 'pad' and it.geom.distance(disc) < VIA_PAD_GAP: block('own pad'); return None
            continue
        if it.kind == 'keepout':
            if disc.distance(it.geom) < 0.2: return None
            continue
        if disc.distance(it.geom) < max(clearance_of(net, it.net, True), 0.2) + MARGIN: block('%s of another net on %s, wants %.1f' % (it.kind, it.layers[0] if len(it.layers) == 1 else 'all layers', clearance_of(net, it.net, True))); return None
    for other_net, other in new_vias:
        distance = math.dist(point, other) - VIA
        if distance < (PITCH - VIA - 0.01 if other_net == net else max(clearance_of(net, other_net, True), 0.2) + MARGIN): return None
    for other_net, layer, shape, _, _ in new_zones:
        if other_net != net and disc.distance(shape) < max(clearance_of(net, other_net, True), ZONE_CLEARANCE) + MARGIN: return None
    cuts = {}
    for index, shape in plane_shape.items():
        other_net = items[index].net
        if other_net == net or shape.distance(disc) > largest_clearance + 1.0: continue
        left = shape.difference(disc.buffer(max(clearance_of(net, other_net), base_clearance) + PLANE_MARGIN, 8))
        if len([p for p in polygons(left) if p.area > 0.2]) > len([p for p in polygons(shape) if p.area > 0.2]): block('would cut a plane in two'); return None
        cuts[index] = left
    return cuts


rows = []; necks = 0; found = []; serial = 0
for index, (net, zone_name, layer, shape, zone_clearance, zone_min_width) in enumerate(zone_outlines):
    if net not in width or layer not in OUTER or (net, layer) not in fill_of: continue
    fill = fill_of[(net, layer)].intersection(shape.buffer(0.01)); wanted = width[net]
    if fill.is_empty: continue
    found += [(part, index, fill) for part in polygons(fill.difference(fill.buffer(-0.45 * wanted, 8).buffer(0.45 * wanted, 8))) if part.area >= MIN_AREA]
for part, index, fill in sorted(found, key=lambda entry: (-round(entry[0].area, 1), zone_outlines[entry[1]][1])):   # the largest neck first
    if True:
        net, zone_name, layer = zone_outlines[index][:3]; wanted = width[net]
        necks += 1; row = {'pour': zone_name, 'layer': layer, 'net': net, 'neck_mm2': round(part.area, 1), 'at': [round(part.centroid.x, 1), round(part.centroid.y, 1)]}; rows.append(row)
        corridor = fill.intersection(part.buffer(REACH, 8)); own_copper = fill_of.get((net, layer))
        for stack_layer in STACK_LAYERS:
            pads = [it for it in (items[other] for other in nearby(part.buffer(1.0))) if it.alive and it.kind == 'pad' and it.through and it.net == net and it.geom.distance(part) < 1.0]
            raw = unary_union([corridor, part.buffer(wanted / 3, 8)] + [it.geom for it in pads])   # with the plated-through pads of the net at the neck: they join the layers
            free = free_area(net, stack_layer, raw).buffer(-THIN, 8).buffer(THIN, 8)
            pieces = polygons(free)
            if not pieces: row['why'] = 'no room on ' + stack_layer; continue
            stack = max(pieces, key=lambda piece: piece.intersection(part.buffer(0.5)).area)
            merged = [k for k, entry in enumerate(new_zones) if entry[0] == net and entry[1] == stack_layer and entry[2].distance(stack) < OWN_GAP]
            if merged: stack = max(polygons(unary_union([stack] + [new_zones[k][2] for k in merged]).buffer(0.2, 8).buffer(-0.2, 8)), key=lambda piece: piece.area)
            if stack.intersection(part.buffer(0.5)).area < 0.6 * part.area: row['why'] = 'the neck is not covered on ' + stack_layer; continue
            for _ in range(20):   # one simple outline: a hole (an island of another net) gets a slot to the outside
                if not stack.interiors: break
                ring = min(stack.interiors, key=lambda r: r.distance(stack.exterior)); a, b = nearest_points(ring, stack.exterior)
                direction = (b.x - a.x, b.y - a.y); span = math.hypot(*direction) or 1.0; ux, uy = direction[0] / span, direction[1] / span
                cut = stack.difference(LineString([(a.x - ux * 0.2, a.y - uy * 0.2), (b.x + ux * 0.2, b.y + uy * 0.2)]).buffer(SLOT / 2, 4))
                stack = max(polygons(cut), key=lambda piece: piece.area)
            if stack.interiors or not stack.is_valid: row['why'] = 'no simple outline on ' + stack_layer; continue
            stack = stack.simplify(0.005)
            # the ends: the wide pour before and after the neck, under the stack
            joints = []; vias_here = []; cuts_here = {}; row['ends'] = []; blocked.clear()   # joints: (point, vias) of every place that joins the stack to the pour
            share = amps.get(net, 0.0) / 2   # the stack is taken to carry up to half of the current of the trunk: its joints need the vias for that
            most = max(PER_END, math.ceil(share / 0.6)); least = max(2, math.ceil(share / 1.4))   # (the step that adds vias by the simulated current comes after this one)
            for end in [piece for piece in polygons(corridor.difference(part.buffer(0.2, 8))) if piece.area >= 1.0]:
                under = end.intersection(stack); usable = under.buffer(-(VIA / 2 + 0.25), 8)
                there = [items[other].ends[0] for other in nearby(under) if items[other].alive and items[other].kind == 'via' and items[other].net == net and under.contains(Point(items[other].ends[0]))] if not under.is_empty else []
                taken = []; spots = []
                if len(there) < most and not usable.is_empty:   # (an array of the net that stands there joins the layers already)
                    x0, y0, x1, y1 = usable.bounds
                    spots = [(round(i * PITCH, 4), round(j * PITCH, 4)) for i in range(math.floor(x0 / PITCH), math.ceil(x1 / PITCH) + 1) for j in range(math.floor(y0 / PITCH), math.ceil(y1 / PITCH) + 1)]
                    spots = sorted((spot for spot in spots if usable.contains(Point(spot))), key=lambda spot: (round(part.distance(Point(spot)), 3), spot))
                    for spot in spots:
                        if len(there) + len(taken) >= most: break
                        saved = len(new_vias); new_vias.extend((net, other) for other in vias_here)   # the vias of the other end of this stack count as set
                        cuts = via_fits(net, spot); del new_vias[saved:]
                        if cuts is None: continue
                        taken.append(spot); vias_here.append(spot); cuts_here.update(cuts); plane_shape.update(cuts)
                row['ends'].append([round(end.area, 1), round(under.area, 1), len(there), len(spots), len(taken)])   # mm2 of the end, of it under the stack, vias of the net there, lattice places, new vias
                points = there + taken
                if len(points) >= least: joints.append(((sum(p[0] for p in points) / len(points), sum(p[1] for p in points) / len(points)), len(points)))
                else:
                    for spot in taken: vias_here.remove(spot)
            # an array of the net that stands in the pour under the stack (also in the neck itself: a pour that is narrow from end to end) is a joint too
            standing = [items[other].ends[0] for other in nearby(stack) if items[other].alive and items[other].kind == 'via' and items[other].net == net
                        and stack.contains(Point(items[other].ends[0])) and fill.buffer(0.01).contains(Point(items[other].ends[0]))]
            while standing:
                group = [standing.pop()]; grew = True
                while grew:
                    grew = False
                    for other in standing[:]:
                        if any(math.dist(other, member) <= 1.5 * PITCH for member in group): group.append(other); standing.remove(other); grew = True
                centre = (sum(p[0] for p in group) / len(group), sum(p[1] for p in group) / len(group))
                if len(group) >= least and all(math.dist(centre, point) > 2 * PITCH for point, count in joints): joints.append((centre, len(group)))
            through = [it for it in pads if it.geom.intersection(stack).area > 0.25 * it.geom.area]   # a plated-through pad of the net under the stack joins the layers
            joints += [((it.geom.centroid.x, it.geom.centroid.y), 0) for it in through]
            row['pads'] = [[it.ref, round(it.geom.intersection(stack).area / it.geom.area, 2)] for it in pads]; row['vias_blocked_by'] = dict(blocked)
            across = part.buffer(wanted / 4, 8)   # two joints with the neck between them: the stack is a second way past the neck
            if not any(math.dist(first[0], second[0]) >= 3.0 and LineString([first[0], second[0]]).intersection(across).length > 0.5 for i, first in enumerate(joints) for second in joints[i + 1:]):
                row['why'] = 'not joined on both sides of the neck on ' + stack_layer
                for cut_index in cuts_here:   # the planes as they were, cut again around the vias of the earlier stacks of this run
                    plane = items[cut_index].geom
                    for other_net, other in new_vias:
                        if items[cut_index].net != other_net: plane = plane.difference(Point(other).buffer(VIA / 2 + max(clearance_of(other_net, items[cut_index].net), base_clearance) + PLANE_MARGIN, 8))
                    plane_shape[cut_index] = plane
                continue
            if merged and not all(stack.buffer(0.01).contains(new_zones[k][2]) for k in merged): row['why'] = 'does not join the stack beside it on ' + stack_layer; continue
            name = new_zones[merged[0]][4] if merged else 'stack_%s_%s_%d' % (net, stack_layer, serial); serial += 0 if merged else 1
            for k in sorted(merged, reverse=True): del new_zones[k]
            new_zones.append((net, stack_layer, stack, index, name)); new_vias += [(net, spot) for spot in vias_here]
            row.update({'stack_layer': stack_layer, 'stack_mm2': round(stack.area, 1), 'joined_with_earlier': len(merged), 'vias': len(vias_here), 'joints': [count for point, count in joints], 'through_pads': len(through), 'name': name}); row.pop('why', None)
            break

# ---- the board file: a stack is the text of the pour it lies over with another layer, name and outline, without its fill; then the vias
text = open(board_path, encoding='utf-8').read()
tidy = lambda value: f'{value:.4f}'.rstrip('0').rstrip('.')
fresh = lambda *parts: str(uuid.uuid5(uuid.NAMESPACE_OID, ':'.join(str(part) for part in parts)))


def block_end(source_text, start):
    depth = 0; position = start; quoted = False
    while position < len(source_text):
        ch = source_text[position]
        if quoted: quoted = ch != '"' or source_text[position - 1] == '\\'
        elif ch == '"': quoted = True
        elif ch == '(': depth += 1
        elif ch == ')':
            depth -= 1
            if depth == 0: return position + 1
        position += 1
    return len(source_text)


blocks = {}
for match in re.finditer(r'\n\t\(zone\n', text):
    start = match.start(); end = block_end(text, start + 2); block = text[start:end]
    name = re.search(r'\(name "([^"]*)"\)', block); layer = re.search(r'\(layer "([^"]*)"\)', block)
    if name and layer: blocks[(name.group(1), layer.group(1))] = (start, end)
insertions = []; unwritten = 0
for net, layer, shape, index, name in new_zones:
    key = (zone_outlines[index][1], zone_outlines[index][2])
    if key not in blocks: unwritten += 1; continue
    start, end = blocks[key]; block = text[start:end]
    while True:   # without the filled polygons (the refill makes those of the new pour)
        at = block.find('\n\t\t(filled_polygon')
        if at < 0: break
        block = block[:at] + block[block_end(block, at + 3):]
    first = block.find('\n\t\t(polygon')
    if first < 0 or block.count('\n\t\t(polygon') != 1 or not re.search(r'\(uuid "[^"]*"\)', block): unwritten += 1; continue
    stop = block_end(block, first + 3)
    points = list(shape.exterior.coords)[:-1]
    lines = [' '.join(f'(xy {tidy(x)} {tidy(y)})' for x, y in points[k:k + 6]) for k in range(0, len(points), 6)]
    block = block[:first] + '\n\t\t(polygon\n\t\t\t(pts\n' + '\n'.join('\t\t\t\t' + line for line in lines) + '\n\t\t\t)\n\t\t)' + block[stop:]
    block = block.replace('(layer "%s")' % key[1], '(layer "%s")' % layer, 1).replace('(name "%s")' % key[0], '(name "%s")' % name, 1)
    block = re.sub(r'\(uuid "[^"]*"\)', '(uuid "%s")' % fresh('stack', name), block, count=1)
    insertions.append((end, block))
# the vias are written as free vias: a via without that mark takes the net of the copper it touches when KiCad reads the board (the old fill of a plane)
via_text = ''.join('\n\t(via\n\t\t(at %s %s)\n\t\t(size %s)\n\t\t(drill %s)\n\t\t(layers "%s" "%s")\n\t\t(free yes)\n\t\t(net "%s")\n\t\t(uuid "%s")\n\t)'
                   % (tidy(x), tidy(y), tidy(VIA), tidy(DRILL), COPPER[0], COPPER[-1], net, fresh('stack via', net, x, y)) for net, (x, y) in new_vias)
first_zone = min((start for start, end in blocks.values()), default=-1)
if via_text and first_zone >= 0: insertions.append((first_zone, via_text))
elif via_text: unwritten += len(new_vias)
for at, piece in sorted(insertions, key=lambda entry: -entry[0]): text = text[:at] + piece + text[at:]
open(out_path, 'w', encoding='utf-8', newline='\n').write(text)

failures = 0
if '--verify' in args:   # the board that was written is read again: every stack is there with its outline, every via with its net
    again = load(out_path); outlines = {(entry[1], entry[2]): entry for entry in again['zone_outlines']}
    for net, layer, shape, index, name in new_zones:
        entry = outlines.get((name, layer))
        if entry is None or entry[0] != net or entry[3].symmetric_difference(shape).area > 0.05: failures += 1; print('verify FAILED: a stack')
    if len(again['zone_outlines']) != len(zone_outlines) + len(new_zones): failures += 1; print('verify FAILED: number of pours')
    there = {(it.net, round(it.ends[0][0], 3), round(it.ends[0][1], 3)) for it in again['items'] if it.kind == 'via'}
    if any((net, round(x, 3), round(y, 3)) not in there for net, (x, y) in new_vias): failures += 1; print('verify FAILED: a via is missing')
    if sum(1 for it in again['items'] if it.kind == 'via') != sum(1 for it in items if it.kind == 'via') + len(new_vias): failures += 1; print('verify FAILED: number of vias')
print('stack pours: necks of trunk pours %d (%.0f mm2); necks with a stack on an inner layer %d (%.0f mm2), new pours %d (%.0f mm2); vias set %d; not written %d; verify failures %d'
      % (necks, sum(row['neck_mm2'] for row in rows), sum(1 for row in rows if 'name' in row), sum(row['neck_mm2'] for row in rows if 'name' in row), len(new_zones), sum(entry[2].area for entry in new_zones), len(new_vias), unwritten, failures))
if report_path: json.dump({'min_area': MIN_AREA, 'necks': rows}, open(report_path, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
