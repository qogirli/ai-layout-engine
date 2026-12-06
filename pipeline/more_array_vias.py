"""Add vias to the via groups of the high-current nets that carry more current per via than they should.

usage: more_array_vias.py BOARD OUT_BOARD --trunks power_trunks.json [--pi dc_pi_results.json] [--per-via 0.6] [--trigger 0.8] [--report R.json] [--verify]
       prints one line of counts only; the report (nets, places) is for the private data repository.

Why (12-06): where a trunk changes the layer the routers set a fixed array (3 x 3, or 2 x 2 at a joint of the completion step). The current simulation of
the finished board showed arrays of an 11 A net with 1.2 to 1.6 A in a via (the limit of the rules is 1.0 A), with free pour copper all around. A person
would simply set more vias beside the array. This step does that:
  - the vias of every net of the trunk rules are grouped (neighbours on the array pitch); the current of each via comes from the simulation result of
    this board (--pi: the entry "via_currents" of every net and load case; the worst load case counts). Without a simulation result: groups of four or
    more vias are taken to carry the planned current of the trunk;
  - a group whose worst via carries more than the trigger gets as many vias as the current of the group divided by --per-via (the current crowds into
    the rows that face the way it comes from, so the worst via lies well above the average);
  - new vias go on the lattice of the group, next to vias that are there; places that lie in the copper of the net on every layer the group joins
    first, then those with two neighbours (a compact block), then those nearest to the middle of the current. A place is taken only if the via keeps
    the preferred distance of the two classes to every pad, track, via and pour of another net on every layer, the distance to holes, keepout areas,
    the pads of its own net (no via in a pad) and the board edge, and does not cut a plane of an inner layer in two. A place that needs new copper
    on every layer and has one neighbour is taken only if the place beside it can take a via too (no single via sticking out of the block).
  - an array stands where the pours of two layers end on each other, so a via beside it lies in the pour of one layer at most. On a layer where it
    does not, the OUTLINE of the pour is extended over the new via: a solid patch as wide as the array pitch that gives way where copper or a pour
    of another net is nearer than the distance of a pour to it. Where the net has no pour on that layer (a wide track feeds the group) or the
    patch cannot cover the via (a low-voltage net next to other copper: the clearance of a pour is larger than that of a track), a track of the
    via width ties the via to its neighbour, on one layer at most.
The filler of KiCad then fills the extended outlines and cuts the planes around the new vias; the check after the refill says whether everything is
still connected.
"""
import sys, os, re, json, math, uuid

args = sys.argv[1:]
def option(name, default=None): return args[args.index(name) + 1] if name in args else default
board_path, out_path = args[0], args[1]
trunks_path = option('--trunks'); trunks = json.load(open(trunks_path, encoding='utf-8')); report_path = option('--report'); pi_path = option('--pi')
PER_VIA, TRIGGER = float(option('--per-via', 0.6)), float(option('--trigger', 0.8))
router = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'rescue_router.py')
source = open(router, encoding='utf-8').read().split('\nrebuild_tree()\nreport = {')[0]   # parser, rules and items of the completion router


def load(path):
    saved = sys.argv[:]; sys.argv = [router, path, os.devnull, '--trunks', trunks_path]
    stem = board_path[:-len('.kicad_pcb')]   # the rule files beside the board that was given, also for the board that was written
    for name, beside in (('--pro', stem + '.kicad_pro'), ('--matrix', stem + '.clearance_matrix.json')):
        if name in args: sys.argv += [name, option(name)]
        elif path != board_path and os.path.exists(beside): sys.argv += [name, beside]
    env = {'__file__': router, '__name__': 'more_array_vias_env'}
    exec(compile(source, router, 'exec'), env); sys.argv = saved
    return env


env = load(board_path)
from shapely.geometry import Point, LineString, Polygon
from shapely.ops import unary_union
items, clearance_of, outline, holes, nearby, zone_outlines = (env[k] for k in ('items', 'clearance_of', 'outline', 'holes', 'nearby', 'zone_outlines'))
COPPER, PLANE_LAYERS, HOLE_CLEARANCE, VIA_PAD_GAP, largest_clearance, base_clearance = (env[k] for k in ('COPPER', 'PLANE_LAYERS', 'HOLE_CLEARANCE', 'VIA_PAD_GAP', 'largest_clearance', 'base_clearance'))
PITCH, VIA, DRILL = env['ARRAY_PITCH'], env['ARRAY_VIA'], env['ARRAY_DRILL']
env['rebuild_tree']()
EDGE, MARGIN, PLANE_MARGIN, REACH, PATCH, OWN_GAP, CLOSE, SMOOTH = 1.0, 0.05, 0.3, 9, 0.25, 0.3, 0.2, 1.3
inside = outline.buffer(-EDGE) if outline is not None else None
amps = {}
for trunk in trunks.get('trunks', []): amps[trunk['net']] = max(amps.get(trunk['net'], 0.0), float(trunk.get('amps') or 0))


def polygons(geom):
    if geom.is_empty: return []
    return [geom] if geom.geom_type == 'Polygon' else [g for g in getattr(geom, 'geoms', []) if g.geom_type == 'Polygon' and not g.is_empty]


# ---- the current of every via (worst load case), from the simulation of this board
measured = {}   # net -> list of (x, y, amps)
if pi_path and os.path.exists(pi_path):
    for row in json.load(open(pi_path, encoding='utf-8')):
        for x, y, current in row.get('via_currents', []): measured.setdefault(row['net'], {}).setdefault((x, y), []).append(current)


def current_of(net, point):
    best = None
    for (x, y), values in measured.get(net, {}).items():
        if abs(x - point[0]) < 0.02 and abs(y - point[1]) < 0.02: best = values
    return best


# ---- groups of vias of a trunk net
groups = []
for net in sorted(amps):
    vias = [index for index, it in enumerate(items) if it.alive and it.kind == 'via' and it.net == net]
    parent = {index: index for index in vias}
    def root_of(index):
        while parent[index] != index: parent[index] = parent[parent[index]]; index = parent[index]
        return index
    for i, first in enumerate(vias):
        for second in vias[i + 1:]:
            if math.dist(items[first].ends[0], items[second].ends[0]) <= 1.5 * PITCH: parent[root_of(first)] = root_of(second)
    by_root = {}
    for index in vias: by_root.setdefault(root_of(index), []).append(index)
    groups += [(net, sorted(members, key=lambda index: items[index].ends[0])) for members in by_root.values()]

own_copper_cache = {}
def own_copper(net, layer):
    """the copper of the net on a layer: pour fills, tracks and pads (and the patches this run adds to the outlines of its pours)"""
    if (net, layer) not in own_copper_cache:
        own_copper_cache[(net, layer)] = unary_union([it.geom for it in items if it.alive and it.kind in ('zone', 'track', 'pad') and it.net == net and layer in it.layers] or [Point(0, 0).buffer(0)])
    return own_copper_cache[(net, layer)]


key_count = {}
for entry in zone_outlines: key_count[(entry[1], entry[2])] = key_count.get((entry[1], entry[2]), 0) + 1
pending = {index: entry[3] for index, entry in enumerate(zone_outlines)}   # the outlines of the pours as they stand (patched ones replace the old)
patched = set()
refusals = {}   # why places were refused (for the report)
def refuse(reason, at=None): refusals[reason] = refusals.get(reason, 0) + 1; refused_at.append((reason, at)) if at else None
refused_at = []
blockers = []   # (kind, net, layer, distance, needed) of what stood in the way of the last refused shape


plane_shape = {index: it.geom for index, it in enumerate(items) if it.alive and it.kind == 'zone' and it.layers[0] in PLANE_LAYERS}
added_discs = []   # (net, disc) of the vias set in this run: later places keep their distance from them too


def foreign_free(net, shape, layers, floor=0.2):
    """the shape keeps the preferred distance (at least the floor: the clearance of a pour) to the copper of other nets on these layers, and stays out of
    keepout areas and away from holes"""
    for index in nearby(shape.buffer(largest_clearance + 0.3)):
        it = items[index]
        if not it.alive or not (set(it.layers) & layers) or it.net == net: continue
        if it.kind == 'zone' and it.layers[0] in PLANE_LAYERS: continue   # the filler cuts the plane around a via
        if it.kind == 'keepout':
            if shape.distance(it.geom) < 0.2: return False
            continue
        need = max(clearance_of(net, it.net, True), floor) + MARGIN
        if shape.distance(it.geom) < need: blockers.append((it.kind, it.net, it.layers[0], round(shape.distance(it.geom), 2), round(need, 2))); return False
    for other_net, disc in added_discs:
        if other_net != net and shape.distance(disc) < max(clearance_of(net, other_net, True), floor) + MARGIN: return False
    return all(shape.distance(hole) >= HOLE_CLEARANCE + MARGIN for hole in holes) and (inside is None or shape.within(inside))


def forbidden(index, near):
    """where the pour may not grow near a place: the copper and the pours of other nets widened by the preferred distance of the two classes (at least
    the clearance of the pour), the other pours of its own net (two pours of one net must not overlap), holes, keepout areas"""
    net, name, layer, _, zone_clearance = zone_outlines[index][:5]; cut = []
    for other in nearby(near.buffer(largest_clearance + zone_clearance)):
        it = items[other]
        if not it.alive or layer not in it.layers or it.net == net or (it.kind == 'zone' and it.layers[0] in PLANE_LAYERS): continue
        cut.append(it.geom.buffer(0.2 if it.kind == 'keepout' else max(clearance_of(net, it.net, True), zone_clearance) + MARGIN, 8))
    cut += [disc.buffer(max(clearance_of(net, other_net, True), zone_clearance) + MARGIN, 8) for other_net, disc in added_discs if other_net != net]
    for other, entry in enumerate(zone_outlines):
        if other != index and entry[2] == layer and pending[other].distance(near) < largest_clearance + 1.0:
            cut.append(pending[other].buffer(OWN_GAP if entry[0] == net else max(clearance_of(net, entry[0], True), zone_clearance, entry[4]) + MARGIN, 8))
    cut += [hole.buffer(max(HOLE_CLEARANCE, zone_clearance) + MARGIN, 8) for hole in holes if hole.distance(near) < 3.0]
    return unary_union(cut) if cut else None


def patch_of(net, layer, point, neighbours):
    """the outline of a pour of the net on the layer, extended over a new via and the way to its neighbours: (index of the pour, new outline, patch) or None.
    The patch is as wide as the array pitch where there is room and gives way where copper of another net is nearer (the via itself keeps its distances)"""
    disc = Point(point).buffer(VIA / 2, 16)
    fat = unary_union([Point(point).buffer(VIA / 2 + PATCH, 16)] + [LineString([point, other]).buffer(VIA / 2 + PATCH, 8) for other in neighbours])
    best = None
    for index, entry in enumerate(zone_outlines):
        if entry[0] != net or entry[2] != layer or not entry[1] or key_count[(entry[1], entry[2])] != 1 or not pending[index].intersects(fat): continue
        if best is None or pending[index].intersection(fat).area > pending[best].intersection(fat).area: best = index
    if best is None: return None
    block = forbidden(best, fat.buffer(1.0))
    local = pending[best].intersection(fat.buffer(1.0, 8)).union(fat)
    gain = local.buffer(CLOSE, 8).buffer(-CLOSE, 8).difference(pending[best])   # with the slit between the patch and the outline
    if block is not None: gain = gain.difference(block)
    if inside is not None: gain = gain.intersection(inside)
    pieces = [piece for piece in polygons(pending[best].union(gain)) if piece.intersects(pending[best])]
    shape = max(pieces, key=lambda piece: piece.area) if pieces else pending[best]
    if shape.interiors and sum(Polygon(ring).area for ring in shape.interiors) < 0.05: shape = Polygon(shape.exterior)   # a hairline left between patch and outline
    if not shape.buffer(0.02).contains(disc): refuse('no room for a patch on ' + layer); return None
    if shape.interiors or not shape.is_valid or not shape.buffer(0.01).contains(pending[best]): refuse('patched outline not simple'); return None
    return best, shape.simplify(0.005), shape.difference(pending[best]).union(disc)


def smoothen(index, fats):
    """the patches of a pour are bumps on its outline: the corners between them and the outline are filled (rounded with the array pitch) where the copper
    and the pours of other nets leave room, so that the outline is one smooth shape again"""
    net, name, layer, _, zone_clearance = zone_outlines[index][:5]; region = unary_union(fats); near = region.buffer(3 * SMOOTH, 8)
    local = pending[index].intersection(region.buffer(2 * SMOOTH, 8)).union(region)
    gain = local.buffer(SMOOTH, 8).buffer(-SMOOTH, 8).difference(pending[index])
    if gain.is_empty: return
    block = forbidden(index, near)
    if block is not None: gain = gain.difference(block)
    if inside is not None: gain = gain.intersection(inside)
    gain = gain.buffer(-0.15, 8).buffer(0.15, 8)   # no slivers
    pieces = [piece for piece in polygons(pending[index].union(gain)) if piece.intersects(pending[index])]
    shape = max(pieces, key=lambda piece: piece.area) if pieces else pending[index]
    if shape.interiors or not shape.is_valid or not shape.buffer(0.01).contains(pending[index]) or shape.area < pending[index].area + 0.05: return
    own_copper_cache[(net, layer)] = own_copper(net, layer).union(shape.difference(pending[index])); pending[index] = shape.simplify(0.005)


def place(net, point, neighbours, joined):
    """None if the place cannot take a via; else (patches, ties, plane cuts): what joins it on the layers where it does not lie in the copper of its net"""
    disc = Point(point).buffer(VIA / 2, 16)
    if not foreign_free(net, disc, set(COPPER)): refuse('via too close to other copper, a hole or the edge', point); return None
    for index in nearby(disc.buffer(PITCH)):
        it = items[index]
        if not it.alive or it.net != net: continue
        if it.kind == 'via' and it.geom.distance(disc) < PITCH - VIA - 0.01: refuse('own via in the way'); return None
        if it.kind == 'pad' and it.geom.distance(disc) < VIA_PAD_GAP: refuse('own pad'); return None   # no via in or at a pad of its own net either
    ties = []; patches = []
    for layer in [layer for layer in joined if disc.intersection(own_copper(net, layer)).area < 0.6 * disc.area]:   # mostly in the copper of the net (the edge of a wide track): joined
        patch = patch_of(net, layer, point, neighbours)
        if patch is not None: patches.append((layer,) + patch); continue
        for other in neighbours:   # no pour of the net on this layer, or no room for a patch: a track of the via width to the neighbour, one pitch long
            tie = LineString([point, other]).buffer(VIA / 2, 8)
            if foreign_free(net, tie, {layer}): ties.append((layer, point, other)); break
        else: refuse('no patch and no tie on ' + layer); return None
    if len(ties) > 1: refuse('joined by tracks only'); return None   # one layer may be joined by such a track, never two: a via that hangs on tracks carries little
    cuts = {}
    for index, shape in plane_shape.items():   # a plane of another net must stay in one piece when the filler cuts it around the via
        other_net = items[index].net
        if other_net == net or shape.distance(disc) > largest_clearance + 1.0: continue
        left = shape.difference(disc.buffer(max(clearance_of(net, other_net), base_clearance) + PLANE_MARGIN, 8))
        if len([p for p in polygons(left) if p.area > 0.2]) > len([p for p in polygons(shape) if p.area > 0.2]): refuse('would cut a plane in two'); return None
        cuts[index] = left
    return patches, ties, cuts


rows = []; new_vias = []; new_ties = []; over = 0; short = 0
for net, members in groups:
    points = [items[index].ends[0] for index in members]
    currents = [current_of(net, point) for point in points]
    if measured.get(net) and all(c is not None for c in currents):
        cases = len(currents[0]); total = max(sum(c[k] for c in currents) for k in range(cases)); worst = max(max(c) for c in currents)
        weights = [max(c) ** 2 for c in currents]
    elif not measured and len(members) >= 4: total = amps[net]; worst = 1.3 * total / len(members); weights = [1.0] * len(members)
    else: continue
    if worst <= TRIGGER: continue
    over += 1
    wanted = max(len(members), math.ceil(total / PER_VIA - 1e-9), math.ceil(len(members) * worst / TRIGGER - 1e-9))   # the worst via counts too: the current does not spread evenly
    weight = sum(weights) or 1.0; middle = (sum(p[0] * w for p, w in zip(points, weights)) / weight, sum(p[1] * w for p, w in zip(points, weights)) / weight)
    joined = [layer for layer in COPPER if layer not in PLANE_LAYERS and
              2 * sum(1 for index in members if any(items[o].alive and items[o].net == net and items[o].kind in ('zone', 'track', 'pad') and layer in items[o].layers and items[o].geom.intersects(items[index].geom)
                                                     for o in nearby(items[index].geom))) >= len(members)]
    origin = points[0]; taken = {(round((p[0] - origin[0]) / PITCH), round((p[1] - origin[1]) / PITCH)) for p in points}
    on_lattice = all(math.dist(p, (origin[0] + round((p[0] - origin[0]) / PITCH) * PITCH, origin[1] + round((p[1] - origin[1]) / PITCH) * PITCH)) < 0.02 for p in points)
    spot = lambda cell: (round(origin[0] + cell[0] * PITCH, 4), round(origin[1] + cell[1] * PITCH, 4))
    refused = set(); added = []; tied = 0; extended = 0; refusals.clear(); del refused_at[:]; fats_of = {}
    while len(joined) >= 2 and len(members) + len(added) < wanted:
        frontier = [cell for cell in {(cx + dx, cy + dy) for cx, cy in taken for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1))} - taken - refused if max(abs(cell[0]), abs(cell[1])) <= REACH]
        results = {}
        for cell in frontier:
            beside = [(cell[0] + dx, cell[1] + dy) for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)) if (cell[0] + dx, cell[1] + dy) in taken]
            result = place(net, spot(cell), [spot(other) for other in beside], joined)
            if result is None: refused.add(cell)   # a place that is refused once stays refused: more copper around it does not make room
            else: results[cell] = (result, beside)
        choices = []
        for cell, ((patches, ties, cuts), beside) in results.items():
            if len(patches) + len(ties) == len(joined) and len(beside) == 1:   # new copper on every layer and one neighbour: only if the place beside it
                step = (cell[0] - beside[0][0], cell[1] - beside[0][1])        # (along the face of the block) can take a via too; else it sticks out alone
                def fits_beside(lateral):   # the place beside it need not touch the block yet (12-07: its own neighbour of the block was a pad): it would hang on this via
                    if lateral in results: return True
                    if lateral in taken or lateral in refused or max(abs(lateral[0]), abs(lateral[1])) > REACH: return False
                    return place(net, spot(lateral), [spot(cell)], joined) is not None
                if len(members) + len(added) + 1 >= wanted or not any(fits_beside((cell[0] + side * step[1], cell[1] + side * step[0])) for side in (1, -1)): continue   # nor as the last via
            choices.append(((len(patches) + 2 * len(ties), -min(len(beside), 2), round(math.dist(spot(cell), middle), 3), cell), cell, (patches, ties, cuts)))   # least new copper, then a compact group, then near the current
        if not choices: break
        _, cell, (patches, ties, cuts) = min(choices, key=lambda choice: choice[0])
        taken.add(cell); added.append(spot(cell)); added_discs.append((net, Point(spot(cell)).buffer(VIA / 2, 16))); plane_shape.update(cuts)
        new_vias.append((net, spot(cell), items[members[0]].uuid)); new_ties += [(net, layer, a, b, items[members[0]].uuid) for layer, a, b in ties]; tied += len(ties)
        for layer, index, shape, fat in patches:
            pending[index] = shape; patched.add(index); extended += 1; own_copper_cache[(net, layer)] = own_copper(net, layer).union(fat); fats_of.setdefault(index, []).append(fat)
    for index, fats in fats_of.items(): smoothen(index, fats)
    if len(members) + len(added) < wanted: short += 1
    rows.append({'net': net, 'at': [round(middle[0], 2), round(middle[1], 2)], 'vias': [len(members), len(members) + len(added)], 'wanted': wanted, 'amps_through': round(total, 2),
                 'worst_via_amps': round(worst, 2), 'layers_joined': joined, 'on_one_lattice': on_lattice, 'ties': tied, 'outline_patches': extended, 'added_at': added, 'refused': dict(refusals), 'refused_at': [[reason, list(at)] for reason, at in refused_at]})

# ---- the board file: a new via is the text of a via of its group with another place; a tie is a track of the via width
# FREE (12-06): a via without the mark "free" takes the net of the copper it touches when KiCad reads the board. A new via in a patch touches nothing of
# its own net before the refill, only the old fill of the inner plane it passes: three vias of a mains net came back as vias of the ground plane, 0.5 mm
# from their neighbours. A free via keeps the net that is written.
text = open(board_path, encoding='utf-8').read()
tidy = lambda value: f'{value:.4f}'.rstrip('0').rstrip('.')
fresh = lambda *parts: str(uuid.uuid5(uuid.NAMESPACE_OID, ':'.join(str(part) for part in parts)))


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


pieces = {}   # uuid of the template via -> text to put in front of it
unwritten = 0
for net, point, template in new_vias:
    at = text.find('(uuid "%s")' % template); start = text.rfind('\n\t(via\n', 0, at) if at >= 0 else -1
    if start < 0 or block_end(start + 2) < at: unwritten += 1; continue
    block = text[start:block_end(start + 2)]
    block = re.sub(r'\(at [-0-9.]+ [-0-9.]+\)', '(at %s %s)' % (tidy(point[0]), tidy(point[1])), block, count=1).replace('(uuid "%s")' % template, '(uuid "%s")' % fresh('via', net, *point))
    if '(free ' not in block: block = block.replace('\n\t\t(net "', '\n\t\t(free yes)\n\t\t(net "', 1)   # a free via keeps its net (see FREE below)
    pieces.setdefault(template, []).append(block)
for net, layer, a, b, template in new_ties:
    pieces.setdefault(template, []).append('\n\t(segment\n\t\t(start %s %s)\n\t\t(end %s %s)\n\t\t(width %s)\n\t\t(layer "%s")\n\t\t(net "%s")\n\t\t(uuid "%s")\n\t)'
                                           % (tidy(a[0]), tidy(a[1]), tidy(b[0]), tidy(b[1]), tidy(VIA), layer, net, fresh('tie', net, layer, *a, *b)))
for template, blocks in pieces.items():
    at = text.find('(uuid "%s")' % template); start = text.rfind('\n\t(via\n', 0, at)
    if at < 0 or start < 0: unwritten += len(blocks); continue
    text = text[:start] + ''.join(blocks) + text[start:]
edits = []; wanted_outline = {(zone_outlines[index][1], zone_outlines[index][2]): pending[index] for index in patched}; written = set()
for match in re.finditer(r'\n\t\(zone\n', text):   # the outline polygon of each extended pour is written again (the filled polygons are made again by the refill)
    start = match.start() + 1; end = block_end(start + 1); block = text[start:end]
    name = re.search(r'\(name "([^"]*)"\)', block); layer = re.search(r'\(layer "([^"]*)"\)', block)
    if not name or not layer or (name.group(1), layer.group(1)) not in wanted_outline: continue
    first = block.find('\n\t\t(polygon')
    if first < 0 or block.count('\n\t\t(polygon') != 1: continue
    stop = block_end(start + first + 3) - start
    points = list(wanted_outline[(name.group(1), layer.group(1))].exterior.coords)[:-1]
    lines = [' '.join(f'(xy {tidy(x)} {tidy(y)})' for x, y in points[k:k + 6]) for k in range(0, len(points), 6)]
    polygon = '\n\t\t(polygon\n\t\t\t(pts\n' + '\n'.join('\t\t\t\t' + line for line in lines) + '\n\t\t\t)\n\t\t)'
    edits.append((start + first, start + stop, polygon, (name.group(1), layer.group(1))))
for first, stop, polygon, key in sorted(edits, reverse=True): text = text[:first] + polygon + text[stop:]; written.add(key)
unwritten += len(wanted_outline) - len(written)
open(out_path, 'w', encoding='utf-8', newline='\n').write(text)

failures = 0
if '--verify' in args:   # the board that was written is read again: every new via is there with its net, and no via was lost
    again_env = load(out_path); again = again_env['items']
    outlines_again = {(entry[1], entry[2]): entry[3] for entry in again_env['zone_outlines']}
    for key, shape in wanted_outline.items():
        if key not in outlines_again or outlines_again[key].symmetric_difference(shape).area > 0.05: failures += 1; print('verify FAILED: an outline')
    if len(again_env['zone_outlines']) != len(zone_outlines): failures += 1; print('verify FAILED: number of pours')
    there = {(it.net, round(it.ends[0][0], 3), round(it.ends[0][1], 3)) for it in again if it.kind == 'via'}
    for net, point, template in new_vias:
        if (net, round(point[0], 3), round(point[1], 3)) not in there: failures += 1; print('verify FAILED: a via is missing')
    before = sum(1 for it in items if it.kind == 'via'); after = sum(1 for it in again if it.kind == 'via')
    if after != before + len(new_vias): failures += 1; print('verify FAILED: number of vias')
    if sum(1 for it in again if it.kind == 'track') != sum(1 for it in items if it.kind == 'track') + len(new_ties): failures += 1; print('verify FAILED: number of tracks')
print('more array vias: via groups of trunk nets %d; groups with a via above %.1f A: %d; vias added %d; pour outlines extended %d; short tracks that tie a new via %d; groups still short of their count %d; not written %d; verify failures %d'
      % (len(groups), TRIGGER, over, len(new_vias), len(patched), len(new_ties), short, unwritten, failures))
if report_path: json.dump({'per_via': PER_VIA, 'trigger': TRIGGER, 'simulation_used': bool(measured), 'groups': rows}, open(report_path, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
