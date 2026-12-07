"""Take out the via arrays of the high-current nets that carry no current, and the stacked pours that hang on nothing afterwards.

usage: prune_idle_vias.py BOARD OUT_BOARD --trunks power_trunks.json --pi dc_pi_results.json [--idle 0.3] [--min-group 4] [--report R.json]
       prints one line of counts only; the report (nets, places) is for the private data repository.

Why (12-07): the owner of the board pointed at a 3 x 3 array beside a through-hole pin ("where little current flows, use fewer vias"), and a reviewer then
counted about a hundred more of the kind: arrays the trunk router sets wherever two pours of a net end on each other, stacks on the inner layer over a neck
that no load current passes, arrays 2 mm from the through-hole pin that joins the layers anyway. Each via costs a hole in the planes of the inner layers
and room for the neighbours; a person would not set them. The current simulation of the board knows which arrays work:
  - the vias of every net of the trunk rules are grouped like in the step that adds vias (neighbours on the array pitch); the current of a via is its
    largest over the load cases of the simulation (--pi, "via_currents"). A group with a via the simulation does not know is left alone;
  - a group is idle when its vias together carry less than --idle amps and it has at least --min-group vias (a single via or a pair ties a small part to
    its net: no load case shows that current, and it stays);
  - an idle group goes if every pad of the net is afterwards still joined to the same pads as before (the connectivity of the completion router: copper that
    overlaps on a common layer). If the pads fall apart without it, the two vias nearest to its middle stay; if that is not enough, the whole group stays;
  - a stacked pour (name "stack_...", the step that lays a second pour on the inner layer) goes too when it touches no via and no plated pad of its net
    any more, or when all its vias were idle and went and the pads of the net stay joined without it.
The filler of KiCad closes the holes in the planes; the check after the refill says whether everything is still connected.
"""
import sys, os, re, json, math

args = sys.argv[1:]
def option(name, default=None): return args[args.index(name) + 1] if name in args else default
board_path, out_path = args[0], args[1]
trunks_path = option('--trunks'); trunks = json.load(open(trunks_path, encoding='utf-8')); report_path = option('--report'); pi_path = option('--pi')
IDLE, MIN_GROUP = float(option('--idle', 0.3)), int(option('--min-group', 4))
router = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'rescue_router.py')
source = open(router, encoding='utf-8').read().split('\nrebuild_tree()\nreport = {')[0]   # parser, rules and items of the completion router
saved = sys.argv[:]; sys.argv = [router, board_path, os.devnull, '--trunks', trunks_path]
for name in ('--pro', '--matrix'):
    if name in args: sys.argv += [name, option(name)]
env = {'__file__': router, '__name__': 'prune_idle_vias_env'}
exec(compile(source, router, 'exec'), env); sys.argv = saved
items, components, zone_outlines, PITCH = env['items'], env['components'], env['zone_outlines'], env['ARRAY_PITCH']
env['rebuild_tree']()
trunk_nets = sorted({trunk['net'] for trunk in trunks.get('trunks', [])})

measured = {}   # net -> {(x, y): largest current over the load cases}
for row in json.load(open(pi_path, encoding='utf-8')):
    for x, y, current in row.get('via_currents', []):
        key = (round(x, 2), round(y, 2)); measured.setdefault(row['net'], {})[key] = max(measured.setdefault(row['net'], {}).get(key, 0.0), abs(current))


def current_of(net, point):
    for (x, y), value in measured.get(net, {}).items():
        if abs(x - point[0]) < 0.02 and abs(y - point[1]) < 0.02: return value
    return None


def pads_joined(net):   # which pads of the net hang together
    return sorted(sorted(items[i].ref for i in part if items[i].kind == 'pad') for part in components(net))


groups_seen = idle_groups = taken = kept_two = kept_whole = unknown = 0; rows = []; gone = []   # gone: (net, x, y) of the vias that go
for net in trunk_nets:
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
    for members in by_root.values():
        groups_seen += 1
        if len(members) < MIN_GROUP: continue
        currents = [current_of(net, items[index].ends[0]) for index in members]
        if any(value is None for value in currents): unknown += 1; continue
        if sum(currents) >= IDLE: continue
        idle_groups += 1; before = pads_joined(net)
        for index in members: items[index].alive = False
        middle = (sum(items[i].ends[0][0] for i in members) / len(members), sum(items[i].ends[0][1] for i in members) / len(members)); result = 'taken out'
        if pads_joined(net) != before:
            stay = sorted(members, key=lambda index: math.dist(items[index].ends[0], middle))[:2]
            for index in stay: items[index].alive = True
            if pads_joined(net) == before: kept_two += 1; result = 'two vias stay (they hold pads together)'
            else:
                for index in members: items[index].alive = True
                kept_whole += 1; result = 'stays (it holds pads together)'
        dead = [index for index in members if not items[index].alive]; taken += len(dead)
        gone += [(net, items[index].ends[0][0], items[index].ends[0][1]) for index in dead]
        rows.append({'net': net, 'vias': len(members), 'amps_of_the_group': round(sum(currents), 2), 'at': [round(middle[0], 2), round(middle[1], 2)], 'result': result, 'vias_taken_out': len(dead)})
env['rebuild_tree']()

# ---- stacked pours that are of no use any more: one that touches no via and no plated pad of its net, and one whose vias were all idle and are gone
# (a plated pad may still touch it, but a sheet that hangs on pads which the outer layers join anyway carries nothing), if the pads stay joined without it
from shapely.geometry import Point
loose = []
for net, zone_name, layer, shape, _, _ in zone_outlines:
    if not str(zone_name).startswith('stack_'): continue
    vias_left = any(it.alive and it.net == net and it.kind == 'via' and it.geom.intersects(shape) for it in items)
    pads_on_it = any(it.alive and it.net == net and it.kind == 'pad' and it.through and it.geom.intersects(shape) for it in items)
    lost_vias = any(n == net and shape.buffer(0.5).contains(Point(x, y)) for n, x, y in gone)
    if not vias_left and not pads_on_it: loose.append((net, zone_name, layer)); continue
    if vias_left or not lost_vias: continue
    fills = [it for it in items if it.alive and it.kind == 'zone' and it.net == net and it.layers[0] == layer and shape.buffer(0.2).contains(it.geom)]
    before = pads_joined(net)
    for it in fills: it.alive = False
    if pads_joined(net) == before: loose.append((net, zone_name, layer))
    else:
        for it in fills: it.alive = True

# ---- the board file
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


wanted = {(net, round(x, 3), round(y, 3)) for net, x, y in gone}; cut = []; removed_vias = 0
for match in re.finditer(r'\n\t\(via\n', text):
    end = block_end(match.start() + 2); block = text[match.start():end]
    at = re.search(r'\(at ([-0-9.]+) ([-0-9.]+)\)', block); net = re.search(r'\(net "((?:[^"\\]|\\.)*)"\)', block)
    if at and net and (net.group(1), round(float(at.group(1)), 3), round(float(at.group(2)), 3)) in wanted: cut.append((match.start(), end)); removed_vias += 1
removed_pours = 0
for match in re.finditer(r'\n\t\(zone[ \n]', text):
    end = block_end(match.start() + 2); block = text[match.start():end]; name = re.search(r'\(name "((?:[^"\\]|\\.)*)"\)', block)
    if name and any(name.group(1) == zone_name for _, zone_name, _ in loose): cut.append((match.start(), end)); removed_pours += 1
for start, end in sorted(cut, reverse=True): text = text[:start] + text[end:]
open(out_path, 'w', encoding='utf-8').write(text)
if report_path:
    json.dump({'idle_below_amps': IDLE, 'smallest_group': MIN_GROUP, 'groups': rows, 'stacked_pours_taken_out': [{'net': n, 'name': z, 'layer': l} for n, z, l in loose]},
              open(report_path, 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
print('prune idle vias: via groups of trunk nets %d; idle groups of %d vias or more (below %.1f A together) %d; vias taken out %d (written %d); groups where two vias stay %d; '
      'groups that stay whole %d; groups with a via the simulation does not know %d; stacked pours taken out %d'
      % (groups_seen, MIN_GROUP, IDLE, idle_groups, taken, removed_vias, kept_two, kept_whole, unknown, removed_pours))
