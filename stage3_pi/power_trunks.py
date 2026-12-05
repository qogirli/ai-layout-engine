"""Route the high-current trunks of rules/power_trunks.json as copper pours on the outer layers (rules R2, R13-R15, C3, C12, C13).

Grid router on F.Cu + B.Cu, cell CELL mm, distances from Euclidean distance transforms of the rasterised obstacles.
Three states per cell: trunk on F.Cu only, on B.Cu only, or on both layers in parallel (rule R13: "one layer not wide
enough -> top and bottom pours in parallel"; each layer then carries half the current, so its width is the IPC-2221
width at amps / 2). Rules:
  - hard obstacles: pads of other nets on the parts that are trunk terminals (their positions are taken as fixed),
    NPTH screw holes, the board edge and the secondary side of the L isolation line (+ isolation / 2);
  - soft obstacles: pads of other nets on every other part (dividers, snubbers, bottom SMD ...): the trunk may pass at a
    cost; those parts are then listed with the corridor they must leave (feedback to placement, rule C14);
  - within neck_mm of the trunk's own terminal pads the narrower neck width counts (pins at 5 mm pitch);
  - a trunk changes state only inside a plated hole of its own net (cost 1) or at a 3 x 3 via array (cost cost_cells);
  - all trunks are routed with negotiated congestion (PathFinder, McMurchie & Ebeling 1995): copper of other trunks is
    a growing cost, cells fought over accumulate history cost, nets in conflict are ripped up and re-routed until no
    two trunks overlap (with their clearance);
  - multi-terminal nets grow a tree: each terminal joins the nearest point of the tree built so far.
Output: JSON {zones: net -> layer -> polygons, via_arrays, report, placement_feedback} + a preview PNG.
usage: python power_trunks.py board.kicad_pcb floorplan.json out.json [trunks.json]"""
import sys, os, json, math, heapq, collections
import numpy as np
from shapely.geometry import Point, LineString, Polygon, MultiPolygon, box
from shapely.ops import unary_union
from shapely import affinity
from PIL import Image, ImageDraw
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, '../stage2_cpsat'))
from kicad_sexpr_render import parse, find

board_path, floorplan_path, out_path = sys.argv[1:4]
spec = json.load(open(sys.argv[4] if len(sys.argv) > 4 else os.path.join(here, '../rules/power_trunks.json'), encoding='utf-8'))
floorplan = json.load(open(floorplan_path))
CELL = 0.25
OUTER = ['F.Cu', 'B.Cu']
CLEAR = spec['clearance_mm']
MAINS = {'AC_L', 'AC_N', '$2N4377', 'PL', 'PN', 'PL1', 'HEAT_L', 'HEAT_N'}
BUS = {'VBUS1', 'U', 'V', 'W', '$2N4276', '$2N4299'}   # I_SHUNT / I_A / I_B = shunt Kelvin class (low voltage), as in the AD rules
def net_clearance(net):
    if net in MAINS: return CLEAR['Mains']
    if net == 'PE': return CLEAR['ProtectiveEarth']
    if net in BUS: return CLEAR['DirectCurrentBus']
    return CLEAR['default']
def clearance(a, b):
    """copper-to-copper clearance of two nets. A pad with no net (e.g. the unused pins 2 / 4 of the motor connector CN1) is exempt
    from the class clearance, exactly as in the KiCad rules (stage2_kicad/stage2c_rules.py: A.NetName != '' && B.NetName != '')."""
    if not a or not b: return CLEAR['default']
    return max(net_clearance(a), net_clearance(b))

# ------------------------------------------------------------------ board geometry
def num(v): return float(v)
def rot(x, y, deg):
    a = math.radians(deg); return x * math.cos(a) + y * math.sin(a), -x * math.sin(a) + y * math.cos(a)
root = parse(open(board_path, encoding='utf-8').read())
pads = []          # dict(ref, pad, net, layers, geom, tht, centre)
holes = []         # (x, y, radius) of NPTH holes
for fp in find(root, 'footprint'):
    at = find(fp, 'at')[0]; fx, fy = num(at[1]), num(at[2]); frot = num(at[3]) if len(at) > 3 else 0.0
    ref = next((p[2] for p in find(fp, 'property') if p[1] == 'Reference'), '?')
    for pd in find(fp, 'pad'):
        pat = find(pd, 'at')[0]; px, py = num(pat[1]), num(pat[2]); prot = num(pat[3]) if len(pat) > 3 else 0.0
        size = find(pd, 'size')[0]; sx, sy = num(size[1]), num(size[2]); shape = pd[3]
        if shape == 'circle' or (shape == 'oval' and abs(sx - sy) < 1e-6): g = Point(0, 0).buffer(sx / 2, 16)
        elif shape == 'oval':
            g = (LineString([(-(sx - sy) / 2, 0), ((sx - sy) / 2, 0)]).buffer(sy / 2, 16) if sx > sy
                 else LineString([(0, -(sy - sx) / 2), (0, (sy - sx) / 2)]).buffer(sx / 2, 16))
        else: g = box(-sx / 2, -sy / 2, sx / 2, sy / 2)
        g = affinity.rotate(g, -prot, origin=(0, 0)); wx, wy = rot(px, py, frot)
        g = affinity.translate(g, fx + wx, fy + wy)
        if pd[2] == 'np_thru_hole':
            holes.append((fx + wx, fy + wy, sx / 2)); continue
        lay = find(pd, 'layers')[0][1:]
        layers = OUTER if ('*.Cu' in lay or pd[2] == 'thru_hole') else [l for l in lay if l in OUTER]
        n = find(pd, 'net'); net = n[0][-1] if n else ''
        pads.append(dict(ref=ref, pad=pd[1], net=net, layers=layers, geom=g, tht=pd[2] == 'thru_hole', centre=(fx + wx, fy + wy)))
xs, ys = [], []
for item in find(root, 'gr_line') + find(root, 'gr_rect') + find(root, 'gr_arc'):
    if find(item, 'layer') and find(item, 'layer')[0][1] == 'Edge.Cuts':
        for k in ('start', 'end', 'mid'):
            for p in find(item, k): xs.append(num(p[1])); ys.append(num(p[2]))
BX0, BY0, BX1, BY1 = min(xs), min(ys), max(xs), max(ys)
NX, NY = int(math.ceil((BX1 - BX0) / CELL)) + 1, int(math.ceil((BY1 - BY0) / CELL)) + 1
def to_cell(x, y): return int(round((y - BY0) / CELL)), int(round((x - BX0) / CELL))
def to_mm(i, j): return BX0 + j * CELL, BY0 + i * CELL

def raster(geoms):
    """boolean NY x NX mask of the union of shapely polygons (cell centres inside). Every polygon is drawn on its own
    image and the images are OR-ed: a hole of one polygon must not erase another polygon (e.g. an island in that hole)."""
    mask = np.zeros((NY, NX), dtype=bool)
    def polygons(g):
        if g.is_empty: return []
        if g.geom_type == 'Polygon': return [g]
        if hasattr(g, 'geoms'): return [p for part in g.geoms for p in polygons(part)]
        return []
    for g in geoms:
        for poly in polygons(g):
            x0, y0, x1, y1 = poly.bounds
            j0, i0 = max(0, int((x0 - BX0) / CELL) - 1), max(0, int((y0 - BY0) / CELL) - 1)
            j1, i1 = min(NX, int((x1 - BX0) / CELL) + 2), min(NY, int((y1 - BY0) / CELL) + 2)
            if j1 <= j0 or i1 <= i0: continue
            im = Image.new('1', (j1 - j0, i1 - i0), 0); d = ImageDraw.Draw(im)
            d.polygon([((x - BX0) / CELL - j0, (y - BY0) / CELL - i0) for x, y in poly.exterior.coords], fill=1)
            for interior in poly.interiors:
                d.polygon([((x - BX0) / CELL - j0, (y - BY0) / CELL - i0) for x, y in interior.coords], fill=0)
            mask[i0:i1, j0:j1] |= np.array(im, dtype=bool)
    return mask

# isolation: primary copper keeps ISOLATION / 2 from the L line on the primary side (the line + 3 mm = secondary rect)
iso = floorplan.get('isolation')
secondary_keepout = None
if iso:
    sx0, sy0, sx1, sy1 = iso['secondary_rect']
    secondary_keepout = box(sx0 - CLEAR['isolation'], sy0 - CLEAR['isolation'], BX1 + 5, BY1 + 5)
edge_ring = box(BX0 - 5, BY0 - 5, BX1 + 5, BY1 + 5).difference(box(BX0, BY0, BX1, BY1))


from scipy.ndimage import distance_transform_edt, binary_dilation
VA = spec['via_array']
pads_by_name = collections.defaultdict(list)
for p in pads: pads_by_name[f"{p['ref']}.{p['pad']}"].append(p)
TERMINAL_PARTS = {name.split('.')[0] for t in spec['trunks'] for name in t['terminals']}
# parts whose position is final: the terminals, the big parts placed with them ('hv_first_extra') and, in the full-board run, everything the
# feedback floorplan fixed; their pads are hard obstacles (12-05: T2 does not fit around the terminals if it is placed afterwards)
HARD_PARTS = TERMINAL_PARTS | set(floorplan.get('hv_first_extra', [])) | set(floorplan.get('fixed_parts', []))
MARGIN = CELL / 2          # raster distances are cell-centre based: keep half a cell extra

def ipc_width_mm(amps, rise=20.0, oz=1.0):
    """IPC-2221 external layer: I = 0.048 dT^0.44 A^0.725, A in mil^2"""
    if amps <= 0: return 0.0
    area = (amps / (0.048 * rise ** 0.44)) ** (1 / 0.725)
    return area / (1.378 * oz) * 0.0254

# per-pad small rasters, composed into masks quickly
def pad_raster(g):
    x0, y0, x1, y1 = g.bounds
    j0, i0 = max(0, int((x0 - BX0) / CELL) - 1), max(0, int((y0 - BY0) / CELL) - 1)
    j1, i1 = min(NX, int((x1 - BX0) / CELL) + 2), min(NY, int((y1 - BY0) / CELL) + 2)
    im = Image.new('1', (j1 - j0, i1 - i0), 0); d = ImageDraw.Draw(im)
    for poly in (g.geoms if hasattr(g, 'geoms') else [g]):
        d.polygon([((x - BX0) / CELL - j0, (y - BY0) / CELL - i0) for x, y in poly.exterior.coords], fill=1)
    a = np.array(im, dtype=bool)
    if not a.any():   # tiny pad: at least its centre cell
        c = g.centroid; i, j = to_cell(c.x, c.y); a = np.zeros((i1 - i0, j1 - j0), bool); a[min(max(i - i0, 0), i1 - i0 - 1), min(max(j - j0, 0), j1 - j0 - 1)] = True
    return (i0, i1, j0, j1, a)
if os.environ.get('TRUNK_TERMINALS_ONLY'):   # trunk-first loop: only the high-current parts are placed, ignore the rest
    pads = [p for p in pads if p['ref'] in HARD_PARTS]
for p in pads: p['raster'] = pad_raster(p['geom']); p['hard'] = p['ref'] in HARD_PARTS
def compose(sel):
    m = np.zeros((NY, NX), dtype=bool)
    for p in sel:
        i0, i1, j0, j1, a = p['raster']; m[i0:i1, j0:j1] |= a
    return m
def dist_from(mask):
    """mm from each cell centre to the nearest True cell centre (0 on it)"""
    if not mask.any(): return np.full((NY, NX), 1e9, dtype=np.float32)
    return (distance_transform_edt(~mask) * CELL).astype(np.float32)
inside = raster([box(BX0, BY0, BX1, BY1)])
edge_dist = dist_from(~inside)
hole_mask = raster([Point(hx, hy).buffer(r, 16) for hx, hy, r in holes])
hole_dist = dist_from(hole_mask)
secondary_dist = dist_from(raster([secondary_keepout])) if secondary_keepout is not None else np.full((NY, NX), 1e9, np.float32)
LAYERS = [0, 1]          # 0 = F.Cu, 1 = B.Cu; states 0, 1 = that layer only, 2 = both in parallel

OWN_PART_CLEARANCE = float(spec.get('own_part_pad_clearance_mm', 2.0))
def obstacle_distances(net, terminal_refs):
    """per layer: list of (clearance, same_part, hard dist map, soft dist map) for the other nets' pads, grouped by
    clearance and by whether the pad sits on a part that is one of this trunk's terminals (same_part)"""
    out = []
    for l in LAYERS:
        groups = collections.defaultdict(lambda: ([], []))
        for p in pads:
            if p['net'] == net or OUTER[l] not in p['layers']: continue
            groups[(clearance(net, p['net']), p['ref'] in terminal_refs)][0 if p['hard'] else 1].append(p)
        out.append([(c, same, dist_from(compose(h)), dist_from(compose(sf))) for (c, same), (h, sf) in groups.items()])
    return out
def blocked(dists, l, hw, net, hard=True, near=False):
    """near: inside the neck zone of the trunk's own terminals, where the other pads of the same part keep only the
    part's own pad-to-pad clearance (the maker's pin pitch, KiCad rule 'own pad pitch', e.g. BD1 2.08 mm, U6 2.74 mm)"""
    m = np.zeros((NY, NX), dtype=bool)
    for c, same, dh, ds in dists[l]:
        if near and same: c = min(c, OWN_PART_CLEARANCE)
        m |= (dh if hard else ds) < c + hw + MARGIN
    if hard:
        m |= hole_dist < max(CLEAR['npth_hole'], net_clearance(net)) + hw + MARGIN
        m |= edge_dist < CLEAR['board_edge'] + hw + MARGIN
        m |= secondary_dist < hw + MARGIN
    return m

SQ2 = math.sqrt(2.0)
MOVES = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, SQ2), (-1, 1, SQ2), (1, -1, SQ2), (1, 1, SQ2)]
def astar(starts, targets, free, cost, switch_cost, h_map, window):
    """states (s, i, j), s in 0..2. free / targets: bool [3, NY, NX]; cost: float [3, NY, NX] per unit length;
    switch_cost: [NY, NX] (inf = no state change); h_map: admissible distance-to-target (cells). Returns path or None."""
    i0, i1, j0, j1 = window
    g = {}; parent = {}; heap = []
    for st in starts:
        if free[st] or targets[st]:
            g[st] = 0.0; heapq.heappush(heap, (float(h_map[st[1], st[2]]), 0.0, st))
    closed = set(); expanded = 0
    while heap:
        f, gc, st = heapq.heappop(heap)
        if st in closed: continue
        closed.add(st); expanded += 1
        s, i, j = st
        if targets[st]:
            path = [st]
            while path[-1] in parent: path.append(parent[path[-1]])
            return path[::-1]
        if expanded > 2_500_000: return None
        for di, dj, c in MOVES:
            ni, nj = i + di, j + dj
            if i0 <= ni < i1 and j0 <= nj < j1 and (free[s, ni, nj] or targets[s, ni, nj]):
                t = (s, ni, nj)
                if t in closed: continue
                ng = gc + c * 0.5 * (cost[s, i, j] + cost[s, ni, nj])
                if ng < g.get(t, 1e30):
                    g[t] = ng; parent[t] = st; heapq.heappush(heap, (ng + float(h_map[ni, nj]), ng, t))
        sc = switch_cost[i, j]
        if sc < 1e9:
            for t_s in (0, 1, 2):
                if t_s == s: continue
                t = (t_s, i, j)
                if (free[t] or targets[t]) and t not in closed:
                    ng = gc + sc
                    if ng < g.get(t, 1e30):
                        g[t] = ng; parent[t] = st; heapq.heappush(heap, (ng + float(h_map[i, j]), ng, t))
    return None

# ------------------------------------------------------------------ per-trunk static data
TRUNKS = []
for trunk in spec['trunks']:
    net = trunk['net']
    if os.environ.get('TRUNK_NETS') and net not in os.environ['TRUNK_NETS'].split(','): continue   # debug: route only these nets
    terminal_pads = []
    problems = []
    for name in trunk['terminals']:
        found = pads_by_name.get(name)
        if not found: problems.append(f'pad {name} not on the board'); continue
        terminal_pads += [p for p in found if p['net'] == net] or found
    w, wn = trunk['width_mm'], trunk['neck_width_mm']
    w2 = max(ipc_width_mm(trunk.get('amps', 0) / 2), 1.0) if trunk.get('amps', 0) > 0 else None
    if w2 is not None and w2 >= w - 0.3: w2 = None           # parallel layers buy nothing
    xs_ = [p['centre'][0] for p in terminal_pads]; ys_ = [p['centre'][1] for p in terminal_pads]
    m = 25.0
    a0, b0 = to_cell(max(BX0, min(xs_) - m), max(BY0, min(ys_) - m)); a1, b1 = to_cell(min(BX1, max(xs_) + m), min(BY1, max(ys_) + m))
    TRUNKS.append(dict(net=net, w=w, wn=wn, w2=w2, terminal_pads=terminal_pads, problems=problems, prefer=trunk.get('prefer_layer'),
                       window=(a0, a1 + 1, b0, b1 + 1), amps=trunk.get('amps', 0)))
print('preparing obstacle maps ...', flush=True)
for T_ in TRUNKS:
    net = T_['net']
    dists = obstacle_distances(net, {p['ref'] for p in T_['terminal_pads']})
    T_['near'] = dist_from(compose(T_['terminal_pads'])) < spec['neck_mm']
    hw_far = {0: T_['w'] / 2, 1: T_['w'] / 2}; hw_near = T_['wn'] / 2
    hard = {}; soft = {}
    for l in LAYERS:
        for tag, hw in (('far', T_['w'] / 2), ('near', T_['wn'] / 2), ('far2', (T_['w2'] or T_['w']) / 2), ('near2', min(T_['wn'], T_['w2'] or T_['wn']) / 2)):
            is_near = tag.startswith('near')
            hard[(l, tag)] = blocked(dists, l, hw, net, True, is_near); soft[(l, tag)] = blocked(dists, l, hw, net, False, is_near)
    near = T_['near']
    free = np.zeros((3, NY, NX), dtype=bool); softm = np.zeros((3, NY, NX), dtype=bool)
    for l in LAYERS:
        free[l] = ~np.where(near, hard[(l, 'near')], hard[(l, 'far')])
        softm[l] = np.where(near, soft[(l, 'near')], soft[(l, 'far')])
    if T_['w2'] is not None:
        free[2] = ~np.where(near, hard[(0, 'near2')] | hard[(1, 'near2')], hard[(0, 'far2')] | hard[(1, 'far2')])
        softm[2] = np.where(near, soft[(0, 'near2')] | soft[(1, 'near2')], soft[(0, 'far2')] | soft[(1, 'far2')])
    own = [p for p in pads if p['net'] == net]
    own_tht = compose([p for p in own if p['tht']])
    # via array room: the 3 x 3 array square must keep the net's clearance on both layers (hard and soft)
    array_half = (VA['pitch_mm'] * (VA['count'] - 1) + VA['via_mm']) / 2 * 1.2
    room = ~(blocked(dists, 0, array_half, net, True) | blocked(dists, 1, array_half, net, True) |
             blocked(dists, 0, array_half, net, False) | blocked(dists, 1, array_half, net, False))
    switch = np.full((NY, NX), 1e12, dtype=np.float32); switch[room] = VA['cost_cells']; switch[own_tht] = 1.0
    own_pad_mask = [compose([p for p in own if OUTER[l] in p['layers']]) for l in LAYERS]
    # neck zone per terminal part: where this trunk meets a part that another trunk also ends on (BD1, U2, T4, CX ...)
    near_part = {}
    for ref in {p['ref'] for p in T_['terminal_pads']}:
        near_part[ref] = dist_from(compose([p for p in T_['terminal_pads'] if p['ref'] == ref])) < spec['neck_mm']
    T_.update(free=free, soft=softm, switch=switch, own_tht=own_tht, own=own, own_pad_mask=own_pad_mask, near_part=near_part)
    if os.environ.get('TRUNK_DEBUG'): T_['dists'] = dists
    print(f"  {net:8s} free F {free[0].mean():.2f} B {free[1].mean():.2f} FB {free[2].mean():.2f}  w {T_['w']} w2 {T_['w2'] and round(T_['w2'], 2)}", flush=True)

SOFT_COST = float(spec.get('soft_obstacle_cost', 6.0))
STATE_COST = (1.0, 1.0, 1.15)
PREFER_OTHER = float(spec.get('prefer_other_layer_cost', 2.0)); PREFER_PARALLEL = float(spec.get('prefer_parallel_cost', 1.6))      # parallel pours use both layers: slightly dearer than one layer

def route_net(T_, occupancy, history, pres_fac):
    """route one trunk tree; occupancy / history: [2, NY, NX] for this net (cells inside other trunks' copper halo)"""
    free = T_['free']; cost = np.empty((3, NY, NX), dtype=np.float32)
    for s in (0, 1, 2):
        lay = (s,) if s < 2 else (0, 1)
        occ = sum(occupancy[l] for l in lay); his = sum(history[l] for l in lay)
        state_cost = STATE_COST[s]
        if T_['prefer']:   # L side on one layer, N side on the other (12-05): the two sides then cross without fighting
            state_cost = 1.0 if (s < 2 and OUTER[s] == T_['prefer']) else (PREFER_OTHER if s < 2 else PREFER_PARALLEL)
        cost[s] = state_cost * (1.0 + SOFT_COST * T_['soft'][s] + pres_fac * occ + his)
    tps = T_['terminal_pads']
    def pad_states(p):
        i0, i1, j0, j1, a = p['raster']; ii, jj = np.nonzero(a); ii = ii + i0; jj = jj + j0
        layer_ids = [OUTER.index(l) for l in p['layers']]
        states = layer_ids + ([2] if len(layer_ids) == 2 and T_['w2'] is not None else [])
        return [(s, i, j) for s in states for i, j in zip(ii, jj)]
    tree = np.zeros((2, NY, NX), dtype=bool)
    def mark(cells):
        for s, i, j in cells:
            if s < 2: tree[s, i, j] = True
            else: tree[0, i, j] = tree[1, i, j] = True
    mark(pad_states(tps[0]))
    paths, failed, joined = [], [], [tps[0]]
    for p in tps[1:]:
        cells = pad_states(p)
        if any(tree[min(s, 1), i, j] for s, i, j in cells): mark(cells); joined.append(p); continue
        targets = np.zeros((3, NY, NX), dtype=bool); targets[0] = tree[0]; targets[1] = tree[1]; targets[2] = tree[0] & tree[1]
        h_map = distance_transform_edt(~(tree[0] | tree[1])).astype(np.float32)
        path = astar(cells, targets, free, cost, T_['switch'], h_map, T_['window'])
        if path is None: path = astar(cells, targets, free, cost, T_['switch'], h_map, (0, NY, 0, NX))
        if path is None:
            failed.append(f"{p['ref']}.{p['pad']}")
            if os.environ.get('TRUNK_DEBUG'):   # why: are the pad's own cells free, how far is the nearest free cell
                for s_ in (0, 1, 2):
                    mine = [(i, j) for st, i, j in cells if st == s_]
                    if mine: print(f"    unreachable {p['ref']}.{p['pad']} layer {s_}: pad cells {len(mine)}, free {sum(bool(free[s_, i, j]) for i, j in mine)}", flush=True)
                if T_.get('dists'):   # best slack per blocking source over the pad's cells (>= 0: not blocked by it)
                    pi = [i for st, i, j in cells if st == 0]; pj = [j for st, i, j in cells if st == 0]
                    hw_ = T_['wn'] / 2
                    for c, same, dh, ds in T_['dists'][0]:
                        c_ = min(c, OWN_PART_CLEARANCE) if same else c
                        print(f"      pads clearance {c} same-part {same}: best slack over the pad {float(np.max(dh[pi, pj]) - (c_ + hw_ + MARGIN)):.2f} mm (closest pad cell {float(np.min(dh[pi, pj])):.2f}, farthest {float(np.max(dh[pi, pj])):.2f})", flush=True)
                    print(f"      hole slack {float(np.max(hole_dist[pi, pj]) - (max(CLEAR['npth_hole'], net_clearance(net)) + hw_ + MARGIN)):.2f}, edge slack {float(np.max(edge_dist[pi, pj]) - (CLEAR['board_edge'] + hw_ + MARGIN)):.2f}, secondary slack {float(np.max(secondary_dist[pi, pj]) - (hw_ + MARGIN)):.2f}", flush=True)
            continue
        paths.append(path); mark(path); mark(cells); joined.append(p)
    return paths, failed, joined

def copper_masks(T_, paths):
    """[2, NY, NX] copper of a routed trunk: path centre cells widened by their half width (neck near terminals,
    full width elsewhere, parallel width in the both-layers state)"""
    m = np.zeros((2, NY, NX), dtype=bool)
    near = T_['near']
    for l in LAYERS:
        centres = {'near': np.zeros((NY, NX), bool), 'far': np.zeros((NY, NX), bool), 'near2': np.zeros((NY, NX), bool), 'far2': np.zeros((NY, NX), bool)}
        in_pad = T_['own_pad_mask'][l]
        for path in paths:
            for s_, i, j in path:
                if in_pad[i, j]: continue          # inside the own pad: the pad itself is the copper there
                if s_ == l: centres['near' if near[i, j] else 'far'][i, j] = True
                elif s_ == 2: centres['near2' if near[i, j] else 'far2'][i, j] = True
        # the pads themselves are not part of it: pads are fixed obstacles for every other trunk already, and two pads
        # closer than their clearance are a placement problem (reported in placement_feedback.pad_conflicts)
        w2 = T_['w2'] or T_['w']
        half = {'near': T_['wn'] / 2, 'far': T_['w'] / 2, 'near2': min(T_['wn'], w2) / 2, 'far2': w2 / 2}
        for k, c in centres.items():
            if c.any(): m[l] |= dist_from(c) <= half[k]
    return m

# ------------------------------------------------------------------ negotiated congestion
state = {}               # net -> dict(paths, failed, joined, copper [2,NY,NX], dist [2] maps)
history = {T_['net']: np.zeros((2, NY, NX), dtype=np.float32) for T_ in TRUNKS}
by_net = {T_['net']: T_ for T_ in TRUNKS}
RELAXED = {}
def relaxed_region(a, b):
    """cells near a part on which both trunks end (inside both neck zones): there the two trunks keep only the part's
    own pad-to-pad clearance (the pins are that close by the maker: BD1, U2, U6 ...)"""
    key = tuple(sorted((a, b)))
    if key not in RELAXED:
        A, B_ = by_net[a], by_net[b]; region = np.zeros((NY, NX), dtype=bool)
        for ref in set(A['near_part']) & set(B_['near_part']): region |= A['near_part'][ref] & B_['near_part'][ref]
        RELAXED[key] = region
    return RELAXED[key]
def halo(net, other, l, extra):
    """cells within the trunk-to-trunk clearance (+ extra) of the other trunk's copper"""
    c = clearance(net, other); d = state[other]['dist'][l]
    full = d < c + extra + MARGIN
    region = relaxed_region(net, other)
    if region.any(): full = np.where(region, d < min(c, OWN_PART_CLEARANCE) + extra + MARGIN, full)
    return full
def occupancy_for(T_):
    occ = np.zeros((2, NY, NX), dtype=np.float32)
    for other in state:
        if other == T_['net']: continue
        for l in LAYERS: occ[l] += halo(T_['net'], other, l, T_['w'] / 2)
    return occ
def conflicts_of(net):
    """cells of this net's copper that sit inside another trunk's clearance halo, per layer"""
    st = state[net]; bad = np.zeros((2, NY, NX), dtype=bool)
    for other in state:
        if other == net: continue
        for l in LAYERS: bad[l] |= st['copper'][l] & halo(net, other, l, 0.0)
    return bad
to_route = [T_['net'] for T_ in TRUNKS if len(T_['terminal_pads']) >= 2]
pres_fac = float(spec.get('present_cost_start', 0.6))
MAX_ITER = int(os.environ.get('TRUNK_ITER', spec.get('negotiation_iterations', 14)))
stall_history = []; STALL = int(spec.get('stall_iterations', 6))
for it in range(MAX_ITER):
    for net in to_route:
        T_ = by_net[net]; state.pop(net, None)
        occ = occupancy_for(T_)
        paths, failed, joined = route_net(T_, occ, history[net], pres_fac)
        cop = copper_masks(T_, paths)
        state[net] = dict(paths=paths, failed=failed, joined=joined, copper=cop, dist=[dist_from(cop[0]), dist_from(cop[1])])
    bad_nets = []; last_conflicts = []
    for net in state:
        bad = conflicts_of(net)
        for other in state:
            if other == net or not bad.any(): continue
            for l in LAYERS:
                cells = state[net]['copper'][l] & halo(net, other, l, 0.0)
                if cells.any():
                    ii, jj = np.nonzero(cells); x, y = to_mm(int(ii.mean()), int(jj.mean()))
                    last_conflicts.append(dict(a=net, b=other, layer=OUTER[l], cells=int(cells.sum()), x=round(x, 2), y=round(y, 2)))
        if bad.any() and os.environ.get('TRUNK_DEBUG'):
            for other, so in state.items():
                if other == net: continue
                for l in LAYERS:
                    cells = state[net]['copper'][l] & halo(net, other, l, 0.0)
                    if cells.any():
                        ii, jj = np.nonzero(cells); x, y = to_mm(int(ii.mean()), int(jj.mean()))
                        print(f'    conflict {net} x {other} {OUTER[l]} {cells.sum()} cells around ({x:.1f}, {y:.1f})')
        if bad.any():
            bad_nets.append(net); history[net] += bad * float(spec.get('history_cost_step', 1.0))
    print(f"iteration {it}: routed {len(to_route)}  nets in conflict {len(bad_nets)} {bad_nets}  pres_fac {pres_fac:.2f}", flush=True)
    if not bad_nets: break
    stall_history.append(tuple(sorted(bad_nets)))
    if len(stall_history) >= STALL and len(set(stall_history[-STALL:])) == 1:
        print(f'  same {len(bad_nets)} nets in conflict for {STALL} iterations: no legal solution with this placement; stopping', flush=True); break
    to_route = [T_['net'] for T_ in TRUNKS if T_['net'] in bad_nets]
    pres_fac *= float(spec.get('present_cost_growth', 1.5))

# ------------------------------------------------------------------ geometry, report, placement feedback
routed = collections.defaultdict(lambda: collections.defaultdict(list))
via_arrays, report = [], []
array_half_exact = (VA['pitch_mm'] * (VA['count'] - 1) + VA['via_mm']) / 2
def run_geometry(T_, run, s):
    pts = [to_mm(i, j) for _, i, j in run]
    if len(pts) == 1: pts = pts * 2
    near = T_['near']
    w_full = T_['w'] if s < 2 else T_['w2']; w_neck = T_['wn'] if s < 2 else min(T_['wn'], T_['w2'])
    g = LineString(pts).simplify(CELL * 0.75).buffer(w_neck / 2, 8, join_style=1)
    segs, cur = [], []
    for (_, i, j) in run:
        if not near[i, j]: cur.append(to_mm(i, j))
        elif cur: segs.append(cur); cur = []
    if cur: segs.append(cur)
    for sgm in segs:
        if len(sgm) >= 2: g = g.union(LineString(sgm).simplify(CELL * 0.75).buffer(w_full / 2, 8, join_style=1))
    return g
def path_length(path):
    return sum(math.hypot(a[1] - b[1], a[2] - b[2]) for a, b in zip(path, path[1:]) if a[0] == b[0]) * CELL
def mst_length(points):
    if len(points) < 2: return 0.0
    inside_, total = [0], 0.0
    while len(inside_) < len(points):
        d_, k = min((math.dist(points[a], points[b]), b) for a in inside_ for b in range(len(points)) if b not in inside_)
        total += d_; inside_.append(k)
    return total
for T_ in TRUNKS:
    net = T_['net']; st = state.get(net)
    if st is None:
        report.append(dict(net=net, problems=T_['problems'] or ['fewer than 2 terminals'])); continue
    per_layer = collections.defaultdict(list); arrays_here = []; state_cells = collections.Counter()
    for path in st['paths']:
        run = [path[0]]
        for a, b in zip(path, path[1:]):
            if a[0] != b[0]:
                for l in ((run[0][0],) if run[0][0] < 2 else (0, 1)): per_layer[OUTER[l]].append(run_geometry(T_, run, run[0][0]))
                state_cells[run[0][0]] += len(run)
                if not T_['own_tht'][a[1], a[2]]:
                    x, y = to_mm(a[1], a[2]); arrays_here.append((round(x, 3), round(y, 3)))
                run = [b]
            else: run.append(b)
        for l in ((run[0][0],) if run[0][0] < 2 else (0, 1)): per_layer[OUTER[l]].append(run_geometry(T_, run, run[0][0]))
        state_cells[run[0][0]] += len(run)
    for p in st['joined']:
        for l in p['layers']:
            if per_layer.get(l): per_layer[l].append(p['geom'])
    for l, gs in per_layer.items():
        u = unary_union(gs); routed[net][l] = [u] if not u.is_empty else []
    for x, y in arrays_here:
        via_arrays.append(dict(net=net, x=x, y=y, pitch=VA['pitch_mm'], count=VA['count'], via=VA['via_mm'], drill=VA['drill_mm']))
        sq = box(x - array_half_exact, y - array_half_exact, x + array_half_exact, y + array_half_exact)
        for l in OUTER: routed[net][l] = [unary_union(routed[net][l] + [sq])]
    length = sum(path_length(pth) for pth in st['paths'])
    mst = mst_length([p['centre'] for p in T_['terminal_pads']])
    report.append(dict(net=net, width_mm=T_['w'], parallel_width_mm=T_['w2'] and round(T_['w2'], 2), terminals=len(T_['terminal_pads']),
                       joined=len(st['joined']), failed=st['failed'], via_arrays=len(arrays_here),
                       length_mm=round(length, 1), terminal_mst_mm=round(mst, 1), detour_ratio=round(length / mst, 2) if mst else None,
                       cells_by_state={['F.Cu', 'B.Cu', 'F+B parallel'][k]: v for k, v in state_cells.items()},
                       layers=sorted(l for l, gs in routed[net].items() if gs), problems=T_['problems']))
    print(f"{net:8s} joined {len(st['joined'])}/{len(T_['terminal_pads'])} arrays {len(arrays_here)} length {length:.0f} mm (MST {mst:.0f})"
          f" states {dict(state_cells)} failed {st['failed']}", flush=True)

# self-check: copper of two trunks on one layer must keep their clearance (corridor polygons, before KiCad fills)
import itertools
clearance_problems = []
for (a, pa), (b, pb) in itertools.combinations(routed.items(), 2):
    for l in OUTER:
        ga, gb = unary_union(pa.get(l, [])), unary_union(pb.get(l, []))
        if ga.is_empty or gb.is_empty: continue
        gap = ga.distance(gb)
        if gap < clearance(a, b) - CELL:
            clearance_problems.append(dict(a=a, b=b, layer=l, gap_mm=round(gap, 2), need_mm=clearance(a, b)))
print('trunk-to-trunk clearance problems:', len(clearance_problems), clearance_problems[:10])
# placement feedback: soft parts whose pads sit inside a trunk's copper + clearance
feedback = collections.defaultdict(lambda: dict(nets=set(), layers=set()))
for net, per in routed.items():
    for l, gs in per.items():
        if not gs: continue
        cu = unary_union(gs)
        for p in pads:
            if p['hard'] or p['net'] == net or l not in p['layers']: continue
            if cu.distance(p['geom']) < clearance(net, p['net']) - 0.05:
                feedback[p['ref']]['nets'].add(net); feedback[p['ref']]['layers'].add(l)
# pads of two different trunk nets closer than their clearance (outside the own-part exemption): placement must fix these
pad_conflicts = []
trunk_pads = [(T_['net'], p) for T_ in TRUNKS for p in T_['own']]
for (na, pa), (nb, pb) in itertools.combinations(trunk_pads, 2):
    if na == nb or not set(pa['layers']) & set(pb['layers']): continue
    need = clearance(na, nb) if pa['ref'] != pb['ref'] else min(clearance(na, nb), OWN_PART_CLEARANCE)
    if abs(pa['centre'][0] - pb['centre'][0]) > 15 or abs(pa['centre'][1] - pb['centre'][1]) > 15: continue
    gap = pa['geom'].distance(pb['geom'])
    if gap < need - 0.05:
        pad_conflicts.append(dict(a=f"{pa['ref']}.{pa['pad']}", a_net=na, b=f"{pb['ref']}.{pb['pad']}", b_net=nb, gap_mm=round(gap, 2), need_mm=need))
print('pad-to-pad conflicts between trunk nets (placement):', len(pad_conflicts), pad_conflicts[:12])
corridors = {l: [] for l in OUTER}
for net, per in routed.items():
    for l, gs in per.items():
        if gs: corridors[l].append(unary_union(gs).buffer(net_clearance(net), 6))
def coords(g):
    out = []
    for poly in (g.geoms if hasattr(g, 'geoms') else [g]):
        if poly.geom_type != 'Polygon' or poly.is_empty: continue
        out.append(dict(outline=[[round(x, 3), round(y, 3)] for x, y in poly.exterior.coords],
                        holes=[[[round(x, 3), round(y, 3)] for x, y in r.coords] for r in poly.interiors]))
    return out
result = dict(board=board_path, cell_mm=CELL,
              zones={net: {l: [c for g in gs for c in coords(g)] for l, gs in per.items()} for net, per in routed.items()},
              classes={t['net']: t['class'] for t in spec['trunks']}, via_arrays=via_arrays, report=report,
              clearance_problems=clearance_problems, conflicts=last_conflicts,
              failed={T_['net']: state[T_['net']]['failed'] for T_ in TRUNKS if T_['net'] in state and state[T_['net']]['failed']},
              placement_feedback=dict(pad_conflicts=pad_conflicts, parts={r: dict(nets=sorted(v['nets']), layers=sorted(v['layers'])) for r, v in sorted(feedback.items())},
                                      corridors={l: coords(unary_union(gs)) for l, gs in corridors.items() if gs}))
json.dump(result, open(out_path, 'w'), indent=1)
print('parts to move out of trunk corridors:', len(feedback), sorted(feedback))
# preview: F.Cu filled, B.Cu outlined, via arrays black squares, soft parts in the way magenta
S = 6
im = Image.new('RGB', (int((BX1 - BX0) * S) + 20, int((BY1 - BY0) * S) + 20), 'white'); d = ImageDraw.Draw(im)
def T(x, y): return ((x - BX0) * S + 10, (y - BY0) * S + 10)
d.rectangle([T(BX0, BY0), T(BX1, BY1)], outline='black', width=2)
for p in pads:
    col = (200, 0, 200) if p['ref'] in feedback else (170, 170, 170)
    d.polygon([T(x, y) for x, y in p['geom'].exterior.coords], outline=col)
colours = [(220, 40, 40), (40, 90, 220), (240, 150, 0), (0, 150, 70), (150, 60, 200), (0, 170, 190), (200, 0, 140), (120, 120, 0)]
for k, (net, per) in enumerate(routed.items()):
    col = colours[k % len(colours)]
    for l in ('B.Cu', 'F.Cu'):
        for g in per.get(l, []):
            for poly in (g.geoms if hasattr(g, 'geoms') else [g]):
                if poly.geom_type == 'Polygon':
                    pts = [T(x, y) for x, y in poly.exterior.coords]
                    if l == 'F.Cu': d.polygon(pts, fill=tuple(int(c * 0.45 + 255 * 0.55) for c in col), outline=col)
                    else: d.line(pts, fill=col, width=2)
    gs = [g for gg in per.values() for g in gg]
    if gs:
        c = unary_union(gs).representative_point(); d.text(T(c.x, c.y), net, fill=(0, 0, 0))
for v in via_arrays: d.rectangle([T(v['x'] - 1.7, v['y'] - 1.7), T(v['x'] + 1.7, v['y'] + 1.7)], outline=(0, 0, 0), width=2)
d.text((12, im.size[1] - 12), 'F.Cu filled, B.Cu outline, black squares = 3x3 via arrays, magenta pads = parts to move out of a corridor', fill=(0, 0, 0))
im.save(out_path.replace('.json', '.png'))
print('wrote', out_path, 'failed nets', [r['net'] for r in report if r.get('failed')])
