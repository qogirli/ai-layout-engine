"""Two-stage CP-SAT placement (OR-Tools).
Stage A: floorplan = zone rectangles (area >= body area / fill, domain gaps, barrier zone next to
secondary zone in bottom-right corner, edge-connector zones touch board edge), minimise
connection-weighted zone distance.  Stage B: per zone, pack parts (no overlap, rotation 0/90,
holes as obstacles, mains-vs-LV 2.5 mm, heat-vs-electrolytic 5 mm, decaps near ICs), minimise HPWL
with pins in other zones pulled to those zones' centres.
usage: python cp2.py board.kicad_pcb zones.json vmap.json out.json"""
import sys, json, math, collections
import os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from kicad_sexpr_render import parse, find
from ortools.sat.python import cp_model
Q = 10
def q(v): return int(round(v * Q))
board_path, zones_path, vmap_path, out_path = sys.argv[1:5]
FILL = float(sys.argv[5]) if len(sys.argv) > 5 else 0.70
FZ = json.loads(sys.argv[7]) if len(sys.argv) > 7 else {}
TB = float(sys.argv[6]) if len(sys.argv) > 6 else 90
zones = json.load(open(zones_path)); vmap = json.load(open(vmap_path))
root = parse(open(board_path, encoding='utf-8').read())

def rot_pt(x, y, th):
    a = math.radians(th); return (x * math.cos(a) + y * math.sin(a), -x * math.sin(a) + y * math.cos(a))
def walk(n, key):
    out = []
    if isinstance(n, list):
        if n and n[0] == key: out.append(n)
        for c in n: out += walk(c, key)
    return out
parts = {}
for fp in find(root, 'footprint'):
    ref = next((p[2] for p in find(fp, 'property') if p[1] == 'Reference'), None)
    at = find(fp, 'at')[0]; rect = None
    cxs, cys = [], []  # courtyard = union of every CrtYd item (rect, poly, line, arc, circle)
    for g in fp:
        if not (isinstance(g, list) and g and g[0] in ('fp_rect', 'fp_poly', 'fp_line', 'fp_arc', 'fp_circle')): continue
        if not (find(g, 'layer') and find(g, 'layer')[0][1].endswith('CrtYd')): continue
        if g[0] == 'fp_circle':
            c = find(g, 'center')[0]; e = find(g, 'end')[0]; cx_, cy_ = float(c[1]), float(c[2])
            rad = math.hypot(float(e[1]) - cx_, float(e[2]) - cy_); cxs += [cx_ - rad, cx_ + rad]; cys += [cy_ - rad, cy_ + rad]
        else:
            for pt in walk(g, 'xy') + [pt for k in ('start', 'end', 'mid') for pt in find(g, k)]:
                cxs.append(float(pt[1])); cys.append(float(pt[2]))
    if cxs: rect = (min(cxs), min(cys), max(cxs), max(cys))
    # footprint keepout zones (e.g. U2 screw areas): absolute coords -> footprint-local bbox
    fx, fy, fth = float(at[1]), float(at[2]), float(at[3]) if len(at) > 3 else 0.0
    keepouts = []
    for zn in [c for c in fp if isinstance(c, list) and c and c[0] == 'zone']:
        loc = [rot_pt(float(pt[1]) - fx, float(pt[2]) - fy, -fth) for pt in walk(zn, 'xy')]
        if loc: keepouts.append((min(a for a, _ in loc), min(b for _, b in loc), max(a for a, _ in loc), max(b for _, b in loc)))
    pads = []
    for pd in find(fp, 'pad'):
        pa = find(pd, 'at')[0]; sz = find(pd, 'size')[0]; nets = [n[-1] for n in find(pd, 'net')]
        pads.append((pd[1], float(pa[1]), float(pa[2]), nets[0] if nets else '', float(sz[1]), float(sz[2]), pd[2]))
    if rect is None:
        xs, ys = [], []
        for g in fp:
            if isinstance(g, list) and g and g[0] in ('fp_line', 'fp_arc', 'fp_circle', 'fp_rect'):
                for k in ('start', 'end', 'mid', 'center'):
                    for pt in find(g, k): xs.append(float(pt[1])); ys.append(float(pt[2]))
        for _, px, py, _, sx, sy, _t in pads:
            xs += [px - sx / 2, px + sx / 2]; ys += [py - sy / 2, py + sy / 2]
        rect = (min(xs) - 0.25, min(ys) - 0.25, max(xs) + 0.25, max(ys) + 0.25)
    parts[ref] = dict(x=float(at[1]), y=float(at[2]), rect=rect, pads=pads, keepouts=keepouts)
holes = {r: p for r, p in parts.items() if r in ('H1', 'H2', 'H3', 'H4')}
comps = {r: p for r, p in parts.items() if r not in holes}
pts = []
for g in find(root, 'gr_line') + find(root, 'gr_arc'):
    if find(g, 'layer')[0][1] == 'Edge.Cuts':
        for k in ('start', 'end'):
            pt = find(g, k)[0]; pts.append((float(pt[1]), float(pt[2])))
BX0, BY0 = min(p[0] for p in pts), min(p[1] for p in pts); BX1, BY1 = max(p[0] for p in pts), max(p[1] for p in pts)
INSET = 1.5
X0, Y0, X1, Y1 = q(BX0 + INSET), q(BY0 + INSET), q(BX1 - INSET), q(BY1 - INSET)

def world_rect(p, th):
    x0, y0, x1, y1 = p['rect']; c = [rot_pt(x, y, th) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
    return min(a for a, _ in c), min(b for _, b in c), max(a for a, _ in c), max(b for _, b in c)
SPACE = 0.5
zone_of = {r: z for z, v in zones.items() for r in v['refs']}
try:
    for r, z in json.load(open(zones_path.replace('zones.json', 'zone_assignments.json'))).items(): zone_of.setdefault(r, z)
except FileNotFoundError: pass
# heatsink blocks (rules/heatsink_blocks.json, rules P22): parts sharing one heatsink become ONE rigid part
# 'BLOCK_xxx' whose pads are the members' pads (numbered 'U2:27'), whose outline is the union of the plate and the
# member courtyards; after solving, expand_blocks() gives every member and the heatsink footprint its own position
BLOCKS = {k: v for k, v in json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '../rules/heatsink_blocks.json'), encoding='utf-8')).items()
          if not k.startswith('_')} if not os.environ.get('NO_BLOCKS') else {}
MEMBER_OF = {}
def rotate_box(box, th):
    c = [rot_pt(a, b, th) for a in (box[0], box[2]) for b in (box[1], box[3])]
    return min(a for a, _ in c), min(b for _, b in c), max(a for a, _ in c), max(b for _, b in c)
for block_name, block in BLOCKS.items():
    if not all(m_ in comps for m_ in block['members']): continue
    pads, keeps, boxes = [], [], []
    for member, (dx, dy, rm) in block['members'].items():
        part = comps.pop(member)
        for num, px, py, net, sx, sy, t in part['pads']:
            X, Y = rot_pt(px, py, rm)
            if rm % 180: sx, sy = sy, sx
            pads.append((f'{member}:{num}', X + dx, Y + dy, net, sx, sy, t))
        for k in part['keepouts']:
            b = rotate_box(k, rm); keeps.append((b[0] + dx, b[1] + dy, b[2] + dx, b[3] + dy))
        b = rotate_box(part['rect'], rm); boxes.append((b[0] + dx, b[1] + dy, b[2] + dx, b[3] + dy))
        zone_of[member] = block['zone']
        MEMBER_OF[member] = (block_name, dx, dy, rm, ((part['rect'][0] + part['rect'][2]) / 2, (part['rect'][1] + part['rect'][3]) / 2))
    for hx, hy in block.get('screw_holes', []):   # screw heads under the board: bottom side kept clear (THT bottom boxes use keepouts)
        keeps.append((hx - 3.5, hy - 3.5, hx + 3.5, hy + 3.5))
    pcx, pcy, psx, psy = block['plate']
    boxes.append((pcx - psx / 2, pcy - psy / 2, pcx + psx / 2, pcy + psy / 2))
    rect = (min(b[0] for b in boxes), min(b[1] for b in boxes), max(b[2] for b in boxes), max(b[3] for b in boxes))
    comps.pop(block['heatsink_ref'], None)
    comps[block_name] = dict(x=0.0, y=0.0, rect=rect, pads=pads, keepouts=keeps, core=boxes[:-1], low_profile_under=block.get('low_profile_under', False), overhang=block.get('may_overhang_board_edge', False))
    zone_of[block_name] = block['zone']
    print(f'heatsink block {block_name}: {list(block["members"])} + {block["heatsink_ref"]}, outline {rect[2] - rect[0]:.1f} x {rect[3] - rect[1]:.1f} mm')
LOW_PROFILE_AREA = 80.0   # mm2: SMD parts up to this courtyard area are low enough to sit under a raised heatsink plate
def tall(ref):
    p = comps[ref]
    if ref.startswith('BLOCK_') or any(t != 'smd' for *_, t in p['pads']): return True
    x0, y0, x1, y1 = p['rect']; return (x1 - x0) * (y1 - y0) > LOW_PROFILE_AREA
def alias(ref, num):
    """(ref, pad) of a block member -> (block, 'ref:pad')"""
    if ref in MEMBER_OF: return MEMBER_OF[ref][0], (f'{ref}:{num}' if num is not None else None)
    return ref, num
def expand_blocks(parts_out):
    """placement dict {ref: {cx, cy, rot, side, ...}} -> add members and heatsink footprints of every placed block"""
    for block_name, block in BLOCKS.items():
        v = parts_out.get(block_name)
        if not v or block_name not in comps: continue
        th = v['rot']; r = rotate_box(comps[block_name]['rect'], th); mx, my = (r[0] + r[2]) / 2, (r[1] + r[3]) / 2
        def world(px, py):
            X, Y = rot_pt(px, py, th); return round(X - mx + v['cx'], 3), round(Y - my + v['cy'], 3)
        for member, (dx, dy, rm) in block['members'].items():
            cx_m, cy_m = MEMBER_OF[member][4]; X, Y = rot_pt(cx_m, cy_m, rm)
            wx, wy = world(X + dx, Y + dy)
            parts_out[member] = dict(v, cx=wx, cy=wy, rot=(th + rm) % 360, block=block_name)
        wx, wy = world(block['plate'][0], block['plate'][1])
        parts_out[block['heatsink_ref']] = dict(v, cx=wx, cy=wy, rot=th, block=block_name)
    return parts_out
BZ = 'Barrier_Straddle'
SEC = {n for n, v in vmap.items() if v == 640}
def secondary_pad(ref, num, net):
    if ref == 'T3': return int(num) >= 8
    if ref == 'U3': return int(num) >= 9
    if ref in ('U9', 'U14'): return num in ('1', '2')
    return net in SEC or (ref == 'CY4' and net == '$2N4243')
def dims(ref, th):
    w = world_rect(comps[ref], th); return q(w[2] - w[0] + SPACE), q(w[3] - w[1] + SPACE)
def pad_rect(ref):  # local bbox of THT pads (what a THT part occupies on the bottom side)
    xs, ys = [], []
    for _, px, py, _, sx, sy, t in comps[ref]['pads']:
        if t in ('thru_hole', 'np_thru_hole'):
            xs += [px - sx / 2, px + sx / 2]; ys += [py - sy / 2, py + sy / 2]
    if xs:  # screw / keepout areas of a THT part also block the bottom side
        for k in comps[ref]['keepouts']: xs += [k[0], k[2]]; ys += [k[1], k[3]]
    return (min(xs) - 0.25, min(ys) - 0.25, max(xs) + 0.25, max(ys) + 0.25) if xs else None
HOTSET = {'U6', 'U2', 'Q4', 'D7', 'R89', 'R53', 'HS4', 'HS2', 'BLOCK_HS1', 'BLOCK_HS3'}
EDGESET = {'J1', 'J2', 'J6', 'J7', 'CN1', 'CN4', 'CN6', 'CN5', 'CN2', 'CN3', 'CN8'}
def can_bottom(ref):
    p = comps[ref]
    if zone_of[ref] == 'Barrier_Straddle' or ref in HOTSET or ref in EDGESET: return False
    if any(t != 'smd' for *_, t in p['pads']): return False
    return not any(vmap.get(pd[3], 0) == 340 for pd in p['pads'] if pd[3])
# barrier orientation: secondary pins to +x
bth = {}
for ref in zones[BZ]['refs']:
    for th in (0, 90, 180, 270):
        sec = [rot_pt(px, py, th)[0] for num, px, py, net, *_ in comps[ref]['pads'] if (net or ref == 'T3') and secondary_pad(ref, num, net)]
        pri = [rot_pt(px, py, th)[0] for num, px, py, net, *_ in comps[ref]['pads'] if (net or ref == 'T3') and not secondary_pad(ref, num, net)]
        if sec and pri and min(sec) > max(pri): bth[ref] = th; break
assert len(bth) == len(zones[BZ]['refs']), bth

ZD = {'Z1_ACInput_EMI': 'M', 'Z2_Heater': 'M', 'Z3_Rectifier_Bus': 'M', 'Z4_IPM_Motor': 'M', 'Z5_FlybackPrimary': 'M',
      'PE_Terminals': 'P', 'Z6_IsolatedSecondary': 'S', BZ: 'B', 'Z7_LowVoltagePower': 'L', 'Z8_MCU_Analog': 'A'}
EDGE = ['J1', 'J2', 'J6', 'J7', 'CN1', 'CN4', 'CN6', 'CN5', 'CN2', 'CN3', 'CN8']
area = collections.Counter(); flex = collections.Counter(); mind = collections.Counter(); maxd = collections.Counter()
for r, p in comps.items():
    w, h = dims(r, bth.get(r, 0)); z = zone_of[r]
    if can_bottom(r): flex[z] += w * h
    elif r.startswith('BLOCK_'):
        # member bodies are solid and the rest of the plate counts fully (half when the plate may stick out past the board edge)
        core = sum(q(b[2] - b[0] + SPACE) * q(b[3] - b[1] + SPACE) for b in comps[r]['core'])
        rest = max(0, w * h - core) * (0.5 if comps[r]['overhang'] else 1.0)   # 12-05: full plate (tall parts may not go under it; the low-profile SMD under it are counted on their own)
        area[z] += core + int(rest)
    elif w * h > q(20.0) * q(20.0): area[z] += int(w * h * FILL / 0.9)   # big bodies (bus electrolytics, magnetics) pack like solid blocks: fill 0.9
    else: area[z] += w * h
    if r.startswith('BLOCK_') and comps[r]['overhang']:   # the plate may leave the zone over the board edge: size by the members
        cb = comps[r]['core']; w = q(max(b[2] for b in cb) - min(b[0] for b in cb) + SPACE); h = q(max(b[3] for b in cb) - min(b[1] for b in cb) + SPACE)
    mind[z] = max(mind[z], min(w, h)); maxd[z] = max(maxd[z], max(w, h))
print('top-fixed area', sum(area.values()) / Q / Q, 'flexible SMD area', sum(flex.values()) / Q / Q)
# ---------------- Stage A
A = cp_model.CpModel(); Z = {}; NEED = {}; AREA_VAR = {}
for z in ZD:
    x0 = A.new_int_var(X0, X1, z + 'x0'); y0 = A.new_int_var(Y0, Y1, z + 'y0')
    w = A.new_int_var(0, X1 - X0, z + 'w'); h = A.new_int_var(0, Y1 - Y0, z + 'h')
    x1 = A.new_int_var(X0, X1, z + 'x1'); y1 = A.new_int_var(Y0, Y1, z + 'y1')
    A.add(x1 == x0 + w); A.add(y1 == y0 + h)
    Z[z] = dict(x0=x0, y0=y0, x1=x1, y1=y1, w=w, h=h)
    if z == BZ:
        bw = max(dims(r, bth[r])[0] for r in zones[BZ]['refs']); bh = sum(dims(r, bth[r])[1] for r in zones[BZ]['refs']) + q(1.0) * len(zones[BZ]['refs'])
        A.add(w == bw); A.add(h >= bh)
    else:
        ar = A.new_int_var(0, (X1 - X0) * (Y1 - Y0), z + 'area')
        A.add_multiplication_equality(ar, [w, h])
        NEED[z] = max(int((area[z] + 0.25 * flex[z]) / FZ.get(z, FILL)), int(0.9 * flex[z] / FZ.get(z, FILL))); AREA_VAR[z] = ar
        A.add(ar >= NEED[z])
        # zones whose big IC needs its decoupling / filter parts beside the pin rows get room on both axes
        # (+ high-voltage parts keep 1.7 mm from zone edges facing other domains, on both sides)
        side_room = q({'Z4_IPM_Motor': float(os.environ.get('Z4_ROOM', 4.0))}.get(z, 3.4 if ZD[z] in ('M', 'P') else 0.0))
        A.add(w >= mind[z] + side_room); A.add(h >= mind[z] + side_room)
        if z == 'Z3_Rectifier_Bus':
            # the four bus electrolytics sit 2 x 2 (the heatsink block is the zone's longest part now, not the rule's subject)
            ec = max(max(dims(r, 0)) for r in comps if r.startswith('EC') and zone_of[r] == z)
            A.add(w >= 2 * ec + q(2)); A.add(h >= 2 * ec + q(2))
        A.add(2 * w <= 5 * h); A.add(2 * h <= 5 * w)
        block = [r for r in comps if r.startswith('BLOCK_') and zone_of[r] == z]
        if block:
            # a heatsink plate blocks every tall part (THT / big bodies), so beside the plate there must be a strip as wide
            # as the zone's narrowest-fitting tall part (12-05: Z4 62 x 44.5 held the 60.5 x 40.5 plate but not CN1 / C7)
            bw_, bh_ = dims(block[0], 0); others = [r for r in comps if zone_of[r] == z and tall(r) and r != block[0] and not can_bottom(r)]
            if others:
                strip = max(min(dims(r, 0)) for r in others)
                beside = [A.new_bool_var(z + f'beside{k}') for k in range(4)]   # long side horizontal + strip below / beside, or rotated
                A.add(w >= max(bw_, bh_) + strip).only_enforce_if(beside[0]); A.add(h >= min(bw_, bh_)).only_enforce_if(beside[0])
                A.add(h >= min(bw_, bh_) + strip).only_enforce_if(beside[1]); A.add(w >= max(bw_, bh_)).only_enforce_if(beside[1])
                A.add(h >= max(bw_, bh_) + strip).only_enforce_if(beside[2]); A.add(w >= min(bw_, bh_)).only_enforce_if(beside[2])
                A.add(w >= min(bw_, bh_) + strip).only_enforce_if(beside[3]); A.add(h >= max(bw_, bh_)).only_enforce_if(beside[3])
                A.add_bool_or(beside)
        big = A.new_bool_var(z + 'bigw'); A.add(w >= maxd[z]).only_enforce_if(big); A.add(h >= maxd[z]).only_enforce_if(big.Not())
S, B = Z['Z6_IsolatedSecondary'], Z[BZ]
A.add(S['x1'] == X1); A.add(S['y1'] == Y1); A.add(B['x1'] == S['x0']); A.add(B['y1'] == Y1)
for z in ZD:   # nothing but the secondary / PE zones may sit on the secondary side (right) of the barrier band
    if ZD[z] in ('M', 'L', 'A'):
        left_of_band = A.new_bool_var(z + 'leftband'); above_band = A.new_bool_var(z + 'aboveband')
        A.add(Z[z]['x1'] <= B['x1']).only_enforce_if(left_of_band); A.add(Z[z]['y1'] + q(6.0) <= B['y0']).only_enforce_if(above_band)
        A.add_bool_or([left_of_band, above_band])
def gap(a, b):
    s = {ZD[a], ZD[b]}
    if s in ({'S', 'B'}, {'S', 'P'}, {'B', 'P'}): return 0.0
    if 'S' in s or 'B' in s: return 6.0
    if s in ({'M', 'L'}, {'M', 'A'}, {'M', 'P'}): return 3.0
    return 0.0
zl = list(ZD)
for i in range(len(zl)):
    for j in range(i + 1, len(zl)):
        a, b = zl[i], zl[j]; g = q(gap(a, b))
        if {a, b} in ({'Z8_MCU_Analog', 'Z5_FlybackPrimary'}, {'Z8_MCU_Analog', 'Z2_Heater'}): g = max(g, q(5))
        P, R = Z[a], Z[b]
        gl = [g] * 4
        if b == BZ or a == BZ:  # primary zones may sit directly left of the barrier band (its left half is primary)
            o = a if b == BZ else b
            if ZD[o] != 'S': 
                if b == BZ: gl[0] = 0  # a left of B
                else: gl[1] = 0
        l = [A.new_bool_var(f's{a}{b}{k}') for k in range(4)]
        A.add(P['x1'] + gl[0] <= R['x0']).only_enforce_if(l[0]); A.add(R['x1'] + gl[1] <= P['x0']).only_enforce_if(l[1])
        A.add(P['y1'] + g <= R['y0']).only_enforce_if(l[2]); A.add(R['y1'] + g <= P['y0']).only_enforce_if(l[3])
        A.add_bool_or(l)
for z in {zone_of[c] for c in EDGE}:
    l = [A.new_bool_var(z + f'edge{k}') for k in range(4)]
    A.add(Z[z]['x0'] == X0).only_enforce_if(l[0]); A.add(Z[z]['x1'] == X1).only_enforce_if(l[1])
    A.add(Z[z]['y0'] == Y0).only_enforce_if(l[2]); A.add(Z[z]['y1'] == Y1).only_enforce_if(l[3]); A.add_bool_or(l)
# connector groups (rules/placement_constraints.json): every zone holding members of a group touches the group's edge,
# and that zone is long enough along the edge for its members laid side by side (long axis parallel to the edge)
CONSTRAINTS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../rules/placement_constraints.json')
if os.path.exists(CONSTRAINTS_FILE) and os.environ.get('EDGE_LENGTH', '1') == '1':
    constraint_data = json.load(open(CONSTRAINTS_FILE, encoding='utf-8'))
    edge_groups = [(g['name'], g['refs'], g.get('min_pitch_mm', 0.0)) for g in constraint_data['groups']] + \
                  [(r, [r], 0.0) for r in constraint_data['single_edge']]
    # edge length actually free on each board edge: mounting-hole keepouts (2.94 mm hole + 8 mm) that sit on that edge
    # are subtracted from the zone's side (H4 sits in the middle of the right edge, not in a corner)
    HOLE_BOX = q(2.94 + 8.0)
    def hole_overlap(z, k):
        """CP-SAT expression: length of zone z's side on board edge k (0 left 1 right 2 top 3 bottom) covered by hole keepouts"""
        total = []
        for hname, hp in holes.items():
            hx, hy = q(hp['x']), q(hp['y'])
            near = {0: hx - HOLE_BOX // 2 <= X0 + q(1.0), 1: hx + HOLE_BOX // 2 >= X1 - q(1.0),
                    2: hy - HOLE_BOX // 2 <= Y0 + q(1.0), 3: hy + HOLE_BOX // 2 >= Y1 - q(1.0)}[k]
            if not near: continue
            a, b = (hy - HOLE_BOX // 2, hy + HOLE_BOX // 2) if k in (0, 1) else (hx - HOLE_BOX // 2, hx + HOLE_BOX // 2)
            z0, z1 = (Z[z]['y0'], Z[z]['y1']) if k in (0, 1) else (Z[z]['x0'], Z[z]['x1'])
            low = A.new_int_var(min(X0, Y0) - HOLE_BOX, max(X1, Y1) + HOLE_BOX, ''); A.add_max_equality(low, [z0, a])
            high = A.new_int_var(min(X0, Y0) - HOLE_BOX, max(X1, Y1) + HOLE_BOX, ''); A.add_min_equality(high, [z1, b])
            overlap = A.new_int_var(0, HOLE_BOX, f'{z}{hname}ov{k}'); A.add_max_equality(overlap, [0, high - low])
            total.append(overlap)
        return sum(total) if total else 0
    edge_need = collections.defaultdict(list)   # (zone, edge) -> [need * bool]: groups that pick the same edge add up
    for name, refs, pitch in edge_groups:
        g = [A.new_bool_var(f'{name}edge{k}') for k in range(4)]; A.add_exactly_one(g)
        for z in sorted({zone_of[r] for r in refs}):
            members = [r for r in refs if zone_of[r] == z]
            need = sum(max(max(dims(r, 0)) + q(1.0), q(pitch)) for r in members)
            depth = max(min(dims(r, 0)) for r in members)
            A.add(Z[z]['x0'] == X0).only_enforce_if(g[0]); A.add(Z[z]['x1'] == X1).only_enforce_if(g[1])
            A.add(Z[z]['y0'] == Y0).only_enforce_if(g[2]); A.add(Z[z]['y1'] == Y1).only_enforce_if(g[3])
            for k in (0, 1): A.add(Z[z]['w'] >= depth).only_enforce_if(g[k])
            for k in (2, 3): A.add(Z[z]['h'] >= depth).only_enforce_if(g[k])
            for k in range(4): edge_need[(z, k)].append(need * g[k])
            print(f'  edge group {name:16s} zone {z:22s} needs {need / Q:.1f} mm of edge')
    for (z, k), needs in edge_need.items():
        side = Z[z]['h'] if k in (0, 1) else Z[z]['w']
        A.add(side - hole_overlap(z, k) >= sum(needs))
# zone connectivity
nets = collections.defaultdict(set)
for r, p in comps.items():
    for pad in p['pads']:
        if pad[3]: nets[pad[3]].add(r)
GLOBAL = {'PGND', 'SGND', '+5V', '+15V', '+24V', 'MCU_+15V', 'PE'}
conn = collections.Counter()
for n, refs in nets.items():
    zs = sorted({zone_of[r] for r in refs})
    if len(zs) < 2: continue
    w = 1 if n in GLOBAL else 4
    for i in range(len(zs)):
        for j in range(i + 1, len(zs)): conn[(zs[i], zs[j])] += w
# locked pin pairs that still cross zones (only pairs with a barrier part are left after apply_lock_zone_rule.py):
# pull the two zones together by the pair weight, and the zone of a barrier part's partner must touch the band on the
# partner's side (primary zones: left side of the band or directly above it, overlapping it by >= BAND_OVERLAP mm)
BAND_OVERLAP = q(12.0)
barrier_partner_zones = set()
if os.path.exists(CONSTRAINTS_FILE):
    for p in json.load(open(CONSTRAINTS_FILE, encoding='utf-8'))['pairs']:
        za, zb = zone_of[p['a'].split('.')[0]], zone_of[p['b'].split('.')[0]]
        if za == zb: continue
        conn[tuple(sorted((za, zb)))] += max(1, p['weight'] // 10)
        if p['weight'] >= 20 and BZ in (za, zb):
            other = zb if za == BZ else za
            if ZD[other] not in ('S', 'P'): barrier_partner_zones.add(other)
for z in sorted(barrier_partner_zones):
    left, above = A.new_bool_var(z + 'bandleft'), A.new_bool_var(z + 'bandabove')
    A.add(Z[z]['x1'] == B['x0']).only_enforce_if(left)
    A.add(Z[z]['y1'] >= B['y0'] + BAND_OVERLAP).only_enforce_if(left); A.add(Z[z]['y0'] <= B['y1'] - BAND_OVERLAP).only_enforce_if(left)
    A.add(Z[z]['y1'] + q(6.0) == B['y0']).only_enforce_if(above)
    A.add(Z[z]['x1'] >= B['x0'] + BAND_OVERLAP).only_enforce_if(above); A.add(Z[z]['x0'] <= B['x1'] - BAND_OVERLAP).only_enforce_if(above)
    A.add_bool_or([left, above])
    print(f'  {z} must touch the barrier band (locked to a barrier part)')
# block adjacency (engineering): the IPM control pin row talks to the MCU over 6 PWM + VFO / CIN / VOT lines; CP10 (Z4 at
# the top edge, MCU at the bottom, ~100 mm apart) left 3 PWM nets unrouted. Zones listed here share a side of >= mm,
# separated only by their normal domain gap.
ADJACENT = [('Z4_IPM_Motor', 'Z8_MCU_Analog', float(os.environ.get('ADJ_MM', 15.0)))] if os.environ.get('ADJACENT', '1') == '1' else []
# rule 6 (12-05, P22): the heater triac U6 sits on the IPM heatsink inside Z4, so the heater zone must touch Z4
if 'BLOCK_HS1' in comps and os.environ.get('ADJACENT', '1') == '1': ADJACENT.append(('Z2_Heater', 'Z4_IPM_Motor', float(os.environ.get('ADJ_HEATER_MM', 20.0))))
for a, b, overlap_mm in ADJACENT:
    P, R = Z[a], Z[b]; g = q(gap(a, b)); ov = q(overlap_mm)
    l = [A.new_bool_var(f'adj{a}{b}{k}') for k in range(4)]; A.add_exactly_one(l)
    A.add(P['x1'] + g == R['x0']).only_enforce_if(l[0]); A.add(R['x1'] + g == P['x0']).only_enforce_if(l[1])
    A.add(P['y1'] + g == R['y0']).only_enforce_if(l[2]); A.add(R['y1'] + g == P['y0']).only_enforce_if(l[3])
    for k in (0, 1): A.add(P['y1'] >= R['y0'] + ov).only_enforce_if(l[k]); A.add(R['y1'] >= P['y0'] + ov).only_enforce_if(l[k])
    for k in (2, 3): A.add(P['x1'] >= R['x0'] + ov).only_enforce_if(l[k]); A.add(R['x1'] >= P['x0'] + ov).only_enforce_if(l[k])
    print(f'  {a} and {b} share a side of >= {overlap_mm} mm')
obj = []
for (a, b), w in conn.items():
    dx = A.new_int_var(0, 2 * (X1 - X0), f'dx{a}{b}'); dy = A.new_int_var(0, 2 * (Y1 - Y0), f'dy{a}{b}')
    ca = Z[a]['x0'] + Z[a]['x1']; cb = Z[b]['x0'] + Z[b]['x1']; A.add_abs_equality(dx, ca - cb)
    ca = Z[a]['y0'] + Z[a]['y1']; cb = Z[b]['y0'] + Z[b]['y1']; A.add_abs_equality(dy, ca - cb)
    obj.append(w * (dx + dy))
A.minimize(sum(obj))
import os
FP = os.environ.get('FLOORPLAN'); ONLY = os.environ.get('ONLY')
sv = cp_model.CpSolver(); sv.parameters.random_seed = int(os.environ.get('STAGE_A_SEED', 0)); sv.parameters.max_time_in_seconds = float(os.environ.get('STAGE_A_SECONDS', 60)) if not FP else 0.01; sv.parameters.num_workers = os.cpu_count() or 8
st = sv.solve(A) if not FP else cp_model.FEASIBLE; print('stageA', 'from file' if FP else sv.status_name(st))
if st not in (cp_model.OPTIMAL, cp_model.FEASIBLE): sys.exit(2)
if not FP and not os.environ.get('NO_GROW'):
    # 12-05 (qogir): the connection objective alone hands each zone only its estimated minimum area and leaves the
    # rest of the board to nobody. Phase 2 keeps the connection cost within GROW_TOLERANCE of the optimum and gives
    # the free space out: first maximise the smallest area / need ratio (every zone gets the same relative margin),
    # then, with that ratio held, maximise the total zone area (what is left goes to whichever zone can take it).
    best = sv.objective_value; tol = float(os.environ.get('GROW_TOLERANCE', 0.05))
    A.add(sum(obj) <= int(best * (1 + tol)))
    def keep_hint():
        A.clear_hints()
        for v in [Z[z][k] for z in ZD for k in ('x0', 'y0', 'w', 'h')]: A.add_hint(v, sv.value(v))
    ratio = A.new_int_var(0, 4000, 'area_need_ratio_permille')
    for z, ar in AREA_VAR.items(): A.add(1000 * ar >= ratio * NEED[z])
    keep_hint(); A.maximize(ratio); st = sv.solve(A); print('stageA grow ratio', sv.status_name(st), sv.value(ratio) / 1000)
    if st in (cp_model.OPTIMAL, cp_model.FEASIBLE):
        A.add(ratio >= sv.value(ratio)); keep_hint(); A.maximize(sum(AREA_VAR.values())); st2 = sv.solve(A)
        print('stageA grow total', sv.status_name(st2), sum(sv.value(v) for v in AREA_VAR.values()) / Q / Q, 'mm2')
ZR = {z: tuple(sv.value(Z[z][k]) for k in ('x0', 'y0', 'x1', 'y1')) for z in ZD} if not FP else {z: tuple(q(v) for v in r) for z, r in json.load(open(FP))['zones_mm'].items()}
for z, r in ZR.items(): print(f'  {z:22s} x {r[0]/Q:7.1f}-{r[2]/Q:7.1f}  y {r[1]/Q:7.1f}-{r[3]/Q:7.1f}  topfixed fill {area[z]/((r[2]-r[0])*(r[3]-r[1])):.2f} flex {flex[z]/((r[2]-r[0])*(r[3]-r[1])):.2f}')
json.dump({'zones_mm': {z: [v / Q for v in r] for z, r in ZR.items()}}, open(out_path.replace('.json', '_floorplan.json'), 'w'), indent=1)
if os.environ.get('STAGE_A_ONLY'): sys.exit(0)

# ---------------- Stage B: per zone packing
PADCLEAR = os.environ.get('PADCLEAR', '1') == '1'
CLEAR_MARGIN = 0.2  # covers the 0.1 mm grid and pad-shape approximations
CLASS_CLEARANCE = {**{n: 3.0 for n in ('AC_L', '$2N4377', 'AC_N', 'PL', 'PN', 'PL1', 'HEAT_L', 'HEAT_N', 'PE')},
                   **{n: 2.5 for n in ('VBUS1', 'U', 'V', 'W', '$2N4276')}}
def part_nets(r): return {pd[3] for pd in comps[r]['pads'] if pd[3]}
def pair_clearance(a, b):
    """largest net-class clearance needed between any two different nets of parts a and b"""
    na, nb = part_nets(a), part_nets(b); best = 0.0
    for x in na:
        for y in nb:
            if x != y: best = max(best, CLASS_CLEARANCE.get(x, 0.2), CLASS_CLEARANCE.get(y, 0.2))
    return best
def tht(r): return any(t != 'smd' for *_, t in comps[r]['pads'])
def all_pad_rect(r):
    xs, ys = [], []
    for _, px, py, _, sx, sy, t in comps[r]['pads']:
        xs += [px - sx / 2, px + sx / 2]; ys += [py - sy / 2, py + sy / 2]
    return (min(xs), min(ys), max(xs), max(ys))
zc = {z: ((r[0] + r[2]) / 2, (r[1] + r[3]) / 2) for z, r in ZR.items()}
def dom(ref):
    vs = {vmap.get(p[3], 0) for p in comps[ref]['pads'] if p[3]}
    return 'S' if 640 in vs else ('M' if 340 in vs else 'L')
HOT = {'U6', 'U2', 'Q4', 'D7', 'R89', 'R53', 'HS4', 'HS2', 'BLOCK_HS1', 'BLOCK_HS3'}
NEAR = [(c, 'U1', 2.0) for c in ['C10', 'C28', 'C29', 'C30', 'C31', 'C18', 'C19', 'C20', 'C11', 'C9']] + \
       [(c, 'U2', 2.0) for c in ['C1', 'C2', 'C3', 'C4', 'C5', 'C6']] + [(c, 'U2', 3.0) for c in ['R9', 'R10', 'R18']] + \
       [('HS4', 'Q4', 1.0), ('HS2', 'D7', 1.0)]
result = {}
for z in ZD:
    if ONLY and z not in ONLY.split(','): continue
    refs = [r for r in comps if zone_of[r] == z]
    zx0, zy0, zx1, zy1 = ZR[z]
    m = cp_model.CpModel(); V = {}
    for r in refs:
        if z == BZ:
            w0, h0 = dims(r, bth[r]); w1, h1 = w0, h0; rot = m.new_constant(0)
        else:
            w0, h0 = dims(r, 0); w1, h1 = h0, w0; rot = m.new_bool_var(r + 'rot')
        x = m.new_int_var(zx0, zx1, r + 'x'); y = m.new_int_var(zy0, zy1, r + 'y')
        xe = m.new_int_var(zx0, zx1, r + 'xe'); ye = m.new_int_var(zy0, zy1, r + 'ye')
        m.add(xe == x + w0 + (w1 - w0) * rot); m.add(ye == y + h0 + (h1 - h0) * rot)
        if can_bottom(r):
            bot = m.new_bool_var(r + 'bottom')
            ix = m.new_optional_interval_var(x, w0 + (w1 - w0) * rot, xe, bot.Not(), r + 'ix'); iy = m.new_optional_interval_var(y, h0 + (h1 - h0) * rot, ye, bot.Not(), r + 'iy')
            bx = m.new_optional_interval_var(x, w0 + (w1 - w0) * rot, xe, bot, r + 'bx'); by = m.new_optional_interval_var(y, h0 + (h1 - h0) * rot, ye, bot, r + 'by')
        else:
            bot = m.new_constant(0)
            ix = m.new_interval_var(x, w0 + (w1 - w0) * rot, xe, r + 'ix'); iy = m.new_interval_var(y, h0 + (h1 - h0) * rot, ye, r + 'iy')
            pr = pad_rect(r); bx = by = None
            if pr is not None:  # THT pins on the bottom side
                lx0, ly0, lx1, ly1 = pr; cx0, cy0, cx1, cy1 = comps[r]['rect']
                th0 = bth[r] if z == BZ else 0
                if z == BZ:
                    rr = world_rect(dict(rect=pr), th0); cr = world_rect(comps[r], th0)
                    ox, oy = q(rr[0] - cr[0] + SPACE / 2), q(rr[1] - cr[1] + SPACE / 2); pw, ph = q(rr[2] - rr[0]), q(rr[3] - rr[1])
                    bx = m.new_interval_var(x + ox, pw, x + ox + pw, r + 'bx'); by = m.new_interval_var(y + oy, ph, y + oy + ph, r + 'by')
                else:
                    r0 = world_rect(dict(rect=pr), 0); c0 = world_rect(comps[r], 0); r9 = world_rect(dict(rect=pr), 90); c9 = world_rect(comps[r], 90)
                    ox = q(r0[0] - c0[0] + SPACE / 2) + (q(r9[0] - c9[0] + SPACE / 2) - q(r0[0] - c0[0] + SPACE / 2)) * rot
                    oy = q(r0[1] - c0[1] + SPACE / 2) + (q(r9[1] - c9[1] + SPACE / 2) - q(r0[1] - c0[1] + SPACE / 2)) * rot
                    pw = q(r0[2] - r0[0]) + (q(r9[2] - r9[0]) - q(r0[2] - r0[0])) * rot
                    ph = q(r0[3] - r0[1]) + (q(r9[3] - r9[1]) - q(r0[3] - r0[1])) * rot
                    bxs = m.new_int_var(zx0 - 200, zx1 + 200, r + 'bxs'); bys = m.new_int_var(zy0 - 200, zy1 + 200, r + 'bys')
                    bxe = m.new_int_var(zx0 - 200, zx1 + 400, r + 'bxe'); bye = m.new_int_var(zy0 - 200, zy1 + 400, r + 'bye')
                    m.add(bxs == x + ox); m.add(bys == y + oy); m.add(bxe == bxs + pw); m.add(bye == bys + ph)
                    bx = m.new_interval_var(bxs, pw, bxe, r + 'bx'); by = m.new_interval_var(bys, ph, bye, r + 'by')
        cx2 = m.new_int_var(2 * zx0, 2 * zx1, r + 'cx2'); cy2 = m.new_int_var(2 * zy0, 2 * zy1, r + 'cy2')
        m.add(cx2 == x + xe); m.add(cy2 == y + ye)
        V[r] = dict(x=x, y=y, xe=xe, ye=ye, ix=ix, iy=iy, bx=bx, by=by, bot=bot, rot=rot, cx2=cx2, cy2=cy2, w0=w0, h0=h0)
        if z == BZ:  # centred on the band centre line
            m.add(cx2 >= zx0 + zx1 - q(2.0)); m.add(cx2 <= zx0 + zx1 + q(2.0))
    IX = [V[r]['ix'] for r in refs]; IY = [V[r]['iy'] for r in refs]
    BXl = [V[r]['bx'] for r in refs if V[r]['bx'] is not None]; BYl = [V[r]['by'] for r in refs if V[r]['by'] is not None]
    for h, p in holes.items():
        s = q(2.94 + 8.0); hx, hy = q(p['x']) - s // 2, q(p['y']) - s // 2
        if hx < zx1 and hx + s > zx0 and hy < zy1 and hy + s > zy0:
            IX.append(m.new_fixed_size_interval_var(hx, s, h + 'ix')); IY.append(m.new_fixed_size_interval_var(hy, s, h + 'iy'))
            BXl.append(m.new_fixed_size_interval_var(hx, s, h + 'bx')); BYl.append(m.new_fixed_size_interval_var(hy, s, h + 'by'))
    m.add_no_overlap_2d(IX, IY); m.add_no_overlap_2d(BXl, BYl)
    def sep(a, b, d):
        g = q(d); l = [m.new_bool_var(f'{a}{b}{k}') for k in range(4)]
        m.add(V[a]['xe'] + g <= V[b]['x']).only_enforce_if(l[0]); m.add(V[b]['xe'] + g <= V[a]['x']).only_enforce_if(l[1])
        m.add(V[a]['ye'] + g <= V[b]['y']).only_enforce_if(l[2]); m.add(V[b]['ye'] + g <= V[a]['y']).only_enforce_if(l[3]); m.add_bool_or(l)
    puremains = [r for r in refs if all(vmap.get(p[3], 0) == 340 or not p[3] for p in comps[r]['pads']) and dom(r) == 'M']
    lv = [r for r in refs if dom(r) == 'L']
    for a in puremains:
        for b in lv: sep(a, b, 2.5)
    for a in refs:
        for b in refs:
            if a in HOT and b.startswith('EC'): sep(a, b, 5.0)
    # net-class pad clearance between parts (same rule numbers as the routing net classes)
    if PADCLEAR:
        PB = {}
        for r in refs:
            ths = (bth[r], bth[r]) if z == BZ else (0, 90)
            lr = all_pad_rect(r); w0r = world_rect(dict(rect=lr), ths[0]); c0 = world_rect(comps[r], ths[0])
            w9r = world_rect(dict(rect=lr), ths[1]); c9 = world_rect(comps[r], ths[1]); rr = V[r]['rot']
            o0x, o9x = q(w0r[0] - c0[0] + SPACE / 2), q(w9r[0] - c9[0] + SPACE / 2)
            o0y, o9y = q(w0r[1] - c0[1] + SPACE / 2), q(w9r[1] - c9[1] + SPACE / 2)
            pw0, pw9, ph0, ph9 = q(w0r[2] - w0r[0]), q(w9r[2] - w9r[0]), q(w0r[3] - w0r[1]), q(w9r[3] - w9r[1])
            PB[r] = (V[r]['x'] + o0x + (o9x - o0x) * rr, V[r]['y'] + o0y + (o9y - o0y) * rr,
                     V[r]['x'] + o0x + pw0 + (o9x + pw9 - o0x - pw0) * rr, V[r]['y'] + o0y + ph0 + (o9y + ph9 - o0y - ph0) * rr)
        # high-voltage pads keep half their clearance inside the zone, so two neighbouring
        # high-voltage zones (gap 0) still end up a full clearance apart
        for r in refs:
            own = max([CLASS_CLEARANCE.get(n, 0.2) for n in part_nets(r)] + [0.2])
            if own >= 2.5:
                inset = q(own / 2 + CLEAR_MARGIN); px0, py0, px1, py1 = PB[r]
                for edge_value, expression, sign in ((zx0, px0, 1), (zy0, py0, 1), (zx1, px1, -1), (zy1, py1, -1)):
                    on_board_edge = min(abs(edge_value - v) for v in (X0, Y0, X1, Y1)) <= q(0.3)
                    if not on_board_edge:
                        m.add(sign * (expression - edge_value) >= inset)
        npairs = 0
        for i, a in enumerate(refs):
            for b in refs[i + 1:]:
                d = pair_clearance(a, b)
                if d <= SPACE: continue
                ax0, ay0, ax1, ay1 = PB[a]; bx0, by0, bx1, by1 = PB[b]; g = q(d + CLEAR_MARGIN)
                l = [m.new_bool_var(f'pc{a}{b}{k}') for k in range(4)]
                m.add(ax1 + g <= bx0).only_enforce_if(l[0]); m.add(bx1 + g <= ax0).only_enforce_if(l[1])
                m.add(ay1 + g <= by0).only_enforce_if(l[2]); m.add(by1 + g <= ay0).only_enforce_if(l[3])
                # two SMD parts on opposite sides cannot clash; a THT part clashes on both sides
                escape = []
                if not tht(a) and not tht(b) and (can_bottom(a) or can_bottom(b)):
                    differ = m.new_bool_var(f'pd{a}{b}'); m.add(V[a]['bot'] != V[b]['bot']).only_enforce_if(differ); escape = [differ]
                m.add_bool_or(l + escape); npairs += 1
        print(f'  {z}: {npairs} pad-clearance pairs')
    for a, b, d in NEAR:
        if a in V and b in V:
            lim = max(V[a]['w0'], V[a]['h0']) + max(V[b]['w0'], V[b]['h0']) + 2 * q(d)
            for k in ('cx2', 'cy2'):
                m.add(V[a][k] - V[b][k] <= lim); m.add(V[b][k] - V[a][k] <= lim)
    for c in EDGE:
        if c in V:
            l = [m.new_bool_var(c + f'e{k}') for k in range(4)]
            m.add(V[c]['x'] <= X0 + q(0.5)).only_enforce_if(l[0]); m.add(V[c]['xe'] >= X1 - q(0.5)).only_enforce_if(l[1])
            m.add(V[c]['y'] <= Y0 + q(0.5)).only_enforce_if(l[2]); m.add(V[c]['ye'] >= Y1 - q(0.5)).only_enforce_if(l[3]); m.add_bool_or(l)
    terms = []
    for n, nr in nets.items():
        inz = [r for r in nr if r in V]
        if not inz or len(nr) < 2: continue
        outside = [zc[zone_of[r]] for r in nr if r not in V and r in comps]
        if len(inz) + len(outside) < 2: continue
        w = 1 if (n in GLOBAL or len(nr) > 25) else 10
        lx = m.new_int_var(2 * X0, 2 * X1, n + 'lx'); hx = m.new_int_var(2 * X0, 2 * X1, n + 'hx')
        ly = m.new_int_var(2 * Y0, 2 * Y1, n + 'ly'); hy = m.new_int_var(2 * Y0, 2 * Y1, n + 'hy')
        for r in inz:
            m.add(lx <= V[r]['cx2']); m.add(hx >= V[r]['cx2']); m.add(ly <= V[r]['cy2']); m.add(hy >= V[r]['cy2'])
        for (ox, oy) in outside:
            ox2 = int(max(2 * X0, min(2 * X1, 2 * ox))); oy2 = int(max(2 * Y0, min(2 * Y1, 2 * oy)))
            m.add(lx <= ox2); m.add(hx >= ox2); m.add(ly <= oy2); m.add(hy >= oy2)
        terms.append(w * (hx - lx + hy - ly))
    m.minimize(sum(terms) + 20 * sum(V[r]['bot'] for r in refs if can_bottom(r)))
    s2 = cp_model.CpSolver(); s2.parameters.max_time_in_seconds = TB; s2.parameters.num_workers = 8
    st = s2.solve(m)
    print(f'stageB {z:22s} parts {len(refs):3d} {s2.status_name(st)} {s2.wall_time:.0f}s')
    if st not in (cp_model.OPTIMAL, cp_model.FEASIBLE):
        result[z] = None; continue
    for r in refs:
        rot = s2.value(V[r]['rot']); th = bth[r] if z == BZ else (90 if rot else 0)
        wr = world_rect(comps[r], th); x = s2.value(V[r]['x']) / Q; y = s2.value(V[r]['y']) / Q
        bot = s2.value(V[r]['bot'])
        result[r] = dict(cx=round(s2.value(V[r]['cx2']) / 2 / Q, 3), cy=round(s2.value(V[r]['cy2']) / 2 / Q, 3), rot=th, side='B' if bot else 'F', zone=z,
                         x=round(x + SPACE / 2 - wr[0], 4), y=round(y + SPACE / 2 - wr[1], 4))
MERGE = os.environ.get('MERGE')
if MERGE:
    old = json.load(open(MERGE)); old['parts'].update({k: v for k, v in result.items() if k in comps}); old['failed_zones'] = [z for z in old.get('failed_zones', []) if z not in result or result.get(z) is not None and z in result]
    old['failed_zones'] = [z for z in old['failed_zones'] if result.get(z, 1) is None]; json.dump(old, open(out_path, 'w'), indent=1); print('merged', out_path); sys.exit(0)
json.dump({'zones_mm': {z: [v / Q for v in r] for z, r in ZR.items()}, 'parts': {k: v for k, v in result.items() if k in comps},
           'failed_zones': [z for z, v in result.items() if v is None]}, open(out_path, 'w'), indent=1)
print('wrote', out_path)
