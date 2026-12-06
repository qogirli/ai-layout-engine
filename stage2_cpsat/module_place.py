"""Stage 3 placement: functional blocks first (OR-Tools CP-SAT, pin-level objective).

Same zones / floorplan / legality rules as cpsat_two_stage_place.py (no overlap top and bottom,
holes, net-class pad clearances, high-voltage zone inset, bottom only for low-voltage SMD,
barrier parts centred on the band), but the objective now works on PAD positions:
  - power loops listed in LOOPS (flyback primary, RCD clamp, gate drive, current sense, aux
    rectifiers, buck) pulled tight, weight LOOP_WEIGHT,
  - every decoupling / bootstrap / filter capacitor pulled to the IC pins it serves (found from
    the netlist), weight DECAP_WEIGHT,
  - all other small nets: half-perimeter wire length over pads.
Parts may rotate 0/90/180/270 and (low-voltage SMD) flip to the bottom; a bottom part's
footprint is mirrored in local y (checked against KiCad pad positions of cand_CP5: error 0.01 mm).
Zones of one voltage domain are solved together (GROUPS) and may borrow free space from touching zones of the same domain
(zone = union of rectangles); pads of already-solved groups are fixed points,
pads in zones not solved yet are pulled to that zone's centre.
usage: python module_place.py floorplan.json out.json [seconds per zone]"""
import sys, os, json, math, collections
here = os.path.dirname(os.path.abspath(__file__))
floorplan_path, OUT_PATH = sys.argv[1], sys.argv[2]
SECONDS = float(sys.argv[3]) if len(sys.argv) > 3 else 120
sys.argv = ['x', os.path.join(here, '../stage2_kicad/cand_O_original.kicad_pcb'), os.path.join(here, '../stage2_kicad/zones.json'),
            os.path.join(here, '../stage2_kicad/voltage_map_full.json'), '/tmp/_unused.json']
exec(open(os.path.join(here, 'cpsat_two_stage_place.py'), encoding='utf-8').read().split('# ---------------- Stage A')[0])

FLOORPLAN = json.load(open(floorplan_path))
# FLOORPLAN_PATCH (experiments): a JSON object whose keys replace those of the floorplan, e.g. {"zone_override": {}} to take T2 out of Z5
if os.environ.get('FLOORPLAN_PATCH'): FLOORPLAN.update(json.loads(os.environ['FLOORPLAN_PATCH']))
# zone_override {ref: zone}: a part whose home zone has no room is placed with another zone of the same voltage domain
# (run 6, diagnose_infeasible: T2 [THT 19.8 x 10.7 mm] has no place left in Z2 beside the fixed T1 / RL1 / R89 / R53)
for ref_, zone_ in FLOORPLAN.get('zone_override', {}).items():
    if ref_ in zone_of: zone_of[ref_] = zone_
# borrow {zone: [zones]} (sequential runs): the parts of a zone may also stand in the free space of these touching zones of the same voltage domain,
# BORROW_PENALTY per part (12-05: Z5 is the last high-voltage zone, T3 and T2 take most of it, while Z3 / Z4 keep gaps beside it); parts the
# earlier zones placed there are obstacles like in a joint solve
BORROW = FLOORPLAN.get('borrow', {})
# near_obstacle_mm (floorplan) / NEAR_OBSTACLE_MM (env), default 0 = off: the parts that earlier zones placed within this distance OUTSIDE the zone count as
# obstacles too, so the net-class clearance (and the 5 mm hot-part rule) holds across a zone boundary. Without it only the zone-edge inset keeps
# two neighbours apart (half the class clearance on each side, and only for high-voltage parts): with the inset off (Z5), or when the neighbour
# stands at its own boundary with a low-voltage pad, nothing does. 6.5 = the largest rule (5 mm hot part - electrolytic, + the placement margin)
NEAR_OBSTACLE_MM = float(os.environ.get('NEAR_OBSTACLE_MM', FLOORPLAN.get('near_obstacle_mm', 0)))
# a zone is a rectangle [x0, y0, x1, y1] or a rectilinear polygon given as a list of rectangles (12-05, qogir: plan zones
# as polygons); the extra rectangles become sub-zones "<zone>#2", "<zone>#3" that the zone's parts use without penalty
ZR, SUBZONES = {}, {}
for z, r in FLOORPLAN['zones_mm'].items():
    rects = r if isinstance(r[0], (list, tuple)) else [r]
    SUBZONES[z] = [z] + [f'{z}#{k + 1}' for k in range(1, len(rects))]
    for name, rect in zip(SUBZONES[z], rects): ZR[name] = tuple(q(v) for v in rect)
# isolation boundary as straight segments (L-shaped line around the secondary corner, 12-05): each barrier part straddles
# one segment, its primary pads >= ISOLATION / 2 on the primary side, its secondary pads inside the secondary rectangle
ISOLATION_PLAN = FLOORPLAN.get('isolation')
SEGMENT_OF = {r: seg for seg in ISOLATION_PLAN['segments'] for r in seg['refs']} if ISOLATION_PLAN else {}
for r in FLOORPLAN.get('edge_exempt', []):
    if r in EDGE: EDGE.remove(r)
# power-trunk feedback (rule C14, 12-05): 'fixed_parts' keep the position they have in 'fixed_from' (the trunk terminals,
# whose pads the high-current pours were routed to); 'trunk_keepouts' = rectangles per copper layer that the other parts
# must leave (pour corridors + clearance). F.Cu blocks top-side bodies, B.Cu blocks bottom bodies and THT pad clusters.
FANOUT_HALO = {r: float(FLOORPLAN.get('fanout_halo_mm', 1.0)) for r in FLOORPLAN.get('fanout_halo', [])}
# escape halo (12-05): free ring around a terminal so its pour can leave it (J7 was sealed by F1 and hole H1)
FANOUT_HALO.update({r: float(mm) for r, mm in FLOORPLAN.get('escape_halo_mm', {}).items()})
FIXED_PARTS = {}
# debug switches for infeasibility hunting (pipeline/diagnose_infeasible.py): DEBUG_OFF=holes,clearance,inset,edge switches whole rule
# families off; FEASIBILITY_ONLY=1 drops the objective so the solver stops at the first solution; SHOW_MEMBERS=1 prints the group's parts
DEBUG_OFF = {x for x in os.environ.get('DEBUG_OFF', '').split(',') if x}
# trunk-first loop (12-05): 'only_parts' = place just these (high-current trunk terminals); 'spacing' = extra pad-box gaps
# [refA, refB, mm] that the trunk router asked for where two trunks could not pass between those parts
def block_of(ref): return MEMBER_OF[ref][0] if ref in MEMBER_OF else ref
ONLY_PARTS = {block_of(r) for r in FLOORPLAN['only_parts']} if FLOORPLAN.get('only_parts') else None
SPACING = [(block_of(a), block_of(b), float(mm)) for a, b, mm in FLOORPLAN.get('spacing', []) if block_of(a) != block_of(b)]
if FLOORPLAN.get('fixed_parts'):
    source = json.load(open(os.path.join(os.path.dirname(os.path.abspath(floorplan_path)), FLOORPLAN['fixed_from'])))['parts']
    FIXED_PARTS = {r: source[r] for r in FLOORPLAN['fixed_parts'] if r in source}
TRUNK_KEEPOUTS = {layer: [tuple(q(v) for v in rect) for rect in rects] for layer, rects in FLOORPLAN.get('trunk_keepouts', {}).items()}
KEEPOUT_EXEMPT = set(FLOORPLAN.get('fixed_parts', [])) | set(FLOORPLAN.get('keepout_exempt', []))
# net-aware corridors (12-05, diagnose_infeasible: a part with a pad on a trunk net could not stand on that net's own corridor, so
# R93 / R94 ... had no place): 'trunk_keepouts_by_net' = {layer: {net: [rect]}}; a part may overlap the corridors of the trunk nets that
# its own pads are on and must leave the corridors of all other nets
TRUNK_KEEPOUTS_BY_NET = {layer: {net: [tuple(q(v) for v in rect) for rect in rects] for net, rects in per_net.items()}
                         for layer, per_net in FLOORPLAN.get('trunk_keepouts_by_net', {}).items()}
def union_rects(rects):
    """disjoint axis-aligned rectangles covering the union of the given ones (sweep over x slabs; no shapely needed here)"""
    rects = [r for r in rects if r[2] > r[0] and r[3] > r[1]]
    if not rects: return []
    xs = sorted({x for r in rects for x in (r[0], r[2])})
    out, open_runs = [], {}
    for x0, x1 in zip(xs, xs[1:]):
        merged = []
        for y0, y1 in sorted((r[1], r[3]) for r in rects if r[0] <= x0 and r[2] >= x1):
            if merged and y0 <= merged[-1][1]: merged[-1][1] = max(merged[-1][1], y1)
            else: merged.append([y0, y1])
        spans = {(y0, y1) for y0, y1 in merged}
        for span in list(open_runs):
            if span not in spans:
                out.append((open_runs.pop(span), span[0], x0, span[1]))
        for span in spans:
            open_runs.setdefault(span, x0)
    for span, start in open_runs.items(): out.append((start, span[0], xs[-1], span[1]))
    return out
# zones of one voltage domain are solved together and may lend free space to each other (zone = union of rectangles,
# i.e. a rectilinear polygon); different domains never share space
GROUPS = [[BZ], ['Z5_FlybackPrimary', 'Z3_Rectifier_Bus', 'Z4_IPM_Motor', 'Z2_Heater', 'Z1_ACInput_EMI'],
          ['Z8_MCU_Analog', 'Z7_LowVoltagePower'], ['Z6_IsolatedSecondary', 'PE_Terminals']]   # PE may sit next to the secondary
if os.environ.get('SEQUENTIAL'): GROUPS = [[z] for g in GROUPS for z in g]
if FLOORPLAN.get('order'):   # solve order along the energy flow (12-05): upstream zones first, so downstream parts see fixed pads
    rank = {z: k for k, z in enumerate(FLOORPLAN['order'])}
    GROUPS = sorted(GROUPS, key=lambda g: min(rank.get(z, 99) for z in g))
GROUPS = [[s_ for z in g if z in SUBZONES or (z == BZ and ISOLATION_PLAN) for s_ in SUBZONES.get(z, [z])] for g in GROUPS]
GROUPS = [g for g in GROUPS if g]
if os.environ.get('ONLY_ZONES'): GROUPS = [g for g in GROUPS if set(g) & set(os.environ['ONLY_ZONES'].split(','))]   # quick tests
BORROW_PENALTY = int(os.environ.get('BORROW_PENALTY', 1500))   # per part placed outside its home zone (objective units)
# pour corridors (trunk keepouts) are hard for the placer unless KEEPOUT_PENALTY > 0: then a part may overlap the corridor of a foreign
# trunk net at that cost per part and copper layer (objective units, 0.1 mm of wire at weight 1 each). 12-05 run 5: with hard corridors
# Z1 and Z2 have no solution (U5 / RL1, R93 / T4 / CX2): the trunk router on the finished board re-routes around the real parts.
KEEPOUT_PENALTY = int(os.environ.get('KEEPOUT_PENALTY', 0))
# INSET_OFF_ZONES=Z1_...,Z2_...: no zone-edge inset for the high-voltage parts of these zones. The inset (half the part's class clearance) is a reserve for
# the neighbours placed later; the clearance to every part already placed or fixed is kept either way. 12-05: with 17 fixed terminals Z1 of the 8:4 and
# 10:2 variants had no place left for four 1206 bleeder resistors until this reserve was dropped (diagnose_infeasible: needs holes + clearance + inset).
INSET_OFF_ZONES = set(filter(None, os.environ.get('INSET_OFF_ZONES', '').split(',')))
RESCUE_FIRST_ZONES = set(FLOORPLAN.get('rescue_first_zones', []))
INSET_OFF_ZONES |= set(FLOORPLAN.get('inset_off_zones', []))   # floorplan key: zones that never get the inset (12-05: Z5 is too full for it in every variant)
RESCUE_SECONDS = float(os.environ.get('RESCUE_SECONDS', 90))   # a zone without a first solution after the time limit: second try without the objective (0 = off)
soft_violations = []   # (ref, layer, 0/1 variable) of the group being built
corridor_overlaps = []   # [ref, layer, zone] of the parts that gave up a soft corridor (written to the result)
failed_status = {}   # zone -> CP-SAT status of a zone without a solution (INFEASIBLE = proven, UNKNOWN = no solution found in the time limit)
FORCE_TOP_PREFIX = ('LED', 'TP', 'SW', 'KEY', 'BUZ')            # must be visible / reachable
HOT = {'U6', 'U2', 'Q4', 'D7', 'R89', 'R53', 'HS4', 'HS2', 'BLOCK_HS1', 'BLOCK_HS3'}
GLOBAL = {'PGND', 'SGND', '+5V', '+15V', '+24V', 'MCU_+15V', 'PE'}
GROUND = {'PGND', 'SGND'}
SUPPLY = {'+5V', '+15V', 'MCU_+15V', '+24V', 'VISOUT', '+24V_OUT'}
CLASS_CLEARANCE = {**{n: 3.0 for n in ('AC_L', '$2N4377', 'AC_N', 'PL', 'PN', 'PL1', 'HEAT_L', 'HEAT_N', 'PE')},
                   **{n: 2.5 for n in ('VBUS1', 'U', 'V', 'W', '$2N4276', '$2N4299')}}   # $2N4299 = series bus-cap midpoint (~half bus voltage), 12-05
CLEAR_MARGIN = 0.2
LOOP_WEIGHT, DECAP_WEIGHT, NET_WEIGHT, IC_NET_WEIGHT, BOTTOM_PENALTY = 30, 15, 1, 3, 20

def pad_of(ref, net):
    return [num for num, px, py, n, *_ in comps[ref]['pads'] if n == net]
# power loops: (ref, pad, ref, pad)
LOOPS = [('Q4', '2', 'T3', '3'), ('D8', '2', 'T3', '3'), ('C53', '2', 'T3', '3'), ('D8', '1', 'C46', '1'),
         ('C46', '2', 'T3', '1'), ('R81', '1', 'C46', '1'), ('R82', '1', 'C46', '1'), ('R83', '1', 'C46', '1'),
         ('R81', '2', 'C46', '2'), ('R82', '2', 'C46', '2'), ('R83', '2', 'C46', '2'), ('C53', '1', 'R111', '2'),
         ('Q4', '3', 'R114', '2'), ('Q4', '3', 'R115', '2'), ('Q4', '3', 'R116', '2'), ('Q4', '3', 'R117', '2'),
         ('R107', '2', 'Q4', '1'), ('U8', '5', 'R107', '1'), ('U8', '3', 'R113', '1'), ('R113', '2', 'Q4', '3'),
         ('C57', '2', 'U8', '3'), ('U8', '4', 'R114', '1'), ('D11', '2', 'T3', '4'), ('D15', '1', 'T3', '6'),
         ('D15', '2', 'EC10', '1'), ('Q5', '2', 'L1', '1'), ('L1', '1', 'EC11', '1'), ('Q5', '3', 'EC10', '1'),
         ('D7', '1', 'T3', '8'), ('HS4', '1', 'Q4', '3'), ('HS2', None, 'D7', None)]
# (12-05: the bulk capacitors EC4/5/7/8 are no longer looped to the flyback T3 / R114: the flyback has its own input
# capacitor C46 for its switching loop; those 8 loops dragged the bus capacitors toward T3 and pushed the bridge BD1 to the
# far end of the rectifier zone, away from the mains input)
LOOPS += [('U2', '27', 'EC4', (pad_of('EC4', 'VBUS1') or [None])[0])]
LOOPS = [(*alias(ra, pa), *alias(rb, pb_)) for ra, pa, rb, pb_ in LOOPS]   # heatsink block members -> block pads

# decoupling / bootstrap / filter capacitors -> the IC pins they serve
def is_ic(ref): return ref[0] == 'U' or ref.startswith('BLOCK_')
pin_net = {(r, num): n for r, p in comps.items() for num, px, py, n, *_ in p['pads'] if n}
net_pins = collections.defaultdict(list)
for (r, num), n in pin_net.items(): net_pins[n].append((r, num))
def local_distance(ref, a, b):
    pa = {num: (px, py) for num, px, py, *_ in comps[ref]['pads']}
    return math.hypot(pa[a][0] - pa[b][0], pa[a][1] - pa[b][1])
DECAPS = []     # (cap, pad, [(ic, pin), ...]): cap pad pulled to the NEAREST candidate pin
COVERAGE = []   # (ic, pin, [(cap, pad), ...]): every IC supply pin pulled to its nearest capacitor
supply_caps = collections.defaultdict(list)
for cap, p in comps.items():
    if not cap.startswith('C') or len([x for x in p['pads'] if x[3]]) != 2: continue
    (na, nb) = [(num, n) for num, px, py, n, *_ in p['pads'] if n]
    supply = [x for x in (na, nb) if x[1] not in GROUND]
    ground = [x for x in (na, nb) if x[1] in GROUND]
    if len(ground) == 1 and supply[0][1] in SUPPLY:
        net = supply[0][1]
        ics = [(r, num) for r, num in net_pins[net] if is_ic(r) and zone_of.get(r) == zone_of[cap]]
        if not ics: ics = [(r, num) for r, num in net_pins[net] if is_ic(r)]
        if not ics: continue
        DECAPS.append((cap, supply[0][0], ics))
        gpins = [(r, num) for r in {r for r, _ in ics} for num, *_ in comps[r]['pads'] if pin_net.get((r, num)) == ground[0][1]]
        if gpins: DECAPS.append((cap, ground[0][0], gpins))
        for ic_pin in ics: supply_caps[ic_pin].append((cap, supply[0][0]))
    else:  # both pads on nets that reach one IC directly (bootstrap, filter caps)
        for num, n in (na, nb):
            if n in GROUND or n in SUPPLY: continue
            ics = [(r, k) for r, k in net_pins[n] if is_ic(r)]
            if len(ics) == 1: DECAPS.append((cap, num, ics))
COVERAGE = [(ic, pin, caps) for (ic, pin), caps in supply_caps.items()]
# explicit per-pair table (rules/placement_constraints.json) replaces the automatic decap guesses where it speaks
def pad_inset(ref, num):
    """distance from the pad centre to the nearest edge of the part's own courtyard (mm), minus 0.4 mm"""
    if ref not in comps: return 0.0
    x0, y0, x1, y1 = comps[ref]['rect']
    for n, px, py, *_ in comps[ref]['pads']:
        if n == num: return max(0.0, min(px - x0, x1 - px, py - y0, y1 - py) - 0.4)
    return 0.0
CONSTRAINTS_PATH = os.environ.get('CONSTRAINTS', os.path.join(here, '../rules/placement_constraints.json'))
CONSTRAINTS = json.load(open(CONSTRAINTS_PATH, encoding='utf-8')) if os.path.exists(CONSTRAINTS_PATH) and not os.environ.get('NO_CONSTRAINTS') else None
PAIRS, EDGE_GROUPS, SINGLE_EDGE = [], [], []
LIMIT_OVERSHOOT_PENALTY = 2000   # per 0.1 mm beyond a pair's hard limit: practically locked, but never makes the model infeasible
if CONSTRAINTS:
    for p in CONSTRAINTS['pairs']:
        ra, pa = p['a'].split('.'); rb, pb_ = p['b'].split('.')
        (ra, pa), (rb, pb_) = alias(ra, pa), alias(rb, pb_)
        # a lock is "max_mm beyond what the footprints allow": add each pad's inset from its own courtyard edge
        # (e.g. the inner pin row of the IPM U2 sits 4 mm inside its courtyard, no part can get closer than that)
        limit = p['max_mm'] + pad_inset(ra, pa) + pad_inset(rb, pb_) if p['max_mm'] else None
        PAIRS.append((ra, pa, rb, pb_, limit, p['weight'], p['why']))
    EDGE_GROUPS = CONSTRAINTS['groups']; SINGLE_EDGE = CONSTRAINTS['single_edge']
    explicit_caps = {ra for ra, *_ in PAIRS} | {rb for _, _, rb, *_ in PAIRS}
    explicit_pins = {(rb, pb_) for _, _, rb, pb_, *_ in PAIRS}
    DECAPS = [d for d in DECAPS if d[0] not in explicit_caps]
    COVERAGE = [c for c in COVERAGE if (c[0], c[1]) not in explicit_pins]
    print('constraints:', len(PAIRS), 'pairs,', len(EDGE_GROUPS), 'connector groups from', CONSTRAINTS_PATH)
for ic, p_, caps in COVERAGE: print('  supply pin', ic, p_, pin_net[(ic, p_)], '<-', ' '.join(c for c, _ in caps))
print('loops', len(LOOPS), 'decap pads', len(DECAPS), 'IC supply pins covered', len(COVERAGE))

# ---------------------------------------------------------------- orientation options
def local_geometry(ref, side):
    p = comps[ref]; x0, y0, x1, y1 = p['rect']
    pads = [(num, px, py if side == 'F' else -py, sx, sy, t) for num, px, py, n, sx, sy, t in p['pads']]
    rect = (x0, y0, x1, y1) if side == 'F' else (x0, -y1, x1, -y0)
    keep = p['keepouts'] if side == 'F' else [(a, -d, c, -b) for a, b, c, d in p['keepouts']]
    return rect, pads, keep
def corner_box(points):
    return min(a for a, _ in points), min(b for _, b in points), max(a for a, _ in points), max(b for _, b in points)
HIGH_CLEARANCE = 2.5    # nets at or above this class clearance get their own pad box (the rest of the part keeps 0.2 mm)
THT_MERGE_GAP = 2.0     # THT pads / keepouts closer than this merge into one bottom-side obstacle box
def hv_nets(ref): return {pd[3] for pd in comps[ref]['pads'] if CLASS_CLEARANCE.get(pd[3], 0.2) >= HIGH_CLEARANCE}
def merge_boxes(boxes, gap):
    boxes = [list(b) for b in boxes]; merged = True
    while merged:
        merged = False
        for i in range(len(boxes)):
            for j in range(i + 1, len(boxes)):
                a, b = boxes[i], boxes[j]
                if a[0] - gap < b[2] and b[0] - gap < a[2] and a[1] - gap < b[3] and b[1] - gap < a[3]:
                    boxes[i] = [min(a[0], b[0]), min(a[1], b[1]), max(a[2], b[2]), max(a[3], b[3])]; del boxes[j]; merged = True; break
            if merged: break
    return sorted(tuple(b) for b in boxes)
def option(ref, side, th):
    """everything relative to the lower-left corner of the inflated courtyard box"""
    rect, pads, keep = local_geometry(ref, side)
    corners = [rot_pt(a, b, th) for a in (rect[0], rect[2]) for b in (rect[1], rect[3])]
    bx0, by0, bx1, by1 = corner_box(corners)
    ox, oy = bx0 - SPACE / 2, by0 - SPACE / 2
    pad_xy = {}
    all_pts, tht_pts, primary_pts, secondary_pts, hv_pts = [], [], [], [], []
    high = hv_nets(ref)
    # bottom-side footprint of THT parts: clusters of pads (+ footprint keepouts) instead of one box over all pads, so the
    # free area under e.g. the IPM body (signal pin row on one side, power row on the other) stays usable on the bottom
    local_tht = [(px - sx / 2, py - sy / 2, px + sx / 2, py + sy / 2) for num, px, py, sx, sy, t in pads if t != 'smd']
    if local_tht: local_tht += [tuple(k) for k in keep]
    tht_boxes = []
    for b in merge_boxes(local_tht, THT_MERGE_GAP):
        tht_boxes.append(corner_box([rot_pt(a, c, th) for a in (b[0], b[2]) for c in (b[1], b[3])]))
    for index, (num, px, py, sx, sy, t) in enumerate(pads):
        net = comps[ref]['pads'][index][3]
        is_secondary = zone_of[ref] == BZ and (net or ref == 'T3') and secondary_pad(ref, num, net)
        wx, wy = rot_pt(px, py, th); pad_xy.setdefault(num, (q(wx - ox), q(wy - oy)))
        for a in (px - sx / 2, px + sx / 2):
            for b in (py - sy / 2, py + sy / 2):
                pt = rot_pt(a, b, th); all_pts.append(pt)
                if t != 'smd': tht_pts.append(pt)
                if net in high: hv_pts.append(pt)
                if zone_of[ref] == BZ and (net or ref == 'T3'): (secondary_pts if is_secondary else primary_pts).append(pt)
    if tht_pts:
        for k in keep:
            for a in (k[0], k[2]):
                for b in (k[1], k[3]): tht_pts.append(rot_pt(a, b, th))
    def rel(box, grow=0.0):
        if box is None: return None
        return (q(box[0] - ox - grow), q(box[1] - oy - grow), q(box[2] - ox + grow), q(box[3] - oy + grow))
    core_boxes = [rel(corner_box([rot_pt(a, c, th) for a in (b[0], b[2]) for c in (b[1], b[3])])) for b in comps[ref].get('core', [])]
    return dict(side=side, th=th, w=q(bx1 - bx0 + SPACE), h=q(by1 - by0 + SPACE), pads=pad_xy, core_boxes=core_boxes,
                pad_box=rel(corner_box(all_pts)), tht_box=rel(corner_box(tht_pts), 0.25) if tht_pts else None,
                tht_boxes=[rel(b, 0.25) for b in tht_boxes], hv_box=rel(corner_box(hv_pts)) if hv_pts else None,
                primary_box=rel(corner_box(primary_pts)) if primary_pts else None,
                secondary_box=rel(corner_box(secondary_pts)) if secondary_pts else None,
                centre=((bx0 + bx1) / 2 - ox, (by0 + by1) / 2 - oy))
OPTIONS = {}
for r in comps:
    if zone_of[r] == BZ and r in SEGMENT_OF:   # every orientation that puts the secondary pads beyond the primary ones across the segment
        seg = SEGMENT_OF[r]; axis = 0 if seg['axis'] == 'v' else 1; sign = 1 if seg['secondary'] == '+' else -1
        OPTIONS[r] = [o for o in (option(r, 'F', th) for th in (0, 90, 180, 270))
                      if (o['secondary_box'][axis] > o['primary_box'][axis + 2] if sign > 0 else o['secondary_box'][axis + 2] < o['primary_box'][axis])]
        assert OPTIONS[r], r; continue
    if zone_of[r] == BZ: OPTIONS[r] = [option(r, 'F', bth[r])]; continue
    sides = ['F', 'B'] if can_bottom(r) and not r.startswith(FORCE_TOP_PREFIX) else ['F']
    OPTIONS[r] = [option(r, s, th) for s in sides for th in (0, 90, 180, 270)]

def part_nets(r): return {pd[3] for pd in comps[r]['pads'] if pd[3]}
def pair_clearance(a, b):
    best = 0.0
    for x in part_nets(a):
        for y in part_nets(b):
            if x != y: best = max(best, CLASS_CLEARANCE.get(x, 0.2), CLASS_CLEARANCE.get(y, 0.2))
    return best
def tht(r): return any(t != 'smd' for *_, t in comps[r]['pads'])
def clearance_rules(a, b):
    """[(owner, mm)]: the high-clearance pad box of owner (a or b) keeps mm from every pad of the other part
    (only when the other part has a net different from those high-voltage nets); low-voltage pads keep the default"""
    if 'clearance' in DEBUG_OFF: return []
    rules = []
    for owner, other in ((a, b), (b, a)):
        high = hv_nets(owner)
        if not high: continue
        d = max(CLASS_CLEARANCE[n] for n in high)
        if any(y not in high or len(high) > 1 for y in part_nets(other)): rules.append((owner, d))
    return rules
zone_centre = {z: ((r[0] + r[2]) // 2, (r[1] + r[3]) // 2) for z, r in ZR.items()}
fixed_pin = {}   # (ref, pad) -> (x, y) in Q units, for solved zones
pair_report = []
result = {}

ISOLATION = 6.0
BAND_MARGIN = q(3.0)   # band halves stop 3 mm short of the band centre line
if ISOLATION_PLAN:
    # no band rectangle: the barrier parts may use the area around their segment (bounding box of the segments +- 40 mm)
    xs = [v for seg in ISOLATION_PLAN['segments'] for v in ((seg['line'],) if seg['axis'] == 'v' else (seg['from'], seg['to']))]
    ys = [v for seg in ISOLATION_PLAN['segments'] for v in ((seg['line'],) if seg['axis'] == 'h' else (seg['from'], seg['to']))]
    ZR[BZ] = (max(X0, q(min(xs) - 40)), max(Y0, q(min(ys) - 40)), min(X1, q(max(xs) + 40)), min(Y1, q(max(ys) + 40)))
    band_halves = {}
    zone_centre[BZ] = ((ZR[BZ][0] + ZR[BZ][2]) // 2, (ZR[BZ][1] + ZR[BZ][3]) // 2)
else:
    bx0_, by0_, bx1_, by1_ = ZR[BZ]; band_centre = (bx0_ + bx1_) // 2
    band_halves = {'band_primary_half': (bx0_, by0_, band_centre - BAND_MARGIN, by1_), 'band_secondary_half': (band_centre + BAND_MARGIN, by0_, bx1_, by1_)}
    for name, rect in band_halves.items(): ZR[name] = rect
def band_side_of(zone):
    if zone == BZ: return None
    return 'band_secondary_half' if zone in ('Z6_IsolatedSecondary', 'PE_Terminals') else 'band_primary_half'
placed = {}   # ref -> absolute boxes of solved parts (Q units): obstacles for later groups that borrow space
def touching(a, b):
    """rectangles share a boundary segment (or overlap)"""
    return a[0] <= b[2] + q(1.0) and b[0] <= a[2] + q(1.0) and a[1] <= b[3] + q(1.0) and b[1] <= a[3] + q(1.0)
def edge_is_internal(rect, k, group):
    """edge k (0 left, 1 bottom-y0, 2 right, 3 y1) of rect touches another rectangle of the same group"""
    for other in group:
        o = ZR[other]
        if o == rect: continue
        if k == 0 and abs(o[2] - rect[0]) <= q(1.0) and o[1] < rect[3] and o[3] > rect[1]: return True
        if k == 2 and abs(o[0] - rect[2]) <= q(1.0) and o[1] < rect[3] and o[3] > rect[1]: return True
        if k == 1 and abs(o[3] - rect[1]) <= q(1.0) and o[0] < rect[2] and o[2] > rect[0]: return True
        if k == 3 and abs(o[1] - rect[3]) <= q(1.0) and o[0] < rect[2] and o[2] > rect[0]: return True
    return False
def register_placed(r, p, x, y):
    """a part of the chosen option p at (x, y) (Q units): its pads become fixed points, its boxes obstacles for the groups that follow"""
    for num, (px, py) in p['pads'].items(): fixed_pin[(r, num)] = (x + px, y + py)
    fixed_pin[(r, 'centre')] = (x + p['w'] // 2, y + p['h'] // 2)
    def absolute(box): return None if box is None else (x + box[0], y + box[1], x + box[2], y + box[3])
    placed[r] = dict(side=p['side'], box=(x, y, x + p['w'], y + p['h']), tht_box=absolute(p['tht_box']), tht_boxes=[absolute(b) for b in p['tht_boxes']], pad_box=absolute(p['pad_box']), hv_box=absolute(p['hv_box']),
                     primary_box=absolute(p['primary_box']), secondary_box=absolute(p['secondary_box']),
                     core_boxes=[absolute(b) for b in p['core_boxes']], plate=bool(r in comps and comps[r].get('low_profile_under')))
hint_data = json.load(open(os.environ['HINT'])) if os.environ.get('HINT') else {}
hint = hint_data.get('parts', {})
# solve_first {zone: [refs]} (12-05, Z5 of 10:3 / 8:3 / 10:2: with the big THT transformer T2 among its 44 parts the zone had no solution in 700 s, without it one in 8 s):
# these parts of the zone are solved alone first (with the objective), the rest of the zone then around them. Nothing is relaxed, but the
# solver no longer has to find the place of the biggest part and the packing of the 43 others in one search.
SOLVE_FIRST = FLOORPLAN.get('solve_first', {})
if os.environ.get('PRELOAD_PLACED'):   # quick single-zone experiments with the real neighbours (pipeline/zone_experiment.sh): the parts of an earlier result stay where they were
    solving = {r for group_ in GROUPS for r in comps if zone_of[r] in group_}
    if ONLY_PARTS is not None: solving &= ONLY_PARTS   # local re-place (floorplan only_parts): the other parts of the zone stay where they were
    loaded = 0
    for r, v in json.load(open(os.environ['PRELOAD_PLACED']))['parts'].items():
        if r not in comps or r in solving or v.get('block'): continue   # members of a heatsink block are inside the block's own entry
        k = next((i for i, p_ in enumerate(OPTIONS[r]) if p_['side'] == v.get('side', 'F') and p_['th'] == v['rot']), None)
        if k is None: print('    preload: no option for', r, v.get('side'), v.get('rot')); continue
        p_ = OPTIONS[r][k]; register_placed(r, p_, q(v['cx']) - q(p_['centre'][0]), q(v['cy']) - q(p_['centre'][1])); loaded += 1
    print('preloaded', loaded, 'placed parts from', os.environ['PRELOAD_PLACED'], flush=True)
QUEUE = []
for group_ in GROUPS:
    first_ = {r for z_ in group_ for r in SOLVE_FIRST.get(z_.split('#')[0], [])}
    if first_: QUEUE += [dict(group=group_, kind='first', first=first_), dict(group=group_, kind='rest', first=first_)]
    else: QUEUE.append(dict(group=group_, kind=None, first=set()))
# AUTO_RETRY (default on): a zone without a solution (after the rescue solve) is tried once more with its zone-edge inset off; the run only stops when that fails too
AUTO_RETRY = os.environ.get('AUTO_RETRY', '1') != '0'
while QUEUE:
    item = QUEUE.pop(0); group = item['group']
    z = group[0]
    refs = [r for r in comps if zone_of[r] in group]
    if item['kind'] == 'first': refs = [r for r in refs if r in item['first']]
    elif item['kind'] == 'rest': refs = [r for r in refs if r not in item['first']]
    if ONLY_PARTS is not None: refs = [r for r in refs if r in ONLY_PARTS]   # trunk-first: place the high-current parts alone
    if not refs: continue
    if os.environ.get('SHOW_MEMBERS'): print('    MEMBERS', json.dumps({'group': group, 'fixed': [r for r in refs if r in FIXED_PARTS], 'flexible': [r for r in refs if r not in FIXED_PARTS]}), flush=True)
    # variable domain = bounding box of every rectangle the group's parts may use, borrowed band halves included
    # (before, the band halves lay outside the domain of Z6 / Z7 parts, so U3's decaps could never reach U3)
    lend = [s_ for z_ in group for name in BORROW.get(z_.split('#')[0], []) for s_ in SUBZONES.get(name, [name]) if s_ in ZR and s_ not in group]   # zones this group may borrow from
    usable = [ZR[g] for g in group + lend] + [rect for name, rect in band_halves.items() if any(band_side_of(g) == name and touching(rect, ZR[g]) for g in group)]
    zx0, zy0 = min(r_[0] for r_ in usable), min(r_[1] for r_ in usable)
    zx1, zy1 = max(r_[2] for r_ in usable), max(r_[3] for r_ in usable)
    m = cp_model.CpModel(); V = {}
    soft_violations.clear()
    def expr(choices, values):
        return sum(c * v for c, v in zip(choices, values))
    for r in refs:
        opts = OPTIONS[r]
        o = [m.new_bool_var(f'{r}o{k}') for k in range(len(opts))]; m.add_exactly_one(o)
        slack = q(40.0) if comps[r].get('overhang') else 0
        x = m.new_int_var(zx0 - slack, zx1, r + 'x'); y = m.new_int_var(zy0 - slack, zy1, r + 'y')
        w = m.new_int_var(min(p['w'] for p in opts), max(p['w'] for p in opts), r + 'w'); m.add(w == expr(o, [p['w'] for p in opts]))
        h = m.new_int_var(min(p['h'] for p in opts), max(p['h'] for p in opts), r + 'h'); m.add(h == expr(o, [p['h'] for p in opts]))
        xe = m.new_int_var(zx0, zx1 + slack, r + 'xe'); ye = m.new_int_var(zy0, zy1 + slack, r + 'ye'); m.add(xe == x + w); m.add(ye == y + h)
        top = m.new_bool_var(r + 'top'); m.add(top == sum(c for c, p in zip(o, opts) if p['side'] == 'F'))
        ix = m.new_optional_interval_var(x, w, xe, top, r + 'ix'); iy = m.new_optional_interval_var(y, h, ye, top, r + 'iy')
        bx = by = None
        if any(p['side'] == 'B' for p in opts):
            bx = m.new_optional_interval_var(x, w, xe, top.Not(), r + 'bx'); by = m.new_optional_interval_var(y, h, ye, top.Not(), r + 'by')
        elif opts[0]['tht_boxes']:   # THT pads also occupy the bottom side: one obstacle per pad cluster
            bx, by = [], []
            for index in range(len(opts[0]['tht_boxes'])):
                parts = [p['tht_boxes'][index] for p in opts]
                s0 = m.new_int_var(zx0 - 4000, zx1 + 4000, ''); m.add(s0 == x + expr(o, [b[0] for b in parts]))
                s1 = m.new_int_var(zy0 - 4000, zy1 + 4000, ''); m.add(s1 == y + expr(o, [b[1] for b in parts]))
                ww = m.new_int_var(0, 6000, ''); m.add(ww == expr(o, [b[2] - b[0] for b in parts]))
                hh = m.new_int_var(0, 6000, ''); m.add(hh == expr(o, [b[3] - b[1] for b in parts]))
                e0 = m.new_int_var(zx0 - 4000, zx1 + 10000, ''); e1 = m.new_int_var(zy0 - 4000, zy1 + 10000, '')
                m.add(e0 == s0 + ww); m.add(e1 == s1 + hh)
                bx.append(m.new_interval_var(s0, ww, e0, f'{r}bx{index}')); by.append(m.new_interval_var(s1, hh, e1, f'{r}by{index}'))
        pb = []
        for k in range(4):
            v = m.new_int_var(zx0 - 400 if k % 2 == 0 else zy0 - 400, (zx1 if k % 2 == 0 else zy1) + 400, f'{r}pb{k}')
            m.add(v == (x if k % 2 == 0 else y) + expr(o, [p['pad_box'][k] for p in opts])); pb.append(v)
        hb = None
        if opts[0]['hv_box'] is not None:
            hb = []
            for k in range(4):
                v = m.new_int_var(zx0 - 400 if k % 2 == 0 else zy0 - 400, (zx1 if k % 2 == 0 else zy1) + 400, f'{r}hb{k}')
                m.add(v == (x if k % 2 == 0 else y) + expr(o, [p['hv_box'][k] for p in opts])); hb.append(v)
        home = zone_of[r]; own = SUBZONES.get(home, [home])
        allowed = list(own) + [g for g in group + lend if g not in own and any(touching(ZR[g], ZR[o_]) for o_ in own)]
        allowed += [name for name, rect in band_halves.items() if band_side_of(home) == name and touching(rect, ZR[home])]
        d = [m.new_bool_var(f'{r}in{g}') for g in allowed]; m.add_exactly_one(d)
        overhang = comps[r].get('overhang', False)
        for flag, g in zip(d, allowed):
            gx0, gy0, gx1, gy1 = ZR[g]
            if overhang:   # plate may cross a zone side on the board edge by up to half the plate; member parts stay inside
                reach = max(max(p['w'], p['h']) for p in opts) // 2
                lo_x = gx0 - reach if gx0 <= X0 + q(0.5) else gx0; hi_x = gx1 + reach if gx1 >= X1 - q(0.5) else gx1
                lo_y = gy0 - reach if gy0 <= Y0 + q(0.5) else gy0; hi_y = gy1 + reach if gy1 >= Y1 - q(0.5) else gy1
                m.add(x >= lo_x).only_enforce_if(flag); m.add(y >= lo_y).only_enforce_if(flag)
                m.add(xe <= hi_x).only_enforce_if(flag); m.add(ye <= hi_y).only_enforce_if(flag)
                for k_ in range(len(opts[0]['core_boxes'])):   # member courtyards inside the zone
                    for coord, lo, hi, axis in ((x, gx0, gx1, 0), (y, gy0, gy1, 1)):
                        m.add(coord + expr(o, [p['core_boxes'][k_][axis] for p in opts]) >= lo).only_enforce_if(flag)
                        m.add(coord + expr(o, [p['core_boxes'][k_][axis + 2] for p in opts]) <= hi).only_enforce_if(flag)
            else:
                m.add(x >= gx0).only_enforce_if(flag); m.add(y >= gy0).only_enforce_if(flag)
                m.add(xe <= gx1).only_enforce_if(flag); m.add(ye <= gy1).only_enforce_if(flag)
        V[r] = dict(o=o, x=x, y=y, xe=xe, ye=ye, w=w, h=h, ix=ix, iy=iy, bx=bx, by=by, top=top, pb=pb, hb=hb, opts=opts, inzone=list(zip(d, allowed)), own=own)
        if r in SEGMENT_OF:
            seg = SEGMENT_OF[r]; half = q(ISOLATION / 2); line = q(seg['line'])
            along, along_end = (y, ye) if seg['axis'] == 'v' else (x, xe)
            across = 0 if seg['axis'] == 'v' else 1          # coordinate index across the segment (0 = x)
            m.add(along >= q(seg['from'])); m.add(along_end <= q(seg['to']))
            sx0, sy0, sx1, sy1 = (q(v) for v in ISOLATION_PLAN['secondary_rect'])
            sb = [(x if k % 2 == 0 else y) + expr(o, [p['secondary_box'][k] for p in opts]) for k in range(4)]
            m.add(sb[0] >= sx0); m.add(sb[1] >= sy0); m.add(sb[2] <= sx1); m.add(sb[3] <= sy1)
            pb_ = [(x if k % 2 == 0 else y) + expr(o, [p['primary_box'][k] for p in opts]) for k in range(4)]
            if seg['secondary'] == '+': m.add(pb_[across + 2] <= line - half)
            else: m.add(pb_[across] >= line + half)
        elif z == BZ:
            m.add(2 * x + w >= zx0 + zx1 - q(2.0)); m.add(2 * x + w <= zx0 + zx1 + q(2.0))
        if r in FIXED_PARTS:
            f_ = FIXED_PARTS[r]
            k = next((i for i, p in enumerate(opts) if p['side'] == f_.get('side', 'F') and p['th'] == f_['rot']), None)
            if k is None: print('    fixed part without matching option:', r, f_)
            else:
                m.add(o[k] == 1); m.add(x == q(f_['cx']) - q(opts[k]['centre'][0])); m.add(y == q(f_['cy']) - q(opts[k]['centre'][1]))
        if r in hint:
            h_ = hint[r]
            k = next((i for i, p in enumerate(opts) if p['side'] == h_['side'] and p['th'] == h_['rot']), None)
            if k is not None:
                for i, c in enumerate(o): m.add_hint(c, i == k)
                m.add_hint(x, q(h_['cx']) - q(opts[k]['centre'][0])); m.add_hint(y, q(h_['cy']) - q(opts[k]['centre'][1]))
    pin_vars = {}
    def pin(ref, num):
        """pad position: CP-SAT expressions for this zone, constants for solved zones, zone centre otherwise"""
        if ref in V:
            key = (ref, num)
            if key not in pin_vars:
                opts = V[ref]['opts']
                if num is None:
                    xs = [p['w'] // 2 for p in opts]; ys = [p['h'] // 2 for p in opts]
                else:
                    xs = [p['pads'][num][0] for p in opts]; ys = [p['pads'][num][1] for p in opts]
                px = m.new_int_var(zx0 - 400, zx1 + 400, f'{ref}.{num}x'); py = m.new_int_var(zy0 - 400, zy1 + 400, f'{ref}.{num}y')
                m.add(px == V[ref]['x'] + expr(V[ref]['o'], xs)); m.add(py == V[ref]['y'] + expr(V[ref]['o'], ys))
                pin_vars[key] = (px, py)
            return pin_vars[key]
        if (ref, num) in fixed_pin: return fixed_pin[(ref, num)]
        if num is None and (ref, 'centre') in fixed_pin: return fixed_pin[(ref, 'centre')]
        return zone_centre[zone_of[ref]]
    for r, region in FLOORPLAN.get('regions', {}).items():   # rough placement of key parts (hand plan): part box inside the region
        if r in V and not r.startswith('_'):
            m.add(V[r]['x'] >= q(region[0])); m.add(V[r]['y'] >= q(region[1])); m.add(V[r]['xe'] <= q(region[2])); m.add(V[r]['ye'] <= q(region[3]))
    # legality
    IX, IY, TX, TY = [], [], [], []
    for r in refs:
        if comps[r].get('low_profile_under'):
            # raised heatsink plate: member bodies block everything, the plate only blocks tall parts (THT, big SMD)
            for k_ in range(len(V[r]['opts'][0]['core_boxes'])):
                s_ = []
                for axis in (0, 1):
                    lo = m.new_int_var(-40000, 40000, ''); size = m.new_int_var(0, 20000, ''); hi = m.new_int_var(-40000, 40000, '')
                    base = V[r]['x'] if axis == 0 else V[r]['y']
                    m.add(lo == base + expr(V[r]['o'], [p['core_boxes'][k_][axis] for p in V[r]['opts']]))
                    m.add(size == expr(V[r]['o'], [p['core_boxes'][k_][axis + 2] - p['core_boxes'][k_][axis] for p in V[r]['opts']]))
                    m.add(hi == lo + size); s_.append(m.new_interval_var(lo, size, hi, f'{r}core{k_}{axis}'))
                IX.append(s_[0]); IY.append(s_[1])
            TX.append(V[r]['ix']); TY.append(V[r]['iy'])
        else:
            IX.append(V[r]['ix']); IY.append(V[r]['iy'])
            if tall(r): TX.append(V[r]['ix']); TY.append(V[r]['iy'])
    BX, BY = [], []
    for r in refs:
        if V[r]['bx'] is None: continue
        if isinstance(V[r]['bx'], list): BX += V[r]['bx']; BY += V[r]['by']
        else: BX.append(V[r]['bx']); BY.append(V[r]['by'])
    for hname, hp in ({} if 'holes' in DEBUG_OFF else holes).items():
        s = q(2.94 + 8.0); hx, hy = q(hp['x']) - s // 2, q(hp['y']) - s // 2
        if hx < zx1 and hx + s > zx0 and hy < zy1 and hy + s > zy0:
            for L, M_, k in ((IX, IY, 'i'), (BX, BY, 'b'), (TX, TY, 't')):
                L.append(m.new_fixed_size_interval_var(hx, s, hname + k + 'x')); M_.append(m.new_fixed_size_interval_var(hy, s, hname + k + 'y'))
    borrow_area = [ZR[g] for r in refs for _, g in V[r]['inzone']]
    near = q(NEAR_OBSTACLE_MM) if NEAR_OBSTACLE_MM > 0 else 0
    def intersects_area(box):
        return any(box[0] < a[2] + near and box[2] > a[0] - near and box[1] < a[3] + near and box[3] > a[1] - near for a in borrow_area)
    obstacles = [ref for ref, p in placed.items() if intersects_area(p['box'])]
    plate_obstacles = False
    for ref in obstacles:
        p = placed[ref]; x0_, y0_, x1_, y1_ = p['box']
        if p['side'] == 'F' and p.get('plate') and p.get('core_boxes'):
            # a heatsink block placed earlier (12-06, borrow from Z4: the whole plate as one obstacle overlapped the small parts that stand under it and the
            # model was infeasible at once): its member bodies block everything, the raised plate only blocks tall parts, as in the block's own solve
            for k_, (cx0, cy0, cx1, cy1) in enumerate(p['core_boxes']):
                IX.append(m.new_fixed_size_interval_var(cx0, cx1 - cx0, f'{ref}ocx{k_}')); IY.append(m.new_fixed_size_interval_var(cy0, cy1 - cy0, f'{ref}ocy{k_}'))
            TX.append(m.new_fixed_size_interval_var(x0_, x1_ - x0_, ref + 'opx')); TY.append(m.new_fixed_size_interval_var(y0_, y1_ - y0_, ref + 'opy'))
            plate_obstacles = True
        elif p['side'] == 'F':
            IX.append(m.new_fixed_size_interval_var(x0_, x1_ - x0_, ref + 'ox')); IY.append(m.new_fixed_size_interval_var(y0_, y1_ - y0_, ref + 'oy'))
            if ref in comps and tall(ref): TX.append(IX[-1]); TY.append(IY[-1])
        for bottom_box in ([p['box']] if p['side'] == 'B' else p['tht_boxes']):
            BX.append(m.new_fixed_size_interval_var(bottom_box[0], bottom_box[2] - bottom_box[0], ref + 'obx'))
            BY.append(m.new_fixed_size_interval_var(bottom_box[1], bottom_box[3] - bottom_box[1], ref + 'oby'))
    m.add_no_overlap_2d(IX, IY); m.add_no_overlap_2d(BX, BY)
    # P25 fan-out halo (12-05): no other part body within HALO mm of a many-pin IC on the same side, so its pins can
    # fan out and drop vias (qogir 10:10: vias need room)
    for r in refs:
        if r not in FANOUT_HALO: continue
        hq = q(FANOUT_HALO[r])
        for side_flag, A, B_ in ((V[r]['top'], 'ix', 'iy'), (V[r]['top'].Not(), 'bx', 'by')):
            if A == 'bx' and not any(p['side'] == 'B' for p in V[r]['opts']): continue
            sx = m.new_int_var(zx0 - hq, zx1, ''); ex = m.new_int_var(zx0, zx1 + hq, ''); sy = m.new_int_var(zy0 - hq, zy1, ''); ey = m.new_int_var(zy0, zy1 + hq, '')
            m.add(sx == V[r]['x'] - hq); m.add(ex == V[r]['xe'] + hq); m.add(sy == V[r]['y'] - hq); m.add(ey == V[r]['ye'] + hq)
            wx = m.new_int_var(0, 40000, ''); wy = m.new_int_var(0, 40000, ''); m.add(wx == ex - sx); m.add(wy == ey - sy)
            HX = [m.new_optional_interval_var(sx, wx, ex, side_flag, r + 'halox')]; HY = [m.new_optional_interval_var(sy, wy, ey, side_flag, r + 'haloy')]
            same_group = {x for g_ in EDGE_GROUPS if r in g_['refs'] for x in g_['refs']}   # connector pitch is set by the group
            for o_ in refs:
                if o_ == r or o_ in same_group or V[o_][A] is None or isinstance(V[o_][A], list): continue
                HX.append(V[o_][A]); HY.append(V[o_][B_])
            m.add_no_overlap_2d(HX, HY)
    if TRUNK_KEEPOUTS or TRUNK_KEEPOUTS_BY_NET:
        for layer, (A, B_) in (('F.Cu', ('ix', 'iy')), ('B.Cu', ('bx', 'by'))):
            per_net = TRUNK_KEEPOUTS_BY_NET.get(layer) or {'*': TRUNK_KEEPOUTS.get(layer, [])}   # old floorplans: one net-agnostic union
            per_net = {n: [k_ for k_ in rs if k_[0] < zx1 and k_[2] > zx0 and k_[1] < zy1 and k_[3] > zy0] for n, rs in per_net.items()}
            per_net = {n: rs for n, rs in per_net.items() if rs}
            if not per_net: continue
            may_overlap_of = collections.defaultdict(list)   # trunk nets a part may stand on (its own) -> those parts
            for r in refs:
                if r in KEEPOUT_EXEMPT or r.startswith('BLOCK_') or V[r][A] is None: continue
                may_overlap_of[frozenset(n for n in part_nets(r) if n in per_net)].append(r)
            for may_overlap, members in may_overlap_of.items():
                blocked = union_rects([k_ for n, rs in per_net.items() if n not in may_overlap for k_ in rs])
                if not blocked: continue
                KX, KY = [], []
                for r in members:
                    if KEEPOUT_PENALTY > 0:
                        # soft corridor: the part is subject to the keepout only while `ok`; giving it up costs KEEPOUT_PENALTY
                        ok = m.new_bool_var(f'{r}ko{layer}ok'); viol = m.new_bool_var(f'{r}ko{layer}viol')
                        if isinstance(V[r][A], list):   # THT pad clusters occupy this layer whatever the side
                            for k_, (ax, ay) in enumerate(zip(V[r][A], V[r][B_])):
                                KX.append(m.new_optional_interval_var(ax.start_expr(), ax.size_expr(), ax.end_expr(), ok, f'{r}ko{layer}{k_}sx'))
                                KY.append(m.new_optional_interval_var(ay.start_expr(), ay.size_expr(), ay.end_expr(), ok, f'{r}ko{layer}{k_}sy'))
                            m.add_bool_or([ok, viol]); m.add_implication(viol, ok.Not())
                        else:
                            side = V[r]['top'] if A == 'ix' else V[r]['top'].Not()
                            present = m.new_bool_var('')
                            m.add_bool_and([side, ok]).only_enforce_if(present); m.add_bool_or([side.Not(), ok.Not()]).only_enforce_if(present.Not())
                            KX.append(m.new_optional_interval_var(V[r]['x'], V[r]['w'], V[r]['xe'], present, f'{r}ko{layer}sx'))
                            KY.append(m.new_optional_interval_var(V[r]['y'], V[r]['h'], V[r]['ye'], present, f'{r}ko{layer}sy'))
                            m.add_bool_or([ok, side.Not(), viol]); m.add_implication(viol, ok.Not()); m.add_implication(viol, side)
                        soft_violations.append((r, layer, viol))
                    elif isinstance(V[r][A], list): KX += V[r][A]; KY += V[r][B_]
                    else: KX.append(V[r][A]); KY.append(V[r][B_])
                for k_, (a0, b0, a1, b1) in enumerate(blocked):
                    KX.append(m.new_fixed_size_interval_var(a0, a1 - a0, f'ko{layer}{k_}x')); KY.append(m.new_fixed_size_interval_var(b0, b1 - b0, f'ko{layer}{k_}y'))
                m.add_no_overlap_2d(KX, KY)
    if plate_obstacles or any(comps[r].get('low_profile_under') for r in refs): m.add_no_overlap_2d(TX, TY)
    def separate(a_box, b_box, gap, escape=()):
        l = [m.new_bool_var('') for _ in range(4)]
        m.add(a_box[2] + gap <= b_box[0]).only_enforce_if(l[0]); m.add(b_box[2] + gap <= a_box[0]).only_enforce_if(l[1])
        m.add(a_box[3] + gap <= b_box[1]).only_enforce_if(l[2]); m.add(b_box[3] + gap <= a_box[1]).only_enforce_if(l[3])
        m.add_bool_or(l + list(escape))
    for a, b, gap_mm in SPACING:   # trunk corridors between two parts (pad boxes), from the trunk router
        if a in V and b in V: separate(V[a]['pb'], V[b]['pb'], q(gap_mm))
        elif a in V and b in placed and placed[b].get('pad_box'): separate(V[a]['pb'], placed[b]['pad_box'], q(gap_mm))
        elif b in V and a in placed and placed[a].get('pad_box'): separate(V[b]['pb'], placed[a]['pad_box'], q(gap_mm))
    for r in refs:   # isolation and net-class clearance to parts that are already fixed
        for ref in obstacles:
            p = placed[ref]
            if p.get('primary_box') and band_side_of(zone_of[r]) == 'band_secondary_half':
                separate(V[r]['pb'], p['primary_box'], q(ISOLATION + CLEAR_MARGIN))
            if p.get('secondary_box') and band_side_of(zone_of[r]) == 'band_primary_half':
                separate(V[r]['pb'], p['secondary_box'], q(ISOLATION + CLEAR_MARGIN))
            for owner, d in clearance_rules(r, ref):
                if owner == r: separate(V[r]['hb'], p['pad_box'], q(d + CLEAR_MARGIN))
                else: separate(V[r]['pb'], p['hv_box'], q(d + CLEAR_MARGIN))
            if (r in HOT and ref.startswith('EC')) or (ref in HOT and r.startswith('EC')):   # same 5 mm rule as inside a group
                separate((V[r]['x'], V[r]['y'], V[r]['xe'], V[r]['ye']), p['box'], q(5.0))
    for i, a in enumerate(refs):
        for b in refs[i + 1:]:
            for owner, d in clearance_rules(a, b):
                escape = []
                if not tht(a) and not tht(b) and (len(V[a]['opts']) > 4 or len(V[b]['opts']) > 4):
                    differ = m.new_bool_var(''); m.add(V[a]['top'] != V[b]['top']).only_enforce_if(differ); escape = [differ]
                if owner == a: separate(V[a]['hb'], V[b]['pb'], q(d + CLEAR_MARGIN), escape)
                else: separate(V[a]['pb'], V[b]['hb'], q(d + CLEAR_MARGIN), escape)
            if (a in HOT and b.startswith('EC')) or (b in HOT and a.startswith('EC')):
                separate((V[a]['x'], V[a]['y'], V[a]['xe'], V[a]['ye']), (V[b]['x'], V[b]['y'], V[b]['xe'], V[b]['ye']), q(5.0))
    for r in refs:
        own = max([CLASS_CLEARANCE.get(n, 0.2) for n in part_nets(r)] + [0.2])
        if own >= 2.5 and 'inset' not in DEBUG_OFF and zone_of[r] not in INSET_OFF_ZONES:
            inset = q(own / 2 + CLEAR_MARGIN)
            for flag, g in V[r]['inzone']:
                rect = ZR[g]
                box = V[r]['hb'] or V[r]['pb']   # only the high-voltage pads keep the inset from edges facing other domains
                for k, (edge, e, sign) in enumerate(((rect[0], box[0], 1), (rect[1], box[1], 1), (rect[2], box[2], -1), (rect[3], box[3], -1))):
                    if min(abs(edge - v) for v in (X0, Y0, X1, Y1)) <= q(0.3) or edge_is_internal(rect, k, group): continue
                    m.add(sign * (e - edge) >= inset).only_enforce_if(flag)
        if r in EDGE and 'edge' not in DEBUG_OFF:
            l = [m.new_bool_var('') for _ in range(4)]
            m.add(V[r]['x'] <= X0 + q(0.5)).only_enforce_if(l[0]); m.add(V[r]['xe'] >= X1 - q(0.5)).only_enforce_if(l[1])
            m.add(V[r]['y'] <= Y0 + q(0.5)).only_enforce_if(l[2]); m.add(V[r]['ye'] >= Y1 - q(0.5)).only_enforce_if(l[3]); m.add_bool_or(l)
    # power-flow topology (12-05, trunk router evidence): high-current pours must not have to cross on one layer
    def pin_of(name):
        ref, num = name.split('.', 1); return pin(*alias(ref, num))
    def known_pin(name):
        ref, num = alias(*name.split('.', 1))
        return ref in V or (ref, num) in fixed_pin
    # ladder (12-05, trunk router evidence: mains pours trapped between pads of the other side): in a zone, the pads of
    # the 'outer' nets (N side) lie in a U-shaped band (top band / right strip / bottom band), the pads of the 'inner' nets
    # (L side) inside the U; parts across the line (X capacitors, varistor, choke) straddle it, so each side's pour reaches
    # its pads without passing between pads of the other side. The flow runs top band -> right strip -> bottom band; a
    # cross line y_split in the right strip divides it into upstream (input side of the choke: 'upstream' nets) and
    # downstream ('downstream' nets): upstream pads above y_split (or in the top band), downstream below it (or in the
    # bottom band). The solver chooses all line positions.
    LADDER_LITS = []
    for ladder in FLOORPLAN.get('ladders', []):
        members = [r for r in refs if zone_of[r] == ladder['zone'] and r not in ladder.get('exempt', [])]
        # the ladder shapes the pours between the trunk terminals; once those are fixed (full placement) the low-current taps (bleeder
        # resistors R93 / R94 / R99 / R100 ...) are free: run 6 diagnose, Z1 had no place for R93 inside the ladder's L-side
        if FIXED_PARTS and not ladder.get('taps_constrained'): members = [r for r in members if r in FIXED_PARTS]
        if not members: continue
        subs = [ZR[z_] for z_ in SUBZONES.get(ladder['zone'], [ladder['zone']])]   # polygon zone: bounding box of its rectangles
        lz = (min(r_[0] for r_ in subs), min(r_[1] for r_ in subs), max(r_[2] for r_ in subs), max(r_[3] for r_ in subs)); g = q(ladder.get('gap_mm', 3.0))
        y_top = m.new_int_var(lz[1], lz[3], 'ladder_top'); x_right = m.new_int_var(lz[0], lz[2], 'ladder_right')
        y_bottom = m.new_int_var(lz[1], lz[3] + g + q(1), 'ladder_bottom'); y_split = m.new_int_var(lz[1], lz[3], 'ladder_split')
        m.add(y_top + q(6) <= y_split); m.add(y_split + q(6) <= y_bottom)
        reverse = m.new_bool_var('ladder_reverse')
        up, down = set(ladder.get('upstream', [])), set(ladder.get('downstream', []))
        for r in members:
            for num, px_, py_, net, *_ in comps[r]['pads']:
                if net not in ladder['outer'] and net not in ladder['inner']: continue
                px, py = pin(r, num)
                lit = None
                if os.environ.get('LADDER_CORE'):   # debug: one assumption literal per pad, then report an infeasible core
                    lit = m.new_bool_var(f'ladder {r}.{num} {net}'); m.add_assumption(lit); LADDER_LITS.append(lit)
                def E(ct, cond=None):
                    lits = (list(cond) if isinstance(cond, list) else [cond] if cond is not None else []) + ([lit] if lit is not None else [])
                    return ct.only_enforce_if(lits) if lits else ct
                if net in ladder['outer']:
                    in_top, in_right, in_bottom = m.new_bool_var(''), m.new_bool_var(''), m.new_bool_var('')
                    E(m.add_bool_or([in_top, in_right, in_bottom]))
                    E(m.add(py <= y_top - g), in_top)
                    E(m.add(px >= x_right + g), in_right)
                    E(m.add(py >= y_bottom + g), in_bottom)
                    # flow top -> bottom (reverse false) or bottom -> top (reverse true): the solver picks
                    if net in up:
                        E(m.add(in_bottom == 0), reverse.Not()); E(m.add(py <= y_split - g), [in_right, reverse.Not()])
                        E(m.add(in_top == 0), reverse); E(m.add(py >= y_split + g), [in_right, reverse])
                    if net in down:
                        E(m.add(in_top == 0), reverse.Not()); E(m.add(py >= y_split + g), [in_right, reverse.Not()])
                        E(m.add(in_bottom == 0), reverse); E(m.add(py <= y_split - g), [in_right, reverse])
                else:
                    E(m.add(py >= y_top + g)); E(m.add(px <= x_right - g)); E(m.add(py <= y_bottom - g))
                    if net in up: E(m.add(py <= y_split - g), reverse.Not()); E(m.add(py >= y_split + g), reverse)
                    if net in down: E(m.add(py >= y_split + g), reverse.Not()); E(m.add(py <= y_split - g), reverse)
    # same pin order on two facing rows (CN1 U/V/W in the order of the IPM's U/V/W pins): no crossing of the phases
    for row_a, row_b in FLOORPLAN.get('pin_order', []):
        if not all(known_pin(n) for n in row_a + row_b) or not any(n.split('.')[0] in refs or alias(*n.split('.', 1))[0] in refs for n in row_a + row_b): continue
        (ax0, ay0), (ax1, ay1) = pin_of(row_a[0]), pin_of(row_a[-1]); (bx0, by0), (bx1, by1) = pin_of(row_b[0]), pin_of(row_b[-1])
        for a0, a1, b0, b1 in ((ax0, ax1, bx0, bx1), (ay0, ay1, by0, by1)):
            up = m.new_bool_var('')
            m.add(a1 - a0 >= 0).only_enforce_if(up); m.add(a1 - a0 <= 0).only_enforce_if(up.Not())
            m.add(b1 - b0 >= 0).only_enforce_if(up); m.add(b1 - b0 <= 0).only_enforce_if(up.Not())
    # lateral alignment of two facing pin rows (12-05, trunk-first evidence: CN1 sat 11 mm to the side of the IPM's U/V/W pins,
    # so the fan-out between them had no room for the middle phase): corresponding pins are at most max_mm apart ALONG THE ROW
    # (x if the first row runs along x, else y); the distance across (the channel between the rows) stays free
    for row_a, row_b, max_mm in FLOORPLAN.get('pin_align', []):
        if not all(known_pin(n) for n in row_a + row_b) or not any(n.split('.')[0] in refs or alias(*n.split('.', 1))[0] in refs for n in row_a + row_b): continue
        (ax0, ay0), (ax1, ay1) = pin_of(row_a[0]), pin_of(row_a[-1])
        spread_x = m.new_int_var(0, 40000, ''); spread_y = m.new_int_var(0, 40000, '')
        m.add_abs_equality(spread_x, ax1 - ax0); m.add_abs_equality(spread_y, ay1 - ay0)
        row_along_x = m.new_bool_var('')
        m.add(spread_x >= spread_y).only_enforce_if(row_along_x); m.add(spread_x <= spread_y).only_enforce_if(row_along_x.Not())
        for name_a, name_b in zip(row_a, row_b):
            (ax, ay), (bx, by) = pin_of(name_a), pin_of(name_b)
            offset_x = m.new_int_var(0, 40000, ''); offset_y = m.new_int_var(0, 40000, '')
            m.add_abs_equality(offset_x, ax - bx); m.add_abs_equality(offset_y, ay - by)
            m.add(offset_x <= q(max_mm)).only_enforce_if(row_along_x); m.add(offset_y <= q(max_mm)).only_enforce_if(row_along_x.Not())
    # direction: pin A at least margin closer (Manhattan) to the reference pin than pin B (choke input toward the input)
    for a_name, b_name, ref_name, margin in FLOORPLAN.get('closer', []):
        if not all(known_pin(n) for n in (a_name, b_name, ref_name)): continue
        if not any(alias(*n.split('.', 1))[0] in refs for n in (a_name, b_name)): continue
        (ax, ay), (bx, by), (rx, ry) = pin_of(a_name), pin_of(b_name), pin_of(ref_name)
        ds = []
        for px, py in ((ax, ay), (bx, by)):
            dx = m.new_int_var(0, 40000, ''); dy = m.new_int_var(0, 40000, '')
            m.add_abs_equality(dx, px - rx); m.add_abs_equality(dy, py - ry); ds.append(dx + dy)
        m.add(ds[0] + q(margin) <= ds[1])
    # objective
    terms = []
    def l1(a, b, weight):
        dx = m.new_int_var(0, 40000, ''); dy = m.new_int_var(0, 40000, '')
        m.add_abs_equality(dx, a[0] - b[0]); m.add_abs_equality(dy, a[1] - b[1]); terms.append(weight * (dx + dy))
    nloop = ndecap = 0
    pair_checks = []
    def resolvable(ref):
        return ref in V or any(k[0] == ref for k in fixed_pin)
    def toward_zone(point, zone, weight):
        """partner not solved yet (e.g. the barrier band is solved first): pull the pad to the partner's home zone
        rectangle (zero inside it), so U3 / T3 / U9 put their pins on the side where their decaps will be"""
        gx0, gy0, gx1, gy1 = ZR[zone]
        dx = m.new_int_var(0, 40000, ''); dy = m.new_int_var(0, 40000, '')
        m.add(dx >= gx0 - point[0]); m.add(dx >= point[0] - gx1); m.add(dy >= gy0 - point[1]); m.add(dy >= point[1] - gy1)
        terms.append(weight * (dx + dy))
    for ra, pa, rb, pb_, max_mm, weight, why in PAIRS:
        if not (ra in V or rb in V): continue
        if not (resolvable(ra) and resolvable(rb)):
            if resolvable(ra) and ra in V: toward_zone(pin(ra, pa), zone_of[rb], weight)
            elif resolvable(rb) and rb in V: toward_zone(pin(rb, pb_), zone_of[ra], weight)
            continue
        a, b = pin(ra, pa), pin(rb, pb_)
        dx = m.new_int_var(0, 40000, ''); dy = m.new_int_var(0, 40000, '')
        m.add_abs_equality(dx, a[0] - b[0]); m.add_abs_equality(dy, a[1] - b[1])
        terms.append(weight * (dx + dy))
        if max_mm:
            over = m.new_int_var(0, 80000, ''); m.add(over >= dx + dy - q(max_mm)); terms.append(LIMIT_OVERSHOOT_PENALTY * over)
        pair_checks.append((f'{ra}.{pa}', f'{rb}.{pb_}', max_mm, dx, dy))
    # connector groups: one shared board edge, long axis parallel to it, centre pitch, same rotation
    def edge_choice(name, members):
        e = [m.new_bool_var(f'{name}e{k}') for k in range(4)]; m.add_exactly_one(e)   # 0 left, 1 right, 2 top (y min), 3 bottom (y max)
        for r in members:
            m.add(V[r]['x'] <= X0 + q(0.5)).only_enforce_if(e[0]); m.add(V[r]['xe'] >= X1 - q(0.5)).only_enforce_if(e[1])
            m.add(V[r]['y'] <= Y0 + q(0.5)).only_enforce_if(e[2]); m.add(V[r]['ye'] >= Y1 - q(0.5)).only_enforce_if(e[3])
            for k, p in enumerate(V[r]['opts']):
                if p['w'] < p['h']:   # long axis vertical -> not allowed on the top / bottom edge
                    m.add_bool_or([e[2].Not(), V[r]['o'][k].Not()]); m.add_bool_or([e[3].Not(), V[r]['o'][k].Not()])
                if p['h'] < p['w']:
                    m.add_bool_or([e[0].Not(), V[r]['o'][k].Not()]); m.add_bool_or([e[1].Not(), V[r]['o'][k].Not()])
        return e
    for r in ([] if 'edge' in DEBUG_OFF else SINGLE_EDGE):
        if r in V: edge_choice(r, [r])
    for g in ([] if 'edge' in DEBUG_OFF else EDGE_GROUPS):
        members = [r for r in g['refs'] if r in V]
        if not members: continue
        e = edge_choice(g['name'], members)
        if g.get('same_rotation'):
            for r in members[1:]:
                first = members[0]
                for th in (0, 90, 180, 270):
                    a_ = [c for c, p in zip(V[first]['o'], V[first]['opts']) if p['th'] == th]
                    b_ = [c for c, p in zip(V[r]['o'], V[r]['opts']) if p['th'] == th]
                    if a_ and b_: m.add(sum(a_) == sum(b_))
        pitch = q(g.get('min_pitch_mm', 0.0))
        if pitch:
            for i, a_ in enumerate(members):
                for b_ in members[i + 1:]:
                    ca_x = V[a_]['x'] + V[a_]['xe']; cb_x = V[b_]['x'] + V[b_]['xe']   # 2 x centre
                    ca_y = V[a_]['y'] + V[a_]['ye']; cb_y = V[b_]['y'] + V[b_]['ye']
                    l = [m.new_bool_var('') for _ in range(4)]
                    m.add(ca_x + 2 * pitch <= cb_x).only_enforce_if(l[0]); m.add(cb_x + 2 * pitch <= ca_x).only_enforce_if(l[1])
                    m.add(ca_y + 2 * pitch <= cb_y).only_enforce_if(l[2]); m.add(cb_y + 2 * pitch <= ca_y).only_enforce_if(l[3])
                    horizontal = m.new_bool_var(''); m.add(horizontal == e[2] + e[3])
                    m.add_bool_or([l[0], l[1]]).only_enforce_if(horizontal); m.add_bool_or([l[2], l[3]]).only_enforce_if(horizontal.Not())
    for ra, pa, rb, pb_ in LOOPS:
        if (ra in V or rb in V) and ra in comps and rb in comps:
            l1(pin(ra, pa), pin(rb, pb_), LOOP_WEIGHT); nloop += 1
    def nearest(point, candidates, weight):
        ds = []
        for c in candidates:
            b = pin(*c); d = m.new_int_var(0, 80000, '')
            dx = m.new_int_var(0, 40000, ''); dy = m.new_int_var(0, 40000, '')
            m.add_abs_equality(dx, point[0] - b[0]); m.add_abs_equality(dy, point[1] - b[1]); m.add(d == dx + dy); ds.append(d)
        if len(ds) == 1: terms.append(weight * ds[0]); return
        lo = m.new_int_var(0, 80000, ''); m.add_min_equality(lo, ds); terms.append(weight * lo)
    for cap, pad, candidates in DECAPS:
        if cap in V or any(r in V for r, _ in candidates):
            nearest(pin(cap, pad), candidates, DECAP_WEIGHT); ndecap += 1
    for ic, p_, caps in COVERAGE:
        if ic in V or any(r in V for r, _ in caps):
            nearest(pin(ic, p_), caps, DECAP_WEIGHT); ndecap += 1
    for n, pins in net_pins.items():
        if n in GLOBAL or n in GROUND or len(pins) < 2 or len(pins) > 14: continue
        if not any(r in V for r, _ in pins): continue
        pts = [pin(r, num) for r, num in pins]
        weight = IC_NET_WEIGHT if any(is_ic(r) for r, _ in pins) else NET_WEIGHT
        lx = m.new_int_var(-1000, 40000, ''); hx = m.new_int_var(-1000, 40000, ''); ly = m.new_int_var(-40000, 40000, ''); hy = m.new_int_var(-40000, 40000, '')
        for a, b in pts:
            m.add(lx <= a); m.add(hx >= a); m.add(ly <= b); m.add(hy >= b)
        terms.append(weight * (hx - lx + hy - ly))
    terms.append(BOTTOM_PENALTY * sum(V[r]['top'].Not() for r in refs if len(V[r]['opts']) > 4))
    terms.append(BORROW_PENALTY * sum(flag for r in refs for flag, g in V[r]['inzone'] if g not in V[r]['own']))
    if soft_violations: terms.append(KEEPOUT_PENALTY * sum(v for _, _, v in soft_violations))
    # a feasibility run drops the objective (first solution only), except for the barrier parts: they solve in a second and the parts of
    # the other zones are placed around their real position (T3 takes a quarter of Z5; a pre-check without it said "room" 12-05)
    feasibility_only = bool(os.environ.get('FEASIBILITY_ONLY')) and group != [BZ] and item['kind'] != 'first'
    if not feasibility_only: m.minimize(sum(terms))
    elif soft_violations: m.minimize(KEEPOUT_PENALTY * sum(v for _, _, v in soft_violations))   # feasibility run: fewest given-up corridors
    main_seconds = SECONDS * max(1.0, len(refs) / 30)
    # floorplan key time_factor {zone: factor}: a zone that gains from a longer solve (12-06: Z5 with the neighbours' free space, objective 7.1 M at 176 s, 2.8 M at 528 s)
    main_seconds *= max([FLOORPLAN.get('time_factor', {}).get(g.split('#')[0], 1) for g in group])
    # the retry of a zone that already failed once: no long attempt with the full objective first (it did not find a solution the first time),
    # the objective-free solve gets the time, then the solution is improved from there
    hard_zone = any(g.split('#')[0] in RESCUE_FIRST_ZONES for g in group)   # floorplan key rescue_first_zones: zones known to have no solution in a plain long solve
    rescue_first = (bool(item.get('retried')) or hard_zone) and RESCUE_SECONDS > 0 and not feasibility_only
    solver = cp_model.CpSolver(); solver.parameters.max_time_in_seconds = 10.0 if rescue_first else main_seconds; solver.parameters.num_workers = os.cpu_count() or 8
    if os.environ.get('HINT_FIX'): solver.parameters.fix_variables_to_their_hinted_value = True   # test: is the hint feasible in this model?
    if os.environ.get('LADDER_CORE'): solver.parameters.num_workers = 1
    status = solver.solve(m)
    def hint_from(solution):
        m.clear_hints()
        for r in refs:
            for c in V[r]['o']: m.add_hint(c, solution.value(c))
            m.add_hint(V[r]['x'], solution.value(V[r]['x'])); m.add_hint(V[r]['y'], solution.value(V[r]['y']))
            for flag, g in V[r]['inzone']: m.add_hint(flag, solution.value(flag))
    if rescue_first and status == cp_model.FEASIBLE:
        # 12-06 run 10: the 10 s first try of a hard zone DID find a placement (Z5 of 10:3: objective 21 M, every part on a pour corridor) and the zone kept
        # it: improve it for the rest of the time with the placement as hint (the rescue below only runs when there was no solution at all)
        try:
            hint_from(solver)
            again = cp_model.CpSolver(); again.parameters.max_time_in_seconds = main_seconds; again.parameters.num_workers = os.cpu_count() or 8
            again_status = again.solve(m)
            print(f'    improved the 10 s placement: {again.status_name(again_status)} {again.wall_time:.0f}s objective {again.objective_value if again_status in (cp_model.OPTIMAL, cp_model.FEASIBLE) else None} (was {solver.objective_value:.0f})', flush=True)
            if again_status in (cp_model.OPTIMAL, cp_model.FEASIBLE) and again.objective_value <= solver.objective_value: solver, status = again, again_status
        except Exception as error:
            print('    improving the 10 s placement failed:', error, flush=True)
    if status == cp_model.UNKNOWN and not feasibility_only and RESCUE_SECONDS > 0:
        # no first solution within the limit (12-05: Z5 of 10:3 and 8:3, 44 parts, UNKNOWN after 176 s although the zone alone is feasible in seconds
        # without the objective): find any legal placement without the objective, then improve it from there. Nothing is relaxed.
        try:
            first = cp_model.CpSolver(); first.parameters.max_time_in_seconds = RESCUE_SECONDS * (2 if rescue_first else 1); first.parameters.num_workers = os.cpu_count() or 8
            m.clear_objective()
            if soft_violations: m.minimize(KEEPOUT_PENALTY * sum(v for _, _, v in soft_violations))
            first_status = first.solve(m)
            print(f'    rescue without objective: {first.status_name(first_status)} {first.wall_time:.0f}s', flush=True)
            if first_status in (cp_model.OPTIMAL, cp_model.FEASIBLE):
                hint_from(first)
                m.clear_objective(); m.minimize(sum(terms))
                second = cp_model.CpSolver(); second.parameters.max_time_in_seconds = main_seconds
                second.parameters.num_workers = os.cpu_count() or 8
                second_status = second.solve(m)
                print(f'    improved from it: {second.status_name(second_status)} {second.wall_time:.0f}s', flush=True)
                solver, status = (second, second_status) if second_status in (cp_model.OPTIMAL, cp_model.FEASIBLE) else (first, first_status)
        except Exception as error:
            print('    rescue failed:', error, flush=True)
    if os.environ.get('LADDER_CORE') and status == cp_model.INFEASIBLE:
        print('    ladder core:', [m.proto.variables[i].name for i in solver.sufficient_assumptions_for_infeasibility()])
    print(f'{"+".join(g[:3] for g in group):22s} parts {len(refs):3d} loops {nloop:2d} decaps {ndecap:3d} {solver.status_name(status)} {solver.wall_time:.0f}s objective {solver.objective_value if status in (cp_model.OPTIMAL, cp_model.FEASIBLE) else None}' + (f'   [{item["kind"]} pass: {" ".join(sorted(item["first"]))}]' if item['kind'] else ''), flush=True)
    if soft_violations and status in (cp_model.OPTIMAL, cp_model.FEASIBLE):
        given_up = sorted({(r, layer) for r, layer, v in soft_violations if solver.value(v)})
        print(f'    soft pour corridors: {len(given_up)} of {len(soft_violations)} part-layers overlap a foreign corridor', given_up if given_up else '', flush=True)
        corridor_overlaps.extend([r, layer, '+'.join(group)] for r, layer in given_up)
    # keep the hint (the per-zone solution) for this group when the joint solve is not better on the locked pairs:
    # fewer pairs over their limit first, then less total overshoot
    def lock_score(rows): return (sum(1 for a, b, mx, d in rows if mx and d > mx + 0.05), round(sum(max(0.0, d - mx) for a, b, mx, d in rows if mx), 1))
    hint_rows = None
    if hint and all(r in hint for r in refs):
        known = set(refs) | {k[0] for k in fixed_pin}
        hint_rows = [(row['a'], row['b'], row['max_mm'], row['distance_mm']) for row in hint_data.get('pairs', [])
                     if (row['a'].split('.')[0] in refs or row['b'].split('.')[0] in refs) and row['a'].split('.')[0] in known and row['b'].split('.')[0] in known]
    use_hint = False
    if status in (cp_model.OPTIMAL, cp_model.FEASIBLE):
        overshoot = [(a, b, mx, (solver.value(dx) + solver.value(dy)) / Q) for a, b, mx, dx, dy in pair_checks]
        if hint_rows is not None and lock_score(hint_rows) < lock_score(overshoot):
            print(f'    joint solve {lock_score(overshoot)} worse than the hint {lock_score(hint_rows)} (pairs over, total overshoot mm): keeping the hint', flush=True)
            use_hint = True
    elif hint_rows is not None:
        print('    joint solve failed: keeping the hint', flush=True); use_hint = True
    else:
        retry_zones = {g.split('#')[0] for g in group} - INSET_OFF_ZONES
        if AUTO_RETRY and retry_zones and not item.get('retried'):
            INSET_OFF_ZONES.update(retry_zones); item['retried'] = True; QUEUE.insert(0, item)
            print(f'    no solution in {solver.wall_time:.0f} s: trying {", ".join(sorted(retry_zones))} once more without the zone-edge inset', flush=True)
            continue
        for g in group: result[g] = None; failed_status[g] = solver.status_name(status)
        if os.environ.get('STOP_ON_FAIL'): break   # the plan is lost already: do not spend the other zones' solve time
        continue
    if use_hint: overshoot = hint_rows
    broken = [(a, b, mx, d) for a, b, mx, d in overshoot if mx and d > mx + 0.05]
    print(f'    pairs {len(overshoot)}, over the limit {len(broken)}', flush=True)
    for a, b, mx, d in broken: print(f'      {a} - {b}: {d:.1f} mm > {mx} mm')
    pair_report.extend(overshoot)
    for r in refs:
        if use_hint:
            h_ = hint[r]; k = next(i for i, p_ in enumerate(V[r]['opts']) if p_['side'] == h_['side'] and p_['th'] == h_['rot']); p = V[r]['opts'][k]
            x, y = q(h_['cx']) - q(p['centre'][0]), q(h_['cy']) - q(p['centre'][1]); placed_zone = h_['zone']
        else:
            k = next(i for i, c in enumerate(V[r]['o']) if solver.value(c)); p = V[r]['opts'][k]
            x, y = solver.value(V[r]['x']), solver.value(V[r]['y'])
            placed_zone = next(g for flag, g in V[r]['inzone'] if solver.value(flag))
        if placed_zone.split('#')[0] != zone_of[r]: print('    borrowed:', r, zone_of[r], '->', placed_zone)
        result[r] = dict(cx=round((x + q(p['centre'][0])) / Q, 3), cy=round((y + q(p['centre'][1])) / Q, 3), rot=p['th'], side=p['side'],
                         zone=placed_zone, home_zone=zone_of[r])
        register_placed(r, p, x, y)
json.dump({'zones_mm': {z: [v / Q for v in r] for z, r in ZR.items()}, 'parts': expand_blocks({k: v for k, v in result.items() if k in comps}),
           'failed_zones': [z for z, v in result.items() if v is None], 'failed_status': failed_status,
           'corridor_overlaps': corridor_overlaps,
           'pairs': [dict(a=a, b=b, max_mm=mx, distance_mm=d) for a, b, mx, d in pair_report]}, open(OUT_PATH, 'w'), indent=1)
print('wrote', OUT_PATH, 'failed', [z for z, v in result.items() if v is None])
