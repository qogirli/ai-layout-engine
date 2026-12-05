"""Trunk-first placement loop (rule C14, 12-05; runs on lyl).

The high-current parts (terminals of rules/power_trunks.json) are placed ALONE, the pours are routed between them, and
wherever two pours could not pass (conflict) or a terminal could not be reached, the two parts around that spot get an
extra pad-box gap ('spacing' in the floorplan) and the high-current parts are placed again. Deterministic: same input,
same result. When every trunk routes cleanly, it writes a floorplan for the full placement: high-current parts fixed,
pour corridors (+ clearance) as keepouts for every other part (stage3_pi/trunk_feedback.py).

usage: <venv python> trunk_first_loop.py base_floorplan.json work_dir [iterations] [seconds_per_zone]
needs: KiCad python (apply_placement.py) at KICAD_PYTHON, the venv python running this script for module_place / router."""
import sys, os, json, math, subprocess, collections, shutil
here = os.path.dirname(os.path.abspath(__file__)); root = os.path.dirname(here)
sys.path.insert(0, os.path.join(root, 'stage2_cpsat'))
from kicad_sexpr_render import parse, find

base_path, work = sys.argv[1], sys.argv[2]
ITERATIONS = int(sys.argv[3]) if len(sys.argv) > 3 else 20
SECONDS = sys.argv[4] if len(sys.argv) > 4 else '40'
STEP_MM = 4.0           # extra gap added per conflict, per iteration
KICAD_PYTHON = os.environ.get('KICAD_PYTHON') or os.path.join(os.environ.get('LOCALAPPDATA', ''), r'Programs\KiCad\10.0\bin\python.exe')
os.makedirs(work, exist_ok=True)
spec = json.load(open(os.path.join(root, 'rules/power_trunks.json'), encoding='utf-8'))
terminal_parts = sorted({n.split('.')[0] for t in spec['trunks'] for n in t['terminals']})
base_early = json.load(open(base_path))
# big parts that are not trunk terminals but must be placed with them, or they find no free area later (T2, 12-05)
extra_parts = sorted(set(base_early.get('hv_first_extra', [])) - set(terminal_parts))
placed_parts = terminal_parts + extra_parts
trunk_nets = {t['net'] for t in spec['trunks']}
HV_ZONES = 'Z1_ACInput_EMI,Z3_Rectifier_Bus,Z4_IPM_Motor,Z2_Heater'
base = json.load(open(base_path))
log = open(os.path.join(work, 'loop.log'), 'a', encoding='utf-8')
def say(*a):
    text = ' '.join(str(x) for x in a); print(text, flush=True); log.write(text + '\n'); log.flush()

def pads_of(board_path):
    """[(ref, net, x, y)] of the trunk-net pads on the board (centres only)"""
    out = []
    tree = parse(open(board_path, encoding='utf-8').read())
    for fp in find(tree, 'footprint'):
        at = find(fp, 'at')[0]; fx, fy = float(at[1]), float(at[2]); rot = float(at[3]) if len(at) > 3 else 0.0
        ref = next((p[2] for p in find(fp, 'property') if p[1] == 'Reference'), '?')
        if ref not in placed_parts: continue
        a = math.radians(rot)
        for pd in find(fp, 'pad'):
            n = find(pd, 'net'); net = n[0][-1] if n else ''
            if not net: continue
            pat = find(pd, 'at')[0]; px, py = float(pat[1]), float(pat[2])
            out.append((ref, net, fx + px * math.cos(a) + py * math.sin(a), fy - px * math.sin(a) + py * math.cos(a)))
    return out

def box_gap(pads, a, b):
    """gap between the pad-centre boxes of parts a and b (max of the x and y gaps, negative = overlapping)"""
    def bx(r):
        xs = [x for rr, _, x, _ in pads if rr == r]; ys = [y for rr, _, _, y in pads if rr == r]
        return min(xs), min(ys), max(xs), max(ys)
    A, B = bx(a), bx(b)
    return max(B[0] - A[2], A[0] - B[2], B[1] - A[3], A[1] - B[3])

spacing = {}   # (a, b) sorted -> mm
rejected, pending, last_added = set(), [], None
for a, b, mm in base.get('spacing', []): spacing[tuple(sorted((a, b)))] = mm
for it in range(ITERATIONS):
    fp_path = os.path.join(work, f'hv_floorplan_{it}.json'); place_path = os.path.join(work, f'hv_place_{it}.json')
    board_path = os.path.join(work, f'hv_{it}.kicad_pcb'); trunks_path = os.path.join(work, f'hv_trunks_{it}.json')
    plan = dict(base); plan['only_parts'] = placed_parts; plan['spacing'] = [[a, b, mm] for (a, b), mm in sorted(spacing.items())]
    json.dump(plan, open(fp_path, 'w'), indent=1)
    env = dict(os.environ, SEQUENTIAL='1', ONLY_ZONES=HV_ZONES, PYTHONUTF8='1')
    r = subprocess.run([sys.executable, os.path.join(root, 'stage2_cpsat/module_place.py'), os.path.abspath(fp_path), os.path.abspath(place_path), SECONDS],
                       cwd=os.path.join(root, 'stage2_cpsat'), env=env, capture_output=True, text=True, encoding='utf-8', errors='replace')
    status = [l for l in r.stdout.splitlines() if ' parts ' in l or 'over the limit' in l or 'wrote' in l]
    say(f'--- iteration {it}: spacing pairs {len(spacing)}'); [say('  ' + l.strip()) for l in status]
    placed = json.load(open(place_path)) if os.path.exists(place_path) else None
    if not placed or placed.get('failed_zones'):
        if last_added is None: say('  placement failed without a new gap: stop'); break
        say(f'  placement infeasible with gap {last_added}: undo it, never ask for it again')
        rejected.add(last_added[0]); spacing.pop(last_added[0]) if last_added[1] is None else spacing.__setitem__(last_added[0], last_added[1])
        last_added = None
        pending = [(k, v, c) for k, v, c in pending if k not in rejected]
        if not pending: say('  no gap left to try: stop'); break
        key, mm, cells = pending.pop(0); last_added = (key, spacing.get(key)); spacing[key] = mm
        say(f'  next gap {key} {mm} mm'); continue
    subprocess.run([KICAD_PYTHON, os.path.join(root, 'stage2_cpsat/apply_placement.py'), os.path.join(root, 'stage2_kicad/cand_O_original.kicad_pcb'),
                    place_path, board_path], check=True, capture_output=True)
    env = dict(os.environ, TRUNK_TERMINALS_ONLY='1', TRUNK_ITER='20', PYTHONUTF8='1')
    r = subprocess.run([sys.executable, os.path.join(here, 'power_trunks.py'), board_path, os.path.abspath(fp_path), trunks_path],
                       cwd=here, env=env, capture_output=True, text=True, encoding='utf-8', errors='replace')
    tr = json.load(open(trunks_path))
    conflicts, failed = tr.get('conflicts', []), tr.get('failed', {})
    lengths = {x['net']: (x.get('length_mm'), x.get('detour_ratio')) for x in tr['report'] if 'length_mm' in x}
    say(f'  trunks: conflicts {len(conflicts)}, failed {failed}, lengths {lengths}')
    long_detours = {x['net']: (x['length_mm'], x['terminal_mst_mm'], x['detour_ratio']) for x in tr['report']
                    if 'length_mm' in x and x.get('detour_ratio') and x['detour_ratio'] > 1.5 and x['length_mm'] - x['terminal_mst_mm'] > 5.0}
    say(f'  detours over rule C12 (>1.5x and >5 mm extra; length, tree minimum, ratio): {long_detours}')
    if not conflicts and not failed:
        say('  all trunks route cleanly'); shutil.copy(trunks_path, os.path.join(work, 'hv_trunks_final.json'))
        shutil.copy(place_path, os.path.join(work, 'hv_place_final.json')); shutil.copy(fp_path, os.path.join(work, 'hv_floorplan_final.json'))
        break
    pads = pads_of(board_path)
    requests = collections.defaultdict(float); weight = collections.Counter()
    def request(spot, net_a, net_b, cells=1):
        """the part with a net_a pad nearest the spot and the part with a net_b pad nearest it (another part)"""
        pa = sorted((math.dist(spot, (x, y)), ref) for ref, net, x, y in pads if net == net_a)
        pb = sorted((math.dist(spot, (x, y)), ref) for ref, net, x, y in pads if net == net_b)
        if not pa or not pb: return
        a = pa[0][1]; b = next((ref for d, ref in pb if ref != a), None)
        if b is None: return
        key = tuple(sorted((a, b)))
        if key in rejected: return
        requests[key] = max(requests[key], max(box_gap(pads, a, b), spacing.get(key, 0.0)) + STEP_MM); weight[key] += cells
    for c in conflicts: request((c['x'], c['y']), c['a'], c['b'], c['cells'])
    for net, names in failed.items():
        for name in names:
            ref = name.split('.')[0]; mine = [(x, y) for rr, nn, x, y in pads if rr == ref and nn == net]
            if not mine: continue
            spot = mine[0]
            others = sorted((math.dist(spot, (x, y)), nn) for rr, nn, x, y in pads if nn != net and nn in trunk_nets and rr != ref)
            if others: request(spot, net, others[0][1], 500)
        # the start of the net's tree (its first terminal) may be the sealed side: open it too
        first = next(t['terminals'][0] for t in spec['trunks'] if t['net'] == net)
        mine = [(x, y) for rr, nn, x, y in pads if rr == first.split('.')[0] and nn == net]
        if mine:
            others = sorted((math.dist(mine[0], (x, y)), nn) for rr, nn, x, y in pads if nn != net and nn in trunk_nets and rr != first.split('.')[0])
            if others: request(mine[0], net, others[0][1], 500)
    # one gap per iteration, the most-contested pair first (a placement that gets infeasible undoes only that gap)
    pending = sorted(((k, round(v, 2), weight[k]) for k, v in requests.items()), key=lambda t: -t[2])
    say('  gap requests', pending)
    if not pending: say('  nothing to ask for: stop'); break
    key, mm, cells = pending.pop(0); last_added = (key, spacing.get(key)); spacing[key] = mm
else:
    say('iterations used up')
say('spacing', spacing)
