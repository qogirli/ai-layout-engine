#!/usr/bin/env python3
"""Why is a zone's full placement infeasible?  Deletion filters over (1) the zone's parts and (2) rule families.

Every solve is module_place.py on ONE zone (SEQUENTIAL, ONLY_ZONES = the barrier parts first, then the zone; FEASIBILITY_ONLY: no
objective, so the solver stops at the first solution and an infeasible model is proven in about a second).

  1. the zone's parts (fixed terminals + flexible parts) are removed one by one; a part stays removed when the rest is
     still infeasible.  What is left is a minimal infeasible set of parts.
  2. on that set, the rule families are switched off one by one in the same way; what stays on is the cause.
  3. the other direction as a cross-check: all families off (should be feasible), then one family on at a time.

usage: diagnose_infeasible.py DATA_DIR VARIANT ZONE[,ZONE...] [seconds per solve]
needs  DATA_DIR/results/stage3/CP15/variant_<tag>/plan23_floorplan.json  and  .../trunk_first/hv_place_final.json
output DATA_DIR/results/diagnose/infeasible_<tag>/summary.txt (+ the floorplan and log of every solve), or DIAG_OUT/ if that is set
"""
import json, os, re, shutil, subprocess, sys

data, variant, zones = os.path.abspath(sys.argv[1]), sys.argv[2], sys.argv[3].split(',')
seconds = sys.argv[4] if len(sys.argv) > 4 else '10'
tag = variant.replace(':', '_')
src = f'{data}/results/stage3/CP15/variant_{tag}'
out = os.environ.get('DIAG_OUT') or f'{data}/results/diagnose/infeasible_{tag}'
shutil.rmtree(out, ignore_errors=True); os.makedirs(out)
shutil.copy(f'{src}/trunk_first/hv_place_final.json', out)
base = json.load(open(f'{src}/plan23_floorplan.json')); base['fixed_from'] = 'hv_place_final.json'
# the barrier parts (T3 stands across the lower edge of Z5 ...) are placed first in every solve, like in the full placement: a zone checked
# without them looked feasible in run 9 (pre-check and diagnosis) and then had no solution next to the real T3
barrier_refs = sorted({r for seg in base.get('isolation', {}).get('segments', []) for r in seg['refs']})
py = os.environ.get('PY', sys.executable)
summary = open(f'{out}/summary.txt', 'w', encoding='utf-8')
counter = [0]

def say(text=''):
    print(text, flush=True); summary.write(text + '\n'); summary.flush()

# rule families: (name, change to the floorplan dict, DEBUG_OFF family)
FAMILIES = [
    ('keepouts_F.Cu', lambda f: [f.get(k, {}).pop('F.Cu', None) for k in ('trunk_keepouts', 'trunk_keepouts_by_net')], None),
    ('keepouts_B.Cu', lambda f: [f.get(k, {}).pop('B.Cu', None) for k in ('trunk_keepouts', 'trunk_keepouts_by_net')], None),
    ('ladders', lambda f: f.update(ladders=[]), None),
    ('pin_order', lambda f: f.update(pin_order=[]), None),
    ('pin_align', lambda f: f.update(pin_align=[]), None),
    ('closer', lambda f: f.update(closer=[]), None),
    ('halos', lambda f: [f.pop(k, None) for k in ('fanout_halo', 'escape_halo_mm')], None),
    ('regions', lambda f: f.update(regions={}), None),
    ('holes', None, 'holes'),
    ('clearance', None, 'clearance'),
    ('inset', None, 'inset'),
    ('edge', None, 'edge'),
    ('constraints', None, 'NO_CONSTRAINTS'),
]

def solve(zone, parts, off=(), name=None):
    """status of module_place on one zone with only `parts` (None = all) and the families in `off` switched off"""
    counter[0] += 1
    name = f'{counter[0]:03d}_{name or "solve"}'
    f = json.loads(json.dumps(base))
    if parts is not None: f['only_parts'] = list(parts) + barrier_refs
    env = dict(os.environ, SEQUENTIAL='1', ONLY_ZONES=f'Barrier_Straddle,{zone}', FEASIBILITY_ONLY='1', SHOW_MEMBERS='1', PYTHONUTF8='1', PYTHONUNBUFFERED='1')
    debug_off = []
    for fam, change, switch in FAMILIES:
        if fam not in off: continue
        if change: change(f)
        elif switch == 'NO_CONSTRAINTS': env['NO_CONSTRAINTS'] = '1'
        else: debug_off.append(switch)
    if debug_off: env['DEBUG_OFF'] = ','.join(debug_off)
    json.dump(f, open(f'{out}/{name}.json', 'w'), indent=1)
    run = subprocess.run([py, 'module_place.py', f'{out}/{name}.json', f'{out}/{name}_result.json', seconds], cwd=f'{data}/stage2_cpsat', env=env,
                         capture_output=True, text=True, errors='replace')
    log = run.stdout + run.stderr
    open(f'{out}/{name}.log', 'w', encoding='utf-8').write(log)
    os.remove(f'{out}/{name}_result.json') if os.path.exists(f'{out}/{name}_result.json') else None
    status = re.findall(r' parts +\d+ loops +\d+ decaps +\d+ (\w+) ', log)   # the last one: the barrier group comes first
    members = re.findall(r'MEMBERS (\{.*\})', log)
    return (status[-1] if status else ('EMPTY' if 'Traceback' not in log else 'CRASH')), (json.loads(members[-1]) if members else None), name

for zone in zones:
    say(f'==================== {zone}')
    status, members, name = solve(zone, None, name=f'{zone}_all')
    say(f'all parts, all rules: {status}')
    if members is None: say('  no members printed (see the log)'); continue
    fixed, flexible = members['fixed'], members['flexible']
    say(f'  fixed ({len(fixed)}): {" ".join(fixed)}'); say(f'  flexible ({len(flexible)}): {" ".join(flexible)}')
    if status != 'INFEASIBLE': say('  not infeasible: nothing to filter'); continue
    # 1. minimal infeasible set of parts: flexible parts first, so that "the fixed parts alone are already infeasible" shows up
    keep = fixed + flexible
    for part in flexible + fixed:
        trial = [p for p in keep if p != part]
        if not trial: continue
        if solve(zone, trial, name=f'{zone}_without_{part}')[0] == 'INFEASIBLE': keep = trial
    say(f'minimal infeasible parts ({len(keep)}): {" ".join(keep)}   (fixed among them: {" ".join(p for p in keep if p in fixed)})')
    # 2. minimal set of rule families on those parts
    off = []
    for fam, _, _ in FAMILIES:
        if solve(zone, keep, off + [fam], name=f'{zone}_off_{fam}')[0] == 'INFEASIBLE': off.append(fam)
    needed = [fam for fam, _, _ in FAMILIES if fam not in off]
    say(f'  with these parts the infeasibility needs the rule families: {", ".join(needed) or "none (parts + zone alone)"}')
    say(f'  (switched off without effect: {", ".join(off)})')
    # 3. cross-check in the other direction, all parts of the zone
    everything = [fam for fam, _, _ in FAMILIES]
    say(f'all parts, every family off: {solve(zone, None, everything, name=f"{zone}_alloff")[0]}')
    for fam in everything:
        say(f'all parts, only {fam} on: {solve(zone, None, [x for x in everything if x != fam], name=f"{zone}_only_{fam}")[0]}')
    say(f'minimal parts, every family off: {solve(zone, keep, everything, name=f"{zone}_min_alloff")[0]}')
    for fam in everything:
        say(f'minimal parts, only {fam} on: {solve(zone, keep, [x for x in everything if x != fam], name=f"{zone}_min_only_{fam}")[0]}')
say('diagnose done')
