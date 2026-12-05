"""Floorplan iteration rule 1 (deterministic): a part locked to a part of another zone moves into that zone.
For every pin pair in rules/placement_constraints.json with weight >= MIN_WEIGHT whose two parts sit in different
zones, the part with fewer pads follows the part with more pads (a decap follows its IC, a gate resistor its triac,
a freewheel diode its relay). Parts locked to a barrier part (T3, U3, U9 ...) stay: the barrier band straddles two
domains, so instead the floorplan must put their zone against the band (see cpsat_two_stage_place.py).
Edits stage2_kicad/zones.json (refs lists) and stage2_kicad/zone_assignments.json in place and prints every move.
usage: python apply_lock_zone_rule.py [--dry-run]"""
import json, os, sys, re, collections
here = os.path.dirname(os.path.abspath(__file__))
MIN_WEIGHT = 20
BARRIER = 'Barrier_Straddle'
zones_path = os.path.join(here, 'zones.json'); assign_path = os.path.join(here, 'zone_assignments.json')
zones = json.load(open(zones_path, encoding='utf-8-sig'))
assignment = json.load(open(assign_path, encoding='utf-8'))
zone_of = dict(assignment); zone_of.update({r: z for z, v in zones.items() for r in v['refs']})
constraints = json.load(open(os.path.join(here, '../rules/placement_constraints.json'), encoding='utf-8'))
# pad count per part from the original board
text = open(os.path.join(here, 'cand_O_original.kicad_pcb'), encoding='utf-8').read()
pad_count = collections.Counter()
for block in re.split(r'\n\t\(footprint ', text)[1:]:
    ref = re.search(r'\(property "Reference" "([^"]+)"', block)
    if ref: pad_count[ref.group(1)] = len(re.findall(r'\n\t\t\(pad ', block))
moves = {}
for p in constraints['pairs']:
    if p['weight'] < MIN_WEIGHT: continue
    a, b = p['a'].split('.')[0], p['b'].split('.')[0]
    if zone_of[a] == zone_of[b] or BARRIER in (zone_of[a], zone_of[b]): continue
    follower, leader = (a, b) if pad_count[a] <= pad_count[b] else (b, a)
    target = zone_of[leader]
    if follower in moves and moves[follower][0] != target:
        print(f'conflict: {follower} locked to {moves[follower][1]} ({moves[follower][0]}) and {leader} ({target}), kept first')
        continue
    moves.setdefault(follower, (target, leader, p['why']))
for follower, (target, leader, why) in sorted(moves.items()):
    print(f'{follower:5s} {zone_of[follower]:22s} -> {target:22s} follows {leader} ({why})')
if '--dry-run' in sys.argv: sys.exit(0)
for follower, (target, *_ ) in moves.items():
    for z, v in zones.items():
        if follower in v['refs']: v['refs'].remove(follower)
    zones[target]['refs'].append(follower)
    assignment[follower] = target
json.dump(zones, open(zones_path, 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
with open(assign_path, 'w', encoding='utf-8') as out: json.dump(assignment, out, indent=2, sort_keys=True); out.write('\n')
print(len(moves), 'parts moved')
