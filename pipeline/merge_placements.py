"""merge_placements.py BEFORE PART OUT ZONES [PARTS]

BEFORE = the result of an earlier (full or partial) placement, PART = a placement run that solved only the zones ZONES (comma separated) with
the rest preloaded (PRELOAD_PLACED=BEFORE, ONLY_ZONES=ZONES). OUT = BEFORE with the parts of ZONES replaced by those of PART, the failed zones and
their status of PART (zones before ZONES cannot fail: they are the preloaded ones). Pair checks and corridor overlaps of the replaced parts come
from PART; those between parts that stayed come from BEFORE.
With PARTS (comma separated; a local re-place, ONLY_PARTS in the floorplan) only those parts are replaced, the rest of their zones stays as in BEFORE."""
import json, sys

before = json.load(open(sys.argv[1], encoding='utf-8')); part = json.load(open(sys.argv[2], encoding='utf-8'))
solved = {z.split('#')[0] for z in sys.argv[4].split(',') if z}


def zone_of(entry):
    return (entry.get('home_zone') or entry.get('zone') or '').split('#')[0]


only_parts = {r for r in sys.argv[5].split(',') if r} if len(sys.argv) > 5 else None
replaced = set(part['parts']) if only_parts else {r for r, v in before['parts'].items() if zone_of(v) in solved} | set(part['parts'])
merged = dict(part)
merged['parts'] = {r: v for r, v in before['parts'].items() if r not in replaced}
merged['parts'].update(part['parts'])
ref_of = lambda name: name.split('.')[0]
merged['pairs'] = [p for p in before.get('pairs', []) if ref_of(p['a']) not in replaced and ref_of(p['b']) not in replaced] + part.get('pairs', [])
merged['corridor_overlaps'] = [c for c in before.get('corridor_overlaps', []) if c[0] not in replaced] + part.get('corridor_overlaps', [])
merged['zones_mm'] = before.get('zones_mm', part.get('zones_mm'))
json.dump(merged, open(sys.argv[3], 'w', encoding='utf-8'), indent=1)
print(f"merged: {len(before['parts'])} before + {len(part['parts'])} new -> {len(merged['parts'])} parts, failed zones {merged.get('failed_zones')}")
