#!/usr/bin/env bash
# Why is the full placement (plan23) infeasible in Z1 / Z2? Solve each zone alone from a variant's plan23_floorplan.json with
# one ingredient switched off at a time (trunk keepouts per layer, ladder, pin rules, halos, spacing).
# usage: diagnose_full_placement.sh DATA_DIR VARIANT [seconds]   needs results/stage3/CP15/variant_<tag>/plan23_floorplan.json
# output: DATA_DIR/results/diagnose/full_placement_<tag>/summary.txt (+ logs)
set -u
data=$(cd "$1" && pwd); variant=$2; seconds=${3:-20}; tag=${variant/:/_}
PY=${PY:-python3}; export PYTHONUTF8=1 PYTHONUNBUFFERED=1
src=$data/results/stage3/CP15/variant_$tag
out=$data/results/diagnose/full_placement_$tag; rm -rf "$out"; mkdir -p "$out"
cp "$src/plan23_floorplan.json" "$src/trunk_first/hv_place_final.json" "$out/" 2>/dev/null
cd "$data/stage2_cpsat"
$PY - "$out" <<'PYEOF'
import json, sys, os
out = sys.argv[1]; base = json.load(open(os.path.join(out, 'plan23_floorplan.json')))
# fixed_from is relative to the floorplan's own folder: the copy sits next to hv_place_final.json
base['fixed_from'] = 'hv_place_final.json'
def save(name, change):
    f = json.loads(json.dumps(base)); change(f); json.dump(f, open(os.path.join(out, name + '.json'), 'w'), indent=1)
save('baseline', lambda f: None)
save('no_keepouts', lambda f: f.pop('trunk_keepouts', None))
save('keepouts_front_only', lambda f: f['trunk_keepouts'].pop('B.Cu', None))
save('keepouts_back_only', lambda f: f['trunk_keepouts'].pop('F.Cu', None))
save('no_ladder', lambda f: f.update(ladders=[]))
save('no_pin_rules', lambda f: f.update(pin_order=[], pin_align=[], closer=[]))
save('no_halos', lambda f: [f.pop(k, None) for k in ('fanout_halo', 'escape_halo_mm')])
save('no_spacing', lambda f: f.pop('spacing', None))
save('nothing', lambda f: (f.pop('trunk_keepouts', None), f.update(ladders=[], pin_order=[], pin_align=[], closer=[]), [f.pop(k, None) for k in ('fanout_halo', 'escape_halo_mm', 'spacing')]))
print(len(base.get('trunk_keepouts', {}).get('F.Cu', [])), 'F.Cu keepout rects', len(base.get('trunk_keepouts', {}).get('B.Cu', [])), 'B.Cu keepout rects')
PYEOF
for zone in Z1_ACInput_EMI Z2_Heater; do
  for name in baseline no_keepouts keepouts_front_only keepouts_back_only no_ladder no_pin_rules no_halos no_spacing nothing; do
    SEQUENTIAL=1 ONLY_ZONES=$zone LADDER_CORE=$([ "$name" = baseline ] && echo 1 || echo "") $PY module_place.py "$out/$name.json" "$out/${name}_$zone.json" "$seconds" > "$out/${name}_$zone.log" 2>&1
    echo "== $zone / $name" >> "$out/summary.txt"
    grep -E " parts |ladder core|failed zones|Traceback|Error" "$out/${name}_$zone.log" | cut -c1-300 >> "$out/summary.txt"
  done
done
echo "diagnose done $(date -u +%FT%TZ)"
