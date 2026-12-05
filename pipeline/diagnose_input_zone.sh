#!/usr/bin/env bash
# Why is every enlarged input zone infeasible? Solve Z1 (and Z8) of one variant alone with parts of the rules switched off.
# usage: diagnose_input_zone.sh DATA_DIR VARIANT     output: DATA_DIR/results/diagnose/input_zone_<variant>/ (summary.txt + logs)
set -u
data=$(cd "$1" && pwd); variant=$2; tag=${variant/:/_}
PY=${PY:-python3}; export PYTHONUTF8=1 PYTHONUNBUFFERED=1
out=$data/results/diagnose/input_zone_$tag; rm -rf "$out"; mkdir -p "$out"
cd "$data/stage2_cpsat"
PICK_VARIANT=$variant $PY pick_floorplan.py plan22_floorplan.json "$out/unused.json" 5 > "$out/pick.log" 2>&1
trial=_pick/trial_${variant/:/_}.json
[ -f "$trial" ] || trial=$(ls _pick/trial_*.json | head -1)
cp "$trial" "$out/variant_floorplan.json"
$PY - "$out" <<'PYEOF'
import json, sys, os
out = sys.argv[1]; base = json.load(open(os.path.join(out, 'variant_floorplan.json')))
def save(name, f): json.dump(f, open(os.path.join(out, name + '.json'), 'w'), indent=1)
f = json.loads(json.dumps(base)); f.pop('escape_halo_mm', None); save('no_halo', f)
f = json.loads(json.dumps(base)); f['ladders'] = []; save('no_ladder', f)
f = json.loads(json.dumps(base)); f.pop('escape_halo_mm', None); f['ladders'] = []; save('no_halo_no_ladder', f)
f = json.loads(json.dumps(base)); f['zones_mm']['Z1_ACInput_EMI'] = f['zones_mm']['Z1_ACInput_EMI'][0]; f.pop('escape_halo_mm', None); save('original_z1_no_halo', f)
f = json.load(open('plan22_floorplan.json')); save('plan22_unchanged', f)
PYEOF
solve() {   # name zones seconds [extra env]
    local name=$1 zones=$2 seconds=$3; shift 3
    env "$@" SEQUENTIAL=1 ONLY_ZONES=$zones $PY module_place.py "$out/$name.json" "$out/${name}_${zones%%,*}_place.json" "$seconds" > "$out/${name}_${zones%%,*}.log" 2>&1
    echo "== $name [$zones] $*" >> "$out/summary.txt"
    grep -E " parts |ladder core|INFEASIBLE|over the limit" "$out/${name}_${zones%%,*}.log" >> "$out/summary.txt"
}
solve variant_floorplan Z1_ACInput_EMI 60 LADDER_CORE=1
solve no_halo Z1_ACInput_EMI 60
solve no_ladder Z1_ACInput_EMI 60
solve no_halo_no_ladder Z1_ACInput_EMI 60
solve original_z1_no_halo Z1_ACInput_EMI 60
solve plan22_unchanged Z1_ACInput_EMI 60
solve variant_floorplan Z8_MCU_Analog 300
solve plan22_unchanged Z8_MCU_Analog 300
echo "diagnose done $(date -u +%FT%TZ)"
