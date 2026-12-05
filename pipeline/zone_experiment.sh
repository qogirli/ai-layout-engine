#!/usr/bin/env bash
# One quick experiment on a zone of the full placement (default Z5_FlybackPrimary), with the barrier parts placed first like in the real run.
# Answers "what makes this zone infeasible / hard" in a few minutes instead of the 45 minutes of a full placement; several experiments run in
# parallel as the matrix of .github/workflows/zone-experiments.yml.
# usage: zone_experiment.sh DATA_DIR VARIANT(10_3) EXPERIMENT [seconds per 30 parts, default 120] [zone]
# needs  DATA_DIR/results/stage3/CP15/variant_<tag>/plan23_floorplan.json and trunk_first/hv_place_final.json (written by run_trunk_first.sh)
# output DATA_DIR/results/diagnose/zone_experiments/<tag>_<zone prefix>_<experiment>/ : floorplan.json, log.txt, result.json, summary.txt
# every solve is module_place.py, SEQUENTIAL, ONLY_ZONES = Barrier_Straddle + the zone, FEASIBILITY_ONLY (no objective; the barrier keeps its own)
set -u
pipeline_dir=$(cd "$(dirname "$0")" && pwd)
data=$(cd "$1" && pwd); tag=${2/:/_}; exp=$3; seconds=${4:-120}; zone=${5:-Z5_FlybackPrimary}
PY=${PY:-python3}; export PYTHONUTF8=1 PYTHONUNBUFFERED=1
src=$data/results/stage3/CP15/variant_$tag
out=$data/results/diagnose/zone_experiments/${tag}_${zone%%_*}_$exp
rm -rf "$out"; mkdir -p "$out/trunk_first"
for f in plan23_floorplan.json; do [ -f "$src/$f" ] || { echo "missing $src/$f"; exit 1; }; done
cp "$src/plan23_floorplan.json" "$out/floorplan.json"; cp "$src/trunk_first/hv_place_final.json" "$out/trunk_first/"
export KEEPOUT_PENALTY=${KEEPOUT_PENALTY:-30000}
# the experiment name is a list of switches joined by "+", e.g. no_t2+inset_off+seq_fixed
only_zones=Barrier_Straddle,$zone; extra_patch='{}'
IFS='+' read -ra switches <<< "$exp"
for switch in "${switches[@]}"; do
    case "$switch" in
        base) ;;
        long) seconds=480 ;;                                          # is the zone only hard, not infeasible?
        inset_off) export INSET_OFF_ZONES=$zone ;;                    # no zone-edge inset (reserve for later neighbours)
        no_t2) extra_patch=$($PY -c "import json,sys; d=json.loads(sys.argv[1]); d['zone_override']={}; print(json.dumps(d))" "$extra_patch") ;;   # T2 (mains voltage-sense transformer, 19.8 x 10.7 mm THT) not in this zone
        no_corridors) extra_patch=$($PY -c "import json,sys; d=json.loads(sys.argv[1]); d.update(trunk_keepouts={}, trunk_keepouts_by_net={}); print(json.dumps(d))" "$extra_patch") ;;   # pour corridors off
        no_halos) extra_patch=$($PY -c "import json,sys; d=json.loads(sys.argv[1]); d.update(fanout_halo=[], escape_halo_mm={}); print(json.dumps(d))" "$extra_patch") ;;
        holes_off) export DEBUG_OFF=${DEBUG_OFF:+$DEBUG_OFF,}holes ;;
        clearance_off) export DEBUG_OFF=${DEBUG_OFF:+$DEBUG_OFF,}clearance ;;
        edge_off) export DEBUG_OFF=${DEBUG_OFF:+$DEBUG_OFF,}edge ;;
        no_constraints) export NO_CONSTRAINTS=1 ;;                    # no pair / connector-edge table
        seq_fixed)                                                    # exactly the situation of the full placement: every part the earlier zones placed stays where the run put it
            [ -f "$src/plan23_sequential.json" ] || { echo "missing plan23_sequential.json"; exit 1; }
            extra_patch=$($PY - "$src" "$out" "$zone" "$extra_patch" <<'PYEOF'
import json, sys
src, out, zone, patch = sys.argv[1:5]
patch = json.loads(patch)
fixed = json.load(open(f'{src}/trunk_first/hv_place_final.json'))['parts']
placed = json.load(open(f'{src}/plan23_sequential.json'))['parts']
floorplan = json.load(open(f'{out}/floorplan.json'))
others = {r: v for r, v in placed.items() if v.get('zone', '').split('#')[0] != zone}
json.dump({'parts': {**fixed, **others}}, open(f'{out}/trunk_first/placed_so_far.json', 'w'))
patch.update(fixed_from='trunk_first/placed_so_far.json', fixed_parts=sorted(set(floorplan['fixed_parts']) | set(others)))
print(json.dumps(patch))
PYEOF
)
            only_zones=$zone ;;
        *) echo "unknown switch $switch"; exit 1 ;;
    esac
done
cd "$data/stage2_cpsat"
SEQUENTIAL=1 FEASIBILITY_ONLY=1 ONLY_ZONES=$only_zones FLOORPLAN_PATCH=$extra_patch $PY module_place.py "$out/floorplan.json" "$out/result.json" "$seconds" > "$out/log.txt" 2>&1
status=$(grep -E ' parts +[0-9]+ loops +[0-9]+ decaps +[0-9]+ ' "$out/log.txt" | tail -1)
{
    echo "experiment $exp on $zone, variant $tag, $seconds s per 30 parts"
    echo "$status"
    grep -E "soft pour corridors|pairs [0-9]+, over|borrowed|rescue" "$out/log.txt" | tail -4
} | tee "$out/summary.txt"
