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
export AUTO_RETRY=${AUTO_RETRY:-0}   # an experiment is one attempt; the automatic retry has its own switch (retry)
export RESCUE_SECONDS=${RESCUE_SECONDS:-90}
# the experiment name is a list of switches joined by "+", e.g. preload+first_T2+inset_off
only_zones=Barrier_Straddle,$zone; extra_patch='{}'; feasibility=1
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
        preload)                                                      # the real neighbours: every part the failed run placed outside this zone stays where it was (barrier parts included)
            # a full run deletes and rewrites plan23_sequential.json in the variant folder (a resume removes it in its first minute), so the failed run 9
            # placement is kept in results/diagnose/partial_placements/<tag>_plan23_sequential.json; that copy is preferred
            preload_file=$data/results/diagnose/partial_placements/${tag}_plan23_sequential.json
            [ -f "$preload_file" ] || preload_file=$src/plan23_sequential.json
            [ -f "$preload_file" ] || { echo "missing plan23_sequential.json"; exit 1; }
            export PRELOAD_PLACED=$preload_file; only_zones=$zone ;;
        first_*)                                                      # first_T2: solve_first, T2 alone before the rest of the zone
            extra_patch=$($PY -c "import json,sys; d=json.loads(sys.argv[1]); d.setdefault('solve_first', {}).setdefault(sys.argv[2], []).append(sys.argv[3]); print(json.dumps(d))" "$extra_patch" "$zone" "${switch#first_}") ;;
        borrow)                                                       # the zone may also use free space of the touching high-voltage zones Z3 / Z4
            extra_patch=$($PY -c "import json,sys; d=json.loads(sys.argv[1]); d['borrow']={sys.argv[2]: ['Z3_Rectifier_Bus','Z4_IPM_Motor']}; print(json.dumps(d))" "$extra_patch" "$zone") ;;
        rescue_first)                                                 # the zone is hard: a 10 s try, then the objective-free rescue solve, then the improvement (as rescue_first_zones in the floorplan)
            extra_patch=$($PY -c "import json,sys; d=json.loads(sys.argv[1]); d['rescue_first_zones']=[sys.argv[2]]; print(json.dumps(d))" "$extra_patch" "$zone") ;;
        near) export NEAR_OBSTACLE_MM=${NEAR_OBSTACLE_MM:-6.5} ;;     # parts of the neighbour zones within 6.5 mm outside this zone are obstacles too (clearance across the zone boundary)
        t2chain)                                                      # the voltage-transformer clamp D3 and burden resistor R48 (pairs of 8 mm to T2.1) are placed with T2 in this zone, not 70-140 mm away in Z2
            extra_patch=$($PY -c "import json,sys; d=json.loads(sys.argv[1]); d['zone_override']=dict(json.load(open(sys.argv[3])).get('zone_override', {}), **{r: sys.argv[2] for r in ('T2', 'D3', 'R48')}); print(json.dumps(d))" "$extra_patch" "$zone" "$out/floorplan.json") ;;
        real) feasibility=0 ;;                                        # the real objective and the rescue / retry logic of the full placement, not only the first solution
        plan_keys)                                                    # the zone settings of the CURRENT base floorplan in the data repo (inset_off_zones, rescue_first_zones, solve_first, borrow)
            extra_patch=$($PY -c "import json,sys; d=json.loads(sys.argv[1]); b=json.load(open(sys.argv[2])); d.update({k: b[k] for k in ('inset_off_zones','rescue_first_zones','solve_first','borrow') if k in b}); print(json.dumps(d))" "$extra_patch" "$data/stage2_cpsat/plan22_floorplan.json") ;;
        retry) export AUTO_RETRY=1 ;;                                 # with the automatic second try (no zone-edge inset), as in the real run
        *) echo "unknown switch $switch"; exit 1 ;;
    esac
done
cd "$data/stage2_cpsat"
[ "$feasibility" = 1 ] && export FEASIBILITY_ONLY=1
SEQUENTIAL=1 ONLY_ZONES=$only_zones FLOORPLAN_PATCH=$extra_patch $PY module_place.py "$out/floorplan.json" "$out/result.json" "$seconds" > "$out/log.txt" 2>&1
{
    echo "experiment $exp on $zone, variant $tag, $seconds s per 30 parts"
    grep -E "^preloaded|preload:" "$out/log.txt" | head -3
    # one line per solve (a solve_first zone has two: the first pass and the rest), then what the solver said about corridors, pairs, retries
    grep -E " parts +[0-9]+ loops +[0-9]+ decaps +[0-9]+ |no solution in|rescue|borrowed|Traceback|Error" "$out/log.txt" | tail -12
} | tee "$out/summary.txt"
