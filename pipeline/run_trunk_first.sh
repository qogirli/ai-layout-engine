#!/usr/bin/env bash
# Trunk-first pipeline (Linux port of scripts_lyl/run_trunk_first.ps1), one input-zone variant per run:
#   check the variant (pick_floorplan) -> place high-current parts alone + pour loop (trunk_first_loop)
#   -> fix them, keep pour corridors clear, place everything else (plan23) -> build CP15 + DRC -> route trunks on CP15.
# usage: run_trunk_first.sh DATA_DIR VARIANT   (VARIANT = extension:halo, e.g. 8:3; the engine code is already copied into DATA_DIR)
# env: PY (python with ortools + shapely + scipy + pcbnew), KICAD_PYTHON (default PY), PICK_SECONDS, LOOP_SECONDS, PLACE_SECONDS
# Everything the solvers print goes to log files inside DATA_DIR: Action logs of a public repository are public, so only
# stage names and times are printed here.
set -u
pipeline_dir=$(cd "$(dirname "$0")" && pwd)
data=$(cd "$1" && pwd); variant=$2; tag=${variant/:/_}
PY=${PY:-python3}; export KICAD_PYTHON=${KICAD_PYTHON:-$PY} PYTHONUTF8=1 PYTHONUNBUFFERED=1
out=$data/results/stage3/CP15/variant_$tag; work=$out/trunk_first; status=$out/status.txt
rm -rf "$out"; mkdir -p "$work"
note() { echo "$1 $(date -u +%FT%TZ)" | tee -a "$status"; }
# keep the private repository small: of the loop's boards (3 MB each) only the last one stays, the rest can be rebuilt from hv_place_<n>.json
prune() {
    rm -f "$work"/*.kicad_prl "$work"/*.kicad_pro
    local last; last=$(ls "$work"/hv_*.kicad_pcb 2>/dev/null | sed 's/.*hv_\([0-9]*\)\.kicad_pcb/\1/' | sort -n | tail -1)
    for board in "$work"/hv_*.kicad_pcb; do [ -e "$board" ] && [ "$board" != "$work/hv_$last.kicad_pcb" ] && rm -f "$board"; done
    return 0
}
trap prune EXIT

build_candidate() {   # placement name floorplan  (Linux port of stage2_kicad/build_candidate.ps1)
    local placement=$1 name=$2 floorplan=$3 board=stage2_kicad/cand_$2.kicad_pcb
    cd "$data"
    $KICAD_PYTHON stage2_cpsat/apply_placement.py stage2_kicad/cand_O_original.kicad_pcb "$placement" "$board"
    $KICAD_PYTHON stage2_kicad/stage2b_signal_layers.py "$board"
    $KICAD_PYTHON stage2_kicad/stage2c_layers.py "$board"
    $KICAD_PYTHON stage2_kicad/stage2c_rules.py "$board"
    $KICAD_PYTHON stage2_kicad/add_ground_planes.py "$board" "$board" "$floorplan"
    kicad-cli pcb drc --severity-all --format json -o "logs/drc_${name}_place.json" "$board"
    $PY -c "import json,collections,sys; d=json.load(open(sys.argv[1],encoding='utf-8')); c=collections.Counter(v['type'] for v in d['violations']); print('violations', dict(c.most_common())); print('unconnected', len(d.get('unconnected_items',[])))" "logs/drc_${name}_place.json"
}

note "start variant $variant"
cd "$data/stage2_cpsat"
PICK_VARIANT=$variant PICK_SKIP_SOLVE=${SKIP_PICK:-} $PY pick_floorplan.py plan22_floorplan.json "$out/plan22b_floorplan.json" "${PICK_SECONDS:-30}" > "$out/pick.log" 2>&1
if [ ! -f "$out/plan22b_floorplan.json" ]; then note "variant infeasible"; exit 0; fi
note "variant feasible"

cd "$data/stage3_pi"
$PY trunk_first_loop.py "$out/plan22b_floorplan.json" "$work" 20 "${LOOP_SECONDS:-60}" > "$work/loop_stdout.log" 2>&1
note "trunk-first loop finished"
if [ ! -f "$work/hv_trunks_final.json" ]; then note "pours still clash: no full placement"; exit 0; fi

$PY trunk_feedback.py "$work/hv_trunks_final.json" "$out/plan22b_floorplan.json" "$work/hv_place_final.json" "$out/plan23_floorplan.json" > "$out/feedback.log" 2>&1
if [ ! -f "$out/plan23_floorplan.json" ]; then note "trunk feedback failed (see feedback.log)"; exit 0; fi
cd "$data/stage2_cpsat"
# pre-check (seconds): can every high-voltage zone take its remaining parts around the fixed terminals and the pour corridors?
# Without an objective the solver stops at the first solution, so a zone that cannot be done is known at once instead of after the
# 45 minutes the full placement takes; for those zones the deletion filter (diagnose_infeasible.py) says which parts and rules are the cause.
CHECK_ZONES=${CHECK_ZONES:-Z1_ACInput_EMI,Z2_Heater}   # the two zones that were infeasible in run 4 (the others solved)
SEQUENTIAL=1 FEASIBILITY_ONLY=1 ONLY_ZONES=$CHECK_ZONES $PY module_place.py "$out/plan23_floorplan.json" "$out/precheck.json" "${PRECHECK_SECONDS:-30}" > "$out/precheck.log" 2>&1
failed=$($PY -c "import json,sys; print(','.join(z for z in json.load(open(sys.argv[1])).get('failed_zones', []) if '#' not in z))" "$out/precheck.json" 2>/dev/null)
if [ -z "$failed" ] && [ ! -f "$out/precheck.json" ]; then failed=$CHECK_ZONES; fi
if [ -n "$failed" ]; then
    note "pre-check: no solution for $failed"
    DIAG_OUT=$out/infeasible $PY "$pipeline_dir/diagnose_infeasible.py" "$data" "$variant" "$failed" 10 > "$out/diagnose.log" 2>&1
    note "pre-check diagnosis written (infeasible/summary.txt)"
    exit 0
fi
note "pre-check passed"
STOP_ON_FAIL=1 SEQUENTIAL=1 $PY module_place.py "$out/plan23_floorplan.json" "$out/plan23_sequential.json" "${PLACE_SECONDS:-150}" > "$out/plan23_sequential.log" 2>&1
note "full placement finished"
if ! $PY -c "import json,sys; sys.exit(0 if not json.load(open(sys.argv[1])).get('failed_zones') else 1)" "$out/plan23_sequential.json" 2>/dev/null; then
    note "full placement infeasible"; exit 0
fi

build_candidate "$out/plan23_sequential.json" "CP15_$tag" "$out/plan23_floorplan.json" > "$out/build_CP15.log" 2>&1
cp "stage2_kicad/cand_CP15_$tag.kicad_pcb" "logs/drc_CP15_${tag}_place.json" "$out/" 2>/dev/null
note "CP15 built, DRC done"
cd "$data/stage3_pi"
TRUNK_ITER=30 $PY power_trunks.py "$data/stage2_kicad/cand_CP15_$tag.kicad_pcb" "$out/plan23_floorplan.json" "$out/trunks_CP15.json" > "$out/trunks_CP15.log" 2>&1
note "trunks on CP15 finished"
