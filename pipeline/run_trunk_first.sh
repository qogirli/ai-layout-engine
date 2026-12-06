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
data=$(cd "$1" && pwd); variant=$2
resume=${RESUME_FROM:-}; from_zone=; only_parts=; case "$variant" in *:resume) resume=feedback; variant=${variant%:resume};; *:tail) resume=tail; variant=${variant%:tail};; *:from=*) resume=feedback; from_zone=${variant##*:from=}; variant=${variant%:from=*};; *:only=*) resume=feedback; only_parts=${variant##*:only=}; only_parts=${only_parts//+/,}; from_zone=ONLY; variant=${variant%:only=*};; esac   # "10:3:resume" = variant 10:3 from the feedback step on; "10:3:tail" = only the CP15 board and its trunks (the full placement is kept); "10:3:from=Z5" = the zones before Z5 stay as they were (plan23_sequential.json), Z5 and the later zones are placed again, then CP15 + trunks; "10:3:only=REF1+REF2" = local re-place: only those parts are solved again (zone_override of the floorplan decides their zone), every other part stays where it was, then CP15 + trunks; "REF~10" = that part and every part within 10 mm of it; "@NAME" = the list NAME in rules/local_replace.json of the data repository (part names stay out of the public workflow inputs and logs)
tag=${variant/:/_}
PY=${PY:-python3}; export KICAD_PYTHON=${KICAD_PYTHON:-$PY} PYTHONUTF8=1 PYTHONUNBUFFERED=1
out=$data/results/stage3/CP15/variant_$tag; work=$out/trunk_first; status=$out/status.txt; progress_path=results/stage3/CP15/variant_$tag
# resume (RESUME_FROM=feedback or a variant written "10:3:resume"): the trunk-first loop of this variant is already in the variant folder
# (hv_trunks_final.json ...): skip the variant check and the loop, redo everything from the feedback step on (after a change in the full placement)
if [ "$resume" = tail ]; then
    rm -f "$out"/trunks_CP15* "$out"/cand_CP15_* "$out"/build_CP15.log "$data"/stage2_kicad/cand_CP15_$tag.kicad_pcb
elif [ -n "$resume" ]; then
    if [ -n "$from_zone" ]; then cp "$out/plan23_sequential.json" "$data/.plan23_before.json" 2>/dev/null || { echo "cannot continue from $from_zone: no plan23_sequential.json"; exit 0; }; fi
    rm -f "$out"/plan23_* "$out"/precheck* "$out"/trunks_CP15* "$out"/cand_CP15_* "$out"/diagnose.log "$out"/build_CP15.log "$out"/feedback.log; rm -rf "$out/infeasible"
    if [ -n "$from_zone" ]; then mv "$data/.plan23_before.json" "$out/plan23_before.json"; fi
else
    rm -rf "$out"
fi
mkdir -p "$work"
note() { echo "$1 $(date -u +%FT%TZ)" | tee -a "$status"; prune; publish_progress "$1"; }
# keep the private repository small: of the loop's boards (3 MB each) only the last one stays, the rest can be rebuilt from hv_place_<n>.json
prune() {
    rm -f "$work"/*.kicad_prl "$work"/*.kicad_pro
    local last; last=$(ls "$work"/hv_*.kicad_pcb 2>/dev/null | sed 's/.*hv_\([0-9]*\)\.kicad_pcb/\1/' | sort -n | tail -1)
    for board in "$work"/hv_*.kicad_pcb; do [ -e "$board" ] && [ "$board" != "$work/hv_$last.kicad_pcb" ] && rm -f "$board"; done
    return 0
}
trap prune EXIT

source "$pipeline_dir/common.sh"

# the CP15 board from the finished full placement (apply + layers + rules + planes + DRC), then the trunk router on it
tail_steps() {
    build_candidate "$out/plan23_sequential.json" "CP15_$tag" "$out/plan23_floorplan.json" > "$out/build_CP15.log" 2>&1
    cp "$data/stage2_kicad/cand_CP15_$tag.kicad_pcb" "$data/logs/drc_CP15_${tag}_place.json" "$out/" 2>/dev/null
    note "CP15 built, DRC done"
    cd "$data/stage3_pi"
    TRUNK_ITER=30 $PY power_trunks.py "$data/stage2_kicad/cand_CP15_$tag.kicad_pcb" "$out/plan23_floorplan.json" "$out/trunks_CP15.json" > "$out/trunks_CP15.log" 2>&1
    note "trunks on CP15 finished"
}
if [ "$resume" = tail ]; then
    note "start variant $variant (tail only: CP15 board and trunks from the finished full placement)"
    if ! $PY -c "import json,sys; sys.exit(0 if not json.load(open(sys.argv[1])).get('failed_zones') else 1)" "$out/plan23_sequential.json" 2>/dev/null; then
        note "cannot resume at the tail: no finished full placement (plan23_sequential.json missing or with failed zones)"; exit 0
    fi
    tail_steps; exit 0
fi

if [ -n "$resume" ]; then
    note "start variant $variant (resumed at $resume, loop result reused)"
    for f in "$work/hv_trunks_final.json" "$work/hv_place_final.json"; do [ -f "$f" ] || { note "cannot resume: $f missing"; exit 0; }; done
    # same zones as the loop used, plus the keys added to plan22_floorplan.json since (zone_override ...): rebuild the variant's floorplan without a solve
    cd "$data/stage2_cpsat"
    PICK_VARIANT=$variant PICK_SKIP_SOLVE=1 $PY pick_floorplan.py plan22_floorplan.json "$out/plan22b_floorplan.json" 30 > "$out/pick.log" 2>&1
    [ -f "$out/plan22b_floorplan.json" ] || { note "cannot resume: variant floorplan not written (pick.log)"; exit 0; }
else
    note "start variant $variant"
    cd "$data/stage2_cpsat"
    PICK_VARIANT=$variant PICK_SKIP_SOLVE=${SKIP_PICK:-} $PY pick_floorplan.py plan22_floorplan.json "$out/plan22b_floorplan.json" "${PICK_SECONDS:-30}" > "$out/pick.log" 2>&1
    if [ ! -f "$out/plan22b_floorplan.json" ]; then note "variant infeasible"; exit 0; fi
    note "variant feasible"

    cd "$data/stage3_pi"
    $PY trunk_first_loop.py "$out/plan22b_floorplan.json" "$work" 20 "${LOOP_SECONDS:-60}" > "$work/loop_stdout.log" 2>&1
    note "trunk-first loop finished"
    if [ ! -f "$work/hv_trunks_final.json" ]; then note "pours still clash: no full placement"; exit 0; fi
fi
cd "$data/stage3_pi"

$PY trunk_feedback.py "$work/hv_trunks_final.json" "$out/plan22b_floorplan.json" "$work/hv_place_final.json" "$out/plan23_floorplan.json" > "$out/feedback.log" 2>&1
if [ ! -f "$out/plan23_floorplan.json" ]; then note "trunk feedback failed (see feedback.log)"; exit 0; fi
cd "$data/stage2_cpsat"
# pre-check (seconds): can every high-voltage zone take its remaining parts around the fixed terminals and the pour corridors?
# Without an objective the solver stops at the first solution, so a zone that cannot be done is known at once instead of after the
# 45 minutes the full placement takes; for those zones the deletion filter (diagnose_infeasible.py) says which parts and rules are the cause.
# (a) hard corridors: information only (run 5: Z1 and Z2 have no room for every part beside the corridors)
# (b) soft corridors (KEEPOUT_PENALTY): a part may overlap the corridor of a foreign net at a cost; this one has to pass, the trunk router
#     on the finished board then goes around the real parts
CHECK_ZONES=${CHECK_ZONES:-Z1_ACInput_EMI,Z3_Rectifier_Bus,Z4_IPM_Motor,Z2_Heater,Z5_FlybackPrimary}   # the zones the pour corridors run through; Z5 takes T2 (zone_override)
export KEEPOUT_PENALTY=${KEEPOUT_PENALTY:-30000}
# the barrier parts go first, with their real objective (T3 stands across the lower edge of Z5 and takes about a quarter of it: the run-9 pre-check
# without T3 said "room" for Z5 and the full placement then found no solution there)
PRECHECK_ZONES=Barrier_Straddle,$CHECK_ZONES
# failed zones of a module_place result; "infeasible" as the second argument: only those PROVEN infeasible (a zone that is only "unknown" after the
# pre-check seconds is not a reason to give up: the full placement has more time, the rescue solve and the retry without the zone-edge inset)
failed_zones_of() {
    $PY - "$1" "${2:-all}" 2>/dev/null <<'PYEOF'
import json, sys
d = json.load(open(sys.argv[1])); status = d.get('failed_status', {})
print(','.join(z for z in d.get('failed_zones', []) if '#' not in z and (sys.argv[2] != 'infeasible' or status.get(z, 'INFEASIBLE') == 'INFEASIBLE')))
PYEOF
}
if [ "$from_zone" = ONLY ]; then
    # local re-place (rule C14: only the small area that does not route): the named parts are solved again in their zone (zone_override), around every other
    # part of the finished placement, which stays where it was (PRELOAD_PLACED); the corridors are soft as in the full placement
    # "REF~10" = the part and every part whose centre lies within 10 mm of it (a small area around one part, heatsink block members left out); "@NAME" = the tokens of that list in rules/local_replace.json; other tokens are part names
    only_info=$($PY - "$out/plan23_floorplan.json" "$out/plan23_before.json" "$only_parts" "$data/rules/local_replace.json" <<'PYEOF'
import json, math, os, sys
floorplan = json.load(open(sys.argv[1])); before = json.load(open(sys.argv[2]))['parts']; refs, zones, tokens = [], [], []
for token in sys.argv[3].split(','):
    if token.startswith('@') and os.path.exists(sys.argv[4]): tokens += json.load(open(sys.argv[4], encoding='utf-8')).get(token[1:], [])
    else: tokens.append(token)
for token in tokens:
    if '~' in token:
        centre_ref, radius = token.split('~'); centre = before.get(centre_ref)
        if centre is None: continue
        refs += [r for r, v in before.items() if not v.get('block') and not r.startswith('BLOCK_') and math.hypot(v['cx'] - centre['cx'], v['cy'] - centre['cy']) <= float(radius)]
    else: refs.append(token)
refs = list(dict.fromkeys(refs))
for ref in refs:
    zone = floorplan.get('zone_override', {}).get(ref) or (before.get(ref) or {}).get('home_zone') or (before.get(ref) or {}).get('zone', '')
    zone = zone.split('#')[0]
    if zone and zone not in zones: zones.append(zone)
print(','.join(refs)); print(','.join(zones))
PYEOF
)
    only_parts=$(echo "$only_info" | sed -n 1p); only_zones=$(echo "$only_info" | sed -n 2p)
    [ -n "$only_zones" ] || { note "cannot re-place: no part or zone found for the list"; exit 0; }
    note "local re-place of $(echo "$only_parts" | tr ',' '\n' | wc -l) parts in $only_zones (every other part stays as it was)"
    FLOORPLAN_PATCH="{\"only_parts\": [$(echo "$only_parts" | sed 's/[^,][^,]*/"&"/g')]}" PRELOAD_PLACED="$out/plan23_before.json" ONLY_ZONES=$only_zones STOP_ON_FAIL=1 SEQUENTIAL=1 $PY module_place.py "$out/plan23_floorplan.json" "$out/plan23_part.json" "${PLACE_SECONDS:-150}" > "$out/plan23_part.log" 2>&1
    if [ ! -f "$out/plan23_part.json" ]; then note "local re-place: no result (see plan23_part.log)"; exit 0; fi
    $PY "$pipeline_dir/merge_placements.py" "$out/plan23_before.json" "$out/plan23_part.json" "$out/plan23_sequential.json" "$only_zones" "$only_parts" > "$out/merge.log" 2>&1
elif [ -n "$from_zone" ]; then
    # continue the placement: the zones before $from_zone are preloaded from the earlier result, the others solved again (no pre-check)
    only_zones=$($PY - "$out/plan23_floorplan.json" "$from_zone" <<'PYEOF'
import json, sys
order = json.load(open(sys.argv[1]))['order']; start = next((i for i, z in enumerate(order) if z.startswith(sys.argv[2])), None)
print(','.join(order[start:]) if start is not None else '')
PYEOF
)
    [ -n "$only_zones" ] || { note "cannot continue: zone $from_zone is not in the placement order"; exit 0; }
    note "placement continues from $from_zone: $only_zones (the zones before it stay as they were)"
    PRELOAD_PLACED="$out/plan23_before.json" ONLY_ZONES=$only_zones STOP_ON_FAIL=1 SEQUENTIAL=1 $PY module_place.py "$out/plan23_floorplan.json" "$out/plan23_part.json" "${PLACE_SECONDS:-150}" > "$out/plan23_part.log" 2>&1
    if [ ! -f "$out/plan23_part.json" ]; then note "placement from $from_zone: no result (see plan23_part.log)"; exit 0; fi
    $PY "$pipeline_dir/merge_placements.py" "$out/plan23_before.json" "$out/plan23_part.json" "$out/plan23_sequential.json" "$only_zones" > "$out/merge.log" 2>&1
else
SEQUENTIAL=1 FEASIBILITY_ONLY=1 KEEPOUT_PENALTY=0 ONLY_ZONES=$PRECHECK_ZONES $PY module_place.py "$out/plan23_floorplan.json" "$out/precheck_hard.json" "${PRECHECK_SECONDS:-45}" > "$out/precheck_hard.log" 2>&1
hard_failed=$(failed_zones_of "$out/precheck_hard.json"); [ -f "$out/precheck_hard.json" ] || hard_failed=$CHECK_ZONES
if [ -n "$hard_failed" ]; then note "pre-check with hard pour corridors: no solution for $hard_failed"; else note "pre-check with hard pour corridors: every zone has room"; fi
SEQUENTIAL=1 FEASIBILITY_ONLY=1 ONLY_ZONES=$PRECHECK_ZONES $PY module_place.py "$out/plan23_floorplan.json" "$out/precheck.json" "${PRECHECK_SECONDS:-45}" > "$out/precheck.log" 2>&1
failed=$(failed_zones_of "$out/precheck.json"); [ -f "$out/precheck.json" ] || failed=$CHECK_ZONES
if [ -n "$failed" ]; then
    note "pre-check with soft pour corridors: no solution for $failed"
    DIAG_OUT=$out/infeasible $PY "$pipeline_dir/diagnose_infeasible.py" "$data" "$variant" "$failed" 10 > "$out/diagnose.log" 2>&1
    note "pre-check diagnosis written (infeasible/summary.txt)"
    # second chance (12-05, 8:4 and 10:2: Z1 needed holes + clearance + inset): no zone-edge inset in the zones that failed -- it is only a reserve
    # for neighbours placed later, the clearance to every part already placed or fixed stays; nothing else is relaxed
    export INSET_OFF_ZONES=$failed
    SEQUENTIAL=1 FEASIBILITY_ONLY=1 ONLY_ZONES=$PRECHECK_ZONES $PY module_place.py "$out/plan23_floorplan.json" "$out/precheck_inset.json" "${PRECHECK_SECONDS:-45}" > "$out/precheck_inset.log" 2>&1
    failed_again=$(failed_zones_of "$out/precheck_inset.json"); [ -f "$out/precheck_inset.json" ] || failed_again=$failed
    proven=$(failed_zones_of "$out/precheck_inset.json" infeasible); [ -f "$out/precheck_inset.json" ] || proven=$failed
    if [ -n "$proven" ]; then
        note "pre-check with the zone-edge inset off for $failed: still no solution for $proven (proven infeasible)"; exit 0
    elif [ -n "$failed_again" ]; then
        note "pre-check with the zone-edge inset off for $failed: no solution found for $failed_again within the pre-check seconds (not proven infeasible), full placement goes on"
    else
        note "pre-check passed with the zone-edge inset off for $failed"
    fi
else
    note "pre-check passed (soft pour corridors)"
fi
STOP_ON_FAIL=1 SEQUENTIAL=1 $PY module_place.py "$out/plan23_floorplan.json" "$out/plan23_sequential.json" "${PLACE_SECONDS:-150}" > "$out/plan23_sequential.log" 2>&1
fi
note "full placement finished"
if ! $PY -c "import json,sys; sys.exit(0 if not json.load(open(sys.argv[1])).get('failed_zones') else 1)" "$out/plan23_sequential.json" 2>/dev/null; then
    failed=$(failed_zones_of "$out/plan23_sequential.json")
    note "full placement infeasible in ${failed:-?}"
    # which parts and rules make that zone infeasible (the zone alone, around the fixed terminals and corridors)
    [ -n "$failed" ] && DIAG_OUT=$out/infeasible $PY "$pipeline_dir/diagnose_infeasible.py" "$data" "$variant" "$failed" 10 > "$out/diagnose.log" 2>&1 && note "diagnosis written (infeasible/summary.txt)"
    exit 0
fi

tail_steps
