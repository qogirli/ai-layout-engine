#!/usr/bin/env bash
# Completion step on a board that route_variant.sh already routed (rule C14): join what the autorouter left open (rescue_router.py: grid router with rip-up),
# fill the pours again with the project rules and check; several rounds, because the refill cuts the pours around the new copper and may open a pour
# connection again, and a pour that was cut by a ripped track comes back.
# usage: rescue_variant.sh DATA_DIR RESULT_FOLDER [rounds] [rule preset] [option]
#   option         "suffix=_x": the results go to <RESULT_FOLDER>_x (default suffix _rescue)
#   option         "clearall": foreign tracks / vias are taken out of every trunk pour, not only of the pours that are cut in two (RESCUE_CLEAR_POURS=all);
#                  the results then go to <RESULT_FOLDER>_rescue_clearall
#   RESULT_FOLDER  name under results/stage4 (e.g. variant_10_2_r1); its *_routed.kicad_pcb is the start
#   rule preset    name in rules/route_presets.json of the data repository: the rule switches of the routing run that made the board (CLASS_WIDTHS, CLASS_VIAS,
#                  CLEARANCES, BASE_CLEARANCE_MM as JSON values), so that the rules next to the board are written again exactly as they were, plus what the
#                  completion step changes on purpose (pairs the rule set had no row for, EDGE_CLEARANCES, RESCUE_PREFERRED); without it the environment
#                  is used as it is
# env: RESCUE_OUT_SUFFIX (default _rescue): results go to results/stage4/<RESULT_FOLDER><suffix>
# Only counts are printed (Action logs of a public repository are public); the details go into files inside DATA_DIR.
set -u
pipeline_dir=$(cd "$(dirname "$0")" && pwd)
data=$(cd "$1" && pwd); folder=$2; rounds=${3:-4}; preset=${4:-}; option=${5:-}
if [ "$option" = clearall ]; then export RESCUE_CLEAR_POURS=all RESCUE_OUT_SUFFIX=${RESCUE_OUT_SUFFIX:-_rescue_clearall}; fi
case "$option" in suffix=*) export RESCUE_OUT_SUFFIX=${option#suffix=};; esac   # option "suffix=_x": the results go to <RESULT_FOLDER>_x
PY=${PY:-python3}; export KICAD_PYTHON=${KICAD_PYTHON:-$PY} PYTHONUTF8=1 PYTHONUNBUFFERED=1
src=$data/results/stage4/$folder; suffix=${RESCUE_OUT_SUFFIX:-_rescue}; out=$data/results/stage4/$folder$suffix; status=$out/status.txt
progress_path=results/stage4/$folder$suffix; variant=$folder
rm -rf "$out"; mkdir -p "$out"
note() { echo "$1 $(date -u +%FT%TZ)" | tee -a "$status"; publish_progress "$1"; }
source "$pipeline_dir/common.sh"
cd "$data"
if [ -n "$preset" ]; then
    apply_preset "$preset" || { note "rule preset not found"; exit 0; }
    note "rule preset applied"
fi
# the start: the routed board of a routing folder, or the completed board of an earlier completion folder (a second completion with another rule set goes on
# from what the first one made; with 0 rounds only the checks and the corridor report are run again)
board=$(ls "$src"/*_routed.kicad_pcb 2>/dev/null | head -1); name=$(basename "${board:-x}" _routed.kicad_pcb)
if [ -z "$board" ]; then board=$(ls "$src"/*_rescued.kicad_pcb 2>/dev/null | head -1); name=$(basename "${board:-x}" _rescued.kicad_pcb); fi
[ -n "$board" ] || { note "no routed board in the folder"; exit 0; }
mkdir -p logs
sidecars() { for s in kicad_pro kicad_dru clearance_matrix.json; do cp "stage2_kicad/$1.$s" "stage2_kicad/$2.$s"; done; }
refill() { kicad-cli pcb drc --severity-all --refill-zones --save-board --format json -o "logs/drc_$1.json" "stage2_kicad/$1.kicad_pcb" > "$out/refill.log" 2>&1; }
not_kept() { cp "stage2_kicad/$1.kicad_pcb" "$out/not_kept_$2.kicad_pcb"; cp "logs/drc_$1.json" "$out/not_kept_$2_drc.json"; }   # a step whose board is not kept: the board and its check stay beside the results, to see why
open_count() { $PY -c "import json, sys; print(len(json.load(open(sys.argv[1], encoding='utf-8')).get('unconnected_items', [])))" "logs/drc_$1.json" 2>/dev/null || echo "?"; }
# the errors the completion step repairs itself in the next round: copper too close / shorted, loose track ends and vias. Not counted: an error between two
# pads (the parts stand too close for the rule: a matter of the placement, no track can repair it; pad_pair_count reports them)
fixable_count() { $PY -c "import json, sys; pads = lambda v: all('pad' in i.get('description', '').split('[')[0].lower() for i in v.get('items', [])); print(sum(1 for v in json.load(open(sys.argv[1], encoding='utf-8')).get('violations', []) if v.get('type') in ('clearance', 'shorting_items', 'tracks_crossing', 'hole_clearance', 'track_dangling', 'via_dangling', 'items_not_allowed') and not pads(v)))" "logs/drc_$1.json" 2>/dev/null || echo "?"; }
pad_pair_count() { $PY -c "import json, sys; pads = lambda v: all('pad' in i.get('description', '').split('[')[0].lower() for i in v.get('items', [])); print(sum(1 for v in json.load(open(sys.argv[1], encoding='utf-8')).get('violations', []) if v.get('type') in ('clearance', 'hole_clearance') and pads(v)))" "logs/drc_$1.json" 2>/dev/null || echo "?"; }

current=${name}_rescue0
cp "$board" "stage2_kicad/$current.kicad_pcb"
# keepout areas round the screw holes (SCREW_HOLES: a hole list of the data repository): the filler cuts pours and planes there on every layer, the tracks
# and vias that stand in them are taken out by the re-place step ("clear_forbidden" of its plan) and laid again by the completion rounds
if [ -n "${SCREW_HOLES:-}" ] && [ -f "$SCREW_HOLES" ]; then
    $PY "$pipeline_dir/add_screw_keepouts.py" "stage2_kicad/$current.kicad_pcb" "stage2_kicad/$current.keepouts.kicad_pcb" --holes "$SCREW_HOLES" > "$out/screw_keepouts.log" 2>&1 \
        && mv "stage2_kicad/$current.keepouts.kicad_pcb" "stage2_kicad/$current.kicad_pcb"
    note "$(grep '^screw keepouts:' "$out/screw_keepouts.log" | tail -1)"
fi
[ -n "${PLANE_ZONE_CLEARANCE_MM:-}" ] && $PY stage2_kicad/zone_clearance.py "stage2_kicad/$current.kicad_pcb" plane_ "$PLANE_ZONE_CLEARANCE_MM" > "$out/zone_clearance.log" 2>&1
$KICAD_PYTHON stage2_kicad/stage2c_rules.py "stage2_kicad/$current.kicad_pcb" > "$out/rules.log" 2>&1
refill "$current"
echo "== before the completion step" >> "$out/drc_summary.txt"; drc_summary "logs/drc_$current.json" | tee -a "$out/drc_summary.txt"
# local re-place before the joints (REPLACE_PLAN: a plan file of the data repository): parts whose pads cannot reach their nets where they stand
if [ -n "${REPLACE_PLAN:-}" ] && [ -f "$REPLACE_PLAN" ]; then
    $PY "$pipeline_dir/replace_parts.py" "stage2_kicad/$current.kicad_pcb" "stage2_kicad/$current.moved.kicad_pcb" --plan "$REPLACE_PLAN" --drc "logs/drc_$current.json" \
        --pro "stage2_kicad/$current.kicad_pro" --matrix "stage2_kicad/$current.clearance_matrix.json" --report "$out/replace_parts.json" --verify > "$out/replace_parts.log" 2>&1 \
        && mv "stage2_kicad/$current.moved.kicad_pcb" "stage2_kicad/$current.kicad_pcb"
    note "$(grep '^replace parts:' "$out/replace_parts.log" | tail -1) $(grep -c 'verify FAILED' "$out/replace_parts.log") verify failures"
    refill "$current"
fi
note "start: $(open_count "$current") open connections"
for round in $(seq 1 "$rounds"); do
    next=${name}_rescue$round
    $PY "$pipeline_dir/rescue_router.py" "stage2_kicad/$current.kicad_pcb" "stage2_kicad/$next.kicad_pcb" --drc "logs/drc_$current.json" \
        --report "$out/rescue_round$round.json" --debug "$out/debug_round$round" $( [ "$round" = 1 ] && [ -n "${HAND_ROUTES:-}" ] && [ -f "$HAND_ROUTES" ] && echo --hand "$HAND_ROUTES" ) > "$out/rescue_round$round.log" 2>&1
    grep -q '^rescue: hand routes' "$out/rescue_round$round.log" && note "$(grep '^rescue: hand routes' "$out/rescue_round$round.log" | tail -1)"   # the tracks the reviewer laid by hand (HAND_ROUTES: a file of the data repository), first round only
    [ -f "stage2_kicad/$next.kicad_pcb" ] || { note "completion round $round wrote no board (see rescue_round$round.log)"; break; }
    sidecars "$current" "$next"; refill "$next"
    echo "== after completion round $round" >> "$out/drc_summary.txt"; drc_summary "logs/drc_$next.json" | tee -a "$out/drc_summary.txt"
    before=$(open_count "$current"); after=$(open_count "$next")
    note "round $round: $(grep '^rescue: joints' "$out/rescue_round$round.log" | tail -1); DRC open connections $before -> $after, errors left for the next round $(fixable_count "$next")"
    current=$next
    [ "$after" = 0 ] && [ "$(fixable_count "$next")" = 0 ] && break
    grep -Eq 'joints needed [0-9]+, made 0 .*repairs kept 0 .*pours cleared 0 .*loose pieces removed or cut back 0;' "$out/rescue_round$round.log" && break   # nothing changed: another round finds the same
done
# the high-current pours are widened where they are narrower than planned and the board beside them is free (GROW_POURS: the factor on the planned width);
# kept only when the refill leaves everything connected and without an error the completion step would have to repair
if [ -n "${GROW_POURS:-}" ]; then
    grown=${name}_grown
    $PY "$pipeline_dir/grow_pours.py" "stage2_kicad/$current.kicad_pcb" "stage2_kicad/$grown.kicad_pcb" --trunks rules/power_trunks.json --factor "$GROW_POURS" \
        --report "$out/grow_pours.json" --verify > "$out/grow_pours.log" 2>&1
    if [ -f "stage2_kicad/$grown.kicad_pcb" ] && ! grep -q 'verify FAILED' "$out/grow_pours.log"; then
        sidecars "$current" "$grown"; refill "$grown"
        echo "== after the pours were widened" >> "$out/drc_summary.txt"; drc_summary "logs/drc_$grown.json" | tee -a "$out/drc_summary.txt"
        note "$(grep '^grow pours:' "$out/grow_pours.log" | tail -1); DRC open connections $(open_count "$grown"), errors to repair $(fixable_count "$grown")"
        if [ "$(open_count "$grown")" = 0 ] && [ "$(fixable_count "$grown")" = 0 ]; then current=$grown; else note "widened pours not kept"; not_kept "$grown" grown; fi
    else
        note "pour widening wrote no board (see grow_pours.log)"
    fi
fi
# a second pour on the inner signal layer over the necks of the trunk pours, stitched by vias (STACK_POURS: the smallest neck in mm2 that gets one);
# kept only if the refill leaves everything connected and no error to repair
if [ -n "${STACK_POURS:-}" ]; then
    stacked=${name}_stacked
    $PY "$pipeline_dir/stack_pours.py" "stage2_kicad/$current.kicad_pcb" "stage2_kicad/$stacked.kicad_pcb" --trunks rules/power_trunks.json --min-area "$STACK_POURS" \
        --report "$out/stack_pours.json" --verify > "$out/stack_pours.log" 2>&1
    if [ -f "stage2_kicad/$stacked.kicad_pcb" ] && ! grep -q 'verify FAILED' "$out/stack_pours.log"; then
        sidecars "$current" "$stacked"; refill "$stacked"
        echo "== after pours were stacked on the inner layer" >> "$out/drc_summary.txt"; drc_summary "logs/drc_$stacked.json" | tee -a "$out/drc_summary.txt"
        note "$(grep '^stack pours:' "$out/stack_pours.log" | tail -1); DRC open connections $(open_count "$stacked"), errors to repair $(fixable_count "$stacked")"
        if [ "$(open_count "$stacked")" = 0 ] && [ "$(fixable_count "$stacked")" = 0 ]; then current=$stacked; else note "stacked pours not kept"; not_kept "$stacked" stacked; fi
    else
        note "the stacking step wrote no board (see stack_pours.log)"
    fi
fi
# more vias for the via groups of the trunks that carry too much current per via (MORE_VIAS: amps per via the groups are filled up to). The current of
# every via comes from the simulation of the board as it stands (with the stacks: their vias are groups too). After a pass the current divides anew,
# so further passes look again (MORE_VIAS_PASSES, default 3; a pass that adds nothing ends the loop). A pass is kept only if the refill leaves everything connected and no error to repair
if [ -n "${MORE_VIAS:-}" ]; then
    for pass in $(seq 1 "${MORE_VIAS_PASSES:-3}"); do
        more=${name}_vias$pass
        $PY stage3_pi/dc_pi_sim.py "stage2_kicad/$current.kicad_pcb" "$out/pi_before_vias$pass" > "$out/pi_before_vias$pass.log" 2>&1
        $PY "$pipeline_dir/more_array_vias.py" "stage2_kicad/$current.kicad_pcb" "stage2_kicad/$more.kicad_pcb" --trunks rules/power_trunks.json --pi "$out/pi_before_vias$pass/dc_pi_results.json" \
            --per-via "$MORE_VIAS" --report "$out/more_array_vias$pass.json" --verify > "$out/more_array_vias$pass.log" 2>&1
        if [ ! -f "stage2_kicad/$more.kicad_pcb" ] || grep -q 'verify FAILED' "$out/more_array_vias$pass.log"; then note "the via step wrote no board (see more_array_vias$pass.log)"; break; fi
        if grep -q '; vias added 0;' "$out/more_array_vias$pass.log"; then note "$(grep '^more array vias:' "$out/more_array_vias$pass.log" | tail -1)"; break; fi
        sidecars "$current" "$more"; refill "$more"
        echo "== after vias were added to the arrays, pass $pass" >> "$out/drc_summary.txt"; drc_summary "logs/drc_$more.json" | tee -a "$out/drc_summary.txt"
        note "pass $pass: $(grep '^more array vias:' "$out/more_array_vias$pass.log" | tail -1); DRC open connections $(open_count "$more"), errors to repair $(fixable_count "$more")"
        if [ "$(open_count "$more")" = 0 ] && [ "$(fixable_count "$more")" = 0 ]; then current=$more; else note "added vias not kept"; not_kept "$more" "vias$pass"; break; fi
    done
fi
# via arrays (and stacked pours) of the trunks that carry no current in any load case go again (PRUNE_IDLE_VIAS: amps a group carries together at most to count as
# idle). The currents come from the newest simulation of the passes above (vias set after it have no value: their groups are left alone). Kept only if the
# refill leaves everything connected and no error to repair
if [ -n "${PRUNE_IDLE_VIAS:-}" ]; then
    newest=$(ls -d "$out"/pi_before_vias*/ 2>/dev/null | sort | tail -1)
    if [ -n "$newest" ] && [ -f "${newest}dc_pi_results.json" ]; then
        pruned=${name}_pruned
        $PY "$pipeline_dir/prune_idle_vias.py" "stage2_kicad/$current.kicad_pcb" "stage2_kicad/$pruned.kicad_pcb" --trunks rules/power_trunks.json --pi "${newest}dc_pi_results.json" \
            --idle "$PRUNE_IDLE_VIAS" --report "$out/prune_idle_vias.json" > "$out/prune_idle_vias.log" 2>&1
        if [ ! -f "stage2_kicad/$pruned.kicad_pcb" ]; then note "the pruning step wrote no board (see prune_idle_vias.log)"
        elif grep -q '; vias taken out 0 ' "$out/prune_idle_vias.log" && grep -q 'stacked pours taken out 0$' "$out/prune_idle_vias.log"; then note "$(grep '^prune idle vias:' "$out/prune_idle_vias.log" | tail -1)"
        else
            sidecars "$current" "$pruned"; refill "$pruned"
            echo "== after idle via arrays were taken out" >> "$out/drc_summary.txt"; drc_summary "logs/drc_$pruned.json" | tee -a "$out/drc_summary.txt"
            note "$(grep '^prune idle vias:' "$out/prune_idle_vias.log" | tail -1); DRC open connections $(open_count "$pruned"), errors to repair $(fixable_count "$pruned")"
            if [ "$(open_count "$pruned")" = 0 ] && [ "$(fixable_count "$pruned")" = 0 ]; then current=$pruned; else note "pruning not kept"; not_kept "$pruned" pruned; fi
        fi
    else
        note "no simulation result to prune by"
    fi
fi
cp "stage2_kicad/$current.kicad_pcb" "$out/${name}_rescued.kicad_pcb"; cp "logs/drc_$current.json" "$out/drc_${name}_rescued.json"
for s in kicad_pro kicad_dru clearance_matrix.json; do cp "stage2_kicad/$current.$s" "$out/${name}_rescued.$s"; done

# the same checks as after the routing: detour / vias (C12, C13), foreign copper in the pours, power integrity on the rule-aware fill, pictures
$PY stage3_pi/check_routing.py "stage2_kicad/$current.kicad_pcb" "$out/check_routing.json" > "$out/check_routing.txt" 2>&1
$PY "$pipeline_dir/pour_crossings.py" "stage2_kicad/$current.kicad_pcb" "$out/pour_crossings.txt" > /dev/null 2>&1
note "$(head -1 "$out/pour_crossings.txt" 2>/dev/null)"
# the layout rules DRC does not check (pad exits, vias at pads, corners, board edge, necks of the pours): counts into the notes, details beside them
$PY "$pipeline_dir/layout_audit.py" "stage2_kicad/$current.kicad_pcb" "$out/layout_audit" --trunks rules/power_trunks.json > "$out/layout_audit.log" 2>&1
note "$(grep '^layout audit:' "$out/layout_audit.log" | tail -1)"
note "pad pairs closer than their rule (placement): $(pad_pair_count "$current")"
# what the design-rule check of KiCad cannot see: isolation distances between copper of different layers, and copper inside the keep-outs of the screw holes
$PY "$pipeline_dir/check_across_layers.py" "stage2_kicad/$current.kicad_pcb" ${SCREW_HOLES:+--holes "$SCREW_HOLES"} --trunks rules/power_trunks.json --report "$out/across_layers.json" > "$out/across_layers.log" 2>&1
note "$(grep '^across layers:' "$out/across_layers.log" | tail -1)"
# what is still open: for every open joint the way with the fewest blocked cells and what shuts it (counts into the notes, places into corridors.txt)
if [ "$(open_count "$current")" != 0 ]; then
    $PY "$pipeline_dir/corridor_report.py" "stage2_kicad/$current.kicad_pcb" "$out/corridors.txt" --drc "logs/drc_$current.json" > "$out/corridors.log" 2>&1
    note "$(grep '^corridor report:' "$out/corridors.log" | tail -1)"
fi
$PY stage3_pi/dc_pi_sim.py "stage2_kicad/$current.kicad_pcb" "$out/pi_dru" > "$out/pi_dru.log" 2>&1
render_board "stage2_kicad/$current.kicad_pcb" filled
note "checks, power-integrity simulation and pictures done"
