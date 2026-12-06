#!/usr/bin/env bash
# From a variant's full placement to a routed board, one variant per run:
#   rebuild CP15 -> high-current pours + 3 x 3 via arrays (apply_trunks) -> DRC -> two-pass Freerouting for everything else
#   (Linux port of stage2_kicad/route_candidate.ps1) -> DRC -> routing checks (C12 detour, C13 vias) -> DC power-integrity simulation (C10).
# usage: route_variant.sh DATA_DIR VARIANT [passes of pass 1] [passes of pass 2]
# needs: results/stage3/CP15/variant_<tag>/{plan23_sequential.json, plan23_floorplan.json, trunks_CP15.json} (run_trunk_first.sh)
# env: PY (python with shapely / scipy / numpy / pillow), KICAD_PYTHON (default PY), JAVA (default java), FREEROUTING_JAR
# Solver output goes into files inside DATA_DIR; Action logs of a public repository are public, so only stage names are printed here.
set -u
pipeline_dir=$(cd "$(dirname "$0")" && pwd)
data=$(cd "$1" && pwd); variant=$2; tag=${variant/:/_}; passes1=${3:-15}; passes2=${4:-25}
PY=${PY:-python3}; export KICAD_PYTHON=${KICAD_PYTHON:-$PY} PYTHONUTF8=1 PYTHONUNBUFFERED=1
JAVA=${JAVA:-java}; FREEROUTING_JAR=${FREEROUTING_JAR:?set FREEROUTING_JAR}
src=$data/results/stage3/CP15/variant_$tag; suffix=${ROUTE_OUT_SUFFIX:-}; out=$data/results/stage4/variant_$tag$suffix; status=$out/status.txt; progress_path=results/stage4/variant_$tag$suffix   # ROUTE_OUT_SUFFIX: a second routing of the same placement writes to its own folder
rm -rf "$out"; mkdir -p "$out"
note() { echo "$1 $(date -u +%FT%TZ)" | tee -a "$status"; publish_progress "$1"; }
source "$pipeline_dir/common.sh"
name=CP15_$tag; tname=${name}T          # T = with the pours
cd "$data"
# ROUTE_PRESET: a rule set of rules/route_presets.json of the data repository (the same names the completion step takes); it overrides the single switches
if [ -n "${ROUTE_PRESET:-}" ]; then apply_preset "$ROUTE_PRESET" || { note "rule preset not found"; exit 0; }; note "rule preset applied"; fi
# a prebuilt.kicad_pcb in the variant folder replaces the rebuild (used to test the routing stages on an older board)
needed="trunks_CP15.json"; [ -f "$src/prebuilt.kicad_pcb" ] || needed="$needed plan23_sequential.json plan23_floorplan.json"
for f in $needed; do [ -f "$src/$f" ] || { note "missing $f: run the trunk-first run first"; exit 0; }; done
mkdir -p logs stage2_kicad/work/$tname
copy_sidecars() { for suffix in kicad_pro kicad_dru clearance_matrix.json; do cp "stage2_kicad/$1.$suffix" "stage2_kicad/$2.$suffix"; done; }
board_drc() {   # board name suffix [refill] [save]
    kicad-cli pcb drc --severity-all ${3:+--refill-zones} ${4:+--save-board} --format json -o "logs/drc_$2.json" "$1" > /dev/null 2>&1
    drc_summary "logs/drc_$2.json" | tee -a "$out/drc_summary.txt"; cp "logs/drc_$2.json" "$out/"
}

# 1. the placement board, then the pours and via arrays of the full-board trunk run
if [ -f "$src/prebuilt.kicad_pcb" ]; then
    cp "$src/prebuilt.kicad_pcb" "stage2_kicad/cand_$name.kicad_pcb"
    $KICAD_PYTHON stage2_kicad/stage2c_rules.py "stage2_kicad/cand_$name.kicad_pcb" > "$out/build.log" 2>&1
    note "prebuilt board used, rules written"
else
    build_candidate "$src/plan23_sequential.json" "$name" "$src/plan23_floorplan.json" > "$out/build.log" 2>&1
    note "CP15 rebuilt"
fi
[ -n "${PLANE_ZONE_CLEARANCE_MM:-}" ] && $PY stage2_kicad/zone_clearance.py "stage2_kicad/cand_$name.kicad_pcb" plane_ "$PLANE_ZONE_CLEARANCE_MM" >> "$out/build.log" 2>&1
# pad pairs of two different parts that stand closer than the rule of their classes: one of the two parts is pushed aside (PAD_PAIR_NUDGE_MM = the largest move
# allowed), before the pours and the routing. The note holds counts only; the parts and distances are in pad_pair_nudge.json
if [ -n "${PAD_PAIR_NUDGE_MM:-}" ]; then
    $PY "$pipeline_dir/pad_pair_nudge.py" "stage2_kicad/cand_$name.kicad_pcb" "stage2_kicad/cand_$name.kicad_pcb" --max "$PAD_PAIR_NUDGE_MM" --trunks "$src/trunks_CP15.json" --report "$out/pad_pair_nudge.json" > "$out/pad_pair_nudge.log" 2>&1
    note "$(grep '^pad pair nudge:' "$out/pad_pair_nudge.log" | tail -1)"
fi
$KICAD_PYTHON stage3_pi/apply_trunks.py "stage2_kicad/cand_$name.kicad_pcb" "$src/trunks_CP15.json" "stage2_kicad/cand_$tname.kicad_pcb" > "$out/apply_trunks.log" 2>&1
[ -f "stage2_kicad/cand_$tname.kicad_pcb" ] || { note "apply_trunks failed (see apply_trunks.log)"; exit 0; }
copy_sidecars "cand_$name" "cand_$tname"
tail -1 "$out/apply_trunks.log" >> "$status"
echo "== with pours, before routing" >> "$out/drc_summary.txt"; # with the guard wires (POUR_GUARD=1) the router follows the FILLED copper of this board, so the fill of the rule-aware filler is saved into it
board_drc "stage2_kicad/cand_$tname.kicad_pcb" "${tname}_pours" refill ${POUR_GUARD:+save}
render_board "stage2_kicad/cand_$tname.kicad_pcb" pours
note "pours applied, DRC done"

# 2. two-pass Freerouting: pass 1 = critical block-internal nets, pass 2 = the rest around the protected pass-1 copper
route() {   # dsn ses passes [ignored classes]
    local args=(-Xmx8g -jar "$FREEROUTING_JAR" -de "$1" -do "$2" -mp "$3" -mt 1 -l en --router.optimizer.enabled=false --gui.enabled=false --router.autorouter.fallback_strategies=none)
    [ -n "${4:-}" ] && args+=(-inc "$4")
    "$JAVA" "${args[@]}" > "$2.log" 2> "$2.err.log"
    [ -f "$2" ]
}
work=stage2_kicad/work/$tname; board=stage2_kicad/cand_$tname.kicad_pcb
$KICAD_PYTHON stage2_kicad/stage2c_dsn.py "$board" "$work/full.dsn" > "$out/dsn_pass1.log" 2>&1
cp "$work/full.dsn" "$out/full.dsn"; cp "$work/keepout_report.json" "$out/" 2>/dev/null
note "$(grep -o 'pour keepouts: .*' "$out/dsn_pass1.log" | head -1)"
note "DSN: $(grep -c "(plane" "$work/full.dsn") plane entries, $(grep -c "(use_layer" "$work/full.dsn") use_layer entries, $(grep -c "NC_" "$work/full.dsn") pseudo-net lines (isolation rule ${ISOLATION_RULE:-0})"
# route feedback (C12 / C13): results/stage3/CP15/variant_<tag>/route_feedback.json {"critical_nets": [...]} = nets that broke the detour / via limits in the previous
# routed board of this placement; pass 1 lays them first on the free board. Only the count goes to the (public) log.
extra_critical=$($PY -c "import json, os, sys; p = sys.argv[1]; print(','.join(json.load(open(p, encoding='utf-8')).get('critical_nets', [])) if os.path.exists(p) else '')" "$src/route_feedback.json" 2>/dev/null)
[ -n "$extra_critical" ] && note "route feedback: $(echo "$extra_critical" | tr ',' '\n' | wc -l) more nets in pass 1 (route_feedback.json)"
EXTRA_CRITICAL_NETS=$extra_critical $PY stage2_kicad/two_pass_dsn.py critical "$work/full.dsn" "$work/pass1.dsn" >> "$out/dsn_pass1.log" 2>&1
if ! route "$work/pass1.dsn" "$work/pass1.ses" "$passes1" "$(tr -d '\r\n' < "$work/pass1.dsn.later_classes")"; then note "Freerouting pass 1 wrote no session"; cp "$work"/*.log "$out/" 2>/dev/null; exit 0; fi
$KICAD_PYTHON stage2_kicad/stage2b_import_ses.py "$board" "$work/pass1.ses" "stage2_kicad/${tname}_pass1.kicad_pcb" > "$out/import_pass1.log" 2>&1
copy_sidecars "cand_$tname" "${tname}_pass1"
note "routing pass 1 done"
$KICAD_PYTHON stage2_kicad/stage2c_dsn.py "stage2_kicad/${tname}_pass1.kicad_pcb" "$work/pass2_raw.dsn" > "$out/dsn_pass2.log" 2>&1
$PY stage2_kicad/two_pass_dsn.py protect "$work/pass2_raw.dsn" "$work/pass2.dsn" >> "$out/dsn_pass2.log" 2>&1
if ! route "$work/pass2.dsn" "$work/pass2.ses" "$passes2"; then note "Freerouting pass 2 wrote no session"; cp "$work"/*.log "$out/" 2>/dev/null; exit 0; fi
$KICAD_PYTHON stage2_kicad/stage2b_import_ses.py "stage2_kicad/${tname}_pass1.kicad_pcb" "$work/pass2.ses" "stage2_kicad/${tname}_routed.kicad_pcb" > "$out/import_pass2.log" 2>&1
copy_sidecars "cand_$tname" "${tname}_routed"
cp "$work"/*.log "$out/" 2>/dev/null
note "routing pass 2 done"
echo "== routed" >> "$out/drc_summary.txt"; board_drc "stage2_kicad/${tname}_routed.kicad_pcb" "${tname}_routed" refill
cp "stage2_kicad/${tname}_routed.kicad_pcb" "$out/"
render_board "stage2_kicad/${tname}_routed.kicad_pcb" routed
note "routed board DRC done"

# 3. checks on the routed board: C12 detour, C13 vias, then the DC power-integrity simulation on the filled board
$PY stage3_pi/check_routing.py "stage2_kicad/${tname}_routed.kicad_pcb" "$out/check_routing.json" > "$out/check_routing.txt" 2>&1
note "routing checks done"
# foreign tracks / vias inside the trunk pours (the filler cuts the pours around them); the first line holds counts only
$PY "$pipeline_dir/pour_crossings.py" "stage2_kicad/${tname}_routed.kicad_pcb" "$out/pour_crossings.txt" > /dev/null 2>&1
note "$(head -1 "$out/pour_crossings.txt" 2>/dev/null)"
$KICAD_PYTHON stage3_pi/fill_zones.py "stage2_kicad/${tname}_routed.kicad_pcb" "$out/${tname}_routed_filled.kicad_pcb" > "$out/fill.log" 2>&1
$PY stage3_pi/dc_pi_sim.py "$out/${tname}_routed_filled.kicad_pcb" "$out/pi" > "$out/pi.log" 2>&1
note "power-integrity simulation done"
# The python filler above has no custom rule engine: it keeps only the 0.2 mm class clearance, while the KiCad GUI and kicad-cli fill follow the .kicad_dru matrix
# (3 mm around mains copper) and cut a bay around every foreign track, via and pad that close. Same simulation on that rule-aware fill (pi_dru/), and a per-pour
# comparison of the two fills (fill_compare.txt; its first line holds counts only).
cp "stage2_kicad/${tname}_routed.kicad_pcb" "stage2_kicad/${tname}_drufill.kicad_pcb"; copy_sidecars "${tname}_routed" "${tname}_drufill"
kicad-cli pcb drc --severity-all --refill-zones --save-board --format json -o "logs/drc_${tname}_drufill.json" "stage2_kicad/${tname}_drufill.kicad_pcb" > "$out/drufill.log" 2>&1
$PY "$pipeline_dir/fill_compare.py" "$out/${tname}_routed_filled.kicad_pcb" "stage2_kicad/${tname}_drufill.kicad_pcb" "$out/fill_compare.txt" > /dev/null 2>&1
note "$(head -1 "$out/fill_compare.txt" 2>/dev/null)"
# the layout rules DRC does not check (pad exits, vias at pads, corners, board edge, necks of the pours): counts into the notes, details beside them; on the
# board with the rule-aware fill, since the necks are measured on the pours as the filler cuts them
$PY "$pipeline_dir/layout_audit.py" "stage2_kicad/${tname}_drufill.kicad_pcb" "$out/layout_audit" --trunks rules/power_trunks.json > "$out/layout_audit.log" 2>&1
note "$(grep '^layout audit:' "$out/layout_audit.log" | tail -1)"
$PY stage3_pi/dc_pi_sim.py "stage2_kicad/${tname}_drufill.kicad_pcb" "$out/pi_dru" > "$out/pi_dru.log" 2>&1
rm -f "$out/${tname}_routed_filled.kicad_pcb"
# pictures of the board with the pours as the rule-aware filler cuts them (filled_*.png). 12-06 finding (10:2 run c1): fill_zones.py (python) already reads the
# project's .kicad_dru, so python fill and kicad-cli fill agree and pi/ is rule-aware; but the pictures routed_*.png come from the board as imported from the router,
# whose pours were filled before the project rules were next to it (0.2 mm clearance only), so they show pours that the real fill cuts back.
render_board "stage2_kicad/${tname}_drufill.kicad_pcb" filled
note "power-integrity simulation on the rule-aware fill done"
