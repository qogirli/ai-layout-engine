#!/usr/bin/env bash
# Helpers shared by the pipeline scripts: source this file. Needs $data (absolute data directory), $PY, $KICAD_PYTHON.

publish_progress() {   # message: put this run's result folder on the data branch (only on Actions, where PUBLISH_BRANCH is set), so every stage can be read at once
    [ -n "${PUBLISH_BRANCH:-}" ] || return 0
    bash "$pipeline_dir/publish_results.sh" "$data" "$PUBLISH_BRANCH" "$1 (run ${GITHUB_RUN_ID:-local}, variant $variant)" "${progress_path:?}" > /dev/null 2>&1 || true
}

drc_summary() {   # drc.json: violation counts by type and the number of unconnected items
    $PY -c "import json,collections,sys; d=json.load(open(sys.argv[1],encoding='utf-8')); c=collections.Counter(v['type'] for v in d['violations']); print('violations', dict(c.most_common())); print('unconnected', len(d.get('unconnected_items',[])))" "$1"
}

build_candidate() {   # placement name floorplan  (Linux port of stage2_kicad/build_candidate.ps1)
    local placement=$1 name=$2 floorplan=$3 board=stage2_kicad/cand_$2.kicad_pcb
    cd "$data"
    $KICAD_PYTHON stage2_cpsat/apply_placement.py stage2_kicad/cand_O_original.kicad_pcb "$placement" "$board"
    $KICAD_PYTHON stage2_kicad/stage2b_signal_layers.py "$board"
    $KICAD_PYTHON stage2_kicad/stage2c_layers.py "$board"
    $KICAD_PYTHON stage2_kicad/stage2c_rules.py "$board"
    $KICAD_PYTHON stage2_kicad/add_ground_planes.py "$board" "$board" "$floorplan"
    kicad-cli pcb drc --severity-all --format json -o "logs/drc_${name}_place.json" "$board"
    drc_summary "logs/drc_${name}_place.json"
}

render_board() {   # board prefix: copper of the outer layers and of the inner planes as PNG (KiCad SVG export, cairosvg)
    local board=$1 prefix=$2 spec
    for spec in "top:F.Cu,Edge.Cuts" "bottom:B.Cu,Edge.Cuts" "inner:In1.Cu,In2.Cu,Edge.Cuts"; do
        kicad-cli pcb export svg --layers "${spec#*:}" --mode-single --exclude-drawing-sheet --page-size-mode 2 -o "$out/${prefix}_${spec%%:*}.svg" "$board" > /dev/null 2>&1
    done
    $PY stage2_kicad/svg_to_png.py 2600 "$out/${prefix}"_*.svg > /dev/null 2>&1 && rm -f "$out/${prefix}"_*.svg
}

# apply_preset NAME: the rule switches of a named rule set (rules/route_presets.json of the data repository) as environment variables, so that the routing run
# and the completion run of a board write the same rules next to it. Returns 1 when the preset does not exist. Call it inside the data directory.
apply_preset() {
    eval "$($PY -c "
import json, shlex, sys
preset = json.load(open('rules/route_presets.json', encoding='utf-8'))[sys.argv[1]]
names = {'class_widths': 'CLASS_WIDTHS', 'class_vias': 'CLASS_VIAS', 'clearances': 'CLEARANCES', 'base_clearance': 'BASE_CLEARANCE_MM', 'edge_clearances': 'EDGE_CLEARANCES',
         'min_track_width': 'MIN_TRACK_WIDTH_MM', 'rescue_preferred': 'RESCUE_PREFERRED', 'net_classes': 'NET_CLASSES', 'inner_plane_clearance': 'INNER_PLANE_CLEARANCE_MM',
         'plane_zone_clearance': 'PLANE_ZONE_CLEARANCE_MM', 'edge_shrink': 'EDGE_SHRINK_MM', 'pour_guard': 'POUR_GUARD', 'smd_via_keepout': 'SMD_VIA_KEEPOUT_MM',
         'rescue_edge_preferred': 'RESCUE_EDGE_PREFERRED', 'rescue_protect_pours': 'RESCUE_PROTECT_POURS', 'pad_pair_nudge': 'PAD_PAIR_NUDGE_MM',
         'clearance_floors': 'CLEARANCE_FLOORS', 'rescue_mid_distance': 'RESCUE_MID_DISTANCE', 'rescue_rippable_node_width': 'RESCUE_RIPPABLE_NODE_WIDTH',
         'replace_plan': 'REPLACE_PLAN', 'rescue_rejoin_margins': 'RESCUE_REJOIN_MARGINS', 'rescue_rip_high_voltage': 'RESCUE_RIP_HIGH_VOLTAGE', 'grow_pours': 'GROW_POURS', 'more_array_vias': 'MORE_VIAS', 'stack_pours': 'STACK_POURS', 'screw_holes': 'SCREW_HOLES', 'hand_routes': 'HAND_ROUTES', 'prune_idle_vias': 'PRUNE_IDLE_VIAS'}
for key, name in names.items():
    if key in preset: print('export %s=%s' % (name, shlex.quote(preset[key] if isinstance(preset[key], str) else json.dumps(preset[key]))))
" "$1")" || return 1
}
