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
