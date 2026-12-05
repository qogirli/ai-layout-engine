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
