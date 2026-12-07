#!/bin/bash
# A local sample of seconds for ONE small change of a reviewer: take tracks out by a plan, lay tracks by hand, let the completion router join the rest of
# the named nets, and say what happened. No KiCad here: the pours keep the fill of the board that is read (the cloud run refills them).
#
# usage: try_fix.sh BOARD WORK_DIR NET[,NET...] [PLAN.json|-] [HAND.json|-]      (run from the root of the data repository; TRUNKS=rules/power_trunks.json)
#   PLAN.json: a plan of pipeline/replace_parts.py, e.g. {"relay_nets": ["N"]} or {"relay_tracks": [{"net": "N", "box": [x0, y0, x1, y1], "vias": true}]}
#   HAND.json: tracks by hand for pipeline/rescue_router.py --hand: [{"net": "N", "layer": "F.Cu", "width": 0.3, "points": [[x, y], ...]}, {"net": "N", "via": [x, y]}]
# writes WORK_DIR/a.kicad_pcb (after the plan), b.kicad_pcb (after the router), router.json, and pictures of the nets (net_review.py) in WORK_DIR/after
set -e
board=$1; work=$2; nets=$3; plan=${4:--}; hand=${5:--}; here=$(cd "$(dirname "$0")" && pwd); stem=${board%.kicad_pcb}; trunks=${TRUNKS:-rules/power_trunks.json}
mkdir -p "$work"; for s in kicad_pro kicad_dru clearance_matrix.json; do cp "$stem.$s" "$work/a.$s"; cp "$stem.$s" "$work/b.$s"; done
if [ "$plan" != - ]; then
    python3 "$here/../pipeline/replace_parts.py" "$board" "$work/a.kicad_pcb" --plan "$plan" --pro "$work/a.kicad_pro" --matrix "$work/a.clearance_matrix.json" --report "$work/replace.json" 2>&1 | tail -1 | cut -c1-400
else cp "$board" "$work/a.kicad_pcb"; fi
args=(); [ "$hand" != - ] && args=(--hand "$hand"); [ -n "${HAND_ONLY:-}" ] && args+=(--hand-only)   # HAND_ONLY=1: only lay and check the tracks by hand (seconds)
python3 "$here/../pipeline/rescue_router.py" "$work/a.kicad_pcb" "$work/b.kicad_pcb" --nets "$nets" --trunks "$trunks" "${args[@]}" --report "$work/router.json" 2>&1 | grep '^rescue: \(hand\|joints\)' | cut -c1-330
python3 - "$work/router.json" <<'PY'
import json, sys
r = json.load(open(sys.argv[1], encoding='utf-8'))
for h in r.get('hand_routes', []): print('hand', h['net'], h['what'], 'LAID' if h['laid'] else 'REFUSED ' + json.dumps(h.get('too_close_to'), ensure_ascii=False)[:500])
for net, e in r.get('nets', {}).items():
    for j in e.get('joints', []): print('joint', net, {k: j.get(k) for k in ('width', 'strict_distances', 'vias', 'length', 'layers', 'via_array')})
PY
python3 "$here/net_review.py" "$work/b.kicad_pcb" "$work/after" --trunks "$trunks" --only "$nets" | cut -c1-300
