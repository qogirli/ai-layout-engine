#!/usr/bin/env bash
# Speed of this machine for the placement solver (pipeline/bench_cpsat.py; a synthetic model, no board data: the output may stay in the public log).
# usage: bench_machine.sh DATA_DIR [label]    result also in DATA_DIR/results/bench/<label>_<run id>.json
set -u
here=$(cd "$(dirname "$0")" && pwd)
data=$(cd "$1" && pwd); label=${2:-runner}
PY=${PY:-python3}; export PYTHONUNBUFFERED=1
mkdir -p "$data/results/bench"
$PY "$here/bench_cpsat.py" "$label" "$data/results/bench/${label}_${GITHUB_RUN_ID:-local}.json"
