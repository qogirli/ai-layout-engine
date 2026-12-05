#!/usr/bin/env bash
# usage: diagnose_infeasible.sh DATA_DIR VARIANT ZONE[,ZONE...] [seconds per solve]   (see diagnose_infeasible.py)
set -u
here=$(cd "$(dirname "$0")" && pwd)
exec "${PY:-python3}" "$here/diagnose_infeasible.py" "$@"
