#!/usr/bin/env bash
# Live fused map with a recording. Never drives SparX.
# Usage: map.sh NAME psu|battery [minutes, up to 10] [--from last|MAPNAME]
set -eo pipefail
[[ $# -ge 2 ]] || { echo 'Usage: map.sh NAME psu|battery [minutes] [--from last|MAPNAME]'; exit 2; }
cd "$(dirname "$(readlink -f "$0")")"
name=$1 power=$2 minutes=10
shift 2
if [[ ${1:-} =~ ^[0-9.]+$ ]]; then minutes=$1; shift; fi
exec python3 -B live_map.py live "$name" --power "$power" --minutes "$minutes" "$@"
