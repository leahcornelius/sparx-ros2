#!/usr/bin/env bash
# Live fused map with a recording. Never drives SparX.
# Usage: map.sh NAME psu|battery [minutes, 1 to 10, or 0 to run until Enter] [--from last|MAPNAME]
#        map.sh features   What this version can do, for Studio. Needs no robot.
set -eo pipefail
if [[ $# == 1 && $1 == features ]]; then echo '{"open_ended": true, "progress": 1, "keep": true}'; exit 0; fi
[[ $# -ge 2 ]] || { echo 'Usage: map.sh NAME psu|battery [minutes, 0 for no limit] [--from last|MAPNAME]'; exit 2; }
cd "$(dirname "$(readlink -f "$0")")"
name=$1 power=$2 minutes=10
shift 2
if [[ ${1:-} =~ ^[0-9.]+$ ]]; then minutes=$1; shift; fi
exec python3 -B live_map.py live "$name" --power "$power" --minutes "$minutes" "$@"
