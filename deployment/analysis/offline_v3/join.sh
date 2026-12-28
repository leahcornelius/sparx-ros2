#!/usr/bin/env bash
# Join two saved maps into a new one. Offline, the originals do not change.
# Usage: join.sh FIRST SECOND NEWNAME [--pick 1|2|3]
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"
source offline_env.bash
exec python3 -B join.py "$@"
