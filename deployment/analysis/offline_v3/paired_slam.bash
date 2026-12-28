#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source offline_env.bash
r=${1:?paired output}
s=$r/slam
mkdir "$s"
cp "$HOME/sparx-data/analysis/v3-slam/precision.yaml" "$s/"
for run in header_strict mid_strict mid_lock mid_strict-repeat; do
  python3 replay_slam.py ~/sparx-data/bags/*-135332 "$r/135332/tracks/${run%-repeat}.csv" "$s/$run" --config "$s/precision.yaml" --speed 8 > "$s/$run.log"
  python3 metrics.py maps ~/sparx-data/analysis/v3-slam/precise-rf2o-1 "$s/$run" --output "$s/$run.json"
done
python3 metrics.py maps "$s/mid_strict" "$s/mid_strict-repeat" --output "$s/repeat.json"
