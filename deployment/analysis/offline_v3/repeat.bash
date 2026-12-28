#!/usr/bin/env bash
# Run in a fresh WSL shell. One sequential writer, only new output directories.
set -eo pipefail
cd "$(dirname "$0")"
source ./offline_env.bash
root=${1:?supply a new absolute analysis directory}
check=${2:?supply absolute path to original sparx_yaw_check.py}
[[ "$root" == /* && "$check" == /* ]]
echo "dd077ae649929d24df98047d90f371d9d47660fdffa5f18d51d6a3a1cd74a18d  $check" | sha256sum -c -
[[ $(git rev-parse HEAD) == b234d197c8cbadbba5255bbb7343a29c741ded28 ]]
git diff --quiet HEAD -- ../compare_gemini_rf2o.py ../gemini_yaw_ekf.py ../rf2o-offline
mkdir "$root"
a="$root/v3"
b="$HOME/sparx-data/bags"
s="$root/v3-slam"
m="$root/v3-metrics"
mkdir "$a" "$s" "$m"
python3 -m pytest -q -p no:cacheprovider
python3 "$check" --demo --out "$a/demo"
for pair in 135332:bench 101259:parked; do
  id=${pair%:*}
  mkdir "$a/$id"
  python3 ../compare_gemini_rf2o.py "$b"/*-"$id" "$a/$id/raw"
  (cd ../../.. && python3 "$check" --trial "${pair#*:}" --bag "$b"/*-"$id" --out "$a/$id/check" --rf2o "$a/$id/raw/rf2o-odom.csv")
done
python3 ../gemini_yaw_ekf.py "$b"/*-135332 "$a/135332/raw/rf2o-odom.csv" "$a/135332/old_ekf"
python3 experiment.py "$b" "$a" --build-missing
python3 diagnostics.py "$a"
python3 timing.py "$b" "$a"
for pair in 135332:known 101259:smoke 130525:imu; do
  id=${pair%:*}
  for mode in scans held-maps; do
    python3 metrics.py "$mode" "$b"/*-"$id" "$a/$id/held_tracks/"*.csv --held-out-every 5 --output "$m/$id-$mode.json"
  done
  python3 metrics.py scans "$b"/*-"$id" "$a/$id/tracks/"*.csv --output "$m/$id-tracks.json"
  for method in rf2o candidate; do
    python3 replay_slam.py "$b"/*-"$id" "$a/$id/tracks/$method.csv" "$s/${pair#*:}-$method-1"
  done
done
sed 's/check_min_dist_and_heading_precisely: false/check_min_dist_and_heading_precisely: true/' "$HOME/sparx_ws/config/slam.yaml" > "$s/precision.yaml"
grep -q 'check_min_dist_and_heading_precisely: true' "$s/precision.yaml"
for run in rf2o-1 candidate-1 gyro-1 auto_gyro-1 ekf-1 rf2o-2 candidate-2; do
  python3 replay_slam.py "$b"/*-135332 "$a/135332/tracks/${run%-*}.csv" "$s/precise-$run" --config "$s/precision.yaml" --speed 8
done
python3 verify.py "$a" "$root/verified"
python3 replay_slam.py "$b"/*-135332 "$a/135332/tracks/rf2o.csv" "$s/control8-rf2o" --speed 8
