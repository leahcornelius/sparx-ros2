# Reproduce the offline Gemini comparison

These scripts read a recorded bag and write new files to the requested output directories. They do not launch the live mapper, publish `/odom`, or change TF ownership. The known-angle recording is on the WSL host at `~/sparx-data/bags/gemini-known-angle-20261220-135332`; the bag is excluded from Git.

Use Ubuntu 24.04 with ROS 2 Jazzy, `rosbag2_py` with MCAP support, NumPy, CMake, Eigen, and the locally built RF2O source and static library at the paths expected in `compare_gemini_rf2o.py`. From the repository root in WSL:

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/sparx_ws/install/local_setup.bash"
export ROS_DOMAIN_ID=71
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
bag="$HOME/sparx-data/bags/gemini-known-angle-20261220-135332"
out="$HOME/sparx-data/analysis/gemini-known-angle-rf2o"
mkdir -p "$(dirname "$out")"
python3 -B deployment/analysis/compare_gemini_rf2o.py "$bag" "$out"
python3 -B deployment/analysis/gemini_yaw_ekf.py \
  "$bag" "$out/rf2o-odom.csv" "$HOME/sparx-data/analysis/gemini-known-angle-ekf"
```

Each output directory must be new. Compare its `summary.json` with [known-angle-summary.json](known-angle-summary.json) and [ekf-summary.json](ekf-summary.json). The analysis depends on the recorded static transforms and the exact installed RF2O library. Keep the build log and generated CSV with the local bag, not in the release. The review of the four actual turns is [known-angle-review.md](known-angle-review.md); the filter results and limits are [ekf-review.md](ekf-review.md).

The EKF script is a two-state yaw and yaw-rate offline experiment. Its provisional covariance and fixed windows are specific to this bag. It does not implement the ROS `robot_localization` node and does not validate a live fusion configuration.
