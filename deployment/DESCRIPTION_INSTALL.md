# Install the new robot model on Pi 3

**Installed on 31 December 2026** from `cef27fd`. The steps below are for the next update. Ask Leah before each part. Leah runs anything with `sudo`. SparX parked, motor power isolated.

This replaces only the `sparx_description` package in `~/sparx/ros2_ws` and restarts `sparx-description`. It does not touch the guard, the base service, the firmware, Pi 4, `/opt/sparx`, or any unit file. The other pending Pi 3 job, `install.py` (status row R5), is separate. Do it before or after, not in the same sitting, so a fault has one possible cause.

## What is known about Pi 3

- `sparx-description` runs `/opt/sparx/run.sh description`, which loads `~/sparx/ros2_ws/install/setup.bash` (`deployment/run.sh`). `monitor.py` then starts `ros2 launch sparx_description description.launch.py`.
- On 20 December 2026 `~/sparx` was a Git checkout at `3564956` with a local change in `config/base.yaml`. **Do not reset, pull or clean it.** `~/sparx-robot` is a different checkout which nothing runs from.
- Read on 31 December 2026: `src/sparx_description` is a real folder with its own Git checkout of the old `leahcornelius/sparx_description` repository, at `d906b17`, built with `--symlink-install`. Its one local change, in `generated_geometry.xacro`, is comments and rounding. The backup keeps it.
- Fast DDS shared memory belonging to `sparx` disappears from `/dev/shm` when the last SSH session ends (systemd's `RemoveIPC`). ROS programs run on Pi 3 itself then hear nothing from this service. Other machines are not affected. Set `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` when listening on Pi 3.

## 1. Look first (changes nothing)

On Pi 3:

```bash
cd ~/sparx/ros2_ws
ls -ld src src/sparx_description install/sparx_description build/sparx_description
find -L src -name package.xml -path '*sparx_description*'
git -C src/sparx_description log -1 --oneline; git -C src/sparx_description status --short
find install/sparx_description/share/sparx_description -type l | head
sha256sum src/sparx_description/urdf/* install/sparx_description/share/sparx_description/urdf/*
dpkg-query -W ros-jazzy-xacro ros-jazzy-robot-state-publisher python3-yaml
systemctl show sparx-description -p ActiveState,NRestarts,ExecStart; df -h ~
```

Go on only if there is exactly one `sparx_description` package, at `src/sparx_description` as a real folder, and it has no local changes worth keeping. Save this output with the task note.

## 2. Copy the package

In WSL, from the checkout with the reviewed commit. `C` is that commit.

```bash
C=<commit>
git archive --prefix=sparx-model-$C/ -o /tmp/sparx-model-$C.tar $C:ros2_ws/src/sparx_description
sha256sum /tmp/sparx-model-$C.tar
scp /tmp/sparx-model-$C.tar sparx@192.168.0.178:
```

On Pi 3, check the same checksum with `sha256sum ~/sparx-model-$C.tar`.

## 3. Build beside the running copy, then swap

The new package is built and checked in its own folder first. The running one is untouched.

```bash
C=<commit>; set -o pipefail
source /opt/ros/jazzy/setup.bash
mkdir -p ~/sparx-model-test/src && tar -xf ~/sparx-model-$C.tar -C ~/sparx-model-test/src
cd ~/sparx-model-test && colcon build --packages-select sparx_description
( source install/setup.bash
  xacro install/sparx_description/share/sparx_description/urdf/sparx.urdf.xacro > model.urdf && grep -c '<joint' model.urdf )
```

Expect `6`. Anything else, or an error, means stop. This also shows that Pi 3's own xacro version can read the file.

Copy [switch_description.sh](switch_description.sh) to Pi 3 as well. Then **Leah** runs it there, as `sparx` and without `sudo`:

```bash
bash ~/switch_description.sh ~/sparx-model-test/src/sparx-model-<commit>
```

It asks whether SparX is parked and isolated, saves the old model outside the workspace, builds the new one in place, restarts `sparx-description` and checks that it stays up for 20 seconds. If anything fails, or the connection drops, it puts the old model back. It prints the backup folder.

## Roll back

```bash
bash ~/switch_description.sh --back ~/sparx-model-backup-<time>
```

Roll back any matching Studio change with it, and restart RF2O, mapping and Nav2.

## 4. Check on the robot

Still parked, motor power isolated.

1. **Restart what reads the mounting once:** Studio's live map (it starts RF2O) and Nav2. Start a **new** map. Do not continue one made before the change.
2. **Frames.** Before starting the live map, on Pi 3, listening only:

   ```bash
   source /opt/ros/jazzy/setup.bash
   export ROS_DOMAIN_ID=42 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
   python3 -B ~/sparx-model-test/src/sparx-model-<commit>/scripts/check_live_tf.py
   ```

   Every line must say `ok`. `published 2 times` means another program also publishes that mount.
3. **Flat floor.** In RViz with fixed frame `base_footprint`, show the depth cloud over clear floor. It should lie at height 0 with no slope. Note the height at about 0.5, 1 and 2 m.
4. **Lidar and depth on a flat wall.** Face a bare wall 1 to 2 m away. The scan line should lie on the cloud. Then turn SparX about 30° by hand and look again: a gap that stays the same is a position error, one that grows sideways is an angle error.

   This one can go either way. The old camera-to-lidar offset was once lined up by eye, and the CAD puts the camera 22 mm further left and 12 mm higher relative to the lidar. **Tell Leah if the overlay is worse than before.** Do not adjust numbers to hide it.
5. **Lidar position by ruler.** With motor power off, push SparX square against a wall until both tracks touch. At the same place across SparX, measure level from the wall to the front of the lidar's round body, and from the wall to the front face of the base plate. The lidar number should be 46.7 mm bigger. That is the 74.5 mm to the lidar's centre less its 27.8 mm radius, and the tensioners do not affect it.
