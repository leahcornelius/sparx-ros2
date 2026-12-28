# SparX Pi service deployment

This installs services over the existing Ubuntu Jazzy workspaces. It does not provision a blank SD card. Keep the existing drivers, Orbbec udev rules, workspace builds and description checkout. The installer assumes the ROS environment and paths used on sparxpi and sparxpi4. It replaces the service files, leaving ~/scripts intact. Do not run concurrent manual drivers.

The motor guard is the only program allowed to command the ESP32. The installer never installs, enables or starts `sparx-base`, never touches `sparx-guard`, and leaves `/etc/sparx/base.yaml` alone. The guard has its own [rollout](GUARD_ROLLOUT.md) and [robot checks](ROBOT_CHECKS.md).

| Host | Services installed and restarted | Reported by sparx-health |
|---|---|---|
| sparxpi (Pi 3) | description, health | guard, description |
| sparxpi4 (Pi 4) | lidar, camera, health | lidar, camera |

## Install on each Pi

Only use an installer that supports `--dry-run`. The version on `feature/pi-bringup`, `feature/unified-robot` and in older checkouts such as `~/sparx-services` replaces the mask on `sparx-base` and starts it. Do not run it on the Pi 3.

Finish any interrupted apt operations first. Isolate motor power, engage the E-stop and release Studio control. Use a separate clean checkout of the reviewed release so the live source and calibration remain untouched.

```bash
python3 -B deployment/test_install.py
python3 -B deployment/install.py --dry-run
```

Read the plan and diffs. When they are expected, run the same command without `--dry-run`.

```bash
python3 -B deployment/install.py
systemctl list-units --all 'sparx-*'
journalctl -b -u 'sparx-*' -n 50 --no-pager
```

Before changing anything the installer requires the following. It lists what it finds and stops otherwise.

- On the Pi 3, `sparx-base` is inactive and masked with a link to `/dev/null`. This is the same check the guard makes at startup.
- Every installed file matches a released version. A newer or locally edited file stops the install. After reviewing its diff, `--replace PATH` overwrites that one file. Links and masked units are never overwritten.
- The files in the checkout match the hashes in `install.py`, and the ROS workspace provides the needed packages.

It then asks for the sudo password once and hands over to a single root process, which confirms nothing changed since the check. It copies the files it will replace to a new `/var/backups/sparx-install.*` directory, installs, and restarts only the services in the table. Each must keep the same process running for 20 seconds.

Any failed step, Ctrl-C or lost SSH session restores the previous files, enablement and running services, with no further password needed. The rollback then checks the services too. `ROLLBACK INCOMPLETE` lists what to repair by hand. Everything shown is also saved in `install.log` in the backup directory, so after a lost session read the newest one with `sudo sh -c 'cat "$(ls -td /var/backups/sparx-install.*/ | head -1)install.log"'`.

A power loss or `kill -9` cannot be rolled back automatically. It leaves `/var/backups/sparx-install-pending`, which names the backup from before the install. The next run reports it and installs and restarts everything again instead of saying it is up to date. If you use the manual rollback below instead, delete that file afterwards.

When changing `run.sh`, `monitor.py` or `sparx_power.py`, append the new SHA256 to `RELEASES` in `install.py`. The tests fail until this is done.

Pi 4 uses one 2bc5:0800 camera with the Gemini 330 series launch defaults plus depth, accelerometer, gyro and synchronized IMU output enabled (`enable_depth`, `enable_accel`, `enable_gyro` and `enable_sync_output_accel_gyro`). Sensor fusion and mapping use `/camera/gyro_accel/sample`. Check ros2 launch orbbec_camera gemini_330_series.launch.py --show-args for your driver. To pin the SDK serial, add CAMERA_SERIAL=actual_serial to /etc/sparx/environment and restart sparx-camera. Get the SDK serial with ros2 run orbbec_camera list_devices_node while the camera service is stopped. Two matching cameras block startup. Verify both streams and USB speed. The ESP32 adapter serial 0001 is generic, so avoid a second identical adapter on the same host.

## Acceptance checks

- With motor power isolated, boot each host with USB peripherals absent. Other services should continue. Check /diagnostics from another machine on domain 42. Plug each device back into another port, then repeat after a reboot.
- Check ros2 topic hz /scan and /camera/depth/camera_info one at a time. Check ros2 node list and TF. Confirm colour and depth separately. The camera watchdog checks depth metadata only. Description checks graph presence. Duplicate publishers on the same domain can mask faults.
- Unplug and reconnect each device. Expect waiting while absent, up to 60 seconds for first data and restart after 15 seconds of silence following first data. systemd retries exits after five seconds. A deliberate systemctl stop remains stopped.
- Check ros2 topic echo /diagnostics and ros2 topic echo /rosout. Merge by status name, expire entries after 10 seconds without updates and flag missing hosts. The independent health service reports systemd state and restart counts. For historical errors use journalctl on each host. No persistent central log database is installed.

## Rollback

To undo a successful install, use the backup directory printed for that run. Its `plan.txt` lists the files that were created or replaced and the previous service states. The backup is only readable with sudo and keeps full paths, so `BACKUP/opt/sparx/monitor.py` belongs at `/opt/sparx/monitor.py`.

Restore each replaced file with `sudo cp -a --remove-destination`. For a unit that was created, run `sudo systemctl disable --now` on it and then remove its file. Finish with `sudo systemctl daemon-reload` and restart the services listed in the plan. Leave `sparx-base` masked and `sparx-guard` as it is.
