# SparX Pi service deployment

This installs services over the existing Ubuntu Jazzy workspaces. It does not provision a blank SD card. Keep the existing drivers, Orbbec udev rules, workspace builds and description checkout. The installer assumes the ROS environment and paths used on sparxpi and sparxpi4. It replaces the service files, leaving ~/scripts intact. Do not run concurrent manual drivers.

## Install on each Pi

Finish any interrupted apt operations first. Isolate motor power, engage the E-stop and stop all command publishers. The existing base code can automatically ARM on connection and accept a continuing velocity stream. Keep motor power isolated for all reconnect tests. A working serial link does not prove a working motor controller.

Use a separate checkout so the live Pi 3 source and calibration remain untouched.

```bash
git clone -b feature/pi-bringup https://github.com/leahcornelius/sparx-ros2.git ~/sparx-services
cd ~/sparx-services
python3 -B deployment/test_deploy.py
python3 deployment/install.py
systemctl list-units --all 'sparx-*'
journalctl -b -u 'sparx-*' -n 50 --no-pager
```

For updates run git pull --ff-only and rerun the installer. The Pi 3 must have /sparx_base_node running on first install. Its effective parameters are saved in /etc/sparx/base.yaml. Check inversions, timeouts and arm_on_start before restoring power. Subsequent installs reuse that file. The installer expects exactly one matching node and the standard description launch. Keep the calibration file and record installed workspace commits separately. The original upstream package defaults are unchanged. Always use the service entry points for persistent serial selection.

Pi 4 uses one 2bc5:0800 camera with the Gemini 330 series launch defaults plus depth enabled. Check ros2 launch orbbec_camera gemini_330_series.launch.py --show-args for your driver. To pin the SDK serial, add CAMERA_SERIAL=actual_serial to /etc/sparx/environment and restart sparx-camera. Get the SDK serial with ros2 run orbbec_camera list_devices_node while the camera service is stopped. Two matching cameras block startup. Verify both streams and USB speed. The ESP32 adapter serial 0001 is generic, so avoid a second identical adapter on the same host.

## Acceptance checks

- With motor power isolated, boot each host with USB peripherals absent. Other services should continue. Check /diagnostics from another machine on domain 42. Plug each device back into another port, then repeat after a reboot.
- Check ros2 topic hz /scan, /camera/depth/camera_info and /sparx/base/status one at a time. Check ros2 node list and TF. Confirm colour and depth separately. The camera watchdog checks depth metadata only. The base watchdog checks bridge output, not ESP acknowledgements. Description checks graph presence. Duplicate publishers on the same domain can mask faults.
- Unplug and reconnect each device. Expect waiting while absent, up to 60 seconds for first data and restart after 15 seconds of silence following first data. systemd retries exits after five seconds. A deliberate systemctl stop remains stopped.
- Check ros2 topic echo /diagnostics and ros2 topic echo /rosout. Merge by status name, expire entries after 10 seconds without updates and flag missing hosts. The independent health service reports systemd state and restart counts. For historical errors use journalctl on each host. No persistent central log database is installed.

## Rollback

Use the backup directory printed by the installer for that specific run. On first rollout disable and stop the new sparx-health service on both hosts and sparx-camera on Pi 4. Stop other affected units, restore the saved .service files into /etc/systemd/system with sudo install -m 0644, then sudo systemctl daemon-reload and restart the original units. For later rollbacks also restore saved monitor.py and run.sh into /opt/sparx. The old scripts may still require a particular tty number.
