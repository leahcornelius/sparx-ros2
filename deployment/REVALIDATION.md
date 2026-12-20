# Checks when SparX returns from physical maintenance

This is a record and test plan for the Pi administrator. It does not authorize an unattended update or a powered drive. Keep motor power isolated for service and serial checks. Preserve the installed working configuration and the backup paths from the original rollout.

## 1. Capture the installed revision

On Pi 3, save the output of these read-only commands before replacing anything:

```bash
git -C "$HOME/sparx-robot" rev-parse HEAD
git -C "$HOME/sparx-robot" status --short
systemctl cat sparx-guard.service
systemctl show -p ActiveState -p MainPID -p Result sparx-guard.service sparx-base.service
readlink /etc/systemd/system/sparx-base.service
sudo sha256sum /opt/sparx-guard/pi_guard/*.py /etc/systemd/system/sparx-guard.service /etc/sparx-guard/base.yaml
sudo find /etc/udev/rules.d -maxdepth 1 -type f -name '*sparx*' -print -exec sha256sum {} \;
sudo ss -ltnp 'sport = :9443'
```

Compare source and service hashes with the reviewed commit. Compare a protected copy of the effective guard YAML with the original pre-guard YAML using `python3 -B -m deployment.guard_preflight original.yaml --staged installed-guard.yaml --approved-throttle-delta`. This allows the owner-verified throttle reversal and manual arming setting only. Keep the protected YAML and TLS identities off Git.

## 2. Diagnose the open guard shutdown timeout

With motor power isolated, Studio disconnected from drive, and the physical E-stop engaged, record the time and service journal around one controlled stop. Verify that the adapter is released and that disarm and neutral feedback are reported before any restart. The previously observed stop waited 90 seconds and ended in SIGKILL; its cause has not been established. Do not interpret a subsequent successful start as proof that shutdown completed safely.

```bash
date --iso-8601=seconds
sudo systemctl stop sparx-guard.service
systemctl show -p ActiveState -p SubState -p Result -p MainPID sparx-guard.service
sudo journalctl -b -u sparx-guard.service --since '10 minutes ago' --no-pager
sudo fuser -v /dev/ttyUSB0
```

If the stop hangs, capture a process stack and open file descriptors from another admin terminal before systemd's stop timeout, then retain the journal. Reconcile the actual process and serial state before changing `TimeoutStopSec` or any Python shutdown path. The guard's separate ESP watchdog and physical E-stop remain the independent protection during this investigation.

## 3. Pi 4 camera and sensor recovery

Check the effective `sparx-camera.service` and camera launcher against the saved pre-IMU backup. Verify color, depth and `/camera/gyro_accel/sample` after a controlled start, plus lidar `/scan` and the recorded static frame transform. The camera container previously faulted during two SIGINT teardowns; capture the journal and exit status if that repeats. Keep Pi 4 source edits separate from the guard release until the installed file hash and original backup are recorded.

## 4. Supervised acceptance

After maintenance, repeat the read-only TLS latch and neutral check, the guard restart and power-cycle checks, and the unique serial ownership check under isolation. Only then run the documented low-speed bench drive with tracks clear of contact, the physical E-stop within reach and a human present. Verify forward and reverse, both turns, deadman release and stop. Record the exact installed commit, YAML hash, Studio source revision, test date and any failed checks. Floor testing waits for the slipping right track repair and a separate decision.
