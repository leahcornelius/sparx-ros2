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

Compare source and service hashes with the reviewed commit. Compare a protected copy of the effective guard YAML with the original pre-guard YAML using `python3 -B -m deployment.guard_preflight original.yaml --staged installed-guard.yaml --approved-throttle-delta --approved-steering-delta`. This allows only the owner-verified throttle reversal, the steering flip of 28 December 2026 and the manual arming setting. Keep the protected YAML and TLS identities off Git.

## 2. Repeat the five-stop test

The 90-second shutdown fault seen during commissioning was fixed in code on 20 December 2026. The old service waited for every client to disconnect before it disarmed, so an open Studio could hold it until systemd killed it. That is a strong match for the hang, but the hang itself was never traced on the robot. Commit `0393a21` disarms first and refuses late commands, and `d387076` allows up to three disarm attempts. Five supervised stop and start cycles were reported to pass after those fixes, but the logs were not kept.

The normal motion deadline stays at 40 ms. Only shutdown allows 150 ms per command. A stop latch that cannot be saved still counts as a failed shutdown.

The guard has changed since then, so the current version still needs its own five-stop test. Use [the robot checks](ROBOT_CHECKS.md). If a stop hangs, capture a process stack and open file descriptors from another admin terminal, then keep the journal. A later successful start does not prove that the shutdown completed safely.

## 3. Pi 4 camera and sensor recovery

Check the effective `sparx-camera.service` and camera launcher against the saved pre-IMU backup. Verify color, depth and `/camera/gyro_accel/sample` after a controlled start, plus lidar `/scan` and the recorded static frame transform. The camera container previously faulted during two SIGINT teardowns; capture the journal and exit status if that repeats. Keep Pi 4 source edits separate from the guard release until the installed file hash and original backup are recorded.

## 4. Supervised acceptance

After maintenance, repeat the read-only TLS latch and neutral check, the guard restart and power-cycle checks, and the unique serial ownership check under isolation. Only then run the documented low-speed bench drive with tracks clear of contact, the physical E-stop within reach and a human present. Verify forward and reverse, both turns, deadman release and stop. Record the exact installed commit, YAML hash, Studio source revision, test date and any failed checks. Floor testing waits for the slipping right track repair and a separate decision.
