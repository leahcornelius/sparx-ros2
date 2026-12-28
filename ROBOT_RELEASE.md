# Robot software source layout

This consolidation branch stages the robot code. Existing deployed services remain unchanged.

- ros2_ws/src/sparx_base: legacy ROS velocity bridge.
- ros2_ws/src/sparx_description: robot description and CAD exports.
- firmware/esp32-motor: PlatformIO firmware.
- pi_guard: staged exclusive motor writer from Studio V2.
- deployment: existing service supervisor and staged guard unit.

Source revisions: sparx-ros2 e3ccb760d0bf9c3cf0c1f5cdb9a4f6f683bdd533, sparx_description d906b17655b90ba8d56cfab279e50175b25f3b3e, motorDriver 362bfe7624da610afd1001125c3615adafe14581. The guard is copied from the local Studio V2 checkout. Original repositories remain intact. Imported files retain their content; their individual Git histories remain in the original repositories. Check local modifications in source repositories before release.

## Movement

The legacy bridge accepts /cmd_vel and can arm automatically. Studio V2 uses an authenticated TLS connection to the standalone Pi guard, which exclusively writes serial commands to the ESP32. Studio live driving is disabled until provisioned. The guard currently has no ROS command subscriber. There is no autonomous Nav2 integration yet.

For autonomy, implement and test an onboard adapter from Nav2 velocity output to the same guarded authority protocol. Use separate input topics for manual and autonomous requests and one arbiter. Never run the legacy bridge alongside the guard. A fresh command, valid lease, explicit mode and safety checks are required at the final writer. Nav2 goal and pause handling remain separate from velocity transport. Hardware stop remains independent.

## Building without activation

On a Jazzy Linux host with colcon and the package dependencies installed, from this repository:

    source /opt/ros/jazzy/setup.bash
    colcon build --base-paths ros2_ws/src --symlink-install --packages-select sparx_base sparx_description
    source ros2_ws/install/setup.bash

Build firmware with PlatformIO in firmware/esp32-motor using pio run. This does not flash the ESP32. Tool and library versions are pinned. Tests, flashing, rollback and bench checks are in [the firmware README](firmware/esp32-motor/README.md).

Sensor vendor drivers are still external dependencies. deployment/install.py targets the original home workspace paths and is not a fresh-machine installer. It installs the support services only, never the legacy base or the guard. Older copies of it unmask and start the legacy base, so do not run them on the Pi 3. See [the installer notes](deployment/README.md).

## Deployment

Use the [diagnostic account procedure](deployment/DIAGNOSTICS.md) before reading live host state. The [Pi 3 guard staging runbook](deployment/GUARD_ROLLOUT.md) covers calibration preflight and supervised commissioning. The [Pi 4 Gemini trial](deployment/GEMINI_FUSION.md) uses isolated replay before any TF handover.

Use a reviewed release commit, build in a separate checkout and preserve the current runtime and configuration. Stage and test before activating units. Follow [the guard rollout](deployment/GUARD_ROLLOUT.md) for private identities, exclusive serial access, power isolation and rollback. Do not install the guard service alone. The owner verified bench motion and stop behavior. Comparing the installed files with the release and repeating the five-stop test on the current guard remain outstanding.

No automatic pull, service restart or firmware flashing is configured. After release review, a manual update should fetch a named tag, build in a new directory, run checks and activate under supervision. Keep the previous release available for rollback. Never resume motion automatically after an update.

## Pi 3 guard commissioning delta (20 December 2026)

The original unified source tree and legacy calibration remain the baseline. The guard candidate adds split-line handling for ESP32 boot and runtime serial replies, an explicit RTS reset at startup, a persistent legacy-service mask gate, and a character-device owner/mode gate before opening serial. These changes are in `pi_guard/service.py`; the isolated watchdog probe is `deployment/check_esp_watchdog.py`. The guard still requires exclusive serial access, the reviewed firmware banner, mutual TLS, a manual arm, and the independent physical stop. It has no ROS velocity subscriber. The diagnostic account is read-only and separate from Studio's observer.

The owner reported a clean latch restart and power-cycle, a working physical E-stop, and bench track motion. The isolated watchdog probe reported failsafe and neutral 1500 µs outputs at its first sample 407 ms after the final command, followed by disarm. These are owner-provided hardware observations, not results of the repository's local tests. The owner subsequently verified that setting `invert_throttle: false` in the installed `/etc/sparx-guard/base.yaml` corrected forward/reverse while steering remained unchanged. This is a **deployment calibration delta** from the original `invert_throttle: true` legacy YAML. Do not replace the historical baseline or silently apply the correction to another robot. Record and compare the effective installed YAML before any future deployment.

The Pi-installed guard source, unit, adapter-specific udev rule, firewall allowlist, and effective calibration still require privileged owner hashes and comparison with this release. The watchdog probe's output is recorded above; retain its original log with the owner. Do not treat a local test or a successful `systemd-analyze verify` as a restart timing retest. Keep guard activation and further hardware restart testing under the supervised rollout procedure. `deployment/GUARD_ROLLOUT.md` describes the backup, hash capture, firewall and device-rule checks, and rollback.

The 90-second shutdown fault seen during commissioning was fixed in code on 20 December 2026. The old service waited for every client to disconnect before it disarmed, so an open Studio could hold it until systemd killed it. That is a strong match for the hang, but the hang itself was never traced on the robot. Commit `0393a21` disarms first and refuses late commands, and `d387076` allows up to three disarm attempts. Five supervised stop and start cycles were reported to pass after those fixes, but the logs were not kept. The guard has changed since then, so the current version still needs its own five-stop test, check 3 in [the robot checks](deployment/ROBOT_CHECKS.md).

## Guard releases

`deployment/guard_release.py` packages the guard from a commit, installs it, runs the five-stop test and rolls back. It replaces three scripts that were pinned to older versions. No guard checksums are stored in Git. After a guard change is committed, make a new release folder with `python3 -B deployment/guard_release.py release COMMIT FOLDER`, which writes the checksum list.
