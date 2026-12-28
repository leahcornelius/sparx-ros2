# Pi 3 guard synchronization release

## Evidence and boundaries

On 21 December 2026 all four deployed Python hashes matched b234d19. The operator's journal showed at least ten out-of-sequence lines before STOP 68 completed in 131.1 ms during shutdown, then ARM 69 0 in 9.2 ms. That is evidence of queued replies. CP2102 was present during inspection. Repeated kernel undervoltage warnings spanned the restart. The filtered tail cannot exclude earlier USB resets. The Pi later went offline for wiring work. One pre-update TLS watch saw confirmed neutral with feedback restored before connectivity was lost. No hardware commands were issued by the investigator.

The original live reader accepted the first STATUS, including one left by a timed-out transaction. Each subsequent request could consume the preceding reply, even when ESP milliseconds increased. STOP and ARM 0 then consumed other transactions too. The unchanged code reproduced 600 apparently healthy polls and failed arm with disarm unconfirmed after one synthetic delayed poll. This explains persistence and why draining, reopening and resetting cleared it. The initiating delay is unknown. CPU scheduling, per-byte read cost, power and USB remain candidates. No evidence identifies Studio or a particular battery as the trigger.

Source firmware 1.0 responds synchronously with OK plus sequence, or ERR. STATUS has no sequence. TEL can interleave. ARM neutralizes and resets command age, STOP neutralizes without disarming, and the 300 ms watchdog neutralizes but can leave armed true. Startup checks BOOT/READY and configuration. Flash contents were not read back. Telemetry describes requested pulses, not measured motion or E-stop position.

b8e6472 reads available bytes in bounded chunks, preserves partial lines, requires exact ACK then STATUS, and only restores trust after acknowledged neutral disarm following lost synchronization. Failed commands revoke control. No ARM 1 or DRV retry. Existing timing, TLS challenges, watchdog, calibration, stop persistence, manual arm and deadman remain. Keep b234d19 reset logic because reset only clears a latch after fresh verified neutral with no owner or storage fault. It grants no authority. Studio 403abf4 preserves the reported error when ownership ends. Its relay forwards the challenge and response unchanged.

Look for ESP exchange JSON in the journal. Read events in order, including op, seq, elapsed_ms, result, skipped count and recent replies. Repeated background reports are limited to one per five seconds. ARM 1 and DRV incidents bypass suppression. STATUS fields after the tag are ms, armed, failsafe, throttle, steering, RC1, RC2, command age, timeout, two pulse limits and three flags. If the clock moves backwards the guard still fails closed, including ESP millis rollover at roughly 49.7 days. An actual ESP reset, persistent USB loss or wrong configuration still requires inspection. Do not infer indefinite hardware availability.

## Before touching the robot

Finish wiring with power isolated. Use a stable Pi supply. Secure the chassis with tracks clear, engage the physical E-stop and independently isolate motor driver power. Keep it isolated throughout. Close other control clients after releasing ownership. Never run a second serial client. Stop on unknown state, fresh undervoltage, USB loss, unexpected ownership, nonzero output or failed checks. Do not bypass a failed checksum or reset a latch by editing a file.

## Windows PowerShell

Use the normal Pi admin account. Verify the host key through your trusted record. Transfer the checked-out files after the Pi is back online.

~~~powershell
Set-Location C:\Users\leahc\Documents\ChatGPT\SparX\deployment-work
git status -sb
ssh sparx@192.168.0.178 "mkdir -p -m 700 sparx-sync-b8e6472"
scp .\deployment\guard_sync.sh .\pi_guard\guard.py .\pi_guard\service.py sparx@192.168.0.178:sparx-sync-b8e6472/
ssh sparx@192.168.0.178
~~~

## Pi 3 admin terminal

Check the current boot and save the old invocation before stopping. Check for new power warnings while idle. If present, fix supply integrity before proceeding.

~~~bash
hostname
systemctl show sparx-guard -p MainPID -p NRestarts -p ActiveState -p DropInPaths -p InvocationID
sudo journalctl -kb --no-pager | grep -Ei 'under.?voltage|cp210|ttyUSB|usb .*disconnect|throttl' | tail -60
sudo journalctl "_SYSTEMD_INVOCATION_ID=$(systemctl show sparx-guard -p InvocationID --value)" --no-pager | tail -80
sudo sha256sum /etc/sparx/base.yaml /etc/sparx-guard/base.yaml
~~~

Stage and verify. This checks the installed baseline and makes a root-only backup. No change to the interlock, configuration, firmware, firewall or service unit.

~~~bash
(
set -eu
cd "$HOME/sparx-sync-b8e6472"
echo 'deff4898642e56804ca96d5bf13b5f96b5fd5956cfe520e9d59b523c62750e14  guard_sync.sh' | sha256sum -c -
sudo install -m 0700 guard_sync.sh /root/guard_sync.sh
sudo bash /root/guard_sync.sh prepare "$PWD"
)
~~~

Only after successful preparation and physical isolation, stop the service and inspect the final log. Require successful shutdown and confirmed neutral before installing.

~~~bash
sudo systemctl stop sparx-guard.service
sudo journalctl -b -u sparx-guard.service -n 25 --no-pager
~~~

~~~bash
sudo bash /root/guard_sync.sh install && sudo systemctl start sparx-guard.service
~~~

Wait for startup. Run this block after installation, after each reboot and after each idle test. Require enabled and active, startup verified, no unexpected PID change within a boot, zero restarts, unchanged configuration hashes and no new power or USB faults. Record every serial incident even if recovered.

~~~bash
sudo bash /root/guard_sync.sh check
systemctl is-enabled sparx-guard.service
systemctl show sparx-guard -p ActiveState -p MainPID -p NRestarts -p ExecMainStartTimestamp
sudo sha256sum /etc/sparx/base.yaml /etc/sparx-guard/base.yaml
sudo journalctl "_SYSTEMD_INVOCATION_ID=$(systemctl show sparx-guard -p InvocationID --value)" --no-pager | tail -100
sudo journalctl -kb --no-pager | grep -Ei 'under.?voltage|cp210|ttyUSB|usb .*disconnect|throttl' | tail -60
~~~

## WSL Ubuntu 24.04 terminal A

~~~bash
cd /mnt/c/Users/leahc/Documents/ChatGPT/SparX/deployment-work
python3 -B -m unittest discover -s deployment -p 'test_*.py'
python3 -B -m deployment.watch_neutral 30
~~~

Require manual True, no owner, confirmed disarmed, zero output and feedback, no failsafe or storage fault. The observer permits either latch state. It exits on ownership, stale data or link failure. Let it finish before manual sessions.

## WSL terminal B for Studio

Close Studio tabs first. Stop the owned Studio server only when idle. This rebuilds the separate local checkout.

~~~bash
cd /mnt/c/Users/leahc/Documents/ChatGPT/SparX/sparx-control
source dev.env
export SPARX_GUARD_DIR="$HOME/.config/sparx-guard"
bash sparx stop && npm run build && bash sparx live
~~~

With motor feed still isolated and all controls released, set Software stop. Confirm latched, disarmed, neutral and claim blocked. Reset stop deliberately only after verifying those conditions. Require unclaimed, disarmed and neutral. Select Keyboard. Keep hands off W/A/S/D and Space. Click Claim control. Require ownership, centered input and Ready to arm. Only then manually click Arm once. Require ownership retained, armed true, hold released and both outputs zero. Click Release control and require unowned, confirmed disarmed neutral. Repeat ten times. Test Software stop once during a supervised neutral arm, verify release and latch. Leave latched before reboot. Never attempt another arm on an unknown result. Preserve logs before restart.

## Idle and reboot gates

Close Studio. First leave the guard without observers for at least two hours. From WSL A run the short check, repeat the manual session and review the Pi log. Then close Studio and run the overnight observed test from WSL A.

~~~bash
cd /mnt/c/Users/leahc/Documents/ChatGPT/SparX/deployment-work
sleep 7200 && python3 -B -m deployment.watch_neutral 30
~~~

~~~bash
python3 -B -m deployment.watch_neutral 28800 | tee "guard-idle-$(date +%s).log"
echo "observer exit ${PIPESTATUS[0]}"
~~~

Require exit zero, review logs, then repeat manual checks. For each of three supervised Pi 3 reboots, leave software stop latched and motor feed isolated, close Studio, then use Pi 3 admin.

~~~bash
sudo systemctl reboot
~~~

Reconnect from PowerShell when ready.

~~~powershell
ssh sparx@192.168.0.178
~~~

Repeat the Pi verification block and 30-second WSL check. Require software stop persisted, manual arm still required, no owner and confirmed neutral. Repeat manual sessions. Record boot ID, PID, power warnings, exchange events, max age and result. Powered validation is a separate decision after all gates pass.

## Offline rollback on Pi 3

Keep power isolated and clients closed. Capture logs before stopping. If shutdown fails, keep isolated and investigate before restarting. Rollback restores only the two original Python files and reintroduces the known bug.

~~~bash
sudo journalctl -b -u sparx-guard.service -n 100 --no-pager
sudo systemctl stop sparx-guard.service
sudo journalctl -b -u sparx-guard.service -n 20 --no-pager
~~~

After confirmed shutdown, or if already inactive following an interrupted install, run

~~~bash
sudo bash /root/guard_sync.sh rollback && sudo systemctl start sparx-guard.service
sudo sha256sum /opt/sparx-guard/pi_guard/*.py
sudo journalctl -b -u sparx-guard.service -n 25 --no-pager
~~~

Verify the old hashes against the helper's old manifest and repeat the read-only 30-second check. The new-version check intentionally fails after rollback.
