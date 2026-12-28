# SparX voltage monitoring

## Update an existing voltage installation

For hosts that already have the power module, copy only the replacement from Windows PowerShell.

```powershell
Set-Location "$HOME\Documents\ChatGPT\SparX\deployment-work\deployment"
scp sparx_power.py sparx@192.168.0.178:sparx-voltage/
scp sparx_power.py sparxpi@192.168.0.108:sparx-voltage/
```

On each Pi, check the replacement first. A readable log with a truncated file reports partial. A successful scan without matches reports none recorded. If unavailable, keep the printed error for diagnosis.

```bash
cd ~/sparx-voltage
python3 sparx_power.py
```

If the scan works, back up the installed module and restart only health. This resets the in-memory sample list. Kernel events remain in the journal.

```bash
backup=$(sudo mktemp -d /var/backups/sparx-voltage.XXXXXXXX) &&
  echo "$backup" &&
  sudo cp -a /opt/sparx/sparx_power.py "$backup/" &&
  sudo install -m 0644 sparx_power.py /opt/sparx/sparx_power.py &&
  sudo systemctl restart sparx-health &&
  sleep 6 && systemctl is-active sparx-health &&
  python3 /opt/sparx/sparx_power.py
```

To revert this module update in the same shell, run `sudo cp -a "$backup/sparx_power.py" /opt/sparx/ && sudo systemctl restart sparx-health`.

## Install on both Pis

Run in Windows PowerShell from the trusted admin PC. Use your usual trusted host key checks. These commands copy two files to each admin home. Use a new directory name if sparx-voltage already exists.

```powershell
Set-Location "$HOME\Documents\ChatGPT\SparX\deployment-work\deployment"
ssh sparx@192.168.0.178 "mkdir -m 700 sparx-voltage" && scp sparx_power.py update_power.py sparx@192.168.0.178:sparx-voltage/
ssh sparxpi@192.168.0.108 "mkdir -m 700 sparx-voltage" && scp sparx_power.py update_power.py sparxpi@192.168.0.108:sparx-voltage/
```

Run on each Pi as the normal admin user in its own terminal.

```bash
cd ~/sparx-voltage
python3 update_power.py
```

Check for sensor hwmon and now normal or low. Check the diff adds just the Power import, initialization and diagnostic to health. Type yes to install. Save the backup path. Existing camera settings and local role lists remain in place. Only sparx-health restarts. Avoid running the full robot installer.

```bash
systemctl is-active sparx-health
journalctl -b -u sparx-health -n 10 --no-pager
python3 /opt/sparx/sparx_power.py
```

The last command takes a fresh sample and reads this boot's matching kernel records. Partial history can indicate unreadable or truncated journal files. Health uses its existing service user. No extra privileges are needed to read the verified rpi_volt alarm. The optional updated forced SSH helper in sparx_diagnostics.py permits the exact command voltage for the last 80 matching kernel lines if installed separately with journal permissions. This installer leaves SSH untouched.

## Activate the staged Studio build

After finishing driving and mapping, close Studio using the usual shutdown procedure. Stopping Studio can stop its mapper. In Ubuntu WSL run the following only once the backend is stopped.

```bash
cd /mnt/c/Users/leahc/Documents/ChatGPT/SparX/sparx-control
export SPARX_PORT=18873
./sparx status
```

Confirm Stopped. Back up the existing build and copy the staged files.

```bash
backup=$(mktemp -d backups/pre-voltage.XXXXXXXX) &&
  cp -r web/dist "$backup/" &&
  echo "$backup" &&
  cp -r .cache/voltage-dist/. web/dist/
```

Relaunch using the usual live launcher with the existing guard configuration. Refresh Overview. On each Pi check Undervoltage and open Voltage history. Compare with the Pi command above. Unknown means the reading is missing. Stale means the connection dropped or diagnostic age reached 10 seconds. The Pi publishes on /diagnostics as HOST/power. Kernel timestamps come from the Pi clock and may jump before clock sync. A journal scan runs every 20 seconds and on observed voltage transitions. Each list retains up to 40 changes. Health samples are taken roughly every two seconds and reset on service restart. Brief dips can be missed. Kernel history covers the current boot subject to log retention. No manual reset is needed.

## Rollback

On the affected Pi, substitute the printed backup directory. This also removes the power module, because `update_power.py` refuses to run while it is present.

```bash
sudo cp -a /var/backups/sparx-power.REPLACE/monitor.py /opt/sparx/monitor.py &&
  sudo rm -f /opt/sparx/sparx_power.py &&
  sudo systemctl restart sparx-health
```

With Studio stopped, restore the saved frontend using `cp -r "$backup/dist/." web/dist/` from the same WSL session. The additive backend fields work with the previous frontend.
