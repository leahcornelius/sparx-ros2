"""Run as the Pi's normal admin user. Only restart sparx-health."""
import os
import pwd
import subprocess
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
MONITOR = Path("/opt/sparx/monitor.py")
MODULE = MONITOR.with_name("sparx_power.py")


def patch_monitor(source):
    start = '    if role == "health":\n'
    end = '            report(items)\n'
    if (source.count(start) != 1 or source.count(end) != 1
            or source.index(start) > source.index(end) or "sparx_power" in source):
        raise ValueError("Unexpected or already updated health code. Inspect before installing.")
    patched = source.replace(start, start + '        from sparx_power import Power\n        power = Power()\n')
    patched = patched.replace(end, '            items.append(power.diagnostic(DiagnosticStatus))\n' + end)
    compile(patched, str(MONITOR), "exec")
    return patched


def sudo(*args):
    subprocess.run(["sudo", *args], check=True)


def main():
    host = os.uname().nodename
    user = {"sparxpi": "sparx", "sparxpi4": "sparxpi"}.get(host)
    if not user or os.getuid() == 0 or os.getuid() != pwd.getpwnam(user).pw_uid:
        raise SystemExit("Run from the Pi admin login without sudo")
    subprocess.run(["systemctl", "is-active", "sparx-health.service"], check=True)
    if MODULE.exists() or MODULE.is_symlink() or MONITOR.is_symlink():
        raise SystemExit("Existing power module or custom monitor path. Inspect first.")
    source = MONITOR.read_text()
    patched = patch_monitor(source)
    module = HERE / MODULE.name
    compile(module.read_text(), str(module), "exec")
    subprocess.run(["python3", "-I", module], check=True)
    with tempfile.TemporaryDirectory() as tmp:
        new = Path(tmp) / MONITOR.name
        new.write_text(patched)
        subprocess.run(["diff", "-u", MONITOR, new])
        if input("Install and restart only sparx-health? Type yes: ") != "yes":
            return
        if MONITOR.read_text() != source:
            raise SystemExit("Monitor changed during review")
        backup = subprocess.check_output(
            ["sudo", "mktemp", "-d", "/var/backups/sparx-power.XXXXXXXX"], text=True).strip()
        sudo("cp", "-a", MONITOR, backup)
        print("Backup:", backup, flush=True)
        try:
            sudo("install", "-m", "0644", module, MODULE)
            sudo("install", "-m", "0644", new, MONITOR)
            sudo("systemctl", "restart", "sparx-health.service")
            subprocess.run(["sleep", "6"], check=True)
            subprocess.run(["systemctl", "is-active", "sparx-health.service"], check=True)
        except BaseException:
            # Restore the monitor first, because the new one needs the module.
            sudo("cp", "-a", Path(backup) / MONITOR.name, MONITOR)
            sudo("rm", "-f", MODULE)
            sudo("systemctl", "restart", "sparx-health.service")
            raise


if __name__ == "__main__":
    main()
