"""Install the SparX support services on a Pi. Run as the Pi's normal user.

Use --dry-run first. The motor guard is the only program allowed to command the
ESP32, so this never installs, enables or starts sparx-base and never touches
sparx-guard. After the checks, one root process installs and, if needed, rolls
back. It never asks for a password part-way.
"""
import argparse
import difflib
import hashlib
import os
from pathlib import Path
import pwd
import signal
import subprocess
import sys
import tempfile
import time
from typing import NamedTuple

HERE = Path(__file__).resolve().parent
LEGACY = "sparx-base.service"
GUARD = "sparx-guard.service"
SETTLE_SECONDS = 20


class Host(NamedTuple):
    user: str
    services: tuple  # Installed and restarted here, along with health.
    watched: str  # Services reported by sparx-health.
    workspace: str
    packages: tuple


HOSTS = {
    "sparxpi": Host("sparx", ("description",), "guard description", "sparx",
                    ("sparx_description",)),
    "sparxpi4": Host("sparxpi", ("lidar", "camera"), "lidar camera", "sparx_sensors",
                     ("sllidar_ros2", "orbbec_camera")),
}

# SHA256 of every released version, oldest first. The last entry must match this
# checkout. Append the new hash when changing a file. An older checkout then
# refuses to replace a newer install because it does not know the hash.
RELEASES = {
    "run.sh": ("08bb7e507a2182c9c333fb05c47428b5efdb1e874aa8746df259bfd704596c95",),
    "monitor.py": ("d3126e2e92521f37f26d3d49213865039953099af32e4cc90ca5b86e119b500a",
                   "bfd8bd6cff9c8eac113af4428adb73c92266fdb98964e6eef381ec21167c50ed",
                   "589f6aa6c42a6807471ef833b5768ca6a16c3a519efaf35b3aa5940420b1c6ae",
                   "eae18302774369d40903507002aafd2c1bab02d3ce692ab5964beccd9a59b939"),
    "sparx_power.py": ("475aa185fa11a09297b8c57271b54b267dc365550d99a8396000b24f4975f6fa",),
}
# Roles written into the unit files before the guard replaced the base service.
OLD_ROLES = {"sparxpi": ("base description",)}


class InstallError(Exception):
    pass


class Target(NamedTuple):
    dest: Path
    new: bytes
    old: bytes | None  # None when the file is not installed yet.


def unit(user, roles, role):
    return f"""[Unit]
Description=SparX {role}
After=network.target
StartLimitIntervalSec=0

[Service]
Type=simple
User={user}
WorkingDirectory=/home/{user}
Environment=HOME=/home/{user}
Environment=ROS_DOMAIN_ID=42
Environment=ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
Environment="ROLES={roles}"
EnvironmentFile=-/etc/sparx/environment
ExecStart=/bin/bash /opt/sparx/run.sh {role}
KillMode=control-group
KillSignal=SIGINT
TimeoutStopSec=12
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
"""


def digest(data):
    return hashlib.sha256(data).hexdigest()


def show(name):
    output = subprocess.run(
        ["systemctl", "--no-pager", "show",
         "--property=LoadState,ActiveState,SubState,UnitFileState,MainPID", name],
        check=True, capture_output=True, text=True, timeout=15).stdout
    return dict(line.split("=", 1) for line in output.splitlines())


def check_ros(prefix, packages):
    subprocess.run(["bash", "-ec", 'source /opt/ros/jazzy/setup.bash\n'
                    'source "$1/setup.bash"\nshift\n'
                    'python3 -c "import rclpy, diagnostic_msgs.msg, sensor_msgs.msg, std_msgs.msg"\n'
                    'for pkg in "$@"; do ros2 pkg prefix "$pkg"; done',
                    "check", str(prefix), *packages], check=True)


class Installer:
    def __init__(self, hostname, root=Path("/"), replace=()):
        self.hostname = hostname
        self.host = HOSTS[hostname]
        self.root = root
        self.units = [f"sparx-{role}.service" for role in (*self.host.services, "health")]
        self.replace = {self.path(name) for name in replace}
        self.pending = self.path("var/backups/sparx-install-pending")
        self.log = None
        self.written = []
        self.marked = self.enabling = self.restarting = self.rolling_back = False
        self.signals = []

    def path(self, name):
        return self.root / str(name).lstrip("/")

    # Read-only checks

    def legacy_problem(self):
        """Match the guard's own startup check. Only the Pi 3 owns the ESP32."""
        if self.hostname != "sparxpi":
            return ""
        state = show(LEGACY)
        mask = self.path("etc/systemd/system/" + LEGACY)
        if (state["LoadState"], state["ActiveState"], state["MainPID"]) != (
                "masked", "inactive", "0") or not (
                mask.is_symlink() and os.readlink(mask) == "/dev/null"):
            return (f"{LEGACY} must be inactive and masked with a link to /dev/null "
                    "before installing. See GUARD_ROLLOUT.md")
        return ""

    def wanted(self):
        """Yield each destination with its new content and all released hashes."""
        for name, hashes in RELEASES.items():
            data = (HERE / name).read_bytes()
            if digest(data) != hashes[-1]:
                raise InstallError(f"{HERE / name} does not match this release. "
                                   "Use a clean checkout")
            yield self.path("opt/sparx/" + name), data, hashes
        for name in self.units:
            role = name.removeprefix("sparx-").removesuffix(".service")
            versions = [unit(self.host.user, roles, role).encode() for roles in
                        (*OLD_ROLES.get(self.hostname, ()), self.host.watched)]
            yield (self.path("etc/systemd/system/" + name), versions[-1],
                   [digest(data) for data in versions])

    def plan(self):
        """Collect every problem without changing anything."""
        problems = [self.legacy_problem()]
        self.targets = []
        for dest, new, hashes in self.wanted():
            if dest.is_symlink() or (dest.exists() and not dest.is_file()):
                problems.append(f"{dest} is a link or special file. Inspect it first")
                continue
            old = dest.read_bytes() if dest.exists() else None
            if old is not None and digest(old) not in hashes and dest not in self.replace:
                problems.append(f"{dest} is a newer or locally modified version. Review the "
                                f"diff, then pass --replace {dest} to overwrite it")
            self.targets.append(Target(dest, new, old))
        unknown = self.replace - {target.dest for target in self.targets}
        problems += [f"{dest} cannot be replaced by this installer" for dest in unknown]
        self.before = {name: show(name) for name in self.units}
        for name, state in self.before.items():
            if state["UnitFileState"] not in ("", "enabled", "disabled"):
                problems.append(f"{name} is {state['UnitFileState']}. Inspect it first")
        self.guard = show(GUARD)
        self.interrupted = self.pending.read_text().strip() if self.pending.exists() else ""
        self.changes = [target for target in self.targets if target.old != target.new]
        return [problem for problem in problems if problem]

    def current(self):
        return not self.changes and not self.interrupted and all(
            state["UnitFileState"] == "enabled" and state["SubState"] == "running"
            for state in self.before.values())

    def digest(self):
        """Tie the root process to the files that were shown and checked."""
        return digest(repr([(str(target.dest), target.old, target.new)
                            for target in self.targets]).encode())

    def describe(self):
        lines = []
        if self.interrupted:
            lines.append("An earlier install did not finish. Files and running services may "
                         f"not match.\nIts backup is {self.interrupted}")
        for target in self.targets:
            action = ("unchanged" if target.old == target.new else
                      "create" if target.old is None else "replace")
            lines.append(f"{action:9} {target.dest}")
        for name, state in self.before.items():
            lines.append(f"{'restart' if self.active(state) else 'start':9} {name} (now "
                         f"{state['ActiveState']}, {state['UnitFileState'] or 'not installed'})")
        lines.append(f"untouched {GUARD} (now {self.guard['ActiveState']})")
        lines.append(f"untouched {LEGACY}")
        return "\n".join(lines)

    def diff(self):
        for target in self.changes:
            if target.old is not None:
                yield from difflib.unified_diff(
                    target.old.decode(errors="replace").splitlines(),
                    target.new.decode().splitlines(),
                    "installed " + str(target.dest), "new", lineterm="")

    @staticmethod
    def active(state):
        return state["ActiveState"] in ("active", "activating", "reloading")

    # Changes

    def check_interrupted(self):
        if self.signals and not self.rolling_back:
            raise InstallError(f"Interrupted by {signal.Signals(self.signals[0]).name}")

    def record(self, text):
        # The terminal may be gone, so the log must not depend on it.
        try:
            if self.log:
                with self.log.open("a") as log:
                    log.write(text + "\n")
        except OSError:
            pass

    def say(self, *args):
        text = " ".join(map(str, args))
        self.record(text)
        try:
            print(text, flush=True)
        except OSError:
            pass

    def run(self, *args):
        self.check_interrupted()
        # Commands must not write to the terminal either. It fails after a hangup.
        result = subprocess.run([str(arg) for arg in args], stdin=subprocess.DEVNULL,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if result.stdout.strip():
            self.say(result.stdout.strip())
        result.check_returncode()
        self.check_interrupted()

    def put(self, source, dest):
        self.run("install", "-D", "-T", "-m", "0644", source, dest)

    def saved(self, dest):
        return self.backup / dest.relative_to("/")

    def save(self):
        parent = self.path("var/backups")
        parent.mkdir(parents=True, exist_ok=True)
        self.backup = Path(tempfile.mkdtemp(prefix="sparx-install.", dir=parent))
        self.log = self.backup / "install.log"
        self.say("Backup and log:", self.backup)
        for target in self.changes:
            if target.old is not None:
                self.run("cp", "-a", "--parents", target.dest, self.backup)
                self.run("cmp", target.dest, self.saved(target.dest))
        (self.backup / "plan.txt").write_text(self.describe() + "\n")

    def mark(self):
        """Leave a note that survives a kill or power loss until the install is settled."""
        if not self.interrupted:
            self.marked = True
            self.pending.write_text(str(self.backup) + "\n")
            self.pending.chmod(0o644)
        os.sync()

    def unmark(self):
        os.sync()
        self.pending.unlink(missing_ok=True)

    def verify_boundary(self):
        problem = self.legacy_problem()
        if problem:
            raise InstallError(problem)
        if show(GUARD) != self.guard:
            raise InstallError(f"{GUARD} changed during installation. Inspect its journal")

    def settle(self, names):
        """Return services that do not keep one process running past early failures."""
        first = {name: show(name) for name in names}
        for _ in range(SETTLE_SECONDS):
            time.sleep(1)
            self.check_interrupted()
        last = {name: show(name) for name in names}
        return [f"{name} did not stay running. Check journalctl -b -u {name}"
                for name in names if last[name]["SubState"] != "running"
                or last[name]["MainPID"] != first[name]["MainPID"]]

    def apply(self):
        handlers = {number: signal.signal(number, lambda n, _: self.signals.append(n))
                    for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
        try:
            with tempfile.TemporaryDirectory() as temp:
                self._apply(Path(temp))
        except BaseException as error:
            # Ignored signals are inherited, so Ctrl-C cannot stop the restore commands.
            for number in handlers:
                signal.signal(number, signal.SIG_IGN)
            self.say("Install failed:", error)
            failures = self.rollback()
            if failures:
                message = "ROLLBACK INCOMPLETE. Fix these by hand:\n  " + "\n  ".join(failures)
            else:
                message = "Install failed. Previous files and service states are in place"
            self.record(message)
            raise InstallError(message) from error
        finally:
            for number, handler in handlers.items():
                signal.signal(number, handler)

    def _apply(self, work):
        self.save()
        self.verify_boundary()
        self.mark()
        for target in self.changes:
            if target.dest.is_symlink() or (
                    target.dest.read_bytes() if target.dest.exists() else None) != target.old:
                raise InstallError(f"{target.dest} changed since the check")
            source = work / target.dest.name
            source.write_bytes(target.new)
            self.written.append(target)
            self.put(source, target.dest)
            if target.dest.read_bytes() != target.new:
                raise InstallError(f"{target.dest} was not written correctly")
        self.run("systemctl", "daemon-reload")
        self.verify_boundary()
        self.enabling = True
        self.run("systemctl", "enable", *self.units)
        self.restarting = True
        self.run("systemctl", "restart", *self.units)
        problems = self.settle(self.units)
        problems += [f"{name} is not enabled" for name in self.units
                     if show(name)["UnitFileState"] != "enabled"]
        if problems:
            raise InstallError("\n  ".join(problems))
        self.verify_boundary()
        self.unmark()
        self.say("Installed. Services stayed running for", SETTLE_SECONDS, "seconds.")

    def rollback(self):
        """Undo in reverse. Keep going after a failure and return what is left."""
        self.rolling_back = True
        failures = []

        def attempt(*args):
            try:
                self.run(*args)
            except (OSError, subprocess.SubprocessError):
                failures.append("sudo " + " ".join(map(str, args)))

        running = [name for name in self.units if self.active(self.before[name])]
        if self.restarting:
            for name in self.units:
                if name not in running:
                    attempt("systemctl", "stop", name)
        if self.enabling:
            for name in self.units:
                if self.before[name]["UnitFileState"] != "enabled":
                    attempt("systemctl", "disable", name)
        for target in reversed(self.written):
            if target.old is None:
                attempt("rm", "-f", target.dest)
            else:
                attempt("cp", "-a", "--remove-destination", self.saved(target.dest),
                        target.dest)
        if self.written:
            attempt("systemctl", "daemon-reload")
        if self.restarting:
            for name in running:
                attempt("systemctl", "restart", name)
        for target in self.written:
            try:
                found = target.dest.read_bytes() if target.dest.exists() else None
            except OSError:
                found = b""
            if found != target.old:
                failures.append(f"{target.dest} does not match its previous content")
        try:
            failures += self.service_differences()
            self.verify_boundary()
            if not failures and self.marked:
                self.unmark()
        except (InstallError, OSError, subprocess.SubprocessError) as error:
            failures.append(str(error))
        return failures

    def service_differences(self):
        problems = []
        if self.restarting:
            # A service that was already failing cannot be expected to stay up.
            problems += self.settle([name for name in self.units
                                     if self.before[name]["SubState"] == "running"])
        for name, before in self.before.items():
            now = show(name)
            if now["UnitFileState"] != before["UnitFileState"]:
                problems.append(f"{name} is {now['UnitFileState'] or 'not installed'}, "
                                f"was {before['UnitFileState'] or 'not installed'}")
            if self.active(now) and not self.active(before):
                problems.append(f"{name} is running, was {before['ActiveState']}")
        return problems


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--dry-run", action="store_true",
                        help="run every check, show the plan and diffs, change nothing")
    parser.add_argument("--replace", action="append", default=[], metavar="PATH",
                        help="overwrite this newer or locally modified file after a backup")
    parser.add_argument("--apply", metavar="DIGEST", help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    hostname = os.uname().nodename
    if hostname not in HOSTS:
        raise SystemExit("Unknown host " + hostname)
    host = HOSTS[hostname]
    if args.apply:
        if os.geteuid() != 0:
            raise SystemExit("Run without --apply")
    elif pwd.getpwuid(os.getuid()).pw_name != host.user:
        raise SystemExit("Run as " + host.user + " without sudo")
    installer = Installer(hostname, replace=args.replace)
    try:
        problems = installer.plan()
        if args.apply:
            if problems or installer.digest() != args.apply:
                raise InstallError("Nothing was changed. Something changed since the check:\n  "
                                   + "\n  ".join(problems or ["installed files"]))
            installer.apply()
            return
        print(installer.describe())
        print(*installer.diff(), sep="\n")
        if problems:
            raise InstallError("Nothing was changed:\n  " + "\n  ".join(problems))
        check_ros(Path.home() / host.workspace / "ros2_ws/install", host.packages)
        if args.dry_run:
            print("Dry run passed. Nothing was changed.")
        elif installer.current():
            print("Already up to date. Nothing was changed.")
        else:
            # One sudo call for everything. After a lost SSH session sudo could no
            # longer ask for a password, which would block the rollback.
            sys.stdout.flush()
            os.execvp("sudo", ["sudo", sys.executable, "-I", "-B", str(Path(__file__).resolve()),
                               "--apply", installer.digest(),
                               *(f"--replace={path}" for path in args.replace)])
    except (InstallError, OSError, subprocess.SubprocessError) as error:
        raise SystemExit(str(error)) from None


if __name__ == "__main__":
    main()
